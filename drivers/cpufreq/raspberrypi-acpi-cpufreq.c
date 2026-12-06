// SPDX-License-Identifier: GPL-2.0
/*
 * Raspberry Pi cpufreq driver on ACPI systems
 *
 * On a devicetree boot the ARM clock is driven through the firmware by
 * clk-raspberrypi and cpufreq-dt, which need OF nodes. On a Raspberry Pi 5
 * booted with ACPI firmware the firmware mailbox driver (raspberrypi-acpi)
 * owns the mailbox instead and creates an auxiliary device for this driver,
 * which reads the ARM clock's range once and then sets the clock as the
 * governor asks. The four cores share the one clock.
 */

#include <linux/arch_topology.h>
#include <linux/auxiliary_bus.h>
#include <linux/cpufreq.h>
#include <linux/cpumask.h>
#include <linux/device.h>
#include <linux/err.h>
#include <linux/math.h>
#include <linux/minmax.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/time64.h>

#include <soc/bcm2835/raspberrypi-acpi.h>
#include <soc/bcm2835/raspberrypi-firmware.h>

#define RPI_CPUFREQ_STEP_KHZ	100000

/* Evenly spaced rates from the minimum, ending exactly at the maximum. */
static struct cpufreq_frequency_table *
rpi_acpi_cpufreq_table(struct device *dev, u32 min_khz, u32 max_khz)
{
	struct cpufreq_frequency_table *table;
	unsigned int i, n;

	if (!min_khz || max_khz < min_khz)
		return ERR_PTR(-EINVAL);

	n = DIV_ROUND_UP(max_khz - min_khz, RPI_CPUFREQ_STEP_KHZ) + 1;
	table = devm_kcalloc(dev, n + 1, sizeof(*table), GFP_KERNEL);
	if (!table)
		return ERR_PTR(-ENOMEM);

	for (i = 0; i < n; i++)
		table[i].frequency = min(min_khz + i * RPI_CPUFREQ_STEP_KHZ, max_khz);
	table[n].frequency = CPUFREQ_TABLE_END;

	return table;
}

/* There is one ARM clock, so one instance; cpufreq's get() has no context. */
static struct rpi_acpi_fw *rpi_cpufreq_fw;
static struct device *rpi_cpufreq_dev;
static struct cpufreq_frequency_table *rpi_cpufreq_freqs;

/*
 * Clock tag body: clock id, rate in Hz, and for a set, skip turbo. Without
 * the skip, the firmware ignores the rate while the clock is above its
 * minimum, and the firmware hands over with it at the maximum.
 */
static void rpi_acpi_cpufreq_msg(u32 msg[3], u32 tag, u32 rate)
{
	msg[0] = RPI_FIRMWARE_ARM_CLK_ID;
	msg[1] = rate;
	msg[2] = tag == RPI_FIRMWARE_SET_CLOCK_RATE;
}

static int rpi_acpi_cpufreq_clk(u32 tag, u32 *rate)
{
	u32 msg[3];
	int ret;

	rpi_acpi_cpufreq_msg(msg, tag, *rate);

	ret = rpi_acpi_fw_property(rpi_cpufreq_fw, tag, msg, sizeof(msg));
	if (!ret)
		*rate = msg[1];

	return ret;
}

static int rpi_acpi_cpufreq_target_index(struct cpufreq_policy *policy,
					 unsigned int index)
{
	u32 want = policy->freq_table[index].frequency * 1000;
	u32 rate = want;
	int ret;

	ret = rpi_acpi_cpufreq_clk(RPI_FIRMWARE_SET_CLOCK_RATE, &rate);
	if (!ret && rate != want)
		dev_warn_once(rpi_cpufreq_dev, "asked for %u Hz, the firmware set %u Hz\n",
			      want, rate);

	return ret;
}

static unsigned int rpi_acpi_cpufreq_get(unsigned int cpu)
{
	u32 rate = 0;

	if (rpi_acpi_cpufreq_clk(RPI_FIRMWARE_GET_CLOCK_RATE, &rate))
		return 0;

	return rate / 1000;
}

static int rpi_acpi_cpufreq_init(struct cpufreq_policy *policy)
{
	cpufreq_generic_init(policy, rpi_cpufreq_freqs, NSEC_PER_MSEC);
	return 0;
}

static struct cpufreq_driver rpi_acpi_cpufreq_driver = {
	.name		= "raspberrypi-acpi",
	.flags		= CPUFREQ_CONST_LOOPS,
	.verify		= cpufreq_generic_frequency_table_verify,
	.target_index	= rpi_acpi_cpufreq_target_index,
	.get		= rpi_acpi_cpufreq_get,
	.init		= rpi_acpi_cpufreq_init,
};

static int rpi_acpi_cpufreq_probe(struct auxiliary_device *adev,
				  const struct auxiliary_device_id *id)
{
	struct device *dev = &adev->dev;
	struct cpufreq_frequency_table *table;
	u32 min_hz = 0, max_hz = 0;
	unsigned int cpu;
	int ret;

	if (rpi_cpufreq_fw)
		return -EBUSY;

	rpi_cpufreq_fw = rpi_acpi_fw_get(adev);
	rpi_cpufreq_dev = dev;

	ret = rpi_acpi_cpufreq_clk(RPI_FIRMWARE_GET_MIN_CLOCK_RATE, &min_hz);
	if (!ret)
		ret = rpi_acpi_cpufreq_clk(RPI_FIRMWARE_GET_MAX_CLOCK_RATE, &max_hz);
	if (ret) {
		dev_err_probe(dev, ret, "cannot read the ARM clock range\n");
		goto err;
	}

	table = rpi_acpi_cpufreq_table(dev, min_hz / 1000, max_hz / 1000);
	if (IS_ERR(table)) {
		ret = dev_err_probe(dev, PTR_ERR(table), "bad ARM clock range %u-%u Hz\n",
				    min_hz, max_hz);
		goto err;
	}
	rpi_cpufreq_freqs = table;

	/*
	 * Frequency invariance scales against capacity_freq_ref, which only
	 * the devicetree and CPPC paths fill in. Left at zero, every
	 * transition trips the warning in topology_set_freq_scale() and the
	 * scheduler never learns the CPUs slowed down.
	 */
	for_each_possible_cpu(cpu)
		per_cpu(capacity_freq_ref, cpu) = max_hz / 1000;

	ret = cpufreq_register_driver(&rpi_acpi_cpufreq_driver);
	if (ret) {
		dev_err_probe(dev, ret, "cannot register the cpufreq driver\n");
		goto err;
	}

	dev_info(dev, "ARM clock %u-%u MHz\n", min_hz / 1000000, max_hz / 1000000);
	return 0;

err:
	rpi_cpufreq_fw = NULL;
	return ret;
}

static void rpi_acpi_cpufreq_remove(struct auxiliary_device *adev)
{
	cpufreq_unregister_driver(&rpi_acpi_cpufreq_driver);
	rpi_cpufreq_fw = NULL;
}

static const struct auxiliary_device_id rpi_acpi_cpufreq_ids[] = {
	{ .name = "raspberrypi_acpi.cpufreq" },
	{ }
};
MODULE_DEVICE_TABLE(auxiliary, rpi_acpi_cpufreq_ids);

static struct auxiliary_driver rpi_acpi_cpufreq_aux_driver = {
	.probe = rpi_acpi_cpufreq_probe,
	.remove = rpi_acpi_cpufreq_remove,
	.id_table = rpi_acpi_cpufreq_ids,
};
module_auxiliary_driver(rpi_acpi_cpufreq_aux_driver);

MODULE_DESCRIPTION("Raspberry Pi cpufreq driver on ACPI systems");
MODULE_IMPORT_NS("RASPBERRYPI_ACPI");
MODULE_LICENSE("GPL");

#ifdef CONFIG_ARM_RASPBERRYPI_ACPI_CPUFREQ_KUNIT_TEST
#include "raspberrypi-acpi-cpufreq-test.c"
#endif
