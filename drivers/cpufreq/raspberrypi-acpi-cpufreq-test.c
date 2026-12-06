// SPDX-License-Identifier: GPL-2.0
/*
 * KUnit tests for the Raspberry Pi ACPI cpufreq driver's frequency table
 * and firmware messages.
 * Included by raspberrypi-acpi-cpufreq.c to reach its static helpers.
 */

#include <kunit/device.h>
#include <kunit/test.h>

static struct cpufreq_frequency_table *table(struct kunit *test, u32 min_khz,
					     u32 max_khz)
{
	struct device *dev = kunit_device_register(test, "rpi-cpufreq-test");

	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dev);
	return rpi_acpi_cpufreq_table(dev, min_khz, max_khz);
}

static unsigned int entries(const struct cpufreq_frequency_table *t)
{
	unsigned int n = 0;

	while (t[n].frequency != CPUFREQ_TABLE_END)
		n++;
	return n;
}

static void table_even_range(struct kunit *test)
{
	struct cpufreq_frequency_table *t = table(test, 1500000, 2400000);
	unsigned int i;

	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, t);
	KUNIT_ASSERT_EQ(test, entries(t), 10);
	for (i = 0; i < 10; i++)
		KUNIT_EXPECT_EQ(test, t[i].frequency, 1500000 + i * 100000);
}

static void table_ends_at_max(struct kunit *test)
{
	struct cpufreq_frequency_table *t = table(test, 1500000, 2450000);

	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, t);
	KUNIT_ASSERT_EQ(test, entries(t), 11);
	KUNIT_EXPECT_EQ(test, t[9].frequency, 2400000);
	KUNIT_EXPECT_EQ(test, t[10].frequency, 2450000);
}

static void table_single_rate(struct kunit *test)
{
	struct cpufreq_frequency_table *t = table(test, 1500000, 1500000);

	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, t);
	KUNIT_ASSERT_EQ(test, entries(t), 1);
	KUNIT_EXPECT_EQ(test, t[0].frequency, 1500000);
}

static void table_rejects(struct kunit *test)
{
	struct device *dev = kunit_device_register(test, "rpi-cpufreq-test");

	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dev);
	KUNIT_EXPECT_EQ(test, PTR_ERR(rpi_acpi_cpufreq_table(dev, 2400000, 1500000)),
			-EINVAL);
	KUNIT_EXPECT_EQ(test, PTR_ERR(rpi_acpi_cpufreq_table(dev, 0, 2400000)),
			-EINVAL);
}

/* A set must skip turbo, or the firmware ignores the rate above minimum. */
static void clk_msg(struct kunit *test)
{
	u32 msg[3];

	rpi_acpi_cpufreq_msg(msg, RPI_FIRMWARE_SET_CLOCK_RATE, 1800000000);
	KUNIT_EXPECT_EQ(test, msg[0], RPI_FIRMWARE_ARM_CLK_ID);
	KUNIT_EXPECT_EQ(test, msg[1], 1800000000);
	KUNIT_EXPECT_EQ(test, msg[2], 1);

	rpi_acpi_cpufreq_msg(msg, RPI_FIRMWARE_GET_CLOCK_RATE, 0);
	KUNIT_EXPECT_EQ(test, msg[0], RPI_FIRMWARE_ARM_CLK_ID);
	KUNIT_EXPECT_EQ(test, msg[2], 0);
}

static struct kunit_case rpi_acpi_cpufreq_cases[] = {
	KUNIT_CASE(table_even_range),
	KUNIT_CASE(table_ends_at_max),
	KUNIT_CASE(table_single_rate),
	KUNIT_CASE(table_rejects),
	KUNIT_CASE(clk_msg),
	{ }
};

static struct kunit_suite rpi_acpi_cpufreq_suite = {
	.name = "raspberrypi-acpi-cpufreq",
	.test_cases = rpi_acpi_cpufreq_cases,
};

kunit_test_suite(rpi_acpi_cpufreq_suite);
