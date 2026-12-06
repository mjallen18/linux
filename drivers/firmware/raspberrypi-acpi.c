// SPDX-License-Identifier: GPL-2.0
/*
 * Raspberry Pi firmware mailbox on ACPI systems
 *
 * On a Raspberry Pi 5 booted with ACPI firmware, the VideoCore's property
 * mailbox (RPI1012) starts out owned by the UEFI runtime services, which
 * read the PMIC's real-time clock through it. Two agents using the mailbox
 * without coordination corrupt each other's transactions, so the firmware
 * defines a one-way handoff (_DSM a95b0d30-818e-4a96-a47b-726d07230502):
 * a native driver checks the contract (function 3), prepares to serve the
 * RTC, then requests ownership (function 2). From then on UEFI refuses
 * mailbox calls and this driver is the only path to the firmware.
 *
 * The ACPI Time and Alarm Device reaches the RTC through operation region
 * space 0x80 on this device: a command DWORD (1 get, 2 set), a status DWORD
 * (0 success, all-ones failure) and the 16-byte ACPI real-time buffer. This
 * driver serves that region, so acpi-tad provides the RTC unchanged. Other
 * firmware clients, such as cpufreq, bind to auxiliary devices it creates
 * and call rpi_acpi_fw_property().
 *
 * The mainline devicetree stack (bcm2835-mailbox, raspberrypi-firmware) is
 * built on OF nodes throughout and doesn't bind here.
 */

#include <linux/acpi.h>
#include <linux/auxiliary_bus.h>
#include <linux/build_bug.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/gfp.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/limits.h>
#include <linux/mm.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/platform_device.h>
#include <linux/rtc.h>
#include <linux/sizes.h>
#include <linux/types.h>
#include <linux/uuid.h>

#include <soc/bcm2835/raspberrypi-acpi.h>
#include <soc/bcm2835/raspberrypi-firmware.h>

/* BCM2835-style mailbox: replies on mailbox 0, requests on mailbox 1. */
#define MAIL0_RD		0x00
#define MAIL0_STA		0x18
#define MAIL1_WRT		0x20
#define MAIL1_STA		0x38
#define MAIL_FULL		BIT(31)
#define MAIL_EMPTY		BIT(30)
#define MBOX_CHAN_PROPERTY	8
#define MBOX_CHAN_MASK		0xf

/* Words of a one-tag request: size, status, tag header (3), end tag. */
#define RPI_ACPI_MSG_OVERHEAD	(6 * sizeof(u32))
#define RPI_ACPI_TAG_RESPONSE	BIT(31)

#define RPI_ACPI_DSM_REV		1
#define RPI_ACPI_DSM_HANDOFF		2
#define RPI_ACPI_DSM_CONTRACT		3
#define RPI_ACPI_HANDOFF_OK		0
#define RPI_ACPI_HANDOFF_BUSY		1
#define RPI_ACPI_HANDOFF_TRIES		5

/* _DSM function 3: the RTC region and DMA window the firmware describes. */
#define RPI_ACPI_CONTRACT_VERSION	1
#define RPI_ACPI_RTC_SPACE		0x80
#define RPI_ACPI_RTC_REGION_BYTES	24

/* The RTC region's commands, and the PMIC RTC register holding the time. */
#define RPI_ACPI_RTC_GET		1
#define RPI_ACPI_RTC_SET		2
#define RPI_ACPI_RTC_FAILED		U32_MAX
#define RPI_RTC_REG_TIME		0

#define RPI_ACPI_TZ_UNSPECIFIED	0x07ff

static const guid_t rpi_acpi_dsm_guid =
	GUID_INIT(0xa95b0d30, 0x818e, 0x4a96,
		  0xa4, 0x7b, 0x72, 0x6d, 0x07, 0x23, 0x05, 0x02);

/* The ACPI real-time buffer _GRT returns and _SRT takes. */
struct rpi_acpi_rt {
	u16 year;
	u8 month;
	u8 day;
	u8 hour;
	u8 minute;
	u8 second;
	u8 valid;
	u16 msec;
	s16 tz;
	u8 daylight;
	u8 pad[3];
} __packed;
static_assert(sizeof(struct rpi_acpi_rt) == 16);

/* CPU memory [cpu_base, cpu_base + size) is VideoCore address vc_base. */
struct rpi_acpi_window {
	u64 cpu_base;
	u64 vc_base;
	u64 size;
};

struct rpi_acpi_fw {
	struct device *dev;
	acpi_handle handle;
	void __iomem *mbox;
	struct rpi_acpi_window win;

	/* Serialises transactions and guards owned and the buffer. */
	struct mutex lock;
	bool owned;
	struct page *page;
	u32 *buf;
	dma_addr_t dma;
	u32 bus;

	/*
	 * The RTC region as AML last wrote it: command, status, time.
	 * The region's only user is a Serialized method, so AML never
	 * accesses it concurrently.
	 */
	u32 region[RPI_ACPI_RTC_REGION_BYTES / sizeof(u32)];
};

/*
 * The PMIC counts UTC seconds in 32 bits. The time zone and daylight fields
 * are ignored: acpi-tad always passes an unspecified zone, and the kernel
 * keeps the RTC in UTC.
 */
static int rpi_acpi_rt_to_secs(const struct rpi_acpi_rt *rt, u32 *secs)
{
	struct rtc_time tm = {
		.tm_year = rt->year - 1900,
		.tm_mon = rt->month - 1,
		.tm_mday = rt->day,
		.tm_hour = rt->hour,
		.tm_min = rt->minute,
		.tm_sec = rt->second,
	};
	time64_t t;

	if (rt->year < 1970)
		return -ERANGE;
	if (rtc_valid_tm(&tm))
		return -EINVAL;

	t = rtc_tm_to_time64(&tm);
	if (t > U32_MAX)
		return -ERANGE;

	*secs = t;
	return 0;
}

static void rpi_acpi_secs_to_rt(u32 secs, struct rpi_acpi_rt *rt)
{
	struct rtc_time tm;

	rtc_time64_to_tm(secs, &tm);
	*rt = (struct rpi_acpi_rt) {
		.year = tm.tm_year + 1900,
		.month = tm.tm_mon + 1,
		.day = tm.tm_mday,
		.hour = tm.tm_hour,
		.minute = tm.tm_min,
		.second = tm.tm_sec,
		.valid = 1,
		.tz = RPI_ACPI_TZ_UNSPECIFIED,
	};
}

/*
 * _DSM function 3: {version, region space, region bytes, CPU base,
 * VideoCore base, window bytes}. The window must fit the 32-bit
 * VideoCore bus.
 */
static int rpi_acpi_parse_contract(const union acpi_object *obj,
				   struct rpi_acpi_window *w)
{
	u64 v[6];
	int i;

	if (!obj || obj->type != ACPI_TYPE_PACKAGE ||
	    obj->package.count < ARRAY_SIZE(v))
		return -EINVAL;

	for (i = 0; i < ARRAY_SIZE(v); i++) {
		const union acpi_object *el = &obj->package.elements[i];

		if (el->type != ACPI_TYPE_INTEGER)
			return -EINVAL;
		v[i] = el->integer.value;
	}

	if (v[0] != RPI_ACPI_CONTRACT_VERSION || v[1] != RPI_ACPI_RTC_SPACE ||
	    v[2] < RPI_ACPI_RTC_REGION_BYTES || !v[5] ||
	    v[4] > SZ_4G || v[5] > SZ_4G - v[4])
		return -EINVAL;

	w->cpu_base = v[3];
	w->vc_base = v[4];
	w->size = v[5];
	return 0;
}

/* The VideoCore's address of [phys, phys + len), if the window covers it. */
static int rpi_acpi_bus_addr(const struct rpi_acpi_window *w, phys_addr_t phys,
			     size_t len, u32 *bus)
{
	if (phys < w->cpu_base || len > w->size ||
	    phys - w->cpu_base > w->size - len)
		return -ERANGE;

	*bus = phys - w->cpu_base + w->vc_base;
	return 0;
}

/*
 * The VideoCore address of a buffer at phys, mapped at dma. Always derived
 * from the physical address, so a page outside the window is refused even
 * when its address looks like a VideoCore one; a kernel that translated
 * through _DMA has to agree with the window.
 */
static int rpi_acpi_buffer_bus(const struct rpi_acpi_window *w, phys_addr_t phys,
			       dma_addr_t dma, size_t len, u32 *bus)
{
	u32 addr;
	int ret;

	ret = rpi_acpi_bus_addr(w, phys, len, &addr);
	if (ret)
		return ret;
	if (dma != phys && dma != addr)
		return -ERANGE;

	*bus = addr;
	return 0;
}

static int rpi_acpi_transaction(struct rpi_acpi_fw *fw)
{
	u32 stat, msg;
	int i, ret;

	lockdep_assert_held(&fw->lock);

	/* A reply to a request that timed out earlier may still be queued. */
	for (i = 0; i < 16 && !(readl(fw->mbox + MAIL0_STA) & MAIL_EMPTY); i++)
		readl(fw->mbox + MAIL0_RD);

	dma_sync_single_for_device(fw->dev, fw->dma, PAGE_SIZE, DMA_BIDIRECTIONAL);

	ret = readl_poll_timeout(fw->mbox + MAIL1_STA, stat, !(stat & MAIL_FULL),
				 10, 10 * USEC_PER_MSEC);
	if (ret)
		return ret;

	writel((fw->bus & ~MBOX_CHAN_MASK) | MBOX_CHAN_PROPERTY,
	       fw->mbox + MAIL1_WRT);

	ret = readl_poll_timeout(fw->mbox + MAIL0_STA, stat, !(stat & MAIL_EMPTY),
				 10, 100 * USEC_PER_MSEC);
	dma_sync_single_for_cpu(fw->dev, fw->dma, PAGE_SIZE, DMA_BIDIRECTIONAL);
	if (ret)
		return ret;

	msg = readl(fw->mbox + MAIL0_RD);
	if ((msg & MBOX_CHAN_MASK) != MBOX_CHAN_PROPERTY)
		return -EIO;

	return 0;
}

/**
 * rpi_acpi_fw_property() - Submit one firmware property tag
 * @fw:		The mailbox, from rpi_acpi_fw_get().
 * @tag:	One of enum rpi_firmware_property_tag.
 * @data:	Tag value buffer, sent and replaced by the firmware's answer.
 * @len:	Size of @data in bytes, a multiple of 4.
 *
 * Like rpi_firmware_property(), for the ACPI mailbox. Sleeps.
 *
 * Return: 0, -ENODEV if the driver doesn't own the mailbox, -EINVAL for a
 * bad length, -ETIMEDOUT, or -EIO if the firmware didn't answer the tag.
 */
int rpi_acpi_fw_property(struct rpi_acpi_fw *fw, u32 tag, void *data, size_t len)
{
	u32 size = RPI_ACPI_MSG_OVERHEAD + len;
	u32 *buf = fw->buf;
	int ret;

	if (len % sizeof(u32) || size > PAGE_SIZE)
		return -EINVAL;

	mutex_lock(&fw->lock);
	if (!fw->owned) {
		ret = -ENODEV;
		goto unlock;
	}

	buf[0] = size;
	buf[1] = RPI_FIRMWARE_STATUS_REQUEST;
	buf[2] = tag;
	buf[3] = len;
	buf[4] = 0;
	memcpy(&buf[5], data, len);
	buf[5 + len / sizeof(u32)] = RPI_FIRMWARE_PROPERTY_END;

	ret = rpi_acpi_transaction(fw);
	if (!ret && (buf[1] != RPI_FIRMWARE_STATUS_SUCCESS ||
		     !(buf[4] & RPI_ACPI_TAG_RESPONSE)))
		ret = -EIO;
	if (!ret)
		memcpy(data, &buf[5], len);
	else
		dev_err_ratelimited(fw->dev,
				    "tag %#x failed: %d (status %#x, tag response %#x)\n",
				    tag, ret, buf[1], buf[4]);
unlock:
	mutex_unlock(&fw->lock);
	return ret;
}
EXPORT_SYMBOL_NS_GPL(rpi_acpi_fw_property, "RASPBERRYPI_ACPI");

/**
 * rpi_acpi_fw_get() - The mailbox behind a client's auxiliary device
 * @adev:	An auxiliary device this driver created.
 *
 * Return: the mailbox, valid while the client stays bound.
 */
struct rpi_acpi_fw *rpi_acpi_fw_get(struct auxiliary_device *adev)
{
	return dev_get_drvdata(adev->dev.parent);
}
EXPORT_SYMBOL_NS_GPL(rpi_acpi_fw_get, "RASPBERRYPI_ACPI");

static int rpi_acpi_rtc_get(struct rpi_acpi_fw *fw, struct rpi_acpi_rt *rt)
{
	u32 reg[2] = { RPI_RTC_REG_TIME, 0 };
	int ret;

	ret = rpi_acpi_fw_property(fw, RPI_FIRMWARE_GET_RTC_REG, reg, sizeof(reg));
	if (ret)
		return ret;

	rpi_acpi_secs_to_rt(reg[1], rt);
	return 0;
}

static int rpi_acpi_rtc_set(struct rpi_acpi_fw *fw, const struct rpi_acpi_rt *rt)
{
	u32 reg[2] = { RPI_RTC_REG_TIME, 0 };
	int ret;

	ret = rpi_acpi_rt_to_secs(rt, &reg[1]);
	if (ret)
		return ret;

	return rpi_acpi_fw_property(fw, RPI_FIRMWARE_SET_RTC_REG, reg, sizeof(reg));
}

/* AML has staged the time (for a set) and written the command DWORD. */
static void rpi_acpi_rtc_command(struct rpi_acpi_fw *fw, u32 command)
{
	struct rpi_acpi_rt rt = { };
	int ret;

	switch (command) {
	case RPI_ACPI_RTC_GET:
		ret = rpi_acpi_rtc_get(fw, &rt);
		/* On failure the zeroed buffer reads as Valid = 0. */
		memcpy(&fw->region[2], &rt, sizeof(rt));
		break;
	case RPI_ACPI_RTC_SET:
		memcpy(&rt, &fw->region[2], sizeof(rt));
		ret = rpi_acpi_rtc_set(fw, &rt);
		break;
	default:
		ret = -EINVAL;
		break;
	}

	fw->region[1] = ret ? RPI_ACPI_RTC_FAILED : 0;
}

static acpi_status rpi_acpi_rtc_region(u32 function, acpi_physical_address addr,
				       u32 bits, u64 *value, void *handler_context,
				       void *region_context)
{
	struct rpi_acpi_fw *fw = handler_context;
	unsigned int i = addr / sizeof(u32);

	if (bits != 32 || addr % sizeof(u32) || addr >= RPI_ACPI_RTC_REGION_BYTES)
		return AE_BAD_PARAMETER;

	if ((function & ACPI_IO_MASK) == ACPI_READ) {
		*value = fw->region[i];
		return AE_OK;
	}

	fw->region[i] = *value;
	if (i == 0)
		rpi_acpi_rtc_command(fw, *value);

	return AE_OK;
}

static void rpi_acpi_remove_region(void *data)
{
	struct rpi_acpi_fw *fw = data;

	acpi_remove_address_space_handler(fw->handle, RPI_ACPI_RTC_SPACE,
					  rpi_acpi_rtc_region);

	/*
	 * ACPICA doesn't wait for a region access already in the handler.
	 * Let its transaction finish before the buffer goes, and refuse any
	 * after.
	 */
	mutex_lock(&fw->lock);
	fw->owned = false;
	mutex_unlock(&fw->lock);
}

static void rpi_acpi_free_buffer(void *data)
{
	struct rpi_acpi_fw *fw = data;

	dma_unmap_single(fw->dev, fw->dma, PAGE_SIZE, DMA_BIDIRECTIONAL);
	free_contig_range(page_to_pfn(fw->page), 1);
}

/*
 * The request buffer has to be inside the firmware's DMA window (the first
 * GiB). The DMA zone spans 4 GiB here, so take the lowest free page:
 * alloc_contig_pages() scans a zone upwards from its start.
 */
static int rpi_acpi_alloc_buffer(struct rpi_acpi_fw *fw)
{
	const struct rpi_acpi_window *w = &fw->win;
	int ret;

	fw->page = alloc_contig_pages(1, GFP_KERNEL | GFP_DMA | __GFP_ZERO,
				      numa_node_id(), NULL);
	if (!fw->page)
		return -ENOMEM;
	fw->buf = page_address(fw->page);

	fw->dma = dma_map_single(fw->dev, fw->buf, PAGE_SIZE, DMA_BIDIRECTIONAL);
	ret = dma_mapping_error(fw->dev, fw->dma);
	if (ret) {
		free_contig_range(page_to_pfn(fw->page), 1);
		return ret;
	}

	ret = rpi_acpi_buffer_bus(w, page_to_phys(fw->page), fw->dma, PAGE_SIZE,
				  &fw->bus);
	if (ret) {
		dev_err(fw->dev, "no page inside the firmware's DMA window (got %pad)\n",
			&fw->dma);
		rpi_acpi_free_buffer(fw);
		return ret;
	}

	return devm_add_action_or_reset(fw->dev, rpi_acpi_free_buffer, fw);
}

/*
 * Ownership is one-way: there is no release before reboot, and a failed
 * request is final too. Asking again after a successful handoff (a rebind)
 * succeeds.
 */
static u64 rpi_acpi_request_ownership(struct rpi_acpi_fw *fw)
{
	union acpi_object *obj;
	u64 result;
	int i;

	for (i = 0; ; i++) {
		obj = acpi_evaluate_dsm_typed(fw->handle, &rpi_acpi_dsm_guid,
					      RPI_ACPI_DSM_REV, RPI_ACPI_DSM_HANDOFF,
					      NULL, ACPI_TYPE_INTEGER);
		result = obj ? obj->integer.value : U64_MAX;
		ACPI_FREE(obj);

		if (result != RPI_ACPI_HANDOFF_BUSY || i == RPI_ACPI_HANDOFF_TRIES - 1)
			return result;
		fsleep(10 * USEC_PER_MSEC);
	}
}

static int rpi_acpi_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct auxiliary_device *adev;
	struct rpi_acpi_fw *fw;
	union acpi_object *obj;
	acpi_status status;
	u64 result;
	int ret;

	fw = devm_kzalloc(dev, sizeof(*fw), GFP_KERNEL);
	if (!fw)
		return -ENOMEM;
	fw->dev = dev;
	fw->handle = ACPI_HANDLE(dev);
	ret = devm_mutex_init(dev, &fw->lock);
	if (ret)
		return ret;
	platform_set_drvdata(pdev, fw);

	if (!acpi_check_dsm(fw->handle, &rpi_acpi_dsm_guid, RPI_ACPI_DSM_REV,
			    BIT(1) | BIT(RPI_ACPI_DSM_HANDOFF) |
			    BIT(RPI_ACPI_DSM_CONTRACT)))
		return dev_err_probe(dev, -ENODEV, "no mailbox handoff _DSM\n");

	obj = acpi_evaluate_dsm_typed(fw->handle, &rpi_acpi_dsm_guid,
				      RPI_ACPI_DSM_REV, RPI_ACPI_DSM_CONTRACT,
				      NULL, ACPI_TYPE_PACKAGE);
	ret = rpi_acpi_parse_contract(obj, &fw->win);
	ACPI_FREE(obj);
	if (ret)
		return dev_err_probe(dev, -ENODEV, "unsupported mailbox contract\n");

	fw->mbox = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(fw->mbox))
		return PTR_ERR(fw->mbox);

	/* The kernel rejects a DMA mask narrower than its DMA zone. */
	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return dev_err_probe(dev, ret, "no 32-bit DMA mask\n");

	ret = rpi_acpi_alloc_buffer(fw);
	if (ret)
		return ret;

	/* The RTC has to be served before ownership is requested. */
	status = acpi_install_address_space_handler(fw->handle, RPI_ACPI_RTC_SPACE,
						    rpi_acpi_rtc_region, NULL, fw);
	if (ACPI_FAILURE(status))
		return dev_err_probe(dev, -ENODEV, "cannot serve the RTC region: %s\n",
				     acpi_format_exception(status));
	ret = devm_add_action_or_reset(dev, rpi_acpi_remove_region, fw);
	if (ret)
		return ret;

	result = rpi_acpi_request_ownership(fw);
	if (result != RPI_ACPI_HANDOFF_OK) {
		/* Stay bound: the region keeps answering, with failures. */
		dev_err(dev, "firmware refused the mailbox handoff (%#llx): no RTC or cpufreq\n",
			result);
		return 0;
	}

	mutex_lock(&fw->lock);
	fw->owned = true;
	mutex_unlock(&fw->lock);

	/* RTC0 waits for this device (_DEP). */
	acpi_dev_clear_dependencies(ACPI_COMPANION(dev));

	adev = devm_auxiliary_device_create(dev, "cpufreq", NULL);
	if (!adev)
		dev_warn(dev, "cannot create the cpufreq device\n");

	dev_info(dev, "took over the VideoCore mailbox (buffer at %#x)\n", fw->bus);
	return 0;
}

static const struct acpi_device_id rpi_acpi_ids[] = {
	{ "RPI1012" },
	{ }
};
MODULE_DEVICE_TABLE(acpi, rpi_acpi_ids);

static struct platform_driver rpi_acpi_driver = {
	.probe = rpi_acpi_probe,
	.driver = {
		.name = "raspberrypi-acpi",
		.acpi_match_table = rpi_acpi_ids,
	},
};
module_platform_driver(rpi_acpi_driver);

MODULE_DESCRIPTION("Raspberry Pi firmware mailbox on ACPI systems");
MODULE_LICENSE("GPL");

#ifdef CONFIG_RASPBERRYPI_FIRMWARE_ACPI_KUNIT_TEST
#include "raspberrypi-acpi-test.c"
#endif
