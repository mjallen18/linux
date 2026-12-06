// SPDX-License-Identifier: GPL-2.0
/*
 * KUnit tests for the Raspberry Pi firmware mailbox driver's conversions:
 * the ACPI real-time buffer, the _DSM contract package and the VideoCore
 * bus address. Included by raspberrypi-acpi.c to reach its static helpers.
 */

#include <kunit/test.h>

static const struct rpi_acpi_rt rt_epoch = {
	.year = 1970, .month = 1, .day = 1,
};

static const struct rpi_acpi_rt rt_u32_max = {
	.year = 2106, .month = 2, .day = 7, .hour = 6, .minute = 28, .second = 15,
};

static const struct rpi_acpi_rt rt_2024 = {
	.year = 2024, .month = 12, .day = 6, .hour = 16,
};

static void expect_rt(struct kunit *test, const struct rpi_acpi_rt *want,
		      u32 secs)
{
	struct rpi_acpi_rt rt;

	memset(&rt, 0xa5, sizeof(rt));
	rpi_acpi_secs_to_rt(secs, &rt);
	KUNIT_EXPECT_EQ(test, rt.year, want->year);
	KUNIT_EXPECT_EQ(test, rt.month, want->month);
	KUNIT_EXPECT_EQ(test, rt.day, want->day);
	KUNIT_EXPECT_EQ(test, rt.hour, want->hour);
	KUNIT_EXPECT_EQ(test, rt.minute, want->minute);
	KUNIT_EXPECT_EQ(test, rt.second, want->second);
	KUNIT_EXPECT_EQ(test, rt.valid, 1);
	KUNIT_EXPECT_EQ(test, rt.msec, 0);
	KUNIT_EXPECT_EQ(test, rt.tz, RPI_ACPI_TZ_UNSPECIFIED);
	KUNIT_EXPECT_EQ(test, rt.daylight, 0);
}

static void expect_secs(struct kunit *test, const struct rpi_acpi_rt *rt,
			u32 want)
{
	u32 secs = 0;

	KUNIT_EXPECT_EQ(test, rpi_acpi_rt_to_secs(rt, &secs), 0);
	KUNIT_EXPECT_EQ(test, secs, want);
}

static void rt_roundtrip(struct kunit *test)
{
	expect_rt(test, &rt_epoch, 0);
	expect_rt(test, &rt_u32_max, U32_MAX);
	expect_rt(test, &rt_2024, 1733500800);

	expect_secs(test, &rt_epoch, 0);
	expect_secs(test, &rt_u32_max, U32_MAX);
	expect_secs(test, &rt_2024, 1733500800);
}

static void expect_rejected(struct kunit *test, const struct rpi_acpi_rt *rt,
			    int err)
{
	u32 secs = 42;

	KUNIT_EXPECT_EQ(test, rpi_acpi_rt_to_secs(rt, &secs), err);
	KUNIT_EXPECT_EQ(test, secs, 42);
}

static void rt_rejects(struct kunit *test)
{
	struct rpi_acpi_rt rt;

	rt = rt_2024;
	rt.month = 13;
	expect_rejected(test, &rt, -EINVAL);

	rt = (struct rpi_acpi_rt){ .year = 2025, .month = 2, .day = 29 };
	expect_rejected(test, &rt, -EINVAL);

	rt = rt_2024;
	rt.hour = 24;
	expect_rejected(test, &rt, -EINVAL);

	rt = (struct rpi_acpi_rt){ .year = 1969, .month = 12, .day = 31,
				   .hour = 23, .minute = 59, .second = 59 };
	expect_rejected(test, &rt, -ERANGE);

	rt = rt_u32_max;
	rt.second = 16;
	expect_rejected(test, &rt, -ERANGE);
}

static void rt_ignores_zone(struct kunit *test)
{
	struct rpi_acpi_rt rt = rt_2024;

	rt.tz = 60;
	rt.daylight = 1;
	expect_secs(test, &rt, 1733500800);
}

/* A package of integers, as _DSM function 3 returns it. */
struct contract {
	union acpi_object pkg;
	union acpi_object el[6];
};

static void contract_init(struct contract *c, const u64 *vals, int n)
{
	int i;

	for (i = 0; i < n; i++) {
		c->el[i].type = ACPI_TYPE_INTEGER;
		c->el[i].integer.value = vals[i];
	}
	c->pkg.type = ACPI_TYPE_PACKAGE;
	c->pkg.package.count = n;
	c->pkg.package.elements = c->el;
}

static const u64 contract_v1[] = { 1, 0x80, 24, 0, 0xc0000000, 0x40000000 };

static void contract_ok(struct kunit *test)
{
	struct rpi_acpi_window w = { };
	struct contract c;

	contract_init(&c, contract_v1, 6);
	KUNIT_ASSERT_EQ(test, rpi_acpi_parse_contract(&c.pkg, &w), 0);
	KUNIT_EXPECT_EQ(test, w.cpu_base, 0);
	KUNIT_EXPECT_EQ(test, w.vc_base, 0xc0000000);
	KUNIT_EXPECT_EQ(test, w.size, 0x40000000);
}

static void expect_contract_rejected(struct kunit *test, int index, u64 value)
{
	struct rpi_acpi_window w = { };
	u64 vals[6];
	struct contract c;

	memcpy(vals, contract_v1, sizeof(vals));
	vals[index] = value;
	contract_init(&c, vals, 6);
	KUNIT_EXPECT_EQ_MSG(test, rpi_acpi_parse_contract(&c.pkg, &w), -EINVAL,
			    "element %d = %#llx", index, value);
}

static void contract_rejects(struct kunit *test)
{
	struct rpi_acpi_window w = { };
	struct contract c;
	u64 vals[6];

	expect_contract_rejected(test, 0, 2);		/* version */
	expect_contract_rejected(test, 1, 0x81);	/* address space */
	expect_contract_rejected(test, 2, 16);		/* region bytes */
	expect_contract_rejected(test, 5, 0);		/* window size */

	/* A window running past the 32-bit VideoCore bus. */
	memcpy(vals, contract_v1, sizeof(vals));
	vals[4] = 0xf0000000;
	contract_init(&c, vals, 6);
	KUNIT_EXPECT_EQ(test, rpi_acpi_parse_contract(&c.pkg, &w), -EINVAL);

	/* Too few elements. */
	contract_init(&c, contract_v1, 5);
	KUNIT_EXPECT_EQ(test, rpi_acpi_parse_contract(&c.pkg, &w), -EINVAL);

	/* A string where an integer belongs. */
	contract_init(&c, contract_v1, 6);
	c.el[3].type = ACPI_TYPE_STRING;
	c.el[3].string.length = 0;
	c.el[3].string.pointer = "";
	KUNIT_EXPECT_EQ(test, rpi_acpi_parse_contract(&c.pkg, &w), -EINVAL);

	/* Not a package at all. */
	c.pkg.type = ACPI_TYPE_INTEGER;
	KUNIT_EXPECT_EQ(test, rpi_acpi_parse_contract(&c.pkg, &w), -EINVAL);
}

static void bus_addr(struct kunit *test)
{
	const struct rpi_acpi_window w = {
		.cpu_base = 0, .vc_base = 0xc0000000, .size = 0x40000000,
	};
	u32 bus = 0;

	KUNIT_EXPECT_EQ(test, rpi_acpi_bus_addr(&w, 0x1000, 4096, &bus), 0);
	KUNIT_EXPECT_EQ(test, bus, 0xc0001000);
	KUNIT_EXPECT_EQ(test, rpi_acpi_bus_addr(&w, 0x3ffff000, 4096, &bus), 0);
	KUNIT_EXPECT_EQ(test, bus, 0xfffff000);

	bus = 42;
	KUNIT_EXPECT_EQ(test, rpi_acpi_bus_addr(&w, 0x40000000, 1, &bus), -ERANGE);
	KUNIT_EXPECT_EQ(test, rpi_acpi_bus_addr(&w, 0x3ffff800, 4096, &bus), -ERANGE);
	KUNIT_EXPECT_EQ(test, bus, 42);
}

static void buffer_bus(struct kunit *test)
{
	const struct rpi_acpi_window w = {
		.cpu_base = 0, .vc_base = 0xc0000000, .size = 0x40000000,
	};
	u32 bus = 42;

	/* No translation by the kernel: bus address from the window. */
	KUNIT_EXPECT_EQ(test, rpi_acpi_buffer_bus(&w, 0x1000, 0x1000, 4096, &bus), 0);
	KUNIT_EXPECT_EQ(test, bus, 0xc0001000);

	/* The kernel translated through _DMA: same answer. */
	bus = 42;
	KUNIT_EXPECT_EQ(test, rpi_acpi_buffer_bus(&w, 0x1000, 0xc0001000, 4096, &bus), 0);
	KUNIT_EXPECT_EQ(test, bus, 0xc0001000);

	/* A page above the window, even where it looks like a VideoCore address. */
	bus = 42;
	KUNIT_EXPECT_EQ(test, rpi_acpi_buffer_bus(&w, 0xc0001000, 0xc0001000, 4096, &bus),
			-ERANGE);
	KUNIT_EXPECT_EQ(test, rpi_acpi_buffer_bus(&w, 0x40000000, 0x40000000, 4096, &bus),
			-ERANGE);

	/* A translation that disagrees with the window. */
	KUNIT_EXPECT_EQ(test, rpi_acpi_buffer_bus(&w, 0x1000, 0x2000, 4096, &bus), -ERANGE);
	KUNIT_EXPECT_EQ(test, bus, 42);

	/* A window smaller than the buffer. */
	{
		const struct rpi_acpi_window tiny = {
			.cpu_base = 0, .vc_base = 0xc0000000, .size = 0x1000,
		};

		KUNIT_EXPECT_EQ(test, rpi_acpi_buffer_bus(&tiny, 0, 0, 0x4000, &bus),
				-ERANGE);
	}
}

static struct kunit_case rpi_acpi_cases[] = {
	KUNIT_CASE(rt_roundtrip),
	KUNIT_CASE(rt_rejects),
	KUNIT_CASE(rt_ignores_zone),
	KUNIT_CASE(contract_ok),
	KUNIT_CASE(contract_rejects),
	KUNIT_CASE(bus_addr),
	KUNIT_CASE(buffer_bus),
	{ }
};

static struct kunit_suite rpi_acpi_suite = {
	.name = "raspberrypi-acpi",
	.test_cases = rpi_acpi_cases,
};

kunit_test_suite(rpi_acpi_suite);
