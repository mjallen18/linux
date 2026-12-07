// SPDX-License-Identifier: GPL-2.0-only
/*
 * KUnit tests for the line numbering gpio-brcmstb gives a firmware node
 * that is not a devicetree one: line = bank * 32 + bit, valid only below
 * the bank's width. Included by gpio-brcmstb.c to reach its static helper.
 */

#include <kunit/test.h>

/* The two BCM2712 GPIO blocks of a Raspberry Pi 5. */
static const u32 gio_widths[] = { 32, 22 };
static const u32 gio_aon_widths[] = { 17, 6 };
/* A block whose first bank is empty. */
static const u32 hole_widths[] = { 0, 8 };

static void line_valid_full_bank(struct kunit *test)
{
	KUNIT_EXPECT_TRUE(test, brcmstb_gpio_line_valid(gio_widths, 2, 0));
	KUNIT_EXPECT_TRUE(test, brcmstb_gpio_line_valid(gio_widths, 2, 29));
	KUNIT_EXPECT_TRUE(test, brcmstb_gpio_line_valid(gio_widths, 2, 31));
	KUNIT_EXPECT_TRUE(test, brcmstb_gpio_line_valid(gio_widths, 2, 32));
	KUNIT_EXPECT_TRUE(test, brcmstb_gpio_line_valid(gio_widths, 2, 53));
	KUNIT_EXPECT_FALSE(test, brcmstb_gpio_line_valid(gio_widths, 2, 54));
	KUNIT_EXPECT_FALSE(test, brcmstb_gpio_line_valid(gio_widths, 2, 63));
}

static void line_valid_partial_banks(struct kunit *test)
{
	KUNIT_EXPECT_TRUE(test, brcmstb_gpio_line_valid(gio_aon_widths, 2, 16));
	KUNIT_EXPECT_FALSE(test, brcmstb_gpio_line_valid(gio_aon_widths, 2, 17));
	KUNIT_EXPECT_FALSE(test, brcmstb_gpio_line_valid(gio_aon_widths, 2, 31));
	KUNIT_EXPECT_TRUE(test, brcmstb_gpio_line_valid(gio_aon_widths, 2, 32));
	KUNIT_EXPECT_TRUE(test, brcmstb_gpio_line_valid(gio_aon_widths, 2, 37));
	KUNIT_EXPECT_FALSE(test, brcmstb_gpio_line_valid(gio_aon_widths, 2, 38));
}

static void line_valid_out_of_range(struct kunit *test)
{
	KUNIT_EXPECT_FALSE(test, brcmstb_gpio_line_valid(gio_widths, 2, 64));
	KUNIT_EXPECT_FALSE(test, brcmstb_gpio_line_valid(gio_widths, 2, UINT_MAX));
	KUNIT_EXPECT_FALSE(test, brcmstb_gpio_line_valid(gio_widths, 0, 0));
}

static void line_valid_empty_bank(struct kunit *test)
{
	KUNIT_EXPECT_FALSE(test, brcmstb_gpio_line_valid(hole_widths, 2, 0));
	KUNIT_EXPECT_TRUE(test, brcmstb_gpio_line_valid(hole_widths, 2, 32));
	KUNIT_EXPECT_FALSE(test, brcmstb_gpio_line_valid(hole_widths, 2, 40));
}

static struct kunit_case brcmstb_gpio_cases[] = {
	KUNIT_CASE(line_valid_full_bank),
	KUNIT_CASE(line_valid_partial_banks),
	KUNIT_CASE(line_valid_out_of_range),
	KUNIT_CASE(line_valid_empty_bank),
	{ }
};

static struct kunit_suite brcmstb_gpio_suite = {
	.name = "gpio-brcmstb",
	.test_cases = brcmstb_gpio_cases,
};

kunit_test_suite(brcmstb_gpio_suite);
