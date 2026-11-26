// SPDX-License-Identifier: GPL-2.0
/*
 * ov13850 driver
 *
 * Copyright (C) 2017 Fuzhou Rockchip Electronics Co., Ltd.
 * Copyright (C) 2026 Amin Gattout
 *
 * Based on the ov4689 driver:
 * Copyright (C) 2022, 2024 Mikhail Rudenko
 */

#include <linux/array_size.h>
#include <linux/bits.h>
#include <linux/clk.h>
#include <linux/container_of.h>
#include <linux/delay.h>
#include <linux/device/devres.h>
#include <linux/err.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/math64.h>
#include <linux/module.h>
#include <linux/pm_runtime.h>
#include <linux/regulator/consumer.h>
#include <linux/types.h>
#include <linux/units.h>

#include <media/v4l2-cci.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-fwnode.h>
#include <media/v4l2-mediabus.h>
#include <media/v4l2-subdev.h>

#define OV13850_REG_CTRL_MODE		CCI_REG8(0x0100)
#define OV13850_MODE_SW_STANDBY		0x0
#define OV13850_MODE_STREAMING		BIT(0)

#define OV13850_REG_SOFTWARE_RST	CCI_REG8(0x0103)
#define OV13850_SOFTWARE_RST		BIT(0)

#define OV13850_REG_PLL1_PREDIV		CCI_REG8(0x0300)
#define OV13850_REG_PLL1_DIVP		CCI_REG16(0x0301)
#define OV13850_REG_PLL1_DIVM		CCI_REG8(0x0303)
#define OV13850_REG_PLL1_DIV_MIPI	CCI_REG8(0x0304)
#define OV13850_PLL1_DIV_MIPI_8		0x03
#define OV13850_REG_PLL1_PREDIVP	CCI_REG8(0x030a)

#define OV13850_REG_CHIP_ID		CCI_REG16(0x300a)
#define OV13850_CHIP_ID			0xd850

#define OV13850_REG_CHIP_REVISION	CCI_REG8(0x302a)
#define OV13850_CHIP_REVISION_R2A	0xb2

#define OV13850_REG_EXPOSURE		CCI_REG24(0x3500)
#define OV13850_EXPOSURE_MIN		4
#define OV13850_EXPOSURE_STEP		1
#define OV13850_EXPOSURE_MARGIN		16
#define OV13850_EXPOSURE_DEFAULT	1536

/* Real gain format, the 4 least significant bits are the fractional part */
#define OV13850_REG_GAIN		CCI_REG16(0x350a)
#define OV13850_GAIN_MIN		0x10
#define OV13850_GAIN_MAX		0xf8
#define OV13850_GAIN_STEP		1
#define OV13850_GAIN_DEFAULT		0x10

#define OV13850_REG_PLL2_PREDIV		CCI_REG8(0x3611)
#define OV13850_PLL2_CP_DEFAULT		0x10
#define OV13850_PLL2_PREDIVP_SHIFT	3
#define OV13850_REG_PLL2_SYS_DIV	CCI_REG8(0x3612)
#define OV13850_PLL2_DIVS_SHIFT		4
#define OV13850_REG_PLL2_DIV_SRAM_DAC	CCI_REG8(0x3613)
#define OV13850_PLL2_DIV_SRAM_DAC_4	0x33
#define OV13850_REG_PLL2_DIVP_L		CCI_REG8(0x3614)
#define OV13850_REG_PLL2_DIVP_H		CCI_REG8(0x3615)
#define OV13850_PLL2_PUMP_DIV		0x0c

#define OV13850_REG_H_CROP_START	CCI_REG16(0x3800)
#define OV13850_REG_V_CROP_START	CCI_REG16(0x3802)
#define OV13850_REG_H_CROP_END		CCI_REG16(0x3804)
#define OV13850_REG_V_CROP_END		CCI_REG16(0x3806)
#define OV13850_REG_H_OUTPUT_SIZE	CCI_REG16(0x3808)
#define OV13850_REG_V_OUTPUT_SIZE	CCI_REG16(0x380a)

#define OV13850_REG_HTS			CCI_REG16(0x380c)
#define OV13850_HTS			4800

#define OV13850_REG_VTS			CCI_REG16(0x380e)
#define OV13850_VTS_DEFAULT		3328
#define OV13850_VTS_MAX			0x7fff

#define OV13850_REG_H_WIN_OFF		CCI_REG16(0x3810)
#define OV13850_REG_V_WIN_OFF		CCI_REG16(0x3812)

#define OV13850_REG_FORMAT0		CCI_REG8(0x3820) /* Vertical */
#define OV13850_FORMAT0_VFLIP		BIT(2)
#define OV13850_REG_FORMAT1		CCI_REG8(0x3821) /* Horizontal */
#define OV13850_FORMAT1_MIRROR		BIT(2)

#define OV13850_REG_MIPI_PCLK_PERIOD	CCI_REG8(0x4837)

#define OV13850_REG_TEST_PATTERN	CCI_REG8(0x5e00)
#define OV13850_TEST_PATTERN_ENABLE	BIT(7)
#define OV13850_TEST_PATTERN_BAR_SHIFT	2

#define OV13850_LANES			4
#define OV13850_BITS_PER_SAMPLE		10
#define OV13850_PIXELS_PER_SCLK		4

#define OV13850_EXTCLK_MIN		(6 * HZ_PER_MHZ)
#define OV13850_EXTCLK_MAX		(64 * HZ_PER_MHZ)

/* Limits shared by the two PLLs */
#define OV13850_PLL_IN_MIN		(4 * HZ_PER_MHZ)
#define OV13850_PLL_IN_MAX		(27 * HZ_PER_MHZ)
#define OV13850_PLL_VCO_MIN		(500 * HZ_PER_MHZ)
#define OV13850_PLL_VCO_MAX		(1200 * HZ_PER_MHZ)
#define OV13850_PLL_DIVP_MAX		1023

#define OV13850_PLL1_DIVM_MAX		15
#define OV13850_PLL2_VCO		(960ULL * HZ_PER_MHZ)
#define OV13850_SYS_PREDIV_MAX		15
#define OV13850_SCLK_MAX		(126 * HZ_PER_MHZ)

#define OV13850_PIXEL_ARRAY_WIDTH	4256
#define OV13850_PIXEL_ARRAY_HEIGHT	3152
#define OV13850_DUMMY_ROWS		8	/* on each side */
#define OV13850_DUMMY_COLUMNS		16	/* on each side */

/* Border read out around the output window, removed by the windowing */
#define OV13850_WIN_OFFSET		4

/* Reset settling time, in us */
#define OV13850_RESET_DELAY_US		2000

static const char *const ov13850_supply_names[] = {
	"avdd", /* Analog power */
	"dovdd", /* Digital I/O power */
	"dvdd", /* Digital core power */
};

static const struct v4l2_rect ov13850_native_area = {
	.width = OV13850_PIXEL_ARRAY_WIDTH,
	.height = OV13850_PIXEL_ARRAY_HEIGHT,
};

static const struct v4l2_rect ov13850_active_area = {
	.left = OV13850_DUMMY_COLUMNS,
	.top = OV13850_DUMMY_ROWS,
	.width = OV13850_PIXEL_ARRAY_WIDTH - 2 * OV13850_DUMMY_COLUMNS,
	.height = OV13850_PIXEL_ARRAY_HEIGHT - 2 * OV13850_DUMMY_ROWS,
};

/* Pre-dividers /1, /1.5, /2, /2.5, /3, /4, /6 and /8, doubled */
static const u8 ov13850_pll_prediv_x2[] = { 2, 3, 4, 5, 6, 8, 12, 16 };

/* System clock dividers /1, /1.5, /2, /2.5, /3, /3.5, /4 and /5, doubled */
static const u8 ov13850_sys_div_x2[] = { 2, 3, 4, 5, 6, 7, 8, 10 };

struct ov13850_pll {
	u8 predivp;
	u8 prediv;
	u16 divp;
};

struct ov13850_clocks {
	struct ov13850_pll pll1;
	u8 pll1_divm;
	struct ov13850_pll pll2;
	u8 sys_prediv;
	u8 sys_div;
	u8 pclk_period;
	u64 pixel_rate;
};

struct ov13850 {
	struct device *dev;
	struct regmap *regmap;
	struct clk *extclk;
	struct gpio_desc *reset_gpio;
	struct gpio_desc *pwdn_gpio;
	struct regulator_bulk_data supplies[ARRAY_SIZE(ov13850_supply_names)];

	struct v4l2_subdev subdev;
	struct media_pad pad;

	u32 clock_rate;
	s64 link_freq;
	struct ov13850_clocks clocks;

	struct v4l2_ctrl_handler ctrl_handler;
	struct v4l2_ctrl *exposure;
};

static inline struct ov13850 *to_ov13850(struct v4l2_subdev *sd)
{
	return container_of_const(sd, struct ov13850, subdev);
}

/*
 * Settings of the R2A revision of the sensor for a 4-lane readout without
 * binning or subsampling. The clock tree and the window are programmed
 * separately. The registers that the datasheet does not describe keep the
 * values of the vendor settings.
 */
static const struct cci_reg_sequence ov13850_global_regs[] = {
	/* Immediate standby when the streaming is stopped */
	{ CCI_REG8(0x0102), 0x01 },

	/* System control: MIPI, 10 bits per pixel, 4 data lanes */
	{ CCI_REG8(0x300f), 0x11 },
	{ CCI_REG8(0x3010), 0x01 },
	{ CCI_REG8(0x3011), 0x76 },
	{ CCI_REG8(0x3012), 0x41 },
	{ CCI_REG8(0x3013), 0x12 },
	{ CCI_REG8(0x3014), 0x11 },
	{ CCI_REG8(0x301f), 0x03 },

	/* Undocumented */
	{ CCI_REG8(0x3106), 0x00 },
	{ CCI_REG8(0x3210), 0x47 },

	/* Short exposure and gain, alternate row HDR is not used */
	{ CCI_REG8(0x3506), 0x00 },
	{ CCI_REG8(0x3507), 0x02 },
	{ CCI_REG8(0x3508), 0x00 },
	{ CCI_REG8(0x350e), 0x00 },
	{ CCI_REG8(0x350f), 0x10 },

	/* Undocumented */
	{ CCI_REG8(0x351a), 0x00 },
	{ CCI_REG8(0x351b), 0x10 },
	{ CCI_REG8(0x351c), 0x00 },
	{ CCI_REG8(0x351d), 0x20 },
	{ CCI_REG8(0x351e), 0x00 },
	{ CCI_REG8(0x351f), 0x40 },
	{ CCI_REG8(0x3520), 0x00 },
	{ CCI_REG8(0x3521), 0x80 },

	/* Analog control */
	{ CCI_REG8(0x3600), 0xc0 },
	{ CCI_REG8(0x3601), 0xfc },
	{ CCI_REG8(0x3602), 0x02 },
	{ CCI_REG8(0x3603), 0x78 },
	{ CCI_REG8(0x3604), 0xb1 },
	{ CCI_REG8(0x3605), 0xb5 },
	{ CCI_REG8(0x3606), 0x73 },
	{ CCI_REG8(0x3607), 0x07 },
	{ CCI_REG8(0x3609), 0x40 },
	{ CCI_REG8(0x360a), 0x30 },
	{ CCI_REG8(0x360b), 0x91 },
	{ CCI_REG8(0x360c), 0x09 },
	{ CCI_REG8(0x360f), 0x02 },

	/* Undocumented */
	{ CCI_REG8(0x3616), 0x0e },
	{ CCI_REG8(0x3641), 0x02 },
	{ CCI_REG8(0x3660), 0x82 },
	{ CCI_REG8(0x3668), 0x54 },
	{ CCI_REG8(0x3669), 0x00 },
	{ CCI_REG8(0x366a), 0x3f },
	{ CCI_REG8(0x3667), 0xa0 },

	/* Undocumented */
	{ CCI_REG8(0x3702), 0x40 },
	{ CCI_REG8(0x3703), 0x44 },
	{ CCI_REG8(0x3704), 0x2c },
	{ CCI_REG8(0x3705), 0x01 },
	{ CCI_REG8(0x3706), 0x15 },
	{ CCI_REG8(0x3707), 0x44 },
	{ CCI_REG8(0x3708), 0x3c },
	{ CCI_REG8(0x3709), 0x1f },
	{ CCI_REG8(0x370a), 0x24 },
	{ CCI_REG8(0x370b), 0x3c },
	{ CCI_REG8(0x3720), 0x55 },
	{ CCI_REG8(0x3722), 0x84 },
	{ CCI_REG8(0x3728), 0x40 },
	{ CCI_REG8(0x372a), 0x04 },
	{ CCI_REG8(0x372b), 0x02 },
	{ CCI_REG8(0x372e), 0x22 },
	{ CCI_REG8(0x372f), 0xa0 },
	{ CCI_REG8(0x3730), 0x00 },
	{ CCI_REG8(0x3731), 0x00 },
	{ CCI_REG8(0x3732), 0x00 },
	{ CCI_REG8(0x3733), 0x00 },
	{ CCI_REG8(0x3710), 0x28 },
	{ CCI_REG8(0x3716), 0x03 },
	{ CCI_REG8(0x3718), 0x10 },
	{ CCI_REG8(0x3719), 0x0c },
	{ CCI_REG8(0x371a), 0x08 },
	{ CCI_REG8(0x371c), 0xfc },
	{ CCI_REG8(0x3748), 0x00 },
	{ CCI_REG8(0x3760), 0x13 },
	{ CCI_REG8(0x3761), 0x33 },
	{ CCI_REG8(0x3762), 0x86 },
	{ CCI_REG8(0x3763), 0x16 },
	{ CCI_REG8(0x3767), 0x24 },
	{ CCI_REG8(0x3768), 0x06 },
	{ CCI_REG8(0x3769), 0x45 },
	{ CCI_REG8(0x376c), 0x23 },
	{ CCI_REG8(0x376f), 0x80 },
	{ CCI_REG8(0x3773), 0x06 },

	/* OTP control */
	{ CCI_REG8(0x3d84), 0x00 },
	{ CCI_REG8(0x3d85), 0x17 },
	{ CCI_REG8(0x3d8c), 0x73 },
	{ CCI_REG8(0x3d8d), 0xbf },

	/* Timing control: no subsampling, no binning */
	{ CCI_REG8(0x3814), 0x11 },
	{ CCI_REG8(0x3815), 0x11 },
	{ OV13850_REG_FORMAT0, 0x00 },
	{ OV13850_REG_FORMAT1, 0x00 },

	/* Timing control */
	{ CCI_REG8(0x3823), 0x00 },
	{ CCI_REG8(0x3826), 0x00 },
	{ CCI_REG8(0x3827), 0x02 },
	{ CCI_REG8(0x3834), 0x00 },
	{ CCI_REG8(0x3835), 0x1c },

	/* Undocumented */
	{ CCI_REG8(0x3836), 0x04 },
	{ CCI_REG8(0x3837), 0x01 },

	/* BLC control */
	{ CCI_REG8(0x4000), 0xf1 },
	{ CCI_REG8(0x4001), 0x00 },
	{ CCI_REG8(0x4006), 0x04 },
	{ CCI_REG8(0x4007), 0x04 },
	{ CCI_REG8(0x400b), 0x0c },
	{ CCI_REG8(0x4011), 0x00 },
	{ CCI_REG8(0x401a), 0x00 },
	{ CCI_REG8(0x401b), 0x00 },
	{ CCI_REG8(0x401c), 0x00 },
	{ CCI_REG8(0x401d), 0x00 },
	{ CCI_REG8(0x4020), 0x02 },
	{ CCI_REG8(0x4021), 0x4c },
	{ CCI_REG8(0x4022), 0x0e },
	{ CCI_REG8(0x4023), 0x37 },
	{ CCI_REG8(0x4024), 0x0f },
	{ CCI_REG8(0x4025), 0x1c },
	{ CCI_REG8(0x4026), 0x0f },
	{ CCI_REG8(0x4027), 0x1f },
	{ CCI_REG8(0x4028), 0x00 },
	{ CCI_REG8(0x4029), 0x02 },
	{ CCI_REG8(0x402a), 0x04 },
	{ CCI_REG8(0x402b), 0x08 },
	{ CCI_REG8(0x402c), 0x02 },
	{ CCI_REG8(0x402d), 0x02 },
	{ CCI_REG8(0x402e), 0x0c },
	{ CCI_REG8(0x402f), 0x08 },
	{ CCI_REG8(0x403d), 0x2c },
	{ CCI_REG8(0x403f), 0x7f },
	{ CCI_REG8(0x4041), 0x07 },

	/* ADC sync control */
	{ CCI_REG8(0x4500), 0x82 },
	{ CCI_REG8(0x4501), 0x38 },

	/* Undocumented */
	{ CCI_REG8(0x458b), 0x00 },
	{ CCI_REG8(0x459c), 0x00 },
	{ CCI_REG8(0x459d), 0x00 },
	{ CCI_REG8(0x459e), 0x00 },

	/* VFIFO control: automatic read start */
	{ CCI_REG8(0x4601), 0x04 },
	{ CCI_REG8(0x4602), 0x22 },
	{ CCI_REG8(0x4603), 0x00 },

	/* Temperature monitor */
	{ CCI_REG8(0x4d00), 0x04 },
	{ CCI_REG8(0x4d01), 0x42 },
	{ CCI_REG8(0x4d02), 0xd1 },
	{ CCI_REG8(0x4d03), 0x90 },
	{ CCI_REG8(0x4d04), 0x66 },
	{ CCI_REG8(0x4d05), 0x65 },
	{ CCI_REG8(0x4d0b), 0x00 },

	/* ISP control: windowing, defect pixel cancellation, BLC */
	{ CCI_REG8(0x5000), 0x0e },
	{ CCI_REG8(0x5001), 0x01 },

	/* Undocumented */
	{ CCI_REG8(0x5002), 0x07 },
	{ CCI_REG8(0x5013), 0x40 },
	{ CCI_REG8(0x501c), 0x00 },
	{ CCI_REG8(0x501d), 0x10 },
	{ CCI_REG8(0x510f), 0xfc },
	{ CCI_REG8(0x5110), 0xf0 },
	{ CCI_REG8(0x5111), 0x10 },
	{ CCI_REG8(0x536d), 0x02 },
	{ CCI_REG8(0x536e), 0x67 },
	{ CCI_REG8(0x536f), 0x01 },
	{ CCI_REG8(0x5370), 0x4c },
	{ CCI_REG8(0x5400), 0x00 },
	{ CCI_REG8(0x5401), 0x71 },
	{ CCI_REG8(0x5402), 0x00 },
	{ CCI_REG8(0x5403), 0x00 },
	{ CCI_REG8(0x5404), 0x00 },
	{ CCI_REG8(0x5405), 0x80 },
	{ CCI_REG8(0x540c), 0x05 },
	{ CCI_REG8(0x5501), 0x00 },
	{ CCI_REG8(0x5b00), 0x00 },
	{ CCI_REG8(0x5b01), 0x00 },
	{ CCI_REG8(0x5b02), 0x01 },
	{ CCI_REG8(0x5b03), 0xff },
	{ CCI_REG8(0x5b04), 0x02 },
	{ CCI_REG8(0x5b05), 0x6c },
	{ CCI_REG8(0x5b09), 0x02 },
	{ CCI_REG8(0x5e10), 0x1c },
};

static const char *const ov13850_test_pattern_menu[] = {
	"Disabled",
	"Vertical Color Bar Type 1",
	"Vertical Color Bar Type 2",
	"Vertical Color Bar Type 3",
	"Vertical Color Bar Type 4"
};

/*
 * Clock tree
 *
 * Both PLLs divide the external clock with two pre-dividers, multiply it and
 * divide it again. PLL1 generates the MIPI clocks: the lane bit rate is the
 * VCO frequency divided by DIVM + 1, and the MIPI PCLK is the bit rate
 * divided by 8. PLL2 generates the system clock, during each cycle of which
 * the sensor core reads out 4 pixels, and the DAC and SRAM clocks.
 *
 * As in the datasheet sample settings, the PLL2 VCO runs close to 960 MHz
 * whatever the external clock, with the DAC and SRAM clocks at a quarter of
 * it. Only the system clock divider follows the link frequency, as in the
 * vendor settings: it is the smallest one for which the CSI-2 link is not
 * slower than the readout. The VFIFO read start is automatic, which the
 * vendor settings only use with a link at most 15/14 faster than the
 * readout, so the link frequencies that exceed this ratio are refused.
 */

static bool ov13850_pll_input_valid(u32 extclk, unsigned int div_x2)
{
	/* The PLL input frequency is extclk * 2 / div_x2 */
	return 2ULL * extclk >= (u64)OV13850_PLL_IN_MIN * div_x2 &&
	       2ULL * extclk <= (u64)OV13850_PLL_IN_MAX * div_x2;
}

/*
 * Find the pre-dividers and the multiplier that produce exactly @vco from
 * @extclk, with the highest PLL input frequency.
 */
static bool ov13850_pll1_find(u32 extclk, u64 vco, struct ov13850_pll *pll)
{
	unsigned int best_div_x2 = UINT_MAX;
	unsigned int p, i;

	for (p = 0; p < 2; p++) {
		for (i = 0; i < ARRAY_SIZE(ov13850_pll_prediv_x2); i++) {
			unsigned int div_x2 = ov13850_pll_prediv_x2[i] << p;
			u64 divp, rem;

			if (div_x2 >= best_div_x2 ||
			    !ov13850_pll_input_valid(extclk, div_x2))
				continue;

			divp = div64_u64_rem(vco * div_x2, 2ULL * extclk, &rem);
			if (rem || !divp || divp > OV13850_PLL_DIVP_MAX)
				continue;

			best_div_x2 = div_x2;
			pll->predivp = p;
			pll->prediv = i;
			pll->divp = divp;
		}
	}

	return best_div_x2 != UINT_MAX;
}

/*
 * Find the pre-dividers and the multiplier that produce from @extclk the VCO
 * frequency closest to OV13850_PLL2_VCO.
 */
static bool ov13850_pll2_find(u32 extclk, struct ov13850_pll *pll)
{
	u64 best_err = U64_MAX;
	unsigned int p, i;

	for (p = 0; p < 2; p++) {
		for (i = 0; i < ARRAY_SIZE(ov13850_pll_prediv_x2); i++) {
			unsigned int div_x2 = ov13850_pll_prediv_x2[i] << p;
			u64 divp, vco, err;

			if (!ov13850_pll_input_valid(extclk, div_x2))
				continue;

			divp = DIV_ROUND_CLOSEST_ULL(OV13850_PLL2_VCO * div_x2,
						     2 * extclk);
			if (!divp || divp > OV13850_PLL_DIVP_MAX)
				continue;

			vco = div_u64(2ULL * extclk * divp, div_x2);
			if (vco < OV13850_PLL_VCO_MIN ||
			    vco > OV13850_PLL_VCO_MAX)
				continue;

			err = abs_diff(vco, OV13850_PLL2_VCO);
			if (err >= best_err)
				continue;

			best_err = err;
			pll->predivp = p;
			pll->prediv = i;
			pll->divp = divp;
		}
	}

	return best_err != U64_MAX;
}

static int ov13850_calc_clocks(u32 extclk, u64 link_freq,
			       struct ov13850_clocks *clk)
{
	unsigned int best_div_x2 = UINT_MAX;
	u64 bit_rate = 2 * link_freq;
	unsigned int divm, d, sp;
	u64 vco_num, vco_den;
	u64 period;

	for (divm = 0; divm <= OV13850_PLL1_DIVM_MAX; divm++) {
		u64 vco = bit_rate * (divm + 1);

		if (vco > OV13850_PLL_VCO_MAX)
			return -EINVAL;

		if (vco >= OV13850_PLL_VCO_MIN &&
		    ov13850_pll1_find(extclk, vco, &clk->pll1))
			break;
	}
	if (divm > OV13850_PLL1_DIVM_MAX)
		return -EINVAL;

	clk->pll1_divm = divm;

	/* Period of the MIPI PCLK, in units of 0.5 ns */
	period = DIV_ROUND_CLOSEST_ULL(16ULL * HZ_PER_GHZ, (u32)bit_rate);
	if (!period || period > U8_MAX)
		return -EINVAL;

	clk->pclk_period = period;

	if (!ov13850_pll2_find(extclk, &clk->pll2))
		return -EINVAL;

	/* The PLL2 VCO frequency is vco_num / vco_den */
	vco_num = 2ULL * extclk * clk->pll2.divp;
	vco_den = ov13850_pll_prediv_x2[clk->pll2.prediv] << clk->pll2.predivp;

	/*
	 * The system clock is the VCO frequency divided by div_x2 / 2, the
	 * product of the (sp + 1) pre-divider and of the system divider. Find
	 * the smallest divider for which neither the system clock exceeds its
	 * maximum nor the readout throughput exceeds the link bandwidth.
	 */
	for (d = 0; d < ARRAY_SIZE(ov13850_sys_div_x2); d++) {
		for (sp = 0; sp <= OV13850_SYS_PREDIV_MAX; sp++) {
			unsigned int div_x2 = (sp + 1) * ov13850_sys_div_x2[d];
			u64 den = vco_den * div_x2;

			if (div_x2 >= best_div_x2)
				continue;

			if (2 * vco_num > (u64)OV13850_SCLK_MAX * den)
				continue;

			if (2 * vco_num * OV13850_PIXELS_PER_SCLK *
			    OV13850_BITS_PER_SAMPLE >
			    bit_rate * OV13850_LANES * den)
				continue;

			best_div_x2 = div_x2;
			clk->sys_div = d;
			clk->sys_prediv = sp;
		}
	}
	if (best_div_x2 == UINT_MAX)
		return -EINVAL;

	/* Refuse a link more than 15/14 faster than the readout */
	if (14 * bit_rate * OV13850_LANES * vco_den * best_div_x2 >
	    15 * 2 * vco_num * OV13850_PIXELS_PER_SCLK *
	    OV13850_BITS_PER_SAMPLE)
		return -EINVAL;

	clk->pixel_rate = div64_u64(2 * vco_num * OV13850_PIXELS_PER_SCLK,
				    vco_den * best_div_x2);

	return 0;
}

static int ov13850_write_clocks(struct ov13850 *ov13850)
{
	const struct ov13850_clocks *clk = &ov13850->clocks;
	struct regmap *rm = ov13850->regmap;
	int ret = 0;

	cci_write(rm, OV13850_REG_PLL1_PREDIVP, clk->pll1.predivp, &ret);
	cci_write(rm, OV13850_REG_PLL1_PREDIV, clk->pll1.prediv, &ret);
	cci_write(rm, OV13850_REG_PLL1_DIVP, clk->pll1.divp, &ret);
	cci_write(rm, OV13850_REG_PLL1_DIVM, clk->pll1_divm, &ret);
	cci_write(rm, OV13850_REG_PLL1_DIV_MIPI, OV13850_PLL1_DIV_MIPI_8, &ret);

	cci_write(rm, OV13850_REG_PLL2_PREDIV, OV13850_PLL2_CP_DEFAULT |
		  (clk->pll2.predivp << OV13850_PLL2_PREDIVP_SHIFT) |
		  clk->pll2.prediv, &ret);
	cci_write(rm, OV13850_REG_PLL2_SYS_DIV,
		  (clk->sys_div << OV13850_PLL2_DIVS_SHIFT) | clk->sys_prediv,
		  &ret);
	/* SRAM and DAC clocks at a quarter of the VCO frequency */
	cci_write(rm, OV13850_REG_PLL2_DIV_SRAM_DAC,
		  OV13850_PLL2_DIV_SRAM_DAC_4, &ret);
	cci_write(rm, OV13850_REG_PLL2_DIVP_L, clk->pll2.divp & 0xff, &ret);
	cci_write(rm, OV13850_REG_PLL2_DIVP_H,
		  OV13850_PLL2_PUMP_DIV | (clk->pll2.divp >> 8), &ret);

	cci_write(rm, OV13850_REG_MIPI_PCLK_PERIOD, clk->pclk_period, &ret);

	return ret;
}

static void ov13850_fill_fmt(const struct v4l2_rect *crop,
			     struct v4l2_mbus_framefmt *fmt)
{
	fmt->code = MEDIA_BUS_FMT_SBGGR10_1X10;
	fmt->width = crop->width;
	fmt->height = crop->height;
	fmt->field = V4L2_FIELD_NONE;
	fmt->colorspace = V4L2_COLORSPACE_RAW;
	fmt->ycbcr_enc = V4L2_YCBCR_ENC_601;
	fmt->quantization = V4L2_QUANTIZATION_FULL_RANGE;
	fmt->xfer_func = V4L2_XFER_FUNC_NONE;
}

static int ov13850_set_fmt(struct v4l2_subdev *sd,
			   const struct v4l2_subdev_client_info *ci,
			   struct v4l2_subdev_state *state,
			   struct v4l2_subdev_format *fmt)
{
	/* The format follows the crop, without binning or subsampling */
	ov13850_fill_fmt(v4l2_subdev_state_get_crop(state, fmt->pad),
			 &fmt->format);
	*v4l2_subdev_state_get_format(state, fmt->pad) = fmt->format;

	return 0;
}

static int ov13850_enum_mbus_code(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state,
				  struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->index != 0)
		return -EINVAL;
	code->code = MEDIA_BUS_FMT_SBGGR10_1X10;

	return 0;
}

static int ov13850_enum_frame_size(struct v4l2_subdev *sd,
				   struct v4l2_subdev_state *state,
				   struct v4l2_subdev_frame_size_enum *fse)
{
	if (fse->index != 0)
		return -EINVAL;

	if (fse->code != MEDIA_BUS_FMT_SBGGR10_1X10)
		return -EINVAL;

	fse->min_width = ov13850_active_area.width;
	fse->max_width = ov13850_active_area.width;
	fse->max_height = ov13850_active_area.height;
	fse->min_height = ov13850_active_area.height;

	return 0;
}

static int ov13850_enable_test_pattern(struct ov13850 *ov13850, u32 pattern)
{
	u32 val = 0;

	/* The type of the color bar is selected by the bits 3:2 */
	if (pattern)
		val = OV13850_TEST_PATTERN_ENABLE |
		      (pattern - 1) << OV13850_TEST_PATTERN_BAR_SHIFT;

	return cci_write(ov13850->regmap, OV13850_REG_TEST_PATTERN, val, NULL);
}

static int ov13850_get_selection(struct v4l2_subdev *sd,
				 const struct v4l2_subdev_client_info *ci,
				 struct v4l2_subdev_state *state,
				 struct v4l2_subdev_selection *sel)
{
	switch (sel->target) {
	case V4L2_SEL_TGT_NATIVE_SIZE:
	case V4L2_SEL_TGT_CROP_BOUNDS:
		sel->r = ov13850_native_area;
		return 0;
	case V4L2_SEL_TGT_CROP:
		sel->r = *v4l2_subdev_state_get_crop(state, sel->pad);
		return 0;
	case V4L2_SEL_TGT_CROP_DEFAULT:
		sel->r = ov13850_active_area;
		return 0;
	}

	return -EINVAL;
}

static int ov13850_setup_timings(struct ov13850 *ov13850,
				 struct v4l2_subdev_state *state)
{
	const struct v4l2_mbus_framefmt *fmt =
		v4l2_subdev_state_get_format(state, 0);
	const struct v4l2_rect *crop = v4l2_subdev_state_get_crop(state, 0);
	struct regmap *rm = ov13850->regmap;
	u32 h_start = crop->left - OV13850_WIN_OFFSET;
	u32 v_start = crop->top - OV13850_WIN_OFFSET;
	int ret = 0;

	cci_write(rm, OV13850_REG_H_CROP_START, h_start, &ret);
	cci_write(rm, OV13850_REG_V_CROP_START, v_start, &ret);
	cci_write(rm, OV13850_REG_H_CROP_END,
		  h_start + crop->width + 2 * OV13850_WIN_OFFSET - 1, &ret);
	cci_write(rm, OV13850_REG_V_CROP_END,
		  v_start + crop->height + 2 * OV13850_WIN_OFFSET - 1, &ret);

	cci_write(rm, OV13850_REG_H_OUTPUT_SIZE, fmt->width, &ret);
	cci_write(rm, OV13850_REG_V_OUTPUT_SIZE, fmt->height, &ret);

	cci_write(rm, OV13850_REG_HTS, OV13850_HTS, &ret);

	cci_write(rm, OV13850_REG_H_WIN_OFF, OV13850_WIN_OFFSET, &ret);
	cci_write(rm, OV13850_REG_V_WIN_OFF, OV13850_WIN_OFFSET, &ret);

	return ret;
}

static int ov13850_enable_streams(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state, u32 pad,
				  u64 streams_mask)
{
	struct ov13850 *ov13850 = to_ov13850(sd);
	struct regmap *rm = ov13850->regmap;
	struct device *dev = ov13850->dev;
	int ret;

	ret = pm_runtime_resume_and_get(dev);
	if (ret < 0)
		return ret;

	/*
	 * The register lists rely on the reset value of the registers they do
	 * not write.
	 */
	ret = cci_write(rm, OV13850_REG_SOFTWARE_RST, OV13850_SOFTWARE_RST,
			NULL);
	if (ret)
		goto err_rpm_put;

	fsleep(OV13850_RESET_DELAY_US);

	ret = ov13850_write_clocks(ov13850);
	cci_multi_reg_write(rm, ov13850_global_regs,
			    ARRAY_SIZE(ov13850_global_regs), &ret);
	if (ret)
		goto err_rpm_put;

	ret = ov13850_setup_timings(ov13850, state);
	if (ret)
		goto err_rpm_put;

	ret = __v4l2_ctrl_handler_setup(&ov13850->ctrl_handler);
	if (ret)
		goto err_rpm_put;

	ret = cci_write(rm, OV13850_REG_CTRL_MODE, OV13850_MODE_STREAMING,
			NULL);
	if (ret)
		goto err_rpm_put;

	return 0;

err_rpm_put:
	pm_runtime_put_autosuspend(dev);

	return ret;
}

static int ov13850_disable_streams(struct v4l2_subdev *sd,
				   struct v4l2_subdev_state *state, u32 pad,
				   u64 streams_mask)
{
	struct ov13850 *ov13850 = to_ov13850(sd);

	/*
	 * A failure is not reported: the stream would stay marked as enabled
	 * while the runtime PM reference is dropped.
	 */
	cci_write(ov13850->regmap, OV13850_REG_CTRL_MODE,
		  OV13850_MODE_SW_STANDBY, NULL);
	pm_runtime_put_autosuspend(ov13850->dev);

	return 0;
}

/* Calculate the delay in us by clock rate and clock cycles */
static inline u32 ov13850_cal_delay(struct ov13850 *ov13850, u32 cycles)
{
	return DIV_ROUND_UP(cycles * 1000,
			    DIV_ROUND_UP(ov13850->clock_rate, 1000));
}

static int ov13850_power_on(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct ov13850 *ov13850 = to_ov13850(sd);
	unsigned int i;
	int ret;

	/* AVDD and DOVDD have to be up before DVDD */
	for (i = 0; i < ARRAY_SIZE(ov13850_supply_names); i++) {
		ret = regulator_enable(ov13850->supplies[i].consumer);
		if (ret < 0) {
			dev_err(dev, "Failed to enable %s regulator\n",
				ov13850_supply_names[i]);
			goto err_disable_regulators;
		}
	}

	ret = clk_prepare_enable(ov13850->extclk);
	if (ret < 0) {
		dev_err(dev, "Failed to enable extclk\n");
		goto err_disable_regulators;
	}

	/* Keep the reset asserted until the supplies are stable */
	fsleep(OV13850_RESET_DELAY_US);

	gpiod_set_value_cansleep(ov13850->reset_gpio, 0);
	gpiod_set_value_cansleep(ov13850->pwdn_gpio, 0);

	/*
	 * Reset settling time, it also covers the 8192 cycles required prior
	 * to the first SCCB transaction.
	 */
	fsleep(OV13850_RESET_DELAY_US);

	return 0;

err_disable_regulators:
	while (i--)
		regulator_disable(ov13850->supplies[i].consumer);

	return ret;
}

static int ov13850_power_off(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct ov13850 *ov13850 = to_ov13850(sd);
	unsigned int i = ARRAY_SIZE(ov13850_supply_names);

	/* 512 cycles after the last SCCB transaction */
	fsleep(ov13850_cal_delay(ov13850, 512));

	gpiod_set_value_cansleep(ov13850->pwdn_gpio, 1);
	gpiod_set_value_cansleep(ov13850->reset_gpio, 1);
	clk_disable_unprepare(ov13850->extclk);

	/* DVDD has to be cut first */
	while (i--)
		regulator_disable(ov13850->supplies[i].consumer);

	return 0;
}

static int ov13850_init_state(struct v4l2_subdev *sd,
			      struct v4l2_subdev_state *state)
{
	struct v4l2_mbus_framefmt *fmt =
		v4l2_subdev_state_get_format(state, 0);
	struct v4l2_rect *crop = v4l2_subdev_state_get_crop(state, 0);

	*crop = ov13850_active_area;
	ov13850_fill_fmt(crop, fmt);

	return 0;
}

static DEFINE_RUNTIME_DEV_PM_OPS(ov13850_pm_ops, ov13850_power_off,
				 ov13850_power_on, NULL);

static const struct v4l2_subdev_video_ops ov13850_video_ops = {
	.s_stream = v4l2_subdev_s_stream_helper,
};

static const struct v4l2_subdev_pad_ops ov13850_pad_ops = {
	.enum_mbus_code = ov13850_enum_mbus_code,
	.enum_frame_size = ov13850_enum_frame_size,
	.get_fmt = v4l2_subdev_get_fmt,
	.set_fmt = ov13850_set_fmt,
	.get_selection = ov13850_get_selection,
	.enable_streams = ov13850_enable_streams,
	.disable_streams = ov13850_disable_streams,
};

static const struct v4l2_subdev_internal_ops ov13850_internal_ops = {
	.init_state = ov13850_init_state,
};

static const struct v4l2_subdev_ops ov13850_subdev_ops = {
	.video = &ov13850_video_ops,
	.pad = &ov13850_pad_ops,
};

static int ov13850_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct ov13850 *ov13850 =
		container_of_const(ctrl->handler, struct ov13850, ctrl_handler);
	struct v4l2_ctrl *exposure = ov13850->exposure;
	struct regmap *regmap = ov13850->regmap;
	struct device *dev = ov13850->dev;
	struct v4l2_subdev_state *state =
		v4l2_subdev_get_locked_active_state(&ov13850->subdev);
	const struct v4l2_mbus_framefmt *fmt =
		v4l2_subdev_state_get_format(state, 0);
	s64 max_expo;
	int ret = 0;

	/* Propagate change of current control to all related controls */
	if (ctrl->id == V4L2_CID_VBLANK) {
		/* Update max exposure while meeting expected vblanking */
		max_expo = fmt->height + ctrl->val - OV13850_EXPOSURE_MARGIN;
		ret = __v4l2_ctrl_modify_range(exposure, exposure->minimum,
					       max_expo, exposure->step,
					       exposure->default_value);
		if (ret)
			return ret;
	}

	if (!pm_runtime_get_if_active(dev))
		return 0;

	switch (ctrl->id) {
	case V4L2_CID_EXPOSURE:
		/* 4 least significant bits of exposure are fractional part */
		cci_write(regmap, OV13850_REG_EXPOSURE, ctrl->val << 4, &ret);
		break;
	case V4L2_CID_ANALOGUE_GAIN:
		cci_write(regmap, OV13850_REG_GAIN, ctrl->val, &ret);
		break;
	case V4L2_CID_VBLANK:
		cci_write(regmap, OV13850_REG_VTS,
			  ctrl->val + fmt->height, &ret);
		break;
	case V4L2_CID_TEST_PATTERN:
		ret = ov13850_enable_test_pattern(ov13850, ctrl->val);
		break;
	case V4L2_CID_VFLIP:
		cci_update_bits(regmap, OV13850_REG_FORMAT0,
				OV13850_FORMAT0_VFLIP,
				ctrl->val ? OV13850_FORMAT0_VFLIP : 0, &ret);
		break;
	case V4L2_CID_HFLIP:
		/*
		 * The sensor reads the pixel array out mirrored, the mirror
		 * bit has to be set to get a non mirrored image with HFLIP
		 * off. This does not depend on the mounting: the vendor
		 * settings all set exactly one of the mirror and flip bits.
		 */
		cci_update_bits(regmap, OV13850_REG_FORMAT1,
				OV13850_FORMAT1_MIRROR,
				ctrl->val ? 0 : OV13850_FORMAT1_MIRROR, &ret);
		break;
	default:
		dev_warn(dev, "Unhandled id:0x%x, val:0x%x\n",
			 ctrl->id, ctrl->val);
		ret = -EINVAL;
		break;
	}

	pm_runtime_put_autosuspend(dev);

	return ret;
}

static const struct v4l2_ctrl_ops ov13850_ctrl_ops = {
	.s_ctrl = ov13850_set_ctrl,
};

static int ov13850_initialize_controls(struct ov13850 *ov13850)
{
	const struct v4l2_rect *crop = &ov13850_active_area;
	s64 pixel_rate = ov13850->clocks.pixel_rate;
	struct v4l2_fwnode_device_properties props;
	struct v4l2_ctrl_handler *handler;
	s64 exposure_max, vblank_def, hblank_def;
	struct v4l2_ctrl *ctrl;
	int ret;

	ret = v4l2_fwnode_device_parse(ov13850->dev, &props);
	if (ret)
		return ret;

	handler = &ov13850->ctrl_handler;
	ret = v4l2_ctrl_handler_init(handler, 11);
	if (ret)
		return ret;

	ctrl = v4l2_ctrl_new_int_menu(handler, NULL, V4L2_CID_LINK_FREQ, 0, 0,
				      &ov13850->link_freq);
	if (ctrl)
		ctrl->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	v4l2_ctrl_new_std(handler, NULL, V4L2_CID_PIXEL_RATE,
			  pixel_rate, pixel_rate, 1, pixel_rate);

	hblank_def = OV13850_HTS - crop->width;
	ctrl = v4l2_ctrl_new_std(handler, NULL, V4L2_CID_HBLANK, hblank_def,
				 hblank_def, 1, hblank_def);
	if (ctrl)
		ctrl->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	vblank_def = OV13850_VTS_DEFAULT - crop->height;
	v4l2_ctrl_new_std(handler, &ov13850_ctrl_ops, V4L2_CID_VBLANK,
			  vblank_def, OV13850_VTS_MAX - crop->height, 1,
			  vblank_def);

	exposure_max = OV13850_VTS_DEFAULT - OV13850_EXPOSURE_MARGIN;
	ov13850->exposure =
		v4l2_ctrl_new_std(handler, &ov13850_ctrl_ops, V4L2_CID_EXPOSURE,
				  OV13850_EXPOSURE_MIN, exposure_max,
				  OV13850_EXPOSURE_STEP,
				  OV13850_EXPOSURE_DEFAULT);

	v4l2_ctrl_new_std(handler, &ov13850_ctrl_ops, V4L2_CID_ANALOGUE_GAIN,
			  OV13850_GAIN_MIN, OV13850_GAIN_MAX,
			  OV13850_GAIN_STEP, OV13850_GAIN_DEFAULT);

	v4l2_ctrl_new_std_menu_items(handler, &ov13850_ctrl_ops,
				     V4L2_CID_TEST_PATTERN,
				     ARRAY_SIZE(ov13850_test_pattern_menu) - 1,
				     0, 0, ov13850_test_pattern_menu);

	v4l2_ctrl_new_std(handler, &ov13850_ctrl_ops, V4L2_CID_VFLIP,
			  0, 1, 1, 0);
	v4l2_ctrl_new_std(handler, &ov13850_ctrl_ops, V4L2_CID_HFLIP,
			  0, 1, 1, 0);

	v4l2_ctrl_new_fwnode_properties(handler, &ov13850_ctrl_ops, &props);

	if (handler->error) {
		ret = handler->error;
		v4l2_ctrl_handler_free(handler);
		return ret;
	}

	ov13850->subdev.ctrl_handler = handler;

	return 0;
}

static int ov13850_check_sensor_id(struct ov13850 *ov13850)
{
	struct device *dev = ov13850->dev;
	u64 val = 0;
	int ret;

	ret = cci_read(ov13850->regmap, OV13850_REG_CHIP_ID, &val, NULL);
	if (ret)
		return dev_err_probe(dev, ret, "Cannot read sensor ID\n");

	if (val != OV13850_CHIP_ID)
		return dev_err_probe(dev, -ENODEV,
				     "Unexpected sensor ID %04llx\n", val);

	ret = cci_read(ov13850->regmap, OV13850_REG_CHIP_REVISION, &val, NULL);
	if (ret)
		return dev_err_probe(dev, ret, "Cannot read sensor revision\n");

	/* The register settings are only valid for the R2A revision */
	if (val != OV13850_CHIP_REVISION_R2A)
		return dev_err_probe(dev, -ENODEV,
				     "Unsupported sensor revision %02llx\n",
				     val);

	return 0;
}

static int ov13850_configure_regulators(struct ov13850 *ov13850)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(ov13850_supply_names); i++)
		ov13850->supplies[i].supply = ov13850_supply_names[i];

	return devm_regulator_bulk_get(ov13850->dev,
				       ARRAY_SIZE(ov13850_supply_names),
				       ov13850->supplies);
}

static int ov13850_check_hwcfg(struct ov13850 *ov13850)
{
	struct device *dev = ov13850->dev;
	struct fwnode_handle *fwnode = dev_fwnode(dev);
	struct v4l2_fwnode_endpoint bus_cfg = {
		.bus_type = V4L2_MBUS_CSI2_DPHY,
	};
	struct fwnode_handle *endpoint;
	unsigned int i;
	int ret;

	endpoint = fwnode_graph_get_next_endpoint(fwnode, NULL);
	if (!endpoint)
		return dev_err_probe(dev, -EINVAL, "Endpoint node not found\n");

	ret = v4l2_fwnode_endpoint_alloc_parse(endpoint, &bus_cfg);
	fwnode_handle_put(endpoint);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to parse endpoint\n");

	if (bus_cfg.bus.mipi_csi2.num_data_lanes != OV13850_LANES) {
		ret = dev_err_probe(dev, -EINVAL,
				    "Only a 4-lane CSI2 config is supported\n");
		goto out_free_bus_cfg;
	}

	/* Use the first link frequency the clock tree can be configured for */
	ret = -EINVAL;
	for (i = 0; i < bus_cfg.nr_of_link_frequencies; i++) {
		if (!ov13850_calc_clocks(ov13850->clock_rate,
					 bus_cfg.link_frequencies[i],
					 &ov13850->clocks)) {
			ov13850->link_freq = bus_cfg.link_frequencies[i];
			ret = 0;
			break;
		}
	}
	if (ret)
		dev_err_probe(dev, ret,
			      "No usable link frequency with a %u Hz external clock\n",
			      ov13850->clock_rate);

out_free_bus_cfg:
	v4l2_fwnode_endpoint_free(&bus_cfg);

	return ret;
}

static int ov13850_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct v4l2_subdev *sd;
	struct ov13850 *ov13850;
	int ret;

	ov13850 = devm_kzalloc_obj(dev, *ov13850);
	if (!ov13850)
		return -ENOMEM;

	ov13850->dev = dev;

	ov13850->extclk = devm_v4l2_sensor_clk_get(dev, NULL);
	if (IS_ERR(ov13850->extclk))
		return dev_err_probe(dev, PTR_ERR(ov13850->extclk),
				     "Failed to get external clock\n");

	ov13850->clock_rate = clk_get_rate(ov13850->extclk);
	if (ov13850->clock_rate < OV13850_EXTCLK_MIN ||
	    ov13850->clock_rate > OV13850_EXTCLK_MAX)
		return dev_err_probe(dev, -EINVAL,
				     "External clock rate %u Hz out of range\n",
				     ov13850->clock_rate);

	ret = ov13850_check_hwcfg(ov13850);
	if (ret)
		return ret;

	ov13850->regmap = devm_cci_regmap_init_i2c(client, 16);
	if (IS_ERR(ov13850->regmap))
		return dev_err_probe(dev, PTR_ERR(ov13850->regmap),
				     "Failed to initialize CCI\n");

	ov13850->reset_gpio = devm_gpiod_get_optional(dev, "reset",
						      GPIOD_OUT_HIGH);
	if (IS_ERR(ov13850->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(ov13850->reset_gpio),
				     "Failed to get reset-gpios\n");

	ov13850->pwdn_gpio = devm_gpiod_get_optional(dev, "powerdown",
						     GPIOD_OUT_HIGH);
	if (IS_ERR(ov13850->pwdn_gpio))
		return dev_err_probe(dev, PTR_ERR(ov13850->pwdn_gpio),
				     "Failed to get powerdown-gpios\n");

	ret = ov13850_configure_regulators(ov13850);
	if (ret)
		return dev_err_probe(dev, ret,
				     "Failed to get power regulators\n");

	sd = &ov13850->subdev;
	v4l2_i2c_subdev_init(sd, client, &ov13850_subdev_ops);
	sd->internal_ops = &ov13850_internal_ops;
	sd->flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	ret = ov13850_initialize_controls(ov13850);
	if (ret)
		return dev_err_probe(dev, ret,
				     "Failed to initialize controls\n");

	ret = ov13850_power_on(dev);
	if (ret)
		goto err_free_handler;

	ret = ov13850_check_sensor_id(ov13850);
	if (ret)
		goto err_power_off;

	sd->entity.function = MEDIA_ENT_F_CAM_SENSOR;
	ov13850->pad.flags = MEDIA_PAD_FL_SOURCE;
	ret = media_entity_pads_init(&sd->entity, 1, &ov13850->pad);
	if (ret < 0) {
		dev_err_probe(dev, ret,
			      "Failed to initialize the entity pads\n");
		goto err_power_off;
	}

	sd->state_lock = ov13850->ctrl_handler.lock;
	ret = v4l2_subdev_init_finalize(sd);
	if (ret) {
		dev_err_probe(dev, ret, "Failed to initialize the subdev\n");
		goto err_clean_entity;
	}

	pm_runtime_set_active(dev);
	pm_runtime_get_noresume(dev);
	pm_runtime_enable(dev);
	pm_runtime_set_autosuspend_delay(dev, 1000);
	pm_runtime_use_autosuspend(dev);

	ret = v4l2_async_register_subdev_sensor(sd);
	if (ret) {
		dev_err_probe(dev, ret, "Failed to register the subdev\n");
		goto err_clean_subdev_pm;
	}

	pm_runtime_put_autosuspend(dev);

	return 0;

err_clean_subdev_pm:
	pm_runtime_disable(dev);
	pm_runtime_put_noidle(dev);
	pm_runtime_set_suspended(dev);
	v4l2_subdev_cleanup(sd);
err_clean_entity:
	media_entity_cleanup(&sd->entity);
err_power_off:
	ov13850_power_off(dev);
err_free_handler:
	v4l2_ctrl_handler_free(&ov13850->ctrl_handler);

	return ret;
}

static void ov13850_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct ov13850 *ov13850 = to_ov13850(sd);

	v4l2_async_unregister_subdev(sd);
	v4l2_subdev_cleanup(sd);
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(&ov13850->ctrl_handler);

	pm_runtime_disable(&client->dev);
	if (!pm_runtime_status_suspended(&client->dev))
		ov13850_power_off(&client->dev);
	pm_runtime_set_suspended(&client->dev);
}

static const struct of_device_id ov13850_of_match[] = {
	{ .compatible = "ovti,ov13850" },
	{}
};
MODULE_DEVICE_TABLE(of, ov13850_of_match);

static struct i2c_driver ov13850_i2c_driver = {
	.driver = {
		.name = "ov13850",
		.pm = pm_ptr(&ov13850_pm_ops),
		.of_match_table = ov13850_of_match,
	},
	.probe = ov13850_probe,
	.remove = ov13850_remove,
};

module_i2c_driver(ov13850_i2c_driver);

MODULE_AUTHOR("Amin Gattout <amin.gattout@gmail.com>");
MODULE_DESCRIPTION("OmniVision ov13850 sensor driver");
MODULE_LICENSE("GPL");
