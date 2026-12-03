// SPDX-License-Identifier: (GPL-2.0-only OR MIT)
/*
 * Amlogic S7D PLL Clock Controller Driver
 *
 * The fixed PLL and the PLL reference clocks are owned by the firmware and
 * reached through SCMI. This controller provides the fixed PLL dividers
 * (fclk_*) and the GP0, HIFI0 and HIFI1 PLLs.
 */

#include <linux/clk-provider.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include "clk-regmap.h"
#include "clk-pll.h"
#include "meson-clkc-utils.h"
#include <dt-bindings/clock/amlogic,s7d-pll-clkc.h>

#define FIXPLL_CTRL4			0x050
#define GP0PLL_CTRL0			0x080
#define GP0PLL_CTRL1			0x084
#define GP0PLL_CTRL2			0x088
#define GP0PLL_CTRL3			0x08c
#define GP0PLL_CTRL4			0x090
#define HIFI0PLL_CTRL0			0x100
#define HIFI0PLL_CTRL1			0x104
#define HIFI0PLL_CTRL2			0x108
#define HIFI0PLL_CTRL3			0x10c
#define HIFI0PLL_CTRL4			0x110
#define HIFI1PLL_CTRL0			0x114
#define HIFI1PLL_CTRL1			0x118
#define HIFI1PLL_CTRL2			0x11c
#define HIFI1PLL_CTRL3			0x120
#define HIFI1PLL_CTRL4			0x124

#define S7D_FCLK_DIV(_name, _mult, _divider)				\
static struct clk_fixed_factor s7d_##_name##_div = {			\
	.mult = (_mult),						\
	.div = (_divider),						\
	.hw.init = &(struct clk_init_data) {				\
		.name = #_name "_div",					\
		.ops = &clk_fixed_factor_ops,				\
		.parent_data = &(const struct clk_parent_data) {	\
			.fw_name = "fix",				\
		},							\
		.num_parents = 1,					\
	},								\
}

#define S7D_FCLK(_name, _bit)						\
static struct clk_regmap s7d_##_name = {				\
	.data = &(struct clk_regmap_gate_data) {			\
		.offset = FIXPLL_CTRL4,					\
		.bit_idx = (_bit),					\
	},								\
	.hw.init = &(struct clk_init_data) {				\
		.name = #_name,						\
		.ops = &clk_regmap_gate_ro_ops,				\
		.parent_hws = (const struct clk_hw *[]) {		\
			&s7d_##_name##_div.hw				\
		},							\
		.num_parents = 1,					\
	},								\
}

/*
 * The fixed PLL runs at 2 GHz. The divider outputs are gated by FIXPLL_CTRL4.
 * fclk_div3 is a divide-by-2 output (1 GHz) on rev A silicon, a defect fixed in
 * rev B. Only the rev B behaviour is modelled.
 */
S7D_FCLK_DIV(fclk_50m, 1, 40);
S7D_FCLK(fclk_50m, 8);
S7D_FCLK_DIV(fclk_div2, 1, 2);
S7D_FCLK(fclk_div2, 28);
S7D_FCLK_DIV(fclk_div2p5, 2, 5);
S7D_FCLK(fclk_div2p5, 16);
S7D_FCLK_DIV(fclk_div3, 1, 3);
S7D_FCLK(fclk_div3, 24);
S7D_FCLK_DIV(fclk_div4, 1, 4);
S7D_FCLK(fclk_div4, 25);
S7D_FCLK_DIV(fclk_div5, 1, 5);
S7D_FCLK(fclk_div5, 26);
S7D_FCLK_DIV(fclk_div7, 1, 7);
S7D_FCLK(fclk_div7, 27);

/*
 * The GP0, HIFI0 and HIFI1 PLLs share one layout. The reference is always
 * halved (EN0P5 is hard-wired in the vendor sequence) and the DCO is
 * reference / 2 * (m + frac). The post divider od is a power of two.
 */
#define S7D_PLL(_name, _ctrl0, _ctrl1, _ctrl3, _fw_name, _tbl, _frac_max,\
		_pll_flags, _init)					\
static struct clk_fixed_factor s7d_##_name##_pll_div2 = {		\
	.mult = 1,							\
	.div = 2,							\
	.hw.init = &(struct clk_init_data) {				\
		.name = #_name "_pll_div2",				\
		.ops = &clk_fixed_factor_ops,				\
		.parent_data = &(const struct clk_parent_data) {	\
			.fw_name = _fw_name,				\
		},							\
		.num_parents = 1,					\
	},								\
};									\
									\
static struct clk_regmap s7d_##_name##_pll_vco = {			\
	.data = &(struct meson_clk_pll_data) {				\
		.en = {							\
			.reg_off = (_ctrl1),				\
			.shift   = 27,					\
			.width   = 1,					\
		},							\
		.m = {							\
			.reg_off = (_ctrl0),				\
			.shift   = 0,					\
			.width   = 9,					\
		},							\
		.frac = {						\
			.reg_off = (_ctrl1),				\
			.shift   = 0,					\
			.width   = 17,					\
		},							\
		.l = {							\
			.reg_off = (_ctrl0),				\
			.shift   = 31,					\
			.width   = 1,					\
		},							\
		.rst = {						\
			.reg_off = (_ctrl0),				\
			.shift   = 29,					\
			.width   = 1,					\
		},							\
		.l_rst = {						\
			.reg_off = (_ctrl3),				\
			.shift   = 29,					\
			.width   = 1,					\
		},							\
		.table = (_tbl),					\
		.frac_max = (_frac_max),				\
		.init_regs = (_init),					\
		.init_count = ARRAY_SIZE(_init),			\
		.flags = CLK_MESON_PLL_RST_ACTIVE_LOW |			\
			 CLK_MESON_PLL_L_RST_ACTIVE_LOW |		\
			 (_pll_flags),					\
	},								\
	.hw.init = &(struct clk_init_data) {				\
		.name = #_name "_pll_vco",				\
		.ops = &meson_clk_pll_ops,				\
		.parent_hws = (const struct clk_hw *[]) {		\
			&s7d_##_name##_pll_div2.hw			\
		},							\
		.num_parents = 1,					\
	},								\
};									\
									\
static struct clk_regmap s7d_##_name##_pll = {				\
	.data = &(struct clk_regmap_div_data) {				\
		.offset = (_ctrl0),					\
		.shift = 20,						\
		.width = 3,						\
		.flags = CLK_DIVIDER_POWER_OF_TWO,			\
	},								\
	.hw.init = &(struct clk_init_data) {				\
		.name = #_name "_pll",					\
		.ops = &clk_regmap_divider_ops,				\
		.parent_hws = (const struct clk_hw *[]) {		\
			&s7d_##_name##_pll_vco.hw			\
		},							\
		.num_parents = 1,					\
		.flags = CLK_SET_RATE_PARENT,				\
	},								\
}

/* DCO = 1536 MHz (od 0) or 2304 MHz (od 1, 1152 MHz output) */
static const struct pll_params_table s7d_gp0_pll_table[] = {
	PLL_PARAMS(128, 1),
	PLL_PARAMS(192, 1),
	{ /* sentinel */ }
};

/* DCO = 1800 MHz or 1944 MHz */
static const struct pll_params_table s7d_hifi_pll_table[] = {
	PLL_PARAMS(150, 1),
	PLL_PARAMS(163, 1),
	{ /* sentinel */ }
};

static const struct reg_sequence s7d_gp0_pll_init_regs[] = {
	{ .reg = GP0PLL_CTRL0,	.def = 0x00010000 },
	{ .reg = GP0PLL_CTRL1,	.def = 0x11480000 },
	{ .reg = GP0PLL_CTRL2,	.def = 0x1219b010 },
	{ .reg = GP0PLL_CTRL3,	.def = 0x20008010 },
	{ .reg = GP0PLL_CTRL4,	.def = 0x1f01110f },
};

static const struct reg_sequence s7d_hifi0_pll_init_regs[] = {
	{ .reg = HIFI0PLL_CTRL0,	.def = 0x00010000 },
	{ .reg = HIFI0PLL_CTRL1,	.def = 0x11480000 },
	{ .reg = HIFI0PLL_CTRL2,	.def = 0x1219b010 },
	{ .reg = HIFI0PLL_CTRL3,	.def = 0x20008010 },
	{ .reg = HIFI0PLL_CTRL4,	.def = 0x1f01110f },
};

static const struct reg_sequence s7d_hifi1_pll_init_regs[] = {
	{ .reg = HIFI1PLL_CTRL0,	.def = 0x00010000 },
	{ .reg = HIFI1PLL_CTRL1,	.def = 0x11480000 },
	{ .reg = HIFI1PLL_CTRL2,	.def = 0x1219b010 },
	{ .reg = HIFI1PLL_CTRL3,	.def = 0x20008010 },
	{ .reg = HIFI1PLL_CTRL4,	.def = 0x1f01110f },
};

S7D_PLL(gp0, GP0PLL_CTRL0, GP0PLL_CTRL1, GP0PLL_CTRL3, "gp0",
	s7d_gp0_pll_table, 0, CLK_MESON_PLL_NOINIT_ENABLED,
	s7d_gp0_pll_init_regs);
S7D_PLL(hifi0, HIFI0PLL_CTRL0, HIFI0PLL_CTRL1, HIFI0PLL_CTRL3, "hifi0",
	s7d_hifi_pll_table, 100000, CLK_MESON_PLL_NOINIT_ENABLED,
	s7d_hifi0_pll_init_regs);
S7D_PLL(hifi1, HIFI1PLL_CTRL0, HIFI1PLL_CTRL1, HIFI1PLL_CTRL3, "hifi1",
	s7d_hifi_pll_table, 100000, CLK_MESON_PLL_NOINIT_ENABLED,
	s7d_hifi1_pll_init_regs);

static struct clk_hw *s7d_pll_hws[] = {
	[CLKID_FCLK_50M_DIV]		= &s7d_fclk_50m_div.hw,
	[CLKID_FCLK_50M]		= &s7d_fclk_50m.hw,
	[CLKID_FCLK_DIV2_DIV]		= &s7d_fclk_div2_div.hw,
	[CLKID_FCLK_DIV2]		= &s7d_fclk_div2.hw,
	[CLKID_FCLK_DIV2P5_DIV]		= &s7d_fclk_div2p5_div.hw,
	[CLKID_FCLK_DIV2P5]		= &s7d_fclk_div2p5.hw,
	[CLKID_FCLK_DIV3_DIV]		= &s7d_fclk_div3_div.hw,
	[CLKID_FCLK_DIV3]		= &s7d_fclk_div3.hw,
	[CLKID_FCLK_DIV4_DIV]		= &s7d_fclk_div4_div.hw,
	[CLKID_FCLK_DIV4]		= &s7d_fclk_div4.hw,
	[CLKID_FCLK_DIV5_DIV]		= &s7d_fclk_div5_div.hw,
	[CLKID_FCLK_DIV5]		= &s7d_fclk_div5.hw,
	[CLKID_FCLK_DIV7_DIV]		= &s7d_fclk_div7_div.hw,
	[CLKID_FCLK_DIV7]		= &s7d_fclk_div7.hw,
	[CLKID_GP0_PLL_DIV2]		= &s7d_gp0_pll_div2.hw,
	[CLKID_GP0_PLL_VCO]		= &s7d_gp0_pll_vco.hw,
	[CLKID_GP0_PLL]			= &s7d_gp0_pll.hw,
	[CLKID_HIFI0_PLL_DIV2]		= &s7d_hifi0_pll_div2.hw,
	[CLKID_HIFI0_PLL_VCO]		= &s7d_hifi0_pll_vco.hw,
	[CLKID_HIFI0_PLL]		= &s7d_hifi0_pll.hw,
	[CLKID_HIFI1_PLL_DIV2]		= &s7d_hifi1_pll_div2.hw,
	[CLKID_HIFI1_PLL_VCO]		= &s7d_hifi1_pll_vco.hw,
	[CLKID_HIFI1_PLL]		= &s7d_hifi1_pll.hw,
};

static const struct meson_clkc_data s7d_pll_clkc_data = {
	.hw_clks = {
		.hws = s7d_pll_hws,
		.num = ARRAY_SIZE(s7d_pll_hws),
	},
};

static const struct of_device_id s7d_pll_clkc_match_table[] = {
	{
		.compatible = "amlogic,s7d-pll-clkc",
		.data = &s7d_pll_clkc_data,
	},
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, s7d_pll_clkc_match_table);

static struct platform_driver s7d_pll_clkc_driver = {
	.probe		= meson_clkc_mmio_probe,
	.driver		= {
		.name	= "s7d-pll-clkc",
		.of_match_table = s7d_pll_clkc_match_table,
	},
};
module_platform_driver(s7d_pll_clkc_driver);

MODULE_DESCRIPTION("Amlogic S7D PLL Clock Controller driver");
MODULE_LICENSE("GPL");
MODULE_IMPORT_NS("CLK_MESON");
