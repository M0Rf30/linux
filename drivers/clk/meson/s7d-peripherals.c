// SPDX-License-Identifier: (GPL-2.0-only OR MIT)
/*
 * Amlogic S7D Peripherals Clock Controller Driver
 *
 * The system and AXI clocks are owned by the firmware and reached through
 * SCMI, as are the GP1 PLL and the PWM G..J clocks.
 */

#include <dt-bindings/clock/amlogic,s7d-peripherals-clkc.h>
#include <linux/clk-provider.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include "clk-regmap.h"
#include "clk-dualdiv.h"
#include "meson-clkc-utils.h"

#define RTC_BY_OSCIN_CTRL0			0x008
#define RTC_BY_OSCIN_CTRL1			0x00c
#define RTC_CTRL				0x010
#define SYS_CLK_EN0_REG0			0x044
#define SYS_CLK_EN0_REG1			0x048
#define SYS_CLK_EN0_REG2			0x04c
#define SYS_CLK_EN0_REG3			0x050
#define CECB_CTRL0				0x090
#define CECB_CTRL1				0x094
#define SC_CLK_CTRL				0x098
#define CLK12_24_CTRL				0x0a8
#define AXI_CLK_EN0				0x0ac
#define VPU_CLK_CTRL				0x0e8
#define MALI_CLK_CTRL				0x15c
#define MALI_STACK_CLK_CTRL			0x160
#define ETH_CLK_CTRL				0x164
#define NAND_CLK_CTRL				0x168
#define SD_EMMC_CLK_CTRL			0x16c
#define SPICC_CLK_CTRL				0x174
#define GEN_CLK_CTRL				0x178
#define SAR_CLK_CTRL0				0x17c
#define PWM_CLK_AB_CTRL				0x180
#define PWM_CLK_CD_CTRL				0x184
#define PWM_CLK_EF_CTRL				0x188
#define TS_CLK_CTRL				0x158
#define AMFC_CLK_CTRL				0x194

/*
 * Never reparent on a rate request: several parents are PLLs that may be off
 * (a reparent onto one stops e.g. the eMMC controller, whose registers then
 * abort). Parents come from assigned-clock-parents instead.
 */
#define S7D_COMP_SEL(_name, _reg, _shift, _mask, _pdata, _table) \
	MESON_COMP_SEL(s7d_, _name, _reg, _shift, _mask, _pdata, _table, 0, \
		       CLK_SET_RATE_NO_REPARENT)

#define S7D_COMP_DIV(_name, _reg, _shift, _width) \
	MESON_COMP_DIV(s7d_, _name, _reg, _shift, _width, 0, CLK_SET_RATE_PARENT)

#define S7D_COMP_GATE(_name, _reg, _bit, _iflags) \
	MESON_COMP_GATE(s7d_, _name, _reg, _bit, CLK_SET_RATE_PARENT | (_iflags))

/* Same offset in every dual divider: the bit field widths come from the vendor code */
#define S7D_DUALDIV(_prefix, _reg0, _reg1, _tbl)			\
	.data = &(struct meson_clk_dualdiv_data) {			\
		.n1 = {							\
			.reg_off = (_reg0),				\
			.shift   = 0,					\
			.width   = 12,					\
		},							\
		.n2 = {							\
			.reg_off = (_reg0),				\
			.shift   = 12,					\
			.width   = 12,					\
		},							\
		.m1 = {							\
			.reg_off = (_reg1),				\
			.shift   = 0,					\
			.width   = 12,					\
		},							\
		.m2 = {							\
			.reg_off = (_reg1),				\
			.shift   = 12,					\
			.width   = 12,					\
		},							\
		.dual = {						\
			.reg_off = (_reg0),				\
			.shift   = 28,					\
			.width   = 1,					\
		},							\
		.table = (_tbl),					\
	}

static const struct clk_parent_data s7d_xtal = { .fw_name = "xtal" };

static struct clk_regmap s7d_rtc_dualdiv_in = {
	.data = &(struct clk_regmap_gate_data) {
		.offset = RTC_BY_OSCIN_CTRL0,
		.bit_idx = 31,
	},
	.hw.init = &(struct clk_init_data) {
		.name = "rtc_dualdiv_in",
		.ops = &clk_regmap_gate_ops,
		.parent_data = &s7d_xtal,
		.num_parents = 1,
	},
};

static const struct meson_clk_dualdiv_param s7d_32k_div_table[] = {
	{ 733, 732, 8, 11, 1 },
	{ /* sentinel */ }
};

static struct clk_regmap s7d_rtc_dualdiv_div = {
	S7D_DUALDIV(rtc, RTC_BY_OSCIN_CTRL0, RTC_BY_OSCIN_CTRL1, s7d_32k_div_table),
	.hw.init = &(struct clk_init_data) {
		.name = "rtc_dualdiv_div",
		.ops = &meson_clk_dualdiv_ops,
		.parent_hws = (const struct clk_hw *[]) {
			&s7d_rtc_dualdiv_in.hw
		},
		.num_parents = 1,
	},
};

static struct clk_regmap s7d_rtc_dualdiv_sel = {
	.data = &(struct clk_regmap_mux_data) {
		.offset = RTC_BY_OSCIN_CTRL1,
		.mask = 0x1,
		.shift = 24,
	},
	.hw.init = &(struct clk_init_data) {
		.name = "rtc_dualdiv_sel",
		.ops = &clk_regmap_mux_ops,
		.parent_hws = (const struct clk_hw *[]) {
			&s7d_rtc_dualdiv_div.hw,
			&s7d_rtc_dualdiv_in.hw
		},
		.num_parents = 2,
		.flags = CLK_SET_RATE_PARENT,
	},
};

static struct clk_regmap s7d_rtc_dualdiv = {
	.data = &(struct clk_regmap_gate_data) {
		.offset = RTC_BY_OSCIN_CTRL0,
		.bit_idx = 30,
	},
	.hw.init = &(struct clk_init_data) {
		.name = "rtc_dualdiv",
		.ops = &clk_regmap_gate_ops,
		.parent_hws = (const struct clk_hw *[]) {
			&s7d_rtc_dualdiv_sel.hw
		},
		.num_parents = 1,
		.flags = CLK_SET_RATE_PARENT,
	},
};

static const struct clk_parent_data s7d_rtc_parents[] = {
	{ .fw_name = "xtal" },
	{ .hw = &s7d_rtc_dualdiv.hw }
};

static struct clk_regmap s7d_rtc = {
	.data = &(struct clk_regmap_mux_data) {
		.offset = RTC_CTRL,
		.mask = 0x3,
		.shift = 0,
	},
	.hw.init = &(struct clk_init_data) {
		.name = "rtc",
		.ops = &clk_regmap_mux_ops,
		.parent_data = s7d_rtc_parents,
		.num_parents = ARRAY_SIZE(s7d_rtc_parents),
		.flags = CLK_SET_RATE_PARENT,
	},
};

static const struct clk_parent_data s7d_sys_pclk_parents = { .fw_name = "sys_clk" };

#define S7D_SYS_PCLK(_name, _reg, _bit, _flags) \
	MESON_PCLK(s7d_##_name, _reg, _bit, &s7d_sys_pclk_parents, \
		   CLK_IGNORE_UNUSED | (_flags))

#define S7D_SYS_PCLK_RO(_name, _reg, _bit) \
	MESON_PCLK_RO(s7d_##_name, _reg, _bit, &s7d_sys_pclk_parents, \
		      CLK_IGNORE_UNUSED)

static S7D_SYS_PCLK(sys_am_axi, SYS_CLK_EN0_REG0, 0, 0);
static S7D_SYS_PCLK(sys_dos, SYS_CLK_EN0_REG0, 1, 0);
static S7D_SYS_PCLK(sys_eth_phy, SYS_CLK_EN0_REG0, 4, 0);
static S7D_SYS_PCLK(sys_mali, SYS_CLK_EN0_REG0, 6, 0);
static S7D_SYS_PCLK(sys_aocpu, SYS_CLK_EN0_REG0, 13, CLK_IS_CRITICAL);
static S7D_SYS_PCLK(sys_aucpu, SYS_CLK_EN0_REG0, 14, 0);
static S7D_SYS_PCLK(sys_cec, SYS_CLK_EN0_REG0, 16, 0);
static S7D_SYS_PCLK(sys_sd_emmc_a, SYS_CLK_EN0_REG0, 24, 0);
static S7D_SYS_PCLK(sys_sd_emmc_b, SYS_CLK_EN0_REG0, 25, 0);
static S7D_SYS_PCLK(sys_sd_emmc_c, SYS_CLK_EN0_REG0, 26, 0);
static S7D_SYS_PCLK(sys_sc, SYS_CLK_EN0_REG0, 27, 0);
static S7D_SYS_PCLK(sys_acodec, SYS_CLK_EN0_REG0, 28, 0);
static S7D_SYS_PCLK(sys_msr, SYS_CLK_EN0_REG0, 30, 0);
static S7D_SYS_PCLK(sys_ir_ctrl, SYS_CLK_EN0_REG0, 31, 0);
static S7D_SYS_PCLK(sys_audio, SYS_CLK_EN0_REG1, 0, 0);
static S7D_SYS_PCLK(sys_eth, SYS_CLK_EN0_REG1, 3, 0);
static S7D_SYS_PCLK(sys_uart_a, SYS_CLK_EN0_REG1, 5, 0);
static S7D_SYS_PCLK(sys_uart_b, SYS_CLK_EN0_REG1, 6, 0);
static S7D_SYS_PCLK(sys_uart_c, SYS_CLK_EN0_REG1, 7, 0);
static S7D_SYS_PCLK(sys_uart_d, SYS_CLK_EN0_REG1, 8, 0);
static S7D_SYS_PCLK(sys_uart_e, SYS_CLK_EN0_REG1, 9, 0);
static S7D_SYS_PCLK(sys_ts_pll, SYS_CLK_EN0_REG1, 16, 0);
static S7D_SYS_PCLK(sys_ge2d, SYS_CLK_EN0_REG1, 20, 0);
static S7D_SYS_PCLK(sys_spicc0, SYS_CLK_EN0_REG1, 21, 0);
static S7D_SYS_PCLK(sys_usb, SYS_CLK_EN0_REG1, 26, 0);
static S7D_SYS_PCLK(sys_i2c_m_a, SYS_CLK_EN0_REG1, 30, 0);
static S7D_SYS_PCLK(sys_i2c_m_b, SYS_CLK_EN0_REG1, 31, 0);
static S7D_SYS_PCLK(sys_i2c_m_c, SYS_CLK_EN0_REG2, 0, 0);
static S7D_SYS_PCLK(sys_i2c_m_d, SYS_CLK_EN0_REG2, 1, 0);
static S7D_SYS_PCLK(sys_i2c_m_e, SYS_CLK_EN0_REG2, 2, 0);
static S7D_SYS_PCLK(sys_hdmitx_apb, SYS_CLK_EN0_REG2, 4, 0);
static S7D_SYS_PCLK(sys_i2c_s_a, SYS_CLK_EN0_REG2, 5, 0);
static S7D_SYS_PCLK(sys_hdmi20_aes, SYS_CLK_EN0_REG2, 9, 0);
static S7D_SYS_PCLK_RO(sys_mmc_apb, SYS_CLK_EN0_REG2, 11);
static S7D_SYS_PCLK(sys_cpu_apb, SYS_CLK_EN0_REG2, 19, 0);
static S7D_SYS_PCLK(sys_vpu_intr, SYS_CLK_EN0_REG2, 25, 0);
static S7D_SYS_PCLK(sys_sar_adc, SYS_CLK_EN0_REG2, 28, 0);
static S7D_SYS_PCLK_RO(sys_pwm_j, SYS_CLK_EN0_REG2, 29);
static S7D_SYS_PCLK(sys_gic, SYS_CLK_EN0_REG2, 30, CLK_IS_CRITICAL);
static S7D_SYS_PCLK(sys_pwm_i, SYS_CLK_EN0_REG2, 31, 0);
static S7D_SYS_PCLK_RO(sys_pwm_h, SYS_CLK_EN0_REG3, 0);
static S7D_SYS_PCLK(sys_pwm_g, SYS_CLK_EN0_REG3, 1, 0);
static S7D_SYS_PCLK(sys_pwm_f, SYS_CLK_EN0_REG3, 2, 0);
static S7D_SYS_PCLK(sys_pwm_e, SYS_CLK_EN0_REG3, 3, 0);
static S7D_SYS_PCLK(sys_pwm_d, SYS_CLK_EN0_REG3, 4, 0);
static S7D_SYS_PCLK(sys_pwm_c, SYS_CLK_EN0_REG3, 5, 0);
static S7D_SYS_PCLK(sys_pwm_b, SYS_CLK_EN0_REG3, 6, 0);
static S7D_SYS_PCLK(sys_pwm_a, SYS_CLK_EN0_REG3, 7, 0);

static const struct clk_parent_data s7d_axi_pclk_parents = { .fw_name = "axi_clk" };

static MESON_PCLK_RO(s7d_axi_sys_nic, AXI_CLK_EN0, 0, &s7d_axi_pclk_parents, CLK_IGNORE_UNUSED);
static MESON_PCLK_RO(s7d_axi_rama, AXI_CLK_EN0, 1, &s7d_axi_pclk_parents, CLK_IGNORE_UNUSED);
static MESON_PCLK_RO(s7d_axi_dev0_mmc, AXI_CLK_EN0, 2, &s7d_axi_pclk_parents, CLK_IGNORE_UNUSED);

static struct clk_regmap s7d_cecb_dualdiv_in = {
	.data = &(struct clk_regmap_gate_data) {
		.offset = CECB_CTRL0,
		.bit_idx = 31,
	},
	.hw.init = &(struct clk_init_data) {
		.name = "cecb_dualdiv_in",
		.ops = &clk_regmap_gate_ops,
		.parent_data = &s7d_xtal,
		.num_parents = 1,
	},
};

static struct clk_regmap s7d_cecb_dualdiv_div = {
	S7D_DUALDIV(cecb, CECB_CTRL0, CECB_CTRL1, s7d_32k_div_table),
	.hw.init = &(struct clk_init_data) {
		.name = "cecb_dualdiv_div",
		.ops = &meson_clk_dualdiv_ops,
		.parent_hws = (const struct clk_hw *[]) {
			&s7d_cecb_dualdiv_in.hw
		},
		.num_parents = 1,
	},
};

static struct clk_regmap s7d_cecb_dualdiv_sel = {
	.data = &(struct clk_regmap_mux_data) {
		.offset = CECB_CTRL0,
		.mask = 0x1,
		.shift = 24,
	},
	.hw.init = &(struct clk_init_data) {
		.name = "cecb_dualdiv_sel",
		.ops = &clk_regmap_mux_ops,
		.parent_hws = (const struct clk_hw *[]) {
			&s7d_cecb_dualdiv_div.hw,
			&s7d_cecb_dualdiv_in.hw
		},
		.num_parents = 2,
		.flags = CLK_SET_RATE_PARENT,
	},
};

static struct clk_regmap s7d_cecb_dualdiv = {
	.data = &(struct clk_regmap_gate_data) {
		.offset = CECB_CTRL0,
		.bit_idx = 30,
	},
	.hw.init = &(struct clk_init_data) {
		.name = "cecb_dualdiv",
		.ops = &clk_regmap_gate_ops,
		.parent_hws = (const struct clk_hw *[]) {
			&s7d_cecb_dualdiv_sel.hw
		},
		.num_parents = 1,
		.flags = CLK_SET_RATE_PARENT,
	},
};

static struct clk_regmap s7d_cecb = {
	.data = &(struct clk_regmap_mux_data) {
		.offset = CECB_CTRL1,
		.mask = 0x1,
		.shift = 31,
	},
	.hw.init = &(struct clk_init_data) {
		.name = "cecb",
		.ops = &clk_regmap_mux_ops,
		.parent_hws = (const struct clk_hw *[]) {
			&s7d_cecb_dualdiv.hw,
			&s7d_rtc.hw
		},
		.num_parents = 2,
		.flags = CLK_SET_RATE_PARENT,
	},
};

static const struct clk_parent_data s7d_sc_parents[] = {
	{ .fw_name = "fclk_div2" },
	{ .fw_name = "fclk_div3" },
	{ .fw_name = "fclk_div5" },
	{ .fw_name = "xtal" }
};

static S7D_COMP_SEL(sc, SC_CLK_CTRL, 9, 0x3, s7d_sc_parents, NULL);
static S7D_COMP_DIV(sc, SC_CLK_CTRL, 0, 8);
static S7D_COMP_GATE(sc, SC_CLK_CTRL, 8, 0);

static struct clk_regmap s7d_clk_24m_in = {
	.data = &(struct clk_regmap_gate_data) {
		.offset = CLK12_24_CTRL,
		.bit_idx = 11,
	},
	.hw.init = &(struct clk_init_data) {
		.name = "clk_24m_in",
		.ops = &clk_regmap_gate_ops,
		.parent_data = &s7d_xtal,
		.num_parents = 1,
	},
};

static struct clk_fixed_factor s7d_clk_12m_div = {
	.mult = 1,
	.div = 2,
	.hw.init = &(struct clk_init_data) {
		.name = "clk_12m_div",
		.ops = &clk_fixed_factor_ops,
		.parent_hws = (const struct clk_hw *[]) {
			&s7d_clk_24m_in.hw
		},
		.num_parents = 1,
	},
};

static struct clk_regmap s7d_clk_12m = {
	.data = &(struct clk_regmap_mux_data) {
		.offset = CLK12_24_CTRL,
		.mask = 0x1,
		.shift = 10,
	},
	.hw.init = &(struct clk_init_data) {
		.name = "clk_12m",
		.ops = &clk_regmap_mux_ops,
		.parent_hws = (const struct clk_hw *[]) {
			&s7d_clk_24m_in.hw,
			&s7d_clk_12m_div.hw
		},
		.num_parents = 2,
	},
};

static u32 s7d_sd_emmc_parents_val_table[] = { 0, 1, 2, 3, 4, 6, 7 };
static const struct clk_parent_data s7d_sd_emmc_parents[] = {
	{ .fw_name = "xtal" },
	{ .fw_name = "fclk_div2" },
	{ .fw_name = "fclk_div3" },
	{ .fw_name = "hifi0_pll" },
	{ .fw_name = "fclk_div2p5" },
	{ .fw_name = "gp1_pll" },
	{ .fw_name = "gp0_pll" }
};

static S7D_COMP_SEL(sd_emmc_a, SD_EMMC_CLK_CTRL, 9, 0x7, s7d_sd_emmc_parents,
		    s7d_sd_emmc_parents_val_table);
static S7D_COMP_DIV(sd_emmc_a, SD_EMMC_CLK_CTRL, 0, 7);
static S7D_COMP_GATE(sd_emmc_a, SD_EMMC_CLK_CTRL, 7, 0);

static S7D_COMP_SEL(sd_emmc_b, SD_EMMC_CLK_CTRL, 25, 0x7, s7d_sd_emmc_parents,
		    s7d_sd_emmc_parents_val_table);
static S7D_COMP_DIV(sd_emmc_b, SD_EMMC_CLK_CTRL, 16, 7);
static S7D_COMP_GATE(sd_emmc_b, SD_EMMC_CLK_CTRL, 23, 0);

static S7D_COMP_SEL(sd_emmc_c, NAND_CLK_CTRL, 9, 0x7, s7d_sd_emmc_parents,
		    s7d_sd_emmc_parents_val_table);
static S7D_COMP_DIV(sd_emmc_c, NAND_CLK_CTRL, 0, 7);
static S7D_COMP_GATE(sd_emmc_c, NAND_CLK_CTRL, 7, 0);

static const struct clk_parent_data s7d_spicc0_parents[] = {
	{ .fw_name = "xtal" },
	{ .fw_name = "sys_clk" },
	{ .fw_name = "fclk_div4" },
	{ .fw_name = "fclk_div3" },
	{ .fw_name = "fclk_div2" },
	{ .fw_name = "fclk_div5" },
	{ .fw_name = "fclk_div7" },
	{ .fw_name = "gp1_pll" }
};

static S7D_COMP_SEL(spicc0, SPICC_CLK_CTRL, 7, 0x7, s7d_spicc0_parents, NULL);
static S7D_COMP_DIV(spicc0, SPICC_CLK_CTRL, 0, 6);
static S7D_COMP_GATE(spicc0, SPICC_CLK_CTRL, 6, 0);

static u32 s7d_pwm_parents_val_table[] = { 0, 2, 3 };
static const struct clk_parent_data s7d_pwm_parents[] = {
	{ .fw_name = "xtal" },
	{ .fw_name = "fclk_div4" },
	{ .fw_name = "fclk_div3" }
};

static S7D_COMP_SEL(pwm_a, PWM_CLK_AB_CTRL, 9, 0x3, s7d_pwm_parents,
		    s7d_pwm_parents_val_table);
static S7D_COMP_DIV(pwm_a, PWM_CLK_AB_CTRL, 0, 8);
static S7D_COMP_GATE(pwm_a, PWM_CLK_AB_CTRL, 8, 0);

static S7D_COMP_SEL(pwm_b, PWM_CLK_AB_CTRL, 25, 0x3, s7d_pwm_parents,
		    s7d_pwm_parents_val_table);
static S7D_COMP_DIV(pwm_b, PWM_CLK_AB_CTRL, 16, 8);
static S7D_COMP_GATE(pwm_b, PWM_CLK_AB_CTRL, 24, 0);

static S7D_COMP_SEL(pwm_c, PWM_CLK_CD_CTRL, 9, 0x3, s7d_pwm_parents,
		    s7d_pwm_parents_val_table);
static S7D_COMP_DIV(pwm_c, PWM_CLK_CD_CTRL, 0, 8);
static S7D_COMP_GATE(pwm_c, PWM_CLK_CD_CTRL, 8, 0);

static S7D_COMP_SEL(pwm_d, PWM_CLK_CD_CTRL, 25, 0x3, s7d_pwm_parents,
		    s7d_pwm_parents_val_table);
static S7D_COMP_DIV(pwm_d, PWM_CLK_CD_CTRL, 16, 8);
static S7D_COMP_GATE(pwm_d, PWM_CLK_CD_CTRL, 24, 0);

static S7D_COMP_SEL(pwm_e, PWM_CLK_EF_CTRL, 9, 0x3, s7d_pwm_parents,
		    s7d_pwm_parents_val_table);
static S7D_COMP_DIV(pwm_e, PWM_CLK_EF_CTRL, 0, 8);
static S7D_COMP_GATE(pwm_e, PWM_CLK_EF_CTRL, 8, 0);

static S7D_COMP_SEL(pwm_f, PWM_CLK_EF_CTRL, 25, 0x3, s7d_pwm_parents,
		    s7d_pwm_parents_val_table);
static S7D_COMP_DIV(pwm_f, PWM_CLK_EF_CTRL, 16, 8);
static S7D_COMP_GATE(pwm_f, PWM_CLK_EF_CTRL, 24, 0);

static const struct clk_parent_data s7d_sar_adc_parents[] = {
	{ .fw_name = "xtal" },
	{ .fw_name = "sys_clk" }
};

static S7D_COMP_SEL(sar_adc, SAR_CLK_CTRL0, 9, 0x3, s7d_sar_adc_parents, NULL);
static S7D_COMP_DIV(sar_adc, SAR_CLK_CTRL0, 0, 8);
static S7D_COMP_GATE(sar_adc, SAR_CLK_CTRL0, 8, 0);

static u32 s7d_gen_parents_val_table[] = { 0, 1, 5, 6, 7, 8, 19, 20, 21, 22, 23,
					   24 };
static const struct clk_parent_data s7d_gen_parents[] = {
	{ .fw_name = "xtal" },
	{ .hw = &s7d_rtc.hw },
	{ .fw_name = "gp0_pll" },
	{ .fw_name = "hifi1_pll" },
	{ .fw_name = "hifi0_pll" },
	{ .fw_name = "gp1_pll" },
	{ .fw_name = "fclk_div2" },
	{ .fw_name = "fclk_div2p5" },
	{ .fw_name = "fclk_div3" },
	{ .fw_name = "fclk_div4" },
	{ .fw_name = "fclk_div5" },
	{ .fw_name = "fclk_div7" }
};

static S7D_COMP_SEL(gen, GEN_CLK_CTRL, 12, 0x1f, s7d_gen_parents,
		    s7d_gen_parents_val_table);
static S7D_COMP_DIV(gen, GEN_CLK_CTRL, 0, 11);
static S7D_COMP_GATE(gen, GEN_CLK_CTRL, 11, 0);

static struct clk_regmap s7d_ts_div = {
	.data = &(struct clk_regmap_div_data) {
		.offset = TS_CLK_CTRL,
		.shift = 0,
		.width = 8,
	},
	.hw.init = &(struct clk_init_data) {
		.name = "ts_div",
		.ops = &clk_regmap_divider_ops,
		.parent_data = &s7d_xtal,
		.num_parents = 1,
	},
};

static struct clk_regmap s7d_ts = {
	.data = &(struct clk_regmap_gate_data) {
		.offset = TS_CLK_CTRL,
		.bit_idx = 8,
	},
	.hw.init = &(struct clk_init_data) {
		.name = "ts",
		.ops = &clk_regmap_gate_ops,
		.parent_hws = (const struct clk_hw *[]) {
			&s7d_ts_div.hw
		},
		.num_parents = 1,
		.flags = CLK_SET_RATE_PARENT,
	},
};

static const struct clk_parent_data s7d_fclk_div2_parent = { .fw_name = "fclk_div2" };

static struct clk_fixed_factor s7d_eth_125m_div = {
	.mult = 1,
	.div = 8,
	.hw.init = &(struct clk_init_data) {
		.name = "eth_125m_div",
		.ops = &clk_fixed_factor_ops,
		.parent_data = &s7d_fclk_div2_parent,
		.num_parents = 1,
	},
};

static struct clk_regmap s7d_eth_125m = {
	.data = &(struct clk_regmap_gate_data) {
		.offset = ETH_CLK_CTRL,
		.bit_idx = 7,
	},
	.hw.init = &(struct clk_init_data) {
		.name = "eth_125m",
		.ops = &clk_regmap_gate_ops,
		.parent_hws = (const struct clk_hw *[]) {
			&s7d_eth_125m_div.hw
		},
		.num_parents = 1,
	},
};

static struct clk_regmap s7d_eth_rmii_div = {
	.data = &(struct clk_regmap_div_data) {
		.offset = ETH_CLK_CTRL,
		.shift = 0,
		.width = 7,
	},
	.hw.init = &(struct clk_init_data) {
		.name = "eth_rmii_div",
		.ops = &clk_regmap_divider_ops,
		.parent_data = &s7d_fclk_div2_parent,
		.num_parents = 1,
	},
};

static struct clk_regmap s7d_eth_rmii = {
	.data = &(struct clk_regmap_gate_data) {
		.offset = ETH_CLK_CTRL,
		.bit_idx = 8,
	},
	.hw.init = &(struct clk_init_data) {
		.name = "eth_rmii",
		.ops = &clk_regmap_gate_ops,
		.parent_hws = (const struct clk_hw *[]) {
			&s7d_eth_rmii_div.hw
		},
		.num_parents = 1,
		.flags = CLK_SET_RATE_PARENT,
	},
};

static u32 s7d_vpu_parents_val_table[] = { 0, 1, 2, 3, 4, 6, 7 };
static const struct clk_parent_data s7d_vpu_parents[] = {
	{ .fw_name = "fclk_div3" },
	{ .fw_name = "fclk_div4" },
	{ .fw_name = "fclk_div5" },
	{ .fw_name = "fclk_div7" },
	{ .fw_name = "fclk_div2" },
	{ .fw_name = "hifi0_pll" },
	{ .fw_name = "gp1_pll" }
};

static S7D_COMP_SEL(vpu_0, VPU_CLK_CTRL, 9, 0x7, s7d_vpu_parents,
		    s7d_vpu_parents_val_table);
static S7D_COMP_DIV(vpu_0, VPU_CLK_CTRL, 0, 7);
static S7D_COMP_GATE(vpu_0, VPU_CLK_CTRL, 8, CLK_SET_RATE_GATE);

static S7D_COMP_SEL(vpu_1, VPU_CLK_CTRL, 25, 0x7, s7d_vpu_parents,
		    s7d_vpu_parents_val_table);
static S7D_COMP_DIV(vpu_1, VPU_CLK_CTRL, 16, 7);
static S7D_COMP_GATE(vpu_1, VPU_CLK_CTRL, 24, CLK_SET_RATE_GATE);

static struct clk_regmap s7d_vpu = {
	.data = &(struct clk_regmap_mux_data) {
		.offset = VPU_CLK_CTRL,
		.mask = 0x1,
		.shift = 31,
	},
	.hw.init = &(struct clk_init_data) {
		.name = "vpu",
		.ops = &clk_regmap_mux_ops,
		.parent_hws = (const struct clk_hw *[]) {
			&s7d_vpu_0.hw,
			&s7d_vpu_1.hw
		},
		.num_parents = 2,
		.flags = CLK_SET_RATE_PARENT | CLK_OPS_PARENT_ENABLE,
	},
};

static const struct clk_parent_data s7d_mali_parents[] = {
	{ .fw_name = "xtal" },
	{ .fw_name = "gp1_pll" },
	{ .fw_name = "hifi0_pll" },
	{ .fw_name = "fclk_div2p5" },
	{ .fw_name = "fclk_div3" },
	{ .fw_name = "fclk_div4" },
	{ .fw_name = "fclk_div5" },
	{ .fw_name = "fclk_div7" }
};

static S7D_COMP_SEL(mali_0, MALI_CLK_CTRL, 9, 0x7, s7d_mali_parents, NULL);
static S7D_COMP_DIV(mali_0, MALI_CLK_CTRL, 0, 7);
static S7D_COMP_GATE(mali_0, MALI_CLK_CTRL, 8, CLK_SET_RATE_GATE);

static S7D_COMP_SEL(mali_1, MALI_CLK_CTRL, 25, 0x7, s7d_mali_parents, NULL);
static S7D_COMP_DIV(mali_1, MALI_CLK_CTRL, 16, 7);
static S7D_COMP_GATE(mali_1, MALI_CLK_CTRL, 24, CLK_SET_RATE_GATE);

static struct clk_regmap s7d_mali = {
	.data = &(struct clk_regmap_mux_data) {
		.offset = MALI_CLK_CTRL,
		.mask = 0x1,
		.shift = 31,
	},
	.hw.init = &(struct clk_init_data) {
		.name = "mali",
		.ops = &clk_regmap_mux_ops,
		.parent_hws = (const struct clk_hw *[]) {
			&s7d_mali_0.hw,
			&s7d_mali_1.hw
		},
		.num_parents = 2,
		.flags = CLK_SET_RATE_PARENT | CLK_OPS_PARENT_ENABLE,
	},
};

static S7D_COMP_SEL(mali_stack_0, MALI_STACK_CLK_CTRL, 9, 0x7,
		    s7d_mali_parents, NULL);
static S7D_COMP_DIV(mali_stack_0, MALI_STACK_CLK_CTRL, 0, 7);
static S7D_COMP_GATE(mali_stack_0, MALI_STACK_CLK_CTRL, 8, CLK_SET_RATE_GATE);

static S7D_COMP_SEL(mali_stack_1, MALI_STACK_CLK_CTRL, 25, 0x7,
		    s7d_mali_parents, NULL);
static S7D_COMP_DIV(mali_stack_1, MALI_STACK_CLK_CTRL, 16, 7);
static S7D_COMP_GATE(mali_stack_1, MALI_STACK_CLK_CTRL, 24, CLK_SET_RATE_GATE);

static struct clk_regmap s7d_mali_stack = {
	.data = &(struct clk_regmap_mux_data) {
		.offset = MALI_STACK_CLK_CTRL,
		.mask = 0x1,
		.shift = 31,
	},
	.hw.init = &(struct clk_init_data) {
		.name = "mali_stack",
		.ops = &clk_regmap_mux_ops,
		.parent_hws = (const struct clk_hw *[]) {
			&s7d_mali_stack_0.hw,
			&s7d_mali_stack_1.hw
		},
		.num_parents = 2,
		.flags = CLK_SET_RATE_PARENT | CLK_OPS_PARENT_ENABLE,
	},
};

static const struct clk_parent_data s7d_amfc_parents[] = {
	{ .fw_name = "xtal" },
	{ .fw_name = "sys_clk" },
	{ .fw_name = "fclk_div2" },
	{ .fw_name = "fclk_div2p5" },
	{ .fw_name = "fclk_div3" },
	{ .fw_name = "fclk_div4" },
	{ .fw_name = "fclk_div5" },
	{ .fw_name = "fclk_div7" }
};

static S7D_COMP_SEL(amfc, AMFC_CLK_CTRL, 7, 0x7, s7d_amfc_parents, NULL);
static S7D_COMP_DIV(amfc, AMFC_CLK_CTRL, 0, 6);
static S7D_COMP_GATE(amfc, AMFC_CLK_CTRL, 6, 0);

static struct clk_hw *s7d_peripherals_hw_clks[] = {
	[CLKID_SYS_AM_AXI] = &s7d_sys_am_axi.hw,
	[CLKID_SYS_DOS] = &s7d_sys_dos.hw,
	[CLKID_SYS_ETH_PHY] = &s7d_sys_eth_phy.hw,
	[CLKID_SYS_MALI] = &s7d_sys_mali.hw,
	[CLKID_SYS_AOCPU] = &s7d_sys_aocpu.hw,
	[CLKID_SYS_AUCPU] = &s7d_sys_aucpu.hw,
	[CLKID_SYS_CEC] = &s7d_sys_cec.hw,
	[CLKID_SYS_SD_EMMC_A] = &s7d_sys_sd_emmc_a.hw,
	[CLKID_SYS_SD_EMMC_B] = &s7d_sys_sd_emmc_b.hw,
	[CLKID_SYS_SD_EMMC_C] = &s7d_sys_sd_emmc_c.hw,
	[CLKID_SYS_SC] = &s7d_sys_sc.hw,
	[CLKID_SYS_ACODEC] = &s7d_sys_acodec.hw,
	[CLKID_SYS_MSR] = &s7d_sys_msr.hw,
	[CLKID_SYS_IR_CTRL] = &s7d_sys_ir_ctrl.hw,
	[CLKID_SYS_AUDIO] = &s7d_sys_audio.hw,
	[CLKID_SYS_ETH] = &s7d_sys_eth.hw,
	[CLKID_SYS_UART_A] = &s7d_sys_uart_a.hw,
	[CLKID_SYS_UART_B] = &s7d_sys_uart_b.hw,
	[CLKID_SYS_UART_C] = &s7d_sys_uart_c.hw,
	[CLKID_SYS_UART_D] = &s7d_sys_uart_d.hw,
	[CLKID_SYS_UART_E] = &s7d_sys_uart_e.hw,
	[CLKID_SYS_TS_PLL] = &s7d_sys_ts_pll.hw,
	[CLKID_SYS_GE2D] = &s7d_sys_ge2d.hw,
	[CLKID_SYS_SPICC0] = &s7d_sys_spicc0.hw,
	[CLKID_SYS_USB] = &s7d_sys_usb.hw,
	[CLKID_SYS_I2C_M_A] = &s7d_sys_i2c_m_a.hw,
	[CLKID_SYS_I2C_M_B] = &s7d_sys_i2c_m_b.hw,
	[CLKID_SYS_I2C_M_C] = &s7d_sys_i2c_m_c.hw,
	[CLKID_SYS_I2C_M_D] = &s7d_sys_i2c_m_d.hw,
	[CLKID_SYS_I2C_M_E] = &s7d_sys_i2c_m_e.hw,
	[CLKID_SYS_HDMITX_APB] = &s7d_sys_hdmitx_apb.hw,
	[CLKID_SYS_I2C_S_A] = &s7d_sys_i2c_s_a.hw,
	[CLKID_SYS_HDMI20_AES] = &s7d_sys_hdmi20_aes.hw,
	[CLKID_SYS_MMC_APB] = &s7d_sys_mmc_apb.hw,
	[CLKID_SYS_CPU_APB] = &s7d_sys_cpu_apb.hw,
	[CLKID_SYS_VPU_INTR] = &s7d_sys_vpu_intr.hw,
	[CLKID_SYS_SAR_ADC] = &s7d_sys_sar_adc.hw,
	[CLKID_SYS_PWM_J] = &s7d_sys_pwm_j.hw,
	[CLKID_SYS_GIC] = &s7d_sys_gic.hw,
	[CLKID_SYS_PWM_I] = &s7d_sys_pwm_i.hw,
	[CLKID_SYS_PWM_H] = &s7d_sys_pwm_h.hw,
	[CLKID_SYS_PWM_G] = &s7d_sys_pwm_g.hw,
	[CLKID_SYS_PWM_F] = &s7d_sys_pwm_f.hw,
	[CLKID_SYS_PWM_E] = &s7d_sys_pwm_e.hw,
	[CLKID_SYS_PWM_D] = &s7d_sys_pwm_d.hw,
	[CLKID_SYS_PWM_C] = &s7d_sys_pwm_c.hw,
	[CLKID_SYS_PWM_B] = &s7d_sys_pwm_b.hw,
	[CLKID_SYS_PWM_A] = &s7d_sys_pwm_a.hw,
	[CLKID_AXI_SYS_NIC] = &s7d_axi_sys_nic.hw,
	[CLKID_AXI_RAMA] = &s7d_axi_rama.hw,
	[CLKID_AXI_DEV0_MMC] = &s7d_axi_dev0_mmc.hw,
	[CLKID_RTC_DUALDIV_IN] = &s7d_rtc_dualdiv_in.hw,
	[CLKID_RTC_DUALDIV_DIV] = &s7d_rtc_dualdiv_div.hw,
	[CLKID_RTC_DUALDIV_SEL] = &s7d_rtc_dualdiv_sel.hw,
	[CLKID_RTC_DUALDIV] = &s7d_rtc_dualdiv.hw,
	[CLKID_RTC] = &s7d_rtc.hw,
	[CLKID_CECB_DUALDIV_IN] = &s7d_cecb_dualdiv_in.hw,
	[CLKID_CECB_DUALDIV_DIV] = &s7d_cecb_dualdiv_div.hw,
	[CLKID_CECB_DUALDIV_SEL] = &s7d_cecb_dualdiv_sel.hw,
	[CLKID_CECB_DUALDIV] = &s7d_cecb_dualdiv.hw,
	[CLKID_CECB] = &s7d_cecb.hw,
	[CLKID_SC_SEL] = &s7d_sc_sel.hw,
	[CLKID_SC_DIV] = &s7d_sc_div.hw,
	[CLKID_SC] = &s7d_sc.hw,
	[CLKID_CLK_24M_IN] = &s7d_clk_24m_in.hw,
	[CLKID_CLK_12M_DIV] = &s7d_clk_12m_div.hw,
	[CLKID_CLK_12M] = &s7d_clk_12m.hw,
	[CLKID_SD_EMMC_A_SEL] = &s7d_sd_emmc_a_sel.hw,
	[CLKID_SD_EMMC_A_DIV] = &s7d_sd_emmc_a_div.hw,
	[CLKID_SD_EMMC_A] = &s7d_sd_emmc_a.hw,
	[CLKID_SD_EMMC_B_SEL] = &s7d_sd_emmc_b_sel.hw,
	[CLKID_SD_EMMC_B_DIV] = &s7d_sd_emmc_b_div.hw,
	[CLKID_SD_EMMC_B] = &s7d_sd_emmc_b.hw,
	[CLKID_SD_EMMC_C_SEL] = &s7d_sd_emmc_c_sel.hw,
	[CLKID_SD_EMMC_C_DIV] = &s7d_sd_emmc_c_div.hw,
	[CLKID_SD_EMMC_C] = &s7d_sd_emmc_c.hw,
	[CLKID_SPICC0_SEL] = &s7d_spicc0_sel.hw,
	[CLKID_SPICC0_DIV] = &s7d_spicc0_div.hw,
	[CLKID_SPICC0] = &s7d_spicc0.hw,
	[CLKID_PWM_A_SEL] = &s7d_pwm_a_sel.hw,
	[CLKID_PWM_A_DIV] = &s7d_pwm_a_div.hw,
	[CLKID_PWM_A] = &s7d_pwm_a.hw,
	[CLKID_PWM_B_SEL] = &s7d_pwm_b_sel.hw,
	[CLKID_PWM_B_DIV] = &s7d_pwm_b_div.hw,
	[CLKID_PWM_B] = &s7d_pwm_b.hw,
	[CLKID_PWM_C_SEL] = &s7d_pwm_c_sel.hw,
	[CLKID_PWM_C_DIV] = &s7d_pwm_c_div.hw,
	[CLKID_PWM_C] = &s7d_pwm_c.hw,
	[CLKID_PWM_D_SEL] = &s7d_pwm_d_sel.hw,
	[CLKID_PWM_D_DIV] = &s7d_pwm_d_div.hw,
	[CLKID_PWM_D] = &s7d_pwm_d.hw,
	[CLKID_PWM_E_SEL] = &s7d_pwm_e_sel.hw,
	[CLKID_PWM_E_DIV] = &s7d_pwm_e_div.hw,
	[CLKID_PWM_E] = &s7d_pwm_e.hw,
	[CLKID_PWM_F_SEL] = &s7d_pwm_f_sel.hw,
	[CLKID_PWM_F_DIV] = &s7d_pwm_f_div.hw,
	[CLKID_PWM_F] = &s7d_pwm_f.hw,
	[CLKID_SAR_ADC_SEL] = &s7d_sar_adc_sel.hw,
	[CLKID_SAR_ADC_DIV] = &s7d_sar_adc_div.hw,
	[CLKID_SAR_ADC] = &s7d_sar_adc.hw,
	[CLKID_GEN_SEL] = &s7d_gen_sel.hw,
	[CLKID_GEN_DIV] = &s7d_gen_div.hw,
	[CLKID_GEN] = &s7d_gen.hw,
	[CLKID_TS_DIV] = &s7d_ts_div.hw,
	[CLKID_TS] = &s7d_ts.hw,
	[CLKID_ETH_125M_DIV] = &s7d_eth_125m_div.hw,
	[CLKID_ETH_125M] = &s7d_eth_125m.hw,
	[CLKID_ETH_RMII_DIV] = &s7d_eth_rmii_div.hw,
	[CLKID_ETH_RMII] = &s7d_eth_rmii.hw,
	[CLKID_MALI_0_SEL] = &s7d_mali_0_sel.hw,
	[CLKID_MALI_0_DIV] = &s7d_mali_0_div.hw,
	[CLKID_MALI_0] = &s7d_mali_0.hw,
	[CLKID_MALI_1_SEL] = &s7d_mali_1_sel.hw,
	[CLKID_MALI_1_DIV] = &s7d_mali_1_div.hw,
	[CLKID_MALI_1] = &s7d_mali_1.hw,
	[CLKID_MALI] = &s7d_mali.hw,
	[CLKID_MALI_STACK_0_SEL] = &s7d_mali_stack_0_sel.hw,
	[CLKID_MALI_STACK_0_DIV] = &s7d_mali_stack_0_div.hw,
	[CLKID_MALI_STACK_0] = &s7d_mali_stack_0.hw,
	[CLKID_MALI_STACK_1_SEL] = &s7d_mali_stack_1_sel.hw,
	[CLKID_MALI_STACK_1_DIV] = &s7d_mali_stack_1_div.hw,
	[CLKID_MALI_STACK_1] = &s7d_mali_stack_1.hw,
	[CLKID_MALI_STACK] = &s7d_mali_stack.hw,
	[CLKID_AMFC_SEL] = &s7d_amfc_sel.hw,
	[CLKID_AMFC_DIV] = &s7d_amfc_div.hw,
	[CLKID_AMFC] = &s7d_amfc.hw,
	[CLKID_VPU_0_SEL] = &s7d_vpu_0_sel.hw,
	[CLKID_VPU_0_DIV] = &s7d_vpu_0_div.hw,
	[CLKID_VPU_0] = &s7d_vpu_0.hw,
	[CLKID_VPU_1_SEL] = &s7d_vpu_1_sel.hw,
	[CLKID_VPU_1_DIV] = &s7d_vpu_1_div.hw,
	[CLKID_VPU_1] = &s7d_vpu_1.hw,
	[CLKID_VPU] = &s7d_vpu.hw,
};

static const struct meson_clkc_data s7d_peripherals_clkc_data = {
	.hw_clks = {
		.hws = s7d_peripherals_hw_clks,
		.num = ARRAY_SIZE(s7d_peripherals_hw_clks),
	},
};

static const struct of_device_id s7d_peripherals_clkc_match_table[] = {
	{
		.compatible = "amlogic,s7d-peripherals-clkc",
		.data = &s7d_peripherals_clkc_data,
	},
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, s7d_peripherals_clkc_match_table);

static struct platform_driver s7d_peripherals_clkc_driver = {
	.probe		= meson_clkc_mmio_probe,
	.driver		= {
		.name	= "s7d-peripherals-clkc",
		.of_match_table = s7d_peripherals_clkc_match_table,
	},
};
module_platform_driver(s7d_peripherals_clkc_driver);

MODULE_DESCRIPTION("Amlogic S7D Peripherals Clock Controller driver");
MODULE_LICENSE("GPL");
MODULE_IMPORT_NS("CLK_MESON");
