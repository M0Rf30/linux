// SPDX-License-Identifier: GPL-2.0-only
/*
 * HDMI transmitter of the Amlogic S7D SoC.
 *
 * Unlike the older Meson SoCs this one has no Synopsys DW-HDMI core. The
 * controller has a byte-wide core register bank and a 32-bit "top" bank, both
 * reachable through secure monitor calls only. The PLL, the clock dividers and
 * the PHY live in the shared clock and analog register blocks.
 *
 * Supported: RGB 4:4:4 8 bit without scrambling, TMDS clock up to 340 MHz.
 */

#include <linux/arm-smccc.h>
#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/hdmi.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/math64.h>
#include <linux/media-bus-format.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/platform_device.h>
#include <linux/reset.h>

#include <drm/drm_atomic.h>
#include <drm/drm_atomic_helper.h>
#include <drm/drm_atomic_state_helper.h>
#include <drm/drm_bridge.h>
#include <drm/drm_edid.h>
#include <drm/drm_modes.h>
#include <drm/drm_print.h>

/* Secure monitor calls */
#define SMC_REG_READ			0x82000018
#define SMC_REG_WRITE			0x82000019
#define SMC_HDMITX			0x820000ab
#define  SMC_HDMITX_GET_RTERM		10

/* Top registers, 32 bit */
#define TOP_SW_RESET			0x000
#define TOP_CLK_CNTL			0x004
#define  TOP_CLK_AUD_MCLK_SPDIF		BIT(13)
#define  TOP_CLK_ENABLE			GENMASK(3, 0)
#define TOP_HPD_FILTER			0x008
#define TOP_INTR_MASKN			0x00c
#define TOP_INTR_STAT_CLR		0x014
#define TOP_BIST_CNTL			0x018
#define  TOP_BIST_TMDS_NORMAL		BIT(12)
#define TOP_TMDS_CLK_PTTN_01		0x028
#define TOP_TMDS_CLK_PTTN_23		0x02c
#define TOP_TMDS_CLK_PTTN_CNTL		0x030
#define TOP_INFILTER			0x074
#define TOP_SEC_SCRATCH			0x07c
#define TOP_HS_INTR_CNTL		0x084
#define TOP_HV_ACTIVE			0x08c

/* Core registers, 8 bit */
#define INTR3_MASK			0x0001
#define DDC_SLAVE			0x0003
#define DDC_SEGM			0x0004
#define DDC_OFFSET			0x0005
#define DDC_DIN_CNT1			0x0006
#define DDC_DIN_CNT2			0x0007
#define DDC_STATUS			0x0008
#define  DDC_STATUS_BUSLOW		BIT(6)
#define  DDC_STATUS_NACK		BIT(5)
#define  DDC_STATUS_INPROG		BIT(4)
#define DDC_CMD				0x0009
#define  DDC_CMD_ENHANCED_READ		0x04
#define  DDC_CMD_CLR_FIFO		0x09
#define  DDC_CMD_CLK_RESET		0x0a
#define  DDC_CMD_ABORT			0x0f
#define DDC_DATA			0x000a
#define DDC_DOUT_CNT			0x000b
#define  DDC_DOUT_CNT_MASK		GENMASK(4, 0)
#define AON_CYP_CTL			0x0018
#define SOC_FUNC_SEL			0x010b
#define CLKPWD				0x010d
#define PWD_SRST			0x0110
#define  PWD_SRST_FIFO			BIT(2)
#define PCLK2TMDS_MISC0			0x012a
#define CLK_DIV_CNTRL			0x012f
#define CLKRATIO			0x0235
#define P2T_CTRL			0x0236
#define HBLANK_REKEY_CONTROL		0x023c
#define HDPLL_FIX0			0x023d
#define FRL_LINK_RATE_CONFIG		0x029d
#define TEST_TXCTRL			0x02ca
#define SW_RST				0x0319
#define TPI_AVI_CHSUM			0x060c
#define TPI_SC				0x061a
#define  TPI_SC_HDMI			BIT(0)
#define  TPI_SC_AVMUTE_CLEAR		BIT(7)
#define VTEM_CTRL			0x06ed
#define GEN5_CTRL			0x06f7
#define TPI_DDC_MASTER_EN		0x06f8
#define  TPI_DDC_MASTER_EN_HW		BIT(7)
#define SCRCTL				0x0900
#define VP_OUTPUT_MAPPING		0x0b44
#define VP_OUTPUT_MASK			0x0b46

/* Clock controller, relative to the "clk" region (0xfe0000c0) */
#define VID_CLK0_CTRL			0x00
#define  VID_CLK0_SEL			GENMASK(18, 16)
#define  VID_CLK0_SEL_PIX		3
#define  VID_CLK0_EN			BIT(19)
#define  VID_CLK0_DIV_EN		GENMASK(2, 0)
#define VID_CLK0_CTRL2			0x04
#define  VID_CLK0_CTRL2_ENCP		BIT(2)
#define  VID_CLK0_CTRL2_PIXEL		BIT(5)
#define  VID_CLK0_CTRL2_FE		BIT(9)
#define  VID_CLK0_CTRL2_PNX		BIT(10)
#define VID_CLK0_DIV			0x08
#define  VID_CLK0_DIV_ENCP		GENMASK(27, 24)
#define  VID_CLK0_DIV_XD		GENMASK(7, 0)
#define ENC_HDMI_CLK_CTRL		0x1c
#define  ENC_HDMI_CLK_EN		(BIT(20) | BIT(12) | BIT(4))
#define HDMI_CLK_CTRL			0x20
#define HTX_CLK_CTRL0			0x5c
/* fclk_div5 / 2 = 200 MHz, enabled */
#define  HTX_CLK_200M			(3 << 9 | BIT(8) | 1)

/* PLL */
#define PLL_CTRL0			0x00
#define  PLL_LOCK			BIT(31)
#define  PLL_OD0			GENMASK(25, 20)
#define PLL_CTRL1			0x04
#define PLL_CTRL2			0x08
#define PLL_CTRL3			0x0c
#define  PLL_OD2			GENMASK(29, 24)
#define  PLL_OD1			GENMASK(23, 22)
#define  PLL_HDMI_CLK_SEL		BIT(19)
#define  PLL_FRAC_BITS			17
#define PLL_VCO_MIN_KHZ			3000000
#define PLL_REF_KHZ			12000

/* PHY */
#define PHY_CTRL0			0x00
#define PHY_CTRL1			0x04
#define PHY_CTRL3			0x0c
#define PHY_CTRL5			0x14

/* Memory power-down control of the HDMI FIFOs */
#define MEM_PD_HDMI			GENMASK(15, 8)

#define DDC_FIFO_SIZE			16
#define DDC_EDID_SLAVE			0xa0

#define MAX_TMDS_KHZ			340000

struct meson_s7d_hdmi {
	struct drm_bridge bridge;
	struct device *dev;
	phys_addr_t core;
	phys_addr_t top;
	void __iomem *clk;
	void __iomem *pll;
	void __iomem *phy;
	void __iomem *mem_pd;
	struct reset_control *rst;
	struct gpio_desc *hpd;
	u32 rterm;
	/* Serialises the DDC master with controller resets */
	struct mutex lock;
};

#define bridge_to_s7d_hdmi(b) container_of(b, struct meson_s7d_hdmi, bridge)

static void top_write(struct meson_s7d_hdmi *hdmi, u32 reg, u32 val)
{
	struct arm_smccc_res res;

	arm_smccc_smc(SMC_REG_WRITE, hdmi->top + reg, val, 32, 0, 0, 0, 0, &res);
}

static void core_write(struct meson_s7d_hdmi *hdmi, u32 reg, u8 val)
{
	struct arm_smccc_res res;

	arm_smccc_smc(SMC_REG_WRITE, hdmi->core + reg, val, 8, 0, 0, 0, 0, &res);
}

static u8 core_read(struct meson_s7d_hdmi *hdmi, u32 reg)
{
	struct arm_smccc_res res;

	arm_smccc_smc(SMC_REG_READ, hdmi->core + reg, 8, 0, 0, 0, 0, 0, &res);

	return res.a0;
}

static void core_update(struct meson_s7d_hdmi *hdmi, u32 reg, u8 mask, u8 val)
{
	core_write(hdmi, reg, (core_read(hdmi, reg) & ~mask) | val);
}

static void reg_update(void __iomem *reg, u32 mask, u32 val)
{
	writel((readl(reg) & ~mask) | val, reg);
}

/* Bring the controller out of reset with its DDC master usable */
static void meson_s7d_hdmi_hw_init(struct meson_s7d_hdmi *hdmi)
{
	writel(HTX_CLK_200M, hdmi->clk + HDMI_CLK_CTRL);
	/* The upper half is a second 200 MHz clock with the same layout */
	writel(HTX_CLK_200M << 16 | HTX_CLK_200M, hdmi->clk + HTX_CLK_CTRL0);
	reg_update(hdmi->mem_pd, MEM_PD_HDMI, 0);

	top_write(hdmi, TOP_SW_RESET, 0);
	/* Enable access to the core registers */
	top_write(hdmi, TOP_SEC_SCRATCH, 1);
	core_write(hdmi, INTR3_MASK, 0xff);

	top_write(hdmi, TOP_INTR_MASKN, 0);
	top_write(hdmi, TOP_INTR_STAT_CLR, 0x1ff);
	top_write(hdmi, TOP_CLK_CNTL, TOP_CLK_AUD_MCLK_SPDIF | TOP_CLK_ENABLE);
	top_write(hdmi, TOP_INFILTER, BIT(24));

	core_update(hdmi, AON_CYP_CTL, GENMASK(1, 0), 2);
	core_update(hdmi, PCLK2TMDS_MISC0, GENMASK(1, 0), 0);
	core_update(hdmi, HBLANK_REKEY_CONTROL, BIT(6), BIT(6));
	core_update(hdmi, HDPLL_FIX0, BIT(0), 0);
}

static int meson_s7d_hdmi_set_pll(struct meson_s7d_hdmi *hdmi, u32 tmds_khz)
{
	u32 vco = tmds_khz * 10;
	unsigned int od = 0, od00, od01, od20;
	u32 frac, val;

	/* The VCO runs between 3 and 6 GHz, followed by power of two dividers */
	while (vco <= PLL_VCO_MIN_KHZ) {
		vco *= 2;
		od++;
	}
	od00 = min(od, 3);
	od01 = min(od - od00, 3);
	od20 = od - od00 - od01;

	frac = div_u64((u64)(vco % PLL_REF_KHZ) << PLL_FRAC_BITS, PLL_REF_KHZ);

	writel(0x17000 | vco / PLL_REF_KHZ, hdmi->pll + PLL_CTRL0);
	writel(0x9040137d, hdmi->pll + PLL_CTRL1);
	writel(0x04000000, hdmi->pll + PLL_CTRL2);
	writel(0x01160000 | frac, hdmi->pll + PLL_CTRL3);
	reg_update(hdmi->pll + PLL_CTRL0, 0, BIT(28));
	udelay(10);
	reg_update(hdmi->pll + PLL_CTRL0, 0, BIT(18));
	udelay(10);
	reg_update(hdmi->pll + PLL_CTRL0, BIT(18), BIT(30));
	usleep_range(80, 120);
	reg_update(hdmi->pll + PLL_CTRL0, 0, BIT(29));
	usleep_range(80, 120);

	if (readl_poll_timeout(hdmi->pll + PLL_CTRL0, val, val & PLL_LOCK,
			       20, 2000)) {
		dev_err(hdmi->dev, "PLL did not lock at %u kHz\n", vco);
		return -ETIMEDOUT;
	}

	reg_update(hdmi->pll + PLL_CTRL3, PLL_OD2 | PLL_OD1 | PLL_HDMI_CLK_SEL,
		   FIELD_PREP(PLL_OD2, od20 << 3 | (od20 + 1)) |
		   PLL_HDMI_CLK_SEL);
	reg_update(hdmi->pll + PLL_CTRL0, PLL_OD0,
		   FIELD_PREP(PLL_OD0, od01 << 3 | od00));

	return 0;
}

/* Encoder, pixel and front-end clocks all run at the pixel rate */
static void meson_s7d_hdmi_set_clocks(struct meson_s7d_hdmi *hdmi)
{
	reg_update(hdmi->clk + VID_CLK0_DIV, VID_CLK0_DIV_XD | VID_CLK0_DIV_ENCP, 0);
	reg_update(hdmi->clk + VID_CLK0_CTRL, VID_CLK0_SEL,
		   VID_CLK0_EN | VID_CLK0_DIV_EN |
		   FIELD_PREP(VID_CLK0_SEL, VID_CLK0_SEL_PIX));
	reg_update(hdmi->clk + VID_CLK0_CTRL2, 0,
		   VID_CLK0_CTRL2_ENCP | VID_CLK0_CTRL2_PIXEL |
		   VID_CLK0_CTRL2_FE | VID_CLK0_CTRL2_PNX);
	writel(0, hdmi->clk + ENC_HDMI_CLK_CTRL);
	writel(ENC_HDMI_CLK_EN, hdmi->clk + ENC_HDMI_CLK_CTRL);
}

static void meson_s7d_hdmi_phy_on(struct meson_s7d_hdmi *hdmi, u32 tmds_khz)
{
	int i;

	writel(0, hdmi->phy + PHY_CTRL0);
	writel(0x03920000, hdmi->phy + PHY_CTRL1);
	writel(0x03900000, hdmi->phy + PHY_CTRL1);
	msleep(20);
	for (i = 0; i < 3; i++) {
		writel(0x0390000f, hdmi->phy + PHY_CTRL1);
		usleep_range(2000, 2500);
		writel(0x0390000e, hdmi->phy + PHY_CTRL1);
		usleep_range(2000, 2500);
	}

	writel(0x2555, hdmi->phy + PHY_CTRL5);
	writel((tmds_khz > 300000 ? 0x3cafb :
		tmds_khz > 150000 ? 0x380dd : 0x2038088) | hdmi->rterm << 28,
	       hdmi->phy + PHY_CTRL0);
	writel(0x4ef00b, hdmi->phy + PHY_CTRL3);
	usleep_range(100, 150);
	reg_update(hdmi->phy + PHY_CTRL3, GENMASK(11, 10), GENMASK(11, 10) | BIT(4));
	usleep_range(1000, 1500);
	reg_update(hdmi->phy + PHY_CTRL3, 0, GENMASK(29, 28));
}

static void meson_s7d_hdmi_set_avi(struct meson_s7d_hdmi *hdmi,
				   const struct drm_connector *connector,
				   const struct drm_display_mode *mode)
{
	u8 buf[HDMI_INFOFRAME_SIZE(AVI)];
	struct hdmi_avi_infoframe frame;
	int i, ret;

	ret = drm_hdmi_avi_infoframe_from_display_mode(&frame, connector, mode);
	if (ret)
		goto err;

	/* The encoder applies the same range in its RGB conversion */
	drm_hdmi_avi_infoframe_quant_range(&frame, connector, mode,
					   drm_default_rgb_quant_range(mode));

	ret = hdmi_avi_infoframe_pack(&frame, buf, sizeof(buf));
	if (ret < 0)
		goto err;

	/* The header is fixed in hardware; the last byte latches the frame */
	for (i = HDMI_INFOFRAME_HEADER_SIZE - 1; i < sizeof(buf); i++)
		core_write(hdmi, TPI_AVI_CHSUM + i - (HDMI_INFOFRAME_HEADER_SIZE - 1),
			   buf[i]);
	return;
err:
	dev_err(hdmi->dev, "failed to set the AVI infoframe: %d\n", ret);
}

static void meson_s7d_hdmi_setup(struct meson_s7d_hdmi *hdmi,
				 const struct drm_connector *connector,
				 const struct drm_display_mode *mode)
{
	bool is_hdmi = connector->display_info.is_hdmi;

	/* TMDS clock pattern for a 1:10 bit clock ratio */
	top_write(hdmi, TOP_TMDS_CLK_PTTN_01, 0x001f001f);
	top_write(hdmi, TOP_TMDS_CLK_PTTN_23, 0x001f001f);
	top_write(hdmi, TOP_TMDS_CLK_PTTN_CNTL, 1);
	top_write(hdmi, TOP_BIST_CNTL, TOP_BIST_TMDS_NORMAL);
	top_write(hdmi, TOP_HPD_FILTER, 8U << 28 | 7 << 12);

	/* 8 bit per component, no scrambling, no FRL */
	core_write(hdmi, P2T_CTRL, 0);
	core_write(hdmi, SCRCTL, BIT(5));
	core_update(hdmi, FRL_LINK_RATE_CONFIG, GENMASK(3, 0), 0);
	core_write(hdmi, SW_RST, 0);
	core_write(hdmi, CLK_DIV_CNTRL, 1);
	core_write(hdmi, CLKPWD, 0xf4);
	core_write(hdmi, SOC_FUNC_SEL, 0x01);
	core_write(hdmi, TEST_TXCTRL, 0x02);
	core_write(hdmi, CLKRATIO, 0x8a);

	/* Pass the three components through unchanged */
	core_write(hdmi, VP_OUTPUT_MAPPING, 0x40);
	core_write(hdmi, VP_OUTPUT_MAPPING + 1, 0x04);
	core_write(hdmi, VP_OUTPUT_MASK, 0);

	core_write(hdmi, VTEM_CTRL, 0x04);
	core_write(hdmi, GEN5_CTRL, 0x04);
	top_write(hdmi, TOP_HS_INTR_CNTL, 0x010);
	top_write(hdmi, TOP_HV_ACTIVE, mode->vdisplay << 16 | mode->hdisplay);

	core_update(hdmi, PWD_SRST, PWD_SRST_FIFO, PWD_SRST_FIFO);
	core_update(hdmi, PWD_SRST, PWD_SRST_FIFO, 0);

	core_write(hdmi, TPI_SC,
		   TPI_SC_AVMUTE_CLEAR | (is_hdmi ? TPI_SC_HDMI : 0));
	if (is_hdmi)
		meson_s7d_hdmi_set_avi(hdmi, connector, mode);
}

static const struct drm_display_mode *
meson_s7d_hdmi_get_mode(struct drm_bridge *bridge,
			struct drm_atomic_commit *state,
			struct drm_connector **connector)
{
	struct drm_connector_state *conn_state;

	*connector = drm_atomic_get_new_connector_for_encoder(state, bridge->encoder);
	if (WARN_ON(!*connector))
		return NULL;

	conn_state = drm_atomic_get_new_connector_state(state, *connector);

	return &drm_atomic_get_new_crtc_state(state, conn_state->crtc)->adjusted_mode;
}

/* The video encoder needs its clock before it is started */
static void meson_s7d_hdmi_atomic_pre_enable(struct drm_bridge *bridge,
					     struct drm_atomic_commit *state)
{
	struct meson_s7d_hdmi *hdmi = bridge_to_s7d_hdmi(bridge);
	const struct drm_display_mode *mode;
	struct drm_connector *connector;

	mode = meson_s7d_hdmi_get_mode(bridge, state, &connector);
	if (!mode)
		return;

	guard(mutex)(&hdmi->lock);

	if (reset_control_reset(hdmi->rst))
		dev_warn(hdmi->dev, "reset failed\n");
	meson_s7d_hdmi_hw_init(hdmi);
	if (!meson_s7d_hdmi_set_pll(hdmi, mode->clock))
		meson_s7d_hdmi_set_clocks(hdmi);
}

static void meson_s7d_hdmi_atomic_enable(struct drm_bridge *bridge,
					 struct drm_atomic_commit *state)
{
	struct meson_s7d_hdmi *hdmi = bridge_to_s7d_hdmi(bridge);
	const struct drm_display_mode *mode;
	struct drm_connector *connector;

	mode = meson_s7d_hdmi_get_mode(bridge, state, &connector);
	if (!mode)
		return;

	guard(mutex)(&hdmi->lock);

	meson_s7d_hdmi_setup(hdmi, connector, mode);
	meson_s7d_hdmi_phy_on(hdmi, mode->clock);
}

static void meson_s7d_hdmi_atomic_disable(struct drm_bridge *bridge,
					  struct drm_atomic_commit *state)
{
	struct meson_s7d_hdmi *hdmi = bridge_to_s7d_hdmi(bridge);

	writel(0, hdmi->phy + PHY_CTRL3);
	writel(0, hdmi->phy + PHY_CTRL0);
}

static enum drm_mode_status
meson_s7d_hdmi_mode_valid(struct drm_bridge *bridge,
			  const struct drm_display_info *info,
			  const struct drm_display_mode *mode)
{
	if (mode->flags & (DRM_MODE_FLAG_INTERLACE | DRM_MODE_FLAG_DBLCLK))
		return MODE_BAD;
	if (mode->clock < 25000)
		return MODE_CLOCK_LOW;
	if (mode->clock > MAX_TMDS_KHZ)
		return MODE_CLOCK_HIGH;

	return MODE_OK;
}

static enum drm_connector_status
meson_s7d_hdmi_detect(struct drm_bridge *bridge, struct drm_connector *connector)
{
	struct meson_s7d_hdmi *hdmi = bridge_to_s7d_hdmi(bridge);

	return gpiod_get_value_cansleep(hdmi->hpd) > 0 ?
		connector_status_connected : connector_status_disconnected;
}

static int meson_s7d_hdmi_ddc_read(struct meson_s7d_hdmi *hdmi, u8 segment,
				   u8 offset, u8 *buf, size_t len)
{
	unsigned int tries = 200;
	int ret = 0;
	u8 status, count;

	if (read_poll_timeout(core_read, status, !(status & DDC_STATUS_INPROG),
			      2000, 10000, false, hdmi, DDC_STATUS))
		return -EBUSY;

	core_update(hdmi, TPI_DDC_MASTER_EN, 0, TPI_DDC_MASTER_EN_HW);
	core_write(hdmi, DDC_SLAVE, DDC_EDID_SLAVE);
	core_write(hdmi, DDC_SEGM, segment);
	core_write(hdmi, DDC_OFFSET, offset);
	core_write(hdmi, DDC_CMD, DDC_CMD_CLR_FIFO);
	core_write(hdmi, DDC_DIN_CNT2, len >> 8);
	core_write(hdmi, DDC_DIN_CNT1, len);
	core_write(hdmi, DDC_CMD, DDC_CMD_ENHANCED_READ);

	while (len) {
		count = core_read(hdmi, DDC_DOUT_CNT) & DDC_DOUT_CNT_MASK;
		if (count > min_t(size_t, len, DDC_FIFO_SIZE)) {
			ret = -EIO;
			break;
		}
		len -= count;
		if (count) {
			while (count--)
				*buf++ = core_read(hdmi, DDC_DATA);
			continue;
		}

		status = core_read(hdmi, DDC_STATUS);
		if (status & (DDC_STATUS_BUSLOW | DDC_STATUS_NACK)) {
			core_write(hdmi, DDC_STATUS, 0);
			ret = -ENXIO;
			break;
		}
		if (!--tries) {
			ret = -ETIMEDOUT;
			break;
		}
		usleep_range(1000, 1500);
	}

	if (ret) {
		core_write(hdmi, DDC_CMD, DDC_CMD_ABORT);
		udelay(2);
		core_write(hdmi, DDC_CMD, DDC_CMD_CLK_RESET);
	}
	core_update(hdmi, TPI_DDC_MASTER_EN, TPI_DDC_MASTER_EN_HW, 0);

	return ret;
}

static int meson_s7d_hdmi_get_edid_block(void *data, u8 *buf, unsigned int block,
					 size_t len)
{
	struct meson_s7d_hdmi *hdmi = data;

	guard(mutex)(&hdmi->lock);

	return meson_s7d_hdmi_ddc_read(hdmi, block / 2,
				       (block % 2) * EDID_LENGTH, buf, len);
}

static const struct drm_edid *
meson_s7d_hdmi_edid_read(struct drm_bridge *bridge,
			 struct drm_connector *connector)
{
	return drm_edid_read_custom(connector, meson_s7d_hdmi_get_edid_block,
				    bridge_to_s7d_hdmi(bridge));
}

static int meson_s7d_hdmi_attach(struct drm_bridge *bridge,
				 struct drm_encoder *encoder,
				 enum drm_bridge_attach_flags flags)
{
	return flags & DRM_BRIDGE_ATTACH_NO_CONNECTOR ? 0 : -EINVAL;
}

/*
 * The controller takes YUV from the encoder's point of view: the conversion to
 * RGB happens at the very end of the video pipeline.
 */
static u32 *
meson_s7d_hdmi_get_input_bus_fmts(struct drm_bridge *bridge,
				  struct drm_bridge_state *bridge_state,
				  struct drm_crtc_state *crtc_state,
				  struct drm_connector_state *conn_state,
				  u32 output_fmt, unsigned int *num_input_fmts)
{
	u32 *fmts = kmalloc(sizeof(*fmts), GFP_KERNEL);

	*num_input_fmts = fmts ? 1 : 0;
	if (fmts)
		*fmts = MEDIA_BUS_FMT_YUV8_1X24;

	return fmts;
}

static const struct drm_bridge_funcs meson_s7d_hdmi_bridge_funcs = {
	.attach = meson_s7d_hdmi_attach,
	.mode_valid = meson_s7d_hdmi_mode_valid,
	.detect = meson_s7d_hdmi_detect,
	.edid_read = meson_s7d_hdmi_edid_read,
	.atomic_pre_enable = meson_s7d_hdmi_atomic_pre_enable,
	.atomic_enable = meson_s7d_hdmi_atomic_enable,
	.atomic_disable = meson_s7d_hdmi_atomic_disable,
	.atomic_get_input_bus_fmts = meson_s7d_hdmi_get_input_bus_fmts,
	.atomic_duplicate_state = drm_atomic_helper_bridge_duplicate_state,
	.atomic_destroy_state = drm_atomic_helper_bridge_destroy_state,
	.atomic_reset = drm_atomic_helper_bridge_reset,
};

/* These windows sit inside the clock controllers, so do not claim them */
static void __iomem *meson_s7d_hdmi_map(struct platform_device *pdev,
					const char *name)
{
	struct resource *res;

	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, name);

	return res ? devm_ioremap(&pdev->dev, res->start, resource_size(res)) : NULL;
}

static int meson_s7d_hdmi_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct clk_bulk_data *clks;
	struct meson_s7d_hdmi *hdmi;
	struct resource *core, *top;
	struct arm_smccc_res res;
	int ret;

	hdmi = devm_drm_bridge_alloc(dev, struct meson_s7d_hdmi, bridge,
				     &meson_s7d_hdmi_bridge_funcs);
	if (IS_ERR(hdmi))
		return PTR_ERR(hdmi);

	hdmi->dev = dev;
	platform_set_drvdata(pdev, hdmi);

	ret = devm_mutex_init(dev, &hdmi->lock);
	if (ret)
		return ret;

	core = platform_get_resource_byname(pdev, IORESOURCE_MEM, "core");
	top = platform_get_resource_byname(pdev, IORESOURCE_MEM, "top");
	hdmi->clk = meson_s7d_hdmi_map(pdev, "clk");
	hdmi->pll = meson_s7d_hdmi_map(pdev, "pll");
	hdmi->phy = meson_s7d_hdmi_map(pdev, "phy");
	hdmi->mem_pd = meson_s7d_hdmi_map(pdev, "mem-pd");
	if (!core || !top || !hdmi->clk || !hdmi->pll || !hdmi->phy || !hdmi->mem_pd)
		return dev_err_probe(dev, -EINVAL, "missing registers\n");
	hdmi->core = core->start;
	hdmi->top = top->start;

	hdmi->rst = devm_reset_control_array_get_exclusive(dev);
	if (IS_ERR(hdmi->rst))
		return dev_err_probe(dev, PTR_ERR(hdmi->rst), "no resets\n");

	hdmi->hpd = devm_gpiod_get(dev, "hpd", GPIOD_IN);
	if (IS_ERR(hdmi->hpd))
		return dev_err_probe(dev, PTR_ERR(hdmi->hpd), "no hot-plug GPIO\n");

	ret = devm_clk_bulk_get_all_enabled(dev, &clks);
	if (ret < 0)
		return dev_err_probe(dev, ret, "failed to enable clocks\n");

	/* Factory-calibrated termination, 0 when the chip has none */
	arm_smccc_smc(SMC_HDMITX, SMC_HDMITX_GET_RTERM, 0, 0, 0, 0, 0, 0, &res);
	hdmi->rterm = res.a0 & 0xf ?: 8;

	ret = reset_control_reset(hdmi->rst);
	if (ret)
		return dev_err_probe(dev, ret, "reset failed\n");
	meson_s7d_hdmi_hw_init(hdmi);

	hdmi->bridge.of_node = dev->of_node;
	hdmi->bridge.type = DRM_MODE_CONNECTOR_HDMIA;
	hdmi->bridge.ops = DRM_BRIDGE_OP_DETECT | DRM_BRIDGE_OP_EDID;

	return devm_drm_bridge_add(dev, &hdmi->bridge);
}

static const struct of_device_id meson_s7d_hdmi_of_match[] = {
	{ .compatible = "amlogic,s7d-hdmi-tx" },
	{ }
};
MODULE_DEVICE_TABLE(of, meson_s7d_hdmi_of_match);

static struct platform_driver meson_s7d_hdmi_driver = {
	.probe = meson_s7d_hdmi_probe,
	.driver = {
		.name = "meson-s7d-hdmi",
		.of_match_table = meson_s7d_hdmi_of_match,
	},
};
module_platform_driver(meson_s7d_hdmi_driver);

MODULE_DESCRIPTION("Amlogic S7D HDMI transmitter driver");
MODULE_LICENSE("GPL");
