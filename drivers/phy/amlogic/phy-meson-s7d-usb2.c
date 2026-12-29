// SPDX-License-Identifier: GPL-2.0
/*
 * Amlogic S7D USB2 PHY driver
 *
 * Based on the vendor driver, Copyright (c) 2019 Amlogic, Inc.
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/mfd/syscon.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/phy/phy.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/reset.h>
#include <linux/usb/otg.h>

/* Control registers */
#define U2P_R0				0x0
#define U2P_R0_HOST_DEVICE		BIT(0)
#define U2P_R0_POWER_ON_RESET		BIT(3)
#define U2P_R0_ID_PULLUP		BIT(4)
#define U2P_R0_DRV_VBUS			BIT(5)
#define U2P_R1				0x4
#define U2P_R1_PHY_RDY			BIT(0)

/* Analog configuration registers */
#define PHY_CFG_R3			0x0c
#define PHY_CFG_R3_SQUELCH_TRIM		GENMASK(3, 0)
#define PHY_CFG_R3_DISC_TRIM		GENMASK(6, 4)
#define PHY_CFG_R4			0x10
#define PHY_CFG_R4_CALIB_CODE		GENMASK(11, 0)
#define PHY_CFG_R14			0x38
#define PHY_CFG_R14_CFG27		BIT(27)
#define PHY_CFG_R16			0x40
#define PHY_CFG_R16_PLL_DEFAULT		0x549540
#define PHY_CFG_R16_PLL_LOCK_EN		BIT(24)
#define PHY_CFG_R16_PLL_RSTN		BIT(25)
#define PHY_CFG_R16_PLL_BIAS_EN		BIT(26)
#define PHY_CFG_R16_PLL_EN_CTRL		BIT(27)
#define PHY_CFG_R16_PLL_LOCKED		BIT(31)
#define PHY_CFG_R20			0x50
#define PHY_CFG_R20_EDGE_DRV_TUNING	0x7e18
#define PHY_CFG_R21			0x54
#define PHY_CFG_R21_OTG_ACA_EN		BIT(2)

/* Factory calibration, in the secure AO registers */
#define AO_SEC_USB_TRIM			0x110
#define AO_SEC_USB_TRIM_CODE		GENMASK(11, 8)
#define AO_SEC_USB_TRIM_VALID		BIT(12)
#define USB_TRIM_OFFSET			2
#define USB_TRIM_MAX			12
#define USB_TRIM_DEFAULT		9

#define PLL_LOCK_RETRIES		5

/* Bus clock, and the crystal inputs of the PHY and its PLL */
static const struct clk_bulk_data phy_meson_s7d_usb2_clks[] = {
	{ .id = "bus" },
	{ .id = "pll" },
	{ .id = "phy" },
};

struct phy_meson_s7d_usb2 {
	struct device *dev;
	void __iomem *ctrl;
	void __iomem *cfg;
	struct regmap *ao_secure;
	struct clk_bulk_data clks[ARRAY_SIZE(phy_meson_s7d_usb2_clks)];
	struct reset_control *phy_reset;
	struct reset_control *ctrl_reset;
	enum phy_mode mode;
};

static void phy_meson_s7d_usb2_update(void __iomem *reg, u32 mask, u32 val)
{
	writel((readl(reg) & ~mask) | val, reg);
}

static void phy_meson_s7d_usb2_apply_mode(struct phy_meson_s7d_usb2 *priv)
{
	phy_meson_s7d_usb2_update(priv->ctrl + U2P_R0, U2P_R0_HOST_DEVICE,
				  priv->mode == PHY_MODE_USB_DEVICE ?
				  0 : U2P_R0_HOST_DEVICE);
}

static int phy_meson_s7d_usb2_calibrate(struct phy_meson_s7d_usb2 *priv)
{
	unsigned int trim, code = USB_TRIM_DEFAULT;
	int ret;

	ret = regmap_read(priv->ao_secure, AO_SEC_USB_TRIM, &trim);
	if (ret)
		return ret;

	if (trim & AO_SEC_USB_TRIM_VALID)
		code = min(FIELD_GET(AO_SEC_USB_TRIM_CODE, trim) + USB_TRIM_OFFSET,
			   USB_TRIM_MAX);

	/* The calibration code is a thermometer code */
	phy_meson_s7d_usb2_update(priv->cfg + PHY_CFG_R4, PHY_CFG_R4_CALIB_CODE,
				  BIT(code) - 1);

	/* The reset value of the disconnect trim breaks the HS handshake */
	writel(FIELD_PREP(PHY_CFG_R3_SQUELCH_TRIM, 9) |
	       FIELD_PREP(PHY_CFG_R3_DISC_TRIM, 3), priv->cfg + PHY_CFG_R3);
	phy_meson_s7d_usb2_update(priv->cfg + PHY_CFG_R14, PHY_CFG_R14_CFG27, 0);
	writel(PHY_CFG_R20_EDGE_DRV_TUNING, priv->cfg + PHY_CFG_R20);
	phy_meson_s7d_usb2_update(priv->cfg + PHY_CFG_R21, PHY_CFG_R21_OTG_ACA_EN, 0);

	return 0;
}

static int phy_meson_s7d_usb2_enable_pll(struct phy_meson_s7d_usb2 *priv)
{
	void __iomem *reg = priv->cfg + PHY_CFG_R16;
	int i, ret = -ETIMEDOUT;
	u32 val;

	phy_meson_s7d_usb2_update(reg, 0, PHY_CFG_R16_PLL_EN_CTRL);
	usleep_range(10, 20);

	for (i = 0; i < PLL_LOCK_RETRIES && ret; i++) {
		val = PHY_CFG_R16_PLL_DEFAULT | PHY_CFG_R16_PLL_EN_CTRL;
		writel(val, reg);
		usleep_range(10, 20);

		val |= PHY_CFG_R16_PLL_BIAS_EN;
		writel(val, reg);
		usleep_range(20, 30);

		val |= PHY_CFG_R16_PLL_RSTN;
		writel(val, reg);
		usleep_range(20, 30);

		val |= PHY_CFG_R16_PLL_LOCK_EN;
		writel(val, reg);

		ret = readl_poll_timeout(reg, val, val & PHY_CFG_R16_PLL_LOCKED,
					 20, 150);
	}

	return ret;
}

static int phy_meson_s7d_usb2_init(struct phy *phy)
{
	struct phy_meson_s7d_usb2 *priv = phy_get_drvdata(phy);
	u32 val;
	int ret;

	ret = clk_bulk_prepare_enable(ARRAY_SIZE(priv->clks), priv->clks);
	if (ret)
		return ret;

	ret = reset_control_deassert(priv->phy_reset);
	if (ret)
		goto err_clk;

	ret = reset_control_reset(priv->ctrl_reset);
	if (ret)
		goto err_reset;
	usleep_range(50, 100);

	/* The role must be set before the PHY leaves its reset */
	phy_meson_s7d_usb2_update(priv->ctrl + U2P_R0, 0,
				  U2P_R0_POWER_ON_RESET | U2P_R0_ID_PULLUP |
				  U2P_R0_DRV_VBUS);
	phy_meson_s7d_usb2_apply_mode(priv);
	usleep_range(50, 100);

	ret = reset_control_assert(priv->phy_reset);
	if (ret)
		goto err_reset;
	usleep_range(50, 100);
	ret = reset_control_deassert(priv->phy_reset);
	if (ret)
		goto err_reset;
	usleep_range(50, 100);

	ret = phy_meson_s7d_usb2_calibrate(priv);
	if (ret)
		goto err_reset;

	/* The vendor driver carries on without the ready flag, too */
	if (readl_poll_timeout(priv->ctrl + U2P_R1, val, val & U2P_R1_PHY_RDY,
			       5, 1000))
		dev_warn(priv->dev, "PHY not ready\n");

	phy_meson_s7d_usb2_update(priv->ctrl + U2P_R0, U2P_R0_POWER_ON_RESET, 0);

	ret = phy_meson_s7d_usb2_enable_pll(priv);
	if (ret) {
		dev_err(priv->dev, "PLL did not lock\n");
		goto err_reset;
	}

	return 0;

err_reset:
	reset_control_assert(priv->phy_reset);
err_clk:
	clk_bulk_disable_unprepare(ARRAY_SIZE(priv->clks), priv->clks);
	return ret;
}

static int phy_meson_s7d_usb2_exit(struct phy *phy)
{
	struct phy_meson_s7d_usb2 *priv = phy_get_drvdata(phy);

	reset_control_assert(priv->phy_reset);
	clk_bulk_disable_unprepare(ARRAY_SIZE(priv->clks), priv->clks);

	return 0;
}

static int phy_meson_s7d_usb2_set_mode(struct phy *phy, enum phy_mode mode,
				       int submode)
{
	struct phy_meson_s7d_usb2 *priv = phy_get_drvdata(phy);

	switch (mode) {
	case PHY_MODE_USB_HOST:
	case PHY_MODE_USB_DEVICE:
		break;
	default:
		return -EINVAL;
	}

	priv->mode = mode;

	/* Applied by init() if the PHY is not running yet */
	if (phy->init_count)
		phy_meson_s7d_usb2_apply_mode(priv);

	return 0;
}

static const struct phy_ops phy_meson_s7d_usb2_ops = {
	.init		= phy_meson_s7d_usb2_init,
	.exit		= phy_meson_s7d_usb2_exit,
	.set_mode	= phy_meson_s7d_usb2_set_mode,
	.owner		= THIS_MODULE,
};

static int phy_meson_s7d_usb2_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct phy_provider *provider;
	struct phy_meson_s7d_usb2 *priv;
	struct phy *phy;
	int ret;

	priv = devm_kzalloc(dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;

	priv->dev = dev;
	priv->mode = PHY_MODE_USB_HOST;

	priv->ctrl = devm_platform_ioremap_resource_byname(pdev, "ctrl");
	if (IS_ERR(priv->ctrl))
		return PTR_ERR(priv->ctrl);

	priv->cfg = devm_platform_ioremap_resource_byname(pdev, "phy");
	if (IS_ERR(priv->cfg))
		return PTR_ERR(priv->cfg);

	priv->ao_secure = syscon_regmap_lookup_by_phandle(dev->of_node,
							  "amlogic,ao-secure");
	if (IS_ERR(priv->ao_secure))
		return dev_err_probe(dev, PTR_ERR(priv->ao_secure),
				     "failed to get the calibration registers\n");

	memcpy(priv->clks, phy_meson_s7d_usb2_clks, sizeof(priv->clks));
	ret = devm_clk_bulk_get(dev, ARRAY_SIZE(priv->clks), priv->clks);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get clocks\n");

	priv->phy_reset = devm_reset_control_get_exclusive(dev, "phy");
	if (IS_ERR(priv->phy_reset))
		return dev_err_probe(dev, PTR_ERR(priv->phy_reset),
				     "failed to get PHY reset\n");

	priv->ctrl_reset = devm_reset_control_get_exclusive(dev, "ctrl");
	if (IS_ERR(priv->ctrl_reset))
		return dev_err_probe(dev, PTR_ERR(priv->ctrl_reset),
				     "failed to get controller reset\n");

	phy = devm_phy_create(dev, NULL, &phy_meson_s7d_usb2_ops);
	if (IS_ERR(phy))
		return dev_err_probe(dev, PTR_ERR(phy), "failed to create PHY\n");

	phy_set_bus_width(phy, 8);
	phy_set_drvdata(phy, priv);

	provider = devm_of_phy_provider_register(dev, of_phy_simple_xlate);

	return PTR_ERR_OR_ZERO(provider);
}

static const struct of_device_id phy_meson_s7d_usb2_of_match[] = {
	{ .compatible = "amlogic,s7d-usb2-phy" },
	{ }
};
MODULE_DEVICE_TABLE(of, phy_meson_s7d_usb2_of_match);

static struct platform_driver phy_meson_s7d_usb2_driver = {
	.probe	= phy_meson_s7d_usb2_probe,
	.driver	= {
		.name		= "phy-meson-s7d-usb2",
		.of_match_table	= phy_meson_s7d_usb2_of_match,
	},
};
module_platform_driver(phy_meson_s7d_usb2_driver);

MODULE_DESCRIPTION("Amlogic S7D USB2 PHY driver");
MODULE_LICENSE("GPL");
