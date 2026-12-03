// SPDX-License-Identifier: GPL-2.0-only
/* Driver for Maxio Ethernet PHYs. */

#include <linux/bitops.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/mdio.h>
#include <linux/module.h>
#include <linux/phy.h>
#include <linux/property.h>

#define MAXIO_MAE0621A_Q2C_PHY_ID	0x7b744411
#define MAXIO_MAE0621A_Q3C_PHY_ID	0x7b744412

#define MAXIO_PAGE_SELECT		0x1f
#define MAXIO_MAE0621A_PHYCR2_PAGE	0xa43
#define MAXIO_MAE0621A_PHYCR2		0x19
#define MAXIO_MAE0621A_CLKOUT_125M	BIT(11)
#define MAXIO_MAE0621A_CLKOUT_ENABLE	BIT(0)

#define MAXIO_MAE0621A_STATUS_PAGE	0xa43
#define MAXIO_MAE0621A_WORK_STATUS	0x1d
#define MAXIO_MAE0621A_WORK_STATUS_RUN	BIT(5)
#define MAXIO_MAE0621A_CLKMODE_PAGE	0xd92
#define MAXIO_MAE0621A_CLKMODE		0x02
#define MAXIO_MAE0621A_CLKMODE_FLIP	BIT(8)

struct maxio_priv {
	struct clk *clk;
	bool clk_out_125m;
};

static int maxio_read_page(struct phy_device *phydev)
{
	return __phy_read(phydev, MAXIO_PAGE_SELECT);
}

static int maxio_write_page(struct phy_device *phydev, int page)
{
	return __phy_write(phydev, MAXIO_PAGE_SELECT, page);
}

/*
 * The MAE0621A-Q2C takes its clock either from a crystal or from an external
 * 25 MHz clock source. If the PHY did not come up running (work status bit 5
 * clear after a soft reset), the clock mode selection does not match the board: flip it and give
 * the PHY time to restart with the other source.
 *
 * The page register is written back to 0 rather than restored, since the
 * very first access after power-up may read back 0xffff.
 */
static int maxio_mae0621a_clk_init(struct phy_device *phydev)
{
	int ret, workmode, clkmode;

	phy_lock_mdio_bus(phydev);

	/* the PHY work status is only valid after a soft reset */
	ret = __phy_write(phydev, MAXIO_PAGE_SELECT, 0);
	if (ret)
		goto out;

	ret = __phy_modify(phydev, MII_BMCR, 0, BMCR_RESET);
	if (ret)
		goto out;

	ret = __phy_write(phydev, MAXIO_PAGE_SELECT,
			  MAXIO_MAE0621A_STATUS_PAGE);
	if (ret)
		goto out;

	workmode = __phy_read(phydev, MAXIO_MAE0621A_WORK_STATUS);
	if (workmode < 0) {
		ret = workmode;
		goto out;
	}

	if (workmode & MAXIO_MAE0621A_WORK_STATUS_RUN)
		goto out;

	ret = __phy_write(phydev, MAXIO_PAGE_SELECT,
			  MAXIO_MAE0621A_CLKMODE_PAGE);
	if (ret)
		goto out;

	clkmode = __phy_read(phydev, MAXIO_MAE0621A_CLKMODE);
	if (clkmode < 0) {
		ret = clkmode;
		goto out;
	}

	ret = __phy_write(phydev, MAXIO_MAE0621A_CLKMODE,
			  clkmode ^ MAXIO_MAE0621A_CLKMODE_FLIP);
out:
	__phy_write(phydev, MAXIO_PAGE_SELECT, 0);
	phy_unlock_mdio_bus(phydev);

	/* the PHY needs this long to settle on the new clock */
	msleep(1000);

	return ret;
}

static int maxio_mae0621a_probe(struct phy_device *phydev)
{
	struct device *dev = &phydev->mdio.dev;
	struct maxio_priv *priv;
	u32 frequency;
	int ret;

	priv = devm_kzalloc(dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;

	phydev->priv = priv;

	ret = device_property_read_u32(dev, "maxio,clk-out-frequency-hz",
				       &frequency);
	if (ret) {
		/* the property is optional, so ignore -EINVAL */
		if (ret != -EINVAL)
			return ret;
	} else {
		if (frequency != 125000000) {
			phydev_err(phydev, "invalid CLKOUT frequency %u\n",
				   frequency);
			return -EINVAL;
		}

		priv->clk_out_125m = true;
	}

	/* PHY clock from the generic PHY binding */
	priv->clk = devm_clk_get_optional_enabled(&phydev->mdio.dev, NULL);
	if (IS_ERR(priv->clk))
		return PTR_ERR(priv->clk);

	return 0;
}

/* Analog front-end tuning of the MAE0621A-Q2C, taken from the vendor driver */
static const struct {
	u16 page;
	u8 reg;
	u16 val;
} maxio_mae0621a_q2c_tuning[] = {
	{ 0xda0, 0x10, 0x0c13 },
	{ 0xd96, 0x13, 0x07bc },
	{ 0xd8f, 0x08, 0x2500 },
	{ 0xd90, 0x02, 0x1555 },
	{ 0xd90, 0x05, 0x2b15 },
	{ 0xd92, 0x14, 0x000a },
	{ 0xd91, 0x07, 0x5b00 },
	{ 0xd8f, 0x00, 0x0300 },
	{ 0xd92, 0x0a, 0x8506 },
	{ 0xd91, 0x06, 0x6870 },
	{ 0xd91, 0x01, 0x0940 },
	{ 0xda0, 0x13, 0x1303 },
	{ 0xd97, 0x0c, 0x0177 },
	{ 0xd97, 0x0b, 0x09a9 },
};

#define MAXIO_MAE0621A_ADC_PAGE		0xd8f
#define MAXIO_MAE0621A_ADC_SEL		0x0b
#define MAXIO_MAE0621A_ADC_RESULT_PAGE	0xd92
#define MAXIO_MAE0621A_ADC_RESULT	0x0b
#define MAXIO_MAE0621A_ADC_VALID	GENMASK(8, 0)
#define MAXIO_MAE0621A_ADC_CHANNELS	4
#define MAXIO_MAE0621A_ADC_RETRIES	50
#define MAXIO_MAE0621A_ADCCTL_PAGE	0xd96
#define MAXIO_MAE0621A_ADCCTL		0x02

static int maxio_mae0621a_adc_check(struct phy_device *phydev)
{
	int i, ret;

	ret = phy_write_paged(phydev, MAXIO_MAE0621A_ADCCTL_PAGE,
			      MAXIO_MAE0621A_ADCCTL, 0x1fff);
	if (ret)
		return ret;

	ret = phy_write_paged(phydev, MAXIO_MAE0621A_ADCCTL_PAGE,
			      MAXIO_MAE0621A_ADCCTL, 0x1000);
	if (ret)
		return ret;

	for (i = 0; i < MAXIO_MAE0621A_ADC_CHANNELS; i++) {
		ret = phy_write_paged(phydev, MAXIO_MAE0621A_ADC_PAGE,
				      MAXIO_MAE0621A_ADC_SEL,
				      0xf908 + i * 0x100);
		if (ret)
			return ret;

		ret = phy_read_paged(phydev, MAXIO_MAE0621A_ADC_RESULT_PAGE,
				     MAXIO_MAE0621A_ADC_RESULT);
		if (ret < 0)
			return ret;

		if (!(ret & MAXIO_MAE0621A_ADC_VALID))
			return -EIO;
	}

	return 0;
}

/* Calibrate the ADCs, power cycling the PHY until they report valid data */
static int maxio_mae0621a_adc_calibrate(struct phy_device *phydev)
{
	int i, ret;

	for (i = 0; i < MAXIO_MAE0621A_ADC_RETRIES; i++) {
		ret = maxio_mae0621a_adc_check(phydev);
		if (!ret)
			break;
		if (ret != -EIO)
			return ret;

		phy_write(phydev, MII_BMCR, BMCR_PDOWN | BMCR_ANENABLE |
					    BMCR_FULLDPLX | BMCR_SPEED1000);
		msleep(20);
		phy_write(phydev, MII_BMCR, BMCR_ANENABLE | BMCR_FULLDPLX |
					    BMCR_SPEED1000);
		phy_write(phydev, MII_BMCR, BMCR_RESET | BMCR_ANENABLE |
					    BMCR_FULLDPLX | BMCR_SPEED1000);
	}

	if (ret)
		phydev_warn(phydev, "ADC calibration failed\n");

	ret = phy_write_paged(phydev, MAXIO_MAE0621A_ADCCTL_PAGE,
			      MAXIO_MAE0621A_ADCCTL, 0x0fff);
	if (ret)
		return ret;

	return phy_write(phydev, MII_BMCR, BMCR_RESET | BMCR_ANENABLE |
					   BMCR_FULLDPLX | BMCR_SPEED1000);
}

static int maxio_mae0621a_q2c_tune(struct phy_device *phydev)
{
	int i, ret;

	for (i = 0; i < ARRAY_SIZE(maxio_mae0621a_q2c_tuning); i++) {
		ret = phy_write_paged(phydev, maxio_mae0621a_q2c_tuning[i].page,
				      maxio_mae0621a_q2c_tuning[i].reg,
				      maxio_mae0621a_q2c_tuning[i].val);
		if (ret)
			return ret;
	}

	/* the vendor driver does not advertise EEE */
	ret = phy_write_mmd(phydev, MDIO_MMD_AN, MDIO_AN_EEE_ADV, 0);
	if (ret)
		return ret;

	ret = maxio_mae0621a_adc_calibrate(phydev);
	if (ret)
		return ret;

	msleep(100);

	return 0;
}

static int maxio_mae0621a_q2c_probe(struct phy_device *phydev)
{
	int ret;

	ret = maxio_mae0621a_probe(phydev);
	if (ret)
		return ret;

	/* after the PHY clock was enabled by the common probe */
	return maxio_mae0621a_clk_init(phydev);
}

static int maxio_mae0621a_config_init(struct phy_device *phydev)
{
	struct maxio_priv *priv = phydev->priv;
	int ret;

	if (!priv->clk_out_125m)
		return 0;

	ret = phy_modify_paged_changed(phydev, MAXIO_MAE0621A_PHYCR2_PAGE,
				       MAXIO_MAE0621A_PHYCR2,
				       MAXIO_MAE0621A_CLKOUT_ENABLE |
				       MAXIO_MAE0621A_CLKOUT_125M,
				       MAXIO_MAE0621A_CLKOUT_ENABLE |
				       MAXIO_MAE0621A_CLKOUT_125M);
	if (ret <= 0)
		return ret;

	return genphy_soft_reset(phydev);
}

static int maxio_mae0621a_q2c_config_init(struct phy_device *phydev)
{
	int ret;

	ret = maxio_mae0621a_clk_init(phydev);
	if (ret)
		return ret;

	ret = maxio_mae0621a_q2c_tune(phydev);
	if (ret)
		return ret;

	return maxio_mae0621a_config_init(phydev);
}

static struct phy_driver maxio_drivers[] = {
	{
		PHY_ID_MATCH_EXACT(MAXIO_MAE0621A_Q2C_PHY_ID),
		.name		= "Maxio MAE0621A-Q2C",
		.probe		= maxio_mae0621a_q2c_probe,
		.config_init	= maxio_mae0621a_q2c_config_init,
		.suspend	= genphy_suspend,
		.resume		= genphy_resume,
		.read_page	= maxio_read_page,
		.write_page	= maxio_write_page,
	},
	{
		PHY_ID_MATCH_EXACT(MAXIO_MAE0621A_Q3C_PHY_ID),
		.name		= "Maxio MAE0621A-Q3C",
		.probe		= maxio_mae0621a_probe,
		.config_init	= maxio_mae0621a_config_init,
		.suspend	= genphy_suspend,
		.resume		= genphy_resume,
		.read_page	= maxio_read_page,
		.write_page	= maxio_write_page,
	},
};
module_phy_driver(maxio_drivers);

static const struct mdio_device_id __maybe_unused maxio_tbl[] = {
	{ PHY_ID_MATCH_EXACT(MAXIO_MAE0621A_Q2C_PHY_ID) },
	{ PHY_ID_MATCH_EXACT(MAXIO_MAE0621A_Q3C_PHY_ID) },
	{ }
};
MODULE_DEVICE_TABLE(mdio, maxio_tbl);

MODULE_AUTHOR("Liu Changjie <liucj1228@outlook.com>");
MODULE_DESCRIPTION("Maxio Ethernet PHY driver");
MODULE_LICENSE("GPL");
