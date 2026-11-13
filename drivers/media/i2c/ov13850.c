// SPDX-License-Identifier: GPL-2.0
/*
 * ov13850 driver
 *
 * Copyright (C) 2017 Fuzhou Rockchip Electronics Co., Ltd.
 * Copyright (C) 2026 Amin Gattout
 */

#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/pm_runtime.h>
#include <linux/regulator/consumer.h>
#include <media/media-entity.h>
#include <media/v4l2-async.h>
#include <media/v4l2-cci.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-subdev.h>
#include <media/v4l2-fwnode.h>

#define OV13850_REG_CTRL_MODE		CCI_REG8(0x0100)
#define OV13850_MODE_SW_STANDBY		0x0
#define OV13850_MODE_STREAMING		BIT(0)

#define OV13850_REG_CHIP_ID		CCI_REG16(0x300a)
#define CHIP_ID				0x00D850

#define OV13850_REG_EXPOSURE		CCI_REG24(0x3500)
/* Something is missing */
#define OV13850_REG_GAIN		CCI_REG16(0x3508)
#define OV13850_LANES			4

struct ov13850
{
	struct device *dev;
	struct regmap *regmap;
	struct clk *xvclk;
	struct gpio_desc *reset_gpio;
	struct gpio_desc *pwdn_gpio;
	struct regulator_bulk_data supplies[ARRAY_SIZE(ov13850_supply_names)];

	struct v4l2_subdev subdev;
	struct media_pad pad;

	u32 clock_rate;

	struct v4l2_ctrl_handler ctrl_handler;
	struct v4l2_ctrl *exposure;

	const struct ov13850_mode *cur_mode;
};

static int ov13850_check_hwcfg(struct device *dev)
{
	struct fwnode_handle *fwnode = dev_fwnode(dev);
	struct v4l2_fwnode_endpoint bus_cfg = {
		.bus_type = V4L2_MBUS_CSI2_DPHY,
	};
	struct fwnode_handle *endpoint;
	int ret

	endpoint = fwnode_graph_get_next_endpoint(fwnode, NULL);
	if (!endpoint)
		return -EINVAL;

	ret = v4l2_fwnode_endpoint_alloc_parse(endpoint, &bus_cfg);
	if (ret)
		return ret;

	if (bus_cfg.bus.mipi_csi2.num_data_lanes != OV13850_LANES) {
		dev_err(dev, "Only a 4-lane CSI2 config is supported");
		ret = -EINVAL;
		goto out_free_bus_cfg;
	}

	if (!ov13850_check_link_frequency(&bus_cfg)) {
		dev_err(dev, "No supported link frequency found\n");
		ret = -EINVAL;
	}

out_free_bus_cfg:
	v4l2_fwnode_endpoint_free(&bus_cfg);

	return 0;
}

static const struct ov13850_mode supported_modes[] = {
	{
		.id = OV13850_MODE_2688_1520,
		.width = 4224,
		.height = 3136,
		.exp_def =,
		.hts_def =,
		.hts_min =,
		.vts_def =,
		.pixel_rate =,
		.reg_list =,

	},
};
static int ov13850_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct v4l2_subdev *sd;
	struct ov13850 *ov13850;
	int ret;

	ret = ov13850_check_hwcfg(dev);
	if (ret)
		return ret;

	ov13850 = devm_kzalloc(dev, sizeof(*ov13850), GFP_KERNEL);
	if(!ov13850)
		return -ENOMEM;

	ov13850->dev = dev;

	ov13850->cur_mode = &supported_modes[];

	return 0;
}

static void ov16850_remove(struct i2c_client *client)
{

}

static const struct of_device_id ov13850_of_match[] = {
	{ .compatible = "ovti,ov13850" },
	{},
};
MODULE_DEVICE_TABLE(of, ov13850_of_match);

static struct i2c_driver ov13850_i2c_driver = {
	.driver = {
		.name = "ov13850",
		.pm = &ov13850_pm_ops,
		.of_match_table = ov13850_of_match,
	},
	.probe = ov13850_probe,
	.remove	= ov13850_remove,
};

module_i2c_driver(ov13850_i2c_driver);

MODULE_DESCRIPTION("OmniVision ov13850 sensor driver");
MODULE_LICENSE("GPL");
