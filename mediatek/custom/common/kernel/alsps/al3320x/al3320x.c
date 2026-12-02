/*
 * AL3320B ambient light sensor driver for the Lenovo YOGA Tablet 10
 * (blade10 / MT6589), MTK old-hwmsen framework.
 *
 * The vendor kernel shipped this chip as a built-in driver ("AL3320B",
 * i2c bus 3 address 0x1c) but its source is not part of any of the
 * released trees.  The register sequence, the polling data format and
 * the level/value ladder handling below were reconstructed from the
 * shipped kernel image (kernel_blade10_prc_wifi.bin, decompressed):
 *
 *   AL3320B_i2c_probe      @ c03930fc   board info "AL3320B" @ 0x1c
 *   AL3320B_enable_als     @ c0392fa0   0x07=0x04, 0x09=0x0f, 0x00=0x01
 *   AL3320B_read_als       @ c03937f4   0x22 (LSB), 0x23 (MSB)
 *   AL3320B_get_als_value  @ c0392dfc   als_level/als_value ladder
 *   AL3320B_als_operate    @ c03938e0   SENSOR_ENABLE / SENSOR_GET_DATA
 *   AL3320B_set_cali       @ c0393ae4   0x34 = calibration byte
 *
 * The chip itself is a plain AL3320A/B: register 0x00 is CONFIG,
 * 0x07 is CONFIG_RANGE (gain), 0x09 is MEAN_TIME, 0x22/0x23 are the
 * little-endian ALS ADC result.
 *
 * This software is licensed under the terms of the GNU General Public
 * License version 2, as published by the Free Software Foundation.
 */

#include <linux/i2c.h>
#include <linux/slab.h>
#include <linux/platform_device.h>
#include <linux/mutex.h>
#include <linux/jiffies.h>
#include <linux/kernel.h>

#include <mach/mt_typedefs.h>
#include <mach/mt_pm_ldo.h>

#include <cust_alsps.h>
#include <linux/hwmsensor.h>
#include <linux/hwmsen_dev.h>
#include <linux/sensors_io.h>

#define AL3320B_DEV_NAME	"AL3320B"

/* register map (AL3320A/B) */
#define AL3320B_REG_CONFIG		0x00
#define AL3320B_REG_CONFIG_RANGE	0x07
#define AL3320B_REG_MEAN_TIME		0x09
#define AL3320B_REG_DATA_LOW		0x22
#define AL3320B_REG_DATA_HIGH		0x23
#define AL3320B_REG_CALI		0x34

#define AL3320B_CONFIG_ENABLE		0x01
#define AL3320B_CONFIG_DISABLE		0x00
/* stock value: gain field [2:1] = 2 (range 3, ~2.08 Klx) */
#define AL3320B_RANGE_VALUE		0x04
#define AL3320B_MEAN_TIME_VALUE		0x0f

/*
 * The board table in cust_alsps.c carries 8 thresholds and 9 reported
 * values; the remaining slots of alsps_hw are zero padding.  The
 * shipped driver copies exactly those counts as well.
 */
#define AL3320B_LEVEL_CNT		8
#define AL3320B_VALUE_CNT		9

#define AL3320B_DEFAULT_DELAY_MS	300

struct al3320x_priv {
	struct alsps_hw *hw;
	struct i2c_client *client;
	struct mutex lock;

	int delay_ms;
	bool als_on;		/* chip ALS_EN state */
	bool als_resume;	/* re-enable after system resume */
	bool als_warmup;	/* discard the first sample after enable */
	unsigned long als_first;

	u16 als_raw_prev;	/* hysteresis reference */

	u16 level_cnt;
	u16 value_cnt;
	u32 level[C_CUST_ALS_LEVEL - 1];
	u32 value[C_CUST_ALS_LEVEL];
};

static struct i2c_board_info __initdata al3320x_i2c_info = {
	.type = AL3320B_DEV_NAME,
};

/* ------------------------------------------------------------------ */
/* i2c helpers                                                         */
/* ------------------------------------------------------------------ */

static int al3320x_write_reg(struct i2c_client *client, u8 reg, u8 val)
{
	u8 buf[2] = { reg, val };
	int ret;

	ret = i2c_master_send(client, buf, sizeof(buf));
	if (ret == sizeof(buf))
		return 0;
	return ret < 0 ? ret : -EIO;
}

static int al3320x_read_reg(struct i2c_client *client, u8 reg, u8 *val)
{
	int ret;

	ret = i2c_master_send(client, &reg, 1);
	if (ret != 1)
		return ret < 0 ? ret : -EIO;

	ret = i2c_master_recv(client, val, 1);
	if (ret != 1)
		return ret < 0 ? ret : -EIO;
	return 0;
}

static int al3320x_read_als(struct i2c_client *client, u16 *raw)
{
	u8 lo, hi;
	int ret;

	ret = al3320x_read_reg(client, AL3320B_REG_DATA_LOW, &lo);
	if (ret)
		return ret;
	ret = al3320x_read_reg(client, AL3320B_REG_DATA_HIGH, &hi);
	if (ret)
		return ret;

	*raw = (u16)lo | ((u16)hi << 8);
	return 0;
}

/* ------------------------------------------------------------------ */
/* chip control                                                        */
/* ------------------------------------------------------------------ */

static void al3320x_power(struct alsps_hw *hw, unsigned int on)
{
	if (hw->power_id == MT65XX_POWER_NONE)
		return;

	if (on)
		hwPowerOn(hw->power_id, hw->power_vol, "AL3320B");
	else
		hwPowerDown(hw->power_id, "AL3320B");
}

static int al3320x_enable_als(struct al3320x_priv *priv, bool enable)
{
	struct i2c_client *client = priv->client;
	int ret;

	if (enable) {
		ret = al3320x_write_reg(client, AL3320B_REG_CONFIG_RANGE,
					AL3320B_RANGE_VALUE);
		if (ret)
			goto err;
		ret = al3320x_write_reg(client, AL3320B_REG_MEAN_TIME,
					AL3320B_MEAN_TIME_VALUE);
		if (ret)
			goto err;
		ret = al3320x_write_reg(client, AL3320B_REG_CONFIG,
					AL3320B_CONFIG_ENABLE);
		if (ret)
			goto err;

		priv->als_on = true;
		/* suppress the first (unsettled) reading, like the stock driver */
		priv->als_warmup = true;
		priv->als_first = jiffies + msecs_to_jiffies(priv->delay_ms);
	} else {
		ret = al3320x_write_reg(client, AL3320B_REG_CONFIG,
					AL3320B_CONFIG_DISABLE);
		if (ret)
			goto err;
		priv->als_on = false;
		priv->als_warmup = false;
	}

	return 0;

err:
	pr_err("[ALS/PS] AL3320B %s(%d) failed: %d\n", __func__, enable, ret);
	return ret;
}

/*
 * Map a raw ADC reading to the board's reported lux ladder.
 * Returns -1 while the sensor is still settling after enable; hwmsen
 * filters SENSOR_INVALID_VALUE for the light sensor.
 */
static int al3320x_get_als_value(struct al3320x_priv *priv, u16 als)
{
	int idx = 0;

	if (priv->level_cnt) {
		for (idx = 0; idx < priv->level_cnt; idx++) {
			if (als < priv->level[idx])
				break;
		}
	}

	if (idx >= priv->value_cnt)
		idx = priv->value_cnt - 1;

	if (priv->als_warmup) {
		if (time_before(jiffies, priv->als_first))
			return -1;
		priv->als_warmup = false;
	}

	return priv->value[idx];
}

/* ------------------------------------------------------------------ */
/* hwmsen operations                                                   */
/* ------------------------------------------------------------------ */

static int al3320x_als_get_data(struct al3320x_priv *priv,
				hwm_sensor_data *data, int size_out)
{
	u16 raw;
	int diff, thresh, val;
	int ret;

	if (!data || size_out < (int)sizeof(*data))
		return -EINVAL;

	mutex_lock(&priv->lock);

	ret = al3320x_read_als(priv->client, &raw);
	if (ret) {
		mutex_unlock(&priv->lock);
		return ret;
	}

	/*
	 * Hysteresis: the stock driver keeps the previous reading when the
	 * new one moves less than 25% (below 3000) or 6.25% (above) of it.
	 */
	thresh = priv->als_raw_prev <= 2999 ?
		 (priv->als_raw_prev >> 2) : (priv->als_raw_prev >> 4);
	diff = (int)raw - (int)priv->als_raw_prev;
	if (diff < 0)
		diff = -diff;
	if (diff < thresh)
		raw = priv->als_raw_prev;

	priv->als_raw_prev = raw;

	val = al3320x_get_als_value(priv, raw);

	mutex_unlock(&priv->lock);

	data->values[0] = val;
	data->value_divide = 1;
	data->status = SENSOR_STATUS_ACCURACY_MEDIUM;
	return 0;
}

static int al3320x_als_operate(void *self, uint32_t command,
			       void *buff_in, int size_in,
			       void *buff_out, int size_out, int *actualout)
{
	struct al3320x_priv *priv = self;
	int enable, delay;
	int ret;

	switch (command) {
	case SENSOR_DELAY:
		if (!buff_in || size_in < (int)sizeof(int))
			return -EINVAL;
		delay = *(int *)buff_in;
		if (delay > 0)
			priv->delay_ms = delay;
		return 0;

	case SENSOR_ENABLE:
		if (!buff_in || size_in < (int)sizeof(int))
			return -EINVAL;
		enable = *(int *)buff_in;
		return al3320x_enable_als(priv, enable != 0);

	case SENSOR_GET_DATA:
		ret = al3320x_als_get_data(priv, buff_out, size_out);
		if (ret)
			return ret;
		if (actualout)
			*actualout = sizeof(hwm_sensor_data);
		return 0;

	default:
		pr_err("[ALS/PS] AL3320B unsupported command %u\n", command);
		return -EINVAL;
	}
}

/* ------------------------------------------------------------------ */
/* debug sysfs (als_reg is writable by root only)                      */
/* ------------------------------------------------------------------ */

static ssize_t als_raw_show(struct device *dev, struct device_attribute *attr,
			    char *buf)
{
	struct al3320x_priv *priv = dev_get_drvdata(dev);
	u16 raw;
	int ret;

	ret = al3320x_read_als(priv->client, &raw);
	if (ret)
		return ret;
	return sprintf(buf, "%u\n", raw);
}
static DEVICE_ATTR(als_raw, S_IRUGO, als_raw_show, NULL);

static ssize_t als_reg_show(struct device *dev, struct device_attribute *attr,
			    char *buf)
{
	struct al3320x_priv *priv = dev_get_drvdata(dev);
	static const u8 regs[] = { 0x00, 0x01, 0x06, 0x07, 0x08, 0x09,
				   0x22, 0x23 };
	int i, n = 0;
	u8 v;

	for (i = 0; i < ARRAY_SIZE(regs); i++) {
		if (al3320x_read_reg(priv->client, regs[i], &v))
			continue;
		n += sprintf(buf + n, "%02x=%02x ", regs[i], v);
	}
	n += sprintf(buf + n, "\n");
	return n;
}

static ssize_t als_reg_store(struct device *dev, struct device_attribute *attr,
			     const char *buf, size_t count)
{
	struct al3320x_priv *priv = dev_get_drvdata(dev);
	unsigned int reg, val;

	if (sscanf(buf, "%x %x", &reg, &val) != 2)
		return -EINVAL;
	if (al3320x_write_reg(priv->client, reg, val))
		return -EIO;
	return count;
}
static DEVICE_ATTR(als_reg, S_IRUGO | S_IWUSR, als_reg_show, als_reg_store);

/* ------------------------------------------------------------------ */
/* i2c driver                                                          */
/* ------------------------------------------------------------------ */

static int al3320x_i2c_probe(struct i2c_client *client,
			     const struct i2c_device_id *id)
{
	struct al3320x_priv *priv;
	struct hwmsen_object obj_als;
	int err;

	priv = kzalloc(sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;

	mutex_init(&priv->lock);
	priv->hw = get_cust_alsps_hw();
	priv->client = client;
	priv->delay_ms = AL3320B_DEFAULT_DELAY_MS;
	priv->level_cnt = AL3320B_LEVEL_CNT;
	priv->value_cnt = AL3320B_VALUE_CNT;
	memcpy(priv->level, priv->hw->als_level,
	       sizeof(priv->level[0]) * priv->level_cnt);
	memcpy(priv->value, priv->hw->als_value,
	       sizeof(priv->value[0]) * priv->value_cnt);

	i2c_set_clientdata(client, priv);

	/* start from a known state */
	err = al3320x_write_reg(client, AL3320B_REG_CONFIG,
				AL3320B_CONFIG_DISABLE);
	if (err) {
		pr_err("[ALS/PS] AL3320B reset failed: %d\n", err);
		goto err_free;
	}

	obj_als.self = priv;
	obj_als.polling = 1;
	obj_als.sensor_operate = al3320x_als_operate;
	err = hwmsen_attach(ID_LIGHT, &obj_als);
	if (err) {
		pr_err("[ALS/PS] AL3320B attach failed: %d\n", err);
		goto err_free;
	}

	device_create_file(&client->dev, &dev_attr_als_raw);
	device_create_file(&client->dev, &dev_attr_als_reg);

	pr_info("[ALS/PS] AL3320B light sensor ready (bus %d addr 0x%02x)\n",
		client->adapter->nr, client->addr);

	return 0;

err_free:
	kfree(priv);
	return err;
}

static int al3320x_i2c_remove(struct i2c_client *client)
{
	struct al3320x_priv *priv = i2c_get_clientdata(client);

	device_remove_file(&client->dev, &dev_attr_als_raw);
	device_remove_file(&client->dev, &dev_attr_als_reg);
	al3320x_enable_als(priv, false);
	hwmsen_detach(ID_LIGHT);
	kfree(priv);
	return 0;
}

static int al3320x_i2c_suspend(struct i2c_client *client, pm_message_t msg)
{
	struct al3320x_priv *priv = i2c_get_clientdata(client);

	if (priv && priv->als_on) {
		priv->als_resume = true;
		return al3320x_enable_als(priv, false);
	}
	return 0;
}

static int al3320x_i2c_resume(struct i2c_client *client)
{
	struct al3320x_priv *priv = i2c_get_clientdata(client);

	if (priv && priv->als_resume) {
		priv->als_resume = false;
		return al3320x_enable_als(priv, true);
	}
	return 0;
}

static const struct i2c_device_id al3320x_i2c_id[] = {
	{ AL3320B_DEV_NAME, 0 },
	{ }
};
MODULE_DEVICE_TABLE(i2c, al3320x_i2c_id);

static struct i2c_driver al3320x_i2c_driver = {
	.driver = {
		.name = AL3320B_DEV_NAME,
	},
	.probe = al3320x_i2c_probe,
	.remove = al3320x_i2c_remove,
	.suspend = al3320x_i2c_suspend,
	.resume = al3320x_i2c_resume,
	.id_table = al3320x_i2c_id,
};

/* ------------------------------------------------------------------ */
/* platform driver (hwmsen calls this at boot)                         */
/* ------------------------------------------------------------------ */

static int al3320x_probe(struct platform_device *pdev)
{
	struct alsps_hw *hw = get_cust_alsps_hw();

	al3320x_power(hw, 1);
	if (i2c_add_driver(&al3320x_i2c_driver)) {
		pr_err("[ALS/PS] AL3320B i2c_add_driver failed\n");
		return -ENODEV;
	}
	return 0;
}

static int al3320x_remove(struct platform_device *pdev)
{
	struct alsps_hw *hw = get_cust_alsps_hw();

	i2c_del_driver(&al3320x_i2c_driver);
	al3320x_power(hw, 0);
	return 0;
}

static struct platform_driver al3320x_platform_driver = {
	.probe = al3320x_probe,
	.remove = al3320x_remove,
	.driver = {
		.name = "als_ps",
	},
};

static int __init al3320x_init(void)
{
	struct alsps_hw *hw = get_cust_alsps_hw();

	al3320x_i2c_info.addr = hw->i2c_addr[0];
	i2c_register_board_info(hw->i2c_num, &al3320x_i2c_info, 1);

	if (platform_driver_register(&al3320x_platform_driver)) {
		pr_err("[ALS/PS] AL3320B platform_driver_register failed\n");
		return -ENODEV;
	}
	return 0;
}

static void __exit al3320x_exit(void)
{
	platform_driver_unregister(&al3320x_platform_driver);
}

module_init(al3320x_init);
module_exit(al3320x_exit);

MODULE_AUTHOR("B8000 port");
MODULE_DESCRIPTION("AL3320B ambient light sensor driver");
MODULE_LICENSE("GPL");
