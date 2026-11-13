// SPDX-License-Identifier: GPL-2.0

#include <linux/module.h>
#include <linux/i2c.h>
#include <linux/delay.h>
#include <linux/workqueue.h>
#include <linux/slab.h>
#include <linux/mutex.h>
#include <linux/of.h>

#define CW2015_REG_VERSION	0x00
#define CW2015_REG_VCELL	0x02
#define CW2015_REG_SOC		0x04
#define CW2015_REG_RRT_ALERT	0x06
#define CW2015_REG_CONFIG	0x08
#define CW2015_REG_MODE		0x0A
#define CW2015_REG_BATINFO	0x10

#define CW2015_MODE_SLEEP_MASK	(0x3 << 6)
#define CW2015_MODE_SLEEP	(0x3 << 6)
#define CW2015_MODE_NORMAL	(0x0 << 6)

#define CW2015_CONFIG_UPDATE_FLG	(0x1 << 1)
#define CW2015_POLL_MS		2000

struct cw2015 {
	struct i2c_client *client;
	struct delayed_work work;
	struct workqueue_struct *wq;
	struct mutex lock;
	int soc;
	int voltage_mv;
	bool present;
	bool initialized;
};

static struct cw2015 *g_cw;

static int cw2015_read_word(struct cw2015 *cw, u8 reg, u16 *val)
{
	s32 ret;
	u8 buf[2];

	ret = i2c_smbus_read_i2c_block_data(cw->client, reg, 2, buf);
	if (ret < 0)
		return ret;

	*val = (buf[0] << 8) | buf[1];
	return 0;
}

static int cw2015_read_soc(struct cw2015 *cw)
{
	int ret = i2c_smbus_read_byte_data(cw->client, CW2015_REG_SOC);

	if (ret < 0)
		return ret;
	if (ret > 100)
		return -EINVAL;
	return ret;
}

static int cw2015_read_voltage(struct cw2015 *cw)
{
	u16 raw = 0;
	int i, sum = 0;

	for (i = 0; i < 3; i++) {
		if (cw2015_read_word(cw, CW2015_REG_VCELL, &raw))
			return -EIO;
		sum += raw;
	}
	return (sum / 3) * 312 / 1024;
}

static void cw2015_poll(struct work_struct *work)
{
	struct cw2015 *cw = container_of(to_delayed_work(work),
					 struct cw2015, work);
	int soc, volt;

	mutex_lock(&cw->lock);

	soc = cw2015_read_soc(cw);
	if (soc >= 0)
		cw->soc = soc;

	volt = cw2015_read_voltage(cw);
	if (volt >= 0)
		cw->voltage_mv = volt;

	cw->present = (cw->voltage_mv > 2500);

	mutex_unlock(&cw->lock);

	queue_delayed_work(cw->wq, &cw->work,
			   msecs_to_jiffies(CW2015_POLL_MS));
}

int cw2015_get_soc(void)
{
	int ret;

	if (!g_cw)
		return -ENODEV;

	mutex_lock(&g_cw->lock);
	ret = g_cw->initialized ? g_cw->soc : -ENODATA;
	mutex_unlock(&g_cw->lock);

	return ret;
}
EXPORT_SYMBOL_GPL(cw2015_get_soc);

int cw2015_get_voltage_mv(void)
{
	int ret;

	if (!g_cw)
		return -ENODEV;

	mutex_lock(&g_cw->lock);
	ret = g_cw->initialized ? g_cw->voltage_mv : -ENODATA;
	mutex_unlock(&g_cw->lock);

	return ret;
}
EXPORT_SYMBOL_GPL(cw2015_get_voltage_mv);

bool cw2015_is_present(void)
{
	bool ret;

	if (!g_cw)
		return false;

	mutex_lock(&g_cw->lock);
	ret = g_cw->present;
	mutex_unlock(&g_cw->lock);

	return ret;
}
EXPORT_SYMBOL_GPL(cw2015_is_present);

static int cw2015_probe(struct i2c_client *client,
			const struct i2c_device_id *id)
{
	struct cw2015 *cw;
	u8 config;
	int ret;

	if (!i2c_check_functionality(client->adapter, I2C_FUNC_I2C))
		return -ENODEV;

	cw = devm_kzalloc(&client->dev, sizeof(*cw), GFP_KERNEL);
	if (!cw)
		return -ENOMEM;

	cw->client = client;
	cw->soc = -1;
	cw->voltage_mv = 0;
	cw->present = false;
	cw->initialized = false;
	mutex_init(&cw->lock);
	i2c_set_clientdata(client, cw);
	g_cw = cw;

	ret = i2c_smbus_read_byte_data(client, CW2015_REG_MODE);
	if (ret < 0)
		return ret;
	if ((ret & CW2015_MODE_SLEEP_MASK) == CW2015_MODE_SLEEP) {
		i2c_smbus_write_byte_data(client, CW2015_REG_MODE,
					  CW2015_MODE_NORMAL);
		msleep(20);
	}

	ret = i2c_smbus_read_byte_data(client, CW2015_REG_CONFIG);
	if (ret < 0)
		return ret;
	config = ret;

	if (!(config & CW2015_CONFIG_UPDATE_FLG))
		dev_warn(&client->dev,
			 "No battery profile in gauge NVM, SOC may be inaccurate\n");

	ret = cw2015_read_soc(cw);
	if (ret >= 0)
		cw->soc = ret;

	ret = cw2015_read_voltage(cw);
	if (ret >= 0)
		cw->voltage_mv = ret;

	cw->present = (cw->voltage_mv > 2500);

	cw->wq = create_singlethread_workqueue("cw2015");
	if (!cw->wq)
		return -ENOMEM;

	INIT_DELAYED_WORK(&cw->work, cw2015_poll);
	cw->initialized = true;

	queue_delayed_work(cw->wq, &cw->work,
			   msecs_to_jiffies(CW2015_POLL_MS));

	return 0;
}

static int cw2015_remove(struct i2c_client *client)
{
	struct cw2015 *cw = i2c_get_clientdata(client);

	cancel_delayed_work_sync(&cw->work);
	destroy_workqueue(cw->wq);
	mutex_lock(&cw->lock);
	cw->initialized = false;
	mutex_unlock(&cw->lock);
	g_cw = NULL;
	return 0;
}

static const struct i2c_device_id cw2015_id[] = {
	{ "cw201x", 0 },
	{ }
};
MODULE_DEVICE_TABLE(i2c, cw2015_id);

static const struct of_device_id cw2015_of_match[] = {
	{ .compatible = "cw201x" },
	{ }
};
MODULE_DEVICE_TABLE(of, cw2015_of_match);

static struct i2c_driver cw2015_driver = {
	.driver = {
		.name = "cw201x",
		.of_match_table = cw2015_of_match,
	},
	.probe = cw2015_probe,
	.remove = cw2015_remove,
	.id_table = cw2015_id,
};

static int __init cw2015_init(void)
{
	struct i2c_board_info info = {
		I2C_BOARD_INFO("cw201x", 0x62),
	};

	i2c_register_board_info(5, &info, 1);
	return i2c_add_driver(&cw2015_driver);
}
fs_initcall(cw2015_init);

static void __exit cw2015_exit(void)
{
	i2c_del_driver(&cw2015_driver);
}
module_exit(cw2015_exit);

MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("CW2015 fuel gauge (MT6797, 3.18.22, data provider only)");