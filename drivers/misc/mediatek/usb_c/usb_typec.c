#include <linux/module.h>
#include <linux/kernel.h>
#include <linux/init.h>
#include <linux/i2c.h>
#include <linux/debugfs.h>
#include <linux/seq_file.h>
#include <linux/uaccess.h>
#include <typec.h>
#include <linux/slab.h>
#include <linux/interrupt.h>
#include <linux/delay.h>
#include <linux/of.h>
#include <linux/of_irq.h>
#include <linux/platform_device.h>
#include "inc/typec.h"

#include <linux/gpio.h>

static struct usb_typc_driver g_typc_driver={NULL};

#define K_EMERG	(1<<7)
#define K_QMU	(1<<7)
#define K_ALET		(1<<6)
#define K_CRIT		(1<<5)
#define K_ERR		(1<<4)
#define K_WARNIN	(1<<3)
#define K_NOTICE	(1<<2)
#define K_INFO		(1<<1)
#define K_DEBUG	(1<<0)

static u32 debug_level = 255;

#define fusb_printk(level, fmt, args...) do { \
		if (debug_level & level) { \
			pr_err("[USB_TYPEC]" fmt, ## args); \
		} \
	} while (0)


int trigger_driver(int type, int stat, int dir)
{
#ifdef CONFIG_MTK_SIB_USB_SWITCH
	if (g_typc_driver.sib_enable) {
		fusb_printk(K_INFO, "SIB enable!\n");
		goto end;
	}
#endif
	fusb_printk(K_DEBUG, "trigger_driver: type:%d, stat:%d, dir%d\n", type, stat, dir);

	if (type == HOST_TYPE) {
		g_typc_driver.conn_state = stat;
	}

	if (type == DEVICE_TYPE && g_typc_driver.device_driver) {
		if ((stat == DISABLE) && (g_typc_driver.device_driver->disable)
		    && (g_typc_driver.device_driver->on == ENABLE)) {
			g_typc_driver.device_driver->disable(g_typc_driver.device_driver->priv_data);
			g_typc_driver.device_driver->on = DISABLE;

			fusb_printk(K_INFO, "trigger_driver: disable dev drv\n");
		} else if ((stat == ENABLE) && (g_typc_driver.device_driver->enable)
			   && (g_typc_driver.device_driver->on == DISABLE)) {
			g_typc_driver.device_driver->enable(g_typc_driver.device_driver->priv_data);
			g_typc_driver.device_driver->on = ENABLE;

			fusb_printk(K_INFO, "trigger_driver: enable dev drv\n");
		} else {
			fusb_printk(K_INFO, "%s No device driver to enable\n", __func__);
		}
	} else if (type == HOST_TYPE && g_typc_driver.host_driver) {
		if ((stat == DISABLE) && (g_typc_driver.host_driver->disable)
		    && (g_typc_driver.host_driver->on == ENABLE)) {
			g_typc_driver.host_driver->disable(g_typc_driver.host_driver->priv_data);
			g_typc_driver.host_driver->on = DISABLE;

			fusb_printk(K_INFO, "trigger_driver: disable host drv\n");
		} else if ((stat == ENABLE) &&
			   (g_typc_driver.host_driver->enable) && (g_typc_driver.host_driver->on == DISABLE)) {
			g_typc_driver.host_driver->enable(g_typc_driver.host_driver->priv_data);
			g_typc_driver.host_driver->on = ENABLE;

			fusb_printk(K_INFO, "trigger_driver: enable host drv\n");
		} else {
			fusb_printk(K_INFO, "%s No device driver to enable\n", __func__);
		}
	} else {
		fusb_printk(K_INFO, "trigger_driver: no callback func\n");
	}
#ifdef CONFIG_MTK_SIB_USB_SWITCH
end:
#endif
	return 0;
}
EXPORT_SYMBOL_GPL(trigger_driver);

/* /////////////////////////////////////////////////////////////////////////////// */
int register_typec_switch_callback(struct typec_switch_data *new_driver)
{
	fusb_printk(K_INFO, "Register driver %s %d\n", new_driver->name, new_driver->type);

	if (new_driver->type == DEVICE_TYPE) {
		g_typc_driver.device_driver = new_driver;
		g_typc_driver.device_driver->on = 0;
		return 0;
	}

	if (new_driver->type == HOST_TYPE) {
		g_typc_driver.host_driver = new_driver;
		g_typc_driver.host_driver->on = 0;
		if (g_typc_driver.conn_state  == ENABLE)
			trigger_driver(HOST_TYPE, ENABLE, DONT_CARE);
		return 0;
	}

	return -1;
}
EXPORT_SYMBOL_GPL(register_typec_switch_callback);

int unregister_typec_switch_callback(struct typec_switch_data *new_driver)
{
	fusb_printk(K_INFO, "Unregister driver %s %d\n", new_driver->name, new_driver->type);

	if ((new_driver->type == DEVICE_TYPE) && (g_typc_driver.device_driver == new_driver))
		g_typc_driver.device_driver = NULL;

	if ((new_driver->type == HOST_TYPE) && (g_typc_driver.host_driver == new_driver))
		g_typc_driver.host_driver = NULL;

	return 0;
}
EXPORT_SYMBOL_GPL(unregister_typec_switch_callback);


#ifdef CONFIG_MTK_SIB_USB_SWITCH
static int usb_sib_get(void *data, u64 *val)
{
	struct usb_typc_driver *typec = data;

	*val = typec->sib_enable;

	fusb_printk(K_INFO, "usb_sib_get %d %llu\n", typec->sib_enable, *val);

	return 0;
}

static int usb_sib_set(void *data, u64 val)
{
	struct usb_typc_driver *typec = data;

	typec->sib_enable = !!val;

	fusb_printk(K_INFO, "usb_sib_set %d %llu\n", typec->sib_enable, val);

	return 0;
}

DEFINE_SIMPLE_ATTRIBUTE(usb_sib_debugfs_fops, usb_sib_get, usb_sib_set, "%llu\n");
#endif

#ifdef CONFIG_U3_PHY_SMT_LOOP_BACK_SUPPORT
static int usb_smt_set(void *data, u64 val)
{
	int sel = val;

	fusb_printk(K_INFO, "usb_smt_set %d\n", sel);
	return 0;
}
DEFINE_SIMPLE_ATTRIBUTE(usb_smt_debugfs_fops, NULL, usb_smt_set, "%llu\n");
#endif

void usbc_enable_hw(int enable)
{
    int ret;

    if (IS_ERR_OR_NULL(g_typc_driver.pinctrl)) {
        fusb_printk(K_ERR, "%s: pinctrl not available\n", __func__);
        return;
    }

    if (enable) {
        if (!IS_ERR_OR_NULL(g_typc_driver.en_low)) {
            ret = pinctrl_select_state(g_typc_driver.pinctrl,
                                       g_typc_driver.en_low);
            if (ret)
                fusb_printk(K_ERR, "%s: en_low failed: %d\n", __func__, ret);
            else
                fusb_printk(K_INFO, "%s: chip enabled (en_low)\n", __func__);
        }
    } else {
        if (!IS_ERR_OR_NULL(g_typc_driver.en_high)) {
            ret = pinctrl_select_state(g_typc_driver.pinctrl,
                                       g_typc_driver.en_high);
            if (ret)
                fusb_printk(K_ERR, "%s: en_high failed: %d\n", __func__, ret);
            else
                fusb_printk(K_INFO, "%s: chip disabled (en_high)\n", __func__);
        }
    }
}
EXPORT_SYMBOL_GPL(usbc_enable_hw);

static struct pinctrl_state *audio_on, *audio_off;

int x620_audio_mux(bool enable)
{
	if (IS_ERR_OR_NULL(audio_on) || IS_ERR_OR_NULL(audio_off))
		return -ENODEV;
	return pinctrl_select_state(g_typc_driver.pinctrl,
				    enable ? audio_on : audio_off);
}

static int usbc_pinctrl_probe(struct platform_device *pdev)
{
    int ret;

    g_typc_driver.pinctrl = devm_pinctrl_get(&pdev->dev);
    if (IS_ERR(g_typc_driver.pinctrl)) {
        fusb_printk(K_ERR, "Cannot find usb pinctrl: %ld\n",
                    PTR_ERR(g_typc_driver.pinctrl));
        return PTR_ERR(g_typc_driver.pinctrl);
    }
    fusb_printk(K_INFO, "pinctrl=%p\n", g_typc_driver.pinctrl);

    /*
     * 1. EINT-режим для пина INT_N.
     *    Как goodix_pin_irq у Goodix: без этого пин INT_N остаётся
     *    обычным GPIO, и прерывание не приходит.
     */
    g_typc_driver.int_cfg = pinctrl_lookup_state(g_typc_driver.pinctrl,
                                                 "eint_init");
    if (IS_ERR(g_typc_driver.int_cfg)) {
        fusb_printk(K_ERR, "Can *NOT* find eint_init: %ld\n",
                    PTR_ERR(g_typc_driver.int_cfg));
    } else {
        fusb_printk(K_INFO, "Find eint_init\n");
        ret = pinctrl_select_state(g_typc_driver.pinctrl,
                                   g_typc_driver.int_cfg);
        if (ret)
            fusb_printk(K_ERR, "select eint_init failed: %d\n", ret);
        else
            fusb_printk(K_INFO, "INT_N switched to EINT mode\n");
    }

    /* 2. Включаем питание чипа: en_low (chip enabled) */
    g_typc_driver.en_low = pinctrl_lookup_state(g_typc_driver.pinctrl,
                                                "gpio_en_low");
    if (IS_ERR(g_typc_driver.en_low)) {
        fusb_printk(K_ERR, "Can *NOT* find gpio_en_low: %ld\n",
                    PTR_ERR(g_typc_driver.en_low));
    } else {
        fusb_printk(K_INFO, "Find gpio_en_low\n");
        ret = pinctrl_select_state(g_typc_driver.pinctrl,
                                   g_typc_driver.en_low);
        if (ret)
            fusb_printk(K_ERR, "select gpio_en_low failed: %d\n", ret);
        else
            fusb_printk(K_INFO, "TUSB320 powered on (en_low)\n");
    }

    /* 3. en_high только ищем, применяется через usbc_enable_hw(0) */
    g_typc_driver.en_high = pinctrl_lookup_state(g_typc_driver.pinctrl,
                                                 "gpio_en_high");
    if (IS_ERR(g_typc_driver.en_high))
        fusb_printk(K_ERR, "Can *NOT* find gpio_en_high: %ld\n",
                    PTR_ERR(g_typc_driver.en_high));
    else
        fusb_printk(K_INFO, "Find gpio_en_high\n");

    audio_on = pinctrl_lookup_state(g_typc_driver.pinctrl, "audio_on");
    audio_off = pinctrl_lookup_state(g_typc_driver.pinctrl, "audio_off");
    fusb_printk(K_INFO, "Finish parsing pinctrl\n");
    return 0;
}

static const struct of_device_id usbc_pinctrl_ids[] = {
	{.compatible = "mediatek,usb_c_pinctrl",},
	{},
};

static struct platform_driver usbc_pinctrl_driver = {
	.probe = usbc_pinctrl_probe,
	.driver = {
		.name = "usbc_pinctrl",
#ifdef CONFIG_OF
		.of_match_table = usbc_pinctrl_ids,
#endif
	},
};

static int __init usb_typec_init(void)
{
    struct dentry *root;
    int ret;

    ret = platform_driver_register(&usbc_pinctrl_driver);
    if (ret) {
        fusb_printk(K_ERR, "register usbc pinctrl failed: %d\n", ret);
    } else {
        fusb_printk(K_INFO, "register usbc pinctrl succeed\n");
    }

    root = debugfs_create_dir("usb_c", NULL);
    if (!root)
        return -ENOMEM;

#ifdef CONFIG_MTK_SIB_USB_SWITCH
    debugfs_create_file("sib", S_IRUGO|S_IWUSR, root, &g_typc_driver,
                        &usb_sib_debugfs_fops);
#endif
#ifdef CONFIG_U3_PHY_SMT_LOOP_BACK_SUPPORT
    debugfs_create_file("smt", S_IWUSR, root, &g_typc_driver,
                        &usb_smt_debugfs_fops);
#endif

    return 0;
}



late_initcall(usb_typec_init);
