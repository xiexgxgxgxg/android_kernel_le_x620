/*
 * BQ2589x battery charging driver
 *
 * Copyright (C) 2013 Texas Instruments
 *
 * This package is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 as
 * published by the Free Software Foundation.

 * THIS PACKAGE IS PROVIDED ``AS IS'' AND WITHOUT ANY EXPRESS OR
 * IMPLIED WARRANTIES, INCLUDING, WITHOUT LIMITATION, THE IMPLIED
 * WARRANTIES OF MERCHANTIBILITY AND FITNESS FOR A PARTICULAR PURPOSE.
 */

#include <linux/gpio.h>
#include <linux/i2c.h>
#include <linux/init.h>
#include <linux/interrupt.h>
#include <linux/module.h>
#include <linux/power_supply.h>
#include <linux/slab.h>
#include <linux/kernel.h>
#include <linux/sched.h>
#include <linux/kthread.h>
#include <linux/delay.h>
#include <linux/of_gpio.h>
#include <linux/types.h>
#include "bq2589x_reg.h"
#include <mt-plat/mt_gpio.h>
#include <mt-plat/charging.h>
#include <linux/vmalloc.h>
#include <linux/fb.h>
#include <mt-plat/mtk_thermal_monitor.h>
#include <linux/fs.h>
#include <mt-plat/battery_common.h>

#define CHARGING_CURRENT_LIMIT_TMEP_42 42000
#define CHARGING_CURRENT_LIMIT_TMEP_45 45000
#define CHARGING_CURRENT_LIMIT_TMEP_50 50000

#define CURRENT_MODE_HIGH 3

enum bq2589x_vbus_type {
	BQ2589X_VBUS_NONE,
	BQ2589X_VBUS_USB_SDP,
	BQ2589X_VBUS_USB_CDP,
	BQ2589X_VBUS_USB_DCP,
	BQ2589X_VBUS_MAXC,
	BQ2589X_VBUS_UNKNOWN,
	BQ2589X_VBUS_NONSTAND,
	BQ2589X_VBUS_OTG,
    BQ2589X_VBUS_TYPE_NUM,
};

enum bq2589x_part_no{
    BQ25890 = 0x03,
    BQ25892 = 0x00,
    BQ25895 = 0x07,
};
/*extern void mt_eint_unmask(unsigned int line);
extern void mt_eint_mask(unsigned int line);
extern void mt_eint_set_hw_debounce(unsigned int eint_num, unsigned int ms);
extern unsigned int mt_eint_set_sens(unsigned int eint_num, unsigned int sens);
extern void mt_eint_registration(unsigned int eint_num, unsigned int flag, void (EINT_FUNC_PTR) (void), unsigned int is_auto_umask);*/
#define CHARGING_VOLTAGE 4400

#define  ICO_INIT_STATE                  		0x1000
#define  ICO_ISSUE_STATE                  		0x1001
#define  ICO_DONE_STATE                  		0x1002
#define  ICO_FAIL_STATE                  		0x1003
#define  ICO_FORCE_RETRY_STATE                  0x1004
#define  ICO_REG_RETRY_STATE                  	0x1005
#define  ICO_INCREASE_CURRENT_STATE				0x1006
#define  ICO_SETUP_TABLE_STATE                  0x1007
#define  ICO_CV_VOLTAGE	(CHARGING_VOLTAGE * 97)/100

#define BQ2589X_STATUS_PLUGIN      	0x0001    //plugin
#define BQ2589X_STATUS_PG          	0x0002    //power good
//#define BQ2589X_STATUS_CHG_DONE    	0x0004
#define BQ2589X_STATUS_FAULT    	0x0008
#define BQ2589X_HVDCP_DCP_EXCHANGE    	0x0010

#define BQ2589X_STATUS_EXIST		0x0100
#define BQ2589X_STATUS_CHARGE_ENABLE 0x0200
struct bq2589x {
	struct device *dev;
	struct i2c_client *client;
    
    enum   bq2589x_part_no part_no;
    int    revision;

    unsigned int    status;  //charger status:
	int		vbus_type;		//
	struct notifier_block chg_fb_notifier;
	bool 	enabled;
	
    bool    interrupt;
	bool	use_absolute_vindpm;
	
	int		charge_volt;
	int		charge_current;

    int     vbus_volt;
    int     vbat_volt;
    int	    ico_value;

    int     vbus_volt_high_level;// voltage level that expect adapter output after tune up
    int     vbus_volt_low_level;// voltage level that expect adapter output after tune down
    int     vbat_min_volt_to_tuneup;// battery minimum voltage to tune up adapter

    int     rsoc;
	struct work_struct irq_work;
	struct work_struct adapter_in_work;
	struct work_struct adapter_out_work;
	struct delayed_work monitor_work;
	struct delayed_work ico_work;
	struct delayed_work volt_tune_work;
	struct delayed_work check_to_tuneup_work;
	struct delayed_work charger2_enable_work;
	struct mutex lock;
	struct power_supply usb;
	struct power_supply wall;

	wait_queue_head_t wq;
	int temp_init;
	int disable_quick_charge;
	
};

struct volt_control_t{
	bool TuneVoltwithPEplus;
	int TuneTargetVolt;
	bool toTuneDownVolt;
	bool toTuneUpVolt;
	bool TuneVoltDone;
	int TuneCounter;
	bool TuneFail;
};

static struct bq2589x *g_bq1;
static struct bq2589x *g_bq2;
static struct volt_control_t voltcontrol;
static int vbus_voltage_flag = 0;
static void bq2589x_high_dcp_set(int enable);
static int jeita_current, jeita_input_limit;
static int screen_on = 1;
static int is_max_charge = 0;
static int last_temp_level = 0;
static int ico_state = ICO_INIT_STATE;
void bq2589x_dump_register(struct bq2589x* bq);
static int test_current = 400000;
static int test_temp;
static int bq2589x_cmd_set_hiz;

//static struct task_struct *charger_thread;


static DEFINE_MUTEX(bq2589x_i2c_lock);
static DEFINE_MUTEX(suspend_lock);

extern int tusb_check_type_cable(void);
extern int g_platform_boot_mode;
extern int g_battery_thermal_throttling_flag;
static int __maybe_unused is_power_off_charging(void)
{
	if (g_platform_boot_mode == 8 || g_platform_boot_mode == 9)
		return 1;
	else
		return 0;
}

static int bq2589x_read_byte(struct bq2589x *bq, u8 *data, u8 reg)
{
	int ret;

	mutex_lock(&bq2589x_i2c_lock);
	ret = i2c_smbus_read_byte_data(bq->client, reg);
	if (ret < 0) {
		battery_log(BAT_LOG_CRTI, "[battery]failed to read 0x%.2x\n", reg);
		mutex_unlock(&bq2589x_i2c_lock);
		return ret;
	}

	*data = (u8)ret;
	mutex_unlock(&bq2589x_i2c_lock);

	return 0;
}

static int bq2589x_write_byte(struct bq2589x *bq, u8 reg, u8 data)
{
	int ret;

	mutex_lock(&bq2589x_i2c_lock);
	ret = i2c_smbus_write_byte_data(bq->client, reg, data);
	mutex_unlock(&bq2589x_i2c_lock);

	return ret;
}

static int bq2589x_update_bits(struct bq2589x *bq, u8 reg, u8 mask, u8 data)
{
	int ret;
	u8 tmp;

	if (bq == NULL)
		return -EINVAL;

	ret = bq2589x_read_byte(bq, &tmp, reg);
	if (ret)
		return ret;

	tmp &= ~mask;
	tmp |= data & mask;

	return bq2589x_write_byte(bq, reg, tmp);
}


#define TEMP_CURRENT_TABLE_LENGTH 6
#define LEVEL0_LIMIT    200000
#define LEVEL1_LIMIT    150000
#define LEVEL2_LIMIT    100000
#define LEVEL3_LIMIT     80000

#ifdef LEECO_INDIA_CHARGE_LIMIT
static int screen_off_current_table[TEMP_CURRENT_TABLE_LENGTH][5] = {
	{30000, 450000, 1, LEVEL0_LIMIT, LEVEL0_LIMIT},
	{33000, 400000, 1, LEVEL0_LIMIT, LEVEL0_LIMIT},
	{36000, 350000, 1, LEVEL0_LIMIT, LEVEL0_LIMIT},
	{38000, 300000, 1, LEVEL0_LIMIT, LEVEL0_LIMIT},
	{40000, 200000, 0, LEVEL1_LIMIT, LEVEL1_LIMIT},
	{44000,  50000, 0, LEVEL2_LIMIT, LEVEL2_LIMIT},
};

static int screen_on_current_table[TEMP_CURRENT_TABLE_LENGTH][5] = {
	{30000, 150000, 0, LEVEL1_LIMIT, LEVEL1_LIMIT},
	{33000, 150000, 0, LEVEL1_LIMIT, LEVEL1_LIMIT},
	{36000, 100000, 0, LEVEL2_LIMIT, LEVEL2_LIMIT},
	{39000,  90000, 0, LEVEL2_LIMIT, LEVEL2_LIMIT},
	{41000,  80000, 0, LEVEL3_LIMIT, LEVEL3_LIMIT},
	{44000,  50000, 0, LEVEL3_LIMIT, LEVEL3_LIMIT},
};
#else
static int screen_off_current_table[TEMP_CURRENT_TABLE_LENGTH][5] = {
	{30000, 450000, 1, LEVEL0_LIMIT, LEVEL0_LIMIT},
	{33000, 400000, 1, LEVEL0_LIMIT, LEVEL0_LIMIT},
	{36000, 350000, 1, LEVEL0_LIMIT, LEVEL0_LIMIT},
	{40000, 300000, 1, LEVEL0_LIMIT, LEVEL0_LIMIT},
	{44000, 200000, 0, LEVEL1_LIMIT, LEVEL1_LIMIT},
	{46000,  50000, 0, LEVEL2_LIMIT, LEVEL2_LIMIT},
};

static int screen_on_current_table[TEMP_CURRENT_TABLE_LENGTH][5] = {
	{30000, 150000, 0, LEVEL1_LIMIT, LEVEL1_LIMIT},
	{33000, 150000, 0, LEVEL1_LIMIT, LEVEL1_LIMIT},
	{36000, 100000, 0, LEVEL2_LIMIT, LEVEL2_LIMIT},
	{39000,  90000, 0, LEVEL2_LIMIT, LEVEL2_LIMIT},
	{41000,  80000, 0, LEVEL3_LIMIT, LEVEL3_LIMIT},
	{44000,  50000, 0, LEVEL3_LIMIT, LEVEL3_LIMIT},
};
#endif

static void temp_adjust_current_limit_init(int current_limit);
static void temp_adjust_current_limit_dump(void);
static enum bq2589x_vbus_type bq2589x_get_vbus_type(struct bq2589x *bq)
{
	u8 val;
	int ret;

	ret = bq2589x_read_byte(bq, &val, BQ2589X_REG_0B);
	if (ret < 0)
		return 0;

	val &= BQ2589X_VBUS_STAT_MASK;
	val >>= BQ2589X_VBUS_STAT_SHIFT;

	return val;
}

int bq25890_get_vbus_type_external(void)
{
	if (g_bq1 != NULL)
		return bq2589x_get_vbus_type(g_bq1);
	else
		return 0;
}
EXPORT_SYMBOL(bq25890_get_vbus_type_external);
static int bq2589x_enable_otg(struct bq2589x *bq)
{
	u8 val = BQ2589X_OTG_ENABLE << BQ2589X_OTG_CONFIG_SHIFT;

	return bq2589x_update_bits(bq, BQ2589X_REG_03, BQ2589X_OTG_CONFIG_MASK, val);
}

static int bq2589x_disable_otg(struct bq2589x *bq)
{
	u8 val = BQ2589X_OTG_DISABLE << BQ2589X_OTG_CONFIG_SHIFT;

	return bq2589x_update_bits(bq, BQ2589X_REG_03, BQ2589X_OTG_CONFIG_MASK, val);
}
EXPORT_SYMBOL_GPL(bq2589x_disable_otg);

static int __maybe_unused bq2589x_set_otg_volt(struct bq2589x *bq, int volt)
{
	u8 val;

	if (volt < BQ2589X_BOOSTV_BASE)
		volt = BQ2589X_BOOSTV_BASE;
	if (volt > BQ2589X_BOOSTV_BASE + (BQ2589X_BOOSTV_MASK >> BQ2589X_BOOSTV_SHIFT) * BQ2589X_BOOSTV_LSB)
		volt = BQ2589X_BOOSTV_BASE + (BQ2589X_BOOSTV_MASK >> BQ2589X_BOOSTV_SHIFT) * BQ2589X_BOOSTV_LSB;

	val = ((volt - BQ2589X_BOOSTV_BASE) / BQ2589X_BOOSTV_LSB) << BQ2589X_BOOSTV_SHIFT;

	return bq2589x_update_bits(bq, BQ2589X_REG_0A, BQ2589X_BOOSTV_MASK, val);
}
EXPORT_SYMBOL_GPL(bq2589x_set_otg_volt);

static int __maybe_unused bq2589x_set_otg_current(struct bq2589x *bq, int curr)
{
	u8 temp;

	if (curr == 500)
		temp = BQ2589X_BOOST_LIM_500MA;
	else if (curr == 700)
		temp = BQ2589X_BOOST_LIM_700MA;
	else if (curr == 1100)
		temp = BQ2589X_BOOST_LIM_1100MA;
	else if (curr == 1600)
		temp = BQ2589X_BOOST_LIM_1600MA;
	else if (curr == 1800)
		temp = BQ2589X_BOOST_LIM_1800MA;
	else if (curr == 2100)
		temp = BQ2589X_BOOST_LIM_2100MA;
	else if (curr == 2400)
		temp = BQ2589X_BOOST_LIM_2400MA;
	else
		temp = BQ2589X_BOOST_LIM_1300MA;

	return bq2589x_update_bits(bq, BQ2589X_REG_0A, BQ2589X_BOOST_LIM_MASK, temp << BQ2589X_BOOST_LIM_SHIFT);
}
EXPORT_SYMBOL_GPL(bq2589x_set_otg_current);

static int bq2589x_enable_charger(struct bq2589x *bq)
{
	int ret;
	u8 val = BQ2589X_CHG_ENABLE << BQ2589X_CHG_CONFIG_SHIFT;

	ret = bq2589x_update_bits(bq, BQ2589X_REG_03, BQ2589X_CHG_CONFIG_MASK, val);
	if (ret == 0)
		bq->status |= BQ2589X_STATUS_CHARGE_ENABLE;

	return ret;
}

static int bq2589x_disable_charger(struct bq2589x *bq)
{
	int ret;
	u8 val = BQ2589X_CHG_DISABLE << BQ2589X_CHG_CONFIG_SHIFT;

	ret = bq2589x_update_bits(bq, BQ2589X_REG_03, BQ2589X_CHG_CONFIG_MASK, val);
	if (ret == 0)
		bq->status &= ~BQ2589X_STATUS_CHARGE_ENABLE;

	return ret;
}


/* interfaces that can be called by other module */
int bq2589x_adc_start(struct bq2589x *bq, bool oneshot)
{
	u8 val;
	int ret;

	ret = bq2589x_read_byte(bq, &val, BQ2589X_REG_02);
	if (ret < 0) {
		battery_log(BAT_LOG_CRTI, "[battery]%s failed to read register 0x02:%d\n", __func__, ret);
		return ret;
	}

	if (((val & BQ2589X_CONV_RATE_MASK) >> BQ2589X_CONV_RATE_SHIFT) == BQ2589X_ADC_CONTINUE_ENABLE)
		return 0;

	if (oneshot)
		ret = bq2589x_update_bits(bq, BQ2589X_REG_02, BQ2589X_CONV_START_MASK,
					  BQ2589X_CONV_START << BQ2589X_CONV_START_SHIFT);
	else
		ret = bq2589x_update_bits(bq, BQ2589X_REG_02, BQ2589X_CONV_RATE_MASK,
					  BQ2589X_ADC_CONTINUE_ENABLE << BQ2589X_CONV_RATE_SHIFT);

	return ret;
}
EXPORT_SYMBOL_GPL(bq2589x_adc_start);

int bq2589x_adc_stop(struct bq2589x *bq)
{
	return bq2589x_update_bits(bq, BQ2589X_REG_02, BQ2589X_CONV_RATE_MASK,
				   BQ2589X_ADC_CONTINUE_DISABLE << BQ2589X_CONV_RATE_SHIFT);
}
EXPORT_SYMBOL_GPL(bq2589x_adc_stop);


int bq2589x_adc_read_battery_volt(struct bq2589x *bq)
{
	u8 val;
	int volt;
	int ret;

	ret = bq2589x_read_byte(bq, &val, BQ2589X_REG_0E);
	if (ret < 0) {
		battery_log(BAT_LOG_CRTI, "[battery]read battery voltage failed :%d\n", ret);
		return ret;
	}

	volt = BQ2589X_BATV_BASE + ((val & BQ2589X_BATV_MASK) >> BQ2589X_BATV_SHIFT) * BQ2589X_BATV_LSB;

	return volt;
}
EXPORT_SYMBOL_GPL(bq2589x_adc_read_battery_volt);


int bq2589x_adc_read_sys_volt(struct bq2589x *bq)
{
	u8 val;
	int volt;
	int ret;

	ret = bq2589x_read_byte(bq, &val, BQ2589X_REG_0F);
	if (ret < 0) {
		battery_log(BAT_LOG_CRTI, "[battery]read system voltage failed :%d\n", ret);
		return ret;
	}

	volt = BQ2589X_SYSV_BASE + ((val & BQ2589X_SYSV_MASK) >> BQ2589X_SYSV_SHIFT) * BQ2589X_SYSV_LSB;

	return volt;
}
EXPORT_SYMBOL_GPL(bq2589x_adc_read_sys_volt);

int bq2589x_adc_read_vbus_volt(struct bq2589x *bq)
{
	u8 val;
	int volt;
	int ret;

	ret = bq2589x_read_byte(bq, &val, BQ2589X_REG_11);
	if (ret < 0) {
		battery_log(BAT_LOG_CRTI, "[battery]read vbus voltage failed :%d\n", ret);
		return ret;
	}

	volt = BQ2589X_VBUSV_BASE + ((val & BQ2589X_VBUSV_MASK) >> BQ2589X_VBUSV_SHIFT) * BQ2589X_VBUSV_LSB;

	return volt;
}
EXPORT_SYMBOL_GPL(bq2589x_adc_read_vbus_volt);

int bq2589x_adc_read_temperature(struct bq2589x *bq)
{
	u8 val;
	int temp;
	int ret;

	ret = bq2589x_read_byte(bq, &val, BQ2589X_REG_10);
	if (ret < 0) {
		battery_log(BAT_LOG_CRTI, "[battery]read temperature failed :%d\n", ret);
		return ret;
	}

	temp = BQ2589X_TSPCT_BASE + ((val & BQ2589X_TSPCT_MASK) >> BQ2589X_TSPCT_SHIFT) * BQ2589X_TSPCT_LSB;

	return temp;
}
EXPORT_SYMBOL_GPL(bq2589x_adc_read_temperature);

int bq2589x_adc_read_charge_current(struct bq2589x *bq)
{
	u8 val;
	int volt;
	int ret;

	ret = bq2589x_read_byte(bq, &val, BQ2589X_REG_12);
	if (ret < 0) {
		battery_log(BAT_LOG_CRTI, "[battery]read charge current failed :%d\n", ret);
		return ret;
	}

	volt = (int)(BQ2589X_ICHGR_BASE + ((val & BQ2589X_ICHGR_MASK) >> BQ2589X_ICHGR_SHIFT) * BQ2589X_ICHGR_LSB);

	return volt;
}
EXPORT_SYMBOL_GPL(bq2589x_adc_read_charge_current);

int bq2589x_set_chargecurrent(struct bq2589x *bq, int curr)
{
	u8 ichg;

	battery_log(BAT_LOG_CRTI, "[battery]set current = %d\n", curr);

	ichg = (curr - BQ2589X_ICHG_BASE) / BQ2589X_ICHG_LSB;

	return bq2589x_update_bits(bq, BQ2589X_REG_04, BQ2589X_ICHG_MASK, ichg << BQ2589X_ICHG_SHIFT);
}
EXPORT_SYMBOL_GPL(bq2589x_set_chargecurrent);

int bq2589x_set_term_current(struct bq2589x *bq, int curr)
{
	u8 iterm;

	iterm = (curr - BQ2589X_ITERM_BASE) / BQ2589X_ITERM_LSB;

	return bq2589x_update_bits(bq, BQ2589X_REG_05, BQ2589X_ITERM_MASK, iterm << BQ2589X_ITERM_SHIFT);
}
EXPORT_SYMBOL_GPL(bq2589x_set_term_current);

int bq2589x_set_prechg_current(struct bq2589x *bq, int curr)
{
	u8 iprechg;

	iprechg = (curr - BQ2589X_IPRECHG_BASE) / BQ2589X_IPRECHG_LSB;

	return bq2589x_update_bits(bq, BQ2589X_REG_05, BQ2589X_IPRECHG_MASK, iprechg << BQ2589X_IPRECHG_SHIFT);
}
EXPORT_SYMBOL_GPL(bq2589x_set_prechg_current);

int bq2589x_set_ircomp(struct bq2589x *bq, int val)
{
	return bq2589x_update_bits(bq, BQ2589X_REG_08, BQ2589X_BAT_COMP_MASK, val << BQ2589X_BAT_COMP_SHIFT);
}
EXPORT_SYMBOL_GPL(bq2589x_set_ircomp);

int bq2589x_set_vclamp(struct bq2589x *bq, int val)
{
	return bq2589x_update_bits(bq, BQ2589X_REG_08, BQ2589X_VCLAMP_MASK, val << BQ2589X_VCLAMP_SHIFT);
}
EXPORT_SYMBOL_GPL(bq2589x_set_vclamp);

int bq2589x_set_chargevoltage(struct bq2589x *bq, int volt)
{
	u8 val;

	val = (volt - BQ2589X_VREG_BASE) / BQ2589X_VREG_LSB;

	return bq2589x_update_bits(bq, BQ2589X_REG_06, BQ2589X_VREG_MASK, val << BQ2589X_VREG_SHIFT);
}
EXPORT_SYMBOL_GPL(bq2589x_set_chargevoltage);

int bq2589x_set_force_vindpm_enable(struct bq2589x *bq, int enable)
{
	return bq2589x_update_bits(bq, BQ2589X_REG_0D, BQ2589X_FORCE_VINDPM_MASK, enable << BQ2589X_FORCE_VINDPM_SHIFT);
}

int bq2589x_set_input_volt_limit(struct bq2589x *bq, int volt)
{
	u8 val;

	val = (volt - BQ2589X_VINDPM_BASE) / BQ2589X_VINDPM_LSB;

	return bq2589x_update_bits(bq, BQ2589X_REG_0D, BQ2589X_VINDPM_MASK, val << BQ2589X_VINDPM_SHIFT);
}
EXPORT_SYMBOL_GPL(bq2589x_set_input_volt_limit);

int bq2589x_set_input_current_limit_enable(struct bq2589x *bq, int enable)
{
	return bq2589x_update_bits(bq, BQ2589X_REG_00, BQ2589X_ENILIM_MASK, enable << BQ2589X_ENILIM_SHIFT);
}

int bq2589x_set_input_current_limit(struct bq2589x *bq, int curr)
{
	u8 val;

	val = (curr - BQ2589X_IINLIM_BASE) / BQ2589X_IINLIM_LSB;

	return bq2589x_update_bits(bq, BQ2589X_REG_00, BQ2589X_IINLIM_MASK, val << BQ2589X_IINLIM_SHIFT);
}
EXPORT_SYMBOL_GPL(bq2589x_set_input_current_limit);

int bq2589x_set_vindpm_offset(struct bq2589x *bq, int offset)
{
	u8 val;

	val = (offset - BQ2589X_VINDPMOS_BASE) / BQ2589X_VINDPMOS_LSB;

	return bq2589x_update_bits(bq, BQ2589X_REG_01, BQ2589X_VINDPMOS_MASK, val << BQ2589X_VINDPMOS_SHIFT);
}
EXPORT_SYMBOL_GPL(bq2589x_set_vindpm_offset);

void bq2589x_start_charging(struct bq2589x *bq)
{
	bq2589x_enable_charger(bq);
}
EXPORT_SYMBOL_GPL(bq2589x_start_charging);

void bq2589x_stop_charging(struct bq2589x *bq)
{
	bq2589x_disable_charger(bq);
}
EXPORT_SYMBOL_GPL(bq2589x_stop_charging);

int bq2589x_get_charging_status(struct bq2589x *bq)
{
	u8 val;
	int ret;

	ret = bq2589x_read_byte(bq, &val, BQ2589X_REG_0B);
	if (ret < 0) {
		battery_log(BAT_LOG_CRTI, "[battery]%s Failed to read register 0x0b:%d\n", __func__, ret);
		return ret;
	}

	val &= BQ2589X_CHRG_STAT_MASK;
	val >>= BQ2589X_CHRG_STAT_SHIFT;

	return val;
}
EXPORT_SYMBOL_GPL(bq2589x_get_charging_status);

int bq25890_get_charging_status_external(void)
{
	if (g_bq1 == NULL)
		return 0;

	if (bq2589x_get_charging_status(g_bq1) == 3)
		return 1;

	return 0;
}
EXPORT_SYMBOL(bq25890_get_charging_status_external);

void bq2589x_set_otg(int enable)
{
	int ret;

	if (g_bq1 == NULL)
		return;

	if (enable)
		ret = bq2589x_enable_otg(g_bq1);
	else
		ret = bq2589x_disable_otg(g_bq1);

	if (ret < 0)
		battery_log(BAT_LOG_CRTI, "[battery]%s:Failed to %s otg-%d\n",
				    __func__, enable ? "enable" : "disable", ret);
}
EXPORT_SYMBOL_GPL(bq2589x_set_otg);

int bq2589x_set_watchdog_timer(struct bq2589x *bq, u8 timeout)
{
	return bq2589x_update_bits(bq, BQ2589X_REG_07, BQ2589X_WDT_MASK, timeout << BQ2589X_WDT_SHIFT);
}
EXPORT_SYMBOL_GPL(bq2589x_set_watchdog_timer);

int bq2589x_disable_watchdog_timer(struct bq2589x *bq)
{
	u8 val = BQ2589X_WDT_DISABLE << BQ2589X_WDT_SHIFT;

	return bq2589x_update_bits(bq, BQ2589X_REG_07, BQ2589X_WDT_MASK, val);
}
EXPORT_SYMBOL_GPL(bq2589x_disable_watchdog_timer);

void bq2589x_disable_safety_timer(void)
{
	u8 val = BQ2589X_CHG_TIMER_DISABLE << BQ2589X_EN_TIMER_SHIFT;

	if (g_bq1 == NULL)
		return;

	bq2589x_update_bits(g_bq1, BQ2589X_REG_07, BQ2589X_EN_TIMER_MASK, val);
}
EXPORT_SYMBOL_GPL(bq2589x_disable_safety_timer);

int bq2589x_reset_watchdog_timer(struct bq2589x *bq)
{
	u8 val = BQ2589X_WDT_RESET << BQ2589X_WDT_RESET_SHIFT;

	return bq2589x_update_bits(bq, BQ2589X_REG_03, BQ2589X_WDT_RESET_MASK, val);
}
EXPORT_SYMBOL_GPL(bq2589x_reset_watchdog_timer);

int bq2589x_force_dpdm_clean(struct bq2589x *bq)
{
	u8 val;

	if (bq == NULL)
		return -EINVAL;

	val = ~BQ2589X_FORCE_DPDM << BQ2589X_FORCE_DPDM_SHIFT;

	return bq2589x_update_bits(bq, BQ2589X_REG_02, BQ2589X_FORCE_DPDM_MASK, val);
}

int bq2589x_force_dpdm(struct bq2589x *bq)
{
	u8 val;
	int ret;

	if (bq == NULL)
		return -EINVAL;

	val = BQ2589X_FORCE_DPDM << BQ2589X_FORCE_DPDM_SHIFT;

	ret = bq2589x_update_bits(bq, BQ2589X_REG_02, BQ2589X_FORCE_DPDM_MASK, val);
	if (ret)
		return ret;

	mdelay(10);

	return 0;
}
EXPORT_SYMBOL_GPL(bq2589x_force_dpdm);


static int bq2589x_enable_ico(struct bq2589x *bq)
{
	u8 val = BQ2589X_ICO_ENABLE << BQ2589X_ICOEN_SHIFT;

	return bq2589x_update_bits(bq, BQ2589X_REG_02, BQ2589X_ICOEN_MASK, val);
}

static int bq2589x_disable_ico(struct bq2589x *bq)
{
	u8 val = BQ2589X_ICO_DISABLE << BQ2589X_ICOEN_SHIFT;

	return bq2589x_update_bits(bq, BQ2589X_REG_02, BQ2589X_ICOEN_MASK, val);
}

static int bq2589x_enable_max(struct bq2589x *bq)
{
	u8 val = BQ2589X_MAXC_ENABLE << BQ2589X_MAXCEN_SHIFT;

	return bq2589x_update_bits(bq, BQ2589X_REG_02, BQ2589X_MAXCEN_MASK, val);
}

static int bq2589x_disable_max(struct bq2589x *bq)
{
	u8 val = BQ2589X_MAXC_DISABLE << BQ2589X_MAXCEN_SHIFT;

	return bq2589x_update_bits(bq, BQ2589X_REG_02, BQ2589X_MAXCEN_MASK, val);
}

static int bq2589x_enable_hvdcp(struct bq2589x *bq)
{
	u8 val = BQ2589X_HVDCP_ENABLE << BQ2589X_HVDCPEN_SHIFT;

	return bq2589x_update_bits(bq, BQ2589X_REG_02, BQ2589X_HVDCPEN_MASK, val);
}

static int bq2589x_disable_hvdcp(struct bq2589x *bq)
{
	u8 val = BQ2589X_HVDCP_DISABLE << BQ2589X_HVDCPEN_SHIFT;

	return bq2589x_update_bits(bq, BQ2589X_REG_02, BQ2589X_HVDCPEN_MASK, val);
}

void bq2589x_set_ico(struct bq2589x *bq, int enable)
{
	int ret;

	if (enable)
		ret = bq2589x_enable_ico(bq);
	else
		ret = bq2589x_disable_ico(bq);

	if (ret < 0)
		battery_log(BAT_LOG_CRTI, "[battery]%s:Failed to %s ico-%d\n",
				    __func__, enable ? "enable" : "disable", ret);
}
EXPORT_SYMBOL_GPL(bq2589x_set_ico);

int bq2589x_ts_set(struct bq2589x *bq, u8 ts_enable)
{
	u8 val = ts_enable << BQ2589X_TS_PROFILE_SHIFT;

	return bq2589x_update_bits(bq, BQ2589X_REG_14, BQ2589X_TS_PROFILE_MASK, val);
}
EXPORT_SYMBOL_GPL(bq2589x_ts_set);

int bq2589x_reset_chip(struct bq2589x *bq)
{
	u8 val = BQ2589X_RESET << BQ2589X_RESET_SHIFT;

	return bq2589x_update_bits(bq, BQ2589X_REG_14, BQ2589X_RESET_MASK, val);
}
EXPORT_SYMBOL_GPL(bq2589x_reset_chip);

int bq2589x_enter_ship_mode(struct bq2589x *bq)
{
	u8 val = BQ2589X_BATFET_OFF << BQ2589X_BATFET_DIS_SHIFT;

	return bq2589x_update_bits(bq, BQ2589X_REG_09, BQ2589X_BATFET_DIS_MASK, val);
}
EXPORT_SYMBOL_GPL(bq2589x_enter_ship_mode);

void bq2589x_enter_ship_mode_external(void)
{
	if (g_bq1 != NULL)
		bq2589x_enter_ship_mode(g_bq1);
	if (g_bq2 != NULL)
		bq2589x_enter_ship_mode(g_bq2);
}

int bq2589x_exit_ship_mode(struct bq2589x *bq)
{
	u8 val = BQ2589X_BATFET_ON << BQ2589X_BATFET_DIS_SHIFT;

	return bq2589x_update_bits(bq, BQ2589X_REG_09, BQ2589X_BATFET_DIS_MASK, val);
}
EXPORT_SYMBOL_GPL(bq2589x_exit_ship_mode);

int bq2589x_enable_batfet_delay(struct bq2589x *bq)
{
	u8 val = BQ2589X_BATFET_DLY_ON << BQ2589X_BATFET_DLY_SHIFT;

	return bq2589x_update_bits(bq, BQ2589X_REG_09, BQ2589X_BATFET_DLY_MASK, val);
}
EXPORT_SYMBOL_GPL(bq2589x_enable_batfet_delay);

int bq2589x_enter_hiz_mode(struct bq2589x *bq)
{
	u8 val = BQ2589X_HIZ_ENABLE << BQ2589X_ENHIZ_SHIFT;

	return bq2589x_update_bits(bq, BQ2589X_REG_00, BQ2589X_ENHIZ_MASK, val);
}
EXPORT_SYMBOL_GPL(bq2589x_enter_hiz_mode);

int bq2589x_exit_hiz_mode(struct bq2589x *bq)
{
	u8 val = BQ2589X_HIZ_DISABLE << BQ2589X_ENHIZ_SHIFT;

	return bq2589x_update_bits(bq, BQ2589X_REG_00, BQ2589X_ENHIZ_MASK, val);
}
EXPORT_SYMBOL_GPL(bq2589x_exit_hiz_mode);

int bq2589x_get_hiz_mode(struct bq2589x *bq, u8 *state)
{
	u8 val;
	int ret;

	ret = bq2589x_read_byte(bq, &val, BQ2589X_REG_00);
	if (ret)
		return ret;

	*state = (val & BQ2589X_ENHIZ_MASK) >> BQ2589X_ENHIZ_SHIFT;

	return 0;
}
EXPORT_SYMBOL_GPL(bq2589x_get_hiz_mode);

static void bq2589x_high_dcp_set(int enable)
{
	battery_log(BAT_LOG_CRTI, "[battery]%s enable = %d, vbus_voltage_flag = %d\n",
			    __func__, enable, vbus_voltage_flag);

	if (enable && vbus_voltage_flag) {
		bq2589x_enable_max(g_bq1);
		bq2589x_enable_hvdcp(g_bq1);
		mdelay(10);
		bq2589x_force_dpdm(g_bq1);
		bq2589x_set_force_vindpm_enable(g_bq1, 1);

		vbus_voltage_flag = 0;
		g_bq1->status |= BQ2589X_HVDCP_DCP_EXCHANGE;
	} else if (!vbus_voltage_flag && !enable) {
		bq2589x_disable_max(g_bq1);
		bq2589x_disable_hvdcp(g_bq1);
		mdelay(10);
		bq2589x_force_dpdm(g_bq1);
		bq2589x_set_force_vindpm_enable(g_bq1, 1);
		bq2589x_set_input_volt_limit(g_bq1, 4600);
		if (g_bq2 != NULL)
			bq2589x_enter_hiz_mode(g_bq2);

		vbus_voltage_flag = 1;
		g_bq1->status |= BQ2589X_HVDCP_DCP_EXCHANGE;
	}
}


int bq2589x_pumpx_enable(struct bq2589x *bq, int enable)
{
	u8 val;

	if (enable)
		val = BQ2589X_PUMPX_ENABLE << BQ2589X_EN_PUMPX_SHIFT;
	else
		val = BQ2589X_PUMPX_DISABLE << BQ2589X_EN_PUMPX_SHIFT;

	return bq2589x_update_bits(bq, BQ2589X_REG_04, BQ2589X_EN_PUMPX_MASK, val);
}
EXPORT_SYMBOL_GPL(bq2589x_pumpx_enable);

int bq2589x_pumpx_increase_volt(struct bq2589x *bq)
{
	u8 val = BQ2589X_PUMPX_UP << BQ2589X_PUMPX_UP_SHIFT;

	return bq2589x_update_bits(bq, BQ2589X_REG_09, BQ2589X_PUMPX_UP_MASK, val);
}
EXPORT_SYMBOL_GPL(bq2589x_pumpx_increase_volt);

int bq2589x_pumpx_increase_volt_done(struct bq2589x *bq)
{
	u8 val;
	int ret;

	ret = bq2589x_read_byte(bq, &val, BQ2589X_REG_09);
	if (ret)
		return ret;

	return (val & BQ2589X_PUMPX_UP_MASK) ? 1 : 0;
}
EXPORT_SYMBOL_GPL(bq2589x_pumpx_increase_volt_done);

int bq2589x_pumpx_decrease_volt(struct bq2589x *bq)
{
	u8 val = BQ2589X_PUMPX_DOWN << BQ2589X_PUMPX_DOWN_SHIFT;

	return bq2589x_update_bits(bq, BQ2589X_REG_09, BQ2589X_PUMPX_DOWN_MASK, val);
}
EXPORT_SYMBOL_GPL(bq2589x_pumpx_decrease_volt);

int bq2589x_pumpx_decrease_volt_done(struct bq2589x *bq)
{
	u8 val;
	int ret;

	ret = bq2589x_read_byte(bq, &val, BQ2589X_REG_09);
	if (ret)
		return ret;

	return (val & BQ2589X_PUMPX_DOWN_MASK) ? 1 : 0;
}
EXPORT_SYMBOL_GPL(bq2589x_pumpx_decrease_volt_done);

static int bq2589x_force_ico(struct bq2589x *bq)
{
	u8 val = BQ2589X_FORCE_ICO << BQ2589X_FORCE_ICO_SHIFT;

	return bq2589x_update_bits(bq, BQ2589X_REG_09, BQ2589X_FORCE_ICO_MASK, val);
}
EXPORT_SYMBOL_GPL(bq2589x_force_ico);

static int bq2589x_check_force_ico_done(struct bq2589x *bq)
{
	u8 val;
	int ret;

	ret = bq2589x_read_byte(bq, &val, BQ2589X_REG_14);

	battery_log(BAT_LOG_CRTI, "[battery]bq2589x_check_force_ico_done:%d value(0x%x)\n", ret, val);

	if (ret)
		return ret;

	return (val & BQ2589X_ICO_OPTIMIZED_MASK) ? 1 : 0;
}
EXPORT_SYMBOL_GPL(bq2589x_check_force_ico_done);

static int __maybe_unused bq2589x_read_idpm_limit(struct bq2589x *bq)
{
	u8 val;
	int curr;
	int ret;

	ret = bq2589x_read_byte(bq, &val, BQ2589X_REG_13);
	if (ret < 0) {
		battery_log(BAT_LOG_CRTI, "[battery]read idpm limit failed:%d\n", ret);
		return ret;
	}

	curr = BQ2589X_IDPM_LIM_BASE + ((val & BQ2589X_IDPM_LIM_MASK) >> BQ2589X_IDPM_LIM_SHIFT) * BQ2589X_IDPM_LIM_LSB;

	return curr;
}
EXPORT_SYMBOL_GPL(bq2589x_read_idpm_limit);

static bool __maybe_unused bq2589x_is_charge_done(struct bq2589x *bq)
{
	u8 val;
	int ret;

	ret = bq2589x_read_byte(bq, &val, BQ2589X_REG_0B);
	if (ret < 0) {
		battery_log(BAT_LOG_CRTI, "[battery]%s:read REG0B failed:%d\n", __func__, ret);
		return false;
	}

	val &= BQ2589X_CHRG_STAT_MASK;
	val >>= BQ2589X_CHRG_STAT_SHIFT;

	return (val == BQ2589X_CHRG_STAT_CHGDONE);
}
EXPORT_SYMBOL_GPL(bq2589x_is_charge_done);


void bq2589x_charging_hw_inputcurrent_limit_external(int value)
{
	if (g_bq1 == NULL)
		return;

	if (!(g_bq1->status & BQ2589X_STATUS_PLUGIN))
		return;

	bq2589x_set_input_current_limit(g_bq1, value / 100);
	if (g_bq2 != NULL)
		bq2589x_set_input_current_limit(g_bq2, value / 200);
}

void bq2589x_charging_set_jeita_current(int charge_current)
{
	jeita_current = charge_current;
}

void bq2589x_charging_set_jeita_input_limit(int input_limit)
{
	jeita_input_limit = input_limit;
}

void bq25890_charging_curernt_set_external(int value)
{
	if (g_bq1 == NULL)
		return;

	battery_log(BAT_LOG_CRTI, "[battery]%s set current =%d, vbus_voltage_flag= 0x%x\n",
			    __func__, value, vbus_voltage_flag);

	if (!(g_bq1->status & BQ2589X_STATUS_PLUGIN))
		return;

	if ((value > 225000) && !vbus_voltage_flag) {
		if (g_bq2 != NULL && g_bq2->enabled) {
			bq2589x_set_chargecurrent(g_bq1, value / 200);
			bq2589x_set_chargecurrent(g_bq2, value / 200);
			bq2589x_enable_charger(g_bq2);
		}
	} else {
		if (vbus_voltage_flag && value > 160000)
			value = 160000;

		if (g_bq2 != NULL && g_bq2->enabled)
			bq2589x_disable_charger(g_bq2);

		bq2589x_set_chargecurrent(g_bq1, value / 100);
	}
}

void bq2589x_dump_register(struct bq2589x *bq)
{
	u8 reg[21];
	int i;

	battery_log(BAT_LOG_CRTI, "[battery][bq2589x]\n");

	for (i = 0; i < 21; i++) {
		bq2589x_read_byte(bq, &reg[i], i);
		battery_log(BAT_LOG_CRTI, "[battery][0x%x]=0x%x\n", i, reg[i]);
	}
}

static int bq2589x_init_device(struct bq2589x *bq)
{
	int ret;

	ret = bq2589x_set_chargecurrent(bq, 512);
	if (ret < 0) {
		battery_log(BAT_LOG_CRTI, "[battery]%s:Failed to set charge current:%d\n", __func__, ret);
		return ret;
	}

	ret = bq2589x_set_chargevoltage(bq, CHARGING_VOLTAGE);
	if (ret < 0) {
		battery_log(BAT_LOG_CRTI, "[battery]%s:Failed to set charge voltage:%d\n", __func__, ret);
		return ret;
	}

	ret = bq2589x_set_vindpm_offset(bq, 600);
	if (ret < 0) {
		battery_log(BAT_LOG_CRTI, "[battery]%s:Failed to set vindpm offset:%d\n", __func__, ret);
		return ret;
	}

	bq2589x_ts_set(bq, 0);

	if (bq == g_bq1) {
		bq2589x_set_ico(bq, 1);

		ret = bq2589x_pumpx_enable(bq, 0);
		if (ret) {
			battery_log(BAT_LOG_CRTI, "[battery]%s:Failed to disable pumpx:%d\n", __func__, ret);
			return ret;
		}

		ret = bq2589x_set_term_current(bq, 150);
		if (ret < 0) {
			battery_log(BAT_LOG_CRTI, "[battery]%s:Failed to set termination current:%d\n", __func__, ret);
			return ret;
		}

		bq2589x_set_watchdog_timer(bq, BQ2589X_WDT_40S);
	} else if (bq == g_bq2) {
		ret = bq2589x_disable_charger(bq);
		if (ret < 0) {
			battery_log(BAT_LOG_CRTI, "[battery]%s:Failed to disable charger:%d\n", __func__, ret);
			return ret;
		}

		bq2589x_set_ico(bq, 0);

		ret = bq2589x_set_term_current(bq, 150);
		if (ret < 0) {
			battery_log(BAT_LOG_CRTI, "[battery]%s:Failed to set termination current:%d\n", __func__, ret);
			return ret;
		}

		ret = bq2589x_enter_hiz_mode(bq);
		if (ret < 0) {
			battery_log(BAT_LOG_CRTI, "[battery]%s:Failed to enter hiz charger 2:%d\n", __func__, ret);
			return ret;
		}

		bq2589x_disable_watchdog_timer(bq);
	}

	return ret;
}

static int bq2589x_charge_status(struct bq2589x *bq)
{
	u8 val = 0;

	bq2589x_read_byte(bq, &val, BQ2589X_REG_0B);
	val &= BQ2589X_CHRG_STAT_MASK;
	val >>= BQ2589X_CHRG_STAT_SHIFT;

	switch (val) {
	case BQ2589X_CHRG_STAT_FASTCHG:
		return POWER_SUPPLY_CHARGE_TYPE_FAST;
	case BQ2589X_CHRG_STAT_PRECHG:
		return POWER_SUPPLY_CHARGE_TYPE_TRICKLE;
	case BQ2589X_CHRG_STAT_CHGDONE:
	case BQ2589X_CHRG_STAT_IDLE:
		return POWER_SUPPLY_CHARGE_TYPE_NONE;
	default:
		return POWER_SUPPLY_CHARGE_TYPE_UNKNOWN;
	}
}

static enum power_supply_property bq2589x_charger_props[] = {
	POWER_SUPPLY_PROP_CHARGE_TYPE,
	POWER_SUPPLY_PROP_ONLINE,
};


static int bq2589x_usb_get_property(struct power_supply *psy,
				    enum power_supply_property psp,
				    union power_supply_propval *val)
{
	struct bq2589x *bq = container_of(psy, struct bq2589x, usb);
	u8 type = bq2589x_get_vbus_type(bq);

	switch (psp) {
	case POWER_SUPPLY_PROP_ONLINE:
		val->intval = (type == BQ2589X_VBUS_USB_SDP || type == BQ2589X_VBUS_USB_DCP);
		break;
	case POWER_SUPPLY_PROP_CHARGE_TYPE:
		val->intval = bq2589x_charge_status(bq);
		break;
	default:
		return -EINVAL;
	}

	return 0;
}

static int bq2589x_wall_get_property(struct power_supply *psy,
				     enum power_supply_property psp,
				     union power_supply_propval *val)
{
	struct bq2589x *bq = container_of(psy, struct bq2589x, wall);
	u8 type = bq2589x_get_vbus_type(bq);

	switch (psp) {
	case POWER_SUPPLY_PROP_ONLINE:
		val->intval = (type == BQ2589X_VBUS_MAXC ||
			       type == BQ2589X_VBUS_UNKNOWN ||
			       type == BQ2589X_VBUS_NONSTAND);
		break;
	case POWER_SUPPLY_PROP_CHARGE_TYPE:
		val->intval = bq2589x_charge_status(bq);
		break;
	default:
		return -EINVAL;
	}

	return 0;
}

static int bq2589x_wall_set_property(struct power_supply *psy,
				     enum power_supply_property psp,
				     const union power_supply_propval *val)
{

	switch (psp) {
	default:
		return -EINVAL;
	}
}

static int bq2589x_psy_register(struct bq2589x *bq)
{
	int ret;

	bq->usb.name = "bq2589x-usb";
	bq->usb.type = POWER_SUPPLY_TYPE_USB;
	bq->usb.properties = bq2589x_charger_props;
	bq->usb.num_properties = ARRAY_SIZE(bq2589x_charger_props);
	bq->usb.get_property = bq2589x_usb_get_property;

	ret = power_supply_register(bq->dev, &bq->usb);
	if (ret < 0) {
		battery_log(BAT_LOG_CRTI, "[battery]%s:failed to register usb psy:%d\n", __func__, ret);
		return ret;
	}

	bq->wall.name = "bq2589x-Wall";
	bq->wall.type = POWER_SUPPLY_TYPE_MAINS;
	bq->wall.properties = bq2589x_charger_props;
	bq->wall.num_properties = ARRAY_SIZE(bq2589x_charger_props);
	bq->wall.get_property = bq2589x_wall_get_property;
	bq->wall.set_property = bq2589x_wall_set_property;
//	bq->wall.property_is_writeable = bq2589x_wall_property_is_writeable;

	ret = power_supply_register(bq->dev, &bq->wall);
	if (ret < 0) {
		battery_log(BAT_LOG_CRTI, "[battery]%s:failed to register wall psy:%d\n", __func__, ret);
		power_supply_unregister(&bq->usb);
		return ret;
	}

	return 0;
}

static void bq2589x_psy_unregister(struct bq2589x *bq)
{
	power_supply_unregister(&bq->usb);
	power_supply_unregister(&bq->wall);
}

static ssize_t bq2589x_store_registers(struct device *dev,
				       struct device_attribute *attr,
				       const char *buf, size_t size)
{
	unsigned int addr, val;

	battery_log(BAT_LOG_CRTI, "[battery]%s size = %zu\n", __func__, size);

	if (sscanf(buf, "%x,%x", &addr, &val) != 2)
		return -EINVAL;

	battery_log(BAT_LOG_CRTI, "[battery]%s addr=0x%x, val=0x%x\n", __func__, addr, val);

	if (g_bq1 == NULL)
		return -ENODEV;

	bq2589x_write_byte(g_bq1, (u8)addr, (u8)val);

	return size;
}

static ssize_t bq2589x_show_registers(struct device *dev,
				      struct device_attribute *attr, char *buf)
{
	u8 val;
	int idx = 0;
	int addr;
	int ret;

	idx += sprintf(&buf[idx], "Charger 1:\n");
	if (g_bq1 != NULL) {
		for (addr = 0; addr <= 0x14; addr++) {
			ret = bq2589x_read_byte(g_bq1, &val, addr);
			if (ret == 0)
				idx += sprintf(&buf[idx], "Reg[0x%.2x] = 0x%.2x\n", addr, val);
		}
	}

	idx += sprintf(&buf[idx], "Charger 2:\n");
	if (g_bq2 != NULL) {
		for (addr = 0; addr <= 0x14; addr++) {
			ret = bq2589x_read_byte(g_bq2, &val, addr);
			if (ret == 0)
				idx += sprintf(&buf[idx], "Reg[0x%.2x] = 0x%.2x\n", addr, val);
		}
	}

	return idx;
}

static ssize_t bq2589x_store_current(struct device *dev,
				     struct device_attribute *attr,
				     const char *buf, size_t size)
{
	int test_current;

	if (sscanf(buf, "%d", &test_current) != 1)
		return -EINVAL;

	battery_log(BAT_LOG_CRTI, "[battery]%s test_current=%d\n", __func__, test_current);
	bq25890_charging_curernt_set_external(test_current);

	return size;
}

static ssize_t bq2589x_show_current(struct device *dev,
				    struct device_attribute *attr, char *buf)
{
	return sprintf(buf, "test_current:%d\n", test_current);
}

static ssize_t bq2589x_store_temp(struct device *dev,
				  struct device_attribute *attr,
				  const char *buf, size_t size)
{
	int test_temp;

	if (sscanf(buf, "%d", &test_temp) != 1)
		return -EINVAL;

	battery_log(BAT_LOG_CRTI, "[battery]%s test_temp=%d\n", __func__, test_temp);

	return size;
}

static ssize_t bq2589x_show_temp(struct device *dev,
				 struct device_attribute *attr, char *buf)
{
	return sprintf(buf, "test_temp:%d\n", test_temp);
}

static ssize_t bq2589x_store_charger_disable(struct device *dev,
					     struct device_attribute *attr,
					     const char *buf, size_t size)
{
	if (sscanf(buf, "%d", &bq2589x_cmd_set_hiz) != 1)
		return -EINVAL;

	battery_log(BAT_LOG_CRTI, "[battery]%s bq2589x_cmd_set_hiz=%d\n", __func__, bq2589x_cmd_set_hiz);

	if (g_bq1 == NULL)
		return -ENODEV;

	if (bq2589x_cmd_set_hiz) {
		bq2589x_adc_stop(g_bq1);
		bq2589x_enter_hiz_mode(g_bq1);
		bq2589x_disable_watchdog_timer(g_bq1);

		if (g_bq2 != NULL) {
			bq2589x_adc_stop(g_bq2);
			bq2589x_disable_watchdog_timer(g_bq2);
		}
	} else {
		bq2589x_adc_start(g_bq1, false);
		bq2589x_exit_hiz_mode(g_bq1);

		if (g_bq2 != NULL)
			bq2589x_adc_start(g_bq2, false);
	}

	return size;
}

static ssize_t bq2589x_show_charger_disable(struct device *dev,
					    struct device_attribute *attr, char *buf)
{
	return sprintf(buf, "bq2589x_cmd_set_hiz:%d\n", bq2589x_cmd_set_hiz);
}

static ssize_t bq2589x_show_vbus(struct device *dev,
				 struct device_attribute *attr, char *buf)
{
	if (g_bq1 == NULL)
		return -ENODEV;

	return sprintf(buf, "%d\n", bq2589x_adc_read_vbus_volt(g_bq1));
}

static DEVICE_ATTR(registers, 0660, bq2589x_show_registers, bq2589x_store_registers);
static DEVICE_ATTR(vbus, 0440, bq2589x_show_vbus, NULL);
static DEVICE_ATTR(value, 0660, bq2589x_show_current, bq2589x_store_current);
static DEVICE_ATTR(temp, 0660, bq2589x_show_temp, bq2589x_store_temp);
static DEVICE_ATTR(charger_disable, 0660, bq2589x_show_charger_disable, bq2589x_store_charger_disable);

static struct attribute *bq2589x_attributes[] = {
	&dev_attr_registers.attr,
	&dev_attr_vbus.attr,
	&dev_attr_value.attr,
	&dev_attr_temp.attr,
	&dev_attr_charger_disable.attr,
	NULL,
};

static const struct attribute_group bq2589x_attr_group = {
	.attrs = bq2589x_attributes,
};

static int bq2589x_parse_dt(struct device *dev, struct bq2589x *bq)
{
	struct device_node *np = dev->of_node;
	int ret;

	ret = of_property_read_u32(np, "ti,bq2589x,vbus-volt-high-level", &bq->vbus_volt_high_level);
	if (ret)
		return ret;

	ret = of_property_read_u32(np, "ti,bq2589x,vbus-volt-low-level", &bq->vbus_volt_low_level);
	if (ret)
		return ret;

	ret = of_property_read_u32(np, "ti,bq2589x,vbat-min-volt-to-tuneup", &bq->vbat_min_volt_to_tuneup);
	if (ret)
		return ret;

	return 0;
}

static int bq2589x_detect_device(struct bq2589x *bq)
{
	u8 data = 0;
	int ret;

	ret = bq2589x_read_byte(bq, &data, BQ2589X_REG_14);
	battery_log(BAT_LOG_CRTI, "[battery]%s:data:%x\n", __func__, data);

	if (ret == 0) {
		bq->part_no = (data & BQ2589X_PN_MASK) >> BQ2589X_PN_SHIFT;
		bq->revision = (data & BQ2589X_DEV_REV_MASK) >> BQ2589X_DEV_REV_SHIFT;
	}

	return ret;
}

static void bq2589x_adjust_absolute_vindpm(struct bq2589x *bq)
{
	u16 vbus_volt;
	u16 vindpm_volt;
	int ret;

	vbus_volt = bq2589x_adc_read_vbus_volt(bq);
	if (vbus_volt < 6000)
		vindpm_volt = vbus_volt - 600;
	else
		vindpm_volt = vbus_volt - 1200;

	ret = bq2589x_set_input_volt_limit(bq, vindpm_volt);
	if (ret < 0)
		battery_log(BAT_LOG_CRTI, "[battery]%s:Set vindpm %d failed:%d\n", __func__, vindpm_volt, ret);
	else
		battery_log(BAT_LOG_CRTI, "[battery]%s:Set vindpm %d ok\n", __func__, vindpm_volt);
}

static int bq2589x_set_dpdm(struct bq2589x *bq, int enable)
{
	u8 val = enable << BQ2589X_AUTO_DPDM_EN_SHIFT;

	return bq2589x_update_bits(bq, BQ2589X_REG_02, BQ2589X_AUTO_DPDM_EN_MASK, val);
}

int bq2589x_dpdm_enable(void)
{
	if (g_bq1 == NULL)
		return -ENODEV;

	bq2589x_set_dpdm(g_bq1, true);

	return 0;
}

int bq2589x_auto_dpdm_detect(int mtk_charger_type, int enable)
{
	static int bq2589x_dpdm_detect;
	u8 status = 0;

	if (g_bq1 == NULL || enable == bq2589x_dpdm_detect)
		return 0;

	bq2589x_read_byte(g_bq1, &status, BQ2589X_REG_0B);
	if (!(status & BQ2589X_PG_STAT_MASK) && mtk_charger_type != CHARGER_UNKNOWN) {
		battery_log(BAT_LOG_CRTI, "[battery]%s:power not good, status=0x%x\n", __func__, status);
		return 0;
	}

	if (mtk_charger_type == CHARGER_UNKNOWN) {
		bq2589x_exit_hiz_mode(g_bq1);
		bq2589x_enable_charger(g_bq1);
		bq2589x_force_dpdm_clean(g_bq1);
		bq2589x_dpdm_detect = 0;
	} else if (mtk_charger_type == CHARGING_HOST || mtk_charger_type == STANDARD_HOST) {
		if (mtk_charger_type == CHARGING_HOST)
			g_bq1->vbus_type = BQ2589X_VBUS_USB_CDP;
		else
			g_bq1->vbus_type = BQ2589X_VBUS_USB_SDP;

		bq2589x_dpdm_detect = 1;
		battery_log(BAT_LOG_CRTI, "[battery]%s:adapter plugged in\n", __func__);
		g_bq1->status |= BQ2589X_STATUS_PLUGIN;
		schedule_work(&g_bq1->adapter_in_work);
	} else {
		bq2589x_set_dpdm(g_bq1, enable);
		bq2589x_force_dpdm(g_bq1);
		bq2589x_dpdm_detect = 1;
		g_bq1->status &= ~BQ2589X_STATUS_PLUGIN;
	}

	battery_log(BAT_LOG_CRTI, "%s type=%d enable=%d detect=%d\n",
			    __func__, mtk_charger_type, enable, bq2589x_dpdm_detect);
	bq2589x_dump_register(g_bq1);

	return 0;
}
EXPORT_SYMBOL_GPL(bq2589x_auto_dpdm_detect);

static void bq2589x_adapter_in_workfunc(struct work_struct *work)
{
	struct bq2589x *bq = container_of(work, struct bq2589x, adapter_in_work);
	int ret;

	if (bq->vbus_type != BQ2589X_VBUS_OTG) {
		bq2589x_adc_start(g_bq1, false);
		if (g_bq2 != NULL)
			bq2589x_adc_start(g_bq2, false);
	}

	bq2589x_init_device(g_bq1);

	if (g_bq2 != NULL) {
		bq2589x_init_device(g_bq2);
		ret = bq2589x_enter_hiz_mode(g_bq2);
		if (ret < 0)
			battery_log(BAT_LOG_CRTI, "[battery]%s:Charger 2 enter hiz failed\n", __func__);
		else
			g_bq2->enabled = false;
	}

	if (bq->vbus_type == BQ2589X_VBUS_MAXC) {
		is_max_charge = 1;
		if (ico_state == ICO_DONE_STATE || ico_state == ICO_INIT_STATE)
			schedule_delayed_work(&bq->ico_work, 2 * HZ);
	} else if (bq->vbus_type == BQ2589X_VBUS_USB_DCP) {
		bq2589x_set_input_current_limit(g_bq1, 1600);
		bq2589x_set_chargecurrent(g_bq1, 1600);
	} else if (bq->vbus_type == BQ2589X_VBUS_USB_SDP) {
		bq2589x_set_chargecurrent(g_bq1, 512);
	} else if (bq->vbus_type == BQ2589X_VBUS_USB_CDP) {
		bq2589x_set_chargecurrent(g_bq1, 1500);
	} else {
		bq2589x_set_input_current_limit(g_bq1, 512);
		bq2589x_set_chargecurrent(g_bq1, 512);
	}

	if (bq->use_absolute_vindpm)
		bq2589x_adjust_absolute_vindpm(bq);

	if (bq->vbus_type != BQ2589X_VBUS_MAXC) {
		bq2589x_enable_charger(g_bq1);
		schedule_delayed_work(&bq->monitor_work, 10 * HZ);
	}

	bq->status &= ~BQ2589X_HVDCP_DCP_EXCHANGE;
}

static void bq2589x_adapter_out_workfunc(struct work_struct *work)
{
	struct bq2589x *bq = container_of(work, struct bq2589x, adapter_out_work);

	if (g_bq1 == NULL)
		return;

	bq2589x_set_force_vindpm_enable(g_bq1, 1);
	bq2589x_set_input_volt_limit(g_bq1, 4600);

	bq2589x_adc_stop(g_bq1);
	bq2589x_set_chargecurrent(g_bq1, 512);
	bq2589x_exit_hiz_mode(g_bq1);
	bq2589x_enable_charger(g_bq1);

	bq2589x_enable_max(g_bq1);
	bq2589x_enable_hvdcp(g_bq1);

	bq2589x_set_dpdm(g_bq1, false);
	bq2589x_auto_dpdm_detect(CHARGER_UNKNOWN, false);

	vbus_voltage_flag = 0;
	is_max_charge = 0;
	last_temp_level = 0;
	ico_state = ICO_INIT_STATE;
	g_bq1->ico_value = 0;
	bq->status &= ~BQ2589X_HVDCP_DCP_EXCHANGE;
	bq2589x_cmd_set_hiz = 0;
	g_bq1->temp_init = 0;

	if (g_bq2 != NULL) {
		bq2589x_adc_stop(g_bq2);
		bq2589x_set_input_volt_limit(g_bq2, 4600);
		bq2589x_set_chargecurrent(g_bq2, 512);
		bq2589x_disable_charger(g_bq2);
	}

	cancel_delayed_work(&bq->monitor_work);
	cancel_delayed_work(&bq->ico_work);
}

static void bq2589x_ico_workfunc(struct work_struct *work)
{
	struct bq2589x *bq = container_of(work, struct bq2589x, ico_work.work);
	u8 status;
	int ret;
	static int value;
	int vbus, vbat, ichg;
	static int ldpmlin;
	static int inputlimit;
	int ico_done;

	if (g_bq1 == NULL || g_bq2 == NULL)
		return;

	switch (ico_state) {
	case ICO_INIT_STATE:
	default:
		bq2589x_disable_charger(g_bq1);
		bq2589x_exit_hiz_mode(g_bq2);

		bq2589x_set_input_current_limit(g_bq1, 500);
		bq2589x_set_input_current_limit(g_bq2, 2000);

		bq2589x_enable_charger(g_bq2);
		bq2589x_set_chargecurrent(g_bq1, 2250);
		bq2589x_set_chargecurrent(g_bq2, 2250);

		bq2589x_set_force_vindpm_enable(g_bq1, 1);
		bq2589x_adjust_absolute_vindpm(g_bq1);

		bq2589x_enable_charger(g_bq2);

		vbus = bq2589x_adc_read_vbus_volt(g_bq2);
		vbat = bq2589x_adc_read_battery_volt(g_bq2);
		ichg = bq2589x_adc_read_charge_current(g_bq2);
		if (vbus == 0) {
			ico_state = ICO_REG_RETRY_STATE;
			schedule_delayed_work(&bq->ico_work, 2 * HZ);
			break;
		}
		value = vbat * ichg / vbus / 9 * 10;
		inputlimit = 500;

		bq2589x_set_input_current_limit(g_bq1, inputlimit);
		bq2589x_enable_charger(g_bq1);
		bq2589x_set_ico(g_bq1, 1);
		bq2589x_dump_register(g_bq1);

		if (bq2589x_charge_status(bq) != POWER_SUPPLY_CHARGE_TYPE_FAST ||
		    vbat > ICO_CV_VOLTAGE) {
			ico_state = ICO_SETUP_TABLE_STATE;
			ldpmlin = 1300;
			schedule_delayed_work(&bq->ico_work, 0);
			break;
		}

		ret = bq2589x_read_byte(bq, &status, BQ2589X_REG_13);
		if (ret < 0) {
			ico_state = ICO_REG_RETRY_STATE;
			schedule_delayed_work(&bq->ico_work, 2 * HZ);
			break;
		}

		ico_state = ICO_INCREASE_CURRENT_STATE;
		ldpmlin = (int)(((status & BQ2589X_IDPM_LIM_MASK) * BQ2589X_IDPM_LIM_LSB) + BQ2589X_IDPM_LIM_BASE);
		schedule_delayed_work(&bq->ico_work, 0);
		break;

	case ICO_ISSUE_STATE:
		ret = bq2589x_check_force_ico_done(bq);
		if (ret) {
			ret = bq2589x_read_byte(bq, &status, BQ2589X_REG_13);
			ldpmlin = (int)(((status & BQ2589X_IDPM_LIM_MASK) * BQ2589X_IDPM_LIM_LSB) + BQ2589X_IDPM_LIM_BASE);
			ico_state = ICO_INCREASE_CURRENT_STATE;
			bq2589x_force_ico(bq);
			schedule_delayed_work(&bq->ico_work, 3 * HZ);
		} else {
			ico_state = ICO_FAIL_STATE;
			schedule_delayed_work(&bq->ico_work, 3 * HZ);
		}
		break;

	case ICO_SETUP_TABLE_STATE:
		temp_adjust_current_limit_init(ldpmlin * 100);
		ico_done = value + ldpmlin;
		g_bq1->ico_value = ldpmlin;
		inputlimit = 500;
		ldpmlin = 0;
		ico_state = ICO_DONE_STATE;
		schedule_delayed_work(&bq->ico_work, 0);
		break;

	case ICO_DONE_STATE:
		temp_adjust_current_limit_dump();
		bq2589x_set_input_current_limit(g_bq1, g_bq1->ico_value);
		bq2589x_set_ico(g_bq1, 1);
		bq2589x_enable_charger(g_bq1);
		schedule_delayed_work(&bq->charger2_enable_work, 1 * HZ);
		schedule_delayed_work(&bq->monitor_work, 3 * HZ);
		break;

	case ICO_FAIL_STATE:
		ico_state = ICO_SETUP_TABLE_STATE;
		ldpmlin = 1300;
		schedule_delayed_work(&bq->ico_work, 0);
		break;

	case ICO_FORCE_RETRY_STATE:
		ret = bq2589x_force_ico(bq);
		if (ret < 0) {
			ico_state = ICO_FAIL_STATE;
			schedule_delayed_work(&bq->ico_work, 3 * HZ);
		} else {
			ico_state = ICO_ISSUE_STATE;
			schedule_delayed_work(&bq->ico_work, 3 * HZ);
		}
		break;

	case ICO_REG_RETRY_STATE:
		ret = bq2589x_read_byte(bq, &status, BQ2589X_REG_13);
		if (ret < 0) {
			schedule_delayed_work(&bq->ico_work, 2 * HZ);
			break;
		}
		ico_state = ICO_INCREASE_CURRENT_STATE;
		ldpmlin = (int)(((status & BQ2589X_IDPM_LIM_MASK) * BQ2589X_IDPM_LIM_LSB) + BQ2589X_IDPM_LIM_BASE);
		schedule_delayed_work(&bq->ico_work, 0);
		break;

	case ICO_INCREASE_CURRENT_STATE:
		if (ldpmlin >= 2000) {
			ico_state = ICO_SETUP_TABLE_STATE;
			schedule_delayed_work(&bq->ico_work, 0);
		} else if (ldpmlin == inputlimit) {
			ret = bq2589x_force_ico(bq);
			if (ret < 0) {
				schedule_delayed_work(&bq->ico_work, 1 * HZ);
			} else {
				inputlimit += 500;
				bq2589x_set_input_current_limit(g_bq1, inputlimit);
				ico_state = ICO_ISSUE_STATE;
				schedule_delayed_work(&bq->ico_work, 3 * HZ);
			}
		} else {
			ico_state = ICO_SETUP_TABLE_STATE;
			schedule_delayed_work(&bq->ico_work, 0);
		}
		break;
	}
}

static void bq2589x_charger2_enable_workfunc(struct work_struct *work)
{
	int ret;

	if (g_bq2 == NULL)
		return;

	if (is_max_charge && g_bq1 != NULL)
		bq2589x_adjust_absolute_vindpm(g_bq1);

	ret = bq2589x_exit_hiz_mode(g_bq2);
	if (ret) {
		battery_log(BAT_LOG_CRTI, "[battery]%s:charger 2 exit hiz failed:%d\n", __func__, ret);
		return;
	}

	g_bq2->enabled = true;
	bq2589x_enable_charger(g_bq2);
}

static void bq2589x_check_if_tuneup_workfunc(struct work_struct *work)
{
	struct bq2589x *bq = container_of(work, struct bq2589x, check_to_tuneup_work.work);

	if (g_bq1 == NULL)
		return;

	g_bq1->vbat_volt = bq2589x_adc_read_battery_volt(g_bq1);

	if (g_bq1->vbat_volt > g_bq1->vbat_min_volt_to_tuneup &&
	    g_bq1->vbat_volt < ICO_CV_VOLTAGE) {
		voltcontrol.TuneTargetVolt = g_bq1->vbus_volt_high_level;
		voltcontrol.toTuneUpVolt = true;
		voltcontrol.toTuneDownVolt = false;
		voltcontrol.TuneVoltDone = false;
		voltcontrol.TuneCounter = 0;
		voltcontrol.TuneFail = false;
		schedule_delayed_work(&bq->volt_tune_work, 0);
	} else if (g_bq1->vbat_volt > ICO_CV_VOLTAGE) {
		if (ico_state == ICO_DONE_STATE) {
			ico_state = ICO_INIT_STATE;
			schedule_delayed_work(&bq->ico_work, 0);
		}
	} else {
		schedule_delayed_work(&bq->check_to_tuneup_work, 2 * HZ);
	}
}

static void bq2589x_tune_volt_workfunc(struct work_struct *work)
{
	struct bq2589x *bq = container_of(work, struct bq2589x, volt_tune_work.work);
	static bool pumpx_cmd_issued;
	int ret;

	if (g_bq1 == NULL)
		return;

	g_bq1->vbus_volt = bq2589x_adc_read_vbus_volt(g_bq1);

	if ((voltcontrol.toTuneUpVolt && g_bq1->vbus_volt > voltcontrol.TuneTargetVolt) ||
	    (voltcontrol.toTuneDownVolt && g_bq1->vbus_volt < voltcontrol.TuneTargetVolt)) {
		voltcontrol.TuneVoltDone = true;
		bq2589x_adjust_absolute_vindpm(bq);
		if (voltcontrol.toTuneUpVolt && ico_state == ICO_DONE_STATE) {
			ico_state = ICO_INIT_STATE;
			schedule_delayed_work(&bq->ico_work, 0);
		}
		return;
	}

	if (voltcontrol.TuneCounter > 10) {
		voltcontrol.TuneFail = true;
		bq2589x_adjust_absolute_vindpm(bq);
		if (voltcontrol.toTuneUpVolt && ico_state == ICO_DONE_STATE) {
			ico_state = ICO_INIT_STATE;
			schedule_delayed_work(&bq->ico_work, 0);
		}
		return;
	}

	if (!pumpx_cmd_issued) {
		if (voltcontrol.toTuneUpVolt)
			ret = bq2589x_pumpx_increase_volt(bq);
		else if (voltcontrol.toTuneDownVolt)
			ret = bq2589x_pumpx_decrease_volt(bq);
		else
			return;

		if (ret) {
			schedule_delayed_work(&bq->volt_tune_work, HZ);
		} else {
			pumpx_cmd_issued = true;
			voltcontrol.TuneCounter++;
			schedule_delayed_work(&bq->volt_tune_work, 3 * HZ);
		}
	} else {
		if (voltcontrol.toTuneUpVolt)
			ret = bq2589x_pumpx_increase_volt_done(bq);
		else if (voltcontrol.toTuneDownVolt)
			ret = bq2589x_pumpx_decrease_volt_done(bq);
		else
			return;

		if (ret == 0) {
			bq2589x_adjust_absolute_vindpm(bq);
			pumpx_cmd_issued = false;
		}

		schedule_delayed_work(&bq->volt_tune_work, HZ);
	}
}

static void temp_adjust_current_limit_init(int current_limit)
{
	int temp_level;

	for (temp_level = 0; temp_level < TEMP_CURRENT_TABLE_LENGTH; temp_level++) {
		int max_limit = screen_off_current_table[temp_level][4];

		screen_off_current_table[temp_level][3] = (max_limit >= current_limit) ?
							  current_limit : max_limit;
	}
}

static void temp_adjust_current_limit_dump(void)
{
	int temp_level;

	for (temp_level = 0; temp_level < TEMP_CURRENT_TABLE_LENGTH; temp_level++) {
		battery_log(BAT_LOG_CRTI, "[battery]%s:temp=%d,adjust limit=%d\n",
				    __func__, temp_level, screen_off_current_table[temp_level][3]);
	}
}

static int bq2589x_adjust_charge_current(int temp)
{
	int hvdcp_enable;
	int charge_current;
	int current_limit;
	int temp_level;
	int battery_cap;
	int disable_quick;
	static int last_temp_level;
	int (*temp_current_table)[5];

	battery_cap = bat_get_ui_percentage();

	if (battery_cap >= 90 || screen_on || g_bq1->disable_quick_charge)
		disable_quick = true;
	else
		disable_quick = false;

	if (disable_quick)
		temp_current_table = screen_on_current_table;
	else
		temp_current_table = screen_off_current_table;

	for (temp_level = 0; temp_level < TEMP_CURRENT_TABLE_LENGTH; temp_level++) {
		if (temp < temp_current_table[temp_level][0])
			break;
	}

	if (temp_level <= 1) {
		temp_level = 0;
		last_temp_level = 0;
	} else {
		temp_level = temp_level - 1;
	}

	if (temp_level >= last_temp_level) {
		last_temp_level = temp_level;
	} else {
		if (temp < (temp_current_table[last_temp_level][0] - 2000))
			last_temp_level = temp_level;
		else
			temp_level = last_temp_level;
	}

	charge_current = temp_current_table[temp_level][1];
	hvdcp_enable = temp_current_table[temp_level][2];
	current_limit = temp_current_table[temp_level][3];

	charge_current = min(charge_current, jeita_current);
	jeita_input_limit = min(current_limit, jeita_input_limit);

	if (g_battery_thermal_throttling_flag == 2) {
		hvdcp_enable = 0;
		charge_current = 160000;
		jeita_input_limit = 160000;
	}

	bq25890_charging_curernt_set_external(charge_current);
	bq2589x_charging_hw_inputcurrent_limit_external(jeita_input_limit);
	bq2589x_high_dcp_set(hvdcp_enable);

	return 0;
}

#define BQ_TABLE_LENGTH 12
static int bq2589x_get_ap_temp(void)
{
	int temp;
	int temp_sum = 0;
	int i;
	static int bq2589x_ap_temp_table[BQ_TABLE_LENGTH];
	static int count;

	temp = mtk_thermal_get_temp(MTK_THERMAL_SENSOR_AP);

	if (!g_bq1->temp_init) {
		for (i = 0; i < BQ_TABLE_LENGTH; i++)
			bq2589x_ap_temp_table[i] = 20000;
		g_bq1->temp_init = 1;
	}

	if (count >= BQ_TABLE_LENGTH - 1)
		count = 0;
	else
		count++;

	bq2589x_ap_temp_table[count] = temp;

	for (i = 0; i < BQ_TABLE_LENGTH; i++)
		temp_sum += bq2589x_ap_temp_table[i];

	return temp_sum / BQ_TABLE_LENGTH;
}

extern int mtk_get_iddig_in_staus(void);
static void bq2589x_monitor_workfunc(struct work_struct *work)
{
	struct bq2589x *bq = container_of(work, struct bq2589x, monitor_work.work);
	int AP_temp;
	static int first_init = 1;
	int max_cable;

	bq2589x_reset_watchdog_timer(bq);
	if (g_bq2 != NULL && g_bq2->enabled)
		bq2589x_reset_watchdog_timer(g_bq2);

	if (bq->vbus_type == BQ2589X_VBUS_OTG) {
		if (!mtk_get_iddig_in_staus())
			goto dump;
		else
			return;
	}

	AP_temp = bq2589x_get_ap_temp();

	if (first_init) {
		first_init = 0;
		schedule_delayed_work(&bq->monitor_work, 10 * HZ);
		return;
	}

	max_cable = tusb_check_type_cable();
	if (jeita_input_limit > 150000 && max_cable != CURRENT_MODE_HIGH)
		jeita_input_limit = 150000;

	if (is_max_charge) {
		if (ico_state != ICO_DONE_STATE) {
			schedule_delayed_work(&bq->monitor_work, 10 * HZ);
			return;
		}
		bq2589x_adjust_charge_current(AP_temp);
	} else {
		bq25890_charging_curernt_set_external(jeita_current);
		bq2589x_charging_hw_inputcurrent_limit_external(jeita_input_limit);
	}

dump:
	bq2589x_dump_register(bq);
	if (g_bq2 != NULL)
		bq2589x_dump_register(g_bq2);

	schedule_delayed_work(&bq->monitor_work, 10 * HZ);
}

static int bq2589x_fb_notifier_callback(struct notifier_block *nb,
				    unsigned long event, void *data)
{
	struct fb_event *evdata = data;
	int blank;

	if (event != FB_EVENT_BLANK)
		return 0;

	blank = *(int *)evdata->data;

	mutex_lock(&suspend_lock);
	screen_on = (blank == FB_BLANK_UNBLANK) ? 1 : 0;
	mutex_unlock(&suspend_lock);

	return 0;
}

static void bq2589x_charger1_irq_workfunc(struct work_struct *work)
{
	struct bq2589x *bq = container_of(work, struct bq2589x, irq_work);
	u8 status;
	u8 fault;
	int ret;

	mutex_lock(&bq->lock);

	ret = bq2589x_read_byte(bq, &status, BQ2589X_REG_0B);
	if (ret)
		goto check_bq2;

	ret = bq2589x_read_byte(bq, &fault, BQ2589X_REG_0C);
	if (ret)
		goto check_bq2;

	if (!(status & BQ2589X_VBUS_STAT_MASK) && (bq->status & BQ2589X_STATUS_PLUGIN)) {
		bq->status &= ~BQ2589X_STATUS_PLUGIN;
		schedule_work(&bq->adapter_out_work);
	} else if ((status & BQ2589X_VBUS_STAT_MASK) && !(bq->status & BQ2589X_STATUS_PLUGIN)) {
		bq->status |= BQ2589X_STATUS_PLUGIN;
		schedule_work(&bq->adapter_in_work);
	}

	if ((status & BQ2589X_PG_STAT_MASK) && !(bq->status & BQ2589X_STATUS_PG))
		bq->status |= BQ2589X_STATUS_PG;
	else if (!(status & BQ2589X_PG_STAT_MASK) && (bq->status & BQ2589X_STATUS_PG))
		bq->status &= ~BQ2589X_STATUS_PG;

	if (fault && !(bq->status & BQ2589X_STATUS_FAULT))
		bq->status |= BQ2589X_STATUS_FAULT;
	else if (!fault && (bq->status & BQ2589X_STATUS_FAULT))
		bq->status &= ~BQ2589X_STATUS_FAULT;

	bq->interrupt = true;

check_bq2:
	if (g_bq2 == NULL)
		goto unlock;

	ret = bq2589x_read_byte(g_bq2, &status, BQ2589X_REG_0B);
	if (ret)
		goto unlock;

	ret = bq2589x_read_byte(g_bq2, &fault, BQ2589X_REG_0C);
	if (ret)
		goto unlock;

	if (!(status & BQ2589X_VBUS_STAT_MASK) && (g_bq2->status & BQ2589X_STATUS_PLUGIN))
		g_bq2->status &= ~BQ2589X_STATUS_PLUGIN;
	else if ((status & BQ2589X_VBUS_STAT_MASK) && !(g_bq2->status & BQ2589X_STATUS_PLUGIN))
		g_bq2->status |= BQ2589X_STATUS_PLUGIN;

	if ((status & BQ2589X_PG_STAT_MASK) && !(g_bq2->status & BQ2589X_STATUS_PG))
		g_bq2->status |= BQ2589X_STATUS_PG;
	else if (!(status & BQ2589X_PG_STAT_MASK) && (g_bq2->status & BQ2589X_STATUS_PG))
		g_bq2->status &= ~BQ2589X_STATUS_PG;

	if (fault && !(g_bq2->status & BQ2589X_STATUS_FAULT))
		g_bq2->status |= BQ2589X_STATUS_FAULT;
	else if (!fault && (g_bq2->status & BQ2589X_STATUS_FAULT))
		g_bq2->status &= ~BQ2589X_STATUS_FAULT;

	g_bq2->interrupt = true;

unlock:
	mutex_unlock(&bq->lock);
}

static irqreturn_t bq2589x_charger1_interrupt(int irq, void *data)
{
	struct bq2589x *bq = data;

	schedule_work(&bq->irq_work);
	return IRQ_HANDLED;
}

static int bq2589x_charger1_probe(struct i2c_client *client,
				  const struct i2c_device_id *id)
{
	struct bq2589x *bq;
	int irqn;
	int ret;
	u8 status;

	bq = kzalloc(sizeof(*bq), GFP_KERNEL);
	if (!bq)
		return -ENOMEM;

	bq->dev = &client->dev;
	bq->client = client;
	i2c_set_clientdata(client, bq);

	ret = bq2589x_detect_device(bq);
	if (ret == 0 && bq->part_no == BQ25890) {
		bq->status |= BQ2589X_STATUS_EXIST;
		battery_log(BAT_LOG_CRTI, "[battery]%s: bq25890 detected, rev:%d\n",
				    __func__, bq->revision);
	} else {
		battery_log(BAT_LOG_CRTI, "[battery]%s: no bq25890 found, ret=%d part=%x\n",
				    __func__, ret, bq->part_no);
		kfree(bq);
		return -ENODEV;
	}

	g_bq1 = bq;

	g_bq1->vbus_volt_high_level = 4400;
	g_bq1->vbus_volt_low_level = 5500;
	g_bq1->vbat_min_volt_to_tuneup = 3000;

	if (client->dev.of_node)
		bq2589x_parse_dt(&client->dev, g_bq1);

	ret = bq2589x_init_device(g_bq1);
	if (ret) {
		battery_log(BAT_LOG_CRTI, "[battery]device init failure: %d\n", ret);
		goto err_0;
	}

	bq2589x_read_byte(bq, &status, BQ2589X_REG_13);
	if (status & (BQ2589X_VDPM_STAT_MASK | BQ2589X_IDPM_STAT_MASK))
		bq2589x_force_dpdm(g_bq1);

	bq2589x_disable_otg(bq);
	bq2589x_exit_ship_mode(bq);
	bq2589x_adc_stop(bq);
	bq2589x_exit_hiz_mode(bq);
	bq2589x_dump_register(bq);

	mt_set_gpio_mode((66 | 0x80000000), GPIO_MODE_00);
	mt_set_gpio_dir((66 | 0x80000000), GPIO_DIR_IN);
	mt_set_gpio_pull_enable((66 | 0x80000000), GPIO_PULL_ENABLE);
	mt_set_gpio_pull_select((66 | 0x80000000), GPIO_PULL_UP);

	irqn = gpio_to_irq(66);
	if (irqn < 0) {
		battery_log(BAT_LOG_CRTI, "[battery]%s: gpio_to_irq failed: %d\n", __func__, irqn);
		ret = irqn;
		goto err_0;
	}
	client->irq = irqn;

	mutex_init(&bq->lock);

	INIT_WORK(&bq->irq_work, bq2589x_charger1_irq_workfunc);
	INIT_WORK(&bq->adapter_in_work, bq2589x_adapter_in_workfunc);
	INIT_WORK(&bq->adapter_out_work, bq2589x_adapter_out_workfunc);
	INIT_DELAYED_WORK(&bq->monitor_work, bq2589x_monitor_workfunc);
	INIT_DELAYED_WORK(&bq->ico_work, bq2589x_ico_workfunc);
	INIT_DELAYED_WORK(&bq->volt_tune_work, bq2589x_tune_volt_workfunc);
	INIT_DELAYED_WORK(&bq->check_to_tuneup_work, bq2589x_check_if_tuneup_workfunc);
	INIT_DELAYED_WORK(&bq->charger2_enable_work, bq2589x_charger2_enable_workfunc);

	ret = bq2589x_psy_register(bq);
	if (ret)
		goto err_0;

	ret = sysfs_create_group(&bq->dev->kobj, &bq2589x_attr_group);
	if (ret) {
		battery_log(BAT_LOG_CRTI, "[battery]failed to register sysfs: %d\n", ret);
		goto err_psy;
	}

	ret = request_irq(client->irq, bq2589x_charger1_interrupt,
			  IRQF_TRIGGER_FALLING | IRQF_ONESHOT, "bq2589x_charger1_irq", bq);
	if (ret) {
		battery_log(BAT_LOG_CRTI, "[battery]%s:Request IRQ %d failed: %d\n",
				    __func__, client->irq, ret);
		goto err_sysfs;
	}

	bq->chg_fb_notifier.notifier_call = bq2589x_fb_notifier_callback;
	ret = fb_register_client(&bq->chg_fb_notifier);
	if (ret)
		battery_log(BAT_LOG_CRTI, "[battery]fb_register_client failed: %d\n", ret);

	voltcontrol.TuneVoltwithPEplus = true;
	schedule_work(&bq->irq_work);
	return 0;

err_sysfs:
	sysfs_remove_group(&bq->dev->kobj, &bq2589x_attr_group);
err_psy:
	bq2589x_psy_unregister(bq);
err_0:
	kfree(bq);
	g_bq1 = NULL;
	return ret;
}

static void bq2589x_charger1_shutdown(struct i2c_client *client)
{
	struct bq2589x *bq = i2c_get_clientdata(client);

	battery_log(BAT_LOG_CRTI, "[battery]%s: shutdown\n", __func__);

	disable_irq(client->irq);
	fb_unregister_client(&bq->chg_fb_notifier);
	bq2589x_disable_otg(g_bq1);
	bq2589x_psy_unregister(bq);

	sysfs_remove_group(&bq->dev->kobj, &bq2589x_attr_group);
	cancel_delayed_work(&bq->monitor_work);
	cancel_delayed_work(&bq->ico_work);
	cancel_delayed_work(&bq->charger2_enable_work);

	bq2589x_set_chargecurrent(g_bq1, 512);
	bq2589x_exit_hiz_mode(g_bq1);
	bq2589x_enable_charger(g_bq1);
	bq2589x_set_force_vindpm_enable(g_bq1, 1);
	bq2589x_set_input_volt_limit(g_bq1, 4600);
}

/*
static void bq2589x_charger2_irq_workfunc(struct work_struct *work)
{
	struct bq2589x *bq = container_of(work, struct bq2589x, irq_work);
	u8 status;
	u8 fault;
	int ret;

	ret = bq2589x_read_byte(bq, &status, BQ2589X_REG_0B);
	if (ret)
		return;

	ret = bq2589x_read_byte(bq, &fault, BQ2589X_REG_0C);
	if (ret)
		return;

	if (!(status & BQ2589X_VBUS_STAT_MASK) && (bq->status & BQ2589X_STATUS_PLUGIN))
		bq->status &= ~BQ2589X_STATUS_PLUGIN;
	else if ((status & BQ2589X_VBUS_STAT_MASK) && !(bq->status & BQ2589X_STATUS_PLUGIN))
		bq->status |= BQ2589X_STATUS_PLUGIN;

	if ((status & BQ2589X_PG_STAT_MASK) && !(bq->status & BQ2589X_STATUS_PG))
		bq->status |= BQ2589X_STATUS_PG;
	else if (!(status & BQ2589X_PG_STAT_MASK) && (bq->status & BQ2589X_STATUS_PG))
		bq->status &= ~BQ2589X_STATUS_PG;

	if (fault && !(bq->status & BQ2589X_STATUS_FAULT))
		bq->status |= BQ2589X_STATUS_FAULT;
	else if (!fault && (bq->status & BQ2589X_STATUS_FAULT))
		bq->status &= ~BQ2589X_STATUS_FAULT;

	bq->interrupt = true;
}*/

static int bq2589x_charger2_probe(struct i2c_client *client,
				  const struct i2c_device_id *id)
{
	struct bq2589x *bq;
	int ret;

	bq = kzalloc(sizeof(*bq), GFP_KERNEL);
	if (!bq)
		return -ENOMEM;

	bq->dev = &client->dev;
	bq->client = client;
	i2c_set_clientdata(client, bq);

	ret = bq2589x_detect_device(bq);
	if (ret == 0 && bq->part_no == BQ25892) {
		bq->status |= BQ2589X_STATUS_EXIST;
		battery_log(BAT_LOG_CRTI, "[battery]%s: bq25892 detected, rev:%d\n",
				    __func__, bq->revision);
	} else {
		battery_log(BAT_LOG_CRTI, "[battery]%s: no bq25892 found, ret=%d part=%x\n",
				    __func__, ret, bq->part_no);
		kfree(bq);
		return -ENODEV;
	}

	g_bq2 = bq;

	bq2589x_enter_hiz_mode(bq);
	bq2589x_exit_ship_mode(bq);
	bq2589x_adc_stop(bq);

	ret = bq2589x_init_device(g_bq2);
	if (ret)
		battery_log(BAT_LOG_CRTI, "[battery]%s: init charger2 failed: %d\n", __func__, ret);

//	INIT_WORK(&bq->irq_work, bq2589x_charger2_irq_workfunc);

//	mt_set_gpio_mode((67 | 0x80000000), GPIO_MODE_00);
//	mt_set_gpio_pull_enable((67 | 0x80000000), GPIO_PULL_DISABLE);
//	mt_set_gpio_dir((67 | 0x80000000), GPIO_DIR_OUT);
//	mt_set_gpio_out((67 | 0x80000000), GPIO_OUT_ZERO);

	return 0;
}

static void bq2589x_charger2_shutdown(struct i2c_client *client)
{
	bq2589x_set_chargecurrent(g_bq2, 512);
	bq2589x_enter_hiz_mode(g_bq2);

	battery_log(BAT_LOG_CRTI, "[battery]%s: shutdown\n", __func__);
}

static const struct of_device_id bq2589x_charger1_match_table[] = {
	{ .compatible = "ti,bq2589x-1" },
	{},
};

static const struct i2c_device_id bq2589x_charger1_id[] = {
	{ "bq2589x-1", 0 },
	{},
};
MODULE_DEVICE_TABLE(of, bq2589x_charger1_match_table);

static struct i2c_driver bq2589x_charger1_driver = {
	.driver = {
		.name = "bq2589x-1",
		.of_match_table = bq2589x_charger1_match_table,
	},
	.probe = bq2589x_charger1_probe,
	.shutdown = bq2589x_charger1_shutdown,
	.id_table = bq2589x_charger1_id,
};

static const struct of_device_id bq2589x_charger2_match_table[] = {
	{ .compatible = "ti,bq2589x-2" },
	{},
};

static const struct i2c_device_id bq2589x_charger2_id[] = {
	{ "bq2589x-2", 0 },
	{},
};
MODULE_DEVICE_TABLE(of, bq2589x_charger2_match_table);

static struct i2c_driver bq2589x_charger2_driver = {
	.driver = {
		.name = "bq2589x-2",
		.of_match_table = bq2589x_charger2_match_table,
	},
	.probe = bq2589x_charger2_probe,
	.shutdown = bq2589x_charger2_shutdown,
	.id_table = bq2589x_charger2_id,
};

static struct i2c_board_info __initdata i2c_bq2589x_charger1[] = {
	{ I2C_BOARD_INFO("bq2589x-1", 0x6A) },
};

static struct i2c_board_info __initdata i2c_bq2589x_charger2[] = {
	{ I2C_BOARD_INFO("bq2589x-2", 0x6B) },
};


static int __init bq2589x_charger_init(void)
{
	mt_set_gpio_mode((67 | 0x80000000), GPIO_MODE_00);
	mt_set_gpio_pull_enable((67 | 0x80000000), GPIO_PULL_DISABLE);
	mt_set_gpio_dir((67 | 0x80000000), GPIO_DIR_OUT);
	mt_set_gpio_out((67 | 0x80000000), GPIO_OUT_ZERO);

	i2c_register_board_info(0, i2c_bq2589x_charger2, ARRAY_SIZE(i2c_bq2589x_charger2));
	i2c_register_board_info(0, i2c_bq2589x_charger1, ARRAY_SIZE(i2c_bq2589x_charger1));

	if (i2c_add_driver(&bq2589x_charger2_driver))
		battery_log(BAT_LOG_CRTI, "[battery]%s: charger2 driver register failed\n", __func__);
	else
		battery_log(BAT_LOG_CRTI, "[battery]%s: charger2 driver registered\n", __func__);

	if (i2c_add_driver(&bq2589x_charger1_driver))
		battery_log(BAT_LOG_CRTI, "[battery]%s: charger1 driver register failed\n", __func__);
	else
		battery_log(BAT_LOG_CRTI, "[battery]%s: charger1 driver registered\n", __func__);

	return 0;
}

static void __exit bq2589x_charger_exit(void)
{
	battery_log(BAT_LOG_CRTI, "[battery]%s\n", __func__);
	i2c_del_driver(&bq2589x_charger1_driver);
	i2c_del_driver(&bq2589x_charger2_driver);
}

module_init(bq2589x_charger_init);
module_exit(bq2589x_charger_exit);

MODULE_DESCRIPTION("TI BQ2589x Dual Charger Driver");
MODULE_LICENSE("GPL");
MODULE_AUTHOR("Texas Instruments");