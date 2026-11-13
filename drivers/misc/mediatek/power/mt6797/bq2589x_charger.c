/*
 * BQ2589x battery charging driver
 *
 * Copyright (C) 2013 Texas Instruments
 * Copyright (C) 2014  Meizu Technology Co.Ltd
 *
 * This package is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 as
 * published by the Free Software Foundation.
 */

#include <linux/types.h>
#include <linux/init.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/i2c.h>
#include <linux/slab.h>
#include <linux/delay.h>
#include <linux/wakelock.h>
#include <linux/power_supply.h>
#include <linux/interrupt.h>
#include <linux/fb.h>
#include <linux/notifier.h>
#ifdef CONFIG_OF
#include <linux/of.h>
#include <linux/of_irq.h>
#include <linux/of_address.h>
#include <linux/of_device.h>
#endif
#include <mach/mt_charging.h>
#include <mt-plat/charging.h>
#include <mt-plat/battery_common.h>
#include <mt-plat/mtk_thermal_typedefs.h>
#include <mt-plat/mt_boot_common.h>
#include <linux/power/bq2589x_reg.h>
#include <linux/hw_reset.h>

#define BQ2589x_REG_NUM	21
#define BQ25892_I2C0	0
#define BQ25892_I2C5	1
#define BQ2589X_VOLTAGE_7V_SUPPORT	7000

static DEFINE_MUTEX(i2c_mutex);
static DEFINE_MUTEX(i2c_update_mutex);
kal_bool chargin_hw_init_done = false;
static struct bq2589x *g_bq;
static struct bq2589x *g_bq_sed;
wait_queue_head_t vbus_wq;
int vbus_change_event = KAL_FALSE;

int bq2589x_get_boot_mode(void)
{
	return get_boot_mode();
}

static int bq2589x_read_byte(u8 *data, u8 reg)
{
	int ret;

	mutex_lock(&i2c_mutex);
	ret = i2c_smbus_read_byte_data(g_bq->client, reg);
	if (ret < 0) {
		dev_err(g_bq->dev, "failed to read 0x%.2x\n", reg);
		mutex_unlock(&i2c_mutex);
		return ret;
	}

	*data = (u8)ret;
	mutex_unlock(&i2c_mutex);

	return 0;
}

static int bq2589x_write_byte(u8 reg, u8 data)
{
	int ret;

	mutex_lock(&i2c_mutex);
	ret = i2c_smbus_write_byte_data(g_bq->client, reg, data);
	if (ret < 0) {
		dev_err(g_bq->dev, "failed to write 0x%.2x\n", reg);
		mutex_unlock(&i2c_mutex);
		return ret;
	}

	mutex_unlock(&i2c_mutex);
	return ret;
}

int bq2589x_update_bits(u8 reg, u8 mask, u8 data)
{
	int ret;
	u8 tmp;

	mutex_lock(&i2c_update_mutex);
	ret = bq2589x_read_byte(&tmp, reg);
	if (ret) {
		mutex_unlock(&i2c_update_mutex);
		return ret;
	}

	tmp &= ~mask;
	tmp |= data & mask;

	ret = bq2589x_write_byte(reg, tmp);

	mutex_unlock(&i2c_update_mutex);
	return ret;
}

int bq2589x_sed_read_byte(u8 *data, u8 reg)
{
	int ret;

	mutex_lock(&i2c_mutex);
	ret = i2c_smbus_read_byte_data(g_bq_sed->client, reg);
	if (ret < 0) {
		dev_err(g_bq_sed->dev, "failed to read 0x%.2x\n", reg);
		mutex_unlock(&i2c_mutex);
		return ret;
	}

	*data = (u8)ret;

	mutex_unlock(&i2c_mutex);
	return 0;
}

int bq2589x_sed_write_byte(u8 reg, u8 data)
{
	int ret;

	mutex_lock(&i2c_mutex);
	ret = i2c_smbus_write_byte_data(g_bq_sed->client, reg, data);
	if (ret < 0) {
		dev_err(g_bq_sed->dev, "failed to write 0x%.2x\n", reg);
		mutex_unlock(&i2c_mutex);
		return ret;
	}

	mutex_unlock(&i2c_mutex);
	return ret;
}

int bq2589x_sed_update_bits(u8 reg, u8 mask, u8 data)
{
	int ret;
	u8 tmp;

	mutex_lock(&i2c_update_mutex);
	ret = bq2589x_sed_read_byte(&tmp, reg);
	if (ret) {
		mutex_unlock(&i2c_update_mutex);
		return ret;
	}

	tmp &= ~mask;
	tmp |= data & mask;

	ret = bq2589x_sed_write_byte(reg, tmp);

	mutex_unlock(&i2c_update_mutex);
	return ret;
}

void bq2589x_charge_hiz_set_main(int enable)
{
	bq2589x_update_bits(BQ2589X_REG_00, BQ2589X_ENHIZ_MASK,
			    enable << BQ2589X_ENHIZ_SHIFT);
}

void bq2589x_charge_hiz_set_sedcond(int enable)
{
	bq2589x_sed_update_bits(BQ2589X_REG_00, BQ2589X_ENHIZ_MASK,
				enable << BQ2589X_ENHIZ_SHIFT);
}

void bq2589x_en_ilim_pin(int enable)
{
	bq2589x_update_bits(BQ2589X_REG_00, BQ2589X_ENILIM_MASK,
			    enable << BQ2589X_ENILIM_SHIFT);

	bq2589x_sed_update_bits(BQ2589X_REG_00, BQ2589X_ENILIM_MASK,
				enable << BQ2589X_ENILIM_SHIFT);
}

void bq2589x_input_current_limit_second(int curr)
{
	u8 val;

	val = (curr / 100 - BQ2589X_IINLIM_BASE) / BQ2589X_IINLIM_LSB;
	bq2589x_sed_update_bits(BQ2589X_REG_00, BQ2589X_IINLIM_MASK,
				val << BQ2589X_IINLIM_SHIFT);
}

void bq2589x_input_current_limit_main(int curr)
{
	u8 val;

	val = (curr / 100 - BQ2589X_IINLIM_BASE) / BQ2589X_IINLIM_LSB;
	bq2589x_update_bits(BQ2589X_REG_00, BQ2589X_IINLIM_MASK,
			    val << BQ2589X_IINLIM_SHIFT);
}

void bq2589x_input_current_limit(int curr)
{
	bq2589x_input_current_limit_main(curr);
	bq2589x_input_current_limit_second(curr);
}

int bq2589x_adc_read_charger_volt(void)
{
	u8 val;
	int volt;
	int ret;

	ret = bq2589x_read_byte(&val, BQ2589X_REG_11);
	if (ret < 0) {
		dev_err(g_bq->dev, "read vbus voltage failed :%d\n", ret);
		return ret;
	}

	volt = BQ2589X_VBUSV_BASE +
	       ((val & BQ2589X_VBUSV_MASK) >> BQ2589X_VBUSV_SHIFT) * BQ2589X_VBUSV_LSB;
	return volt;
}

int bq2589x_adc_start(bool oneshot)
{
	int ret;
	u8 val1;

	ret = bq2589x_read_byte(&val1, BQ2589X_REG_02);
	if (ret < 0) {
		dev_err(g_bq_sed->dev, "%s failed to read register 0x02:%d\n",
			__func__, ret);
		return ret;
	}

	if (oneshot) {
		ret = bq2589x_update_bits(BQ2589X_REG_02, BQ2589X_CONV_START_MASK,
					  BQ2589X_CONV_START << BQ2589X_CONV_START_SHIFT);
		ret = bq2589x_update_bits(BQ2589X_REG_02, BQ2589X_CONV_START_MASK,
					  BQ2589X_CONV_START << BQ2589X_CONV_START_SHIFT);
		ret = bq2589x_sed_update_bits(BQ2589X_REG_02, BQ2589X_CONV_START_MASK,
					      BQ2589X_CONV_START << BQ2589X_CONV_START_SHIFT);
		ret = bq2589x_sed_update_bits(BQ2589X_REG_02, BQ2589X_CONV_START_MASK,
					      BQ2589X_CONV_START << BQ2589X_CONV_START_SHIFT);
	} else {
		ret = bq2589x_update_bits(BQ2589X_REG_02, BQ2589X_CONV_RATE_MASK,
					  BQ2589X_ADC_CONTINUE_ENABLE << BQ2589X_CONV_RATE_SHIFT);
		ret = bq2589x_sed_update_bits(BQ2589X_REG_02, BQ2589X_CONV_RATE_MASK,
					      BQ2589X_ADC_CONTINUE_ENABLE << BQ2589X_CONV_RATE_SHIFT);
	}

	return ret;
}

int bq2589x_adc_stop(void)
{
	int ret;

	ret = bq2589x_update_bits(BQ2589X_REG_02, BQ2589X_CONV_RATE_MASK,
				  BQ2589X_ADC_CONTINUE_DISABLE << BQ2589X_CONV_RATE_SHIFT);

	ret = bq2589x_sed_update_bits(BQ2589X_REG_02, BQ2589X_CONV_RATE_MASK,
				      BQ2589X_ADC_CONTINUE_DISABLE << BQ2589X_CONV_RATE_SHIFT);
	return ret;
}

void bq2589x_charge_ico_enable(int enable)
{
	u8 val;

	if (enable)
		val = BQ2589X_ICO_ENABLE << BQ2589X_ICOEN_SHIFT;
	else
		val = BQ2589X_ICO_DISABLE << BQ2589X_ICOEN_SHIFT;

	bq2589x_update_bits(BQ2589X_REG_02, BQ2589X_ICOEN_MASK, val);
}

void bq2589x_i2c_watchdog_reset(void)
{
	u8 val = BQ2589X_WDT_RESET << BQ2589X_WDT_RESET_SHIFT;

	bq2589x_update_bits(BQ2589X_REG_03, BQ2589X_WDT_RESET_MASK, val);
	bq2589x_sed_update_bits(BQ2589X_REG_03, BQ2589X_WDT_RESET_MASK, val);
}

void bq2589x_set_sys_min(int sysv_min)
{
	bq2589x_update_bits(BQ2589X_REG_03, BQ2589X_SYS_MINV_MASK,
			    sysv_min << BQ2589X_SYS_MINV_SHIFT);
}

void bq2589x_fast_charge_limit_second(int curr)
{
	u8 ichg;

	ichg = (curr / 100 - BQ2589X_ICHG_BASE) / BQ2589X_ICHG_LSB;
	bq2589x_sed_update_bits(BQ2589X_REG_04, BQ2589X_ICHG_MASK,
				ichg << BQ2589X_ICHG_SHIFT);
}

void bq2589x_fast_charge_limit_main(int curr)
{
	u8 ichg;

	ichg = (curr / 100 - BQ2589X_ICHG_BASE) / BQ2589X_ICHG_LSB;
	bq2589x_update_bits(BQ2589X_REG_04, BQ2589X_ICHG_MASK,
			    ichg << BQ2589X_ICHG_SHIFT);
}

void bq2589x_fast_charge_limit(int curr)
{
	bq2589x_fast_charge_limit_second(curr);
	bq2589x_fast_charge_limit_main(curr);
}

void bq2589x_iprechg_current_limit(int curr)
{
	bq2589x_update_bits(BQ2589X_REG_05, BQ2589X_IPRECHG_MASK,
			    curr << BQ2589X_IPRECHG_SHIFT);

	bq2589x_sed_update_bits(BQ2589X_REG_05, BQ2589X_IPRECHG_MASK,
				curr << BQ2589X_IPRECHG_SHIFT);
}

void bq2589x_charge_iterm_set_main(int curr)
{
	bq2589x_update_bits(BQ2589X_REG_05, BQ2589X_ITERM_MASK,
			    curr << BQ2589X_ITERM_SHIFT);
}

void bq2589x_charge_iterm_set_sedcond(int curr)
{
	bq2589x_sed_update_bits(BQ2589X_REG_05, BQ2589X_ITERM_MASK,
				curr << BQ2589X_ITERM_SHIFT);
}

void bq2589x_charge_voltage_limit(int volt)
{
	bq2589x_update_bits(BQ2589X_REG_06, BQ2589X_VREG_MASK,
			    volt << BQ2589X_VREG_SHIFT);

	bq2589x_sed_update_bits(BQ2589X_REG_06, BQ2589X_VREG_MASK,
				volt << BQ2589X_VREG_SHIFT);
}

void bq2589x_charge_batlowv_set(int low_volt)
{
	bq2589x_update_bits(BQ2589X_REG_06, BQ2589X_BATLOWV_MASK,
			    low_volt << BQ2589X_BATLOWV_SHIFT);

	bq2589x_sed_update_bits(BQ2589X_REG_06, BQ2589X_BATLOWV_MASK,
				low_volt << BQ2589X_BATLOWV_SHIFT);
}

void bq2589x_recharge_threshold_set(int offset)
{
	bq2589x_update_bits(BQ2589X_REG_06, BQ2589X_VRECHG_MASK,
			    offset << BQ2589X_VRECHG_SHIFT);

	bq2589x_sed_update_bits(BQ2589X_REG_06, BQ2589X_VRECHG_MASK,
				offset << BQ2589X_VRECHG_SHIFT);
}

void bq2589x_charge_timer_set(int timer)
{
	bq2589x_update_bits(BQ2589X_REG_07, BQ2589X_CHG_TIMER_MASK,
			    timer << BQ2589X_CHG_TIMER_SHIFT);

	bq2589x_sed_update_bits(BQ2589X_REG_07, BQ2589X_CHG_TIMER_MASK,
				timer << BQ2589X_CHG_TIMER_SHIFT);
}

void bq2589x_i2c_watchdog_timer_set(int timer)
{
	bq2589x_update_bits(BQ2589X_REG_07, BQ2589X_WDT_MASK,
			    timer << BQ2589X_WDT_SHIFT);

	bq2589x_sed_update_bits(BQ2589X_REG_07, BQ2589X_WDT_MASK,
				timer << BQ2589X_WDT_SHIFT);
}

void bq2589x_set_ir_comp_resistance(int val)
{
	bq2589x_sed_update_bits(BQ2589X_REG_08, BQ2589X_BAT_COMP_MASK,
				val << BQ2589X_BAT_COMP_SHIFT);

	bq2589x_update_bits(BQ2589X_REG_08, BQ2589X_BAT_COMP_MASK,
			    val << BQ2589X_BAT_COMP_SHIFT);
}

void bq2589x_set_ir_comp_voltage_clamp(int val)
{
	bq2589x_sed_update_bits(BQ2589X_REG_08, BQ2589X_VCLAMP_MASK,
				val << BQ2589X_VCLAMP_SHIFT);

	bq2589x_update_bits(BQ2589X_REG_08, BQ2589X_VCLAMP_MASK,
			    val << BQ2589X_VCLAMP_SHIFT);
}

void bq2589x_charge_enter_ship_mode(void)
{
	u8 val = BQ2589X_BATFET_OFF << BQ2589X_BATFET_DIS_SHIFT;
	u8 val1 = BQ2589X_BATFET_DLY << BQ2589X_BATFET_DLY_SHIFT;

	bq2589x_sed_update_bits(BQ2589X_REG_09, BQ2589X_BATFET_DLY_MASK, val1);
	bq2589x_update_bits(BQ2589X_REG_09, BQ2589X_BATFET_DLY_MASK, val1);

	bq2589x_sed_update_bits(BQ2589X_REG_09, BQ2589X_BATFET_DIS_MASK, val);
	bq2589x_update_bits(BQ2589X_REG_09, BQ2589X_BATFET_DIS_MASK, val);
}

void bq2589x_charge_force_ico_set(void)
{
	bq2589x_update_bits(BQ2589X_REG_09, BQ2589X_FORCE_ICO_MASK,
			    1 << BQ2589X_FORCE_ICO_SHIFT);
}

void bq2589x_pumpx_enable(int enable)
{
	u8 val;

	if (enable)
		val = 1 << BQ2589X_EN_PUMPX_SHIFT;
	else
		val = 0 << BQ2589X_EN_PUMPX_SHIFT;

	bq2589x_update_bits(BQ2589X_REG_04, BQ2589X_EN_PUMPX_MASK, val);
}

void bq2589x_pumpx_up(void)
{
	bq2589x_update_bits(BQ2589X_REG_09, BQ2589X_PUMPX_UP_MASK,
			    1 << BQ2589X_PUMPX_UP_SHIFT);
}

int bq2589x_pumpx_up_done(void)
{
	u8 val = 0;
	int ret;

	ret = bq2589x_read_byte(&val, BQ2589X_REG_09);
	if (ret < 0)
		return 0;

	if (val & BQ2589X_PUMPX_UP_MASK)
		return 1;
	else
		return 0;
}

void bq2589x_pumpx_down(void)
{
	bq2589x_update_bits(BQ2589X_REG_09, BQ2589X_PUMPX_DN_MASK,
			    1 << BQ2589X_PUMPX_DN_SHIFT);
}

int bq2589x_pumpx_down_done(void)
{
	u8 val = 0;
	int ret;

	ret = bq2589x_read_byte(&val, BQ2589X_REG_09);
	if (ret < 0)
		return 0;

	if (val & BQ2589X_PUMPX_DN_MASK)
		return 1;
	else
		return 0;
}

void bq2589x_boost_mode_voltage_set(int volt)
{
	u8 val;

	if (volt < BQ2589X_BOOSTV_BASE)
		volt = BQ2589X_BOOSTV_BASE;
	if (volt > BQ2589X_BOOSTV_BASE +
	    (BQ2589X_BOOSTV_MASK >> BQ2589X_BOOSTV_SHIFT) * BQ2589X_BOOSTV_LSB)
		volt = BQ2589X_BOOSTV_BASE +
		       (BQ2589X_BOOSTV_MASK >> BQ2589X_BOOSTV_SHIFT) * BQ2589X_BOOSTV_LSB;

	val = ((volt - BQ2589X_BOOSTV_BASE) / BQ2589X_BOOSTV_LSB) << BQ2589X_BOOSTV_SHIFT;
	bq2589x_update_bits(BQ2589X_REG_0A, BQ2589X_BOOSTV_MASK, val);
}

void bq2589x_boost_mode_current_limit(int curr)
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

	bq2589x_update_bits(BQ2589X_REG_0A, BQ2589X_BOOST_LIM_MASK,
			    temp << BQ2589X_BOOST_LIM_SHIFT);
}

void bq2589x_force_vindpm(int enable)
{
	bq2589x_update_bits(BQ2589X_REG_0D, BQ2589X_FORCE_VINDPM_MASK,
			    enable << BQ2589X_FORCE_VINDPM_SHIFT);
}

void bq2589x_vindpm_threshold_set(int volt)
{
	bq2589x_update_bits(BQ2589X_REG_0D, BQ2589X_VINDPM_MASK,
			    volt << BQ2589X_VINDPM_SHIFT);
	bq2589x_sed_update_bits(BQ2589X_REG_0D, BQ2589X_VINDPM_MASK,
				volt << BQ2589X_VINDPM_SHIFT);
}

void bq2589x_get_vindpm_status(int *data)
{
	int ret;
	u8 val = 0;

	ret = bq2589x_read_byte(&val, BQ2589X_REG_13);
	if (ret < 0) {
		*data = 0;
		return;
	}

	*data = (val & BQ2589X_VDPM_STAT_MASK) >> BQ2589X_VDPM_STAT_SHIFT;
}

void bq2589x_get_iindpm_status(int *data)
{
	int ret;
	u8 val = 0;

	ret = bq2589x_read_byte(&val, BQ2589X_REG_13);
	if (ret < 0) {
		*data = 0;
		return;
	}
	*data = (val & BQ2589X_IDPM_STAT_MASK) >> BQ2589X_IDPM_STAT_SHIFT;
}

int bq2589x_get_idpm_limit(void)
{
	int ret;
	u8 val = 0;
	int idpm_limit;

	ret = bq2589x_read_byte(&val, BQ2589X_REG_13);
	if (ret < 0)
		return 0;

	idpm_limit = ((val & BQ2589X_IDPM_LIM_MASK) >> BQ2589X_IDPM_LIM_SHIFT) *
		     BQ2589X_IDPM_LIM_LSB + BQ2589X_IDPM_LIM_BASE;
	return idpm_limit;
}

int bq2589x_get_ico_status(void)
{
	int ret;
	u8 val = 0;
	int ico_status;

	ret = bq2589x_read_byte(&val, BQ2589X_REG_14);
	if (ret < 0)
		return 0;

	ico_status = (val & BQ2589X_ICO_OPTIMIZED_MASK) >> BQ2589X_ICO_OPTIMIZED_SHIFT;
	return ico_status;
}

void bq2589x_charge_reg_reset(void)
{
	int ret;
	u8 val = BQ2589X_RESET << BQ2589X_RESET_SHIFT;

	ret = bq2589x_update_bits(BQ2589X_REG_14, BQ2589X_RESET_MASK, val);
	if (ret < 0)
		return;

	ret = bq2589x_sed_update_bits(BQ2589X_REG_14, BQ2589X_RESET_MASK, val);
	if (ret < 0)
		return;

	mdelay(100);
}

void bq2589x_charge_dump_register(void)
{
	int i;
	u8 regval;

	for (i = 0; i < BQ2589x_REG_NUM; i++) {
		if (bq2589x_read_byte(&regval, i) == 0)
			printk("[bq2589x_dump_register_main] Reg[0x%X]=0x%X\n",
			       i, regval);
	}

	for (i = 0; i < BQ2589x_REG_NUM; i++) {
		if (bq2589x_sed_read_byte(&regval, i) == 0)
			printk("[bq2589x_dump_register_sed] Reg[0x%X]=0x%X\n",
			       i, regval);
	}
}

void bq2589x_charge_enable_main(int enable)
{
	u8 val = enable << BQ2589X_CHG_CONFIG_SHIFT;

	if (enable) {
		bq2589x_en_ilim_pin(0);
		bq2589x_update_bits(BQ2589X_REG_03, BQ2589X_CHG_CONFIG_MASK, val);
		bq2589x_charge_hiz_set_main(0);
	} else {
		bq2589x_update_bits(BQ2589X_REG_03, BQ2589X_CHG_CONFIG_MASK, val);
	}
}

void bq2589x_charge_enable_sedcond(int enable)
{
	u8 val = enable << BQ2589X_CHG_CONFIG_SHIFT;

	if (enable) {
		bq2589x_charge_hiz_set_sedcond(0);
		bq2589x_sed_update_bits(BQ2589X_REG_03, BQ2589X_CHG_CONFIG_MASK, val);
	} else {
		bq2589x_sed_update_bits(BQ2589X_REG_03, BQ2589X_CHG_CONFIG_MASK, val);
		bq2589x_charge_hiz_set_sedcond(1);
	}
}

void bq2589x_charge_enable(int enable)
{
	bq2589x_charge_enable_sedcond(enable);
	bq2589x_charge_enable_main(enable);
}

int bq2589x_enable_otg(void)
{
	u8 val = BQ2589X_OTG_ENABLE << BQ2589X_OTG_CONFIG_SHIFT;

	return bq2589x_update_bits(BQ2589X_REG_03, BQ2589X_OTG_CONFIG_MASK, val);
}

int bq2589x_disable_otg(void)
{
	u8 val = BQ2589X_OTG_DISABLE << BQ2589X_OTG_CONFIG_SHIFT;

	return bq2589x_update_bits(BQ2589X_REG_03, BQ2589X_OTG_CONFIG_MASK, val);
}

void bq2589x_boost_mode_enable(int enable)
{
	int ret;

	if (enable) {
		bq2589x_charge_hiz_set_main(!enable);
		msleep(10);
		bq2589x_boost_mode_current_limit(2400);
		ret = bq2589x_enable_otg();
		if (ret < 0) {
			dev_err(g_bq->dev, "%s:Failed to enable otg-%d\n",
				__func__, ret);
			return;
		}
		bq2589x_charge_dump_register();
	} else {
		bq2589x_charge_dump_register();
		ret = bq2589x_disable_otg();
		if (ret < 0)
			dev_err(g_bq->dev, "%s:Failed to disable otg-%d\n",
				__func__, ret);
	}
}

int bq2589x_get_charging_status(void)
{
	u8 valb = 0;
	int chr_stat;

	if (bq2589x_read_byte(&valb, BQ2589X_REG_0B) < 0)
		return 0;

	chr_stat = (valb & BQ2589X_CHRG_STAT_MASK) >> BQ2589X_CHRG_STAT_SHIFT;
	return chr_stat;
}

int bq2589x_get_vbus_status(void)
{
	u8 valb = 0;
	int vbus_stat;

	if (bq2589x_read_byte(&valb, BQ2589X_REG_0B) < 0)
		return 0;

	vbus_stat = (valb & BQ2589X_VBUS_STAT_MASK) >> BQ2589X_VBUS_STAT_SHIFT;
	return vbus_stat;
}

int bq2589x_get_pg_status(void)
{
	u8 valb = 0;
	int pg_stat;

	if (bq2589x_read_byte(&valb, BQ2589X_REG_0B) < 0)
		return 0;

	pg_stat = (valb & BQ2589X_PG_STAT_MASK) >> BQ2589X_PG_STAT_SHIFT;
	return pg_stat;
}

void bq2589x_charge_init(void)
{
	bq2589x_force_vindpm(1);
	bq2589x_vindpm_threshold_set(0x11);
	bq2589x_charge_iterm_set_main(0x02);
	bq2589x_charge_iterm_set_sedcond(0x05);
	bq2589x_charge_voltage_limit(0x20);
	bq2589x_charge_timer_set(0x01);
	bq2589x_set_ir_comp_resistance(0x02);
	bq2589x_set_ir_comp_voltage_clamp(0x04);
	bq2589x_i2c_watchdog_timer_set(0x2);
	bq2589x_recharge_threshold_set(1);
}

static void set_chr_current(kal_uint32 chr_cur_val)
{
	bq2589x_charge_enable_sedcond(0);
	bq2589x_charge_enable_main(1);

	bq2589x_input_current_limit_main(chr_cur_val);
}

void charge_set_current_pattern(int increase)
{
	kal_uint32 set_ta_on_current_reg_value = CHARGE_CURRENT_900_00_MA;
	kal_uint32 set_ta_off_current_reg_value = CHARGE_CURRENT_100_00_MA;

	if (increase == KAL_TRUE) {
		printk("increase start (%d), on %d\n",
		       set_ta_off_current_reg_value, set_ta_on_current_reg_value);

		set_chr_current(set_ta_off_current_reg_value);
		msleep(100);

		set_chr_current(set_ta_on_current_reg_value);
		msleep(100);
		set_chr_current(set_ta_off_current_reg_value);
		msleep(100);

		set_chr_current(set_ta_on_current_reg_value);
		msleep(100);
		set_chr_current(set_ta_off_current_reg_value);
		msleep(100);

		set_chr_current(set_ta_on_current_reg_value);
		msleep(300);
		set_chr_current(set_ta_off_current_reg_value);
		msleep(100);

		set_chr_current(set_ta_on_current_reg_value);
		msleep(300);
		set_chr_current(set_ta_off_current_reg_value);
		msleep(100);

		set_chr_current(set_ta_on_current_reg_value);
		msleep(300);
		set_chr_current(set_ta_off_current_reg_value);
		msleep(100);

		set_chr_current(set_ta_on_current_reg_value);
		msleep(500);

		printk("mtk_ta_increase() end \n");
	} else {
		printk("mtk_ta_decrease() start\n");

		set_chr_current(set_ta_off_current_reg_value);
		msleep(100);

		set_chr_current(set_ta_on_current_reg_value);
		msleep(300);
		set_chr_current(set_ta_off_current_reg_value);
		msleep(100);

		set_chr_current(set_ta_on_current_reg_value);
		msleep(300);
		set_chr_current(set_ta_off_current_reg_value);
		msleep(100);

		set_chr_current(set_ta_on_current_reg_value);
		msleep(300);
		set_chr_current(set_ta_off_current_reg_value);
		msleep(100);

		set_chr_current(set_ta_on_current_reg_value);
		msleep(100);
		set_chr_current(set_ta_off_current_reg_value);
		msleep(100);

		set_chr_current(set_ta_on_current_reg_value);
		msleep(100);
		set_chr_current(set_ta_off_current_reg_value);
		msleep(100);

		set_chr_current(set_ta_on_current_reg_value);
		msleep(500);

		set_chr_current(set_ta_off_current_reg_value);
		msleep(50);

		printk("mtk_ta_decrease() end \n");
	}
}

void mtk_ta_reset_vchr(void)
{
	CHR_CURRENT_ENUM chr_current = CHARGE_CURRENT_70_00_MA;

	bq2589x_charge_enable_sedcond(0);
	bq2589x_input_current_limit_main(chr_current);
	msleep(250);

	printk("%s:reset Vchr to 5V , is_screen_on %d\n",
	       __func__, BMT_status.is_screen_on);
}

static ssize_t bq2589x_show_registers(struct device *dev,
				      struct device_attribute *attr, char *buf)
{
	u8 addr;
	u8 val;
	int count = 0;

	for (addr = 0x0; addr <= 0x14; addr++) {
		if (bq2589x_read_byte(&val, addr) == 0)
			count += sprintf(buf + count, "[Main:0x%x] = (0x%0x)\n",
					 0x00 + addr, val);
	}
	for (addr = 0x0; addr <= 0x14; addr++) {
		if (bq2589x_sed_read_byte(&val, addr) == 0)
			count += sprintf(buf + count, "[Sedcond:0x%x] = (0x%0x)\n",
					 0x00 + addr, val);
	}

	return count;
}
static DEVICE_ATTR(regs_dump, 0644, bq2589x_show_registers, NULL);

static struct attribute *bq2589x_attributes[] = {
	&dev_attr_regs_dump.attr,
	NULL,
};

static const struct attribute_group bq2589x_attr_group = {
	.attrs = bq2589x_attributes,
};

static void bq2589x_chg0_irq_workfunc(struct work_struct *work)
{
	u8 valb = 0;
	u8 valc = 0;
	int vbus_stat = 0;

	wake_lock_timeout(&g_bq->charger_wake_lock, 1 * HZ);

	bq2589x_read_byte(&valb, BQ2589X_REG_0B);
	bq2589x_read_byte(&valc, BQ2589X_REG_0C);

	vbus_stat = bq2589x_get_vbus_status();
	printk("%s:valb 0x%02x, valc 0x%02x\n", __func__, valb, valc);
	if (valb == 0x02) {
		vbus_change_event = KAL_TRUE;
		wake_up(&vbus_wq);
	} else if (vbus_stat != 0 && vbus_stat != CHARGER_OTG_MODE) {
		vbus_change_event = KAL_FALSE;
	}
}

static irqreturn_t chg_eint_handler(int irq, void *data)
{
	schedule_delayed_work(&g_bq->irq0_dwork, HZ / 5);
	return IRQ_HANDLED;
}

static void bq2589x_irq_init(void)
{
	struct device_node *node = NULL;
	int chg_irq;
	int ret;

	node = of_find_compatible_node(NULL, NULL, "mediatek,chr_stat");

	if (node) {
		chg_irq = irq_of_parse_and_map(node, 0);
		ret = request_threaded_irq(chg_irq, NULL, chg_eint_handler,
					   IRQF_TRIGGER_FALLING | IRQF_ONESHOT,
					   "chr_stat", g_bq);
		if (ret)
			pr_err("charger: failed to request irq %d, ret=%d\n",
			       chg_irq, ret);
	} else {
		printk("charger request_irq can not find chr_stat eint device node\n");
	}
}

int fb_event_notify(struct notifier_block *this, unsigned long code,
		    void *data)
{
	struct fb_event *evdata = data;
	unsigned int blank;

	if (code != FB_EVENT_BLANK)
		return 0;

	blank = *(int *)(evdata->data);

	switch (blank) {
	case FB_BLANK_POWERDOWN:
		wake_lock_timeout(&g_bq->fb_wake_lock, 2 * HZ);
		BMT_status.is_screen_on = KAL_FALSE;
		wake_up_bat();
		break;

	case FB_BLANK_UNBLANK:
		BMT_status.is_screen_on = KAL_TRUE;
		wake_up_bat();
		break;
	}

	return NOTIFY_OK;
}

static int bq2589x_charger_probe(struct i2c_client *client,
				 const struct i2c_device_id *id)
{
	struct bq2589x *bq;
	int ret;
	int chip_id;

	bq = kzalloc(sizeof(struct bq2589x), GFP_KERNEL);
	if (!bq) {
		dev_err(&client->dev, "%s:out of memory\n", __func__);
		return -ENOMEM;
	}
	chip_id = id->driver_data;

	if (chip_id == BQ25892_I2C0) {
		bq->dev = &client->dev;
		bq->client = client;
		i2c_set_clientdata(client, bq);
		g_bq = bq;

		ret = sysfs_create_group(&bq->dev->kobj, &bq2589x_attr_group);
		if (ret)
			dev_err(bq->dev, "failed to register sysfs. err: %d\n", ret);

		wake_lock_init(&g_bq->charger_wake_lock, WAKE_LOCK_SUSPEND, "charger wakelock");
		wake_lock_init(&g_bq->fb_wake_lock, WAKE_LOCK_SUSPEND, "fb wakelock");
#if defined(CONFIG_MTK_PUMP_EXPRESS_SUPPORT) || defined(CONFIG_MTK_PUMP_EXPRESS_PLUS_SUPPORT)
		wake_lock_init(&TA_charger_suspend_lock, WAKE_LOCK_SUSPEND,
			       "TA charger suspend wakelock");
#endif
		init_waitqueue_head(&vbus_wq);
		INIT_DELAYED_WORK(&bq->irq0_dwork, bq2589x_chg0_irq_workfunc);
		bq2589x_irq_init();
		wake_up(&vbus_wq);

		bq->chg_fb_notifier.notifier_call = fb_event_notify;
		ret = fb_register_client(&bq->chg_fb_notifier);
		if (ret)
			pr_err("register chg_fb_notifier failed! ret(%d)\n", ret);
		else
			pr_info("register chg_fb_notifier OK!\n");

//		register_hw_reset_notifier(&charge_rst_notifier);
	} else if (chip_id == BQ25892_I2C5) {
		bq->dev = &client->dev;
		bq->client = client;
		i2c_set_clientdata(client, bq);
		g_bq_sed = bq;
	}
//	chg_hw_init_done = KAL_TRUE;
	chargin_hw_init_done = true;

	printk("[%s]chip_id %d,client addr 0x%02x\n", __func__, chip_id, client->addr);
	return 0;
}

static int bq2589x_charger_remove(struct i2c_client *client)
{
	struct bq2589x *bq = i2c_get_clientdata(client);

	sysfs_remove_group(&bq->dev->kobj, &bq2589x_attr_group);
//	unregister_hw_reset_notifier(&charge_rst_notifier);

	kfree(bq);
	g_bq_sed = NULL;
	g_bq = NULL;

	return 0;
}

static void bq2589x_shutdown(struct i2c_client *client)
{
	mtk_ta_reset_vchr();
	bq2589x_charge_reg_reset();
}

static const struct of_device_id bq2589x_of_match[] = {
	{ .compatible = "ti,bq2589x-1", .data = (void *)BQ25892_I2C0 },
	{ .compatible = "ti,bq2589x-2", .data = (void *)BQ25892_I2C5 },
	{},
};

static const struct i2c_device_id bq2589x_id[] = {
	{ "bq2589x-1", BQ25892_I2C0 },
	{ "bq2589x-2", BQ25892_I2C5 },
	{},
};
MODULE_DEVICE_TABLE(i2c, bq2589x_id);

static struct i2c_driver bq2589x_charger = {
	.probe = bq2589x_charger_probe,
	.remove = bq2589x_charger_remove,
	.shutdown = bq2589x_shutdown,
	.id_table = bq2589x_id,
	.driver = {
		.name = "bq2589x",
		.of_match_table = bq2589x_of_match,
	},
};

static int __init bq2589x_init(void)
{
	if (i2c_add_driver(&bq2589x_charger) != 0)
		printk("[bq2589x_init] failed to register bq2589x i2c driver.\n");
	else
		printk("[bq2589x_init] Success to register bq2589x i2c driver.\n");

	return 0;
}

static void __exit bq2589x_exit(void)
{
	fb_unregister_client(&g_bq->chg_fb_notifier);
	i2c_del_driver(&bq2589x_charger);
}

module_init(bq2589x_init);
module_exit(bq2589x_exit);

MODULE_DESCRIPTION("TI BQ2589x Charger Driver");
MODULE_LICENSE("GPL");
MODULE_AUTHOR("Texas Instruments, Meizu");