#include <mt-plat/charging.h>
#include <mt-plat/upmu_common.h>
#include <linux/delay.h>
#include <linux/reboot.h>
#include <mt-plat/mt_boot.h>
#include <mt-plat/battery_meter.h>
#include <mach/mt_battery_meter.h>
#include <mach/mt_charging.h>
#include <mach/mt_pmic.h>
#include <mach/mt_sleep.h>
#include <mt-plat/mt_gpio.h>
#include <linux/gpio.h>

 // ============================================================ //
 //define
 // ============================================================ //
#define STATUS_OK	0
#define STATUS_UNSUPPORTED	-1
#define GETARRAYNUM(array) (sizeof(array)/sizeof(array[0]))


 // ============================================================ //
 //global variable
 // ============================================================ //
kal_bool chargin_hw_init_done = KAL_TRUE; 
kal_bool charging_type_det_done = KAL_TRUE;
static CHARGER_TYPE g_charger_type = CHARGER_UNKNOWN;

// ============================================================ //
// function prototype
// ============================================================ //
 
 
// ============================================================ //
//extern variable
// ============================================================ //
 
// ============================================================ //
//extern function
// ============================================================ //
extern unsigned int upmu_get_reg_value(unsigned int reg);
extern int hw_charging_get_charger_type(void);
extern int bq25890_get_vbus_type_external(void); //f
extern int bq25890_get_charging_status_external(void);
extern void bq2589x_charging_hw_inputcurrent_limit_external(int value);
extern void bq25890_charging_curernt_set_external(int value);
extern void bq2589x_charging_set_jeita_current(int charge_current);
extern void bq2589x_charging_set_jeita_input_limit(int input_limit);

 // ============================================================ //
static unsigned int charging_hw_init(void *data)
{
	unsigned int status = STATUS_OK;

	return status;
}


static unsigned int charging_dump_register(void *data)
{
	unsigned int status = STATUS_OK;

	return status;
}
     
static void bq2589_set_charging(int value)
{
}

static unsigned int charging_enable(void *data)
{
	unsigned int status = STATUS_OK;
	unsigned int enable = *(unsigned int *)(data);

	if (enable)
		bq2589_set_charging(1);
	else
		bq2589_set_charging(0);

	return status;
}


static unsigned int charging_set_cv_voltage(void *data)
{
	unsigned int status = STATUS_OK;

	return status;
}   


static unsigned int charging_get_current(void *data)
{
	unsigned int status = STATUS_OK;

	return status;
} 
  


static unsigned int charging_set_current(void *data)
{
	unsigned int status = STATUS_OK;

	bq2589x_charging_set_jeita_current(*(int *)data);

	return status;
} 


static unsigned int charging_set_input_current(void *data)
{
	unsigned int status = STATUS_OK;

	bq2589x_charging_set_jeita_input_limit(*(int *)data);

	return status;
}

static unsigned int charging_get_charging_status(void *data)
{
	*(int *)data = bq25890_get_charging_status_external();

	return STATUS_OK;
}



void set_cv_volt(void)
{
//fake charging
}

void swchr_hw_init(void)
{
}


static unsigned int charging_reset_watch_dog_timer(void *data)
{
    unsigned int status = STATUS_OK;
    
    return status;
}


static unsigned int charging_set_hv_threshold(void *data)
{
    unsigned int status = STATUS_OK;

    //HW Fixed value

    return status;
}


static unsigned int charging_get_hv_status(void *data)
{
      unsigned int status = STATUS_OK;
       
      return status;
}

        
static unsigned int charging_get_battery_status(void *data)
{
	unsigned int status = STATUS_OK;

	*(kal_bool *)(data) = 0;

	return status;
}


static unsigned int charging_get_charger_det_status(void *data)
{
	unsigned int status = STATUS_OK;
	unsigned int chrdet = 0;
	unsigned int vcdt_mv = 0;

	chrdet = pmic_get_register_value(MT6351_PMIC_RGS_CHRDET);

	if (chrdet == 1) {
		vcdt_mv = PMIC_IMM_GetOneChannelValue(PMIC_AUX_VCDT_AP, 1, 1);

		if (vcdt_mv < 2500 || bq25890_get_vbus_type_external() == 7) {
			battery_log(BAT_LOG_CRTI,
				"CHRDET=1 but VCDT=%dmV or OTG, force 0\n", vcdt_mv);
			chrdet = 0;
		}
	}

	*(kal_bool *)(data) = chrdet;
	battery_log(BAT_LOG_CRTI, "[charging_get_charger_det_status] CHRDET=%d\n", chrdet);

	return status;
}


kal_bool charging_type_detection_done(void)
{
     return charging_type_det_done;
}

static unsigned int charging_get_charger_type(void *data)
{
	unsigned int status = STATUS_OK;

	if (pmic_get_register_value(MT6351_PMIC_RGS_CHRDET) == 0) {
		g_charger_type = CHARGER_UNKNOWN;
		*(CHARGER_TYPE *)(data) = CHARGER_UNKNOWN;
		battery_log(BAT_LOG_CRTI, "[charging_get_charger_type] CHARGER_UNKNOWN\n");
		return status;
	}

	charging_type_det_done = KAL_FALSE;
	*(CHARGER_TYPE *)(data) = hw_charging_get_charger_type();
	charging_type_det_done = KAL_TRUE;

	g_charger_type = *(CHARGER_TYPE *)(data);
	battery_log(BAT_LOG_CRTI, "[charging_get_charger_type] type=%d\n", g_charger_type);

	return status;
}

static unsigned int charging_get_is_pcm_timer_trigger(void *data)
{
	unsigned int status = STATUS_OK;

	if (slp_get_wake_reason() == WR_PCM_TIMER)
		*(kal_bool *)(data) = KAL_TRUE;
	else
		*(kal_bool *)(data) = KAL_FALSE;

	battery_log(BAT_LOG_CRTI, "slp_get_wake_reason=%d\n", slp_get_wake_reason());

	return status;
}
 
static unsigned int charging_set_platform_reset(void *data)
{
	unsigned int status = STATUS_OK;

	battery_log(BAT_LOG_CRTI, "charging_set_platform_reset: not supported on ARM64\n");

	return status;
}
 
static unsigned int charging_get_platfrom_boot_mode(void *data)
{
	unsigned int status = STATUS_OK;

	*(unsigned int *)(data) = get_boot_mode();

	battery_log(BAT_LOG_CRTI, "get_boot_mode=%d\n", get_boot_mode());

	return status;
}

static unsigned int charging_set_power_off(void *data)
{
	unsigned int status = STATUS_OK;

	battery_log(BAT_LOG_CRTI, "charging_set_power_off\n");
	kernel_power_off();

	return status;
}

static unsigned int charging_get_power_source(void *data)
{
	return STATUS_UNSUPPORTED;
}

static unsigned int charging_get_csdac_full_flag(void *data)
{
	return STATUS_UNSUPPORTED;	
}

static unsigned int charging_set_ta_current_pattern(void *data)
{
	return STATUS_UNSUPPORTED;	
}

static unsigned int charging_set_error_state(void *data)
{
        return STATUS_UNSUPPORTED;     
}


static unsigned int (* charging_func[CHARGING_CMD_NUMBER])(void *data)=
{
	charging_hw_init
	,charging_dump_register  	
	,charging_enable
	,charging_set_cv_voltage
	,charging_get_current
	,charging_set_current
	,charging_set_input_current
	,charging_get_charging_status
	,charging_reset_watch_dog_timer
	,charging_set_hv_threshold
	,charging_get_hv_status
	,charging_get_battery_status
	,charging_get_charger_det_status
	,charging_get_charger_type
	,charging_get_is_pcm_timer_trigger
	,charging_set_platform_reset
	,charging_get_platfrom_boot_mode
	,charging_set_power_off
	,charging_get_power_source
	,charging_get_csdac_full_flag
	,charging_set_ta_current_pattern
	,charging_set_error_state
 };

 
 /*
 * FUNCTION
 *        Internal_chr_control_handler
 *
 * DESCRIPTION                                                             
 *         This function is called to set the charger hw
 *
 * CALLS  
 *
 * PARAMETERS
 *        None
 *     
 * RETURNS
 *        
 *
 * GLOBALS AFFECTED
 *       None
 */
int chr_control_interface(CHARGING_CTRL_CMD cmd, void *data)
{
	int status;

	if (cmd < CHARGING_CMD_NUMBER) {
		if (charging_func[cmd] != NULL)
			status = charging_func[cmd](data);
		else {
			battery_log(BAT_LOG_CRTI, "[chr_control_interface] cmd:%d not supported\n", cmd);
			status = STATUS_UNSUPPORTED;
		}
	} else
		status = STATUS_UNSUPPORTED;

	return status;
}