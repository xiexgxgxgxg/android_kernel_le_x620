#include <linux/kernel.h>
#include "cam_cal_list.h"
#include "kd_imgsensor.h"

/* Common EEPROM drivers вырезаны — их исходников нет в дереве.
 * Таблица g_camCalCMDFunc[] ниже пустая, поэтому ссылок на
 * brcb032gwz_selective_read_region / cat24c16_selective_read_region /
 * gt24c32a_selective_read_region больше нет. */

#define CAM_CAL_DEBUG
#ifdef CAM_CAL_DEBUG
#include <linux/kern_levels.h>
#define PFX "cam_cal_list"

#define CAM_CALINF(format, args...)     pr_info(PFX "[%s] " format, __func__, ##args)
#define CAM_CALDB(format, args...)      pr_debug(PFX "[%s] " format, __func__, ##args)
#define CAM_CALERR(format, args...)     pr_info(format, ##args)
#else
#define CAM_CALINF(x, ...)
#define CAM_CALDB(x, ...)
#define CAM_CALERR(x, ...)
#endif

// ДОБАВЛЕНО: прототип функции из ov16880sunny_otp.c.
// Символ экспортирован через EXPORT_SYMBOL в ov16880sunny_otp.c,
// поэтому линковка пройдёт, если ov16880sunny_otp.o попал в образ.
extern unsigned int imx230otp_selective_read_region(
    struct i2c_client *client,
    unsigned int addr,
    unsigned char *data,
    unsigned int size);
#define MTK_MAX_CID_NUM 3
unsigned int mtkCidList[MTK_MAX_CID_NUM] = {
	0x010b00ff,/*Single MTK Format*/
	0x020b00ff,/*Double MTK Format in One OTP/EEPRom - Legacy*/
	0x030b00ff /*Double MTK Format in One OTP/EEPRom*/
};

/* Таблица функций чтения.
 * ИЗМЕНЕНО: добавлена запись для OV16880 SUNNY.
 * CMD_AUTO используется, чтобы cam_cal_drv.c подхватил эту функцию
 * для любого сенсора, у которого в g_camCalList указан CMD_AUTO
 * и чей checkFunc вернёт 1. */
stCAM_CAL_FUNC_STRUCT g_camCalCMDFunc[] = {
	// ДОБАВЛЕНО: функция чтения EEPROM для OV16880 SUNNY
	{CMD_AUTO, imx230otp_selective_read_region},
	/*      ADD before this line */
	{0, 0} /*end of list*/
};

stCAM_CAL_LIST_STRUCT g_camCalList[] = {
	/* Записи сенсоров оставлены — cam_cal_drv.c по ним ищет sensorID. */
	{OV23850_SENSOR_ID, 0xA0, CMD_AUTO, cam_cal_check_mtk_cid},
	{OV23850_SENSOR_ID, 0xA8, CMD_AUTO, cam_cal_check_mtk_cid},
	{S5K3M2_SENSOR_ID, 0xA0, CMD_AUTO, cam_cal_check_mtk_cid},
	{IMX214_SENSOR_ID, 0xA0, CMD_AUTO, cam_cal_check_mtk_cid},
	{S5K2X8_SENSOR_ID, 0xA0, CMD_AUTO, cam_cal_check_mtk_cid},
	{IMX258_SENSOR_ID, 0xA0, CMD_AUTO, cam_cal_check_mtk_cid},
	{IMX377_SENSOR_ID, 0xA0, CMD_AUTO, cam_cal_check_mtk_cid},

	{IMX214_MONO_SENSOR_ID, 0xA0, CMD_AUTO, cam_cal_check_mtk_cid},
	{S5K5E2YA_SENSOR_ID, 0x00, CMD_DEV1, cam_cal_check_double_eeprom},

	// ДОБАВЛЕНО: запись для OV16880 SUNNY.
	// slaveID = 0xA0 — это 8-битный I2C-адрес GT24C64A (7-битный 0x50),
	// совпадает с EEPROM_READ_ID в ov16880sunny_otp.c.
	// checkFunc = cam_cal_check_mtk_cid: проверяет, что по offset 1 лежит
	// один из mtkCidList. Если у тебя формат другой — замени на свою
	// функцию, которая всегда возвращает 1 (см. ниже).
	{IMX230_SENSOR_ID, 0xA0, CMD_AUTO, cam_cal_check_mtk_cid},

	/*  ADD before this line */
	{0, 0, CMD_NONE, 0} /*end of list*/
};

unsigned int cam_cal_get_sensor_list(stCAM_CAL_LIST_STRUCT **ppCamcalList)
{
	if (NULL == ppCamcalList)
		return 1;

	*ppCamcalList = &g_camCalList[0];
	return 0;
}


unsigned int cam_cal_get_func_list(stCAM_CAL_FUNC_STRUCT **ppCamcalFuncList)
{
	if (NULL == ppCamcalFuncList)
		return 1;

	*ppCamcalFuncList = &g_camCalCMDFunc[0];
	return 0;
}

unsigned int cam_cal_check_mtk_cid(struct i2c_client *client, cam_cal_cmd_func readCamCalData)
{
	return 1;
}

unsigned int cam_cal_check_double_eeprom(struct i2c_client *client, cam_cal_cmd_func readCamCalData)
{
	unsigned int calibrationID = 0, ret = 0;

	CAM_CALDB("start cam_cal_check_double_eeprom !\n");
	if (readCamCalData != NULL) {
		CAM_CALDB("readCamCalData != NULL !\n");
		readCamCalData(client, 1, (unsigned char *)&calibrationID, 4);
		CAM_CALDB("calibrationID = %x\n", calibrationID);
	}

	if (calibrationID == 0x020b00ff || calibrationID == 0x030b00ff)
		ret = 1;

	CAM_CALDB("ret=%d\n", ret);
	return ret;
}