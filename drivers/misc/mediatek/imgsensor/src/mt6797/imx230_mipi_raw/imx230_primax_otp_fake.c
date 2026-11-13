/*
 * imx230_primax_otp_fake.c
 *
 * Fake OTP/cal driver для IMX230 (Primax module).
 * Регистрируется в MTK CAM_CAL framework под именем "IMX230_PRIMAX_OTP".
 *
 * Оригинал (Ghidra FUN_ffffffc0010b9e04) делает:
 *   RegisterCAM_CALCharDrv("IMX230_PRIMAX_OTP", ...)
 *   CAM_CAL_init(...)
 *   -> создаёт узел в /proc/cam_cal / sysfs, через который HAL читает OTP.
 *
 * Эта заглушка делает то же самое, но данные — фейковые.
 */

#include <linux/module.h>
#include <linux/kernel.h>
#include <linux/init.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/mutex.h>

/*
 * Заголовки MTK cam_cal.
 * Точные пути зависят от твоего дерева — проверь:
 *   find drivers/ -name "cam_cal.h"
 *   find drivers/ -name "cam_cal_define.h"
 *
 * Типичные варианты:
 *   #include "cam_cal.h"
 *   #include "cam_cal_define.h"
 *   #include <mach/cam_cal.h>
 */
#include "cam_cal.h"
#include "cam_cal_define.h"

/* ------------------------------------------------------------------ */
/* Размер OTP                                                          */
/*                                                                     */
/* Точное значение из даташита IMX230 в открытых источниках нет.       */
/* MTK cam_cal для Sony-сенсоров этого класса обычно использует        */
/* буфер 0x1000 (4096). HAL читает только нужные ему смещения          */
/* (LSC/AWB/AF/PDAF), лишние байты не мешают.                          */
/* Если в стоковом дереве найдёшь точный #define — замени.             */
/* ------------------------------------------------------------------ */
#define IMX230_OTP_SIZE 0x1000

#define IMX230_PRIMAX_OTP_NAME "IMX230_PRIMAX_OTP"
#define IMX230_PRIMAX_MODULE_ID 0x01

/* «OTP ROM» для Primax */
static u8 imx230_primax_otp[IMX230_OTP_SIZE];
static struct mutex imx230_primax_lock;

/* ------------------------------------------------------------------ */
/* Заполнение «правдоподобными» данными                                */
/*                                                                     */
/* HAL ожидает:                                                        */
/*   [0]      module_id (Primax = 0x01)                                */
/*   [1]      версия калибровки (ненулевая)                             */
/*   [2..]    LSC (lens shading correction)                            */
/*   [0x700]  AWB golden RGGB                                          */
/*   [0x704..] AF/PDAF (можно нули)                                    */
/*                                                                     */
/* LSC заполняем 0x80 — нейтральное значение в u2.8 формате,           */
/* чтобы коррекция не вносила искажений и не было деления на ноль.     */
/* ------------------------------------------------------------------ */
static void imx230_primax_fill_otp(u8 *buf)
{
    int i;

    memset(buf, 0x00, IMX230_OTP_SIZE);

    /* module_id: Primax = 0x01 */
    buf[0] = IMX230_PRIMAX_MODULE_ID;

    /* Версия калибровки — ненулевая, иначе HAL может отбросить данные */
    buf[1] = 0x01;

    /* LSC: нейтральное 0x80 (u2.8 = 0.5) до смещения 0x700 */
    for (i = 2; i < 0x700 && i < IMX230_OTP_SIZE; i++)
        buf[i] = 0x80;

    /* AWB golden: RGGB = 1.0 (тебе цвет не важен, главное без крашей) */
    if (0x700 + 4 <= IMX230_OTP_SIZE) {
        buf[0x700] = 0x01; /* R  */
        buf[0x701] = 0x01; /* Gr */
        buf[0x702] = 0x01; /* Gb */
        buf[0x703] = 0x01; /* B  */
    }

    /* AF/PDAF: нули — HAL терпим, если данных нет */
    for (i = 0x704; i < IMX230_OTP_SIZE; i++)
        buf[i] = 0x00;
}

/* ------------------------------------------------------------------ */
/* Callback чтения OTP, который вызывает cam_cal framework             */
/*                                                                     */
/* ВНИМАНИЕ: точная сигнатура зависит от версии cam_cal в твоём        */
/* дереве. Проверь в cam_cal.h, как называется член структуры          */
/* CAM_CAL_SENSOR_INFO, отвечающий за чтение.                          */
/*                                                                     */
/* Типичные варианты:                                                  */
/*   int (*get_cal_data)(u8 *buf, u32 size);                           */
/*   int (*read_otp)(u8 *buf, u32 offset, u32 size);                   */
/* ------------------------------------------------------------------ */
static int imx230_primax_get_cal_data(u8 *buf, u32 size)
{
    u32 copy_size = size < IMX230_OTP_SIZE ? size : IMX230_OTP_SIZE;

    if (!buf)
        return -EINVAL;

    mutex_lock(&imx230_primax_lock);
    memcpy(buf, imx230_primax_otp, copy_size);
    mutex_unlock(&imx230_primax_lock);

    pr_info("[%s] fake read: %u of %u bytes\n",
            IMX230_PRIMAX_OTP_NAME, copy_size, size);
    return 0;
}

/* ------------------------------------------------------------------ */
/* Структура драйвера для cam_cal                                      */
/*                                                                     */
/* Поля и их порядок — из cam_cal.h твоего дерева.                     */
/* Если полей больше/меньше — компилятор укажет, правь по месту.       */
/* ------------------------------------------------------------------ */
static struct CAM_CAL_SENSOR_INFO imx230_primax_info = {
    /* Sensor ID IMX230 читается из регистра 0x16 = 0x0230.
     * Если cam_cal в твоём дереве ожидает другой формат (например,
     * 16-битный ID без сдвига) — подставь значение, которое
     * возвращает твой imx230_mipi_raw драйвер. */
    .sensor_id = 0x0230,

    /* Module ID: Primax = 0x01 */
    .module_id = IMX230_PRIMAX_MODULE_ID,

    /* Callback чтения */
    .get_cal_data = imx230_primax_get_cal_data,

    /* Если в структуре есть поле имени — заполнить здесь */
    /* .name = IMX230_PRIMAX_OTP_NAME, */

    /* Если есть поле размера OTP — заполнить здесь */
    /* .otp_size = IMX230_OTP_SIZE, */
};

/* ------------------------------------------------------------------ */
/* init / exit                                                         */
/* ------------------------------------------------------------------ */
static int __init imx230_primax_otp_init(void)
{
    int ret;

    mutex_init(&imx230_primax_lock);
    imx230_primax_fill_otp(imx230_primax_otp);

    /* Пробуем зарегистрировать как char device с именем и callback.
     * Если функция ждёт другую сигнатуру — правь здесь. */
    ret = RegisterCAM_CALCharDrv(IMX230_PRIMAX_OTP_NAME,
                                 (void *)imx230_primax_get_cal_data);
    if (ret) {
        pr_err("[%s] RegisterCAM_CALCharDrv failed: %d\n",
               IMX230_PRIMAX_OTP_NAME, ret);
        return ret;
    }

    pr_info("[%s] fake OTP registered (%u bytes)\n",
            IMX230_PRIMAX_OTP_NAME, IMX230_OTP_SIZE);
    return 0;
}

static void __exit imx230_primax_otp_exit(void)
{
    UnregisterCAM_CALCharDrv(IMX230_PRIMAX_OTP_NAME);
    pr_info("[%s] fake OTP unregistered\n", IMX230_PRIMAX_OTP_NAME);
}

module_init(imx230_primax_otp_init);
module_exit(imx230_primax_otp_exit);

MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("Fake IMX230 PRIMAX OTP for MTK cam_cal HAL");
MODULE_AUTHOR("custom kernel");