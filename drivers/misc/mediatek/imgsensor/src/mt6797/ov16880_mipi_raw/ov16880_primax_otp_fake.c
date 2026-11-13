/*
 * ov16880_primax_otp_fake.c
 *
 * Fake OTP/cal driver для OV16880 (Primax module).
 * Регистрируется в MTK CAM_CAL framework под именем "OV16880_PRIMAX_OTP".
 *
 * Оригинал (Ghidra FUN_ffffffc0010b999c) делает:
 *   RegisterCAM_CALCharDrv("OV16880_PRIMAX_OTP", ...)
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
 */
#include "cam_cal.h"
#include "cam_cal_define.h"

/* ------------------------------------------------------------------ */
/* Размер OTP                                                          */
/*                                                                     */
/* OV16880 — 16 МП сенсор OmniVision. OTP содержит:                    */
/*   module_id, LSC, AWB golden, AF/PDAF калибровку.                   */
/* Точное значение из даташита в открытых источниках нет.              */
/* MTK cam_cal для OV-сенсоров этого класса обычно использует          */
/* буфер 0x1000 (4096). HAL читает только нужные смещения,             */
/* лишние байты не мешают.                                             */
/* ------------------------------------------------------------------ */
#define OV16880_OTP_SIZE 0x1000

#define OV16880_PRIMAX_OTP_NAME "OV16880_PRIMAX_OTP"
#define OV16880_PRIMAX_MODULE_ID 0x01

/* «OTP ROM» для Primax */
static u8 ov16880_primax_otp[OV16880_OTP_SIZE];
static struct mutex ov16880_primax_lock;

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
static void ov16880_primax_fill_otp(u8 *buf)
{
    int i;

    memset(buf, 0x00, OV16880_OTP_SIZE);

    /* module_id: Primax = 0x01 */
    buf[0] = OV16880_PRIMAX_MODULE_ID;

    /* Версия калибровки — ненулевая, иначе HAL может отбросить данные */
    buf[1] = 0x01;

    /* LSC: нейтральное 0x80 (u2.8 = 0.5) до смещения 0x700 */
    for (i = 2; i < 0x700 && i < OV16880_OTP_SIZE; i++)
        buf[i] = 0x80;

    /* AWB golden: RGGB = 1.0 (тебе цвет не важен, главное без крашей) */
    if (0x700 + 4 <= OV16880_OTP_SIZE) {
        buf[0x700] = 0x01; /* R  */
        buf[0x701] = 0x01; /* Gr */
        buf[0x702] = 0x01; /* Gb */
        buf[0x703] = 0x01; /* B  */
    }

    /* AF/PDAF: нули — HAL терпим, если данных нет */
    for (i = 0x704; i < OV16880_OTP_SIZE; i++)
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
static int ov16880_primax_get_cal_data(u8 *buf, u32 size)
{
    u32 copy_size = size < OV16880_OTP_SIZE ? size : OV16880_OTP_SIZE;

    if (!buf)
        return -EINVAL;

    mutex_lock(&ov16880_primax_lock);
    memcpy(buf, ov16880_primax_otp, copy_size);
    mutex_unlock(&ov16880_primax_lock);

    pr_info("[%s] fake read: %u of %u bytes\n",
            OV16880_PRIMAX_OTP_NAME, copy_size, size);
    return 0;
}

/* ------------------------------------------------------------------ */
/* Структура драйвера для cam_cal                                      */
/*                                                                     */
/* Поля и их порядок — из cam_cal.h твоего дерева.                     */
/* Если полей больше/меньше — компилятор укажет, правь по месту.       */
/* ------------------------------------------------------------------ */
static struct CAM_CAL_SENSOR_INFO ov16880_primax_info = {
    /* Sensor ID OV16880 читается из регистра 0x300A (старший байт)   */
    /* и 0x300B (младший байт) = 0x1688.                              */
    /* Если cam_cal в твоём дереве ожидает другой формат — подставь    */
    /* значение, которое возвращает твой ov16880_mipi_raw драйвер.    */
    .sensor_id = 0x1688,

    /* Module ID: Primax = 0x01 */
    .module_id = OV16880_PRIMAX_MODULE_ID,

    /* Callback чтения */
    .get_cal_data = ov16880_primax_get_cal_data,

    /* Если в структуре есть поле имени — заполнить здесь */
    /* .name = OV16880_PRIMAX_OTP_NAME, */

    /* Если есть поле размера OTP — заполнить здесь */
    /* .otp_size = OV16880_OTP_SIZE, */
};

/* ------------------------------------------------------------------ */
/* init / exit                                                         */
/* ------------------------------------------------------------------ */
static int __init ov16880_primax_otp_init(void)
{
    int ret;

    mutex_init(&ov16880_primax_lock);
    ov16880_primax_fill_otp(ov16880_primax_otp);

    ret = RegisterCAM_CALCharDrv(OV16880_PRIMAX_OTP_NAME,
                                 (void *)ov16880_primax_get_cal_data);
    if (ret) {
        pr_err("[%s] RegisterCAM_CALCharDrv failed: %d\n",
               OV16880_PRIMAX_OTP_NAME, ret);
        return ret;
    }

    pr_info("[%s] fake OTP registered (%u bytes)\n",
            OV16880_PRIMAX_OTP_NAME, OV16880_OTP_SIZE);
    return 0;
}

static void __exit ov16880_primax_otp_exit(void)
{
    UnregisterCAM_CALCharDrv(OV16880_PRIMAX_OTP_NAME);
    pr_info("[%s] fake OTP unregistered\n", OV16880_PRIMAX_OTP_NAME);
}

module_init(ov16880_primax_otp_init);
module_exit(ov16880_primax_otp_exit);

MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("Fake OV16880 PRIMAX OTP for MTK cam_cal HAL");
MODULE_AUTHOR("custom kernel");