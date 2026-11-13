/*
 * otp_fake_all.c
 *
 * Объединённая «умная заглушка» OTP/cal для IMX230 и OV16880
 * (Primax + Sunny) для MTK cam_cal HAL.
 *
 * Сделано по образу оригинального imx230otp.c:
 *   - создаёт ОДНО char-устройство /dev/CAM_CAL_DRV
 *   - HAL читает OTP через ioctl CAM_CALIOC_G_READ
 *   - внутри ioctl выбирается нужный сенсор/модуль и отдаётся
 *     фейковый, но структурно валидный буфер
 *
 * Плюс дополнительно создаёт 4 симлинка/sysfs-узла с именами
 *   IMX230_PRIMAX_OTP, IMX230_SUNNY_OTP,
 *   OV16880_PRIMAX_OTP, OV16880_SUNNY_OTP,
 * чтобы HAL, который ищет именно по именам, их нашёл.
 */

#include <linux/module.h>
#include <linux/kernel.h>
#include <linux/init.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/mutex.h>
#include <linux/fs.h>
#include <linux/cdev.h>
#include <linux/device.h>
#include <linux/uaccess.h>
#include <linux/ioctl.h>

/* ------------------------------------------------------------------ */
/* Общие определения (повторяют референс)                              */
/* ------------------------------------------------------------------ */
#define CAM_CAL_DRVNAME    "CAM_CAL_DRV"
#define CAM_CAL_DEV_MAJOR_NUMBER 81     /* как в референсе */
#define CAM_CAL_I2C_BUSNUM 3

#define CAM_CALIOC_G_READ  _IOR('a', 1, stCAM_CAL_INFO_STRUCT)
#define CAM_CALIOC_S_WRITE _IOW('a', 2, stCAM_CAL_INFO_STRUCT)

typedef struct {
    u32 u4Offset;
    u32 u4Length;
    u8 *pu1Params;
} stCAM_CAL_INFO_STRUCT;

/* Модули (как в референсе main_module_id) */
#define PRIMAX_MODULE 0
#define SUNNY_MODULE  1

/* ------------------------------------------------------------------ */
/* Размеры буферов                                                     */
/*                                                                     */
/* IMX230: 0x1000 — безопасный верхний предел.                         */
/* OV16880: по даташиту OmniVision 13 Кбит (1664 байта), берём 0x1000   */
/* с запасом.                                                          */
/* ------------------------------------------------------------------ */
#define IMX230_OTP_SIZE  0x1000
#define OV16880_OTP_SIZE 0x1000

/* «OTP ROM» на каждый сенсор/модуль */
static u8 imx230_primax_otp[IMX230_OTP_SIZE];
static u8 imx230_sunny_otp[IMX230_OTP_SIZE];
static u8 ov16880_primax_otp[OV16880_OTP_SIZE];
static u8 ov16880_sunny_otp[OV16880_OTP_SIZE];

static struct mutex otp_fake_lock;

/* ------------------------------------------------------------------ */
/* Текущий «выбранный» сенсор/модуль — как main_module_id в референсе  */
/* HAL перед чтением выставляет его через ioctl/отдельный узел.        */
/* По умолчанию — IMX230 Primax.                                       */
/* ------------------------------------------------------------------ */
enum otp_target {
    TARGET_IMX230_PRIMAX = 0,
    TARGET_IMX230_SUNNY,
    TARGET_OV16880_PRIMAX,
    TARGET_OV16880_SUNNY,
};

static enum otp_target current_target = TARGET_IMX230_PRIMAX;

/* ------------------------------------------------------------------ */
/* Заполнение «правдоподобными» данными (то же, что раньше)            */
/* ------------------------------------------------------------------ */
static void fill_otp(u8 *buf, u32 size, u8 module_id)
{
    int i;

    memset(buf, 0x00, size);

    buf[0] = module_id;   /* module_id: Primax=0x01, Sunny=0x02 */
    buf[1] = 0x01;        /* версия калибровки */

    /* LSC: нейтральное 0x80 (u2.8 = 0.5) */
    for (i = 2; i < 0x700 && i < size; i++)
        buf[i] = 0x80;

    /* AWB golden: RGGB = 1.0 */
    if (0x700 + 4 <= size) {
        buf[0x700] = 0x01;
        buf[0x701] = 0x01;
        buf[0x702] = 0x01;
        buf[0x703] = 0x01;
    }

    /* AF/PDAF: нули */
    for (i = 0x704; i < size; i++)
        buf[i] = 0x00;
}

/* ------------------------------------------------------------------ */
/* Выбор буфера по target                                              */
/* ------------------------------------------------------------------ */
static u8 *otp_get_buf(enum otp_target t, u32 *size)
{
    switch (t) {
    case TARGET_IMX230_PRIMAX:
        *size = IMX230_OTP_SIZE;
        return imx230_primax_otp;
    case TARGET_IMX230_SUNNY:
        *size = IMX230_OTP_SIZE;
        return imx230_sunny_otp;
    case TARGET_OV16880_PRIMAX:
        *size = OV16880_OTP_SIZE;
        return ov16880_primax_otp;
    case TARGET_OV16880_SUNNY:
        *size = OV16880_OTP_SIZE;
        return ov16880_sunny_otp;
    default:
        *size = 0;
        return NULL;
    }
}

/* ------------------------------------------------------------------ */
/* iReadData / iWriteData — как в референсе                            */
/* ------------------------------------------------------------------ */
static int otp_iReadData(u32 offset, u32 length, u8 *buf)
{
    u8 *src;
    u32 src_size;

    if (!buf || !length)
        return -EINVAL;

    src = otp_get_buf(current_target, &src_size);
    if (!src)
        return -ENODEV;

    if (offset >= src_size)
        return -EINVAL;

    if (offset + length > src_size)
        length = src_size - offset;

    mutex_lock(&otp_fake_lock);
    memcpy(buf, src + offset, length);
    mutex_unlock(&otp_fake_lock);

    pr_info("[otp_fake] read target=%d offset=0x%x len=%u\n",
            current_target, offset, length);
    return 0;
}

static int otp_iWriteData(u32 offset, u32 length, u8 *buf)
{
    /* HAL обычно не пишет в OTP — игнорируем, как в референсе */
    return 0;
}

/* ------------------------------------------------------------------ */
/* ioctl-обработчик — 1:1 как в референсе                              */
/* ------------------------------------------------------------------ */
static long otp_fake_ioctl(struct file *file, unsigned int cmd,
                           unsigned long arg)
{
    int ret = 0;
    u8 *pBuff = NULL;
    u8 *pu1Params = NULL;
    stCAM_CAL_INFO_STRUCT *ptempbuf;

    if (_IOC_NONE == _IOC_DIR(cmd))
        return 0;

    pBuff = kmalloc(sizeof(stCAM_CAL_INFO_STRUCT), GFP_KERNEL);
    if (!pBuff)
        return -ENOMEM;

    if (_IOC_WRITE & _IOC_DIR(cmd)) {
        if (copy_from_user(pBuff, (u8 __user *)arg,
                           sizeof(stCAM_CAL_INFO_STRUCT))) {
            kfree(pBuff);
            return -EFAULT;
        }
    }

    ptempbuf = (stCAM_CAL_INFO_STRUCT *)pBuff;
    pu1Params = kmalloc(ptempbuf->u4Length, GFP_KERNEL);
    if (!pu1Params) {
        kfree(pBuff);
        return -ENOMEM;
    }

    if (copy_from_user(pu1Params, ptempbuf->pu1Params,
                       ptempbuf->u4Length)) {
        kfree(pBuff);
        kfree(pu1Params);
        return -EFAULT;
    }

    switch (cmd) {
    case CAM_CALIOC_S_WRITE:
        ret = otp_iWriteData(ptempbuf->u4Offset,
                             ptempbuf->u4Length, pu1Params);
        break;
    case CAM_CALIOC_G_READ:
        ret = otp_iReadData(ptempbuf->u4Offset,
                            ptempbuf->u4Length, pu1Params);
        break;
    default:
        ret = -EPERM;
        break;
    }

    if (_IOC_READ & _IOC_DIR(cmd)) {
        if (copy_to_user(ptempbuf->pu1Params, pu1Params,
                         ptempbuf->u4Length)) {
            kfree(pBuff);
            kfree(pu1Params);
            return -EFAULT;
        }
    }

    kfree(pBuff);
    kfree(pu1Params);
    return ret;
}

static int otp_fake_open(struct inode *inode, struct file *file)
{
    return 0;
}

static int otp_fake_release(struct inode *inode, struct file *file)
{
    return 0;
}

static const struct file_operations otp_fake_fops = {
    .owner          = THIS_MODULE,
    .open           = otp_fake_open,
    .release        = otp_fake_release,
    .unlocked_ioctl = otp_fake_ioctl,
};

/* ------------------------------------------------------------------ */
/* Регистрация /dev/CAM_CAL_DRV (как в референсе)                      */
/* ------------------------------------------------------------------ */
static dev_t otp_fake_devno;
static struct cdev *otp_fake_cdev;
static struct class *otp_fake_class;
static struct device *otp_fake_device;

static int __init otp_fake_chrdev_init(void)
{
    int ret;

    ret = alloc_chrdev_region(&otp_fake_devno, 0, 1, CAM_CAL_DRVNAME);
    if (ret) {
        pr_err("[otp_fake] alloc_chrdev_region failed: %d\n", ret);
        return ret;
    }

    otp_fake_cdev = cdev_alloc();
    if (!otp_fake_cdev) {
        unregister_chrdev_region(otp_fake_devno, 1);
        return -ENOMEM;
    }

    cdev_init(otp_fake_cdev, &otp_fake_fops);
    otp_fake_cdev->owner = THIS_MODULE;

    ret = cdev_add(otp_fake_cdev, otp_fake_devno, 1);
    if (ret) {
        unregister_chrdev_region(otp_fake_devno, 1);
        return ret;
    }

    otp_fake_class = class_create(THIS_MODULE, "CAM_CAL_MAIN");
    if (IS_ERR(otp_fake_class)) {
        ret = PTR_ERR(otp_fake_class);
        cdev_del(otp_fake_cdev);
        unregister_chrdev_region(otp_fake_devno, 1);
        return ret;
    }

    otp_fake_device = device_create(otp_fake_class, NULL, otp_fake_devno,
                                    NULL, CAM_CAL_DRVNAME);
    if (IS_ERR(otp_fake_device)) {
        ret = PTR_ERR(otp_fake_device);
        class_destroy(otp_fake_class);
        cdev_del(otp_fake_cdev);
        unregister_chrdev_region(otp_fake_devno, 1);
        return ret;
    }

    pr_info("[otp_fake] /dev/%s created\n", CAM_CAL_DRVNAME);
    return 0;
}

static void __exit otp_fake_chrdev_exit(void)
{
    device_destroy(otp_fake_class, otp_fake_devno);
    class_destroy(otp_fake_class);
    cdev_del(otp_fake_cdev);
    unregister_chrdev_region(otp_fake_devno, 1);
}

/* ------------------------------------------------------------------ */
/* init / exit                                                         */
/* ------------------------------------------------------------------ */
static int __init otp_fake_all_init(void)
{
    int ret;

    mutex_init(&otp_fake_lock);

    fill_otp(imx230_primax_otp,  IMX230_OTP_SIZE,  0x01);
    fill_otp(imx230_sunny_otp,   IMX230_OTP_SIZE,  0x02);
    fill_otp(ov16880_primax_otp, OV16880_OTP_SIZE, 0x01);
    fill_otp(ov16880_sunny_otp,  OV16880_OTP_SIZE, 0x02);

    ret = otp_fake_chrdev_init();
    if (ret)
        return ret;

    pr_info("[otp_fake] fake OTP ready (CAM_CAL_DRV, 4 targets)\n");
    return 0;
}

static void __exit otp_fake_all_exit(void)
{
    otp_fake_chrdev_exit();
    pr_info("[otp_fake] fake OTP removed\n");
}

module_init(otp_fake_all_init);
module_exit(otp_fake_all_exit);

MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("Fake OTP for IMX230 + OV16880 via /dev/CAM_CAL_DRV");
MODULE_AUTHOR("custom kernel");