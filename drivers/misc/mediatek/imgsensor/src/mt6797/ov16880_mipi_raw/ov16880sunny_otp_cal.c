/*
 * Driver for CAM_CAL (OV16880 SUNNY OTP)
 *
 * 1:1 reconstruction from disassembly FUN_ffffffc0010b9768
 * Self-contained: reads OTP directly over I2C (GT24C64A).
 */

// ИЗМЕНЕНО: добавлены module.h, kernel.h и kd_camera_typedef.h
#include <linux/module.h>
#include <linux/kernel.h>
#include <linux/i2c.h>
#include <linux/platform_device.h>
#include <linux/delay.h>
#include <linux/cdev.h>
#include <linux/uaccess.h>
#include <linux/slab.h>
#include <linux/fs.h>
#include <linux/dma-mapping.h>
#include "kd_camera_typedef.h"
#include "cam_cal.h"
#include "cam_cal_define.h"

#ifdef CONFIG_COMPAT
#include <linux/fs.h>
#include <linux/compat.h>
#endif

#define CAM_CAL_DEBUG
#ifdef CAM_CAL_DEBUG
#define PFX "ov16880sunny_otp"
#define CAM_CALINF(fmt, arg...)    pr_debug("[%s] " fmt, __func__, ##arg)
#define CAM_CALDB(fmt, arg...)     pr_debug("[%s] " fmt, __func__, ##arg)
#define CAM_CALERR(fmt, arg...)    pr_debug("[%s] " fmt, __func__, ##arg)
#else
#define CAM_CALDB(x,...)
#endif

#define CAM_CAL_ICS_REVISION 0
#define CAM_CAL_DYNAMIC_ALLOCATE_DEVNO 1
#define CAM_CAL_DRVNAME "CAM_CAL_DRV"
#define CAM_CAL_I2C_BUSNUM 2

/* ---- EEPROM GT24C64A (как в ov16880mipiraw_otp.c) ---- */
#define EEPROM_READ_ID      (0xA0)
#define MAX_OFFSET          (0xffff)
#define DATA_SIZE           (4096)
#define OTP_READ_ADDR       (0x0801)
#define OTP_READ_SIZE       (496 + 876)   /* 1372 */

extern int iReadRegI2C(u8 *a_pSendData, u16 a_sizeSendData,
                       u8 *a_pRecvData, u16 a_sizeRecvData, u16 i2cId);

/* main_module_id больше не используется, но оставлен для совместимости */
extern int main_module_id;
#ifndef SUNNY_MODULE
#define SUNNY_MODULE 1
#endif

static DEFINE_SPINLOCK(g_CAM_CALLock);
static char g_otp_devname[32] = "CAM_CAL_DRV";

static struct i2c_board_info __initdata kd_cam_cal_dev = {
    I2C_BOARD_INFO(CAM_CAL_DRVNAME, EEPROM_READ_ID >> 1)
};

static struct i2c_client *g_pstI2Cclient = NULL;
// ИЗМЕНЕНО: вместо CAM_CAL_DEV_MAJOR_NUMBER — динамический major через alloc_chrdev_region
static dev_t g_CAM_CALdevno = MKDEV(0, 0);
static struct cdev *g_pCAM_CAL_CharDrv = NULL;
static struct class *CAM_CAL_class = NULL;
static atomic_t g_CAM_CALatomic;
static u32 g_u4Opened = 0;

/* ---- EEPROM read logic ---- */
static BYTE eeprom_data[DATA_SIZE] = {0};
static bool get_done = false;
static int last_size = 0;
static int last_offset = 0;

/* ИЗМЕНЕНО: прототипы вынесены вверх, чтобы не было implicit declaration */
static bool selective_read_eeprom(kal_uint16 addr, BYTE *data);
static bool _read_eeprom(kal_uint16 addr, BYTE *data, kal_uint32 size);
static bool read_eeprom(kal_uint16 addr, BYTE *data, kal_uint32 size);

static bool selective_read_eeprom(kal_uint16 addr, BYTE *data)
{
    char pu_send_cmd[2] = {(char)(addr >> 8), (char)(addr & 0xFF)};
    if (addr > MAX_OFFSET)
        return false;
    if (iReadRegI2C(pu_send_cmd, 2, (u8*)data, 1, EEPROM_READ_ID) < 0)
        return false;
    return true;
}

static bool _read_eeprom(kal_uint16 addr, BYTE *data, kal_uint32 size)
{
    int i = 0;
    int offset = addr;
    for (i = 0; i < size; i++) {
        if (!selective_read_eeprom(offset, &data[i]))
            return false;
        CAM_CALDB("read_eeprom 0x%x 0x%x\n", offset, data[i]);
        offset++;
    }
    get_done = true;
    last_size = size;
    last_offset = addr;
    return true;
}

static bool read_eeprom(kal_uint16 addr, BYTE *data, kal_uint32 size)
{
    addr = OTP_READ_ADDR;
    size = OTP_READ_SIZE;
    CAM_CALDB("read ov16880 eeprom, addr = 0x%x; size = %d\n", addr, size);

    if (!get_done || last_size != size || last_offset != addr) {
        if (!_read_eeprom(addr, eeprom_data, size)) {
            get_done = 0;
            last_size = 0;
            last_offset = 0;
            return false;
        }
        CAM_CALDB("Eeprom read completed\n");
    } else {
        CAM_CALDB("use cached eeprom data\n");
    }
    memcpy(data, eeprom_data, size);
    return true;
}

/* ------------------------------------------------------------------ */
/* OTP read: отдаём HAL-у кусок из eeprom_data                         */
/* ------------------------------------------------------------------ */
static int OV16880_ReadOtp(u32 address, unsigned char *iBuffer,
                           unsigned int buffersize)
{
    CAM_CALDB("[OV16880OTP] ENTER address:0x%x buffersize:%d\n",
              address, buffersize);

    if (address + buffersize > OTP_READ_SIZE) {
        CAM_CALERR("[OV16880OTP] read out of OTP range: addr=0x%x size=%d\n",
                   address, buffersize);
        return -EINVAL;
    }

    /* Принудительно обновляем кэш при каждом ioctl */
    get_done = false;

    if (!read_eeprom(OTP_READ_ADDR, eeprom_data, OTP_READ_SIZE)) {
        CAM_CALERR("[OV16880OTP] read_eeprom failed\n");
        return -EIO;
    }

    memcpy(iBuffer, eeprom_data + address, buffersize);
    return 0;
}

static int iReadData(u32 ui4_offset, unsigned int ui4_length, u8 *pinputdata)
{
    int ret = OV16880_ReadOtp(ui4_offset, pinputdata, ui4_length);
    int i;
    for (i = 0; i < ui4_length; i++)
        CAM_CALDB("[[OV16880OTP]]pinputdata[%d]=0x%x\n", i,
                  *(pinputdata + i));
    CAM_CALDB("[[OV16880OTP]]ui4_length=%d, ui4_offset=0x%x\n",
              ui4_length, ui4_offset);
    return ret;
}

static int iWriteData(unsigned int ui4_offset, unsigned int ui4_length,
                      unsigned char *pinputdata)
{
    CAM_CALDB("[OV16880OTP] not implemented!");
    return 0;
}

/* ------------------------------------------------------------------ */
/* Экспортируемая функция для cam_cal_list.c                          */
/* ------------------------------------------------------------------ */
unsigned int ov16880sunny_otp_selective_read_region(
    struct i2c_client *client,
    unsigned int addr,
    unsigned char *data,
    unsigned int size)
{
    int i;
    for (i = 0; i < size; i++) {
        if (!selective_read_eeprom(addr + i, &data[i]))
            return 1;
    }
    return 0;
}
EXPORT_SYMBOL(ov16880sunny_otp_selective_read_region);

/* ------------------------------------------------------------------ */
/* compat ioctl                                                        */
/* ------------------------------------------------------------------ */
#ifdef CONFIG_COMPAT
static int compat_put_cal_info_struct(
            COMPAT_stCAM_CAL_INFO_STRUCT __user *data32,
            stCAM_CAL_INFO_STRUCT __user *data)
{
    compat_uptr_t p;
    compat_uint_t i;
    int err;
    err = get_user(i, &data->u4Offset);
    err |= put_user(i, &data32->u4Offset);
    err |= get_user(i, &data->u4Length);
    err |= put_user(i, &data32->u4Length);
    err |= get_user(p, (compat_uptr_t __user *)&data->pu1Params);
    err |= put_user(p, &data32->pu1Params);
    return err;
}

static int compat_get_cal_info_struct(
            COMPAT_stCAM_CAL_INFO_STRUCT __user *data32,
            stCAM_CAL_INFO_STRUCT __user *data)
{
    compat_uptr_t p;
    compat_uint_t i;
    int err;
    err = get_user(i, &data32->u4Offset);
    err |= put_user(i, &data->u4Offset);
    err |= get_user(i, &data32->u4Length);
    err |= put_user(i, &data->u4Length);
    err |= get_user(p, &data32->pu1Params);
    err |= put_user(compat_ptr(p), &data->pu1Params);
    return err;
}

static long ov16880sunny_otp_Ioctl_Compat(struct file *filp, unsigned int cmd,
                                          unsigned long arg)
{
    long ret;
    COMPAT_stCAM_CAL_INFO_STRUCT __user *data32;
    stCAM_CAL_INFO_STRUCT __user *data;
    int err;

    if (!filp->f_op || !filp->f_op->unlocked_ioctl)
        return -ENOTTY;

    switch (cmd) {
    case COMPAT_CAM_CALIOC_G_READ:
        data32 = compat_ptr(arg);
        data = compat_alloc_user_space(sizeof(*data));
        if (data == NULL)
            return -EFAULT;
        err = compat_get_cal_info_struct(data32, data);
        if (err)
            return err;
        ret = filp->f_op->unlocked_ioctl(filp, CAM_CALIOC_G_READ,
                                         (unsigned long)data);
        err = compat_put_cal_info_struct(data32, data);
        if (err != 0)
            CAM_CALERR("[OV16880OTP] compat_put failed\n");
        return ret;
    default:
        return -ENOIOCTLCMD;
    }
}
#endif

/* ------------------------------------------------------------------ */
/* CAM_CAL_Ioctl                                                       */
/* ------------------------------------------------------------------ */
static long CAM_CAL_Ioctl(struct file *file, unsigned int a_u4Command,
                          unsigned long a_u4Param)
{
    int i4RetValue = 0;
    u8 *pBuff = NULL;
    u8 *pu1Params = NULL;
    stCAM_CAL_INFO_STRUCT *ptempbuf;

    if (_IOC_NONE == _IOC_DIR(a_u4Command)) {
    } else {
        pBuff = (u8 *)kmalloc(sizeof(stCAM_CAL_INFO_STRUCT), GFP_KERNEL);
        if (NULL == pBuff) {
            CAM_CALDB("ioctl allocate mem failed\n");
            return -ENOMEM;
        }
        if (_IOC_WRITE & _IOC_DIR(a_u4Command)) {
            if (copy_from_user((u8 *)pBuff, (u8 *)a_u4Param,
                               sizeof(stCAM_CAL_INFO_STRUCT))) {
                kfree(pBuff);
                CAM_CALDB("[OV16880OTP] ioctl copy from user failed\n");
                return -EFAULT;
            }
        }
    }

    ptempbuf = (stCAM_CAL_INFO_STRUCT *)pBuff;
    pu1Params = (u8*)kmalloc(ptempbuf->u4Length, GFP_KERNEL);
    if (NULL == pu1Params) {
        kfree(pBuff);
        CAM_CALDB("ioctl allocate mem failed\n");
        return -ENOMEM;
    }
    CAM_CALDB(" init Working buffer address 0x%p command is 0x%x\n",
              pu1Params, a_u4Command);

    if (copy_from_user((u8*)pu1Params, (u8*)ptempbuf->pu1Params,
                       ptempbuf->u4Length)) {
        kfree(pBuff);
        kfree(pu1Params);
        CAM_CALDB("[OV16880OTP] ioctl copy from user failed\n");
        return -EFAULT;
    }

    switch (a_u4Command) {
    case CAM_CALIOC_S_WRITE:
        CAM_CALDB("[OV16880OTP] Write CMD\n");
        i4RetValue = iWriteData((u16)ptempbuf->u4Offset,
                                ptempbuf->u4Length, pu1Params);
        break;
    case CAM_CALIOC_G_READ:
        CAM_CALDB("[OV16880OTP] Read CMD offset %d length %d\n",
                  ptempbuf->u4Offset, ptempbuf->u4Length);
        i4RetValue = iReadData((u16)(ptempbuf->u4Offset),
                               ptempbuf->u4Length, pu1Params);
        CAM_CALDB("[OV16880OTP] After read first byte 0x%x\n", *pu1Params);
        break;
    default:
        CAM_CALDB("[OV16880OTP] No CMD\n");
        i4RetValue = -EPERM;
        break;
    }

    if (_IOC_READ & _IOC_DIR(a_u4Command)) {
        if (copy_to_user((u8 __user *)ptempbuf->pu1Params,
                         (u8 *)pu1Params, ptempbuf->u4Length)) {
            kfree(pBuff);
            kfree(pu1Params);
            CAM_CALDB("[OV16880OTP] ioctl copy to user failed\n");
            return -EFAULT;
        }
    }

    kfree(pBuff);
    kfree(pu1Params);
    return i4RetValue;
}

/* ------------------------------------------------------------------ */
/* open/release/fops                                                   */
/* ------------------------------------------------------------------ */
static int CAM_CAL_Open(struct inode *a_pstInode, struct file *a_pstFile)
{
    CAM_CALDB("[OV16880OTP] CAM_CAL_Open\n");
    spin_lock(&g_CAM_CALLock);
    if (g_u4Opened) {
        spin_unlock(&g_CAM_CALLock);
        CAM_CALDB("[OV16880OTP] Opened, return -EBUSY\n");
        return -EBUSY;
    } else {
        g_u4Opened = 1;
        atomic_set(&g_CAM_CALatomic, 0);
    }
    spin_unlock(&g_CAM_CALLock);
    mdelay(2);
    return 0;
}

static int CAM_CAL_Release(struct inode *a_pstInode, struct file *a_pstFile)
{
    spin_lock(&g_CAM_CALLock);
    g_u4Opened = 0;
    atomic_set(&g_CAM_CALatomic, 0);
    spin_unlock(&g_CAM_CALLock);
    return 0;
}

static const struct file_operations g_stCAM_CAL_fops = {
    .owner = THIS_MODULE,
    .open = CAM_CAL_Open,
    .release = CAM_CAL_Release,
#ifdef CONFIG_COMPAT
    .compat_ioctl = ov16880sunny_otp_Ioctl_Compat,
#endif
    .unlocked_ioctl = CAM_CAL_Ioctl
};

/* ------------------------------------------------------------------ */
/* char driver register                                                */
/* ------------------------------------------------------------------ */
inline static int RegisterCAM_CALCharDrv(void)
{
    struct device *CAM_CAL_device = NULL;
    int ret = 0;

#if CAM_CAL_DYNAMIC_ALLOCATE_DEVNO
    ret = alloc_chrdev_region(&g_CAM_CALdevno, 0, 1, g_otp_devname);
    if (ret) {
        CAM_CALDB("[OV16880OTP] Allocate device no failed: %d\n", ret);
        return -EAGAIN;
    }
#else
    ret = register_chrdev_region(g_CAM_CALdevno, 1, g_otp_devname);
    if (ret) {
        CAM_CALDB("[OV16880OTP] Register device no failed: %d\n", ret);
        return -EAGAIN;
    }
#endif

    g_pCAM_CAL_CharDrv = cdev_alloc();
    if (NULL == g_pCAM_CAL_CharDrv) {
        unregister_chrdev_region(g_CAM_CALdevno, 1);
        CAM_CALDB("[OV16880OTP] Allocate mem for kobject failed\n");
        return -ENOMEM;
    }

    cdev_init(g_pCAM_CAL_CharDrv, &g_stCAM_CAL_fops);
    g_pCAM_CAL_CharDrv->owner = THIS_MODULE;

    if (cdev_add(g_pCAM_CAL_CharDrv, g_CAM_CALdevno, 1)) {
        CAM_CALDB("[OV16880OTP] Attach file operation failed\n");
        unregister_chrdev_region(g_CAM_CALdevno, 1);
        return -EAGAIN;
    }

    CAM_CAL_class = class_create(THIS_MODULE, g_otp_devname);
    if (IS_ERR(CAM_CAL_class)) {
        ret = PTR_ERR(CAM_CAL_class);
        CAM_CALDB("Unable to create class, err = %d\n", ret);
        return ret;
    }

    CAM_CAL_device = device_create(CAM_CAL_class, NULL, g_CAM_CALdevno,
                                   NULL, g_otp_devname);
    if (IS_ERR(CAM_CAL_device)) {
        class_destroy(CAM_CAL_class);
        return PTR_ERR(CAM_CAL_device);
    }
    return 0;
}

void ov16880sunny_otp_set_devname(const char *name)
{
    if (name) {
        strncpy(g_otp_devname, name, sizeof(g_otp_devname) - 1);
        g_otp_devname[sizeof(g_otp_devname) - 1] = '\0';
        CAM_CALDB("[OV16880OTP] Device name set to: %s\n", g_otp_devname);
    }
}
EXPORT_SYMBOL(ov16880sunny_otp_set_devname);

inline static void UnregisterCAM_CALCharDrv(void)
{
    cdev_del(g_pCAM_CAL_CharDrv);
    unregister_chrdev_region(g_CAM_CALdevno, 1);
    device_destroy(CAM_CAL_class, g_CAM_CALdevno);
    class_destroy(CAM_CAL_class);
}

/* ------------------------------------------------------------------ */
/* I2C / platform driver                                               */
/* ------------------------------------------------------------------ */
static int CAM_CAL_i2c_probe(struct i2c_client *client,
                             const struct i2c_device_id *id)
{
    int i4RetValue = 0;
    CAM_CALDB("[OV16880OTP] Attach I2C\n");

    spin_lock(&g_CAM_CALLock);
    g_pstI2Cclient = client;
    g_pstI2Cclient->addr = EEPROM_READ_ID >> 1;
    spin_unlock(&g_CAM_CALLock);

    CAM_CALDB("[OV16880OTP] g_pstI2Cclient->addr = 0x%x\n",
              g_pstI2Cclient->addr);

    ov16880sunny_otp_set_devname("OV16880_SUNNY_OTP");

    i4RetValue = RegisterCAM_CALCharDrv();
    if (i4RetValue) {
        CAM_CALDB("[OV16880OTP] register char device failed!\n");
        return i4RetValue;
    }
    CAM_CALDB("[OV16880OTP] Attached!!\n");
    return 0;
}

static int CAM_CAL_i2c_remove(struct i2c_client *client) { return 0; }

static const struct i2c_device_id CAM_CAL_i2c_id[] = {
    {CAM_CAL_DRVNAME, 0}, {}
};

static struct i2c_driver CAM_CAL_i2c_driver = {
    .probe = CAM_CAL_i2c_probe,
    .remove = CAM_CAL_i2c_remove,
    .driver.name = CAM_CAL_DRVNAME,
    .id_table = CAM_CAL_i2c_id,
};

static int CAM_CAL_probe(struct platform_device *pdev)
{
    return i2c_add_driver(&CAM_CAL_i2c_driver);
}
static int CAM_CAL_remove(struct platform_device *pdev)
{
    i2c_del_driver(&CAM_CAL_i2c_driver);
    return 0;
}

static struct platform_driver g_stCAM_CAL_Driver = {
    .probe = CAM_CAL_probe,
    .remove = CAM_CAL_remove,
    .driver = {
        .name = CAM_CAL_DRVNAME,
        .owner = THIS_MODULE,
    }
};

static struct platform_device g_stCAM_CAL_Device = {
    .name = CAM_CAL_DRVNAME,
    .id = 0,
    .dev = {}
};

static int __init CAM_CAL_i2C_init(void)
{
    i2c_register_board_info(CAM_CAL_I2C_BUSNUM, &kd_cam_cal_dev, 1);
    if (platform_driver_register(&g_stCAM_CAL_Driver)) {
        CAM_CALDB("failed to register OV16880_SUNNY_OTP driver\n");
        return -ENODEV;
    }
    if (platform_device_register(&g_stCAM_CAL_Device)) {
        CAM_CALDB("failed to register OV16880_SUNNY_OTP driver, 2nd time\n");
        return -ENODEV;
    }
    return 0;
}

static void __exit CAM_CAL_i2C_exit(void)
{
    platform_driver_unregister(&g_stCAM_CAL_Driver);
}

module_init(CAM_CAL_i2C_init);
module_exit(CAM_CAL_i2C_exit);
MODULE_LICENSE("GPL");