/*
 * Imx230_otp_xyinya.c — Universal CAM_CAL driver for IMX230 OTP
 *
 * All internal symbols use "xyinya_" prefix to avoid collisions
 * with imx230_eeprom.c.
 *
 * Logging: printk(KERN_ERR ...) — visible in logcat as E/imx230otp_xyinya.
 */

#define CONFIG_MTK_I2C_EXTENSION
#include <linux/i2c.h>
#undef CONFIG_MTK_I2C_EXTENSION
#include <linux/module.h>
#include <linux/kernel.h>
#include <linux/platform_device.h>
#include <linux/delay.h>
#include <linux/cdev.h>
#include <linux/uaccess.h>
#include <linux/slab.h>
#include <linux/fs.h>
#include <linux/mutex.h>
#include <linux/dma-mapping.h>
#include "cam_cal.h"
#include "cam_cal_define.h"
#include "imx230otp.h"

#ifdef CONFIG_COMPAT
#include <linux/compat.h>
#endif

/* ---------- Logging ---------- */
#define XYINYA_TAG "imx230otp_xyinya"

#define XYINYA_LOG(fmt, arg...) \
    printk(KERN_ERR XYINYA_TAG ": " fmt, ##arg)

#define XYINYA_DBG(fmt, arg...) \
    printk(KERN_DEBUG XYINYA_TAG ": " fmt, ##arg)

/* ---------- Constants ---------- */
#define XYINYA_CAM_CAL_DRVNAME    "CAM_CAL_DRV"
#define XYINYA_OTP_DEVNAME_SUNNY  "IMX230_SUNNY_OTP"
#define XYINYA_OTP_DEVNAME_PRIMAX "IMX230_PRIMAX_OTP"

#define XYINYA_CAM_CAL_I2C_BUSNUM 2
#define XYINYA_OTP_SIZE           1152    /* 18 pages * 64 bytes */
#define XYINYA_OTP_PAGE_SIZE      64

/* IMX230 OTP registers (16-bit) */
#define XYINYA_OTP_CTRL        0x0A00
#define XYINYA_OTP_STATUS      0x0A01
#define XYINYA_OTP_PAGE_NUM    0x0A02
#define XYINYA_OTP_PAGE_START  0x0A04

#define XYINYA_OTP_STATUS_COMPLETE  1
#define XYINYA_OTP_STATUS_FAIL      5

/* ---------- Per-interface state ---------- */
struct xyinya_otp_iface {
    const char         *name;
    dev_t               devno;
    struct cdev         cdev;
    struct class       *class;
    struct device      *device;
    struct mutex        lock;
    bool                opened;
};

static struct xyinya_otp_iface g_xyinya_iface_sunny  = { .name = XYINYA_OTP_DEVNAME_SUNNY  };
static struct xyinya_otp_iface g_xyinya_iface_primax = { .name = XYINYA_OTP_DEVNAME_PRIMAX };

/* ---------- Shared OTP buffer ---------- */
static u8   g_xyinya_otp_buf[XYINYA_OTP_SIZE];
static bool g_xyinya_otp_valid = false;
static DEFINE_MUTEX(g_xyinya_otp_lock);

/* ---------- AF data ---------- */
int AF_Inf_pos = 0;
int AF_Macro_pos = 0;
EXPORT_SYMBOL(AF_Inf_pos);
EXPORT_SYMBOL(AF_Macro_pos);

/* ============================================================
 * Hex dump helper (for logcat)
 * ============================================================ */
static void xyinya_hexdump(const char *prefix, const u8 *buf, u32 len)
{
    char line[128];
    u32 i, j, n;

    for (i = 0; i < len; i += 16) {
        int pos = 0;
        n = min_t(u32, 16, len - i);
        pos += snprintf(line + pos, sizeof(line) - pos, "%s[%04x]:", prefix, i);
        for (j = 0; j < n; j++)
            pos += snprintf(line + pos, sizeof(line) - pos, " %02x", buf[i + j]);
        XYINYA_LOG("%s\n", line);
    }
}

/* ============================================================
 * Low-level I2C helpers (16-bit register address)
 * ============================================================ */

static int xyinya_i2c_read(struct i2c_client *client, u16 reg, u8 *buf, u16 len)
{
    struct i2c_msg msg[2];
    u8 reg_buf[2];
    int ret;

    reg_buf[0] = (u8)(reg >> 8);
    reg_buf[1] = (u8)(reg & 0xFF);

    msg[0].addr  = client->addr;
    msg[0].flags = 0;
    msg[0].len   = 2;
    msg[0].buf   = reg_buf;

    msg[1].addr  = client->addr;
    msg[1].flags = I2C_M_RD;
    msg[1].len   = len;
    msg[1].buf   = buf;

    ret = i2c_transfer(client->adapter, msg, 2);
    if (ret == 2)
        return 0;
    XYINYA_LOG("i2c_read reg=0x%04x len=%u failed ret=%d\n", reg, len, ret);
    return (ret < 0) ? ret : -EIO;
}

static int xyinya_i2c_write(struct i2c_client *client, u16 reg, u8 val)
{
    struct i2c_msg msg;
    u8 buf[3];
    int ret;

    buf[0] = (u8)(reg >> 8);
    buf[1] = (u8)(reg & 0xFF);
    buf[2] = val;

    msg.addr  = client->addr;
    msg.flags = 0;
    msg.len   = 3;
    msg.buf   = buf;

    ret = i2c_transfer(client->adapter, &msg, 1);
    if (ret == 1)
        return 0;
    XYINYA_LOG("i2c_write reg=0x%04x val=0x%02x failed ret=%d\n", reg, val, ret);
    return (ret < 0) ? ret : -EIO;
}

/* ============================================================
 * OTP reading (I2C)
 * ============================================================ */

static int xyinya_otp_read_raw(struct i2c_client *client, u8 *buf, u32 size)
{
    int ret;
    u32 page;
    u8 page_buf[XYINYA_OTP_PAGE_SIZE];
    u8 status;

    if (!client || !buf || size > XYINYA_OTP_SIZE)
        return -EINVAL;

    XYINYA_LOG("OTP read start: client=%p addr=0x%x size=%u\n",
               client, client->addr, size);

    ret = xyinya_i2c_write(client, XYINYA_OTP_CTRL, 1);
    if (ret) {
        XYINYA_LOG("OTP_CTRL write failed: %d\n", ret);
        return ret;
    }

    for (page = 0; page < 100; page++) {
        status = 0;
        ret = xyinya_i2c_read(client, XYINYA_OTP_STATUS, &status, 1);
        if (ret) {
            XYINYA_LOG("OTP_STATUS read failed: %d\n", ret);
            return ret;
        }
        if (status == XYINYA_OTP_STATUS_COMPLETE) {
            XYINYA_LOG("OTP status COMPLETE at try %u\n", page);
            break;
        }
        if (status == XYINYA_OTP_STATUS_FAIL) {
            XYINYA_LOG("OTP status FAIL (5)\n");
            return -EIO;
        }
        msleep(10);
    }
    if (page == 100) {
        XYINYA_LOG("OTP status TIMEOUT (last status=%u)\n", status);
        return -ETIMEDOUT;
    }

    for (page = 0; page < (size + XYINYA_OTP_PAGE_SIZE - 1) / XYINYA_OTP_PAGE_SIZE; page++) {
        u32 chunk = min_t(u32, XYINYA_OTP_PAGE_SIZE,
                          size - page * XYINYA_OTP_PAGE_SIZE);

        ret = xyinya_i2c_write(client, XYINYA_OTP_PAGE_NUM, (u8)page);
        if (ret) {
            XYINYA_LOG("OTP_PAGE_NUM write failed: %d\n", ret);
            return ret;
        }

        ret = xyinya_i2c_read(client, XYINYA_OTP_PAGE_START, page_buf, chunk);
        if (ret) {
            XYINYA_LOG("OTP page %u read failed: %d\n", page, ret);
            return ret;
        }

        memcpy(buf + page * XYINYA_OTP_PAGE_SIZE, page_buf, chunk);
    }

    XYINYA_LOG("OTP read OK, first 32 bytes:\n");
    xyinya_hexdump("OTP", buf, 32);

    return 0;
}

static int xyinya_otp_ensure_loaded(struct i2c_client *client)
{
    int ret = 0;

    mutex_lock(&g_xyinya_otp_lock);
    if (!g_xyinya_otp_valid) {
        ret = xyinya_otp_read_raw(client, g_xyinya_otp_buf, XYINYA_OTP_SIZE);
        if (ret == 0) {
            g_xyinya_otp_valid = true;
            AF_Inf_pos   = (g_xyinya_otp_buf[64] << 8) | g_xyinya_otp_buf[65];
            AF_Macro_pos = (g_xyinya_otp_buf[68] << 8) | g_xyinya_otp_buf[69];
            XYINYA_LOG("AF: Inf=%d, Macro=%d\n", AF_Inf_pos, AF_Macro_pos);
        } else {
            XYINYA_LOG("OTP read FAILED: %d\n", ret);
        }
    }
    mutex_unlock(&g_xyinya_otp_lock);
    return ret;
}

/* ---------- read/write by offset ---------- */
static int xyinya_iread_data(u32 offset, u32 length, u8 *out)
{
    if (!g_xyinya_otp_valid) {
        XYINYA_LOG("iReadData: OTP not loaded\n");
        return -ENODATA;
    }
    if (offset + length > XYINYA_OTP_SIZE) {
        XYINYA_LOG("iReadData out of range: off=0x%x len=%u total=%u\n",
                   offset, length, XYINYA_OTP_SIZE);
        return -EINVAL;
    }
    memcpy(out, g_xyinya_otp_buf + offset, length);
    XYINYA_LOG("iReadData: off=0x%x len=%u, first bytes:\n", offset, length);
    xyinya_hexdump("iReadData", out, min_t(u32, length, 32));
    return 0;
}

static int xyinya_iwrite_data(u32 offset, u32 length, u8 *in)
{
    XYINYA_LOG("iWriteData: off=0x%x len=%u (not implemented)\n", offset, length);
    return 0;
}

/* ============================================================
 * selective_read_region — called by cam_cal_drv.c
 * ============================================================ */

unsigned int imx230otp_selective_read_region(
    struct i2c_client *client,
    unsigned int addr,
    unsigned char *data,
    unsigned int size)
{
    XYINYA_LOG("selective_read_region: client=%p addr=0x%x size=%u\n",
               client, addr, size);

    if (!data || size == 0) {
        XYINYA_LOG("selective_read_region: invalid data/size\n");
        return 1;
    }

    if (xyinya_otp_ensure_loaded(client)) {
        XYINYA_LOG("selective_read_region: OTP load failed\n");
        return 1;
    }

    if (addr + size > XYINYA_OTP_SIZE) {
        XYINYA_LOG("selective_read_region: out of range addr=0x%x size=%u total=%u\n",
                   addr, size, XYINYA_OTP_SIZE);
        return 1;
    }

    memcpy(data, g_xyinya_otp_buf + addr, size);
    XYINYA_LOG("selective_read_region: OK, first bytes:\n");
    xyinya_hexdump("selread", data, min_t(u32, size, 32));
    return 0;
}
EXPORT_SYMBOL(imx230otp_selective_read_region);

/* ============================================================
 * compat ioctl
 * ============================================================ */

#ifdef CONFIG_COMPAT
static int xyinya_compat_put_cal_info_struct(
            COMPAT_stCAM_CAL_INFO_STRUCT __user *data32,
            stCAM_CAL_INFO_STRUCT __user *data)
{
    compat_uptr_t p;
    compat_uint_t i;
    int err;

    err  = get_user(i, &data->u4Offset);
    err |= put_user(i, &data32->u4Offset);
    err |= get_user(i, &data->u4Length);
    err |= put_user(i, &data32->u4Length);
    err |= get_user(i, &data->sensorID);
    err |= put_user(i, &data32->sensorID);
    err |= get_user(i, &data->deviceID);
    err |= put_user(i, &data32->deviceID);
    err |= get_user(p, (compat_uptr_t __user *)&data->pu1Params);
    err |= put_user(p, &data32->pu1Params);
    return err;
}

static int xyinya_compat_get_cal_info_struct(
            COMPAT_stCAM_CAL_INFO_STRUCT __user *data32,
            stCAM_CAL_INFO_STRUCT __user *data)
{
    compat_uptr_t p;
    compat_uint_t i;
    int err;

    err  = get_user(i, &data32->u4Offset);
    err |= put_user(i, &data->u4Offset);
    err |= get_user(i, &data32->u4Length);
    err |= put_user(i, &data->u4Length);
    err |= get_user(i, &data32->sensorID);
    err |= put_user(i, &data->sensorID);
    err |= get_user(i, &data32->deviceID);
    err |= put_user(i, &data->deviceID);
    err |= get_user(p, &data32->pu1Params);
    err |= put_user(compat_ptr(p), &data->pu1Params);
    return err;
}

static long xyinya_ioctl_compat(struct file *filp, unsigned int cmd, unsigned long arg)
{
    long ret;
    COMPAT_stCAM_CAL_INFO_STRUCT __user *data32;
    stCAM_CAL_INFO_STRUCT __user *data;
    int err;

    XYINYA_LOG("compat_ioctl: cmd=0x%x\n", cmd);

    if (!filp->f_op || !filp->f_op->unlocked_ioctl)
        return -ENOTTY;

    switch (cmd) {
    case COMPAT_CAM_CALIOC_G_READ:
        data32 = compat_ptr(arg);
        data = compat_alloc_user_space(sizeof(*data));
        if (!data)
            return -EFAULT;
        err = xyinya_compat_get_cal_info_struct(data32, data);
        if (err)
            return err;
        ret = filp->f_op->unlocked_ioctl(filp, CAM_CALIOC_G_READ,
                                         (unsigned long)data);
        err = xyinya_compat_put_cal_info_struct(data32, data);
        return ret;
    default:
        return -ENOIOCTLCMD;
    }
}
#endif

/* ============================================================
 * ioctl
 * ============================================================ */

static long xyinya_cam_cal_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
    int ret = 0;
    stCAM_CAL_INFO_STRUCT *pbuf = NULL;
    u8 *params = NULL;
    struct xyinya_otp_iface *iface = file->private_data;

    XYINYA_LOG("ioctl ENTER: iface=%s cmd=0x%x arg=0x%lx\n",
               iface ? iface->name : "?", cmd, arg);

    if (_IOC_NONE == _IOC_DIR(cmd)) {
        XYINYA_LOG("ioctl: _IOC_NONE, return -EINVAL\n");
        return -EINVAL;
    }

    pbuf = kmalloc(sizeof(*pbuf), GFP_KERNEL);
    if (!pbuf)
        return -ENOMEM;

    if (copy_from_user(pbuf, (void __user *)arg, sizeof(*pbuf))) {
        kfree(pbuf);
        XYINYA_LOG("ioctl: copy_from_user(pbuf) failed\n");
        return -EFAULT;
    }

    XYINYA_LOG("ioctl: u4Offset=%u u4Length=%u sensorID=0x%x deviceID=%u pu1Params=%p\n",
               pbuf->u4Offset, pbuf->u4Length, pbuf->sensorID,
               pbuf->deviceID, pbuf->pu1Params);

    params = kmalloc(pbuf->u4Length, GFP_KERNEL);
    if (!params) {
        kfree(pbuf);
        return -ENOMEM;
    }

    if (copy_from_user(params, pbuf->pu1Params, pbuf->u4Length)) {
        kfree(pbuf);
        kfree(params);
        XYINYA_LOG("ioctl: copy_from_user(params) failed\n");
        return -EFAULT;
    }

    switch (cmd) {
    case CAM_CALIOC_S_WRITE:
        ret = xyinya_iwrite_data(pbuf->u4Offset, pbuf->u4Length, params);
        break;
    case CAM_CALIOC_G_READ:
        ret = xyinya_iread_data(pbuf->u4Offset, pbuf->u4Length, params);
        break;
    default:
        XYINYA_LOG("ioctl: unknown cmd 0x%x\n", cmd);
        ret = -EPERM;
        break;
    }

    if ((_IOC_READ & _IOC_DIR(cmd)) && ret == 0) {
        if (copy_to_user(pbuf->pu1Params, params, pbuf->u4Length)) {
            kfree(pbuf);
            kfree(params);
            XYINYA_LOG("ioctl: copy_to_user failed\n");
            return -EFAULT;
        }
    }

    XYINYA_LOG("ioctl EXIT: ret=%d\n", ret);
    kfree(pbuf);
    kfree(params);
    return ret;
}

/* ============================================================
 * file_operations
 * ============================================================ */

static int xyinya_cam_cal_open(struct inode *inode, struct file *file)
{
    struct xyinya_otp_iface *iface =
        container_of(inode->i_cdev, struct xyinya_otp_iface, cdev);

    XYINYA_LOG("open: iface=%s\n", iface->name);

    mutex_lock(&iface->lock);
    if (iface->opened) {
        mutex_unlock(&iface->lock);
        XYINYA_LOG("open: %s busy\n", iface->name);
        return -EBUSY;
    }
    iface->opened = true;
    mutex_unlock(&iface->lock);

    file->private_data = iface;
    mdelay(2);
    XYINYA_LOG("open: %s OK\n", iface->name);
    return 0;
}

static int xyinya_cam_cal_release(struct inode *inode, struct file *file)
{
    struct xyinya_otp_iface *iface = file->private_data;

    XYINYA_LOG("release: iface=%s\n", iface ? iface->name : "?");

    if (iface) {
        mutex_lock(&iface->lock);
        iface->opened = false;
        mutex_unlock(&iface->lock);
    }
    return 0;
}

static const struct file_operations g_xyinya_cam_cal_fops = {
    .owner          = THIS_MODULE,
    .open           = xyinya_cam_cal_open,
    .release        = xyinya_cam_cal_release,
#ifdef CONFIG_COMPAT
    .compat_ioctl   = xyinya_ioctl_compat,
#endif
    .unlocked_ioctl = xyinya_cam_cal_ioctl,
};

/* ============================================================
 * per-interface registration
 * ============================================================ */

static int xyinya_otp_register_iface(struct xyinya_otp_iface *iface)
{
    int ret;

    mutex_init(&iface->lock);
    iface->opened = false;

    ret = alloc_chrdev_region(&iface->devno, 0, 1, iface->name);
    if (ret) {
        XYINYA_LOG("register %s: alloc_chrdev_region failed %d\n", iface->name, ret);
        return ret;
    }

    cdev_init(&iface->cdev, &g_xyinya_cam_cal_fops);
    iface->cdev.owner = THIS_MODULE;
    if (cdev_add(&iface->cdev, iface->devno, 1)) {
        XYINYA_LOG("register %s: cdev_add failed\n", iface->name);
        unregister_chrdev_region(iface->devno, 1);
        return -EAGAIN;
    }

    iface->class = class_create(THIS_MODULE, iface->name);
    if (IS_ERR(iface->class)) {
        ret = PTR_ERR(iface->class);
        XYINYA_LOG("register %s: class_create failed %d\n", iface->name, ret);
        cdev_del(&iface->cdev);
        unregister_chrdev_region(iface->devno, 1);
        return ret;
    }

    iface->device = device_create(iface->class, NULL, iface->devno,
                                  NULL, iface->name);
    if (IS_ERR(iface->device)) {
        ret = PTR_ERR(iface->device);
        XYINYA_LOG("register %s: device_create failed %d\n", iface->name, ret);
        class_destroy(iface->class);
        cdev_del(&iface->cdev);
        unregister_chrdev_region(iface->devno, 1);
        return ret;
    }

    XYINYA_LOG("register %s: OK major=%d minor=%d\n",
               iface->name, MAJOR(iface->devno), MINOR(iface->devno));
    return 0;
}

static void xyinya_otp_unregister_iface(struct xyinya_otp_iface *iface)
{
    if (iface->device)
        device_destroy(iface->class, iface->devno);
    if (iface->class)
        class_destroy(iface->class);
    cdev_del(&iface->cdev);
    unregister_chrdev_region(iface->devno, 1);
}

/* ============================================================
 * I2C driver
 * ============================================================ */

static struct i2c_client *g_xyinya_client;

static int xyinya_cam_cal_i2c_probe(struct i2c_client *client,
                                    const struct i2c_device_id *id)
{
    int ret;

    XYINYA_LOG("i2c_probe: client=%p addr=0x%x\n", client, client->addr);
    g_xyinya_client = client;

    /* NOTE: keep original addr; do NOT force 0x1A unless sure */
    /* client->addr = 0x1A; */

    ret = xyinya_otp_register_iface(&g_xyinya_iface_sunny);
    if (ret) {
        XYINYA_LOG("register %s failed\n", g_xyinya_iface_sunny.name);
        return ret;
    }

    ret = xyinya_otp_register_iface(&g_xyinya_iface_primax);
    if (ret) {
        XYINYA_LOG("register %s failed\n", g_xyinya_iface_primax.name);
        xyinya_otp_unregister_iface(&g_xyinya_iface_sunny);
        return ret;
    }

    XYINYA_LOG("i2c_probe: both interfaces registered\n");
    return 0;
}

static int xyinya_cam_cal_i2c_remove(struct i2c_client *client)
{
    XYINYA_LOG("i2c_remove\n");
    xyinya_otp_unregister_iface(&g_xyinya_iface_primax);
    xyinya_otp_unregister_iface(&g_xyinya_iface_sunny);
    return 0;
}

static const struct i2c_device_id xyinya_cam_cal_i2c_id[] = {
    { XYINYA_CAM_CAL_DRVNAME, 0 },
    { }
};

static struct i2c_driver xyinya_cam_cal_i2c_driver = {
    .probe    = xyinya_cam_cal_i2c_probe,
    .remove   = xyinya_cam_cal_i2c_remove,
    .driver   = {
        .name = XYINYA_CAM_CAL_DRVNAME,
    },
    .id_table = xyinya_cam_cal_i2c_id,
};

/* ============================================================
 * platform driver
 * ============================================================ */

static struct i2c_board_info __initdata g_xyinya_i2c_board_info = {
    I2C_BOARD_INFO(XYINYA_CAM_CAL_DRVNAME, 0x50), /* 7-bit addr for OTP */
};

static int xyinya_cam_cal_probe(struct platform_device *pdev)
{
    XYINYA_LOG("platform_probe\n");
    return i2c_add_driver(&xyinya_cam_cal_i2c_driver);
}

static int xyinya_cam_cal_remove(struct platform_device *pdev)
{
    XYINYA_LOG("platform_remove\n");
    i2c_del_driver(&xyinya_cam_cal_i2c_driver);
    return 0;
}

static struct platform_driver g_xyinya_plat_drv = {
    .probe  = xyinya_cam_cal_probe,
    .remove = xyinya_cam_cal_remove,
    .driver = {
        .name = XYINYA_CAM_CAL_DRVNAME,
        .owner = THIS_MODULE,
    },
};

static struct platform_device g_xyinya_plat_dev = {
    .name = XYINYA_CAM_CAL_DRVNAME,
    .id   = 0,
};

static int __init xyinya_cam_cal_init(void)
{
    XYINYA_LOG("init ENTER\n");

    i2c_register_board_info(XYINYA_CAM_CAL_I2C_BUSNUM,
                            &g_xyinya_i2c_board_info, 1);

    if (platform_driver_register(&g_xyinya_plat_drv)) {
        XYINYA_LOG("platform_driver_register failed\n");
        return -ENODEV;
    }

    if (platform_device_register(&g_xyinya_plat_dev)) {
        XYINYA_LOG("platform_device_register failed\n");
        platform_driver_unregister(&g_xyinya_plat_drv);
        return -ENODEV;
    }

    XYINYA_LOG("init OK\n");
    return 0;
}

static void __exit xyinya_cam_cal_exit(void)
{
    XYINYA_LOG("exit\n");
    platform_device_unregister(&g_xyinya_plat_dev);
    platform_driver_unregister(&g_xyinya_plat_drv);
}

module_init(xyinya_cam_cal_init);
module_exit(xyinya_cam_cal_exit);

MODULE_DESCRIPTION("IMX230 OTP CAM_CAL driver (universal, xyinya, verbose)");
MODULE_AUTHOR("Reconstructed");
MODULE_LICENSE("GPL");