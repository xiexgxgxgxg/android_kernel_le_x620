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

#include <linux/gpio.h>

#include "tusb320.h"

#define K_EMERG	(1<<7)
#define K_QMU	(1<<7)
#define K_ALET		(1<<6)
#define K_CRIT		(1<<5)
#define K_WARNIN	(1<<3)
#define K_NOTICE	(1<<2)
#define K_ERR       (1 << 4)
#define K_INFO      (1 << 1)
#define K_DEBUG     (1 << 0)

#define tusb_printk(level, fmt, args...) do { \
		if (debug_level & level) { \
			pr_err("[TUSB320]" fmt, ## args); \
		} \
	} while (0)

#define SKIP_TIMER

static u32 debug_level = 255;
static struct i2c_client *tusb_typec_client;
static void tusb320_dump_reg(void);
#if defined(CONFIG_MTK_UART_USB_SWITCH)
extern void musb_uart_usb_switch(unsigned int portmode);
#endif
/* /////////////////////////////////////////////////////////////////////////// */
/* Variables accessible outside of the TUSB320 state machine */
/* /////////////////////////////////////////////////////////////////////////// */
static TUSB320reg_t tusb_registers;	/* Variable holding the current status of the TUSB320 registers */
static ConnectionState usbc_conn_state;	/* Variable indicating the current connection state */
static ConnectionState lastusbc_conn_state;

/* /////////////////////////////////////////////////////////////////////////// */
/* TUSB320 I2C Routines */
/* /////////////////////////////////////////////////////////////////////////// */
/* int tusb320_write(struct usbtypc *typec, unsigned char regAddr, unsigned char length, unsigned char* data) */
int tusb320_write(unsigned char regAddr, unsigned char length, unsigned char *data)
{
    int i, ret = 0;
    for (i = 0; i < length; i++) {
        ret = tusb320_i2c_w_reg8(tusb_typec_client, regAddr + i, data[i]);
        tusb_printk(K_INFO, "write reg[0x%02x] = 0x%02x (ret=%d)\n",
                    regAddr + i, data[i], ret);
    }
    return ret;
}

/* int tusb320_read(struct usbtypc *typec, unsigned char regAddr, unsigned char length, unsigned char* data) */
int tusb320_read(unsigned char regAddr, unsigned char length, unsigned char *data)
{
    int i, ret = 0;
    for (i = 0; i < length; i++) {
        ret = tusb320_i2c_r_reg(tusb_typec_client, regAddr + i, &data[i]);
        tusb_printk(K_INFO, "read reg[0x%02x] = 0x%02x (ret=%d)\n",
                    regAddr + i, data[i], ret);
    }
    return ret;
}

static void tusb320_check_type(u8 reg9)
{
    lastusbc_conn_state = usbc_conn_state;

    switch (reg9 >> 6) {
    case 0:
        usbc_conn_state = Unattached;
        break;
    case 1:
        usbc_conn_state = AttachedSource;
        break;
    case 2:
        usbc_conn_state = AttachedSink;
        break;
    case 3:
        tusb320_read(regType, 1, &tusb_registers.Type.byte);
        switch (tusb_registers.Type.ACCESSORY_CONNECTED) {
        case 0:
            usbc_conn_state = Unattached;
            break;
        case 4:
            usbc_conn_state = AudioAccessory;
            break;
        case 5:
            usbc_conn_state = AudioChargedThruAccessory;
            break;
        case 6:
        case 7:
            usbc_conn_state = DebugAccessory;
            break;
        default:
            usbc_conn_state = UnsupportedAccessory;
            break;
        }
        break;
    }

    tusb_printk(K_INFO, "type=%d (attached_state=%d)\n",
                usbc_conn_state, reg9 >> 6);
}

extern int x620_audio_mux(bool enable);
extern void x620_typec_accdet(bool inserted);
static bool analog_active;

void tusb320_eint_work(struct work_struct *data)
{
    struct tusb320_typc *typec = container_of(to_delayed_work(data),
                                              struct tusb320_typc, fsm_work);
    u8 reg9;
    u8 status;

    mutex_lock(&typec->fsm_lock);

    if (tusb320_read(regInterrupt, 1, &reg9) != 1) {
        mutex_unlock(&typec->fsm_lock);
        return;
    }
    tusb_printk(K_INFO, "interrupt 0x%02x, orient=%d\n",
                reg9, (reg9 >> 5) & 1);

    tusb320_check_type(reg9);

    if (analog_active && usbc_conn_state != AudioAccessory &&
        usbc_conn_state != AudioChargedThruAccessory) {
        x620_typec_accdet(false);
        if (x620_audio_mux(false))
            pr_err("X620: cannot restore USB mux\n");
        analog_active = false;
    }
    switch (usbc_conn_state) {
    case Unattached:
        trigger_driver(DEVICE_TYPE, DISABLE, DONT_CARE);
        trigger_driver(HOST_TYPE,   DISABLE, DONT_CARE);
#if defined(CONFIG_MTK_UART_USB_SWITCH)
        if (lastusbc_conn_state == DebugAccessory)
            musb_uart_usb_switch(0);
#endif
        tusb_printk(K_INFO, "detached\n");
        break;

    case DebugAccessory:
#if defined(CONFIG_MTK_UART_USB_SWITCH)
        musb_uart_usb_switch(1);
#endif
        tusb_printk(K_INFO, "debug accessory\n");
        break;

    case AudioAccessory:
    case AudioChargedThruAccessory:
        trigger_driver(HOST_TYPE, DISABLE, DONT_CARE);
        trigger_driver(DEVICE_TYPE, DISABLE, DONT_CARE);
        if (!analog_active && !x620_audio_mux(true)) {
            msleep(30);
            x620_typec_accdet(true);
            analog_active = true;
            pr_info("X620: Type-C analog audio connected\n");
        }
        break;
    case UnsupportedAccessory:
        tusb_printk(K_INFO, "accessory\n");
        break;

    case AttachedSource:
        trigger_driver(DEVICE_TYPE, DISABLE, DONT_CARE);
        msleep(50);
        trigger_driver(HOST_TYPE,   ENABLE,  DONT_CARE);
        tusb_printk(K_INFO, "OTG host enabled\n");
        break;

    case AttachedSink:
        trigger_driver(HOST_TYPE,   DISABLE, DONT_CARE);
        msleep(50);
        trigger_driver(DEVICE_TYPE, ENABLE,  DONT_CARE);
        tusb_printk(K_INFO, "device enabled\n");
        break;

    default:
        break;
    }

    tusb320_dump_reg();

    status = reg9 | 0x10;   /* BIT(4) INTERRUPT_STATUS — снимает INT_N */
    tusb320_write(regInterrupt, 1, &status);

    mutex_unlock(&typec->fsm_lock);
}

static irqreturn_t tusb320_eint_isr(int irqnum, void *data)
{
    struct tusb320_typc *typec = data;
    schedule_delayed_work_on(WORK_CPU_UNBOUND, &typec->fsm_work, 0);
    return IRQ_HANDLED;
}

int tusb320_eint_init(struct tusb320_typc *typec)
{
    struct device_node *node;
    u32 ints[2] = { 0, 0 };
    int ret;

    node = of_find_compatible_node(NULL, NULL, "mediatek,tusb320-eint");
    if (!node) {
        tusb_printk(K_ERR, "DTS node mediatek,tusb320-eint not found\n");
        return -ENODEV;
    }

    if (of_property_read_u32_array(node, "debounce", ints, ARRAY_SIZE(ints)) == 0)
        gpio_set_debounce(ints[0], ints[1]);

    typec->irqnum = irq_of_parse_and_map(node, 0);
    if (!typec->irqnum) {
        tusb_printk(K_ERR, "irq_of_parse_and_map failed\n");
        return -EINVAL;
    }

    ret = request_irq(typec->irqnum, tusb320_eint_isr, IRQF_TRIGGER_NONE,
                      "tusb320_int", typec);
    if (ret) {
        tusb_printk(K_ERR, "request_irq %d failed: %d\n", typec->irqnum, ret);
        typec->irqnum = 0;
        return ret;
    }

    tusb_printk(K_INFO, "irq %d registered\n", typec->irqnum);
    return 0;
}

int tusb320_i2c_w_reg8(struct i2c_client *client, u8 addr, u8 var)
{
	char buffer[2];

	buffer[0] = addr;
	buffer[1] = var;
	return i2c_master_send(client, buffer, 2);
}

int tusb320_i2c_r_reg(struct i2c_client *client, u8 addr, u8* var)
{
	int ret=0;

	ret = i2c_master_send(client, &addr, 1);
	ret = i2c_master_recv(client, var, 1);
	return ret;
}

const char *tusb320_reg_strings[] = {
	"regDeviceID0   ",	/* 0x00 */
	"regDeviceID1   ",	/* 0x01 */
	"regDeviceID2   ",	/* 0x02 */
	"regDeviceID3   ",	/* 0x03 */
	"regDeviceID4   ",	/* 0x04 */
	"regDeviceID5   ",	/* 0x05 */
	"regDeviceID6   ",	/* 0x06 */
	"regDeviceID7   ",	/* 0x07 */
	"regType      ",	/* 0x08 */
	"regInterrupt  ",	/* 0x09 */
	"regMode     ",	/* 0x0a */
};


static int tusb320_debugfs_i2c_show(struct seq_file *s, void *unused)
{
    struct i2c_client *client = s->private;
    u8 val;
    int i;

    for (i = 1; i < 0x0b; i++) {
        tusb320_i2c_r_reg(client, i, &val);
        seq_printf(s, "[%02x]%s: %02x\n", i, tusb320_reg_strings[i], val);
    }
    return 0;
}

static int tusb320_debugfs_i2c_open(struct inode *inode, struct file *file)
{
	return single_open(file, tusb320_debugfs_i2c_show, inode->i_private);
}

static ssize_t tusb320_debugfs_i2c_write(struct file *file,
					 const char __user *ubuf, size_t count, loff_t *ppos)
{
	struct seq_file *s = file->private_data;
	struct i2c_client *client = s->private;

	char buf[18];
	int input_addr = 0;
	int input_val = 0;
	u8  addr = 0;
	u8 val = 0;
	int ret = 0;

	memset(buf, 0x00, sizeof(buf));

	if (copy_from_user(&buf, ubuf, min_t(size_t, sizeof(buf) - 1, count)))
		return -EFAULT;

	tusb_printk(K_INFO, "%s %s\n", __func__, buf);

	if (sscanf(buf, "a0x%x v0x%x", &input_addr, &input_val) == 2) {
		val = input_val & 0xFF;
		addr = input_addr & 0xFF;
		if (addr == 0x01 || addr == 0x11 || addr == 0x12 || (addr > 0x06 && addr < 0x0F) || addr > 0x13) {
			tusb_printk(K_ERR, "%s invalid address=0x%x\n", __func__, addr);
			return count;
		}
		tusb_printk(K_INFO, "%s write address=0x%x, value=0x%x\n", __func__, addr, (int)val);
		tusb320_i2c_w_reg8(client, addr, val);
		ret = tusb320_i2c_r_reg(client, addr, &val);
		tusb_printk(K_INFO, "%s result=0x%x\n", __func__,(int) val);
	}

	return count;
}

static const struct file_operations tusb320_debugfs_i2c_fops = {
	.open = tusb320_debugfs_i2c_open,
	.write = tusb320_debugfs_i2c_write,
	.read = seq_read,
	.llseek = seq_lseek,
	.release = single_release,
};

int tusb320_init_debugfs(struct tusb320_typc *typec)
{
	struct dentry *root;
	struct dentry *file;
	int ret;

	root = debugfs_create_dir("tusb320", NULL);
	if (!root) {
		ret = -ENOMEM;
		goto err0;
	}

	file = debugfs_create_file("i2c_rw", S_IRUGO|S_IWUSR, root, typec->i2c_hd,
				   &tusb320_debugfs_i2c_fops);
	if (!file) {
		ret = -ENOMEM;
		goto err1;
	}

	return 0;

err1:
	debugfs_remove_recursive(root);

err0:
	return ret;
}

static void tusb320_dump_reg(void)
{
    u8 val;
    int i;

    for (i = 0; i < 0x0B; i++) {
        tusb320_i2c_r_reg(tusb_typec_client, i, &val);
        tusb_printk(K_INFO, "[%02x]%s: %02x\n", i, tusb320_reg_strings[i], val);
    }
}

static int tusb320_i2c_probe(struct i2c_client *client,
                             const struct i2c_device_id *id)
{
    struct tusb320_typc *typec;

    tusb_printk(K_INFO, "probe addr=0x%x\n", client->addr);

    if (!i2c_check_functionality(client->adapter, I2C_FUNC_I2C)) {
        tusb_printk(K_ERR, "i2c functionality check failed\n");
        return -ENODEV;
    }

    tusb_typec_client = client;

    tusb320_read(regDeviceID0, 1, &tusb_registers.DeviceID.ID0);
    if (tusb_registers.DeviceID.ID0 != 0x30) {
        tusb_printk(K_ERR, "tusb320 not found (ID0=0x%02x)\n",
                    tusb_registers.DeviceID.ID0);
        return -ENODEV;
    }

    typec = kzalloc(sizeof(*typec), GFP_KERNEL);
    if (!typec)
        return -ENOMEM;
    typec->i2c_hd = client;

    mutex_init(&typec->fsm_lock);
    INIT_DELAYED_WORK(&typec->fsm_work, tusb320_eint_work);

    usbc_conn_state = Unattached;
    lastusbc_conn_state = Unattached;

    tusb320_init_debugfs(typec);
    tusb320_eint_init(typec);

    /* Однократная проверка состояния при загрузке.
     * Задержка нужна, чтобы USB-контроллер успел зарегистрироваться. */
    schedule_delayed_work_on(WORK_CPU_UNBOUND, &typec->fsm_work,
                             msecs_to_jiffies(2000));

    tusb_printk(K_INFO, "probe success\n");
    return 0;
}

#define TUSB320_NAME "TUSB320"

static const struct i2c_device_id usb_i2c_id[] = {
		{TUSB320_NAME, 0},
		{}
	};

#ifdef CONFIG_OF
static const struct of_device_id tusb320_of_match[] = {
		{.compatible = "mediatek,usb_type_c"},
		{},
	};
#endif

struct i2c_driver tusb320_i2c_driver = {
	.probe = tusb320_i2c_probe,
	.driver = {
		.owner = THIS_MODULE,
		.name = TUSB320_NAME,
#ifdef CONFIG_OF
		.of_match_table = tusb320_of_match,
#endif
	},
	.id_table = usb_i2c_id,
};

static int __init tusb320_init(void)
{
	int ret = 0;

	if (i2c_add_driver(&tusb320_i2c_driver) != 0) {
		tusb_printk(K_ERR, "tusb320_init initialization failed!!\n");
		ret = -1;
	} else {
		tusb_printk(K_DEBUG, "tusb320_init initialization succeed!!\n");
	}
	return ret;
}

static void __exit tusb320_exit(void)
{

}
late_initcall(tusb320_init);
/*module_exit(tusb320_exit);*/
