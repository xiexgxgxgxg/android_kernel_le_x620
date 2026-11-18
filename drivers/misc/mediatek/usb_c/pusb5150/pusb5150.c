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
#include "pusb5150.h"

#define K_ERR       (1 << 4)
#define K_INFO      (1 << 1)
#define K_DEBUG     (1 << 0)

#define pusb_printk(level, fmt, args...) do { \
		if (debug_level & level) { \
			pr_err("[PUSB5150] " fmt, ## args); \
		} \
	} while (0)

static u32 debug_level = 255;
static struct i2c_client *pusb_typec_client;
static PusbConnectionState usbc_conn_state;
static PusbConnectionState lastusbc_conn_state;

/* Флаг блокировки: если чип не ответил один раз — больше никогда не пробуем */
static bool pusb_chip_absent;
static struct i2c_driver pusb5150_i2c_driver;

static void pusb5150_self_unregister_fn(struct work_struct *work)
{
	pusb_printk(K_ERR, "chip absent, unregistering driver permanently\n");
	i2c_del_driver(&pusb5150_i2c_driver);
}
static DECLARE_WORK(pusb_unregister_work, pusb5150_self_unregister_fn);

#if defined(CONFIG_MTK_UART_USB_SWITCH)
extern void musb_uart_usb_switch(unsigned int portmode);
#endif

static int pusb5150_i2c_w_reg8(struct i2c_client *client, u8 addr, u8 val)
{
	char buffer;

	if (pusb_chip_absent || !client)
		return -ENODEV;

	buffer = addr;
	buffer = val;
	return i2c_master_send(client, buffer, 2);
}

static int pusb5150_i2c_r_reg(struct i2c_client *client, u8 addr, u8 *val)
{
	int ret;

	if (pusb_chip_absent || !client)
		return -ENODEV;

	ret = i2c_master_send(client, &addr, 1);
	if (ret < 0)
		return ret;
	return i2c_master_recv(client, val, 1);
}

static void pusb5150_dump_reg(void)
{
	u8 val = 0;
	u8 regs[] = { 0x01, 0x02, 0x03, 0x04, 0x09, 0x0A };
	int i;

	for (i = 0; i < ARRAY_SIZE(regs); i++) {
		if (pusb5150_i2c_r_reg(pusb_typec_client, regs[i], &val) < 0)
			return;
		pusb_printk(K_INFO, "reg[0x%02x] = 0x%02x\n", regs[i], val);
	}
}

static void pusb5150_check_type(u8 reg_int, u8 reg_status)
{
	u8 port_type = (reg_status & PUSB_ATTACH_PORT_MASK) >> PUSB_ATTACH_PORT_SHIFT;

	lastusbc_conn_state = usbc_conn_state;

	if ((reg_int & PUSB_INT_DETACH) && !(reg_int & PUSB_INT_ATTACH)) {
		usbc_conn_state = PUSB_STATE_UNATTACHED;
		return;
	}

	switch (port_type) {
	case PUSB_PORT_STANDBY:
		usbc_conn_state = PUSB_STATE_UNATTACHED;
		break;
	case PUSB_PORT_DEVICE:
		usbc_conn_state = PUSB_STATE_ATTACHED_SINK;
		break;
	case PUSB_PORT_HOST:
		usbc_conn_state = PUSB_STATE_ATTACHED_SOURCE;
		break;
	case PUSB_PORT_AUDIO_ACC:
		usbc_conn_state = PUSB_STATE_AUDIO_ACCESSORY;
		break;
	case PUSB_PORT_DEBUG_ACC:
		usbc_conn_state = PUSB_STATE_DEBUG_ACCESSORY;
		break;
	default:
		usbc_conn_state = PUSB_STATE_UNSUPPORTED;
		break;
	}

	pusb_printk(K_INFO, "state=%d (port_type=%d, cc_pol=%d)\n",
		    usbc_conn_state, port_type, reg_status & PUSB_CC_POLARITY_MASK);
}

static void pusb5150_eint_work(struct work_struct *data)
{
	struct pusb5150_typc *typec = container_of(to_delayed_work(data),
						   struct pusb5150_typc, fsm_work);
	u8 reg_int = 0;
	u8 reg_status = 0;

	if (pusb_chip_absent)
		return;

	mutex_lock(&typec->fsm_lock);

	if (pusb5150_i2c_r_reg(pusb_typec_client, PUSB_REG_INT, &reg_int) < 0 ||
	    pusb5150_i2c_r_reg(pusb_typec_client, PUSB_REG_CC_STATUS, &reg_status) < 0) {
		pusb_printk(K_ERR, "I2C read error in workqueue, aborting\n");
		mutex_unlock(&typec->fsm_lock);
		return;
	}

	pusb_printk(K_INFO, "int=0x%02x, status=0x%02x\n", reg_int, reg_status);

	pusb5150_check_type(reg_int, reg_status);

	switch (usbc_conn_state) {
	case PUSB_STATE_UNATTACHED:
		trigger_driver(DEVICE_TYPE, DISABLE, DONT_CARE);
		trigger_driver(HOST_TYPE,   DISABLE, DONT_CARE);
#if defined(CONFIG_MTK_UART_USB_SWITCH)
		if (lastusbc_conn_state == PUSB_STATE_DEBUG_ACCESSORY)
			musb_uart_usb_switch(0);
#endif
		pusb_printk(K_INFO, "detached\n");
		break;

	case PUSB_STATE_DEBUG_ACCESSORY:
#if defined(CONFIG_MTK_UART_USB_SWITCH)
		musb_uart_usb_switch(1);
#endif
		pusb_printk(K_INFO, "debug accessory\n");
		break;

	case PUSB_STATE_AUDIO_ACCESSORY:
		trigger_driver(DEVICE_TYPE, DISABLE, DONT_CARE);
		msleep(50);
		trigger_driver(HOST_TYPE,   ENABLE,  DONT_CARE);
		pusb_printk(K_INFO, "Audio accessory: switched to HOST mode\n");
		break;

	case PUSB_STATE_ATTACHED_SOURCE:
		trigger_driver(DEVICE_TYPE, DISABLE, DONT_CARE);
		msleep(50);
		trigger_driver(HOST_TYPE,   ENABLE,  DONT_CARE);
		pusb_printk(K_INFO, "OTG host enabled\n");
		break;

	case PUSB_STATE_ATTACHED_SINK:
		trigger_driver(HOST_TYPE,   DISABLE, DONT_CARE);
		msleep(50);
		trigger_driver(DEVICE_TYPE, ENABLE,  DONT_CARE);
		pusb_printk(K_INFO, "device enabled\n");
		break;

	case PUSB_STATE_UNSUPPORTED:
	default:
		pusb_printk(K_INFO, "unsupported accessory\n");
		break;
	}

	pusb5150_dump_reg();

	mutex_unlock(&typec->fsm_lock);
}

static irqreturn_t pusb5150_eint_isr(int irqnum, void *data)
{
	struct pusb5150_typc *typec = data;

	if (pusb_chip_absent)
		return IRQ_NONE;

	schedule_delayed_work_on(WORK_CPU_UNBOUND, &typec->fsm_work, 0);
	return IRQ_HANDLED;
}

static int pusb5150_eint_init(struct pusb5150_typc *typec)
{
	struct device_node *node;
	u32 ints = { 0, 0 };
	int ret;

	node = of_find_compatible_node(NULL, NULL, "mediatek,tusb320-eint");
	if (!node) {
		pusb_printk(K_ERR, "DTS node mediatek,tusb320-eint not found\n");
		return -ENODEV;
	}

	if (of_property_read_u32_array(node, "debounce", ints, ARRAY_SIZE(ints)) == 0)
		gpio_set_debounce(ints, ints);

	typec->irqnum = irq_of_parse_and_map(node, 0);
	if (!typec->irqnum) {
		pusb_printk(K_ERR, "irq_of_parse_and_map failed\n");
		return -EINVAL;
	}

	ret = request_irq(typec->irqnum, pusb5150_eint_isr, IRQF_TRIGGER_NONE,
			  "pusb5150_int", typec);
	if (ret) {
		pusb_printk(K_ERR, "request_irq %d failed: %d\n", typec->irqnum, ret);
		typec->irqnum = 0;
		return ret;
	}

	pusb_printk(K_INFO, "irq %d registered\n", typec->irqnum);
	return 0;
}

static int pusb5150_debugfs_i2c_show(struct seq_file *s, void *unused)
{
	struct i2c_client *client = s->private;
	u8 val;
	int i;

	for (i = 1; i <= 0x10; i++) {
		pusb5150_i2c_r_reg(client, i, &val);
		seq_printf(s, "reg[0x%02x]: 0x%02x\n", i, val);
	}
	return 0;
}

static int pusb5150_debugfs_i2c_open(struct inode *inode, struct file *file)
{
	return single_open(file, pusb5150_debugfs_i2c_show, inode->i_private);
}

static ssize_t pusb5150_debugfs_i2c_write(struct file *file,
					  const char __user *ubuf, size_t count, loff_t *ppos)
{
	struct seq_file *s = file->private_data;
	struct i2c_client *client = s->private;
	char buf;
	int input_addr = 0, input_val = 0;
	u8 addr = 0, val = 0;

	memset(buf, 0x00, sizeof(buf));
	if (copy_from_user(&buf, ubuf, min_t(size_t, sizeof(buf) - 1, count)))
		return -EFAULT;

	if (sscanf(buf, "a0x%x v0x%x", &input_addr, &input_val) == 2) {
		addr = input_addr & 0xFF;
		val = input_val & 0xFF;
		pusb5150_i2c_w_reg8(client, addr, val);
		pusb5150_i2c_r_reg(client, addr, &val);
		pusb_printk(K_INFO, "write [0x%02x] -> result=0x%02x\n", addr, val);
	}

	return count;
}

static const struct file_operations pusb5150_debugfs_i2c_fops = {
	.open = pusb5150_debugfs_i2c_open,
	.write = pusb5150_debugfs_i2c_write,
	.read = seq_read,
	.llseek = seq_lseek,
	.release = single_release,
};

static int pusb5150_init_debugfs(struct pusb5150_typc *typec)
{
	struct dentry *root;
	struct dentry *file;

	root = debugfs_create_dir("pusb5150", NULL);
	if (!root)
		return -ENOMEM;

	file = debugfs_create_file("i2c_rw", S_IRUGO | S_IWUSR, root, typec->i2c_hd,
				   &pusb5150_debugfs_i2c_fops);
	if (!file) {
		debugfs_remove_recursive(root);
		return -ENOMEM;
	}

	return 0;
}

static void pusb5150_disable_and_kill(void)
{
	pusb_chip_absent = true;
	pusb_typec_client = NULL;
	schedule_work(&pusb_unregister_work);
}

static int pusb5150_i2c_probe(struct i2c_client *client,
			      const struct i2c_device_id *id)
{
	struct pusb5150_typc *typec;
	u8 dev_id = 0;
	u8 ctrl = 0;
	int ret;

	/* Если ранее чип уже не ответил — сразу выходим без обращений к I2C */
	if (pusb_chip_absent)
		return -ENODEV;

	pusb_printk(K_INFO, "probe addr=0x%x\n", client->addr);

	if (!i2c_check_functionality(client->adapter, I2C_FUNC_I2C)) {
		pusb_printk(K_ERR, "i2c functionality check failed\n");
		pusb5150_disable_and_kill();
		return -ENODEV;
	}

	/* Прямая проверка ответа чипа по I2C до выделения ресурсов и регистрации IRQ */
	ret = pusb5150_i2c_r_reg(client, PUSB_REG_DEV_ID, &dev_id);
	if (ret < 0) {
		pusb_printk(K_ERR, "chip did not respond on I2C (ret=%d), disabling driver\n", ret);
		pusb5150_disable_and_kill();
		return -ENODEV;
	}

	if (dev_id != 0x18 && dev_id != 0x00) {
		pusb_printk(K_ERR, "unknown chip ID=0x%02x, disabling driver\n", dev_id);
		pusb5150_disable_and_kill();
		return -ENODEV;
	}

	pusb_typec_client = client;

	typec = kzalloc(sizeof(*typec), GFP_KERNEL);
	if (!typec)
		return -ENOMEM;
	typec->i2c_hd = client;
	i2c_set_clientdata(client, typec);

	mutex_init(&typec->fsm_lock);
	INIT_DELAYED_WORK(&typec->fsm_work, pusb5150_eint_work);

	usbc_conn_state = PUSB_STATE_UNATTACHED;
	lastusbc_conn_state = PUSB_STATE_UNATTACHED;

	/* Настраиваем режим DRP и разрешаем прерывания */
	ctrl = PUSB_MODE_DRP;
	if (pusb5150_i2c_w_reg8(client, PUSB_REG_CONTROL, ctrl) < 0) {
		pusb_printk(K_ERR, "failed to write control reg, disabling driver\n");
		kfree(typec);
		pusb5150_disable_and_kill();
		return -ENODEV;
	}

	if (pusb5150_eint_init(typec) < 0) {
		kfree(typec);
		pusb5150_disable_and_kill();
		return -ENODEV;
	}

	pusb5150_init_debugfs(typec);

	schedule_delayed_work_on(WORK_CPU_UNBOUND, &typec->fsm_work,
				 msecs_to_jiffies(2000));

	pusb_printk(K_INFO, "probe success (ID=0x%02x)\n", dev_id);
	return 0;
}

#define PUSB5150_NAME "PUSB5150"

static const struct i2c_device_id pusb5150_i2c_id[] = {
	{ PUSB5150_NAME, 0 },
	{}
};

#ifdef CONFIG_OF
static const struct of_device_id pusb5150_of_match[] = {
{ .compatible = "mediatek,usb_type_c" },
{},
};
#endif
static struct i2c_driver pusb5150_i2c_driver = {
.probe = pusb5150_i2c_probe,
.driver = {
.owner = THIS_MODULE,
.name = PUSB5150_NAME,
#ifdef CONFIG_OF
.of_match_table = pusb5150_of_match,
#endif
},
.id_table = pusb5150_i2c_id,
};
static int __init pusb5150_init(void)
{
if (i2c_add_driver(&pusb5150_i2c_driver) != 0) {
pusb_printk(K_ERR, "pusb5150_init failed\n");
return -1;
}
return 0;
}
static void __exit pusb5150_exit(void)
{
i2c_del_driver(&pusb5150_i2c_driver);
}
late_initcall(pusb5150_init);
# этот драйвер сделан полностью на вере в бога и в deepseek api. Он не проверялся.