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
#include <linux/timer.h>
#include <linux/jiffies.h>
#include <linux/fb.h>          /* fb_register_client / FB_EVENT_BLANK */

#include "tusb320.h"

#define K_EMERG     (1<<7)
#define K_ALET      (1<<6)
#define K_CRIT      (1<<5)
#define K_ERR       (1<<4)
#define K_WARNIN    (1<<3)
#define K_NOTICE    (1<<2)
#define K_INFO      (1<<1)
#define K_DEBUG     (1<<0)

#define tusb_printk(level, fmt, args...) do { \
        if (debug_level & level) { \
            pr_err("[TUSB320]" fmt, ## args); \
        } \
    } while (0)

extern int trigger_driver(int type, int stat, int dir);
#if defined(CONFIG_MTK_UART_USB_SWITCH)
extern void musb_uart_usb_switch(unsigned int portmode);
#endif

static u32 debug_level = 255;
static struct i2c_client *tusb_typec_client;
static void tusb320_dump_reg(void);

/* Период опроса I2C вместо IRQ (мс) */
#define TUSB320_POLL_MS 3000

/* Регистры TUSB320 */
#define TUSB320_REG_TYPE        0x08
#define TUSB320_REG_INTERRUPT   0x09
#define TUSB320_REG_MODE        0x0A

/* REG9[7:6] ATTACHED_STATE (по даташиту TI):
 *   0 = not attached
 *   1 = Attached.SRC  -> ПОРТ является Source -> МЫ = HOST (OTG)
 *   2 = Attached.SNK  -> ПОРТ является Sink   -> МЫ = DEVICE (зарядка)
 *   3 = Attached.Accessory
 */
#define ATTACHED_NONE   0
#define ATTACHED_SRC    1
#define ATTACHED_SNK    2
#define ATTACHED_ACC    3

#define REG9_INTERRUPT_STATUS  BIT(4)

static TUSB320reg_t tusb_registers;
static ConnectionState usbc_conn_state;
static ConnectionState lastusbc_conn_state;

/* Таймер опроса. Хранится статически, tusb320.h не трогаем. */
static struct timer_list tusb320_poll_timer;
static struct tusb320_typc *tusb320_typec_dev;

/* FB notifier: останавливаем таймер при погашенном экране */
static struct notifier_block tusb320_fb_notif;
/* Текущее состояние экрана: 1 = погашен, 0 = горит. По умолчанию горит. */
static int tusb320_screen_off;

int tusb320_read(unsigned char regAddr, unsigned char length, unsigned char *data);
int tusb320_write(unsigned char regAddr, unsigned char length, unsigned char *data);

const char *tusb320_reg_strings[] = {
    "regDeviceID0   ", "regDeviceID1   ", "regDeviceID2   ", "regDeviceID3   ",
    "regDeviceID4   ", "regDeviceID5   ", "regDeviceID6   ", "regDeviceID7   ",
    "regType        ", "regInterrupt   ", "regMode        ",
};

void tusb320_hw_init(void)
{
    tusb_printk(K_DEBUG, "%s\n", __func__);
    /* DRP задаётся пином PORT/NC на плате. MODE_SELECT не трогаем. */
    usbc_conn_state = Unattached;
    lastusbc_conn_state = Unattached;
}

/* -------- I2C -------- */
int tusb320_write(unsigned char regAddr, unsigned char length, unsigned char *data)
{
    int i, ret = 0;
    for (i = 0; i < length; i++)
        ret = tusb320_i2c_w_reg8(tusb_typec_client, regAddr + i, data[i]);
    return ret;
}

int tusb320_read(unsigned char regAddr, unsigned char length, unsigned char *data)
{
    int i, ret = 0;
    for (i = 0; i < length; i++)
        ret = tusb320_i2c_r_reg(tusb_typec_client, regAddr + i, &data[i]);
    return ret;
}

int tusb320_i2c_w_reg8(struct i2c_client *client, u8 addr, u8 var)
{
    char buffer[2];
    buffer[0] = addr;
    buffer[1] = var;
    return i2c_master_send(client, buffer, 2);
}

int tusb320_i2c_r_reg(struct i2c_client *client, u8 addr, u8 *var)
{
    int ret;
    ret = i2c_master_send(client, &addr, 1);
    if (ret < 0)
        return ret;
    return i2c_master_recv(client, var, 1);
}

/* -------- State machine -------- */

/* Возвращает новое состояние по значению REG9. Не трогает железо. */
static ConnectionState tusb320_decode_reg9(u8 reg9)
{
    u8 attached = (reg9 >> 6) & 0x3;

    tusb_printk(K_INFO, "REG9=0x%02x attached_state=%d orient=%d\n",
                reg9, attached, !!(reg9 & BIT(5)));

    switch (attached) {
    case ATTACHED_NONE:
        return Unattached;
    case ATTACHED_SRC:
        /* Порт = Source -> мы HOST (OTG). Используем enum AttachedSource. */
        return AttachedSource;
    case ATTACHED_SNK:
        /* Порт = Sink -> мы DEVICE (зарядка). Используем enum AttachedSink. */
        return AttachedSink;
    case ATTACHED_ACC: {
        u8 type_reg = 0;
        tusb320_read(TUSB320_REG_TYPE, 1, &type_reg);
        switch (tusb_registers.Type.ACCESSORY_CONNECTED) {
        case 4: return AudioAccessory;
        case 5: return AudioChargedThruAccessory;
        case 6:
        case 7: return DebugAccessory;
        default: return UnsupportedAccessory;
        }
    }
    default:
        return Unattached;
    }
}

void tusb320_eint_work(struct work_struct *data)
{
    struct tusb320_typc *typec = container_of(to_delayed_work(data), struct tusb320_typc, fsm_work);
    u8 reg9 = 0;
    u8 clear;
    ConnectionState new_state;

    mutex_lock(&typec->fsm_lock);

    if (tusb320_read(TUSB320_REG_INTERRUPT, 1, &reg9) < 0) {
        tusb_printk(K_ERR, "read REG9 failed\n");
        goto out;
    }

    new_state = tusb320_decode_reg9(reg9);

    /* Реагируем только на изменение состояния */
    if (new_state == usbc_conn_state) {
        tusb_printk(K_DEBUG, "state unchanged (%d), skip action\n", new_state);
        goto clear_irq;
    }

    lastusbc_conn_state = usbc_conn_state;
    usbc_conn_state = new_state;

    tusb_printk(K_INFO, "state %d -> %d\n", lastusbc_conn_state, usbc_conn_state);

    switch (usbc_conn_state) {
    case Unattached:
        /* Снимаем ОБА режима. Это ключ против залипания. */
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
        /* fall through */
    case AudioAccessory:
    case AudioChargedThruAccessory:
    case UnsupportedAccessory:
        tusb_printk(K_INFO, "accessory\n");
        break;

    case AttachedSource:
        /* REG9[7:6]=1, порт=Source, МЫ = HOST (OTG).
         * Пользователь подтвердил, что эта последовательность работает. */
        tusb_printk(K_INFO, "OTG: enabling HOST\n");
        trigger_driver(DEVICE_TYPE, DISABLE, DONT_CARE);
        msleep(50);
        trigger_driver(HOST_TYPE, ENABLE, DONT_CARE);
        break;

    case AttachedSink:
        /* REG9[7:6]=2, порт=Sink, МЫ = DEVICE (зарядка). */
        tusb_printk(K_INFO, "CHARGER: enabling DEVICE\n");
        trigger_driver(HOST_TYPE, DISABLE, DONT_CARE);
        msleep(50);
        trigger_driver(DEVICE_TYPE, ENABLE, DONT_CARE);
        break;

    default:
        break;
    }

clear_irq:
    /* Всегда пишем обратно с выставленным INTERRUPT_STATUS —
     * это снимает залипание INT_N, чтобы следующее событие снова вызвало IRQ.
     * При polling это безвредно, но оставляем как было. */
    clear = reg9 | REG9_INTERRUPT_STATUS;
    tusb320_write(TUSB320_REG_INTERRUPT, 1, &clear);

out:
    tusb320_dump_reg();
    /* Управление enable_irq/disable_irq удалено — IRQ больше не запрашивается. */
    mutex_unlock(&typec->fsm_lock);
}

/*
 * Callback таймера. Делает ровно то, что делал ISR (без disable_irq,
 * т.к. IRQ не используется): ставит fsm_work в очередь и перепланирует
 * себя через TUSB320_POLL_MS.
 */
static void tusb320_poll_timer_fn(unsigned long data)
{
    struct tusb320_typc *typec = (struct tusb320_typc *)data;

    if (!typec)
        return;

    schedule_delayed_work_on(WORK_CPU_UNBOUND, &typec->fsm_work, 0);
    mod_timer(&tusb320_poll_timer, jiffies + msecs_to_jiffies(TUSB320_POLL_MS));
}

/*
 * FB notifier: при погашенном экране таймер не перепланируем.
 * FB_EVENT_BLANK: blank != 0 -> экран погас; blank == 0 -> экран горит.
 */
static int tusb320_fb_notifier_callback(struct notifier_block *self,
                                        unsigned long event, void *data)
{
    struct fb_event *evdata = data;
    int *blank;

    if (event != FB_EVENT_BLANK || !evdata || !evdata->data)
        return 0;

    blank = evdata->data;

    if (*blank) {
        /* Экран погас — останавливаем таймер, драйвер «замолкает». */
        if (!tusb320_screen_off) {
            tusb320_screen_off = 1;
            del_timer_sync(&tusb320_poll_timer);
            tusb_printk(K_INFO, "screen off, polling timer stopped\n");
        }
    } else {
        /* Экран снова горит — возобновляем опрос раз в 3000 мс. */
        if (tusb320_screen_off) {
            tusb320_screen_off = 0;
            mod_timer(&tusb320_poll_timer,
                      jiffies + msecs_to_jiffies(TUSB320_POLL_MS));
            tusb_printk(K_INFO, "screen on, polling timer resumed\n");
        }
    }

    return 0;
}

/*
 * Раньше здесь запрашивался IRQ. Теперь — только инициализация
 * периодического таймера. Имя и сигнатура сохранены, чтобы probe
 * и внешние ссылки (если есть) не пришлось править.
 * IRQ не запрашиваем, поэтому тело request_irq закомментировано.
 */
int tusb320_eint_init(struct tusb320_typc *typec)
{
    int retval = 0;
    u32 ints[2] = { 0, 0 };
    struct device_node *node;
    unsigned int debounce, gpiopin;

    /* GPIO debounce оставляем — не мешает. */
    node = of_find_compatible_node(NULL, NULL, "mediatek,tusb320-eint");
    if (node) {
        of_property_read_u32_array(node, "debounce", ints, ARRAY_SIZE(ints));
        debounce = ints[1];
        gpiopin  = ints[0];
        tusb_printk(K_INFO, "gpiopin=%x debounce=%x\n", gpiopin, debounce);
        gpio_set_debounce(gpiopin, debounce);
    }

    /*
     * IRQ больше не регистрируем — источник событий теперь таймер.
     * Поле en_irq оставляем = 1, чтобы старый код в tusb320_eint_work
     * (если он где-то ещё есть) не пытался enable_irq на невыделенном IRQ.
     */
    typec->irqnum = 0;
    typec->en_irq = 1;

    /* Регистрируем FB notifier для отслеживания состояния экрана. */
    tusb320_fb_notif.notifier_call = tusb320_fb_notifier_callback;
    fb_register_client(&tusb320_fb_notif);

    /* Периодический опрос I2C раз в TUSB320_POLL_MS. */
    init_timer(&tusb320_poll_timer);
    tusb320_poll_timer.function = tusb320_poll_timer_fn;
    tusb320_poll_timer.data     = (unsigned long)typec;
    mod_timer(&tusb320_poll_timer, jiffies + msecs_to_jiffies(1));

    tusb_printk(K_INFO, "polling timer armed (%d ms)\n", TUSB320_POLL_MS);
    return retval;
}

/* -------- Debugfs -------- */
static int tusb320_debugfs_i2c_show(struct seq_file *s, void *unused)
{
    struct i2c_client *client = s->private;
    u8 val;
    int i, ret;

    for (i = 1; i < 0x0b; i++) {
        ret = tusb320_i2c_r_reg(client, i, &val);
        if (ret < 0)
            val = 0xFF;
        seq_printf(s, "[%02x]%-10s: %02x\n", i, tusb320_reg_strings[i], val);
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
    int input_addr = 0, input_val = 0;
    u8 addr, val;
    int ret;

    memset(buf, 0x00, sizeof(buf));
    if (copy_from_user(&buf, ubuf, min_t(size_t, sizeof(buf) - 1, count)))
        return -EFAULT;

    if (sscanf(buf, "a0x%x v0x%x", &input_addr, &input_val) == 2) {
        val  = input_val & 0xFF;
        addr = input_addr & 0xFF;
        if (addr == 0x01 || addr == 0x11 || addr == 0x12 ||
            (addr > 0x06 && addr < 0x0F) || addr > 0x13) {
            tusb_printk(K_ERR, "invalid addr=0x%x\n", addr);
            return count;
        }
        tusb320_i2c_w_reg8(client, addr, val);
        ret = tusb320_i2c_r_reg(client, addr, &val);
        tusb_printk(K_INFO, "write 0x%x=0x%x readback=0x%x\n", addr, input_val, val);
    }
    return count;
}

static const struct file_operations tusb320_debugfs_i2c_fops = {
    .open    = tusb320_debugfs_i2c_open,
    .write   = tusb320_debugfs_i2c_write,
    .read    = seq_read,
    .llseek  = seq_lseek,
    .release = single_release,
};

int tusb320_init_debugfs(struct tusb320_typc *typec)
{
    struct dentry *root, *file;
    int ret;

    root = debugfs_create_dir("tusb320", NULL);
    if (!root)
        return -ENOMEM;

    file = debugfs_create_file("i2c_rw", S_IRUGO | S_IWUSR, root,
                               typec->i2c_hd, &tusb320_debugfs_i2c_fops);
    if (!file) {
        ret = -ENOMEM;
        debugfs_remove_recursive(root);
        return ret;
    }
    return 0;
}

static void tusb320_dump_reg(void)
{
    struct i2c_client *client = tusb_typec_client;
    u8 val;
    int i, ret;

    for (i = 0; i < 0x0B; i++) {
        ret = tusb320_i2c_r_reg(client, i, &val);
        if (ret < 0)
            val = 0xFF;
        tusb_printk(K_INFO, "[%02x]%-10s:%02x\n", i, tusb320_reg_strings[i], val);
    }
}

static int tusb320_i2c_probe(struct i2c_client *client, const struct i2c_device_id *id)
{
    struct tusb320_typc *typec;

    tusb_printk(K_INFO, "probe addr=0x%x\n", client->addr);

    if (!i2c_check_functionality(client->adapter, I2C_FUNC_I2C)) {
        tusb_printk(K_ERR, "i2c functionality check fail\n");
        return -ENODEV;
    }

    tusb_typec_client = client;

    tusb320_read(regDeviceID0, 1, &tusb_registers.DeviceID.ID0);
    if (tusb_registers.DeviceID.ID0 != 0x30) {
        tusb_printk(K_ERR, "tusb320 not found\n");
        return -ENODEV;
    }

    typec = kzalloc(sizeof(*typec), GFP_KERNEL);
    if (!typec)
        return -ENOMEM;
    typec->i2c_hd = client;
    tusb320_typec_dev = typec;

    tusb320_hw_init();
    mutex_init(&typec->fsm_lock);
    INIT_DELAYED_WORK(&typec->fsm_work, tusb320_eint_work);

    tusb320_init_debugfs(typec);
    /* Внутри теперь не request_irq, а запуск таймера + FB notifier. */
    tusb320_eint_init(typec);

    /*
     * Первый запуск воркера не планируем отдельно — таймер через 1 мс
     * сам поставит fsm_work в очередь. Логика проверки в начале сохранена.
     */

    tusb_printk(K_INFO, "probe success\n");
    return 0;
}

static int tusb320_i2c_remove(struct i2c_client *client)
{
    fb_unregister_client(&tusb320_fb_notif);
    del_timer_sync(&tusb320_poll_timer);
    cancel_delayed_work_sync(&tusb320_typec_dev->fsm_work);
    return 0;
}

#define TUSB320_NAME "usb_type_c"

static const struct i2c_device_id usb_i2c_id[] = {
    { TUSB320_NAME, 0 },
    { }
};

#ifdef CONFIG_OF
static const struct of_device_id tusb320_of_match[] = {
    { .compatible = "mediatek,usb_type_c" },
    { },
};
#endif

struct i2c_driver tusb320_i2c_driver = {
    .probe   = tusb320_i2c_probe,
    .remove  = tusb320_i2c_remove,
    .driver = {
        .owner = THIS_MODULE,
        .name  = TUSB320_NAME,
#ifdef CONFIG_OF
        .of_match_table = tusb320_of_match,
#endif
    },
    .id_table = usb_i2c_id,
};

static int __init tusb320_init(void)
{
    int ret = i2c_add_driver(&tusb320_i2c_driver);
    if (ret)
        tusb_printk(K_ERR, "init failed\n");
    else
        tusb_printk(K_DEBUG, "init ok\n");
    return ret;
}

late_initcall(tusb320_init);