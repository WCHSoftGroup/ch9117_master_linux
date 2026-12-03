#include <linux/module.h>
#include <linux/kernel.h>
#include <linux/version.h>
#include <linux/slab.h>
#include <linux/delay.h>
#include <linux/jiffies.h>
#include <linux/mutex.h>
#include <linux/string.h>
#include <linux/gpio/driver.h>
#include <linux/pinctrl/pinconf-generic.h>
#include <linux/irq.h>
#include <linux/interrupt.h>
#include <linux/workqueue.h>
#include <linux/spinlock.h>
#include <linux/bitops.h>

#include "ch9117_usb.h"

#define CH9117_GPIO_INTERFACE         1
#define CH9117_GPIO_CTRL_TIMEOUT_MS   1000
#define CH9117_GPIO_CONFIG_TIMEOUT_MS 3000

#define CH9117_GPIO_EN         BIT(7)
#define CH9117_GPIO_INT        BIT(6)
#define CH9117_GPIO_TRIG_MASK  GENMASK(5, 4)
#define CH9117_GPIO_TRIG_SHIFT 4
#define CH9117_GPIO_CS_FLAG    BIT(3)
#define CH9117_GPIO_PUEN       BIT(2)
#define CH9117_GPIO_DIR        BIT(1) /* 0: input, 1: output */
#define CH9117_GPIO_OUTDR      BIT(0) /* Output level; selects pull-up/pull-down when input */

#define CH9117_GPIO_TRIG_FALLING 0
#define CH9117_GPIO_TRIG_RISING  1
#define CH9117_GPIO_TRIG_BOTH    2

static int ch9117_gpio_control_msg(struct ch9117_usb_dev *ch9117_usb, bool in, u8 request,
                                   void *data, u16 len)
{
    struct device *dev = &ch9117_usb->intf->dev;
    unsigned int pipe;
    u8 *buf = NULL;
    int ret;

    DRV_DEBUG(dev, "%s: %s req=0x%02x len=%u\n", __func__, in ? "IN" : "OUT", request, len);

    if (READ_ONCE(ch9117_usb->disconnected))
        return -ENODEV;

    if (len) {
        buf = kmalloc(len, GFP_KERNEL);
        if (!buf)
            return -ENOMEM;

        if (!in)
            memcpy(buf, data, len);
    }

    pipe = in ? usb_rcvctrlpipe(ch9117_usb->udev, 0) : usb_sndctrlpipe(ch9117_usb->udev, 0);

    ret = usb_control_msg(ch9117_usb->udev, pipe, request,
                          (in ? USB_DIR_IN : USB_DIR_OUT) | USB_TYPE_CLASS |
                              USB_RECIP_INTERFACE,
                          0, CH9117_GPIO_INTERFACE, buf, len, CH9117_GPIO_CTRL_TIMEOUT_MS);
    if (ret < 0)
        goto out;

    if (ret != len) {
        ret = -EIO;
        goto out;
    }

    if (in && len && data)
        memcpy(data, buf, len);

    ret = 0;
out:
    kfree(buf);
    return ret;
}

int ch9117_gpio_read_param(struct ch9117_usb_dev *ch9117_usb, u8 param[CH9117_GPIO_PARAM_LEN])
{
    int ret;

    DRV_DEBUG(&ch9117_usb->intf->dev, "%s\n", __func__);

    ret = ch9117_gpio_control_msg(ch9117_usb, true, CH9117_GPIO_REQ_GET_PARAM, param,
                                  CH9117_GPIO_PARAM_LEN);
    if (ret)
        return ret;

    DRV_DEBUG_HEXDUMP("GPIO_PARAM read: ", DUMP_PREFIX_NONE, CH9117_GPIO_PARAM_LEN, 1, param,
                      CH9117_GPIO_PARAM_LEN, false);
    return 0;
}

int ch9117_gpio_write_param(struct ch9117_usb_dev *ch9117_usb,
                            const u8 param[CH9117_GPIO_PARAM_LEN])
{
    u8 buf[CH9117_GPIO_PARAM_LEN];

    DRV_DEBUG(&ch9117_usb->intf->dev, "%s\n", __func__);
    DRV_DEBUG_HEXDUMP("GPIO_PARAM write: ", DUMP_PREFIX_NONE, CH9117_GPIO_PARAM_LEN, 1, param,
                      CH9117_GPIO_PARAM_LEN, false);

    memcpy(buf, param, CH9117_GPIO_PARAM_LEN);
    buf[0] = CH9117_GPIO_PARAM_LEN;

    return ch9117_gpio_control_msg(ch9117_usb, false, CH9117_GPIO_REQ_SET_PARAM, buf,
                                   CH9117_GPIO_PARAM_LEN);
}

static int ch9117_gpio_write_param_wait(struct ch9117_usb_dev *ch9117_usb,
                                        const u8 param[CH9117_GPIO_PARAM_LEN],
                                        unsigned int offset)
{
    struct ch9117_gpio *gpio = &ch9117_usb->gpio;
    unsigned long timeout;
    int ret;

    DRV_DEBUG(&ch9117_usb->intf->dev, "%s GPIO%u\n", __func__, offset);

    reinit_completion(&gpio->config_done);
    gpio->config_status = -1;

    ret = ch9117_gpio_write_param(ch9117_usb, param);
    if (ret) {
        dev_err(&ch9117_usb->intf->dev, "GPIO%d SET_GPIO failed: %d\n", offset, ret);
        return ret;
    }

    timeout = wait_for_completion_timeout(&gpio->config_done,
                                          msecs_to_jiffies(CH9117_GPIO_CONFIG_TIMEOUT_MS));
    if (!timeout) {
        dev_err(&ch9117_usb->intf->dev, "GPIO%d config notification timeout\n", offset);
        return -ETIMEDOUT;
    }

    if (gpio->config_status != 0) {
        dev_err(&ch9117_usb->intf->dev, "GPIO%d config failed, status=%d\n", offset,
                gpio->config_status);
        return -EIO;
    }

    return 0;
}

static int ch9117_gpio_request(struct gpio_chip *chip, unsigned int offset)
{
    struct ch9117_usb_dev *ch9117_usb = gpiochip_get_data(chip);
    u8 param[CH9117_GPIO_PARAM_LEN];
    int ret;

    DRV_DEBUG(&ch9117_usb->intf->dev, "%s GPIO%d\n", __func__, offset);

    mutex_lock(&ch9117_usb->io_mutex);
    ret = ch9117_gpio_read_param(ch9117_usb, param);
    if (ret) {
        mutex_unlock(&ch9117_usb->io_mutex);
        return ret;
    }

    param[0] = CH9117_GPIO_PARAM_LEN;
    param[1 + offset] |= CH9117_GPIO_EN;

    if ((offset == 7 || offset == 8 || offset == 9) &&
        (param[1 + offset] & CH9117_GPIO_CS_FLAG)) {
        dev_err(&ch9117_usb->intf->dev, "GPIO%d is used as SPI CS, cannot request\n", offset);
        mutex_unlock(&ch9117_usb->io_mutex);
        return -EBUSY;
    }

    param[1 + offset] &= ~CH9117_GPIO_CS_FLAG;

    ret = ch9117_gpio_write_param_wait(ch9117_usb, param, offset);
    if (!ret)
        DRV_DEBUG(&ch9117_usb->intf->dev, "GPIO%u config success\n", offset);
    else
        DRV_DEBUG(&ch9117_usb->intf->dev, "GPIO%u request failed: %d\n", offset, ret);

    mutex_unlock(&ch9117_usb->io_mutex);
    return ret;
}

static void ch9117_gpio_free(struct gpio_chip *chip, unsigned int offset)
{
    struct ch9117_usb_dev *ch9117_usb = gpiochip_get_data(chip);

    DRV_DEBUG(&ch9117_usb->intf->dev, "%s GPIO%d\n", __func__, offset);
}

static int ch9117_gpio_get_direction(struct gpio_chip *chip, unsigned int offset)
{
    struct ch9117_usb_dev *ch9117_usb = gpiochip_get_data(chip);
    u8 param[CH9117_GPIO_PARAM_LEN];
    int dir, ret;

    DRV_DEBUG(&ch9117_usb->intf->dev, "%s GPIO%u\n", __func__, offset);

    if (offset >= chip->ngpio)
        return -EINVAL;

    mutex_lock(&ch9117_usb->io_mutex);
    ret = ch9117_gpio_read_param(ch9117_usb, param);
    mutex_unlock(&ch9117_usb->io_mutex);
    if (ret)
        return ret;

    dir = (param[1 + offset] & CH9117_GPIO_DIR) ? GPIO_LINE_DIRECTION_OUT
                                                : GPIO_LINE_DIRECTION_IN;
    DRV_DEBUG(&ch9117_usb->intf->dev, "%s GPIO%u = %s\n", __func__, offset,
              dir == GPIO_LINE_DIRECTION_OUT ? "out" : "in");

    return dir;
}

static int ch9117_gpio_direction_input(struct gpio_chip *chip, unsigned int offset)
{
    struct ch9117_usb_dev *ch9117_usb = gpiochip_get_data(chip);
    u8 param[CH9117_GPIO_PARAM_LEN];
    int ret;

    DRV_DEBUG(&ch9117_usb->intf->dev, "%s GPIO%u\n", __func__, offset);

    if (offset >= chip->ngpio)
        return -EINVAL;

    mutex_lock(&ch9117_usb->io_mutex);
    ret = ch9117_gpio_read_param(ch9117_usb, param);
    if (ret) {
        mutex_unlock(&ch9117_usb->io_mutex);
        return ret;
    }

    /*
     * Input mode: enable GPIO and clear the output direction; keep the
     * pull-up/pull-down configuration unchanged.
     */
    param[0] = CH9117_GPIO_PARAM_LEN;
    param[1 + offset] |= CH9117_GPIO_EN;
    param[1 + offset] &= ~CH9117_GPIO_DIR;
    param[1 + offset] |= CH9117_GPIO_PUEN | CH9117_GPIO_OUTDR; /* Default pull-up */

    ret = ch9117_gpio_write_param_wait(ch9117_usb, param, offset);

    mutex_unlock(&ch9117_usb->io_mutex);

    DRV_DEBUG(&ch9117_usb->intf->dev, "%s GPIO%u ret=%d\n", __func__, offset, ret);
    return ret;
}

static int ch9117_gpio_direction_output(struct gpio_chip *chip, unsigned int offset, int value)
{
    struct ch9117_usb_dev *ch9117_usb = gpiochip_get_data(chip);
    u8 param[CH9117_GPIO_PARAM_LEN];
    int ret;

    DRV_DEBUG(&ch9117_usb->intf->dev, "%s GPIO%u value=%d\n", __func__, offset, value);

    if (offset >= chip->ngpio)
        return -EINVAL;

    mutex_lock(&ch9117_usb->io_mutex);
    ret = ch9117_gpio_read_param(ch9117_usb, param);
    if (ret) {
        mutex_unlock(&ch9117_usb->io_mutex);
        return ret;
    }

    param[0] = CH9117_GPIO_PARAM_LEN;
    param[1 + offset] |= CH9117_GPIO_EN | CH9117_GPIO_DIR;
    param[1 + offset] &= ~CH9117_GPIO_PUEN;
    if (value)
        param[1 + offset] |= CH9117_GPIO_OUTDR;
    else
        param[1 + offset] &= ~CH9117_GPIO_OUTDR;

    ret = ch9117_gpio_write_param_wait(ch9117_usb, param, offset);

    mutex_unlock(&ch9117_usb->io_mutex);

    DRV_DEBUG(&ch9117_usb->intf->dev, "%s GPIO%u value=%d ret=%d\n", __func__, offset, value,
              ret);
    return ret;
}

static int ch9117_gpio_get(struct gpio_chip *chip, unsigned int offset)
{
    struct ch9117_usb_dev *ch9117_usb = gpiochip_get_data(chip);
    u8 gpio_sta[CH9117_GPIO_NUM] = {0};
    int ret, i;

    DRV_DEBUG(&ch9117_usb->intf->dev, "%s GPIO%u\n", __func__, offset);

    if (offset >= chip->ngpio)
        return -EINVAL;

    mutex_lock(&ch9117_usb->io_mutex);
    ret = ch9117_gpio_control_msg(ch9117_usb, true, CH9117_GPIO_REQ_GET_STATE, gpio_sta,
                                  CH9117_GPIO_NUM);
    mutex_unlock(&ch9117_usb->io_mutex);
    if (ret)
        return ret;

    DRV_DEBUG_HEXDUMP("gpio_sta: ", DUMP_PREFIX_NONE, CH9117_GPIO_NUM, 1, gpio_sta,
                      sizeof(gpio_sta), false);

    for (i = 0; i < CH9117_GPIO_NUM; i++) {
        if (offset == i) {
            if (((gpio_sta[i] & 0xf0) >> 4) != offset) {
                dev_err(&ch9117_usb->intf->dev, "GPIO%u incorrect index. gpio_sta:0x%02x\n",
                        offset, gpio_sta[i]);
                return -EIO;
            }
            if ((gpio_sta[i] & BIT(2)) == 0) {
                dev_err(&ch9117_usb->intf->dev, "GPIO%u has not enable\n", offset);
                return -EIO;
            }
            if ((gpio_sta[i] & BIT(1)) != 0) {
                dev_err(&ch9117_usb->intf->dev, "GPIO%u has not config input\n", offset);
                return -EIO;
            }

            ret = (gpio_sta[i] & BIT(0)) ? 1 : 0;
            break;
        }
    }

    return ret;
}

#if LINUX_VERSION_CODE >= KERNEL_VERSION(6, 17, 0)
static int ch9117_gpio_set(struct gpio_chip *chip, unsigned int offset, int value)
#else
static void ch9117_gpio_set(struct gpio_chip *chip, unsigned int offset, int value)
#endif
{
    struct ch9117_usb_dev *ch9117_usb = gpiochip_get_data(chip);
    u8 param[CH9117_GPIO_PARAM_LEN];
    int ret;

    DRV_DEBUG(&ch9117_usb->intf->dev, "%s GPIO%d value=%d\n", __func__, offset, value);

    if (offset >= chip->ngpio) {
#if LINUX_VERSION_CODE >= KERNEL_VERSION(6, 17, 0)
        return -EINVAL;
#else
        return;
#endif
    }

    mutex_lock(&ch9117_usb->io_mutex);
    ret = ch9117_gpio_read_param(ch9117_usb, param);
    if (ret)
        goto out_unlock;

    param[1 + offset] |= CH9117_GPIO_EN | CH9117_GPIO_DIR;
    param[1 + offset] &= ~CH9117_GPIO_PUEN;
    if (value)
        param[1 + offset] |= CH9117_GPIO_OUTDR;
    else
        param[1 + offset] &= ~CH9117_GPIO_OUTDR;

    ret = ch9117_gpio_write_param(ch9117_usb, param);

out_unlock:
    mutex_unlock(&ch9117_usb->io_mutex);

    DRV_DEBUG(&ch9117_usb->intf->dev, "%s GPIO%u value=%d ret=%d\n", __func__, offset, value,
              ret);

#if LINUX_VERSION_CODE >= KERNEL_VERSION(6, 17, 0)
    return ret;
#else
    if (ret)
        dev_err(&ch9117_usb->intf->dev, "GPIO%d set failed: %d\n", offset, ret);
#endif
}

static void ch9117_gpio_irq_mask(struct irq_data *data)
{
    struct ch9117_gpio *gpio = irq_data_get_irq_chip_data(data);
    unsigned long flags;
    unsigned int offset;

    if (!gpio || gpio->irq_base < 0 || !READ_ONCE(gpio->registered))
        return;

    offset = data->irq - gpio->irq_base;
    if (offset >= CH9117_GPIO_NUM)
        return;

    DRV_DEBUG(gpio->chip.parent, "%s GPIO%u\n", __func__, offset);

    spin_lock_irqsave(&gpio->irq_lock, flags);
    clear_bit(offset, &gpio->irq_enabled);
    spin_unlock_irqrestore(&gpio->irq_lock, flags);

    schedule_work(&gpio->irq_work);
}

static void ch9117_gpio_irq_unmask(struct irq_data *data)
{
    struct ch9117_gpio *gpio = irq_data_get_irq_chip_data(data);
    unsigned long flags;
    unsigned int offset;

    if (!gpio || gpio->irq_base < 0 || !READ_ONCE(gpio->registered))
        return;

    offset = data->irq - gpio->irq_base;
    if (offset >= CH9117_GPIO_NUM)
        return;

    DRV_DEBUG(gpio->chip.parent, "%s GPIO%u\n", __func__, offset);

    spin_lock_irqsave(&gpio->irq_lock, flags);
    set_bit(offset, &gpio->irq_enabled);
    spin_unlock_irqrestore(&gpio->irq_lock, flags);

    schedule_work(&gpio->irq_work);
}

static int ch9117_gpio_irq_set_type(struct irq_data *data, unsigned int type)
{
    struct ch9117_gpio *gpio = irq_data_get_irq_chip_data(data);
    unsigned long flags;
    unsigned int offset;
    u8 mode;

    if (!gpio || gpio->irq_base < 0)
        return -EINVAL;

    offset = data->irq - gpio->irq_base;
    if (offset >= CH9117_GPIO_NUM)
        return -EINVAL;

    switch (type & IRQ_TYPE_SENSE_MASK) {
    case IRQ_TYPE_EDGE_FALLING:
        mode = CH9117_GPIO_TRIG_FALLING;
        break;
    case IRQ_TYPE_EDGE_RISING:
        mode = CH9117_GPIO_TRIG_RISING;
        break;
    case IRQ_TYPE_EDGE_BOTH:
        mode = CH9117_GPIO_TRIG_BOTH;
        break;
    default:
        return -EINVAL;
    }

    DRV_DEBUG(gpio->chip.parent, "%s GPIO%u type=0x%x mode=%u\n", __func__, offset, type, mode);

    spin_lock_irqsave(&gpio->irq_lock, flags);
    gpio->irq_type[offset] = mode;
    spin_unlock_irqrestore(&gpio->irq_lock, flags);

    schedule_work(&gpio->irq_work);
    return 0;
}

static void ch9117_gpio_irq_work(struct work_struct *work)
{
    struct ch9117_gpio *gpio = container_of(work, struct ch9117_gpio, irq_work);
    struct ch9117_usb_dev *ch9117_usb = gpiochip_get_data(&gpio->chip);
    unsigned long enabled;
    unsigned long flags;
    u8 types[CH9117_GPIO_NUM];
    u8 param[CH9117_GPIO_PARAM_LEN];
    u8 *p;
    int i, ret;

    DRV_DEBUG(&ch9117_usb->intf->dev, "%s\n", __func__);

    if (!READ_ONCE(gpio->registered))
        return;

    spin_lock_irqsave(&gpio->irq_lock, flags);
    enabled = gpio->irq_enabled;
    memcpy(types, gpio->irq_type, sizeof(types));
    spin_unlock_irqrestore(&gpio->irq_lock, flags);

    DRV_DEBUG(&ch9117_usb->intf->dev, "%s enabled=0x%lx\n", __func__, enabled);
    DRV_DEBUG_HEXDUMP("GPIO irq types: ", DUMP_PREFIX_NONE, CH9117_GPIO_NUM, 1, types,
                      sizeof(types), false);

    mutex_lock(&ch9117_usb->io_mutex);
    ret = ch9117_gpio_read_param(ch9117_usb, param);
    if (ret) {
        mutex_unlock(&ch9117_usb->io_mutex);
        dev_warn(&ch9117_usb->intf->dev, "GPIO IRQ config read failed: %d\n", ret);
        return;
    }

    for (i = 0; i < CH9117_GPIO_NUM; i++) {
        p = &param[1 + i];

        if (enabled & BIT(i)) {
            *p |= CH9117_GPIO_EN | CH9117_GPIO_INT;
            *p &= ~CH9117_GPIO_DIR;
            *p |= CH9117_GPIO_PUEN | CH9117_GPIO_OUTDR; /* Default pull-up */
            *p = (*p & ~CH9117_GPIO_TRIG_MASK) |
                 ((types[i] & GENMASK(1, 0)) << CH9117_GPIO_TRIG_SHIFT);
        } else {
            *p &= ~CH9117_GPIO_INT;
        }
    }

    ret = ch9117_gpio_write_param(ch9117_usb, param);
    mutex_unlock(&ch9117_usb->io_mutex);

    if (ret)
        dev_warn(&ch9117_usb->intf->dev, "GPIO IRQ config failed: %d\n", ret);
}

static int ch9117_gpio_to_irq(struct gpio_chip *chip, unsigned int offset)
{
    struct ch9117_usb_dev *ch9117_usb = gpiochip_get_data(chip);
    struct ch9117_gpio *gpio = &ch9117_usb->gpio;

    DRV_DEBUG(&ch9117_usb->intf->dev, "%s GPIO%u\n", __func__, offset);

    if (offset >= chip->ngpio || gpio->irq_base < 0)
        return -ENXIO;

    DRV_DEBUG(&ch9117_usb->intf->dev, "%s GPIO%u irq=%d\n", __func__, offset,
              gpio->irq_base + offset);
    return gpio->irq_base + offset;
}

/*
 * Called after the interrupt endpoint receives a GPIO_INTERRUPT(0x11)
 * notification.
 * NotificationCode = 0..9, corresponding to GPIO0..GPIO9.
 */
void ch9117_gpio_irq_notify(struct ch9117_usb_dev *ch9117_usb, u16 code)
{
    struct ch9117_gpio *gpio = &ch9117_usb->gpio;

    if (!READ_ONCE(gpio->registered) || gpio->irq_base < 0 || code >= CH9117_GPIO_NUM)
        return;

    if (!test_bit(code, &gpio->irq_enabled))
        return;

    DRV_DEBUG(&ch9117_usb->intf->dev, "%s GPIO%u\n", __func__, code);

    /*
     * The URB callback may run in softirq context; use the safe variant
     * to support any context.
     */
    generic_handle_irq_safe(gpio->irq_base + code);
}

/*
 * GPIO-related interrupt endpoint notification handler.
 * Called by usb_handle_notification() in ch9117_usb.c for each 4-byte
 * notification record.
 */
void ch9117_gpio_handle_notification(struct ch9117_usb_dev *ch9117_usb, u8 type, u16 code)
{
    struct ch9117_gpio *gpio = &ch9117_usb->gpio;

    DRV_DEBUG(&ch9117_usb->intf->dev, "%s type=0x%02x code=%u\n", __func__, type, code);

    switch (type) {
    case USB_I3C_NOTIF_GPIO_INTERRUPT:
        ch9117_gpio_irq_notify(ch9117_usb, code);
        break;
    case USB_I3C_NOTIF_GPIO_CONFIG:
        /*
         * GPIO_CONFIG is the completion status notification for SET_GPIO.
         * ch9117_gpio_request() waits for this completion.
         */
        if (!READ_ONCE(gpio->registered))
            break;
        WRITE_ONCE(gpio->config_status, code);
        complete(&gpio->config_done);
        DRV_DEBUG(&ch9117_usb->intf->dev, "GPIO config notification code=%u\n", code);
        break;
    default:
        break;
    }
}

static const struct irq_chip ch9117_gpio_irq_chip = {
    .name = "ch9117-gpio",
    .irq_mask = ch9117_gpio_irq_mask,
    .irq_unmask = ch9117_gpio_irq_unmask,
    .irq_disable = ch9117_gpio_irq_mask,
    .irq_set_type = ch9117_gpio_irq_set_type,
    .flags = IRQCHIP_SKIP_SET_WAKE,
};

int ch9117_gpio_register(struct ch9117_usb_dev *ch9117_usb)
{
    struct ch9117_gpio *gpio;
    struct gpio_chip *chip;
    u8 param[CH9117_GPIO_PARAM_LEN];
    unsigned int irq;
    int i, ret;

    if (!ch9117_usb || !ch9117_usb->intf)
        return -EINVAL;

    DRV_DEBUG(&ch9117_usb->intf->dev, "%s\n", __func__);

    gpio = &ch9117_usb->gpio;
    chip = &gpio->chip;

    if (READ_ONCE(gpio->registered))
        return -EBUSY;

    spin_lock_init(&gpio->irq_lock);
    INIT_WORK(&gpio->irq_work, ch9117_gpio_irq_work);
    init_completion(&gpio->config_done);
    gpio->config_status = -1;
    gpio->irq_base = -1;
    gpio->irq_enabled = 0;
    memset(gpio->irq_type, CH9117_GPIO_TRIG_FALLING, sizeof(gpio->irq_type));

    /* Read the current configuration once to verify the GPIO control path */
    mutex_lock(&ch9117_usb->io_mutex);
    ret = ch9117_gpio_read_param(ch9117_usb, param);
    mutex_unlock(&ch9117_usb->io_mutex);
    if (ret) {
        dev_err(&ch9117_usb->intf->dev, "failed to read GPIO config: %d\n", ret);
        return ret;
    }

    DRV_DEBUG(&ch9117_usb->intf->dev, "initial GPIO_PARAM read ok\n");

    chip->label = "ch9117-gpio";
    chip->parent = &ch9117_usb->intf->dev;
    chip->owner = THIS_MODULE;
    chip->base = -1;
    chip->ngpio = CH9117_GPIO_NUM;
    chip->can_sleep = true;
    chip->request = ch9117_gpio_request;
    chip->free = ch9117_gpio_free;
    chip->get_direction = ch9117_gpio_get_direction;
    chip->direction_input = ch9117_gpio_direction_input;
    chip->direction_output = ch9117_gpio_direction_output;
    chip->get = ch9117_gpio_get;
    chip->set = ch9117_gpio_set;
    chip->to_irq = ch9117_gpio_to_irq;

    ret = irq_alloc_descs(-1, 0, CH9117_GPIO_NUM, 0);
    if (ret >= 0) {
        gpio->irq_base = ret;
        for (i = 0; i < CH9117_GPIO_NUM; i++) {
            irq = gpio->irq_base + i;

            irq_set_chip_and_handler(irq, &ch9117_gpio_irq_chip, handle_simple_irq);
            irq_set_chip_data(irq, gpio);
            irq_clear_status_flags(irq, IRQ_NOREQUEST | IRQ_NOPROBE);
        }

        DRV_DEBUG(&ch9117_usb->intf->dev, "GPIO IRQ descriptors allocated: base=%d\n",
                  gpio->irq_base);
    } else {
        dev_warn(&ch9117_usb->intf->dev, "GPIO IRQ unavailable: %d\n", ret);
        gpio->irq_base = -1;
    }

    WRITE_ONCE(gpio->registered, true);

    ret = gpiochip_add_data(chip, ch9117_usb);
    if (ret) {
        WRITE_ONCE(gpio->registered, false);
        if (gpio->irq_base >= 0) {
            irq_free_descs(gpio->irq_base, CH9117_GPIO_NUM);
            gpio->irq_base = -1;
        }
        dev_err(&ch9117_usb->intf->dev, "failed to add GPIO chip: %d\n", ret);
        return ret;
    }

    dev_info(&ch9117_usb->intf->dev, "GPIO chip registered: base=%d ngpio=%d irq_base=%d\n",
             chip->base, chip->ngpio, gpio->irq_base);
    DRV_DEBUG(&ch9117_usb->intf->dev, "%s done: base=%d irq_base=%d\n", __func__, chip->base,
              gpio->irq_base);

    return 0;
}

void ch9117_gpio_unregister(struct ch9117_usb_dev *ch9117_usb)
{
    struct ch9117_gpio *gpio;

    if (!ch9117_usb)
        return;

    gpio = &ch9117_usb->gpio;
    if (!READ_ONCE(gpio->registered))
        return;

    DRV_DEBUG(&ch9117_usb->intf->dev, "%s\n", __func__);

    WRITE_ONCE(gpio->registered, false);

    cancel_work_sync(&gpio->irq_work);
    gpiochip_remove(&gpio->chip);

    if (gpio->irq_base >= 0) {
        irq_free_descs(gpio->irq_base, CH9117_GPIO_NUM);
        gpio->irq_base = -1;
    }

    /* Handle IRQ work that may have been scheduled again during gpiochip_remove() */
    cancel_work_sync(&gpio->irq_work);

    DRV_DEBUG(&ch9117_usb->intf->dev, "%s done\n", __func__);
}
