// SPDX-License-Identifier: GPL-2.0+
/*
 * USB to I3C/I2C/SPI/GPIO multifunction driver for chip CH9117, etc.
 *
 * Copyright (C) 2026 Nanjing Qinheng Microelectronics Co., Ltd.
 * Web:      http://wch.cn
 * Author:   WCH <tech@wch.cn>
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation; either version 2 of the License, or
 * (at your option) any later version.
 *
 * Update Log:
 * V1.0 - initial version
 */

#include <linux/module.h>
#include <linux/kernel.h>
#include <linux/slab.h>
#include <linux/delay.h>
#include <linux/cdev.h>
#include <linux/device.h>
#include <linux/uaccess.h>
#include <linux/version.h>

#include "ch9117_usb.h"

int drv_debug_enable = 0;
module_param(drv_debug_enable, int, 0644);
MODULE_PARM_DESC(drv_debug_enable, "Enable driver debug output (0=off, 1=on, 2=hexdump)");

#define I3C_ENABLE
#define SPI_ENABLE
#define I2C_ENABLE
#define GPIO_ENABLE

#ifndef USB_CLASS_I3C
#define USB_CLASS_I3C 0x3c
#endif

/* USB I3C Device Class 2.7.1: GET_FIRMWARE_VERSION */
#define CH9117_USB_REQ_GET_FIRMWARE_VERSION 0x90
#define CH9117_USB_FW_VERSION_LEN           4
#define CH9117_USB_FW_VERSION_TIMEOUT_MS    1000

static const struct usb_device_id ch9117_usb_id_table[] =
    {{USB_DEVICE_INTERFACE_CLASS(0x1a86, 0x55f0, USB_CLASS_I3C)}, {}};
MODULE_DEVICE_TABLE(usb, ch9117_usb_id_table);

static struct ch9117_usb_dev *ch9117_table[CH9117_MAX_CNT];
static DEFINE_MUTEX(ch9117_minors_lock);
static struct class *ch9117_io_class;
static struct cdev ch9117_cdev;
static dev_t ch9117_devt;
static int ch9117_major;

static int ch9117_alloc_minor(struct ch9117_usb_dev *ch9117_usb)
{
    int minor;

    mutex_lock(&ch9117_minors_lock);
    for (minor = 0; minor < CH9117_MAX_CNT; minor++) {
        if (!ch9117_table[minor]) {
            ch9117_table[minor] = ch9117_usb;
            break;
        }
    }
    mutex_unlock(&ch9117_minors_lock);

    return minor < CH9117_MAX_CNT ? minor : -ENOSPC;
}

static void ch9117_release_minor(struct ch9117_usb_dev *ch9117_usb)
{
    mutex_lock(&ch9117_minors_lock);
    ch9117_table[ch9117_usb->minor] = NULL;
    mutex_unlock(&ch9117_minors_lock);
}

/*
 * Parse the 4-byte notification reported on the interrupt endpoint and
 * dispatch it to the I3C/GPIO sub-functions by type.
 * Notification format:
 *   data[0]    NotificationType
 *   data[1..2] NotificationCode, little-endian
 *   data[3]    Reserved / TargetAddr
 */
static void usb_handle_notification(struct ch9117_usb_dev *ch9117_usb, const u8 *data, int len)
{
    u8 type;
    u16 code;
    int i;

    if (!ch9117_usb || !data || len < 4)
        return;

    DRV_DEBUG(&ch9117_usb->intf->dev, "%s\n", __func__);
    DRV_DEBUG_HEXDUMP("usb notif: ", DUMP_PREFIX_NONE, 16, 1, data, len, false);

    for (i = 0; i + 4 <= len; i += 4) {
        type = data[i];
        code = data[i + 1] | (data[i + 2] << 8);

        DRV_DEBUG(&ch9117_usb->intf->dev, "  notif[%d]: type=0x%02x code=0x%04x addr=0x%02x\n",
                  i / 4, type, code, data[i + 3]);

        switch (type) {
        case USB_I3C_NOTIF_GPIO_INTERRUPT:
        case USB_I3C_NOTIF_GPIO_CONFIG:
            ch9117_gpio_handle_notification(ch9117_usb, type, code);
            break;
        case USB_I3C_NOTIF_BUS_INIT:
        case USB_I3C_NOTIF_TARGET_DISCOVERY:
        case USB_I3C_NOTIF_ADDR_CHANGE:
        case USB_I3C_NOTIF_BUS_ERROR:
        case USB_I3C_NOTIF_IBI:
        case USB_I3C_NOTIF_DEVICE_STATUS:
            ch9117_i3c_handle_notification(ch9117_usb, type, code, data + i);
            break;
        default:
            DRV_DEBUG(&ch9117_usb->intf->dev,
                      "unhandled notification type=0x%02x code=0x%04x\n", type, code);
            break;
        }
    }
}

/*
 * Completion callback for the persistent URB on the interrupt IN endpoint.
 * It may run in softirq context and must not sleep.
 */
static void usb_int_urb_complete(struct urb *urb)
{
    struct ch9117_usb_dev *ch9117_usb = urb->context;

    DRV_DEBUG(&ch9117_usb->intf->dev, "%s: status=%d actual_length=%u\n", __func__, urb->status,
              urb->actual_length);

    if (urb->status) {
        if (urb->status != -ENOENT && urb->status != -ECONNRESET && urb->status != -ESHUTDOWN)
            DRV_DEBUG(&ch9117_usb->intf->dev, "int urb status %d\n", urb->status);
        goto resubmit;
    }

    if (urb->actual_length)
        usb_handle_notification(ch9117_usb, ch9117_usb->int_buf, urb->actual_length);

resubmit:
    if (!READ_ONCE(ch9117_usb->disconnected))
        usb_submit_urb(urb, GFP_ATOMIC);
}

static int usb_int_urb_init(struct ch9117_usb_dev *ch9117_usb)
{
    ch9117_usb->int_size = usb_endpoint_maxp(ch9117_usb->ep_int_in);
    ch9117_usb->int_buf = usb_alloc_coherent(ch9117_usb->udev, ch9117_usb->int_size, GFP_KERNEL,
                                             &ch9117_usb->int_dma);
    if (!ch9117_usb->int_buf)
        return -ENOMEM;

    ch9117_usb->int_urb = usb_alloc_urb(0, GFP_KERNEL);
    if (!ch9117_usb->int_urb) {
        usb_free_coherent(ch9117_usb->udev, ch9117_usb->int_size, ch9117_usb->int_buf,
                          ch9117_usb->int_dma);
        ch9117_usb->int_buf = NULL;
        return -ENOMEM;
    }

    usb_fill_int_urb(ch9117_usb->int_urb, ch9117_usb->udev,
                     usb_rcvintpipe(ch9117_usb->udev, usb_endpoint_num(ch9117_usb->ep_int_in)),
                     ch9117_usb->int_buf, ch9117_usb->int_size, usb_int_urb_complete,
                     ch9117_usb, 6);

    ch9117_usb->int_urb->transfer_dma = ch9117_usb->int_dma;
    ch9117_usb->int_urb->transfer_flags |= URB_NO_TRANSFER_DMA_MAP;

    return 0;
}

static int usb_int_urb_submit(struct ch9117_usb_dev *ch9117_usb)
{
    return usb_submit_urb(ch9117_usb->int_urb, GFP_KERNEL);
}

/*
 * Stop all producers of new work before tearing down the upper layers.
 * After this returns no new notification can reach the I3C/GPIO handlers and
 * no IBI work item can be requeued.
 */
static void ch9117_usb_stop_io(struct ch9117_usb_dev *ch9117_usb)
{
    WRITE_ONCE(ch9117_usb->disconnected, true);

    if (ch9117_usb->int_urb)
        usb_kill_urb(ch9117_usb->int_urb);

    if (READ_ONCE(ch9117_usb->i3c.initialized)) {
        WRITE_ONCE(ch9117_usb->i3c.stopping, true);
        cancel_work_sync(&ch9117_usb->i3c.ibi_work);
    }
}

static void ch9117_usb_free(struct ch9117_usb_dev *ch9117_usb)
{
    if (!ch9117_usb)
        return;

    DRV_DEBUG(&ch9117_usb->intf->dev, "%s\n", __func__);

    if (ch9117_usb->int_urb) {
        usb_kill_urb(ch9117_usb->int_urb);
        usb_free_urb(ch9117_usb->int_urb);
    }

    if (ch9117_usb->int_buf)
        usb_free_coherent(ch9117_usb->udev, ch9117_usb->int_size, ch9117_usb->int_buf,
                          ch9117_usb->int_dma);

    if (ch9117_usb->i3c.tdt)
        kfree(ch9117_usb->i3c.tdt);
    if (ch9117_usb->bulk_in_buf)
        kfree(ch9117_usb->bulk_in_buf);
    if (ch9117_usb->bulk_out_buf)
        kfree(ch9117_usb->bulk_out_buf);

    if (ch9117_usb->udev)
        usb_put_dev(ch9117_usb->udev);
    if (ch9117_usb)
        kfree(ch9117_usb);
}

static int ch9117_usb_read_firmware_version(struct ch9117_usb_dev *ch9117_usb,
                                            u8 version[CH9117_USB_FW_VERSION_LEN])
{
    struct device *dev = &ch9117_usb->intf->dev;
    int ret;

    if (!version)
        return -EINVAL;

    mutex_lock(&ch9117_usb->io_mutex);
    ret = usb_control_msg_recv(ch9117_usb->udev, 0, CH9117_USB_REQ_GET_FIRMWARE_VERSION,
                               USB_DIR_IN | USB_TYPE_CLASS | USB_RECIP_INTERFACE, 0,
                               ch9117_usb->intf->cur_altsetting->desc.bInterfaceNumber, version,
                               CH9117_USB_FW_VERSION_LEN, CH9117_USB_FW_VERSION_TIMEOUT_MS,
                               GFP_KERNEL);
    mutex_unlock(&ch9117_usb->io_mutex);

    if (ret) {
        dev_warn(dev, "GET_FIRMWARE_VERSION failed: %d\n", ret);
        return ret;
    }

    if ((version[0] != 0x56) || (version[2] != 0x2e)) {
        dev_warn(dev, "unexpected FIRMWARE_VERSION: %4ph\n", version);
        return -EIO;
    }

    dev_info(dev, "fw version: V%u.%u\n", version[1], version[3]);

    return 0;
}

static int ch9117_usb_probe(struct usb_interface *intf, const struct usb_device_id *id)
{
    struct ch9117_usb_dev *ch9117_usb;
    struct usb_endpoint_descriptor *ep;
    u8 fw_version[CH9117_USB_FW_VERSION_LEN];
    int i, ret;

    dev_info(&intf->dev, "%s: vendor=0x%04x product=0x%04x\n", __func__, id->idVendor,
             id->idProduct);

    ch9117_usb = kzalloc(sizeof(*ch9117_usb), GFP_KERNEL);
    if (!ch9117_usb)
        return -ENOMEM;
    ch9117_usb->minor = -1;

    /* Initialize common USB resources */
    ch9117_usb->udev = interface_to_usbdev(intf);
    usb_get_dev(ch9117_usb->udev);
    ch9117_usb->intf = intf;
    DRV_DEBUG(&ch9117_usb->intf->dev, "%s\n", __func__);
    mutex_init(&ch9117_usb->io_mutex);
    refcount_set(&ch9117_usb->refs, 1);
    init_completion(&ch9117_usb->release_done);

    /* Initialize USB endpoints and transfer buffers */
    ret = usb_set_interface(ch9117_usb->udev, intf->cur_altsetting->desc.bInterfaceNumber, 0);
    if (ret)
        dev_err(&intf->dev, "usb_set_interface failed: %d (continue anyway)\n", ret);
    msleep(100);

    for (i = 0; i < intf->cur_altsetting->desc.bNumEndpoints; i++) {
        ep = &intf->cur_altsetting->endpoint[i].desc;

        if (usb_endpoint_is_int_in(ep)) {
            ch9117_usb->ep_int_in = ep;
            ch9117_usb->bInterval = ep->bInterval;
            printk(KERN_INFO "ch9117_usb: ep_int_in bInterval=%u\n", ch9117_usb->bInterval);
        } else if (usb_endpoint_is_bulk_in(ep))
            ch9117_usb->ep_bulk_in = ep;
        else if (usb_endpoint_is_bulk_out(ep))
            ch9117_usb->ep_bulk_out = ep;
    }

    if (!ch9117_usb->ep_int_in || !ch9117_usb->ep_bulk_in || !ch9117_usb->ep_bulk_out) {
        dev_err(&intf->dev,
                "missing required endpoints (int_in=%p bulk_in=%p "
                "bulk_out=%p)\n",
                ch9117_usb->ep_int_in, ch9117_usb->ep_bulk_in, ch9117_usb->ep_bulk_out);
        ret = -ENODEV;
        goto err_free;
    }

    (void)ch9117_usb_read_firmware_version(ch9117_usb, fw_version);

    ret = usb_int_urb_init(ch9117_usb);
    if (ret)
        goto err_free;

    ch9117_usb->bulk_in_buf = kmalloc(USB_I3C_BULK_BUF_SIZE, GFP_KERNEL);
    ch9117_usb->bulk_out_buf = kmalloc(USB_I3C_BULK_BUF_SIZE, GFP_KERNEL);
    if (!ch9117_usb->bulk_in_buf || !ch9117_usb->bulk_out_buf) {
        ret = -ENOMEM;
        goto err_free;
    }

    usb_set_intfdata(intf, ch9117_usb);

    ch9117_usb->minor = ch9117_alloc_minor(ch9117_usb);
    if (ch9117_usb->minor < 0) {
        ret = ch9117_usb->minor;
        dev_err(&intf->dev, "no free minor: %d\n", ret);
        goto err_free;
    }

    ret = usb_int_urb_submit(ch9117_usb);
    if (ret) {
        dev_err(&intf->dev, "failed to submit interrupt URB: %d\n", ret);
        goto err_free;
    }

#ifdef I3C_ENABLE
    ret = ch9117_i3c_register(ch9117_usb);
    if (ret) {
        dev_err(&intf->dev, "I3C register failed: %d\n", ret);
        goto err_unregister;
    }
#endif
#ifdef GPIO_ENABLE
    ret = ch9117_gpio_register(ch9117_usb);
    if (ret) {
        dev_err(&intf->dev, "GPIO register failed: %d\n", ret);
        goto err_unregister;
    }
#endif
#ifdef SPI_ENABLE
    ret = ch9117_spi_register(ch9117_usb);
    if (ret) {
        dev_err(&intf->dev, "SPI register failed: %d\n", ret);
        goto err_unregister;
    }
#endif
#ifdef I2C_ENABLE
    ret = ch9117_i2c_register(ch9117_usb);
    if (ret) {
        dev_err(&intf->dev, "I2C register failed: %d\n", ret);
        goto err_unregister;
    }
#endif

    ch9117_usb->class_dev = device_create(ch9117_io_class, &intf->dev,
                                          MKDEV(ch9117_major, ch9117_usb->minor), ch9117_usb,
                                          "ch9117_iodev%d", ch9117_usb->minor);
    if (IS_ERR(ch9117_usb->class_dev)) {
        ret = PTR_ERR(ch9117_usb->class_dev);
        ch9117_usb->class_dev = NULL;
        dev_err(&intf->dev, "failed to create device node: %d\n", ret);
        goto err_unregister;
    }
    dev_info(&intf->dev, "ch9117_iodev%d: character device\n", ch9117_usb->minor);

    return 0;

#if defined(I3C_ENABLE) || defined(SPI_ENABLE) || defined(GPIO_ENABLE) || defined(I2C_ENABLE)
err_unregister:
    /*
     * Stop the notification URB and IBI work before unregistering the
     * sub-functions: a failed probe must not leave work running against a
     * half-initialised device.
     */
    ch9117_usb_stop_io(ch9117_usb);
#ifdef I2C_ENABLE
    ch9117_i2c_unregister(ch9117_usb);
#endif
#ifdef SPI_ENABLE
    ch9117_spi_unregister(ch9117_usb);
#endif
#ifdef GPIO_ENABLE
    ch9117_gpio_unregister(ch9117_usb);
#endif
#ifdef I3C_ENABLE
    ch9117_i3c_unregister(ch9117_usb);
#endif
#endif

err_free:
    ch9117_usb_stop_io(ch9117_usb);
    if (ch9117_usb->class_dev)
        device_destroy(ch9117_io_class, MKDEV(ch9117_major, ch9117_usb->minor));
    if (ch9117_usb->minor >= 0)
        ch9117_release_minor(ch9117_usb);
    usb_set_intfdata(intf, NULL);
    ch9117_usb_free(ch9117_usb);
    return ret;
}

static void ch9117_usb_disconnect(struct usb_interface *intf)
{
    struct ch9117_usb_dev *ch9117_usb = usb_get_intfdata(intf);

    if (!ch9117_usb)
        return;

    DRV_DEBUG(&intf->dev, "%s\n", __func__);

    usb_set_intfdata(intf, NULL);

    ch9117_usb_stop_io(ch9117_usb);

    if (ch9117_usb->class_dev)
        device_destroy(ch9117_io_class, MKDEV(ch9117_major, ch9117_usb->minor));
    if (ch9117_usb->minor >= 0)
        ch9117_release_minor(ch9117_usb);

#ifdef I2C_ENABLE
    ch9117_i2c_unregister(ch9117_usb);
#endif
#ifdef SPI_ENABLE
    ch9117_spi_unregister(ch9117_usb);
#endif
#ifdef GPIO_ENABLE
    ch9117_gpio_unregister(ch9117_usb);
#endif
#ifdef I3C_ENABLE
    ch9117_i3c_unregister(ch9117_usb);
#endif

    mutex_lock(&ch9117_usb->io_mutex);
    mutex_unlock(&ch9117_usb->io_mutex);

    if (!refcount_dec_and_test(&ch9117_usb->refs))
        wait_for_completion(&ch9117_usb->release_done);

    ch9117_usb_free(ch9117_usb);
}

static struct usb_driver ch9117_usb_driver = {
    .name = "ch9117_usb",
    .id_table = ch9117_usb_id_table,
    .probe = ch9117_usb_probe,
    .disconnect = ch9117_usb_disconnect,
};

static int ch9117_io_open(struct inode *inode, struct file *file)
{
    unsigned int minor = iminor(inode);
    struct ch9117_usb_dev *ch9117_usb;

    if (minor >= CH9117_MAX_CNT)
        return -ENODEV;

    mutex_lock(&ch9117_minors_lock);
    ch9117_usb = ch9117_table[minor];
    if (!ch9117_usb || READ_ONCE(ch9117_usb->disconnected) ||
        !refcount_inc_not_zero(&ch9117_usb->refs)) {
        mutex_unlock(&ch9117_minors_lock);
        return -ENODEV;
    }
    mutex_unlock(&ch9117_minors_lock);

    file->private_data = ch9117_usb;

    return 0;
}

static int ch9117_io_release(struct inode *inode, struct file *file)
{
    struct ch9117_usb_dev *ch9117_usb = file->private_data;

    if (ch9117_usb && refcount_dec_and_test(&ch9117_usb->refs))
        complete(&ch9117_usb->release_done);

    return 0;
}

#define CH9117_IO_CTRL_TIMEOUT_MS 1000
#define CH9117_IO_BULK_TIMEOUT_MS 2000
#define CH9117_IO_TIMEOUT_MAX_MS  60000
#define CH9117_IO_CTRL_MAX_LEN    65535
#define CH9117_IO_BULK_MAX_LEN    (1024 * 1024)

static unsigned int ch9117_io_timeout_ms(__u32 timeout_ms, unsigned int default_ms)
{
    if (!timeout_ms)
        return default_ms;
    if (timeout_ms > CH9117_IO_TIMEOUT_MAX_MS)
        return CH9117_IO_TIMEOUT_MAX_MS;
    return timeout_ms;
}

static int ch9117_io_control(struct ch9117_usb_dev *ch9117_usb, unsigned long arg)
{
    struct ch9117_io_control ctrl;
    void __user *udata;
    void *buf = NULL;
    unsigned int pipe;
    unsigned int timeout;
    bool in;
    int ret;

    if (copy_from_user(&ctrl, (void __user *)arg, sizeof(ctrl)))
        return -EFAULT;

    if (ctrl.length > CH9117_IO_CTRL_MAX_LEN)
        return -EINVAL;

    udata = (void __user *)(unsigned long)ctrl.data;
    if (ctrl.length && !udata)
        return -EINVAL;

    in = !!(ctrl.request_type & USB_DIR_IN);
    timeout = ch9117_io_timeout_ms(ctrl.timeout_ms, CH9117_IO_CTRL_TIMEOUT_MS);

    if (ctrl.length) {
        buf = kmalloc(ctrl.length, GFP_KERNEL);
        if (!buf)
            return -ENOMEM;

        if (!in && copy_from_user(buf, udata, ctrl.length)) {
            ret = -EFAULT;
            goto out;
        }
    }

    if (READ_ONCE(ch9117_usb->disconnected)) {
        ret = -ENODEV;
        goto out;
    }

    pipe = in ? usb_rcvctrlpipe(ch9117_usb->udev, 0) : usb_sndctrlpipe(ch9117_usb->udev, 0);

    mutex_lock(&ch9117_usb->io_mutex);
    ret = usb_control_msg(ch9117_usb->udev, pipe, ctrl.request, ctrl.request_type, ctrl.value,
                          ctrl.index, buf, ctrl.length, timeout);
    mutex_unlock(&ch9117_usb->io_mutex);

    if (ret < 0)
        goto out;

    ctrl.actual_length = ret;
    if (ret != ctrl.length) {
        ret = -EIO;
        goto out;
    }

    if (in && ctrl.length && copy_to_user(udata, buf, ctrl.length)) {
        ret = -EFAULT;
        goto out;
    }

    if (copy_to_user((void __user *)arg, &ctrl, sizeof(ctrl))) {
        ret = -EFAULT;
        goto out;
    }

    ret = 0;
out:
    kfree(buf);
    return ret;
}

static int ch9117_io_bulk(struct ch9117_usb_dev *ch9117_usb, unsigned long arg, bool in)
{
    struct ch9117_io_bulk bulk;
    void __user *udata;
    void *buf;
    unsigned int pipe;
    unsigned int timeout;
    int actual = 0;
    int ret;

    if (copy_from_user(&bulk, (void __user *)arg, sizeof(bulk)))
        return -EFAULT;

    if (!bulk.length || bulk.length > CH9117_IO_BULK_MAX_LEN)
        return -EINVAL;

    udata = (void __user *)(unsigned long)bulk.data;
    if (!udata)
        return -EINVAL;

    timeout = ch9117_io_timeout_ms(bulk.timeout_ms, CH9117_IO_BULK_TIMEOUT_MS);

    buf = kmalloc(bulk.length, GFP_KERNEL);
    if (!buf)
        return -ENOMEM;

    if (!in && copy_from_user(buf, udata, bulk.length)) {
        ret = -EFAULT;
        goto out;
    }

    if (READ_ONCE(ch9117_usb->disconnected)) {
        ret = -ENODEV;
        goto out;
    }

    if (in) {
        if (!ch9117_usb->ep_bulk_in) {
            ret = -ENODEV;
            goto out;
        }
        pipe = usb_rcvbulkpipe(ch9117_usb->udev, usb_endpoint_num(ch9117_usb->ep_bulk_in));
    } else {
        if (!ch9117_usb->ep_bulk_out) {
            ret = -ENODEV;
            goto out;
        }
        pipe = usb_sndbulkpipe(ch9117_usb->udev, usb_endpoint_num(ch9117_usb->ep_bulk_out));
    }

    mutex_lock(&ch9117_usb->io_mutex);
    ret = usb_bulk_msg(ch9117_usb->udev, pipe, buf, bulk.length, &actual, timeout);
    mutex_unlock(&ch9117_usb->io_mutex);
    if (ret)
        goto out;

    bulk.actual_length = actual;

    if (!in && actual != bulk.length) {
        ret = -EIO;
        goto out;
    }

    if (in && copy_to_user(udata, buf, actual)) {
        ret = -EFAULT;
        goto out;
    }

    if (copy_to_user((void __user *)arg, &bulk, sizeof(bulk))) {
        ret = -EFAULT;
        goto out;
    }

    ret = 0;
out:
    kfree(buf);
    return ret;
}

static long ch9117_io_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
    struct ch9117_usb_dev *ch9117_usb = file->private_data;
    u8 version[CH9117_USB_FW_VERSION_LEN];
    int ret;

    if (!ch9117_usb || READ_ONCE(ch9117_usb->disconnected))
        return -ENODEV;

    DRV_DEBUG(&ch9117_usb->intf->dev, "%s: cmd=0x%08x arg=0x%lx\n", __func__, cmd, arg);

    switch (cmd) {
    case CH9117_IOCTL_GET_VERSION: {
        ret = ch9117_usb_read_firmware_version(ch9117_usb, version);
        if (ret)
            return ret;

        if (copy_to_user((void __user *)arg, version, sizeof(version)))
            return -EFAULT;
        return 0;
    }
    case CH9117_IOCTL_CONTROL:
        return ch9117_io_control(ch9117_usb, arg);
    case CH9117_IOCTL_BULK_OUT:
        return ch9117_io_bulk(ch9117_usb, arg, false);
    case CH9117_IOCTL_BULK_IN:
        return ch9117_io_bulk(ch9117_usb, arg, true);
    default:
        return -ENOTTY;
    }
}

static const struct file_operations ch9117_io_fops = {
    .owner = THIS_MODULE,
    .open = ch9117_io_open,
    .release = ch9117_io_release,
    .unlocked_ioctl = ch9117_io_ioctl,
};

static int __init ch9117_usb_init(void)
{
    int ret;

    pr_info(KBUILD_MODNAME ": ch9117 usb driver init\n");

#if (LINUX_VERSION_CODE < KERNEL_VERSION(6, 4, 0))
    ch9117_io_class = class_create(THIS_MODULE, "ch9117_io_class");
#else
    ch9117_io_class = class_create("ch9117_io_class");
#endif
    if (IS_ERR(ch9117_io_class)) {
        ret = PTR_ERR(ch9117_io_class);
        ch9117_io_class = NULL;
        return ret;
    }

    ret = alloc_chrdev_region(&ch9117_devt, 0, CH9117_MAX_CNT, CH9117_IODRV_NAME);
    if (ret)
        goto destroy_class;

    ch9117_major = MAJOR(ch9117_devt);
    cdev_init(&ch9117_cdev, &ch9117_io_fops);
    ret = cdev_add(&ch9117_cdev, MKDEV(ch9117_major, 0), CH9117_MAX_CNT);
    if (ret)
        goto unregister_chrdev;

    ret = usb_register_driver(&ch9117_usb_driver, THIS_MODULE, KBUILD_MODNAME);
    if (ret)
        goto cdev_del;

    return 0;

cdev_del:
    cdev_del(&ch9117_cdev);
unregister_chrdev:
    unregister_chrdev_region(ch9117_devt, CH9117_MAX_CNT);
destroy_class:
    class_destroy(ch9117_io_class);
    ch9117_io_class = NULL;

    return ret;
}

static void __exit ch9117_usb_exit(void)
{
    pr_info(KBUILD_MODNAME ": ch9117 usb driver exit\n");

    usb_deregister(&ch9117_usb_driver);
    cdev_del(&ch9117_cdev);
    unregister_chrdev_region(ch9117_devt, CH9117_MAX_CNT);
    class_destroy(ch9117_io_class);
    ch9117_io_class = NULL;
}

module_init(ch9117_usb_init);
module_exit(ch9117_usb_exit);

MODULE_LICENSE("GPL");
MODULE_AUTHOR("WCH Linux I3C test");
MODULE_DESCRIPTION("Standalone USB I3C/SPI/I2C/GPIO Master driver for CH32V4x7 (1a86:5537)");
MODULE_SOFTDEP("pre: i3c spi");
