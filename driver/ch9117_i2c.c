#include <linux/module.h>
#include <linux/kernel.h>
#include <linux/slab.h>
#include <linux/delay.h>
#include <linux/mutex.h>
#include <linux/string.h>
#include <linux/version.h>
#if LINUX_VERSION_CODE >= KERNEL_VERSION(6, 12, 0)
#include <linux/unaligned.h>
#else
#include <asm/unaligned.h>
#endif
#include <linux/i2c.h>
#include <linux/gpio.h>

#include "ch9117_usb.h"

#define CH9117_I2C_REQ_SET_PARAM 0x41
#define CH9117_I2C_REQ_GET_PARAM 0x42

#define CH9117_I2C_INTERFACE       1
#define CH9117_I2C_PARAM_LEN       8
#define CH9117_I2C_CTRL_TIMEOUT_MS 1000

/* Bulk Request Command Descriptor: Command Type = 5 (I2C port) */
#define CH9117_I2C_BULK_CMD_TYPE      5
#define CH9117_I2C_BULK_REQ_HDR_SIZE  4
#define CH9117_I2C_BULK_BLK_SIZE      20 /* 4-byte block header + 16-byte descriptor */
#define CH9117_I2C_BULK_REQ_DATA_OFF  (CH9117_I2C_BULK_REQ_HDR_SIZE + CH9117_I2C_BULK_BLK_SIZE)
#define CH9117_I2C_BULK_RESP_HDR_SIZE 4
#define CH9117_I2C_BULK_RESP_BLK_SIZE 12
#define CH9117_I2C_MAX_XFER           (USB_I3C_BULK_BUF_SIZE - CH9117_I2C_BULK_REQ_DATA_OFF)

#define CH9117_I2C_RESP_SUCCESS             0x0
#define CH9117_I2C_RESP_SUCCESS_IN_PROGRESS 0x6
#define CH9117_I2C_RESP_I2C_ERROR           0xd

/* I2C-specific Bulk transfer parameters and response Tag demux */
#define CH9117_I2C_BULK_TIMEOUT_MS    2000  // 2000
#define CH9117_I2C_BULK_DEMUX_RETRIES 8
#define CH9117_I2C_BULK_TAG_IBI       1
#define CH9117_I2C_BULK_TAG_CREDIT    3

/*
 * I2C slave autoprobe/binding.
 */
// #define CH9117_I2C_AUTOPROBE

static int ch9117_i2c_control_msg(struct ch9117_usb_dev *ch9117_usb, bool in, u8 request,
                                  u16 value, u16 index, void *data, u16 len)
{
    unsigned int pipe;
    u8 *buf = NULL;
    int ret;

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
                          value, index, buf, len, CH9117_I2C_CTRL_TIMEOUT_MS);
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

/*
 * Send one I2C Bulk OUT request. The caller must hold io_mutex.
 */
static int ch9117_i2c_bulk_transfer_out(struct ch9117_usb_dev *ch9117_usb, int out_len,
                                        u8 *out_buf)
{
    unsigned int ep_out = usb_endpoint_num(ch9117_usb->ep_bulk_out);
    u8 zlp = 0;
    int actual = 0, ret;

    if (!out_buf || out_len <= 0)
        return -EINVAL;

    if (READ_ONCE(ch9117_usb->disconnected))
        return -ENODEV;

    DRV_DEBUG_HEXDUMP("ch9117 i2c out: ", DUMP_PREFIX_NONE, 16, 1, out_buf, out_len, false);

    ret = usb_bulk_msg(ch9117_usb->udev, usb_sndbulkpipe(ch9117_usb->udev, ep_out), out_buf,
                       out_len, &actual, CH9117_I2C_BULK_TIMEOUT_MS);
    if (ret)
        return ret;
    if (actual != out_len)
        return -EIO;

    /*
     * Append a ZLP when the length is a multiple of the endpoint max packet
     * size; otherwise the firmware keeps waiting for data.
     */
    if (!(out_len % usb_endpoint_maxp(ch9117_usb->ep_bulk_out))) {
        ret = usb_bulk_msg(ch9117_usb->udev, usb_sndbulkpipe(ch9117_usb->udev, ep_out), &zlp, 0,
                           &actual, CH9117_I2C_BULK_TIMEOUT_MS);
        if (ret)
            return ret;
    }

    return 0;
}

/*
 * Read one response from I2C Bulk IN and demux IBI/credit notifications
 * by Tag. The caller must hold io_mutex.
 */
static int ch9117_i2c_bulk_transfer_in(struct ch9117_usb_dev *ch9117_usb, int in_len,
                                       u8 *in_buf, int *actual_len)
{
    unsigned int ep_in = usb_endpoint_num(ch9117_usb->ep_bulk_in);
    int actual = 0, ret;
    int i;

    if (!in_buf || !actual_len || in_len <= 0)
        return -EINVAL;

    if (READ_ONCE(ch9117_usb->disconnected))
        return -ENODEV;

    for (i = 0; i < CH9117_I2C_BULK_DEMUX_RETRIES; i++) {
        ret = usb_bulk_msg(ch9117_usb->udev, usb_rcvbulkpipe(ch9117_usb->udev, ep_in), in_buf,
                           in_len, &actual, CH9117_I2C_BULK_TIMEOUT_MS);
        if (ret)
            return ret;

        if (actual > 0)
            DRV_DEBUG_HEXDUMP("ch9117 i2c in: ", DUMP_PREFIX_NONE, 16, 1, in_buf, actual,
                              false);

        if (actual < 4)
            return -EIO;

        switch (get_unaligned_le32(in_buf) & GENMASK(1, 0)) {
        case 0:
            *actual_len = actual;
            return 0;
        case CH9117_I2C_BULK_TAG_IBI:
        case CH9117_I2C_BULK_TAG_CREDIT:
            ch9117_i3c_handle_bulk_event(ch9117_usb, in_buf, actual);
            break;
        default:
            dev_err(&ch9117_usb->intf->dev, "I2C: unexpected bulk response tag 0x%x\n",
                    (unsigned int)(get_unaligned_le32(in_buf) & GENMASK(1, 0)));
            return -EIO;
        }
    }

    return -ETIMEDOUT;
}

static int ch9117_i2c_set_config(struct ch9117_usb_dev *ch9117_usb)
{
    u8 param[CH9117_I2C_PARAM_LEN];
    u8 readback[CH9117_I2C_PARAM_LEN];
    int i, ret;
    unsigned int i2c_speed_khz = 1000;

    DRV_DEBUG(&ch9117_usb->intf->dev, "%s\n", __func__);

    if (!i2c_speed_khz || i2c_speed_khz > 1000)
        return -EINVAL;

    memset(param, 0, CH9117_I2C_PARAM_LEN);
    param[0] = CH9117_I2C_PARAM_LEN;
    i2c_speed_khz > 100 ? (param[1] |= BIT(0)) : (param[1] &= ~BIT(0));
    param[1] |= BIT(1);
    param[2] = 0x02;                                   /* Default */
    put_unaligned_le16((u16)i2c_speed_khz, &param[4]); /* I2C_FREQ: unit kHz, little-endian */

    if (ch9117_usb->i2c.param_valid &&
        !memcmp(ch9117_usb->i2c.param, param, CH9117_I2C_PARAM_LEN)) {
        DRV_DEBUG(&ch9117_usb->intf->dev, "%s: param unchanged\n", __func__);
        return 0;
    }

    ret = ch9117_i2c_control_msg(ch9117_usb, false, CH9117_I2C_REQ_SET_PARAM, 0,
                                 CH9117_I2C_INTERFACE, param, CH9117_I2C_PARAM_LEN);
    if (ret)
        return ret;

    /*
     * SET_I2C_PARAM takes effect asynchronously; verify by readback,
     * up to 10 retries.
     */
    for (i = 0; i < 10; i++) {
        msleep(10);
        ret = ch9117_i2c_control_msg(ch9117_usb, true, CH9117_I2C_REQ_GET_PARAM, 0,
                                     CH9117_I2C_INTERFACE, readback, CH9117_I2C_PARAM_LEN);
        if (ret)
            continue;

        if (!memcmp(param, readback, CH9117_I2C_PARAM_LEN)) {
            memcpy(ch9117_usb->i2c.param, param, CH9117_I2C_PARAM_LEN);
            ch9117_usb->i2c.param_valid = true;
            return 0;
        }
    }

    dev_err(&ch9117_usb->intf->dev, "I2C param readback mismatch\n");
    return -EIO;
}

static u16 ch9117_i2c_alloc_request_id(struct ch9117_usb_dev *ch9117_usb)
{
    u16 id = ch9117_usb->next_request_id;

    if (!id)
        id = 1;

    ch9117_usb->next_request_id = id + 1;
    if (!ch9117_usb->next_request_id)
        ch9117_usb->next_request_id = 1;

    return id;
}

static int ch9117_i2c_bulk_xfer(struct ch9117_usb_dev *ch9117_usb, struct i2c_msg *msgs,
                                int num)
{
    bool read[2];
    bool ten[2];
    u16 addr[2];
    u32 len[2];
    u32 data_block_len[2];
    u16 request_id[2];
    u32 total[2] = {0, 0};
    bool done[2] = {false, false};
    u32 req_dw0, req_dw1, cd_dw0, cd_dw1, cd_dw2, cd_dw3;
    u32 req_len, resp_len;
    int off;
    u32 flags, desc, dlen, status, copy;
    u16 resp_id;
    int actual = 0, ret;
    int i, idx, dstart;

    if (num < 1 || num > 2)
        return -EINVAL;

    req_len = CH9117_I2C_BULK_REQ_HDR_SIZE;
    resp_len = CH9117_I2C_BULK_RESP_HDR_SIZE;

    for (i = 0; i < num; i++) {
        read[i] = !!(msgs[i].flags & I2C_M_RD);
        ten[i] = !!(msgs[i].flags & I2C_M_TEN);
        addr[i] = msgs[i].addr;
        len[i] = msgs[i].len;

        if (msgs[i].flags & (I2C_M_RECV_LEN | I2C_M_IGNORE_NAK))
            return -EOPNOTSUPP;

        if (ten[i]) {
            if (addr[i] > 0x3ff)
                return -EINVAL;
        } else if (addr[i] > 0x7f) {
            return -EINVAL;
        }

        if (len[i] && !msgs[i].buf)
            return -EINVAL;

        if (read[i] && !len[i]) {
            /*
             * A zero-length read has no data phase. Preserve the old
             * single-message behavior; reject it in a combined transfer.
             */
            if (num == 1)
                return 0;
            return -EINVAL;
        }

        if (len[i] > CH9117_I2C_MAX_XFER)
            return -EINVAL;

        data_block_len[i] = read[i] ? 0 : ALIGN(len[i], 4);
        req_len += CH9117_I2C_BULK_BLK_SIZE + data_block_len[i];
        resp_len += CH9117_I2C_BULK_RESP_BLK_SIZE + (read[i] ? ALIGN(len[i], 4) : 0);
        if (req_len > USB_I3C_BULK_BUF_SIZE || resp_len > USB_I3C_BULK_BUF_SIZE)
            return -EINVAL;
    }

    memset(ch9117_usb->bulk_out_buf, 0, req_len);

    /* Bulk Request Transfer Header: Tag=0 (Regular), D=0. */
    req_dw0 = 0;
    put_unaligned_le32(req_dw0, ch9117_usb->bulk_out_buf);

    /*
     * Build the Command Blocks in msgs[] order. This supports both
     * read-then-write and write-then-read two-message transfers.
     */
    off = CH9117_I2C_BULK_REQ_HDR_SIZE;
    for (i = 0; i < num; i++) {
        request_id[i] = ch9117_i2c_alloc_request_id(ch9117_usb);
        req_dw1 = request_id[i] | ((!read[i] && len[i]) ? BIT(16) : 0);

        cd_dw0 = (CH9117_I2C_BULK_CMD_TYPE & GENMASK(2, 0)) | (read[i] ? BIT(3) : 0);
        if (ten[i]) {
            /*
             * 10-bit address: bit8=1, upper 3 bits hold EH[6:4], lower 7 bits
             * hold TARGET_ADDRESS[15:9].
             */
            cd_dw0 |= BIT(8) | (((addr[i] >> 7) & GENMASK(2, 0)) << 4) |
                      ((addr[i] & GENMASK(6, 0)) << 9);
        } else {
            cd_dw0 |= (addr[i] & GENMASK(6, 0)) << 9;
        }
        cd_dw1 = 0;
        cd_dw2 = len[i] & GENMASK(21, 0);
        cd_dw3 = 0;

        put_unaligned_le32(req_dw1, ch9117_usb->bulk_out_buf + off);
        put_unaligned_le32(cd_dw0, ch9117_usb->bulk_out_buf + off + 4);
        put_unaligned_le32(cd_dw1, ch9117_usb->bulk_out_buf + off + 8);
        put_unaligned_le32(cd_dw2, ch9117_usb->bulk_out_buf + off + 12);
        put_unaligned_le32(cd_dw3, ch9117_usb->bulk_out_buf + off + 16);

        DRV_DEBUG(&ch9117_usb->intf->dev,
                  "%s: msg[%d] rid=%u addr=0x%02x read=%u len=%u blk=0x%08x "
                  "cd=(0x%08x,0x%08x,0x%08x,0x%08x)\n",
                  __func__, i, (unsigned int)request_id[i], (unsigned int)addr[i],
                  (unsigned int)read[i], len[i], req_dw1, cd_dw0, cd_dw1, cd_dw2, cd_dw3);

        if (!read[i] && len[i])
            memcpy(ch9117_usb->bulk_out_buf + off + CH9117_I2C_BULK_BLK_SIZE, msgs[i].buf,
                   len[i]);

        off += CH9117_I2C_BULK_BLK_SIZE + data_block_len[i];
    }

    ret = ch9117_i2c_bulk_transfer_out(ch9117_usb, req_len, ch9117_usb->bulk_out_buf);
    if (ret)
        return ret;

    ret = ch9117_i2c_bulk_transfer_in(ch9117_usb, USB_I3C_BULK_BUF_SIZE,
                                      ch9117_usb->bulk_in_buf, &actual);
    if (ret)
        return ret;

    if (actual < CH9117_I2C_BULK_RESP_HDR_SIZE + CH9117_I2C_BULK_RESP_BLK_SIZE) {
        dev_err(&ch9117_usb->intf->dev, "I2C: bulk response too short (actual=%d)\n", actual);
        return -EIO;
    }

    /*
     * Parse all Response Blocks. A read may be split into several blocks
     * with the same Request ID (SUCCESS_IN_PROGRESS followed by SUCCESS).
     */
    off = CH9117_I2C_BULK_RESP_HDR_SIZE;
    while (off + CH9117_I2C_BULK_RESP_BLK_SIZE <= actual) {
        resp_id = get_unaligned_le16(ch9117_usb->bulk_in_buf + off);
        flags = get_unaligned_le16(ch9117_usb->bulk_in_buf + off + 2);
        desc = get_unaligned_le32(ch9117_usb->bulk_in_buf + off + 4);
        dlen = desc & GENMASK(21, 0);
        status = (desc >> 28) & GENMASK(3, 0);
        dstart = off + CH9117_I2C_BULK_RESP_BLK_SIZE;

        for (idx = 0; idx < num; idx++) {
            if (request_id[idx] == resp_id)
                break;
        }
        if (idx == num) {
            dev_err(&ch9117_usb->intf->dev, "I2C: unexpected response id %u\n",
                    (unsigned int)resp_id);
            return -EIO;
        }

        DRV_DEBUG(&ch9117_usb->intf->dev,
                  "I2C resp: msg=%d off=%d id=%u flags=0x%04x dlen=%u status=0x%x "
                  "actual=%d total=%u\n",
                  idx, off, (unsigned int)resp_id, flags, dlen, status, actual, total[idx]);

        if (done[idx]) {
            dev_err(&ch9117_usb->intf->dev, "I2C: duplicate response for msg %d\n", idx);
            return -EIO;
        }

        /* flags bit9 = Attempted */
        if (!(flags & BIT(9))) {
            dev_err(&ch9117_usb->intf->dev, "I2C: response not attempted (msg=%d)\n", idx);
            return -EIO;
        }

        if (dstart + ALIGN(dlen, 4) > (u32)actual) {
            dev_err(&ch9117_usb->intf->dev,
                    "I2C: response data exceeds buffer (off=%d dlen=%u actual=%d)\n", off, dlen,
                    actual);
            return -EIO;
        }

        if (!read[idx]) {
            if (status != CH9117_I2C_RESP_SUCCESS) {
                if (status == CH9117_I2C_RESP_I2C_ERROR) {
                    /*
                     * A missing ACK from addr is normal during i2cdetect
                     * scanning. Do not log an error; return -ENXIO as
                     * Linux convention dictates.
                     */
                    DRV_DEBUG(&ch9117_usb->intf->dev, "I2C NACK/transfer error addr=0x%02x\n",
                              (unsigned int)addr[idx]);
                    return -ENXIO;
                }

                dev_err(&ch9117_usb->intf->dev,
                        "I2C: bulk response error status 0x%x (msg=%d)\n", status, idx);
                return -EIO;
            }

            done[idx] = true;
            off = dstart + ALIGN(dlen, 4);
            continue;
        }

        if (status != CH9117_I2C_RESP_SUCCESS &&
            status != CH9117_I2C_RESP_SUCCESS_IN_PROGRESS) {
            if (status == CH9117_I2C_RESP_I2C_ERROR) {
                /*
                 * A missing ACK from addr is normal during i2cdetect
                 * scanning. Do not log an error; return -ENXIO as Linux
                 * convention dictates.
                 */
                DRV_DEBUG(&ch9117_usb->intf->dev, "I2C NACK/transfer error addr=0x%02x\n",
                          (unsigned int)addr[idx]);
                return -ENXIO;
            }

            dev_err(&ch9117_usb->intf->dev, "I2C: bulk response error status 0x%x (msg=%d)\n",
                    status, idx);
            return -EIO;
        }

        /* flags bit8 = HasData; dlen 0 is allowed for the final empty response */
        if (dlen && !(flags & BIT(8))) {
            dev_err(&ch9117_usb->intf->dev,
                    "I2C: read response has data but HasData=0 (dlen=%u)\n", dlen);
            return -EIO;
        }

        copy = min_t(u32, dlen, len[idx] - total[idx]);
        if (copy) {
            if (!msgs[idx].buf)
                return -EINVAL;
            memcpy(msgs[idx].buf + total[idx], ch9117_usb->bulk_in_buf + dstart, copy);
        }
        if (copy != dlen) {
            dev_err(&ch9117_usb->intf->dev, "I2C: read overflow msg=%d dlen=%u room=%u\n", idx,
                    dlen, len[idx] - total[idx]);
            return -EIO;
        }
        total[idx] += copy;
        off = dstart + ALIGN(dlen, 4);

        if (status == CH9117_I2C_RESP_SUCCESS) {
            if (total[idx] < len[idx]) {
                dev_err(&ch9117_usb->intf->dev, "I2C: short read msg=%d total=%u len=%u\n", idx,
                        total[idx], len[idx]);
                return -EIO;
            }
            done[idx] = true;
        }

        /* status == SUCCESS_IN_PROGRESS: continue with the next Block for this msg */
    }

    for (i = 0; i < num; i++) {
        if (!done[i]) {
            dev_err(&ch9117_usb->intf->dev,
                    "I2C: incomplete response for msg %d (actual=%d off=%d)\n", i, actual, off);
            return -EIO;
        }
    }

    return 0;
}

static int ch9117_i2c_xfer(struct i2c_adapter *adap, struct i2c_msg *msgs, int num)
{
    struct ch9117_usb_dev *ch9117_usb = i2c_get_adapdata(adap);
    int ret;

    DRV_DEBUG(&ch9117_usb->intf->dev, "%s: num=%d\n", __func__, num);

    if (!ch9117_usb || !ch9117_usb->i2c.registered)
        return -ENODEV;

    if (num <= 0)
        return -EINVAL;

    mutex_lock(&ch9117_usb->io_mutex);

    ret = ch9117_i2c_set_config(ch9117_usb);
    if (ret)
        goto out;

    if (num == 1) {
        ret = ch9117_i2c_bulk_xfer(ch9117_usb, msgs, 1);
    } else if (num == 2) {
        ret = ch9117_i2c_bulk_xfer(ch9117_usb, msgs, 2);
    } else {
        dev_err(&ch9117_usb->intf->dev, "I2C: num=%d messages not supported (max 2)\n", num);
        ret = -EIO;
    }

    if (!ret)
        ret = num;

out:
    mutex_unlock(&ch9117_usb->io_mutex);
    return ret;
}

static u32 ch9117_i2c_func(struct i2c_adapter *adap)
{
    return I2C_FUNC_I2C | I2C_FUNC_10BIT_ADDR | I2C_FUNC_SMBUS_EMUL;
}

static const struct i2c_algorithm ch9117_i2c_algorithm = {
    .master_xfer = ch9117_i2c_xfer,
    .functionality = ch9117_i2c_func,
};

#ifdef CH9117_I2C_AUTOPROBE
static int ch9117_i2c_autoprobe(struct ch9117_usb_dev *ch9117_usb)
{
    struct i2c_board_info info = {0};
    struct i2c_client *client;
    int irq = 0;

    strscpy(info.type, "i2cdev", sizeof(info.type));
    info.addr = 0x2a;
    info.irq = gpio_to_irq(ch9117_usb->gpio.chip.base + 0);

    client = i2c_new_client_device(&ch9117_usb->i2c.adapter, &info);
    if (IS_ERR(client)) {
        dev_err(&ch9117_usb->intf->dev, "failed to create I2C client %s at 0x%02x: %ld\n",
                info.type, info.addr, PTR_ERR(client));
        return PTR_ERR(client);
    }

    ch9117_usb->i2c.client = client;
    dev_info(&ch9117_usb->intf->dev, "I2C client %s created at 0x%02x, irq=%d\n", info.type,
             info.addr, irq);
    return 0;
}
#endif

int ch9117_i2c_register(struct ch9117_usb_dev *ch9117_usb)
{
    struct i2c_adapter *adap;
    int ret;

    DRV_DEBUG(&ch9117_usb->intf->dev, "%s\n", __func__);

    if (!ch9117_usb || !ch9117_usb->intf)
        return -EINVAL;

    if (ch9117_usb->i2c.registered)
        return -EBUSY;

    mutex_lock(&ch9117_usb->io_mutex);
    ret = ch9117_i2c_set_config(ch9117_usb);
    mutex_unlock(&ch9117_usb->io_mutex);
    if (ret)
        return ret;

    adap = &ch9117_usb->i2c.adapter;
    adap->owner = THIS_MODULE;
    adap->class = 0;
    adap->algo = &ch9117_i2c_algorithm;
    adap->dev.parent = &ch9117_usb->intf->dev;
    snprintf(adap->name, sizeof(adap->name), "ch9117-i2c");
    i2c_set_adapdata(adap, ch9117_usb);

    ch9117_usb->i2c.registered = true;

    ret = i2c_add_adapter(adap);
    if (ret) {
        ch9117_usb->i2c.registered = false;
        dev_err(&ch9117_usb->intf->dev, "failed to add I2C adapter: %d\n", ret);
        return ret;
    }

    dev_info(&ch9117_usb->intf->dev, "I2C adapter registered as i2c-%d\n", adap->nr);

#ifdef CH9117_I2C_AUTOPROBE
    ret = ch9117_i2c_autoprobe(ch9117_usb);
    if (ret) {
        ch9117_i2c_unregister(ch9117_usb);
        return ret;
    }
#endif

    return 0;
}

void ch9117_i2c_unregister(struct ch9117_usb_dev *ch9117_usb)
{
    if (!ch9117_usb || !ch9117_usb->i2c.registered)
        return;

    if (ch9117_usb->i2c.client) {
        i2c_unregister_device(ch9117_usb->i2c.client);
        ch9117_usb->i2c.client = NULL;
    }

    i2c_del_adapter(&ch9117_usb->i2c.adapter);
    ch9117_usb->i2c.registered = false;
    ch9117_usb->i2c.param_valid = false;
}
