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
#include <linux/spi/spi.h>
#include <linux/gpio.h>

#include "ch9117_usb.h"

#define CH9117_SPI_REQ_SET_PARAM 0x21
#define CH9117_SPI_REQ_GET_PARAM 0x22
#define CH9117_SPI_REQ_CONFIG_CS 0x23

#define CH9117_SPI_INTERFACE       1
#define CH9117_SPI_PARAM_LEN       8
#define CH9117_SPI_CTRL_TIMEOUT_MS 1000

#define CH9117_SPI_BULK_CMD_TYPE      4
#define CH9117_SPI_BULK_REQ_DATA_OFF  24
#define CH9117_SPI_BULK_RESP_HDR_SIZE 4
#define CH9117_SPI_BULK_RESP_BLK_SIZE 12

#define CH9117_SPI_BULK_TIMEOUT_MS    2000
#define CH9117_SPI_BULK_DEMUX_RETRIES 8
#define CH9117_SPI_BULK_TAG_IBI       1
#define CH9117_SPI_BULK_TAG_CREDIT    3

/*
 * CH9117 uses a 24 MHz external crystal; the SPI maximum is 80 MHz, corresponding to FPCLK/2.
 * Therefore BR dividers are calculated with FPCLK = 160 MHz.
 */
#define CH9117_SPI_FPCLK_HZ 160000000U
#define CH9117_SPI_MAX_HZ   80000000U
#define CH9117_SPI_MIN_HZ   625000U
#define CH9117_SPI_MAX_XFER (USB_I3C_BULK_BUF_SIZE - CH9117_SPI_BULK_REQ_DATA_OFF)

#define CH9117_SPI_MAX_CS 4

/* GPIO_PARAM flag indicating that a GPIO is used as SPI CS */
#define CH9117_SPI_CS_GPIO_FLAG BIT(3)

/*
 * Automatically created SPI slaves.
 */
// #define CH9117_SPI_AUTOPROBE

/**
 * 683.59K 1.367M 2.734M 5.469M 10.938M 21.875M 43.75M 80M
 */
#define CH9117_SPI_SLAVE_MAX_HZ 10938000
#define CH9117_SPI_SLAVE_MODE   SPI_MODE_3

/* Bulk Response status codes (USB I3C Device Class Table 3-40) */
#define CH9117_SPI_RESP_SUCCESS             0x0
#define CH9117_SPI_RESP_SUCCESS_IN_PROGRESS 0x6
#define CH9117_SPI_RESP_SPI_ERROR           0xc

static int ch9117_spi_control_msg(struct ch9117_usb_dev *ch9117_usb, bool in, u8 request,
                                  u16 value, u16 index, void *data, u16 len)
{
    struct device *dev = &ch9117_usb->intf->dev;
    unsigned int pipe;
    u8 *buf = NULL;
    int ret;

    DRV_DEBUG(dev, "%s: %s req=0x%02x value=0x%04x index=0x%04x len=%u\n", __func__,
              in ? "IN" : "OUT", request, value, index, len);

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
                          value, index, buf, len, CH9117_SPI_CTRL_TIMEOUT_MS);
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
    if (ret)
        DRV_DEBUG(dev, "%s failed: %d\n", __func__, ret);
    kfree(buf);
    return ret;
}

/*
 * Send one SPI Bulk OUT request. The caller must hold io_mutex.
 */
static int ch9117_spi_bulk_transfer_out(struct ch9117_usb_dev *ch9117_usb, int out_len,
                                        u8 *out_buf)
{
    unsigned int ep_out = usb_endpoint_num(ch9117_usb->ep_bulk_out);
    u8 zlp = 0;
    int actual = 0, ret;

    if (!out_buf || out_len <= 0)
        return -EINVAL;

    if (READ_ONCE(ch9117_usb->disconnected))
        return -ENODEV;

    DRV_DEBUG(&ch9117_usb->intf->dev, "%s out_len=%d\n", __func__, out_len);
    DRV_DEBUG_HEXDUMP("ch9117 spi req: ", DUMP_PREFIX_NONE, 16, 1, out_buf, out_len, false);

    ret = usb_bulk_msg(ch9117_usb->udev, usb_sndbulkpipe(ch9117_usb->udev, ep_out), out_buf,
                       out_len, &actual, CH9117_SPI_BULK_TIMEOUT_MS);
    if (ret)
        return ret;
    if (actual != out_len)
        return -EIO;

    /* Append a ZLP when the length is a multiple of the endpoint max packet size; otherwise the
     * firmware keeps waiting */
    if (!(out_len % usb_endpoint_maxp(ch9117_usb->ep_bulk_out))) {
        ret = usb_bulk_msg(ch9117_usb->udev, usb_sndbulkpipe(ch9117_usb->udev, ep_out), &zlp, 0,
                           &actual, CH9117_SPI_BULK_TIMEOUT_MS);
        if (ret)
            return ret;
    }

    return 0;
}

/*
 * Read one response from SPI Bulk IN and demultiplex IBI/credit notifications by Tag.
 * The caller must hold io_mutex.
 */
static int ch9117_spi_bulk_transfer_in(struct ch9117_usb_dev *ch9117_usb, int in_len,
                                       u8 *in_buf, int *actual_len)
{
    unsigned int ep_in = usb_endpoint_num(ch9117_usb->ep_bulk_in);
    int actual = 0, ret;
    int i;

    if (!in_buf || !actual_len || in_len <= 0)
        return -EINVAL;

    if (READ_ONCE(ch9117_usb->disconnected))
        return -ENODEV;

    DRV_DEBUG(&ch9117_usb->intf->dev, "%s in_len=%d\n", __func__, in_len);

    for (i = 0; i < CH9117_SPI_BULK_DEMUX_RETRIES; i++) {
        ret = usb_bulk_msg(ch9117_usb->udev, usb_rcvbulkpipe(ch9117_usb->udev, ep_in), in_buf,
                           in_len, &actual, CH9117_SPI_BULK_TIMEOUT_MS);
        if (ret)
            return ret;

        if (actual > 0)
            DRV_DEBUG_HEXDUMP("ch9117 spi resp: ", DUMP_PREFIX_NONE, 16, 1, in_buf, actual,
                              false);

        if (actual < 4)
            return -EIO;

        switch (get_unaligned_le32(in_buf) & GENMASK(1, 0)) {
        case 0:
            *actual_len = actual;
            return 0;
        case CH9117_SPI_BULK_TAG_IBI:
        case CH9117_SPI_BULK_TAG_CREDIT:
            ch9117_i3c_handle_bulk_event(ch9117_usb, in_buf, actual);
            break;
        default:
            dev_err(&ch9117_usb->intf->dev, "SPI: unexpected bulk response tag 0x%x\n",
                    (unsigned int)(get_unaligned_le32(in_buf) & GENMASK(1, 0)));
            return -EIO;
        }
    }

    return -ETIMEDOUT;
}

static u8 ch9117_spi_speed_to_br(u32 speed_hz)
{
    u8 br;

    if (!speed_hz)
        speed_hz = 1000000;

    if (speed_hz > CH9117_SPI_MAX_HZ)
        speed_hz = CH9117_SPI_MAX_HZ;
    if (speed_hz < CH9117_SPI_MIN_HZ)
        speed_hz = CH9117_SPI_MIN_HZ;

    for (br = 0; br < 8; br++) {
        if ((CH9117_SPI_FPCLK_HZ >> (br + 1)) <= speed_hz)
            return br;
    }

    return 7;
}

static void ch9117_spi_build_param(struct spi_device *spi, u8 param[8])
{
    memset(param, 0, CH9117_SPI_PARAM_LEN);

    param[0] = CH9117_SPI_PARAM_LEN;

    /* SPI_MODE: bit0 CPHA, bit1 CPOL */
    if (spi->mode & SPI_CPHA)
        param[1] |= BIT(0);
    if (spi->mode & SPI_CPOL)
        param[1] |= BIT(1);

    /* Only 8-bit data width is supported; DFF = 0 */

    /* SPI_FIRSTBIT: bit0 LSBFIRST */
    if (spi->mode & SPI_LSB_FIRST)
        param[3] |= BIT(0);

    /* SPI_BAUDRATEPRESCALER: BR[2:0] */
    param[4] = ch9117_spi_speed_to_br(spi->max_speed_hz) & GENMASK(2, 0);

    /* SPI_DATA_DIRECTION: full duplex */
    param[5] = 0;

    /* SPI_ROLE: master mode */
    param[6] = BIT(0);

    /* SPI_INTER_CTRL: no interrupt */
    param[7] = 0;

    DRV_DEBUG_HEXDUMP("SPI param: ", DUMP_PREFIX_NONE, CH9117_SPI_PARAM_LEN, 1, param,
                      CH9117_SPI_PARAM_LEN, false);
}

static int ch9117_spi_set_config(struct ch9117_usb_dev *ch9117_usb, struct spi_device *spi)
{
    u8 param[CH9117_SPI_PARAM_LEN];
    u8 readback[CH9117_SPI_PARAM_LEN];
    int i, ret;

    DRV_DEBUG(&ch9117_usb->intf->dev, "%s speed=%u mode=0x%x\n", __func__, spi->max_speed_hz,
              spi->mode);

    ch9117_spi_build_param(spi, param);

    if (ch9117_usb->spi.param_valid &&
        !memcmp(ch9117_usb->spi.param, param, CH9117_SPI_PARAM_LEN)) {
        DRV_DEBUG(&ch9117_usb->intf->dev, "SPI param unchanged\n");
        return 0;
    }

    ret = ch9117_spi_control_msg(ch9117_usb, false, CH9117_SPI_REQ_SET_PARAM, 0,
                                 CH9117_SPI_INTERFACE, param, CH9117_SPI_PARAM_LEN);
    if (ret)
        return ret;

    /*
     * SET_SPI_PARAM is applied asynchronously; when complete, the firmware sends
     * an SPI_PARAM_CONFIG notification on the interrupt endpoint. No extra notification
     * path is added here; instead, read back and verify, with up to 10 retries.
     */
    for (i = 0; i < 10; i++) {
        msleep(10);

        ret = ch9117_spi_control_msg(ch9117_usb, true, CH9117_SPI_REQ_GET_PARAM, 0,
                                     CH9117_SPI_INTERFACE, readback, CH9117_SPI_PARAM_LEN);
        if (ret)
            continue;

        if (!memcmp(param, readback, CH9117_SPI_PARAM_LEN)) {
            memcpy(ch9117_usb->spi.param, param, CH9117_SPI_PARAM_LEN);
            ch9117_usb->spi.param_valid = true;
            DRV_DEBUG(&ch9117_usb->intf->dev, "SPI param applied after %d retry(ies)\n", i);
            return 0;
        }
    }

    dev_err(&ch9117_usb->intf->dev, "SPI param readback mismatch\n");
    return -EIO;
}

static int ch9117_spi_set_cs(struct ch9117_usb_dev *ch9117_usb, struct spi_device *spi,
                             bool active)
{
    unsigned int cs = spi_get_chipselect(spi, 0);
    u16 value;
    int ret;

    DRV_DEBUG(&ch9117_usb->intf->dev, "%s: set CS%u %s\n", __func__, cs,
              active ? "active" : "inactive");

    if (spi->mode & SPI_NO_CS)
        return 0;

    if (cs >= CH9117_SPI_MAX_CS)
        return -EINVAL;

    if (spi->mode & SPI_CS_HIGH)
        active = !active;

    value = (cs << 1) | (active ? 1 : 0);

    ret = ch9117_spi_control_msg(ch9117_usb, false, CH9117_SPI_REQ_CONFIG_CS, value,
                                 CH9117_SPI_INTERFACE, NULL, 0);
    DRV_DEBUG(&ch9117_usb->intf->dev, "%s: CS%u %s ret=%d\n", __func__, cs,
              active ? "active" : "inactive", ret);
    return ret;
}

static u16 ch9117_spi_alloc_request_id(struct ch9117_usb_dev *ch9117_usb)
{
    u16 id = ch9117_usb->next_request_id;

    if (!id)
        id = 1;

    ch9117_usb->next_request_id = id + 1;
    if (!ch9117_usb->next_request_id)
        ch9117_usb->next_request_id = 1;

    return id;
}

/*
 * Send one SPI Bulk Request and parse the corresponding Bulk Response.
 *
 * read == false: the request carries tx data (Data Block must be 4-byte aligned).
 * read == true : the response Data Block is copied back to rx.
 *
 * The caller must hold ch9117_usb->io_mutex.
 */
static int ch9117_spi_bulk_xfer(struct ch9117_usb_dev *ch9117_usb, struct spi_device *spi,
                                bool read, const u8 *tx, u32 len, int cs_change, u8 *rx)
{
    u32 data_block_len = read ? 0 : ALIGN(len, 4);
    u32 req_len = CH9117_SPI_BULK_REQ_DATA_OFF + data_block_len;
    unsigned int cs = spi_get_chipselect(spi, 0);
    bool has_data = !read && len;
    u16 request_id;
    u32 req_dw0, req_dw1, cd_dw0, cd_dw1, cd_dw2, cd_dw3;
    u32 hdr, flags, desc, dlen, status = CH9117_SPI_RESP_SPI_ERROR;
    u32 total = 0, copy;
    u16 resp_id;
    int actual = 0, ret;
    int off, dstart;

    DRV_DEBUG(&ch9117_usb->intf->dev, "%s: %s CS%d len=%u cs_change=%d\n", __func__,
              read ? "read" : "write", cs, len, cs_change);

    if (len > CH9117_SPI_MAX_XFER)
        return -EINVAL;

    if (req_len > USB_I3C_BULK_BUF_SIZE)
        return -EINVAL;

    request_id = ch9117_spi_alloc_request_id(ch9117_usb);
    DRV_DEBUG(&ch9117_usb->intf->dev, "SPI request_id=%u req_len=%u\n", request_id, req_len);

    /*
     * Bulk Request Header: Tag=0 (Regular), D=0.
     * Command Block Header: RequestID + HasData (write operations carry a Data Block).
     */
    req_dw0 = 0;
    req_dw1 = request_id | (has_data ? BIT(16) : 0);

    cd_dw0 = (CH9117_SPI_BULK_CMD_TYPE & GENMASK(2, 0)) | (read ? BIT(3) : 0) |
             (((cs & GENMASK(3, 0))) << 8) | (cs_change ? 0 : BIT(12));
    cd_dw1 = 0;
    cd_dw2 = len & GENMASK(21, 0);
    cd_dw3 = 0;

    memset(ch9117_usb->bulk_out_buf, 0, req_len);
    put_unaligned_le32(req_dw0, ch9117_usb->bulk_out_buf + 0);
    put_unaligned_le32(req_dw1, ch9117_usb->bulk_out_buf + 4);
    put_unaligned_le32(cd_dw0, ch9117_usb->bulk_out_buf + 8);
    put_unaligned_le32(cd_dw1, ch9117_usb->bulk_out_buf + 12);
    put_unaligned_le32(cd_dw2, ch9117_usb->bulk_out_buf + 16);
    put_unaligned_le32(cd_dw3, ch9117_usb->bulk_out_buf + 20);

    if (!read && len && tx)
        memcpy(ch9117_usb->bulk_out_buf + CH9117_SPI_BULK_REQ_DATA_OFF, tx, len);

    ret = ch9117_spi_bulk_transfer_out(ch9117_usb, req_len, ch9117_usb->bulk_out_buf);
    if (ret)
        return ret;

    ret = ch9117_spi_bulk_transfer_in(ch9117_usb, USB_I3C_BULK_BUF_SIZE,
                                      ch9117_usb->bulk_in_buf, &actual);
    if (ret)
        return ret;

    if (actual < CH9117_SPI_BULK_RESP_HDR_SIZE + CH9117_SPI_BULK_RESP_BLK_SIZE) {
        dev_err(&ch9117_usb->intf->dev, "SPI: bulk response too short (actual=%d)\n", actual);
        return -EIO;
    }

    hdr = get_unaligned_le32(ch9117_usb->bulk_in_buf);
    if ((hdr & GENMASK(1, 0)) != 0) {
        dev_err(&ch9117_usb->intf->dev, "SPI: unexpected bulk response tag %u\n",
                (unsigned int)(hdr & GENMASK(1, 0)));
        return -EIO;
    }

    /* A single Bulk IN may contain multiple Response Blocks */
    off = CH9117_SPI_BULK_RESP_HDR_SIZE;
    while (off + CH9117_SPI_BULK_RESP_BLK_SIZE <= actual) {
        resp_id = get_unaligned_le16(ch9117_usb->bulk_in_buf + off);
        flags = get_unaligned_le16(ch9117_usb->bulk_in_buf + off + 2);
        desc = get_unaligned_le32(ch9117_usb->bulk_in_buf + off + 4);
        dlen = desc & GENMASK(21, 0);
        status = (desc >> 28) & GENMASK(3, 0);
        dstart = off + CH9117_SPI_BULK_RESP_BLK_SIZE;

        DRV_DEBUG(&ch9117_usb->intf->dev,
                  "SPI resp: off=%d id=%u flags=0x%04x dlen=%u status=0x%x "
                  "actual=%d total=%u\n",
                  off, resp_id, flags, dlen, status, actual, total);

        if (resp_id != request_id) {
            dev_err(&ch9117_usb->intf->dev, "SPI: response id mismatch (req=%u resp=%u)\n",
                    (unsigned int)request_id, (unsigned int)resp_id);
            return -EIO;
        }

        /* flags bit9 = Attempted */
        if (!(flags & BIT(9)))
            return -EIO;

        if (dstart + ALIGN(dlen, 4) > (u32)actual) {
            dev_err(&ch9117_usb->intf->dev,
                    "SPI: response data exceeds buffer (off=%d dlen=%u actual=%d)\n", off, dlen,
                    actual);
            return -EIO;
        }

        if (!read) {
            if (status != CH9117_SPI_RESP_SUCCESS) {
                if (status == CH9117_SPI_RESP_SPI_ERROR)
                    dev_err(&ch9117_usb->intf->dev, "SPI transfer error\n");
                else
                    dev_err(&ch9117_usb->intf->dev, "SPI: bulk response error status 0x%x\n",
                            status);
                return -EIO;
            }
            goto done;
        }

        if (status != CH9117_SPI_RESP_SUCCESS &&
            status != CH9117_SPI_RESP_SUCCESS_IN_PROGRESS) {
            if (status == CH9117_SPI_RESP_SPI_ERROR)
                dev_err(&ch9117_usb->intf->dev, "SPI transfer error\n");
            else
                dev_err(&ch9117_usb->intf->dev, "SPI: bulk response error status 0x%x\n",
                        status);
            return -EIO;
        }

        /* flags bit8 = HasData; dlen=0 is allowed for the final empty response */
        if (dlen && !(flags & BIT(8))) {
            dev_err(&ch9117_usb->intf->dev,
                    "SPI: read response has data but HasData=0 (dlen=%u)\n", dlen);
            return -EIO;
        }

        copy = min_t(u32, dlen, len - total);
        if (copy) {
            if (!rx)
                return -EINVAL;
            memcpy(rx + total, ch9117_usb->bulk_in_buf + dstart, copy);
        }
        total += copy;

        off = dstart + ALIGN(dlen, 4);

        if (status == CH9117_SPI_RESP_SUCCESS) {
            if (total < len) {
                dev_err(&ch9117_usb->intf->dev, "SPI: short read total=%u len=%u\n", total,
                        len);
                return -EIO;
            }
            goto done;
        }

        /* status == SUCCESS_IN_PROGRESS: continue with the next Block in the same buffer */
    }

    /*
     * Only one Bulk IN is read; all Response Blocks should be in the same buffer.
     * If a Block is still in progress after parsing, the response is incomplete.
     */
    if (status != CH9117_SPI_RESP_SUCCESS) {
        dev_err(&ch9117_usb->intf->dev,
                "SPI: incomplete bulk response (actual=%d off=%d status=0x%x)\n", actual, off,
                status);
        return -EIO;
    }

done:
    DRV_DEBUG(&ch9117_usb->intf->dev, "%s done: total=%u\n", __func__, total);
    return 0;
}

static int ch9117_spi_transfer_one(struct ch9117_usb_dev *ch9117_usb, struct spi_device *spi,
                                   struct spi_transfer *xfer)
{
    int ret;

    DRV_DEBUG(&ch9117_usb->intf->dev, "%s len=%u tx=%d rx=%d cs_change=%d\n", __func__,
              xfer->len, xfer->tx_buf ? 1 : 0, xfer->rx_buf ? 1 : 0, xfer->cs_change ? 1 : 0);

    if (!xfer->tx_buf && !xfer->rx_buf)
        return -EINVAL;

    if (!xfer->len)
        return 0;

    if (xfer->len > CH9117_SPI_MAX_XFER)
        return -EINVAL;

    /*
     * The protocol RW bit represents one direction at a time. For transfers with both
     * tx and rx, process them as write-then-read to keep CS active for the whole message.
     */
    if (xfer->tx_buf) {
        ret = ch9117_spi_bulk_xfer(ch9117_usb, spi, false, xfer->tx_buf, xfer->len,
                                   xfer->cs_change, NULL);
        if (ret)
            return ret;
    }

    if (xfer->rx_buf) {
        ret = ch9117_spi_bulk_xfer(ch9117_usb, spi, true, NULL, xfer->len, xfer->cs_change,
                                   xfer->rx_buf);
        if (ret)
            return ret;
    }

    DRV_DEBUG(&ch9117_usb->intf->dev, "%s done\n", __func__);
    return 0;
}

static int ch9117_spi_transfer_one_message(struct spi_controller *ctlr, struct spi_message *msg)
{
    struct ch9117_usb_dev *ch9117_usb = spi_controller_get_devdata(ctlr);
    struct spi_transfer *xfer;
    bool cs_active = false;
    bool keep_cs = false;
    int ret = 0;

    DRV_DEBUG(&ch9117_usb->intf->dev, "%s: spi%d.%d len=%u\n", __func__, ctlr->bus_num,
              msg->spi->chip_select[0], msg->frame_length);

    mutex_lock(&ch9117_usb->io_mutex);

    ret = ch9117_spi_set_config(ch9117_usb, msg->spi);
    if (ret)
        goto out;

    ret = ch9117_spi_set_cs(ch9117_usb, msg->spi, true);
    if (ret)
        goto out;
    cs_active = true;

    list_for_each_entry(xfer, &msg->transfers, transfer_list)
    {
        ret = ch9117_spi_transfer_one(ch9117_usb, msg->spi, xfer);
        if (ret) {
            dev_err(&msg->spi->dev, "SPI transfer failed: %d\n", ret);
            break;
        }

        msg->actual_length += xfer->len;

        spi_transfer_delay_exec(xfer);

        if (xfer->cs_change) {
            if (list_is_last(&xfer->transfer_list, &msg->transfers)) {
                keep_cs = true;
            } else {
                ch9117_spi_set_cs(ch9117_usb, msg->spi, false);
                udelay(10);
                ch9117_spi_set_cs(ch9117_usb, msg->spi, true);
            }
        }
    }

out:
    if (cs_active && !keep_cs)
        ch9117_spi_set_cs(ch9117_usb, msg->spi, false);

    mutex_unlock(&ch9117_usb->io_mutex);

    DRV_DEBUG(&ch9117_usb->intf->dev, "%s done: actual=%u status=%d\n", __func__,
              msg->actual_length, ret);

    msg->status = ret;
    spi_finalize_current_message(ctlr);
    return ret;
}

static int ch9117_spi_setup(struct spi_device *spi)
{
    struct ch9117_usb_dev *ch9117_usb = spi_controller_get_devdata(spi->controller);
    int ret;

    if (!ch9117_usb || !ch9117_usb->intf)
        return -EINVAL;

    DRV_DEBUG(&spi->dev, "%s mode=0x%x speed=%u bpw=%u\n", __func__, spi->mode,
              spi->max_speed_hz, spi->bits_per_word);

    if (spi->bits_per_word && spi->bits_per_word != 8) {
        dev_err(&spi->dev, "only 8 bits per word is supported\n");
        return -EINVAL;
    }

    if (spi->mode & ~(SPI_CPOL | SPI_CPHA | SPI_LSB_FIRST | SPI_CS_HIGH | SPI_NO_CS)) {
        dev_err(&spi->dev, "unsupported SPI mode 0x%x\n", spi->mode);
        return -EINVAL;
    }

    if (spi->max_speed_hz > CH9117_SPI_MAX_HZ ||
        (spi->max_speed_hz && spi->max_speed_hz < CH9117_SPI_MIN_HZ)) {
        dev_err(&spi->dev, "unsupported SPI speed %u Hz\n", spi->max_speed_hz);
        return -EINVAL;
    }

    mutex_lock(&ch9117_usb->io_mutex);
    ret = ch9117_spi_set_config(ch9117_usb, spi);
    mutex_unlock(&ch9117_usb->io_mutex);

    DRV_DEBUG(&spi->dev, "%s ret=%d\n", __func__, ret);
    return ret;
}

#ifdef CH9117_SPI_AUTOPROBE
struct ch9117_spi_slave_config {
    const char *modalias;
    u8 chip_select;
    u32 max_speed_hz;
    u16 mode;
    int gpio_index; /* < 0: no IRQ */
};

/*
 * Autoprobe SPI slave table.
 * Each entry results in one spi_new_device() call; add or remove entries for the board.
 */
static const struct ch9117_spi_slave_config ch9117_spi_slave_configs[] = {
    /*
     * Example: add a second slave
     * {
     *     .modalias = "spidev",
     *     .chip_select = 0,
     *     .max_speed_hz = 1000000,
     *     .mode = SPI_MODE_0,
     *     .gpio_index = -1,
     * },
     */
};
#endif

static void ch9117_spi_autoprobe(struct ch9117_usb_dev *ch9117_usb)
{
#ifdef CH9117_SPI_AUTOPROBE
    struct spi_controller *ctlr = ch9117_usb->spi.controller;
    const struct ch9117_spi_slave_config *cfg;
    struct spi_board_info info;
    struct spi_device *slave;
    unsigned int i;
    int irq;

    DRV_DEBUG(&ch9117_usb->intf->dev, "%s\n", __func__);

    ch9117_usb->spi.num_slaves = 0;

    for (i = 0; i < ARRAY_SIZE(ch9117_spi_slave_configs); i++) {
        cfg = &ch9117_spi_slave_configs[i];
        memset(&info, 0, sizeof(info));
        irq = 0;

        if (cfg->chip_select >= CH9117_SPI_MAX_CS) {
            dev_warn(&ch9117_usb->intf->dev, "invalid chip select %u for %s\n",
                     cfg->chip_select, cfg->modalias);
            continue;
        }

        if (ch9117_usb->spi.num_slaves >= CH9117_SPI_MAX_SLAVES) {
            dev_warn(&ch9117_usb->intf->dev, "too many SPI slaves, skip %s\n", cfg->modalias);
            break;
        }

        info.bus_num = ctlr->bus_num;
        strscpy(info.modalias, cfg->modalias, sizeof(info.modalias));
        info.chip_select = cfg->chip_select;
        info.max_speed_hz = cfg->max_speed_hz;
        info.mode = cfg->mode;

        if (cfg->gpio_index >= 0) {
            if (!ch9117_usb->gpio.registered ||
                cfg->gpio_index >= ch9117_usb->gpio.chip.ngpio) {
                dev_warn(&ch9117_usb->intf->dev, "invalid GPIO%u for %s IRQ\n", cfg->gpio_index,
                         cfg->modalias);
            } else {
                irq = gpio_to_irq(ch9117_usb->gpio.chip.base + cfg->gpio_index);
                if (irq < 0) {
                    dev_warn(&ch9117_usb->intf->dev, "failed to map GPIO%u to IRQ: %d\n",
                             cfg->gpio_index, irq);
                    irq = 0;
                }
            }
        }
        info.irq = irq;

        DRV_DEBUG(&ch9117_usb->intf->dev,
                  "SPI autoprobe[%u]: bus=%d cs=%u speed=%u mode=0x%x irq=%d\n", i,
                  info.bus_num, info.chip_select, info.max_speed_hz, info.mode, info.irq);

        slave = spi_new_device(ctlr, &info);
        if (!slave) {
            dev_warn(&ch9117_usb->intf->dev, "failed to create SPI slave %s on spi%d.%d\n",
                     info.modalias, info.bus_num, info.chip_select);
            continue;
        }

        ch9117_usb->spi.slaves[ch9117_usb->spi.num_slaves++] = slave;
        dev_info(&ch9117_usb->intf->dev, "SPI slave %s created at spi%d.%d\n", info.modalias,
                 info.bus_num, info.chip_select);
    }
#endif
}

/*
 * CS1/CS2/CS3 use GPIO9/GPIO8/GPIO7 respectively; CS0 has no GPIO CS_FLAG
 * and is controlled only through CONFIG_CS_PIN.
 */
static const int ch9117_spi_cs_gpio[CH9117_SPI_MAX_CS] = {
    -1,
    9,
    8,
    7,
};

/*
 * Initialize SPI chip selects.
 *
 * cs_enabled[] is determined by the board connection: true enables the corresponding CS.
 * CS1/CS2/CS3 require setting the CS_FLAG of GPIO9/GPIO8/GPIO7;
 * all enabled CS lines are finally set inactive (high) through CONFIG_CS_PIN.
 */
static int ch9117_spi_init_cs(struct ch9117_usb_dev *ch9117_usb)
{
    u8 param[CH9117_GPIO_PARAM_LEN];
    u16 value;
    int i, gpio, ret = 0;
    int cs_ret;

    /* User selection of enabled CS lines; adjust according to the board connection */
    ch9117_usb->spi.cs_enabled[0] = true;
    ch9117_usb->spi.cs_enabled[1] = true;
    ch9117_usb->spi.cs_enabled[2] = true;
    ch9117_usb->spi.cs_enabled[3] = true;

    mutex_lock(&ch9117_usb->io_mutex);
    cs_ret = ch9117_gpio_read_param(ch9117_usb, param);
    if (cs_ret) {
        dev_err(&ch9117_usb->intf->dev, "SPI CS: read GPIO_PARAM failed: %d\n", cs_ret);
        ret = cs_ret;
    } else {
        param[0] = CH9117_GPIO_PARAM_LEN;

        for (i = 1; i < CH9117_SPI_MAX_CS; i++) {
            gpio = ch9117_spi_cs_gpio[i];

            if (ch9117_usb->spi.cs_enabled[i])
                param[1 + gpio] |= CH9117_SPI_CS_GPIO_FLAG;
            else
                param[1 + gpio] &= ~CH9117_SPI_CS_GPIO_FLAG;
        }

        cs_ret = ch9117_gpio_write_param(ch9117_usb, param);
        if (cs_ret) {
            dev_err(&ch9117_usb->intf->dev, "SPI CS: write GPIO_PARAM failed: %d\n", cs_ret);
            ret = cs_ret;
        }
    }
    mutex_unlock(&ch9117_usb->io_mutex);

    /* Set all enabled CS lines inactive (high) */
    for (i = 0; i < CH9117_SPI_MAX_CS; i++) {
        if (!ch9117_usb->spi.cs_enabled[i])
            continue;

        value = i << 1; /* CS_VALUE=0: drive high/release */
        cs_ret = ch9117_spi_control_msg(ch9117_usb, false, CH9117_SPI_REQ_CONFIG_CS, value,
                                        CH9117_SPI_INTERFACE, NULL, 0);
        if (cs_ret) {
            dev_err(&ch9117_usb->intf->dev, "SPI CS: set CS%d high failed: %d\n", i, cs_ret);
            if (!ret)
                ret = cs_ret;
            continue;
        }
        mdelay(10);
    }

    return ret;
}

int ch9117_spi_register(struct ch9117_usb_dev *ch9117_usb)
{
    struct spi_controller *ctlr;
    int ret;

    if (!ch9117_usb || !ch9117_usb->intf)
        return -EINVAL;

    if (ch9117_usb->spi.controller)
        return -EBUSY;

    DRV_DEBUG(&ch9117_usb->intf->dev, "%s\n", __func__);

    ctlr = spi_alloc_host(&ch9117_usb->intf->dev, 0);
    if (!ctlr)
        return -ENOMEM;

    ctlr->bus_num = -1;
    ctlr->num_chipselect = CH9117_SPI_MAX_CS;
    ctlr->mode_bits = SPI_CPOL | SPI_CPHA | SPI_LSB_FIRST | SPI_CS_HIGH | SPI_NO_CS;
    ctlr->bits_per_word_mask = SPI_BPW_MASK(8);
    ctlr->min_speed_hz = CH9117_SPI_MIN_HZ;
    ctlr->max_speed_hz = CH9117_SPI_MAX_HZ;
    ctlr->setup = ch9117_spi_setup;
    ctlr->transfer_one_message = ch9117_spi_transfer_one_message;

    spi_controller_set_devdata(ctlr, ch9117_usb);

    ch9117_usb->spi.controller = ctlr;
    ch9117_usb->spi.registered = false;
    ch9117_usb->spi.param_valid = false;

    ret = spi_register_controller(ctlr);
    if (ret) {
        spi_controller_put(ctlr);
        ch9117_usb->spi.controller = NULL;
        return ret;
    }

    DRV_DEBUG(&ch9117_usb->intf->dev, "SPI controller registered: bus=%d\n", ctlr->bus_num);

    ret = ch9117_spi_init_cs(ch9117_usb);
    if (ret)
        dev_warn(&ch9117_usb->intf->dev, "SPI CS initialization failed: %d\n", ret);

    ch9117_usb->spi.registered = true;

    dev_info(&ch9117_usb->intf->dev, "SPI master registered as spi%d\n", ctlr->bus_num);

    ch9117_spi_autoprobe(ch9117_usb);

    DRV_DEBUG(&ch9117_usb->intf->dev, "%s done\n", __func__);
    return 0;
}

void ch9117_spi_unregister(struct ch9117_usb_dev *ch9117_usb)
{
    unsigned int i;

    if (!ch9117_usb || !ch9117_usb->spi.controller)
        return;

    DRV_DEBUG(&ch9117_usb->intf->dev, "%s\n", __func__);

    for (i = 0; i < ch9117_usb->spi.num_slaves; i++) {
        if (ch9117_usb->spi.slaves[i]) {
            spi_unregister_device(ch9117_usb->spi.slaves[i]);
            ch9117_usb->spi.slaves[i] = NULL;
        }
    }
    ch9117_usb->spi.num_slaves = 0;

    if (ch9117_usb->spi.registered)
        spi_unregister_controller(ch9117_usb->spi.controller);
    else
        spi_controller_put(ch9117_usb->spi.controller);

    ch9117_usb->spi.controller = NULL;
    ch9117_usb->spi.registered = false;
    ch9117_usb->spi.param_valid = false;

    DRV_DEBUG(&ch9117_usb->intf->dev, "%s done\n", __func__);
}
