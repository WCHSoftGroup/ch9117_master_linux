#include <linux/module.h>
#include <linux/kernel.h>
#include <linux/printk.h>
#include <linux/usb.h>
#include <linux/slab.h>
#include <linux/mutex.h>
#include <linux/completion.h>
#include <linux/delay.h>
#include <linux/jiffies.h>
#include <linux/version.h>
#if LINUX_VERSION_CODE >= KERNEL_VERSION(6, 12, 0)
#include <linux/unaligned.h>
#else
#include <asm/unaligned.h>
#endif
#include <linux/list.h>
#include <linux/spinlock.h>
#include <linux/workqueue.h>
#include <linux/kfifo.h>
#include <linux/atomic.h>
#include <linux/uaccess.h>
#include <linux/debugfs.h>
#include <linux/fs.h>
#include <linux/i3c/device.h>
#include <linux/i3c/master.h>

#include "ch9117_usb.h"

#if LINUX_VERSION_CODE >= KERNEL_VERSION(7, 0, 0)
#define CH9117_I3C_XFER struct i3c_xfer
#else
#define CH9117_I3C_XFER struct i3c_priv_xfer
#endif

#define USB_I3C_REQ_CLEAR_FEATURE  0x01
#define USB_I3C_REQ_SET_FEATURE    0x03
#define USB_I3C_REQ_GET_CAPABILITY 0x04
#define USB_I3C_REQ_INITIALIZE_BUS 0x05
#define USB_I3C_REQ_GET_TDT        0x06
#define USB_I3C_REQ_SET_TDT_CONFIG 0x07
#define USB_I3C_REQ_CHANGE_DA      0x08
#define USB_I3C_REQ_GET_DA_RESULT  0x09
#define USB_I3C_REQ_GET_BUF_AVAIL  0x0A
/**
 * Table 3-18: IBI_CREDIT_UPDATE Request Fields
 * Figure 3-4: IBI Credits Data Structure
 */
#define USB_I3C_REQ_IBI_CREDIT_UPDATE 0x0C
#define USB_I3C_REQ_TRIGGER_DISCOVERY 0x0D
#define USB_I3C_REQ_ABORT_BULK        0x0E

#define USB_I3C_AAM_CONTROLLER_DECIDED 0
#define USB_I3C_AAM_ENTER_DAA          1
#define USB_I3C_AAM_SETAASA            2

#define USB_I3C_CLEAR_FEATURE_I3C_BUS 1

#define USB_I3C_DR_CONTROLLER       1
#define USB_I3C_DR_TARGET           2
#define USB_I3C_DR_TARGET_SECONDARY 3

#define USB_I3C_DT_AWARE           1
#define USB_I3C_DT_NOT_AWARE       2
#define USB_I3C_DT_AWARE_FROM_HOST 3

#define USB_I3C_ERR_NO_CAPABILITY 0xFF

#define USB_I3C_DTM_SDR      BIT(0)
#define USB_I3C_DTM_HDR_DDR  BIT(1)
#define USB_I3C_DTM_HDR_TS   BIT(2)
#define USB_I3C_DTM_HDR_BT   BIT(3)
#define USB_I3C_DTM_HDR_MASK (USB_I3C_DTM_HDR_DDR | USB_I3C_DTM_HDR_TS | USB_I3C_DTM_HDR_BT)

/* Selectors for SET_FEATURE / CLEAR_FEATURE (USB I3C DC Table 3-8/3-16) */
#define USB_I3C_SELECTOR_REGULAR_IBI 3

/* I3C_IBI notification codes (USB I3C DC Table 3-25) */
#define USB_I3C_IBI_CODE_NO_PAYLOAD_ACK   0x01
#define USB_I3C_IBI_CODE_WITH_PAYLOAD_ACK 0x02
#define USB_I3C_IBI_CODE_AUTO_CMD_PRREAD  0x03
#define USB_I3C_IBI_CODE_REG_IBI_NACK     0x04
#define USB_I3C_IBI_CODE_HOTJOIN_ACK      0x05
#define USB_I3C_IBI_CODE_HOTJOIN_NACK     0x06
#define USB_I3C_IBI_CODE_SEC_CTRL_ACK     0x07
#define USB_I3C_IBI_CODE_SEC_CTRL_NACK    0x08

/*
 * IBI Bulk Response (Tag=1h) and IBI Credit Update Ack (Tag=3h) share Bulk IN.
 * One IBI may be split by the firmware into multiple Bulk Responses; the Sequence ID
 * starts at 0 and increments until Footer.LB=1 marks the end of the IBI data.
 */
#define USB_I3C_BULK_TAG_REGULAR 0
#define USB_I3C_BULK_TAG_IBI     1
#define USB_I3C_BULK_TAG_CREDIT  3

#define USB_I3C_IBI_TIMEOUT_MS      1000
#define USB_I3C_IBI_BULK_TIMEOUT_MS 20  // 20
#define USB_I3C_IBI_BULK_READ_SIZE  512
#define USB_I3C_IBI_DEMUX_RETRIES   8
#define USB_I3C_IBI_READ_RETRIES    16
#define USB_I3C_IBI_DEFAULT_CREDITS 256

/* Only ACKed IBIs consume credit; return in batches to avoid one control transfer per IBI */
#define USB_I3C_IBI_CREDIT_BATCH       8
#define USB_I3C_IBI_CREDIT_MAX_TARGETS 8

static bool usb_i3c_ibi_timestamp = false;

#define USB_I3C_CAP_HDR_SIZE 4
#define USB_I3C_CAP_MAX_SIZE 4096

#define USB_I3C_CAP_DW_OFF(n) ((n) * 4)

#define USB_I3C_CTRL_TIMEOUT_MS      1000
#define USB_I3C_BUS_INIT_TIMEOUT_MS  3000
#define USB_I3C_DISCOVERY_TIMEOUT_MS 3000

#define USB_I3C_TDT_HDR_SIZE      4
#define USB_I3C_TDT_ENTRY_SIZE    16
#define USB_I3C_TDT_MAX_SIZE      8192
#define USB_I3C_TDT_READ_DELAY_MS 100

/* SET_TARGET_DEVICE_CONFIG data layout: 4-byte header + N x 8-byte entries */
#define USB_I3C_TDT_CFG_HDR_SIZE   4
#define USB_I3C_TDT_CFG_ENTRY_SIZE 8

#define USB_I3C_BULK_TIMEOUT_MS 2000

/* Maximum Data Block bytes printed by the structured Bulk Request/Response dump */
#define USB_I3C_DUMP_MAX 32

#define USB_I3C_BULK_DEPENDENT 0

#define USB_I3C_BULK_CMD_REGULAR        0
#define USB_I3C_BULK_CMD_CCC_WITHOUT_DB 1
#define USB_I3C_BULK_CMD_CCC_WITH_DB    2
#define USB_I3C_BULK_EH_TERM_ANY_ERR    0
#define USB_I3C_BULK_TM_SDR             0
#define USB_I3C_BULK_TR_2MHZ            0

/* Bulk Request: 4-byte header, 4-byte Command Block Header, 16-byte Descriptor */
#define USB_I3C_BULK_HDR_SIZE     4
#define USB_I3C_BULK_BLK_HDR_SIZE 4
#define USB_I3C_BULK_CMD_SIZE     16

/* Fixed Bulk Request field offsets (USB I3C DC Figure 3-8 / Figure 3-9) */
#define USB_I3C_BULK_REQ_DW0_OFF    0
#define USB_I3C_BULK_REQ_DW1_OFF    4
#define USB_I3C_BULK_REQ_CD_DW0_OFF 8
#define USB_I3C_BULK_REQ_CD_DW1_OFF 12
#define USB_I3C_BULK_REQ_CD_DW2_OFF 16
#define USB_I3C_BULK_REQ_CD_DW3_OFF 20
#define USB_I3C_BULK_REQ_DATA_OFF   24
/* Bulk Response: 4-byte header; Response Block Header + Descriptor = 12 bytes */
#define USB_I3C_BULK_RESP_HDR_SIZE 4
#define USB_I3C_BULK_RESP_BLK_SIZE 12
/*
 * Maximum number of segments allowed in one i3c_xfers(). I3C device drivers normally
 * use 1-2 segments; extra headroom is reserved. Exceeding it returns -EOPNOTSUPP to avoid VLAs
 * on the stack.
 */
#define USB_I3C_MAX_XFERS 64

#define USB_I3C_RESP_SUCCESS             0x00
#define USB_I3C_RESP_CRC_ERR             0x01
#define USB_I3C_RESP_PARITY_ERR          0x02
#define USB_I3C_RESP_ADDR_HDR_ERR        0x04
#define USB_I3C_RESP_TARGET_NACK         0x05
#define USB_I3C_RESP_SUCCESS_IN_PROGRESS 0x06
#define USB_I3C_RESP_SHORT_READ          0x07

static inline struct ch9117_usb_dev *to_ch9117_usb_dev(struct i3c_master_controller *m)
{
    return container_of(m, struct ch9117_usb_dev, i3c.i3c_master);
}

static int usb_i3c_control_msg(struct ch9117_usb_dev *ch9117_usb, bool in, u8 request,
                               u16 value, u16 index, void *data, u16 len)
{
    struct device *dev = &ch9117_usb->intf->dev;
    const char *dir = in ? "IN" : "OUT";
    unsigned int pipe;
    u8 *buf = NULL;
    int ret;

    if (len) {
        buf = kmalloc(len, GFP_KERNEL);
        if (!buf)
            return -ENOMEM;
        if (!in) {
            memcpy(buf, data, len);
        }
    }

    pipe = in ? usb_rcvctrlpipe(ch9117_usb->udev, 0) : usb_sndctrlpipe(ch9117_usb->udev, 0);

    DRV_DEBUG(dev, "control %s: req=0x%02x value=0x%04x index=0x%04x len=%u\n", dir, request,
              value, index, len);
    if (!in && len)
        DRV_DEBUG_HEXDUMP("control OUT data: ", DUMP_PREFIX_NONE, 16, 1, buf, len, false);

    ret = usb_control_msg(ch9117_usb->udev, pipe, request,
                          (in ? USB_DIR_IN : USB_DIR_OUT) | USB_TYPE_CLASS |
                              USB_RECIP_INTERFACE,
                          value, index, buf, len, USB_I3C_CTRL_TIMEOUT_MS);
    if (ret < 0) {
        dev_err(dev, "control %s req=0x%02x len=%u failed: %d\n", dir, request, len, ret);
        goto out;
    }
    if (ret != len) {
        dev_err(dev, "control %s req=0x%02x short transfer: %d/%u\n", dir, request, ret, len);
        ret = -EIO;
        goto out;
    }

    if (in && len)
        memcpy(data, buf, len);
    ret = 0;

out:
    kfree(buf);
    return ret;
}

/**
 * usb_i3c_parse_capability - Parse the I3C Capability data structure
 *
 * Specification mapping (USB I3C Device Class Revision 1.1):
 *   Request: Section 3.3.2.6, Table 3-11 (GET_I3C_CAPABILITY)
 *   Layout:  Section 3.4.6, Figure 3-5 (I3C Capability Data Structure)
 *   Fields:  Section 3.4.6, Table 3-34 (I3C Capability Data Structure Fields)
 */
static void usb_i3c_parse_capability(struct ch9117_usb_dev *ch9117_usb,
                                     struct usb_i3c_caps *caps, const u8 *buf, u16 total)
{
    struct device *dev = &ch9117_usb->intf->dev;
    u32 dw[10] = {};
    char line[ARRAY_SIZE(dw) * 16 + 1];
    u32 tmec_off = USB_I3C_CAP_DW_OFF(10);
    u32 target_off;
    u16 tmec_len;
    int ndw, i;
    int len = 0;
    int ntargets, trailing;

    DRV_DEBUG(&ch9117_usb->intf->dev, "%s\n", __func__);

    line[0] = '\0';

    ndw = min_t(int, total / 4, ARRAY_SIZE(dw));
    for (i = 0; i < ndw; i++) {
        dw[i] = get_unaligned_le32(buf + USB_I3C_CAP_DW_OFF(i));

        len += scnprintf(line + len, sizeof(line) - len, "%sDW%d=0x%08x", i ? " " : "", i,
                         dw[i]);
    }
    DRV_DEBUG(dev, "I3C caps (%d DW): %s\n", ndw, line);

    /* DW0: I3C Capability Header */
    caps->total_length = dw[0] & 0xffff;
    caps->device_role = (dw[0] >> 16) & 0x3;
    caps->data_type = (dw[0] >> 18) & 0x3;
    caps->error_code = (dw[0] >> 24) & 0xff;

    if (caps->error_code == USB_I3C_ERR_NO_CAPABILITY) {
        return;
    }
    if (ndw < 2) {
        dev_err(dev, "  I3C Device Data missing (total=%u)\n", total);
        return;
    }

    /* DW1: I3C_DEVICE_CAPABILITY */
    caps->static_addr = dw[1] & GENMASK(6, 0);
    caps->devices_present = (dw[1] >> 8) & 0xff;
    caps->hcr = !!(dw[1] & BIT(20));
    caps->hjc = !!(dw[1] & BIT(21));
    caps->ibic = !!(dw[1] & BIT(22));
    caps->bus_init = !!(dw[1] & BIT(23));
    caps->prc = !!(dw[1] & BIT(24));
    caps->si = !!(dw[1] & BIT(25));
    caps->dpr = !!(dw[1] & BIT(26));
    caps->psdr = !!(dw[1] & BIT(27));
    caps->phdr = !!(dw[1] & BIT(28));
    caps->scpr = !!(dw[1] & BIT(31));

    /* DW2: MIPI I3C version */
    if (ndw > 2) {
        caps->mipi_i3c_minor = dw[2] & 0xffff;
        caps->mipi_i3c_major = dw[2] >> 16;
    }

    /* DW3: MIPI DisCo version */
    if (ndw > 3) {
        caps->mipi_disco_minor = dw[3] & 0xffff;
        caps->mipi_disco_major = dw[3] >> 16;
    }

    /* DW4: I2C DTR and I2C UDR1 */
    if (ndw > 4) {
        caps->i2c_dtr = dw[4] & 0xff;
        caps->i2c_udr1_khz = dw[4] >> 16;
    }

    /* DW5: I2C UDR2 / UDR3 */
    if (ndw > 5) {
        caps->i2c_udr2_khz = dw[5] & 0xffff;
        caps->i2c_udr3_khz = dw[5] >> 16;
    }

    /* DW6: I3C DTM / DTR / TMEC Length */
    if (ndw > 6) {
        caps->i3c_dtm = dw[6] & 0xff;
        caps->i3c_dtr = (dw[6] >> 8) & 0xff;
        caps->tmec_len = dw[6] >> 16;
    }

    /* DW7 / DW8: I3C UDR1 / UDR2 */
    if (ndw > 7) {
        caps->i3c_udr1_khz = dw[7];
    }
    if (ndw > 8) {
        caps->i3c_udr2_khz = dw[8];
    }

    /* DW9: Max IBI Payload Size */
    if (ndw > 9) {
        caps->max_ibi_payload = dw[9];
    }

    if (ndw < 9)
        dev_err(dev, "  truncated capability: only DW0..DW%d present\n", ndw - 1);

    /*
     * DW10 and later contain TMEC (length from DW6[31:16], DWORD-aligned),
     * followed by 0..N Target Device Configuration Data entries, 16 bytes each.
     */
    tmec_len = caps->tmec_len;
    target_off = total;

    if (total >= USB_I3C_CAP_DW_OFF(10)) {
        target_off = USB_I3C_CAP_DW_OFF(10);

        if (tmec_len) {
            if (tmec_off + tmec_len <= total) {
                target_off = ALIGN(tmec_off + tmec_len, 4);
                if (target_off > total)
                    target_off = total;
            } else {
                dev_err(dev, "  TMEC length %u exceeds capability length %u\n", tmec_len,
                        total);
                target_off = total;
            }
        }
    } else if (tmec_len) {
        dev_err(dev, "  TMEC length %u but no DW9 (total=%u)\n", tmec_len, total);
    }

    if (target_off + 16 <= total) {
        /* Infer the number of target configuration entries from the remaining length (16 bytes
         * each) */
        ntargets = (total - target_off) / 16;
        trailing = (total - target_off) % 16;

        if (trailing)
            dev_err(dev, "  %d trailing bytes after target configurations\n", trailing);
    } else {
        if (target_off < total)
            dev_err(dev, "  %u trailing bytes after TMEC/target area\n", total - target_off);
    }
}

static int usb_i3c_get_capability(struct ch9117_usb_dev *ch9117_usb, struct usb_i3c_caps *caps)
{
    struct device *dev = &ch9117_usb->intf->dev;
    u8 hdr[USB_I3C_CAP_HDR_SIZE];
    u8 *buf;
    u32 dw0;
    u16 total;
    int ret;

    DRV_DEBUG(dev, "%s\n", __func__);

    memset(caps, 0, sizeof(*caps));

    ret = usb_i3c_control_msg(ch9117_usb, true, USB_I3C_REQ_GET_CAPABILITY, 0, 1, hdr,
                              sizeof(hdr));
    if (ret)
        return ret;

    dw0 = get_unaligned_le32(hdr);
    total = dw0 & 0xffff;
    if ((total < USB_I3C_CAP_HDR_SIZE) || (total > USB_I3C_CAP_MAX_SIZE)) {
        dev_err(dev, "invalid I3C capability length %u\n", total);
        return -EINVAL;
    }
    if (total % 4)
        dev_err(dev, "capability length %u is not DWORD aligned\n", total);

    buf = kmalloc(total, GFP_KERNEL);
    if (!buf)
        return -ENOMEM;

    ret = usb_i3c_control_msg(ch9117_usb, true, USB_I3C_REQ_GET_CAPABILITY, 0, 1, buf, total);
    if (ret)
        goto out_free;

    usb_i3c_parse_capability(ch9117_usb, caps, buf, total);
    if (caps->total_length != total)
        dev_err(dev, "capability length changed: header=%u payload=%u\n", total,
                caps->total_length);
    if (caps->error_code == USB_I3C_ERR_NO_CAPABILITY) {
        dev_err(dev, "no I3C capability payload, assume basic I3C controller\n");
        caps->device_role = USB_I3C_DR_CONTROLLER;
        caps->data_type = USB_I3C_DT_NOT_AWARE;
        caps->bus_init = 0;
    }

out_free:
    kfree(buf);
    return ret;
}

/**
 * USB I3C DC Rev1.1
 * Table 3-13: INITIALIZE_I3C_BUS Request Fields
 * mode: Table 3-14: Address Assignment Mode Values
 */
static int usb_i3c_initialize_bus(struct ch9117_usb_dev *ch9117_usb, u16 mode, void *tdt,
                                  u16 tdt_len)
{
    DRV_DEBUG(&ch9117_usb->intf->dev, "%s\n", __func__);
    return usb_i3c_control_msg(ch9117_usb, false, USB_I3C_REQ_INITIALIZE_BUS, mode, 1, tdt,
                               tdt_len);
}

static int usb_i3c_clear_feature(struct ch9117_usb_dev *ch9117_usb, u16 selector,
                                 u8 target_addr)
{
    DRV_DEBUG(&ch9117_usb->intf->dev, "%s\n", __func__);
    return usb_i3c_control_msg(ch9117_usb, false, USB_I3C_REQ_CLEAR_FEATURE, selector,
                               target_addr, NULL, 0);
}

static void usb_i3c_reset_bus_init_wait(struct ch9117_usb_dev *ch9117_usb)
{
    DRV_DEBUG(&ch9117_usb->intf->dev, "%s\n", __func__);

    WRITE_ONCE(ch9117_usb->i3c.bus_init_code, 0xff);
    WRITE_ONCE(ch9117_usb->i3c.bus_init_done_flag, false);
    reinit_completion(&ch9117_usb->i3c.bus_init_done);
}

static int usb_i3c_wait_bus_init(struct ch9117_usb_dev *ch9117_usb, int timeout_ms, int *code)
{
    long ret;

    DRV_DEBUG(&ch9117_usb->intf->dev, "%s\n", __func__);

    if (READ_ONCE(ch9117_usb->i3c.bus_init_done_flag)) {
        *code = READ_ONCE(ch9117_usb->i3c.bus_init_code);
        DRV_DEBUG(&ch9117_usb->intf->dev, "%s: already done: code=%d\n", __func__, *code);
        return 0;
    }

    ret = wait_for_completion_interruptible_timeout(&ch9117_usb->i3c.bus_init_done,
                                                    msecs_to_jiffies(timeout_ms));
    if (ret == 0) {
        dev_err(&ch9117_usb->intf->dev, "%s: timeout waiting for bus init\n", __func__);
        return -ETIMEDOUT;
    }
    if (ret < 0) {
        dev_err(&ch9117_usb->intf->dev, "%s: interrupted waiting for bus init ret=%ld\n",
                __func__, ret);
        return ret;
    }

    *code = READ_ONCE(ch9117_usb->i3c.bus_init_code);

    return 0;
}

static int usb_i3c_reinit_bus_for_daa(struct ch9117_usb_dev *ch9117_usb, int *code)
{
    u16 mode;
    int ret;

    DRV_DEBUG(&ch9117_usb->intf->dev, "%s\n", __func__);

    ret = usb_i3c_clear_feature(ch9117_usb, USB_I3C_CLEAR_FEATURE_I3C_BUS, 0);
    if (ret)
        dev_err(&ch9117_usb->intf->dev, "CLEAR_FEATURE failed: %d\n", ret);

    mode = (ch9117_usb->i3c.caps.data_type == USB_I3C_DT_AWARE) ? USB_I3C_AAM_CONTROLLER_DECIDED
                                                                : USB_I3C_AAM_ENTER_DAA;

    usb_i3c_reset_bus_init_wait(ch9117_usb);
    ret = usb_i3c_initialize_bus(ch9117_usb, mode, NULL, 0);
    if (ret)
        return ret;

    return usb_i3c_wait_bus_init(ch9117_usb, USB_I3C_BUS_INIT_TIMEOUT_MS, code);
}

static bool usb_i3c_addr_is_valid(u8 addr)
{
    if (addr < 0x08 || addr >= I3C_BROADCAST_ADDR)
        return false;

    switch (addr) {
    case 0x3e:
    case 0x5e:
    case 0x6e:
    case 0x76:
    case 0x7a:
    case 0x7c:
        return false;
    default:
        return true;
    }
}

static int usb_i3c_get_target_table(struct ch9117_usb_dev *ch9117_usb,
                                    struct usb_i3c_target **targets, int *n)
{
    struct usb_i3c_target *out = NULL;
    struct device *dev = &ch9117_usb->intf->dev;
    u8 hdr[USB_I3C_TDT_HDR_SIZE];
    u8 *raw = NULL;
    u8 *e;
    u32 dw0;
    u32 d1, d2, d3, d4;
    u16 size;
    u64 pid;
    int count, i, ret;

    DRV_DEBUG(dev, "%s\n", __func__);

    *targets = NULL;
    *n = 0;

    ret = usb_i3c_control_msg(ch9117_usb, true, USB_I3C_REQ_GET_TDT, 0, 1, hdr, sizeof(hdr));
    if (ret)
        return ret;

    dw0 = get_unaligned_le32(hdr);
    size = dw0 & 0xffff;

    if (size < USB_I3C_TDT_HDR_SIZE || size > USB_I3C_TDT_MAX_SIZE) {
        dev_err(dev, "invalid TDT size %u\n", size);
        return -EINVAL;
    }

    if ((size - USB_I3C_TDT_HDR_SIZE) % USB_I3C_TDT_ENTRY_SIZE) {
        dev_err(dev, "TDT size %u not entry aligned\n", size);
        return -EINVAL;
    }

    count = (size - USB_I3C_TDT_HDR_SIZE) / USB_I3C_TDT_ENTRY_SIZE;
    if (!count) {
        dev_info(dev, "  entries: 0 (empty table)\n");
        return 0;
    }

    raw = kmalloc(size, GFP_KERNEL);
    if (!raw)
        return -ENOMEM;

    msleep(USB_I3C_TDT_READ_DELAY_MS);

    ret = usb_i3c_control_msg(ch9117_usb, true, USB_I3C_REQ_GET_TDT, 0, 1, raw, size);
    if (ret) {
        kfree(raw);
        return ret;
    }

    dw0 = get_unaligned_le32(raw);
    if ((dw0 & 0xffff) != size)
        dev_err(dev, "TDT size changed: header=%u payload=%u\n", size, dw0 & 0xffff);

    out = kcalloc(count, sizeof(*out), GFP_KERNEL);
    if (!out) {
        kfree(raw);
        return -ENOMEM;
    }

    for (i = 0; i < count; i++) {
        e = raw + USB_I3C_TDT_HDR_SIZE + i * USB_I3C_TDT_ENTRY_SIZE;
        d1 = get_unaligned_le32(e);
        d2 = get_unaligned_le32(e + 4);
        d3 = get_unaligned_le32(e + 8);
        d4 = get_unaligned_le32(e + 12);

        out[i].addr = d1 & GENMASK(6, 0);
        out[i].tir = !!(d1 & BIT(8));
        out[i].crr = !!(d1 & BIT(9));
        out[i].ibit = !!(d1 & BIT(10));
        out[i].asa = (d1 >> 11) & GENMASK(1, 0);
        out[i].daa = !!(d1 & BIT(13));
        out[i].eir = !!(d1 & BIT(14));
        /* Table 3-35: Change Flags in bits 19:16, Target Type in bits 23:20 */
        out[i].change_flags = (d1 >> 16) & GENMASK(3, 0);
        out[i].target_type = (d1 >> 20) & GENMASK(3, 0);
        out[i].pending_read = !!(d1 & BIT(24));
        out[i].valid_pid = !!(d1 & BIT(25));
        out[i].max_ibi_payload = d2;
        out[i].bcr = d3 & GENMASK(7, 0);
        out[i].dcr = (d3 >> 8) & GENMASK(7, 0);
        out[i].pid_lo = (d3 >> 16) & GENMASK(15, 0);
        out[i].pid_hi = d4;
        pid = ((u64)out[i].pid_hi << 16) | out[i].pid_lo;

        DRV_DEBUG(dev, "entry[%d] raw: %08x %08x %08x %08x\n", i, d1, d2, d3, d4);
        DRV_DEBUG(dev,
                  "  addr=0x%02x type=%u cf=0x%x tir=%u crr=%u "
                  "ibit=%u asa=%u daa=%u eir=%u\n",
                  out[i].addr, out[i].target_type, out[i].change_flags, out[i].tir, out[i].crr,
                  out[i].ibit, out[i].asa, out[i].daa, out[i].eir);
        DRV_DEBUG(dev,
                  "  prc=%u vpid=%u max_ibi=%u bcr=0x%02x dcr=0x%02x "
                  "pid=0x%012llx\n",
                  out[i].pending_read, out[i].valid_pid, out[i].max_ibi_payload, out[i].bcr,
                  out[i].dcr, pid);
    }

    kfree(raw);
    *targets = out;
    *n = count;
    return 0;
}

/**
 * Table 3-10: GET_BUFFER_AVAILABLE Request Fields
 */
static __maybe_unused u32 usb_i3c_get_buffer_available(struct ch9117_usb_dev *ch9117_usb)
{
    u8 buf[4];
    int ret;

    DRV_DEBUG(&ch9117_usb->intf->dev, "%s\n", __func__);

    ret = usb_i3c_control_msg(ch9117_usb, true, USB_I3C_REQ_GET_BUF_AVAIL, 0, 1, buf,
                              sizeof(buf));
    if (ret)
        return 0;

    return get_unaligned_le32(buf);
}

static void usb_i3c_ibi_ring_push(struct ch9117_usb_dev *ch9117_usb, u8 addr, u8 code,
                                  u16 credits)
{
    struct usb_i3c_ibi_ring_entry entry = {
        .addr = addr,
        .code = code,
        .credits = credits,
    };

    DRV_DEBUG(&ch9117_usb->intf->dev, "%s\n", __func__);

    if (!ch9117_usb->i3c.ibi_wq || READ_ONCE(ch9117_usb->i3c.stopping))
        return;

    if (!kfifo_in_spinlocked(&ch9117_usb->i3c.ibi_ring, &entry, 1,
                             &ch9117_usb->i3c.ibi_ring_lock)) {
        dev_err(&ch9117_usb->intf->dev, "IBI ring full, drop addr=0x%02x code=%u\n", addr,
                code);
        return;
    }

    queue_work(ch9117_usb->i3c.ibi_wq, &ch9117_usb->i3c.ibi_work);
}

static bool usb_i3c_ibi_ring_pop(struct ch9117_usb_dev *ch9117_usb,
                                 struct usb_i3c_ibi_ring_entry *entry)
{
    DRV_DEBUG(&ch9117_usb->intf->dev, "%s\n", __func__);
    /*
     * The kfifo documentation guarantees that with multiple writers and a single
     * reader only writers need locking. ibi_work is the only consumer here.
     */
    return kfifo_get(&ch9117_usb->i3c.ibi_ring, entry) != 0;
}

/*
 * I3C_IBI notifications (Table 3-25):
 *   1h regular IBI without payload (ACKed)
 *   2h regular IBI with payload (ACKed) - read Tag=1 Bulk Response
 *   3h Auto-Command/Private Read (Pending Read) - data also comes from Bulk IN
 *   4h regular IBI NACKed - credit may be exhausted; replenish credit
 */
static void usb_i3c_handle_ibi_notification(struct ch9117_usb_dev *ch9117_usb, const u8 *data)
{
    u8 code = get_unaligned_le16(data + 1) & 0xff;
    u8 addr = data[3] & GENMASK(6, 0);

    DRV_DEBUG(&ch9117_usb->intf->dev, "%s\n", __func__);

    switch (code) {
    case USB_I3C_IBI_CODE_NO_PAYLOAD_ACK:
        DRV_DEBUG(&ch9117_usb->intf->dev, "IBI addr=0x%02x no payload (ACK)\n", addr);
        usb_i3c_ibi_ring_push(ch9117_usb, addr, code, 0);
        break;
    case USB_I3C_IBI_CODE_WITH_PAYLOAD_ACK:
        /*
         * IBI with payload ACK (Table 3-25 2h): the controller has buffered the MDB and
         * additional data. The host must read the Tag=1 IBI Bulk Response from Bulk IN.
         * Increment ibi_bulk_pending and let ibi_work read it; after the read,
         * usb_i3c_parse_ibi_packet() delivers the payload and returns credit.
         */
        DRV_DEBUG(&ch9117_usb->intf->dev, "IBI addr=0x%02x with payload (ACK)\n", addr);
        atomic_inc(&ch9117_usb->i3c.ibi_bulk_pending);
        usb_i3c_ibi_ring_push(ch9117_usb, addr, code, 0);
        break;
    case USB_I3C_IBI_CODE_AUTO_CMD_PRREAD:
        DRV_DEBUG(&ch9117_usb->intf->dev, "IBI addr=0x%02x code=%u, read bulk\n", addr, code);
        atomic_inc(&ch9117_usb->i3c.ibi_bulk_pending);
        usb_i3c_ibi_ring_push(ch9117_usb, addr, code, 0);
        break;
    case USB_I3C_IBI_CODE_REG_IBI_NACK:
        dev_err(&ch9117_usb->intf->dev, "IBI addr=0x%02x NACK'd, replenish credits\n", addr);
        usb_i3c_ibi_ring_push(ch9117_usb, addr, code, 0);
        break;
    case USB_I3C_IBI_CODE_HOTJOIN_ACK:
    case USB_I3C_IBI_CODE_HOTJOIN_NACK:
        dev_info(&ch9117_usb->intf->dev, "Hot-Join IBI %s (addr=0x%02x)\n",
                 code == USB_I3C_IBI_CODE_HOTJOIN_ACK ? "ACK" : "NACK", addr);
        break;
    case USB_I3C_IBI_CODE_SEC_CTRL_ACK:
    case USB_I3C_IBI_CODE_SEC_CTRL_NACK:
        dev_info(&ch9117_usb->intf->dev, "Secondary Controller request %s (addr=0x%02x)\n",
                 code == USB_I3C_IBI_CODE_SEC_CTRL_ACK ? "ACK" : "NACK", addr);
        break;
    default:
        dev_err(&ch9117_usb->intf->dev, "unknown IBI notification code=%u addr=0x%02x\n", code,
                addr);
        break;
    }
}

/*
 * Handle I3C-related interrupt endpoint notifications.
 * Called by usb_handle_notification() in ch9117_usb.c for each 4-byte record.
 */
void ch9117_i3c_handle_notification(struct ch9117_usb_dev *ch9117_usb, u8 type, u16 code,
                                    const u8 *data)
{
    if (!READ_ONCE(ch9117_usb->i3c.initialized) || READ_ONCE(ch9117_usb->i3c.stopping))
        return;

    switch (type) {
    case USB_I3C_NOTIF_BUS_INIT:
        WRITE_ONCE(ch9117_usb->i3c.bus_init_code, code);
        WRITE_ONCE(ch9117_usb->i3c.bus_init_done_flag, true);
        complete(&ch9117_usb->i3c.bus_init_done);
        break;
    case USB_I3C_NOTIF_TARGET_DISCOVERY:
        WRITE_ONCE(ch9117_usb->i3c.discovery_code, code);
        complete(&ch9117_usb->i3c.discovery_done);
        break;
    case USB_I3C_NOTIF_ADDR_CHANGE:
        WRITE_ONCE(ch9117_usb->i3c.addr_change_code, code);
        complete(&ch9117_usb->i3c.addr_change_done);
        break;
    case USB_I3C_NOTIF_BUS_ERROR:
        WRITE_ONCE(ch9117_usb->i3c.bus_error_code, code);
        dev_err(&ch9117_usb->intf->dev, "I3C bus error notification code=%u\n", code);
        break;
    case USB_I3C_NOTIF_IBI:
        usb_i3c_handle_ibi_notification(ch9117_usb, data);
        break;
    case USB_I3C_NOTIF_DEVICE_STATUS:
        WRITE_ONCE(ch9117_usb->i3c.device_status_code, code);
        dev_err(&ch9117_usb->intf->dev, "USB I3C device status code=0x%04x\n", code);
        break;
    default:
        break;
    }
}

/*
 * Determine whether this CCC transfer uses a Defining Byte (selects the CT value
 * in USB I3C DC Table 3-38).
 *
 * Protocol references:
 *   - MIPI I3C Basic Spec v1.2 Table 16, "Defining Byte" column:
 *       R = Required, Defining Byte must be present;
 *       O = Optional, determined by the Format;
 *       N = None, no Defining Byte.
 *   - MIPI I3C Table 59 "CCCs with Defining Bytes" (p.200) only lists the DB
 *     values for each CCC; it does not mean the DB is always required.
 *   - USB I3C DC Rev1.1 Table 3-38 (p.51):
 *       CT=1h = CCC without Defining Byte;
 *       CT=2h = CCC with Defining Byte; the DB is placed in Command Descriptor
 *               DW1[7:0], and Data Length does not include the DB.
 *
 * For R-class CCCs, with_db is ignored and true is always returned;
 * for O-class CCCs, with_db is returned;
 * for N-class CCCs, false is returned.
 *
 * Notes:
 *   - ENTTM(0x0B): Table 16 lists Defining Byte as N;
 *     Table 59 only records Test Mode Byte values. The Test Mode Byte
 *     is ordinary data in the Data Block according to Table 16.
 *   - The Events Byte of ENEC/DISEC (Figure 21/22) and the Sub-Command Byte
 *     of SETXTIME/GETXTIME (Section 6.6.3.3) are ordinary data, not Defining
 *     Bytes.
 *   - The DB of GETSTATUS/GETMXDS/GETCAPS is Optional; the caller must specify
 *     the Format through with_db:
 *       GETSTATUS Format 2: Section 4.3.7.3.15 / Table 28
 *       GETMXDS   Format 3: Section 4.3.7.3.18.1 / Table 33
 *       GETCAPS   Format 2: Section 4.3.7.3.19 / Table 65
 */
static bool usb_i3c_ccc_use_defining_byte(u8 ccc_id, bool with_db)
{
    switch (ccc_id) {
    /* Table 16 Defining Byte = R: DB must be present */
    case 0x92: /* ENDXFER, direct, Section 4.3.7.3.22 */
    case 0x2A: /* RSTACT, broadcast, Table 37 */
    case 0x9A: /* RSTACT, direct, Table 37 */
    case 0x2D: /* MLANE, broadcast, Table 107 */
    case 0x9D: /* MLANE, direct, Table 107 */
        return true;
    /* Table 16 Defining Byte = O: determined by the Format */
    case 0x90: /* GETSTATUS Format 2 */
    case 0x94: /* GETMXDS Format 3 */
    case 0x95: /* GETCAPS Format 2 */
        return with_db;
    /*
     * Table 16 Defining Byte = N:
     * The ENTTM Test Mode Byte is ordinary data, not a Defining Byte.
     */
    case I3C_CCC_ENTTM: /* 0x0B, broadcast */
    default:
        return false;
    }
}

static int usb_i3c_status_to_errno(u8 status, u8 *err)
{
    switch (status) {
    case USB_I3C_RESP_SUCCESS:
    case USB_I3C_RESP_SUCCESS_IN_PROGRESS:
        *err = I3C_ERROR_UNKNOWN;
        return 0;
    case USB_I3C_RESP_CRC_ERR:
        *err = I3C_ERROR_M1;
        return -EIO;
    case USB_I3C_RESP_PARITY_ERR:
        *err = I3C_ERROR_M0;
        return -EIO;
    case USB_I3C_RESP_ADDR_HDR_ERR:
    case USB_I3C_RESP_TARGET_NACK:
        *err = I3C_ERROR_M2;
        return -EIO;
    default:
        *err = I3C_ERROR_UNKNOWN;
        return -EIO;
    }
}

static struct usb_i3c_target *usb_i3c_find_target(struct ch9117_usb_dev *ch9117_usb, u8 addr);

static struct usb_i3c_dev *usb_i3c_find_udev_locked(struct ch9117_usb_dev *ch9117_usb, u8 addr)
{
    struct usb_i3c_dev *udev;

    list_for_each_entry(udev, &ch9117_usb->i3c.i3c_devs, node)
    {
        if (udev->addr == addr)
            return udev;
    }

    return NULL;
}

static void usb_i3c_ibi_credit_add(struct ch9117_usb_dev *ch9117_usb, u8 addr, u16 credits)
{
    struct usb_i3c_dev *udev;
    bool need_flush = false;
    u32 pending;

    if (!credits)
        return;

    mutex_lock(&ch9117_usb->i3c.dev_lock);
    udev = usb_i3c_find_udev_locked(ch9117_usb, addr);
    if (udev) {
        pending = (u32)udev->credit_pending + credits;

        /* The controller has already consumed this credit while reading the payload */
        if (udev->credits >= credits)
            udev->credits -= credits;
        else
            udev->credits = 0;

        udev->credit_pending = min_t(u32, pending, 0xffff);
        if (udev->credit_pending >= USB_I3C_IBI_CREDIT_BATCH)
            need_flush = true;
    }
    mutex_unlock(&ch9117_usb->i3c.dev_lock);

    if (need_flush && ch9117_usb->i3c.ibi_wq)
        queue_work(ch9117_usb->i3c.ibi_wq, &ch9117_usb->i3c.ibi_work);
}

/*
 * Deliver one complete IBI payload to the Linux I3C core.
 * The first byte of the IBI payload is the MDB; the remaining bytes are additional data.
 */
static void usb_i3c_queue_ibi(struct ch9117_usb_dev *ch9117_usb, u8 addr, const void *data,
                              unsigned int len)
{
    struct i3c_dev_desc *desc;
    struct i3c_ibi_slot *slot;
    struct usb_i3c_dev *udev;

    DRV_DEBUG(&ch9117_usb->intf->dev, "%s\n", __func__);

    mutex_lock(&ch9117_usb->i3c.dev_lock);
    udev = usb_i3c_find_udev_locked(ch9117_usb, addr);
    if (!udev || !udev->ibi_pool || !udev->desc || !udev->desc->ibi) {
        mutex_unlock(&ch9117_usb->i3c.dev_lock);
        dev_err(&ch9117_usb->intf->dev, "IBI addr=0x%02x dropped: no IBI handler registered\n",
                addr);
        return;
    }

    desc = udev->desc;
    if (len > desc->ibi->max_payload_len) {
        mutex_unlock(&ch9117_usb->i3c.dev_lock);
        dev_err(&ch9117_usb->intf->dev, "IBI addr=0x%02x payload %u > max %u, drop\n", addr,
                len, desc->ibi->max_payload_len);
        return;
    }

    slot = i3c_generic_ibi_get_free_slot(udev->ibi_pool);
    if (!slot) {
        mutex_unlock(&ch9117_usb->i3c.dev_lock);
        dev_err(&ch9117_usb->intf->dev, "IBI addr=0x%02x: no free slot\n", addr);
        return;
    }

    if (len)
        memcpy(slot->data, data, len);
    slot->len = len;
    i3c_master_queue_ibi(desc, slot);
    mutex_unlock(&ch9117_usb->i3c.dev_lock);

    DRV_DEBUG(&ch9117_usb->intf->dev, "IBI addr=0x%02x queued len=%u\n", addr, len);
}

/**
 * usb_i3c_parse_ibi_packet - Parse one In-Band Interrupt Bulk Response
 *
 * Specification mapping (USB I3C Device Class Revision 1.1):
 *   Layout: Section 3.4.9.3, Figure 3-13
 *           (In-Band Interrupt Bulk Response Data Structure)
 *   Fields: Section 3.4.9.3, Table 3-42
 *           (In-Band Interrupt Bulk Response Data Structure Fields)
 */
static bool usb_i3c_parse_ibi_packet(struct ch9117_usb_dev *ch9117_usb, const u8 *buf,
                                     int actual)
{
    const u8 *footer;
    u32 dw0;
    u16 seq;
    u8 addr, fr, bv;
    unsigned int dlen, copy, credits;
    bool st, er, ts, ty, pr, lb, zcer;

    DRV_DEBUG(&ch9117_usb->intf->dev, "%s\n", __func__);

    /*
     * The minimum IBI Bulk Response is 8 bytes: a 4-byte Header (DW0) and a
     * 4-byte Footer.
     */
    if (actual < 8) {
        dev_err(&ch9117_usb->intf->dev, "IBI bulk response too short (%d bytes)\n", actual);
        return false;
    }

    dw0 = get_unaligned_le32(buf);
    if ((dw0 & GENMASK(1, 0)) != USB_I3C_BULK_TAG_IBI) {
        dev_err(&ch9117_usb->intf->dev, "unexpected IBI bulk tag 0x%x\n",
                (unsigned int)(dw0 & GENMASK(1, 0)));
        return false;
    }

    seq = dw0 >> 16;
    footer = buf + actual - 4;
    addr = footer[0] & GENMASK(6, 0);
    fr = footer[1];
    st = fr & BIT(0);
    er = fr & BIT(1);
    ts = fr & BIT(2);
    ty = fr & BIT(3);
    pr = fr & BIT(4);
    lb = fr & BIT(5);
    bv = (fr >> 6) & GENMASK(1, 0);
    zcer = footer[2] & BIT(0);

    dlen = actual - 8;
    if (bv) {
        if (dlen < 4) {
            dev_err(&ch9117_usb->intf->dev, "IBI bulk response BV without DWORD\n");
            return false;
        }
        dlen = dlen - 4 + bv;
    }

    /*
     * The Sequence ID must start at 0 and increment. A new seq=0 means the previous
     * IBI did not complete (for example, a timeout); discard the remaining data and restart.
     */
    if (!ch9117_usb->i3c.ibi_rx_active || seq == 0 || addr != ch9117_usb->i3c.ibi_rx_addr) {
        if (ch9117_usb->i3c.ibi_rx_active && ch9117_usb->i3c.ibi_rx_len)
            dev_err(&ch9117_usb->intf->dev,
                    "IBI addr=0x%02x restarted at seq=%u, drop %u "
                    "bytes\n",
                    ch9117_usb->i3c.ibi_rx_addr, seq, ch9117_usb->i3c.ibi_rx_len);
        ch9117_usb->i3c.ibi_rx_active = true;
        ch9117_usb->i3c.ibi_rx_addr = addr;
        ch9117_usb->i3c.ibi_rx_len = 0;
        ch9117_usb->i3c.ibi_rx_next_seq = seq;
    }

    if (seq != ch9117_usb->i3c.ibi_rx_next_seq)
        dev_err(&ch9117_usb->intf->dev, "IBI addr=0x%02x seq %u, expected %u\n", addr, seq,
                ch9117_usb->i3c.ibi_rx_next_seq);
    ch9117_usb->i3c.ibi_rx_next_seq = seq + 1;

    copy = min_t(unsigned int, dlen, USB_I3C_IBI_MAX_PAYLOAD - ch9117_usb->i3c.ibi_rx_len);
    if (copy) {
        memcpy(ch9117_usb->i3c.ibi_rx_buf + ch9117_usb->i3c.ibi_rx_len, buf + 4, copy);
        ch9117_usb->i3c.ibi_rx_len += copy;
    }
    if (copy != dlen)
        dev_err(&ch9117_usb->intf->dev, "IBI addr=0x%02x payload truncated %u -> %u\n", addr,
                dlen, copy);

    if (!lb)
        return false;

    /* The complete IBI has been received */
    ch9117_usb->i3c.ibi_count++;

    /*
     * Only a regular IBI that the controller ACKed and whose payload was read consumes credit.
     * ST=1 means the IBI was not ACKed; TY=1 means scheduled/secondary. Neither returns credit.
     */
    if (!st && !ty) {
        usb_i3c_queue_ibi(ch9117_usb, addr, ch9117_usb->i3c.ibi_rx_buf,
                          ch9117_usb->i3c.ibi_rx_len);

        credits = ch9117_usb->i3c.ibi_rx_len ? DIV_ROUND_UP(ch9117_usb->i3c.ibi_rx_len, 16) : 0;
        usb_i3c_ibi_credit_add(ch9117_usb, addr, credits);
    }

    ch9117_usb->i3c.ibi_rx_active = false;
    ch9117_usb->i3c.ibi_rx_len = 0;
    if (!st)
        atomic_dec_if_positive(&ch9117_usb->i3c.ibi_bulk_pending);

    return true;
}

/**
 * usb_i3c_parse_credit_ack - Parse an IBI Credit Update Acknowledgement
 *
 * Specification mapping (USB I3C Device Class Revision 1.1):
 *   Request: Section 3.3.2.11 (IBI Credit Update)
 *   Layout:  Section 3.4.9.3.1, Figure 3-14
 *            (IBI Credit Update Acknowledgement Bulk Response Data Structure)
 *   Fields:  Section 3.4.9.3.1, Table 3-43
 *            (IBI Credit Update Acknowledgement Bulk Response Data Structure
 *            Fields)
 */
static void usb_i3c_parse_credit_ack(struct ch9117_usb_dev *ch9117_usb, const u8 *buf,
                                     int actual)
{
    struct usb_i3c_dev *udev;
    u32 dw0;
    unsigned int n, i;
    unsigned int off;
    u8 addr;
    u16 credits;

    DRV_DEBUG(&ch9117_usb->intf->dev, "%s\n", __func__);

    if (actual < 4)
        return;

    dw0 = get_unaligned_le32(buf);
    if ((dw0 & GENMASK(1, 0)) != USB_I3C_BULK_TAG_CREDIT)
        return;

    n = (dw0 >> 8) & 0xff;
    ch9117_usb->i3c.ibi_credit_updates++;

    for (i = 0; i < n; i++) {
        off = 4 + i * 4;

        if (off + 4 > actual)
            break;

        addr = buf[off] & GENMASK(6, 0);
        credits = get_unaligned_le16(buf + off + 2);

        /*
         * Table 3-43: Updated IBI Credit Count is the controller's post-update
         * available credit. Correct the per-target accounting from the ack value;
         * do not blindly accumulate on the driver side.
         */
        mutex_lock(&ch9117_usb->i3c.dev_lock);
        udev = usb_i3c_find_udev_locked(ch9117_usb, addr);
        if (udev) {
            udev->credits = credits;
            udev->credit_inflight = 0;
        }
        mutex_unlock(&ch9117_usb->i3c.dev_lock);

        DRV_DEBUG(&ch9117_usb->intf->dev, "IBI credit ack: addr=0x%02x credits=%u\n", addr,
                  credits);
    }
}

/**
 * Table 3-43: IBI Credit Update Acknowledgement Bulk Response Data Structure Fields
 * Wait for and parse an IBI Credit Update Acknowledgement (Tag=3h).
 */
static int usb_i3c_read_credit_ack(struct ch9117_usb_dev *ch9117_usb, int timeout_ms)
{
    unsigned int ep_in = usb_endpoint_num(ch9117_usb->ep_bulk_in);
    int i, actual, ret;

    DRV_DEBUG(&ch9117_usb->intf->dev, "%s\n", __func__);

    for (i = 0; i < USB_I3C_IBI_DEMUX_RETRIES; i++) {
        ret = usb_bulk_msg(ch9117_usb->udev, usb_rcvbulkpipe(ch9117_usb->udev, ep_in),
                           ch9117_usb->bulk_in_buf, USB_I3C_BULK_BUF_SIZE, &actual, timeout_ms);
        if (ret)
            return ret;
        if (actual < 4)
            return -EIO;
        DRV_DEBUG_HEXDUMP("IBI credit ack bulk response: ", DUMP_PREFIX_NONE, 16, 1,
                          ch9117_usb->bulk_in_buf, actual, false);

        switch (get_unaligned_le32(ch9117_usb->bulk_in_buf) & GENMASK(1, 0)) {
        case USB_I3C_BULK_TAG_CREDIT:
            usb_i3c_parse_credit_ack(ch9117_usb, ch9117_usb->bulk_in_buf, actual);
            return 0;
        case USB_I3C_BULK_TAG_IBI:
            usb_i3c_parse_ibi_packet(ch9117_usb, ch9117_usb->bulk_in_buf, actual);
            break;
        case USB_I3C_BULK_TAG_REGULAR:
            DRV_DEBUG(&ch9117_usb->intf->dev,
                      "stale regular response while waiting IBI credit ack\n");
            break;
        default:
            return -EIO;
        }
    }

    return -ETIMEDOUT;
}

static int usb_i3c_ibi_credit_update_one(struct ch9117_usb_dev *ch9117_usb, u8 addr,
                                         u16 credits, bool *sent, bool *acked)
{
    u8 buf[8] = {1, 0, 0, 0}; /* 4-byte header: NumEntries=1 */
    bool update_sent = false;
    bool update_acked = false;
    int ack_ret = 0;
    int ret;

    DRV_DEBUG(&ch9117_usb->intf->dev, "%s\n", __func__);

    if (sent)
        *sent = false;
    if (acked)
        *acked = false;

    if (!credits)
        return 0;

    /*
     * IBI_CREDIT_UPDATE uses a 4-byte header + N x 4-byte entries.
     * Previously only the 4-byte entry was sent, so the firmware interpreted Entry[0] (0x1a)
     * as NumEntries=26, returned 26 ack entries, and did not actually update credit.
     */
    buf[4] = addr & GENMASK(6, 0);
    buf[5] = BIT(0); /* IorD=1: increment */
    put_unaligned_le16(credits, buf + 6);

    DRV_DEBUG(&ch9117_usb->intf->dev, "IBI credit +%u for addr=0x%02x\n", credits, addr);

    mutex_lock(&ch9117_usb->io_mutex);
    ret = usb_i3c_control_msg(ch9117_usb, false, USB_I3C_REQ_IBI_CREDIT_UPDATE, 0, 1, buf,
                              sizeof(buf));
    if (!ret) {
        update_sent = true;
        ack_ret = usb_i3c_read_credit_ack(ch9117_usb, USB_I3C_IBI_TIMEOUT_MS);
        if (!ack_ret)
            update_acked = true;
        else
            dev_err_ratelimited(&ch9117_usb->intf->dev, "IBI credit update ack failed: %d\n",
                                ack_ret);
    }
    mutex_unlock(&ch9117_usb->io_mutex);

    if (sent)
        *sent = update_sent;
    if (acked)
        *acked = update_acked;

    return ret ? ret : ack_ret;
}

static void usb_i3c_ibi_credit_flush(struct ch9117_usb_dev *ch9117_usb, bool force)
{
    struct usb_i3c_dev *udev;
    struct {
        u8 addr;
        u16 credits;
    } updates[USB_I3C_IBI_CREDIT_MAX_TARGETS];
    unsigned int n = 0, i;
    u16 credits;
    bool sent;
    bool acked;
    u32 pending;
    int ret;

    mutex_lock(&ch9117_usb->i3c.dev_lock);
    list_for_each_entry(udev, &ch9117_usb->i3c.i3c_devs, node)
    {
        if (!udev->credit_pending)
            continue;
        if (!force && udev->credit_pending < USB_I3C_IBI_CREDIT_BATCH)
            continue;

        credits = udev->credit_pending;
        udev->credit_pending = 0;
        udev->credit_inflight = credits;
        updates[n].addr = udev->addr;
        updates[n].credits = credits;
        n++;
        if (n >= ARRAY_SIZE(updates))
            break;
    }
    mutex_unlock(&ch9117_usb->i3c.dev_lock);

    for (i = 0; i < n; i++) {
        sent = false;
        acked = false;

        ret = usb_i3c_ibi_credit_update_one(ch9117_usb, updates[i].addr, updates[i].credits,
                                            &sent, &acked);
        if (!ret)
            continue;

        dev_err_ratelimited(&ch9117_usb->intf->dev,
                            "IBI credit flush failed addr=0x%02x credits=%u sent=%u acked=%u: "
                            "%d\n",
                            updates[i].addr, updates[i].credits, sent, acked, ret);

        mutex_lock(&ch9117_usb->i3c.dev_lock);
        udev = usb_i3c_find_udev_locked(ch9117_usb, updates[i].addr);
        if (udev) {
            if (!sent) {
                pending = (u32)udev->credit_pending + updates[i].credits;

                udev->credit_pending = min_t(u32, pending, 0xffff);
            }
            udev->credit_inflight = 0;
        }
        mutex_unlock(&ch9117_usb->i3c.dev_lock);
    }
}

static void usb_i3c_ibi_nack_debt_add(struct ch9117_usb_dev *ch9117_usb, u8 addr)
{
    struct usb_i3c_dev *udev;

    mutex_lock(&ch9117_usb->i3c.dev_lock);
    udev = usb_i3c_find_udev_locked(ch9117_usb, addr);
    if (udev) {
        /*
         * Table 3-35 / Section 4.3: the controller NACKs only when credit is 0.
         * A NACK with credits > 0 is not a credit shortage (for example, TIR rejection
         * or a bus error), so replenishing credit is pointless.
         */
        if (udev->credits_granted && udev->credits == 0 &&
            udev->nack_debt < USB_I3C_IBI_DEFAULT_CREDITS)
            udev->nack_debt++;
        else
            dev_dbg_ratelimited(&ch9117_usb->intf->dev,
                                "IBI addr=0x%02x NACK ignored (credits=%u)\n", addr,
                                udev->credits);
    }
    mutex_unlock(&ch9117_usb->i3c.dev_lock);
}

static void usb_i3c_ibi_replenish_nack_credits(struct ch9117_usb_dev *ch9117_usb)
{
    struct usb_i3c_dev *udev;
    struct {
        u8 addr;
        u16 credits;
    } updates[USB_I3C_IBI_CREDIT_MAX_TARGETS];
    unsigned int n = 0, i;
    bool sent;
    bool acked;
    u32 debt;
    int ret;

    DRV_DEBUG(&ch9117_usb->intf->dev, "%s\n", __func__);

    /* Throttle: at least 500ms between credit replenishments */
    if (time_before(jiffies, ch9117_usb->i3c.ibi_last_credit_topup + msecs_to_jiffies(500)))
        return;

    mutex_lock(&ch9117_usb->i3c.dev_lock);
    list_for_each_entry(udev, &ch9117_usb->i3c.i3c_devs, node)
    {
        if (udev->nack_debt && n < ARRAY_SIZE(updates)) {
            updates[n].addr = udev->addr;
            updates[n].credits = udev->nack_debt;
            udev->nack_debt = 0;
            n++;
        }
    }
    mutex_unlock(&ch9117_usb->i3c.dev_lock);

    for (i = 0; i < n; i++) {
        sent = false;
        acked = false;

        dev_info_ratelimited(&ch9117_usb->intf->dev,
                             "IBI addr=0x%02x replenish %u credit(s) after NACK\n",
                             updates[i].addr, updates[i].credits);
        ret = usb_i3c_ibi_credit_update_one(ch9117_usb, updates[i].addr, updates[i].credits,
                                            &sent, &acked);
        if (!ret)
            continue;

        dev_err_ratelimited(&ch9117_usb->intf->dev,
                            "IBI credit replenish failed addr=0x%02x credits=%u sent=%u "
                            "acked=%u: %d\n",
                            updates[i].addr, updates[i].credits, sent, acked, ret);

        /* If the control transfer was not sent, keep the debt; if it was sent but the ack
         * failed, do not re-add it to avoid double credit */
        if (sent)
            continue;

        mutex_lock(&ch9117_usb->i3c.dev_lock);
        udev = usb_i3c_find_udev_locked(ch9117_usb, updates[i].addr);
        if (udev) {
            debt = (u32)udev->nack_debt + updates[i].credits;

            udev->nack_debt = min_t(u32, debt, USB_I3C_IBI_DEFAULT_CREDITS);
        }
        mutex_unlock(&ch9117_usb->i3c.dev_lock);
    }

    if (n)
        ch9117_usb->i3c.ibi_last_credit_topup = jiffies;
}

static __maybe_unused int usb_i3c_set_feature(struct ch9117_usb_dev *ch9117_usb, u16 selector,
                                              u16 index)
{
    DRV_DEBUG(&ch9117_usb->intf->dev, "%s\n", __func__);
    return usb_i3c_control_msg(ch9117_usb, false, USB_I3C_REQ_SET_FEATURE, selector, index,
                               NULL, 0);
}

/*
 * Data: 4-byte header + N x 8-byte entries
 *   Header: [0]=1(CHGCONFIG), [1]=NumEntries
 *   Entry : DW1=addr | TIR<<8 | CRR<<9 | IBIT<<10 | EIR<<11
 *           DW2=Max IBI Payload Size
 */
static int usb_i3c_set_target_config(struct ch9117_usb_dev *ch9117_usb)
{
    const struct usb_i3c_target *t;
    u8 *buf;
    unsigned int i, n;
    unsigned int off;
    u32 dw1;
    u32 max_ibi;
    u16 len;
    int ret;

    DRV_DEBUG(&ch9117_usb->intf->dev, "%s\n", __func__);

    if (!ch9117_usb->i3c.tdt || !ch9117_usb->i3c.tdt_count)
        return 0;

    n = ch9117_usb->i3c.tdt_count;
    if (n > 255)
        n = 255;

    len = USB_I3C_TDT_CFG_HDR_SIZE + n * USB_I3C_TDT_CFG_ENTRY_SIZE;
    buf = kzalloc(len, GFP_KERNEL);
    if (!buf)
        return -ENOMEM;

    buf[0] = 1; /* CHGCONFIG */
    buf[1] = n;

    for (i = 0; i < n; i++) {
        t = &ch9117_usb->i3c.tdt[i];
        off = USB_I3C_TDT_CFG_HDR_SIZE + i * USB_I3C_TDT_CFG_ENTRY_SIZE;
        max_ibi = t->max_ibi_payload;

        dw1 = t->addr;
        if (t->tir)
            dw1 |= BIT(8);
        if (t->crr)
            dw1 |= BIT(9);
        if (usb_i3c_ibi_timestamp)
            dw1 |= BIT(10);
        if (t->eir)
            dw1 |= BIT(11);

        dev_info(&ch9117_usb->intf->dev,
                 "TDT cfg[%u]: addr=0x%02x DW1=0x%08x TIR=%u CRR=%u IBIT=%u EIR=%u "
                 "max_ibi=%u\n",
                 i, t->addr, dw1, !!(dw1 & BIT(8)), !!(dw1 & BIT(9)), !!(dw1 & BIT(10)),
                 !!(dw1 & BIT(11)), max_ibi);

        put_unaligned_le32(dw1, buf + off);
        put_unaligned_le32(max_ibi, buf + off + sizeof(dw1));
    }

    ret = usb_i3c_control_msg(ch9117_usb, false, USB_I3C_REQ_SET_TDT_CONFIG, 0, 1, buf, len);
    if (ret)
        dev_err(&ch9117_usb->intf->dev, "%s: failed: %d\n", __func__, ret);

    kfree(buf);
    return ret;
}

static int usb_i3c_ibi_credit_update_all(struct ch9117_usb_dev *ch9117_usb)
{
    struct usb_i3c_dev *udev;
    u8 *buf;
    u16 credits = USB_I3C_IBI_DEFAULT_CREDITS;
    unsigned int n = 0, i, idx = 0;
    unsigned int off;
    u16 len;
    bool all_acked = true;
    int ack_ret = 0;
    int ret;

    DRV_DEBUG(&ch9117_usb->intf->dev, "%s\n", __func__);

    if (!ch9117_usb->i3c.tdt || !ch9117_usb->i3c.tdt_count || !credits)
        return 0;

    for (i = 0; i < ch9117_usb->i3c.tdt_count; i++) {
        if (!ch9117_usb->i3c.tdt[i].tir)
            n++;
    }
    if (!n)
        return 0;
    if (n > 255) {
        dev_err(&ch9117_usb->intf->dev, "too many IBI targets (%u), truncate to 255\n", n);
        n = 255;
    }

    len = 4 + n * 4;
    buf = kzalloc(len, GFP_KERNEL);
    if (!buf)
        return -ENOMEM;

    buf[0] = n;
    for (i = 0; i < ch9117_usb->i3c.tdt_count && idx < n; i++) {
        if (ch9117_usb->i3c.tdt[i].tir)
            continue;
        off = 4 + idx * 4;
        /* USB I3C Class: Figure 3-4: IBI Credits Data Structure */
        buf[off] = ch9117_usb->i3c.tdt[i].addr & GENMASK(6, 0);
        buf[off + 1] = BIT(0); /* IorD: increment */
        put_unaligned_le16(credits, buf + off + 2);
        idx++;
    }

    dev_info(&ch9117_usb->intf->dev, "grant %u IBI credit(s) to %u target(s)\n", credits, n);

    mutex_lock(&ch9117_usb->io_mutex);
    ret = usb_i3c_control_msg(ch9117_usb, false, USB_I3C_REQ_IBI_CREDIT_UPDATE, 0, 1, buf, len);
    if (!ret) {
        ack_ret = usb_i3c_read_credit_ack(ch9117_usb, USB_I3C_IBI_TIMEOUT_MS);
        if (ack_ret) {
            dev_err(&ch9117_usb->intf->dev, "IBI credit update ack failed: %d\n", ack_ret);
            ret = ack_ret;
        }
    }
    mutex_unlock(&ch9117_usb->io_mutex);

    kfree(buf);
    if (ret) {
        dev_err(&ch9117_usb->intf->dev, "initial IBI credit update failed: %d\n", ret);
        return ret;
    }

    /*
     * Only when a Tag=3 ack is received and Updated IBI Credit Count is non-zero is the
     * credit considered effective. Do not rely solely on control-transfer success.
     */
    mutex_lock(&ch9117_usb->i3c.dev_lock);
    for (i = 0; i < ch9117_usb->i3c.tdt_count; i++) {
        if (ch9117_usb->i3c.tdt[i].tir)
            continue;

        udev = usb_i3c_find_udev_locked(ch9117_usb, ch9117_usb->i3c.tdt[i].addr);
        if (!udev || !udev->credits) {
            all_acked = false;
            dev_err(&ch9117_usb->intf->dev, "IBI credit ack missing for addr=0x%02x\n",
                    ch9117_usb->i3c.tdt[i].addr);
            continue;
        }
        udev->credits_granted = true;
    }
    mutex_unlock(&ch9117_usb->i3c.dev_lock);

    if (!all_acked)
        return -EIO;

    ch9117_usb->i3c.ibi_credits_done = true;

    return 0;
}

static int usb_i3c_ibi_read_one(struct ch9117_usb_dev *ch9117_usb)
{
    unsigned int ep_in = usb_endpoint_num(ch9117_usb->ep_bulk_in);
    int i, actual, ret;

    DRV_DEBUG(&ch9117_usb->intf->dev, "%s\n", __func__);

    for (i = 0; i < USB_I3C_IBI_READ_RETRIES; i++) {
        if (READ_ONCE(ch9117_usb->disconnected) || READ_ONCE(ch9117_usb->i3c.stopping))
            return -ENODEV;

        ret = usb_bulk_msg(ch9117_usb->udev, usb_rcvbulkpipe(ch9117_usb->udev, ep_in),
                           ch9117_usb->bulk_in_buf, USB_I3C_IBI_BULK_READ_SIZE, &actual,
                           USB_I3C_IBI_BULK_TIMEOUT_MS);
        if (ret)
            return ret;
        if (actual < 4)
            return -EIO;
        DRV_DEBUG_HEXDUMP("IBI bulk response: ", DUMP_PREFIX_NONE, 16, 1,
                          ch9117_usb->bulk_in_buf, actual, false);

        switch (get_unaligned_le32(ch9117_usb->bulk_in_buf) & GENMASK(1, 0)) {
        case USB_I3C_BULK_TAG_IBI:
            if (usb_i3c_parse_ibi_packet(ch9117_usb, ch9117_usb->bulk_in_buf, actual))
                return 0;
            break;
        case USB_I3C_BULK_TAG_CREDIT:
            usb_i3c_parse_credit_ack(ch9117_usb, ch9117_usb->bulk_in_buf, actual);
            break;
        case USB_I3C_BULK_TAG_REGULAR:
            DRV_DEBUG(&ch9117_usb->intf->dev, "stale regular response while reading IBI\n");
            break;
        default:
            return -EIO;
        }
    }

    return -ETIMEDOUT;
}

void usb_i3c_ibi_work(struct work_struct *work)
{
    struct usb_i3c_ibi_ring_entry entry;
    struct ch9117_usb_dev *ch9117_usb = container_of(work, struct ch9117_usb_dev, i3c.ibi_work);
    bool did;
    int ret;
    bool need_bulk;

    DRV_DEBUG(&ch9117_usb->intf->dev, "%s\n", __func__);

    if (READ_ONCE(ch9117_usb->i3c.stopping))
        return;

    for (;;) {
        if (READ_ONCE(ch9117_usb->i3c.stopping))
            break;

        need_bulk = false;
        did = false;

        while (usb_i3c_ibi_ring_pop(ch9117_usb, &entry)) {
            did = true;
            switch (entry.code) {
            case USB_I3C_IBI_CODE_NO_PAYLOAD_ACK:
                /* IBI without payload: give the core a zero-length slot */
                usb_i3c_queue_ibi(ch9117_usb, entry.addr, NULL, 0);
                break;
            case USB_I3C_IBI_CODE_WITH_PAYLOAD_ACK:
                need_bulk = true;
                break;
            case USB_I3C_IBI_CODE_AUTO_CMD_PRREAD:
                need_bulk = true;
                break;
            case USB_I3C_IBI_CODE_REG_IBI_NACK:
                usb_i3c_ibi_nack_debt_add(ch9117_usb, entry.addr);
                break;
            default:
                DRV_DEBUG(&ch9117_usb->intf->dev, "unhandled IBI event code=%u addr=0x%02x\n",
                          entry.code, entry.addr);
                break;
            }

            /* On an IBI with payload, break out of the event loop and read the data */
            if (need_bulk)
                break;
        }

        if (need_bulk || atomic_read(&ch9117_usb->i3c.ibi_bulk_pending) > 0) {
            if (READ_ONCE(ch9117_usb->i3c.stopping))
                break;

            mutex_lock(&ch9117_usb->io_mutex);
            if (atomic_read(&ch9117_usb->i3c.ibi_bulk_pending) > 0) {
                ret = usb_i3c_ibi_read_one(ch9117_usb);
                if (ret) {
                    dev_err_ratelimited(&ch9117_usb->intf->dev,
                                        "read IBI bulk response failed: %d\n", ret);
                }
            } else {
                ret = 0;
            }
            mutex_unlock(&ch9117_usb->io_mutex);

            if (ret)
                atomic_dec_if_positive(&ch9117_usb->i3c.ibi_bulk_pending);
            did = true;
        }

        /* Ring currently empty: replenish accumulated NACK credit debt (throttled) */
        usb_i3c_ibi_replenish_nack_credits(ch9117_usb);

        if (!did)
            break;
    }

    /* Return credit for ACKed IBIs in batches to avoid one control transfer per IBI */
    if (!READ_ONCE(ch9117_usb->i3c.stopping))
        usb_i3c_ibi_credit_flush(ch9117_usb, false);
}

static int usb_i3c_request_ibi(struct i3c_dev_desc *dev, const struct i3c_ibi_setup *req)
{
    struct ch9117_usb_dev *ch9117_usb = to_ch9117_usb_dev(dev->common.master);
    struct usb_i3c_dev *udev = i3c_dev_get_master_data(dev);
    struct i3c_generic_ibi_pool *pool;

    DRV_DEBUG(&ch9117_usb->intf->dev, "%s\n", __func__);

    if (READ_ONCE(ch9117_usb->disconnected) || READ_ONCE(ch9117_usb->i3c.stopping))
        return -ENODEV;

    if (!udev)
        return -ENODEV;

    pool = i3c_generic_ibi_alloc_pool(dev, req);
    if (IS_ERR(pool))
        return PTR_ERR(pool);

    mutex_lock(&ch9117_usb->i3c.dev_lock);
    if (udev->ibi_pool) {
        mutex_unlock(&ch9117_usb->i3c.dev_lock);
        i3c_generic_ibi_free_pool(pool);
        return -EBUSY;
    }
    udev->ibi_pool = pool;
    mutex_unlock(&ch9117_usb->i3c.dev_lock);

    dev_info(&ch9117_usb->intf->dev, "IBI requested for addr=0x%02x max_payload=%u slots=%u\n",
             dev->info.dyn_addr, req->max_payload_len, req->num_slots);
    return 0;
}

static void usb_i3c_free_ibi(struct i3c_dev_desc *dev)
{
    struct ch9117_usb_dev *ch9117_usb = to_ch9117_usb_dev(dev->common.master);
    struct usb_i3c_dev *udev = i3c_dev_get_master_data(dev);
    struct i3c_generic_ibi_pool *pool = NULL;

    DRV_DEBUG(&ch9117_usb->intf->dev, "%s\n", __func__);

    if (!udev)
        return;

    cancel_work_sync(&ch9117_usb->i3c.ibi_work);

    mutex_lock(&ch9117_usb->i3c.dev_lock);
    pool = udev->ibi_pool;
    udev->ibi_pool = NULL;
    udev->ibi_enabled = false;
    udev->credits_granted = false;
    udev->credits = 0;
    udev->credit_pending = 0;
    udev->credit_inflight = 0;
    if (ch9117_usb->i3c.dbg_udev == udev) {
        ch9117_usb->i3c.dbg_udev = NULL;
        ch9117_usb->i3c.dbg_ibi_enabled = false;
    }
    mutex_unlock(&ch9117_usb->i3c.dev_lock);

    if (pool)
        i3c_generic_ibi_free_pool(pool);
}

static int usb_i3c_enable_ibi(struct i3c_dev_desc *dev)
{
    struct ch9117_usb_dev *ch9117_usb = to_ch9117_usb_dev(dev->common.master);
    struct usb_i3c_dev *udev = i3c_dev_get_master_data(dev);
    struct usb_i3c_target *target;
    int ret;

    DRV_DEBUG(&ch9117_usb->intf->dev, "%s\n", __func__);

    if (READ_ONCE(ch9117_usb->disconnected) || READ_ONCE(ch9117_usb->i3c.stopping))
        return -ENODEV;

    if (!udev || !udev->ibi_pool)
        return -EINVAL;

    target = usb_i3c_find_target(ch9117_usb, dev->info.dyn_addr);
    if (target && target->tir)
        dev_err(&ch9117_usb->intf->dev,
                "IBI addr=0x%02x: TDT TIR=1, controller will reject IBI\n", dev->info.dyn_addr);

    /* Initial credit was issued in do_daa(); retry here if it failed or on hot-join */
    if (!udev->credits_granted) {
        ret = usb_i3c_ibi_credit_update_one(ch9117_usb, dev->info.dyn_addr,
                                            USB_I3C_IBI_DEFAULT_CREDITS, NULL, NULL);
        if (ret)
            dev_err(&ch9117_usb->intf->dev, "IBI credit setup for 0x%02x failed: %d\n",
                    dev->info.dyn_addr, ret);
        else
            udev->credits_granted = true;
    }

    /**
     * Send ENEC(SIR) to the target to enable SIR (Target Interrupt Request / ENINT),
     * allowing it to issue IBIs on the bus.
     */
    ret = i3c_master_enec_locked(&ch9117_usb->i3c.i3c_master, dev->info.dyn_addr,
                                 I3C_CCC_EVENT_SIR);
    if (ret) {
        dev_err(&ch9117_usb->intf->dev, "ENEC(SIR) for addr=0x%02x failed: %d\n",
                dev->info.dyn_addr, ret);
        return ret;
    }

    udev->ibi_enabled = true;
    dev_info(&ch9117_usb->intf->dev, "IBI enabled for addr=0x%02x\n", dev->info.dyn_addr);
    return 0;
}

static int usb_i3c_disable_ibi(struct i3c_dev_desc *dev)
{
    struct ch9117_usb_dev *ch9117_usb = to_ch9117_usb_dev(dev->common.master);
    struct usb_i3c_dev *udev = i3c_dev_get_master_data(dev);
    int ret;

    DRV_DEBUG(&ch9117_usb->intf->dev, "%s\n", __func__);

    /*
     * During teardown the bulk endpoints are already disabled by USB core.
     * Skip the bulk DISEC and release only the driver-owned state.
     */
    if (READ_ONCE(ch9117_usb->disconnected) || READ_ONCE(ch9117_usb->i3c.stopping)) {
        if (udev)
            udev->ibi_enabled = false;
        return 0;
    }

    ret = i3c_master_disec_locked(&ch9117_usb->i3c.i3c_master, I3C_BROADCAST_ADDR,
                                  I3C_CCC_EVENT_SIR);
    if (ret)
        return ret;

    if (udev)
        udev->ibi_enabled = false;

    dev_info(&ch9117_usb->intf->dev, "IBI disabled for addr=0x%02x (broadcast DISEC)\n",
             dev->info.dyn_addr);
    return 0;
}

static void usb_i3c_recycle_ibi_slot(struct i3c_dev_desc *dev, struct i3c_ibi_slot *slot)
{
    struct usb_i3c_dev *udev = i3c_dev_get_master_data(dev);

    DRV_DEBUG(&to_ch9117_usb_dev(dev->common.master)->intf->dev, "%s\n", __func__);

    if (udev && udev->ibi_pool)
        i3c_generic_ibi_recycle_slot(udev->ibi_pool, slot);
}

bool ch9117_i3c_handle_bulk_event(struct ch9117_usb_dev *ch9117_usb, const u8 *buf, int len)
{
    u32 tag;

    DRV_DEBUG(&ch9117_usb->intf->dev, "%s\n", __func__);

    if (!ch9117_usb || !buf || len < 4)
        return false;

    if (!READ_ONCE(ch9117_usb->i3c.i3c_registered) || READ_ONCE(ch9117_usb->i3c.stopping))
        return false;

    tag = get_unaligned_le32(buf) & GENMASK(1, 0);
    switch (tag) {
    case USB_I3C_BULK_TAG_IBI:
        usb_i3c_parse_ibi_packet(ch9117_usb, buf, len);
        return true;
    case USB_I3C_BULK_TAG_CREDIT:
        usb_i3c_parse_credit_ack(ch9117_usb, buf, len);
        return true;
    default:
        return false;
    }
}

static int usb_i3c_bulk_transfer(struct ch9117_usb_dev *ch9117_usb, int req_len,
                                 int *actual_len)
{
    unsigned int ep_out = usb_endpoint_num(ch9117_usb->ep_bulk_out);
    unsigned int ep_in = usb_endpoint_num(ch9117_usb->ep_bulk_in);
    u8 zlp = 0;
    int actual = 0, ret = 0;
    int i;

    DRV_DEBUG(&ch9117_usb->intf->dev, "%s\n", __func__);
    DRV_DEBUG_HEXDUMP("usb_i3c req: ", DUMP_PREFIX_NONE, 16, 1, ch9117_usb->bulk_out_buf,
                      req_len, false);

    if (READ_ONCE(ch9117_usb->disconnected) || READ_ONCE(ch9117_usb->i3c.stopping))
        return -ENODEV;

    ret = usb_bulk_msg(ch9117_usb->udev, usb_sndbulkpipe(ch9117_usb->udev, ep_out),
                       ch9117_usb->bulk_out_buf, req_len, &actual, USB_I3C_BULK_TIMEOUT_MS);
    if (ret)
        goto out;
    if (actual != req_len) {
        ret = -EIO;
        goto out;
    }

    /* Append a ZLP when the length is a multiple of the endpoint max packet size; otherwise the
     * firmware keeps waiting */
    if (!(req_len % usb_endpoint_maxp(ch9117_usb->ep_bulk_out))) {
        ret = usb_bulk_msg(ch9117_usb->udev, usb_sndbulkpipe(ch9117_usb->udev, ep_out), &zlp, 0,
                           &actual, USB_I3C_BULK_TIMEOUT_MS);
        if (ret)
            goto out;
    }

    /*
     * Besides Tag=0 Regular Responses, Bulk IN may first deliver:
     *   Tag=1 IBI Bulk Response (target-initiated report)
     *   Tag=3 IBI Credit Update Acknowledgement
     * Dispatch by Tag; otherwise IBI data may be mistaken for a CCC/xfer response.
     */
    for (i = 0; i < USB_I3C_IBI_DEMUX_RETRIES; i++) {
        ret = usb_bulk_msg(ch9117_usb->udev, usb_rcvbulkpipe(ch9117_usb->udev, ep_in),
                           ch9117_usb->bulk_in_buf, USB_I3C_BULK_BUF_SIZE, &actual,
                           USB_I3C_BULK_TIMEOUT_MS);
        if (ret)
            goto out;

        if (actual > 0)
            DRV_DEBUG_HEXDUMP("usb_i3c resp: ", DUMP_PREFIX_NONE, 16, 1,
                              ch9117_usb->bulk_in_buf, actual, false);

        if (actual < 4) {
            ret = -EIO;
            goto out;
        }

        switch (get_unaligned_le32(ch9117_usb->bulk_in_buf) & GENMASK(1, 0)) {
        case USB_I3C_BULK_TAG_REGULAR:
            *actual_len = actual;
            ret = 0;
            goto out;
        case USB_I3C_BULK_TAG_IBI:
            usb_i3c_parse_ibi_packet(ch9117_usb, ch9117_usb->bulk_in_buf, actual);
            break;
        case USB_I3C_BULK_TAG_CREDIT:
            usb_i3c_parse_credit_ack(ch9117_usb, ch9117_usb->bulk_in_buf, actual);
            break;
        default:
            dev_err(&ch9117_usb->intf->dev, "unexpected bulk response tag 0x%x\n",
                    (unsigned int)(get_unaligned_le32(ch9117_usb->bulk_in_buf) &
                                   GENMASK(1, 0)));
            ret = -EIO;
            goto out;
        }
    }

    ret = -ETIMEDOUT;

out:
    return ret;
}

static u16 usb_i3c_alloc_request_id(struct ch9117_usb_dev *ch9117_usb, unsigned int n)
{
    u16 first = ch9117_usb->next_request_id;
    u32 next;

    if (!first)
        first = 1;

    next = (u32)first + n;
    if (next > GENMASK(15, 0))
        next = 1;

    ch9117_usb->next_request_id = (u16)next;
    DRV_DEBUG(&ch9117_usb->intf->dev, "%s first=%d\n", __func__, first);
    return first;
}

static int usb_i3c_bulk_ccc_cmd(struct ch9117_usb_dev *ch9117_usb, struct i3c_ccc_cmd *ccc,
                                u8 *err)
{
    struct i3c_ccc_cmd_dest *dest = &ccc->dests[0];
    u8 *buf = ch9117_usb->bulk_out_buf;
    const u8 *ccc_data = dest->payload.data;
    u16 data_length = dest->payload.len;
    u16 data_block_len;   /* Number of Data Block bytes in the request (Figure 3-8) */
    u8 defining_byte = 0; /* Command Descriptor CD_DW1[7:0] Defining Byte */
    u8 defining_byte_len = 0;
    u8 cmd_type; /* Command Descriptor CD_DW0[2:0] Command Type (1h/2h) */
    u32 req_dw0, req_dw1, cd_dw0, cd_dw1, cd_dw2, cd_dw3;
    bool has_data; /* Whether this Bulk Request carries a Data Block (Table 3-37 HD) */
    bool use_db;   /* Whether this CCC uses a Defining Byte (selects CT=1h/2h) */
    /* Bulk Response parsing fields (USB I3C DC Section 3.4.9.2 / Table 3-40) */
    bool attempted = false;           /* DW1[25] Attempted: whether the command was executed */
    u16 out_len = 0;                  /* Number of bytes copied from the Data Block */
    u8 status = USB_I3C_RESP_SUCCESS; /* DW2[31:28] Error Status */
    int off;                          /* Current Response Block offset */
    u16 rid;                          /* DW1[15:0]  Request ID */
    u16 flags;                        /* DW1[31:16] Has Data[24], Attempted[25], etc. */
    u32 desc;                         /* DW2 Response Descriptor low 32 bits */
    u32 dlen;                         /* DW2[21:0] Data Length (bytes) */
    int dstart;                       /* Data Block offset of this block */
    u16 copy;                         /* Number of bytes actually copied for this block */
    u16 request_id;
    int req_len, actual, ret;

    DRV_DEBUG(&ch9117_usb->intf->dev, "%s\n", __func__);

    request_id = usb_i3c_alloc_request_id(ch9117_usb, 1);

    /* payload.data must be valid when payload.len > 0 */
    if (dest->payload.len && !ccc_data) {
        *err = I3C_ERROR_UNKNOWN;
        return -EINVAL;
    }

    /*
     * The Linux I3C core currently uses GETSTATUS/GETMXDS/GETCAPS with Formats
     * that have no Defining Byte, so this is fixed to false;
     * when Formats 2/3 are supported later, pass true according to the Format.
     */
    use_db = usb_i3c_ccc_use_defining_byte(ccc->id, false);
    if (use_db && !dest->payload.len) {
        dev_err(&ch9117_usb->intf->dev, "CCC 0x%02x requires a Defining Byte\n", ccc->id);
        *err = I3C_ERROR_UNKNOWN;
        return -EINVAL;
    }
    /* Driver convention: DB is at data[0]; remaining data starts at data[1] */
    if (use_db) {
        defining_byte = ccc_data[0];
        defining_byte_len = 1;
        data_length = dest->payload.len - 1;
    }

    if (data_length > USB_I3C_BULK_BUF_SIZE - USB_I3C_BULK_REQ_DATA_OFF) {
        *err = I3C_ERROR_UNKNOWN;
        return -EINVAL;
    }

    cmd_type = use_db ? USB_I3C_BULK_CMD_CCC_WITH_DB : USB_I3C_BULK_CMD_CCC_WITHOUT_DB;
    has_data = !ccc->rnw && data_length;
    data_block_len = has_data ? ALIGN(data_length, 4) : 0;
    req_len = USB_I3C_BULK_REQ_DATA_OFF + data_block_len;

    req_dw0 = USB_I3C_BULK_DEPENDENT << 2;
    req_dw1 = request_id | (has_data ? BIT(16) : 0);
    cd_dw0 = (u32)(cmd_type & GENMASK(2, 0)) | (ccc->rnw ? BIT(3) : 0) |
             ((u32)USB_I3C_BULK_EH_TERM_ANY_ERR << 4) |
             ((u32)(dest->addr & GENMASK(6, 0)) << 8) | ((u32)USB_I3C_BULK_TM_SDR << 16) |
             ((u32)USB_I3C_BULK_TR_2MHZ << 21);
    cd_dw1 = (u32)defining_byte | ((u32)ccc->id << 8);
    cd_dw2 = data_length;
    cd_dw3 = 0;

    DRV_DEBUG(&ch9117_usb->intf->dev,
              "ccc req: rid:0x%04x ccc_id=0x%02x addr=0x%02x rnw=%d ct=%u "
              "db=0x%02x len=%u "
              "req_len=%u\n",
              request_id, ccc->id, dest->addr, ccc->rnw, cmd_type, defining_byte, data_length,
              req_len);

    memset(buf, 0, req_len);
    put_unaligned_le32(req_dw0, buf + USB_I3C_BULK_REQ_DW0_OFF);
    put_unaligned_le32(req_dw1, buf + USB_I3C_BULK_REQ_DW1_OFF);
    put_unaligned_le32(cd_dw0, buf + USB_I3C_BULK_REQ_CD_DW0_OFF);
    put_unaligned_le32(cd_dw1, buf + USB_I3C_BULK_REQ_CD_DW1_OFF);
    put_unaligned_le32(cd_dw2, buf + USB_I3C_BULK_REQ_CD_DW2_OFF);
    put_unaligned_le32(cd_dw3, buf + USB_I3C_BULK_REQ_CD_DW3_OFF);
    if (has_data)
        memcpy(buf + USB_I3C_BULK_REQ_DATA_OFF, ccc_data + defining_byte_len, data_length);

    ret = usb_i3c_bulk_transfer(ch9117_usb, req_len, &actual);
    if (ret) {
        *err = I3C_ERROR_UNKNOWN;
        return ret;
    }

    /*
     * Parse the Bulk Response:
     * USB I3C DC Rev1.1 Section 3.4.9.2 / Figure 3-11 / Table 3-40 fields.
     */
    if (actual < 16)
        return -EIO;

    if ((get_unaligned_le32(ch9117_usb->bulk_in_buf) & GENMASK(1, 0)) != 0)
        return -EIO;

    off = 4;
    while (off + 12 <= actual) {
        rid = get_unaligned_le16(ch9117_usb->bulk_in_buf + off);
        flags = get_unaligned_le16(ch9117_usb->bulk_in_buf + off + 2);
        desc = get_unaligned_le32(ch9117_usb->bulk_in_buf + off + 4);
        dlen = desc & GENMASK(21, 0);
        dstart = off + 12;
        attempted = !!(flags & BIT(9));
        status = (desc >> 28) & GENMASK(3, 0);

        if (rid != request_id)
            break;

        /*
         * Check Error Status according to USB I3C DC Table 3-40:
         * 0h=success, 6h=in progress, all others are errors. Protocol errors are printed with
         * dev_err.
         */
        if (status != USB_I3C_RESP_SUCCESS && status != USB_I3C_RESP_SUCCESS_IN_PROGRESS) {
            dev_err(&ch9117_usb->intf->dev,
                    "ccc resp error: rid=0x%04x status=0x%02x dlen=%u\n", rid, status, dlen);
        }

        if (dstart + ALIGN(dlen, 4) > actual) {
            *err = I3C_ERROR_UNKNOWN;
            return -EIO;
        }

        if (dlen && ccc->rnw && dest->payload.data && out_len < dest->payload.len) {
            copy = min_t(u32, dlen, (u32)(dest->payload.len - out_len));

            memcpy((u8 *)dest->payload.data + out_len, ch9117_usb->bulk_in_buf + dstart, copy);
            out_len += copy;
        }

        off = dstart + ALIGN(dlen, 4);
    }

    DRV_DEBUG(&ch9117_usb->intf->dev,
              "ccc resp: rid=0x%04x actual=%d rnw=%d requested=%u got=%u\n", rid, actual,
              (int)ccc->rnw, (unsigned int)dest->payload.len, (unsigned int)out_len);

    if (!attempted) {
        *err = I3C_ERROR_UNKNOWN;
        return -EIO;
    }

    if (status != USB_I3C_RESP_SUCCESS && status != USB_I3C_RESP_SUCCESS_IN_PROGRESS) {
        usb_i3c_status_to_errno(status, err);
        return -EIO;
    }

    if (ccc->rnw && out_len < dest->payload.len) {
        *err = I3C_ERROR_UNKNOWN;
        return -EIO;
    }

    return 0;
}

static struct usb_i3c_target *usb_i3c_find_target(struct ch9117_usb_dev *ch9117_usb, u8 addr)
{
    int i;

    if (!ch9117_usb->i3c.tdt)
        return NULL;

    for (i = 0; i < ch9117_usb->i3c.tdt_count; i++) {
        if (ch9117_usb->i3c.tdt[i].addr == addr)
            return &ch9117_usb->i3c.tdt[i];
    }

    return NULL;
}

/*
 * Temporary fallback for GETBCR/GETDCR:
 * normally read over the I3C bus as ordinary CCCs; only on read failure fall back
 * to the BCR/DCR cached in TDT, so the I3C core does not drop the device on a short read.
 */
static bool usb_i3c_ccc_tdt_fallback(struct ch9117_usb_dev *ch9117_usb, struct i3c_ccc_cmd *ccc,
                                     struct i3c_ccc_cmd_dest *dest)
{
    struct usb_i3c_target *target;
    u8 val;

    if (!ccc->rnw || !dest->payload.data || dest->payload.len != 1)
        return false;

    if (ccc->id != I3C_CCC_GETBCR && ccc->id != I3C_CCC_GETDCR)
        return false;

    target = usb_i3c_find_target(ch9117_usb, dest->addr);
    if (!target || !target->valid_pid)
        return false;

    if (ccc->id == I3C_CCC_GETBCR) {
        val = target->bcr;
    } else if (ccc->id == I3C_CCC_GETDCR) {
        val = target->dcr;
    } else {
        return false;
    }

    *(u8 *)dest->payload.data = val;
    ccc->err = I3C_ERROR_UNKNOWN;

    dev_err(&ch9117_usb->intf->dev,
            "CCC 0x%02x to 0x%02x read failed, fallback to "
            "TDT value 0x%02x\n",
            ccc->id, dest->addr, val);
    return true;
}

static int usb_i3c_send_ccc_cmd(struct i3c_master_controller *m, struct i3c_ccc_cmd *ccc)
{
    struct ch9117_usb_dev *ch9117_usb = to_ch9117_usb_dev(m);
    struct i3c_ccc_cmd_dest *dest = &ccc->dests[0];
    u8 err = I3C_ERROR_UNKNOWN;
    int ret;

    DRV_DEBUG(&ch9117_usb->intf->dev, "%s: ccc_id=0x%02x rnw=%d addr=0x%02x len=%u\n", __func__,
              ccc->id, ccc->rnw, dest->addr, dest->payload.len);

    if (READ_ONCE(ch9117_usb->disconnected) || READ_ONCE(ch9117_usb->i3c.stopping))
        return -ENODEV;

    mutex_lock(&ch9117_usb->io_mutex);
    ret = usb_i3c_bulk_ccc_cmd(ch9117_usb, ccc, &err);
    mutex_unlock(&ch9117_usb->io_mutex);

    if (ret < 0) {
        /*
         * Enable the temporary fallback only when the ordinary CCC read fails:
         * GETBCR/GETDCR fall back to the BCR/DCR cached in TDT.
         */
        if (usb_i3c_ccc_tdt_fallback(ch9117_usb, ccc, dest))
            return 0;

        ccc->err = err;
        return ret;
    }

    return 0;
}

static u8 usb_i3c_xfer_rate(struct ch9117_usb_dev *ch9117_usb, struct i3c_dev_desc *desc,
                            bool rnw)
{
    static const u8 rate_mhz[] = {2, 4, 6, 8, 13};
    static const u8 sustained_mhz[] = {0, 8, 6, 4, 2};
    u8 dtr = ch9117_usb->i3c.caps.i3c_dtr;
    u8 ds = rnw ? desc->info.max_read_ds : desc->info.max_write_ds;
    unsigned int max_mhz = (desc->info.max_write_ds >> 4) & GENMASK(3, 0);
    unsigned int sustained = ds & GENMASK(2, 0);
    unsigned int limit = 13; /* 13 represents 12.5MHz for comparison */
    int i;

    DRV_DEBUG(&ch9117_usb->intf->dev, "%s\n", __func__);

    DRV_DEBUG(&ch9117_usb->intf->dev,
              "xfer_rate: addr=0x%02x rnw=%d maxWr=0x%02x maxRd=0x%02x "
              "max_mhz=%u sustained=%u dtr=0x%02x\n",
              desc->info.dyn_addr, rnw, desc->info.max_write_ds, desc->info.max_read_ds,
              max_mhz, sustained, dtr);

    if (!dtr)
        dtr = BIT(0);

    if (max_mhz)
        limit = min(limit, max_mhz);
    else
        limit = 2; /* Not reported or <1MHz: fall back to the lowest 2MHz setting */
    if (sustained && sustained < ARRAY_SIZE(sustained_mhz) && sustained_mhz[sustained])
        limit = min(limit, (unsigned int)sustained_mhz[sustained]);

    for (i = 4; i >= 0; i--) {
        if (!(dtr & BIT(i)))
            continue;
        if (rate_mhz[i] <= limit)
            return i;
    }

    return USB_I3C_BULK_TR_2MHZ;
}

static int usb_i3c_build_xfer_request(struct ch9117_usb_dev *ch9117_usb,
                                      struct i3c_dev_desc *desc, CH9117_I3C_XFER *xfers,
                                      int nxfers, u16 first_id, int *req_len)
{
    u8 addr = desc->info.dyn_addr;
    u8 *p = ch9117_usb->bulk_out_buf;
    int i, len = USB_I3C_BULK_HDR_SIZE;
    int resp_len = USB_I3C_BULK_RESP_HDR_SIZE;
    bool rnw;
    u16 rid;
    u16 flags;
    u8 rate;

    DRV_DEBUG(&ch9117_usb->intf->dev, "%s\n", __func__);

    for (i = 0; i < nxfers; i++) {
        len += USB_I3C_BULK_BLK_HDR_SIZE + USB_I3C_BULK_CMD_SIZE;
        resp_len += USB_I3C_BULK_RESP_BLK_SIZE;
        if (xfers[i].rnw)
            resp_len += ALIGN(xfers[i].len, 4);
        else
            len += ALIGN(xfers[i].len, 4);
    }

    /*
     * A read response may be split by the firmware into multiple Response Blocks (12 extra
     * bytes each), so reserve room for 4 additional Response Blocks.
     */
    if (len > USB_I3C_BULK_BUF_SIZE ||
        resp_len + 4 * USB_I3C_BULK_RESP_BLK_SIZE > USB_I3C_BULK_BUF_SIZE) {
        dev_err(&ch9117_usb->intf->dev, "xfer too large: req=%d resp=%d nxfers=%d\n", len,
                resp_len, nxfers);
        return -EOPNOTSUPP;
    }

    memset(p, 0, len);

    /*
     * Figure 3-8
     * DW0
     */
    put_unaligned_le32(USB_I3C_BULK_DEPENDENT << 2, p);
    p += USB_I3C_BULK_HDR_SIZE;

    for (i = 0; i < nxfers; i++) {
        rnw = xfers[i].rnw;
        rid = first_id + i; /* Table 3-37: Bulk Request Data Structure Fields  */
        flags = (!rnw && xfers[i].len) ? BIT(0) : 0;
        rate = usb_i3c_xfer_rate(ch9117_usb, desc, rnw);

        /* Command Block Header: Request ID + Has Data
           DW1
        */
        put_unaligned_le16(rid, p);
        put_unaligned_le16(flags, p + 2);
        p += USB_I3C_BULK_BLK_HDR_SIZE;

        /* Command Descriptor
           DW2..5 contain Figure 3-9: Command Descriptor Data Structure DW0..3
        */
        p[0] = (USB_I3C_BULK_CMD_REGULAR & GENMASK(2, 0)) | (rnw ? BIT(3) : 0) |
               (USB_I3C_BULK_EH_TERM_ANY_ERR << 4);
        p[1] = addr & GENMASK(6, 0);
        p[2] = (USB_I3C_BULK_TM_SDR & GENMASK(4, 0)) | ((rate & GENMASK(2, 0)) << 5);
        p[3] = 0;                     /* Transfer Mode Specific Info */
        put_unaligned_le16(0, p + 4); /* Defining Byte / CCC; unused for Regular */
        put_unaligned_le16(0, p + 6);
        put_unaligned_le32(xfers[i].len, p + 8);
        put_unaligned_le32(0, p + 12);
        p += USB_I3C_BULK_CMD_SIZE;

        /**
         * DW6
         */
        if (!rnw && xfers[i].len) {
            memcpy(p, xfers[i].data.out, xfers[i].len);
            p += ALIGN(xfers[i].len, 4); /* Tail padding is already zeroed by memset */
        }
    }

    *req_len = len;
    return 0;
}

/**
 * usb_i3c_parse_xfer_response - Parse a regular Bulk Response
 *
 * Specification mapping (USB I3C Device Class Revision 1.1):
 *   Request: Section 3.4.9.1 (Bulk Request)
 *            Section 3.4.9.1.1 (Command Descriptor) for Request ID
 *   Layout:  Section 3.4.9.2, Figure 3-11 (Bulk Response Data Structure)
 *   Fields:  Section 3.4.9.2, Table 3-40 (Bulk Response Data Structure Fields)
 */
static int usb_i3c_parse_xfer_response(struct ch9117_usb_dev *ch9117_usb, const u8 *buf,
                                       int actual, u16 first_id, CH9117_I3C_XFER *xfers,
                                       int nxfers)
{
    bool seen[USB_I3C_MAX_XFERS] = {};
    bool status_error[USB_I3C_MAX_XFERS] = {};
    u8 last_status[USB_I3C_MAX_XFERS];
    bool failed = false;
    int off, i;
    /* USB I3C DC Rev1.1 Section 3.4.9.2 / Figure 3-11 / Table 3-40 parsing fields */
    u16 rid;          /* DW1[15:0] Request ID (matches Command Descriptor request ID) */
    u16 flags;        /* DW1[31:16] Has Data[24], Attempted[25], etc. */
    u32 desc;         /* DW2 Response Descriptor low 32 bits */
    u32 dlen;         /* DW2[21:0] Data Length (bytes) */
    int dlen_aligned; /* Data Length aligned to 4 bytes */
    u8 status;        /* DW2[31:28] Error Status (0h~Fh) */
    bool attempted;   /* DW1[25] Attempted: whether the command was executed */
    int dstart;       /* Offset of this Response Block's Data Block in buf */
    int idx;          /* rid - first_id: index of the corresponding i3c_xfer */
    u8 xerr;          /* I3C error code mapped from Error Status */
    u32 room;         /* Remaining space in the destination buffer */
    u32 copy;         /* Number of bytes actually copied this time */

    DRV_DEBUG(&ch9117_usb->intf->dev, "%s\n", __func__);

    memset(last_status, 0xff, sizeof(last_status));

    if (actual < USB_I3C_BULK_RESP_HDR_SIZE)
        return -EIO;

    if ((get_unaligned_le32(buf) & GENMASK(1, 0)) != 0) {
        DRV_DEBUG(&ch9117_usb->intf->dev, "unexpected Bulk response tag\n");
        return -EIO;
    }

    off = USB_I3C_BULK_RESP_HDR_SIZE;

    DRV_DEBUG(&ch9117_usb->intf->dev, "Bulk response: actual=%d first_id=%u nxfers=%d\n",
              actual, first_id, nxfers);

    while (off + USB_I3C_BULK_RESP_BLK_SIZE <= actual) {
        rid = get_unaligned_le16(buf + off);
        flags = get_unaligned_le16(buf + off + 2);
        desc = get_unaligned_le32(buf + off + 4);
        dlen = desc & GENMASK(21, 0);
        dlen_aligned = ALIGN(dlen, 4);
        status = (desc >> 28) & GENMASK(3, 0);
        attempted = !!(flags & BIT(9));
        dstart = off + USB_I3C_BULK_RESP_BLK_SIZE;
        idx = (u16)(rid - first_id);

        DRV_DEBUG(&ch9117_usb->intf->dev,
                  "resp[%d]: rid=%d flags=0x%04x desc=0x%08x "
                  "dlen=0x%x(%u) dlen_aligned=%d status=0x%x "
                  "attempted=%u dstart=0x%x\n",
                  idx, rid, flags, desc, dlen, dlen, (unsigned int)dlen_aligned,
                  (unsigned int)status, (unsigned int)attempted, (unsigned int)dstart);

        if (dstart + dlen_aligned > actual) {
            dev_err(&ch9117_usb->intf->dev, "truncated response: rid=%u dlen=%u actual=%d\n",
                    rid, dlen, actual);
            return -EIO;
        }

        if (idx >= nxfers) {
            dev_err(&ch9117_usb->intf->dev, "unexpected response rid=%u (first=%u nxfers=%d)\n",
                    rid, first_id, nxfers);
            return -EIO;
        }

        seen[idx] = true;
        last_status[idx] = status;

        if (usb_i3c_status_to_errno(status, &xerr)) {
            dev_err(&ch9117_usb->intf->dev, "xfer %d (rid %u) error status 0x%02x\n", idx, rid,
                    status);
            xfers[idx].err = xerr;
            status_error[idx] = true;
            failed = true;
        }

        if (xfers[idx].rnw && dlen) {
            room = xfers[idx].len - xfers[idx].actual_len;
            copy = min_t(u32, dlen, room);

            if (copy) {
                memcpy((u8 *)xfers[idx].data.in + xfers[idx].actual_len, buf + dstart, copy);
                xfers[idx].actual_len += copy;
            }

            if (copy != dlen) {
                dev_err(&ch9117_usb->intf->dev, "xfer %d read overflow: dlen=%u room=%u\n", idx,
                        dlen, room);
                xfers[idx].err = I3C_ERROR_UNKNOWN;
                failed = true;
            }
        }
        off = dstart + dlen_aligned;
    }

    for (i = 0; i < nxfers; i++) {
        if (!seen[i]) {
            dev_err(&ch9117_usb->intf->dev, "no response for xfer %d\n", i);
            xfers[i].err = I3C_ERROR_UNKNOWN;
            failed = true;
        } else if (last_status[i] == USB_I3C_RESP_SUCCESS_IN_PROGRESS) {
            dev_err(&ch9117_usb->intf->dev, "xfer %d still in progress at end of response\n",
                    i);
            xfers[i].err = I3C_ERROR_UNKNOWN;
            failed = true;
        }

        if (xfers[i].rnw && xfers[i].actual_len < xfers[i].len) {
            dev_err(&ch9117_usb->intf->dev, "xfer %d short read %u/%u\n", i,
                    xfers[i].actual_len, xfers[i].len);
            if (!status_error[i])
                xfers[i].err = I3C_ERROR_UNKNOWN;
            failed = true;
        }

        if (!xfers[i].rnw)
            xfers[i].actual_len = 0;
    }

    return failed ? -EIO : 0;
}

#if LINUX_VERSION_CODE >= KERNEL_VERSION(7, 0, 0)
static int usb_i3c_i3c_xfers(struct i3c_dev_desc *desc, CH9117_I3C_XFER *xfers, int nxfers,
                             enum i3c_xfer_mode mode)
#else
static int usb_i3c_priv_xfers(struct i3c_dev_desc *desc, CH9117_I3C_XFER *xfers, int nxfers)
#endif
{
    struct ch9117_usb_dev *ch9117_usb = to_ch9117_usb_dev(desc->common.master);
    u16 first_id;
    int i, req_len = 0, actual = 0, ret;

#if LINUX_VERSION_CODE >= KERNEL_VERSION(7, 0, 0)
    DRV_DEBUG(&ch9117_usb->intf->dev, "%s: nxfers=%d mode=%d addr=0x%02x\n", __func__, nxfers,
              mode, desc->info.dyn_addr);
#else
    DRV_DEBUG(&ch9117_usb->intf->dev, "%s: nxfers=%d addr=0x%02x\n", __func__, nxfers,
              desc->info.dyn_addr);
#endif

    if (!nxfers)
        return 0;

    if (READ_ONCE(ch9117_usb->disconnected) || READ_ONCE(ch9117_usb->i3c.stopping))
        return -ENODEV;

#if LINUX_VERSION_CODE >= KERNEL_VERSION(7, 0, 0)
    if (mode != I3C_SDR)
        return -EOPNOTSUPP;
#endif

    if (nxfers > USB_I3C_MAX_XFERS)
        return -EOPNOTSUPP;

    if (!desc->info.dyn_addr)
        return -ENODEV;

    for (i = 0; i < nxfers; i++) {
        if (!xfers[i].data.in)
            return -EINVAL;
        xfers[i].actual_len = 0;
        xfers[i].err = I3C_ERROR_UNKNOWN;
    }

    mutex_lock(&ch9117_usb->io_mutex);
    first_id = usb_i3c_alloc_request_id(ch9117_usb, nxfers);
    ret = usb_i3c_build_xfer_request(ch9117_usb, desc, xfers, nxfers, first_id, &req_len);
    if (ret)
        goto out_unlock;

    ret = usb_i3c_bulk_transfer(ch9117_usb, req_len, &actual);
    if (ret) {
        dev_err(&ch9117_usb->intf->dev, "Bulk transfer failed: %d\n", ret);
        goto out_unlock;
    }

    ret = usb_i3c_parse_xfer_response(ch9117_usb, ch9117_usb->bulk_in_buf, actual, first_id,
                                      xfers, nxfers);

out_unlock:
    mutex_unlock(&ch9117_usb->io_mutex);
    return ret;
}

#if LINUX_VERSION_CODE >= KERNEL_VERSION(7, 0, 0)
static int usb_i3c_i2c_xfers(struct i2c_dev_desc *desc, struct i2c_msg *msgs, int nmsgs)
#else
static int usb_i3c_i2c_xfers(struct i2c_dev_desc *desc, const struct i2c_msg *msgs, int nmsgs)
#endif
{
    struct ch9117_usb_dev *ch9117_usb = to_ch9117_usb_dev(desc->common.master);

    DRV_DEBUG(&ch9117_usb->intf->dev, "%s: nmsgs=%d\n", __func__, nmsgs);

    /* Pure I3C product; I2C-compatible devices are not supported yet */
    return -EOPNOTSUPP;
}

static int usb_i3c_bus_init(struct i3c_master_controller *m)
{
    struct ch9117_usb_dev *ch9117_usb = to_ch9117_usb_dev(m);
    struct i3c_device_info info = {};
    u16 mode;
    int ret, addr, code;

    DRV_DEBUG(&ch9117_usb->intf->dev, "%s\n", __func__);

    if (READ_ONCE(ch9117_usb->disconnected) || READ_ONCE(ch9117_usb->i3c.stopping))
        return -ENODEV;

    ret = usb_i3c_get_capability(ch9117_usb, &ch9117_usb->i3c.caps);
    if (ret < 0)
        return ret;

    if (ch9117_usb->i3c.caps.device_role != USB_I3C_DR_CONTROLLER) {
        dev_err(&ch9117_usb->intf->dev, "unsupported I3C DeviceRole %u\n",
                ch9117_usb->i3c.caps.device_role);
        return -ENODEV;
    }

    if (!ch9117_usb->i3c.caps.bus_init) {
        mode = (ch9117_usb->i3c.caps.data_type == USB_I3C_DT_AWARE)
                   ? USB_I3C_AAM_CONTROLLER_DECIDED
                   : USB_I3C_AAM_ENTER_DAA;

        usb_i3c_reset_bus_init_wait(ch9117_usb);

        ret = usb_i3c_initialize_bus(ch9117_usb, mode, NULL, 0);
        if (ret)
            return ret;

        ret = usb_i3c_wait_bus_init(ch9117_usb, USB_I3C_BUS_INIT_TIMEOUT_MS, &code);
        if (ret) {
            dev_err(&ch9117_usb->intf->dev, "I3C bus init notification failed: %d code=%d\n",
                    ret, code);
            return ret;
        }
        if (code) {
            dev_err(&ch9117_usb->intf->dev, "I3C bus init failed (code=%d)\n", code);
            return -EIO;
        }
    } else {
        ret = usb_i3c_wait_bus_init(ch9117_usb, USB_I3C_BUS_INIT_TIMEOUT_MS, &code);
        if (ret)
            return ret;
        if (code) {
            dev_err(&ch9117_usb->intf->dev, "I3C self-init notification failed (code=%d)\n",
                    code);
            return -EIO;
        }
    }

    addr = i3c_master_get_free_addr(m, 0);
    if (addr < 0)
        return addr;

    info.dyn_addr = (u8)addr;
    info.bcr = I3C_BCR_I3C_MASTER;

    if (ch9117_usb->i3c.caps.i3c_dtm & USB_I3C_DTM_HDR_MASK)
        info.bcr |= I3C_BCR_HDR_CAP;
    if (ch9117_usb->i3c.caps.ibic)
        info.bcr |= I3C_BCR_IBI_REQ_CAP;
    if (ch9117_usb->i3c.caps.max_ibi_payload)
        info.bcr |= I3C_BCR_IBI_PAYLOAD;

    ret = i3c_master_set_info(m, &info);
    if (ret)
        return ret;

    dev_info(&ch9117_usb->intf->dev, "I3C bus initialized, master DA=0x%02x bcr=0x%02x\n",
             info.dyn_addr, info.bcr);
    return 0;
}

static int usb_i3c_do_daa(struct i3c_master_controller *m)
{
    struct ch9117_usb_dev *ch9117_usb = to_ch9117_usb_dev(m);
    struct usb_i3c_target *targets = NULL;
    int n = 0, ret, i, code;

    DRV_DEBUG(&ch9117_usb->intf->dev, "%s\n", __func__);

    if (READ_ONCE(ch9117_usb->disconnected) || READ_ONCE(ch9117_usb->i3c.stopping))
        return -ENODEV;

    ret = usb_i3c_reinit_bus_for_daa(ch9117_usb, &code);
    if (ret)
        return ret;
    if (code) {
        dev_err(&ch9117_usb->intf->dev, "I3C re-init for DAA failed (code=%d)\n", code);
        return -EIO;
    }

    ret = usb_i3c_get_target_table(ch9117_usb, &targets, &n);
    if (ret)
        return ret;

    kfree(ch9117_usb->i3c.tdt);
    ch9117_usb->i3c.tdt = targets;
    ch9117_usb->i3c.tdt_count = n;

    for (i = 0; i < n; i++) {
        if (!usb_i3c_addr_is_valid(targets[i].addr)) {
            dev_err(&ch9117_usb->intf->dev, "skip invalid I3C DA 0x%02x\n", targets[i].addr);
            continue;
        }

        ret = i3c_master_add_i3c_dev_locked(m, targets[i].addr);
        if (ret) {
            dev_err(&ch9117_usb->intf->dev, "add I3C device 0x%02x failed: %d, skip\n",
                    targets[i].addr, ret);
            continue;
        }
    }

    usb_i3c_set_target_config(ch9117_usb);

    usb_i3c_ibi_credit_update_all(ch9117_usb);

    return 0;
}

static void usb_i3c_bus_cleanup(struct i3c_master_controller *m)
{
    struct ch9117_usb_dev *ch9117_usb = to_ch9117_usb_dev(m);

    DRV_DEBUG(&ch9117_usb->intf->dev, "%s\n", __func__);

    WRITE_ONCE(ch9117_usb->i3c.stopping, true);
    cancel_work_sync(&ch9117_usb->i3c.ibi_work);

    kfree(ch9117_usb->i3c.tdt);
    ch9117_usb->i3c.tdt = NULL;
    ch9117_usb->i3c.tdt_count = 0;
    ch9117_usb->i3c.ibi_credits_done = false;
    ch9117_usb->i3c.ibi_rx_active = false;
    ch9117_usb->i3c.ibi_rx_len = 0;
}

static int usb_i3c_attach_i3c_dev(struct i3c_dev_desc *desc)
{
    struct ch9117_usb_dev *ch9117_usb = to_ch9117_usb_dev(desc->common.master);
    struct usb_i3c_target *target;
    struct usb_i3c_dev *udev;

    DRV_DEBUG(&ch9117_usb->intf->dev, "%s\n", __func__);

    udev = kzalloc(sizeof(*udev), GFP_KERNEL);
    if (!udev)
        return -ENOMEM;

    udev->desc = desc;
    udev->addr = desc->info.dyn_addr;
    i3c_dev_set_master_data(desc, udev);

    target = usb_i3c_find_target(ch9117_usb, udev->addr);
    if (target && !target->tir && ch9117_usb->i3c.ibi_credits_done)
        udev->credits_granted = true;

    mutex_lock(&ch9117_usb->i3c.dev_lock);
    list_add_tail(&udev->node, &ch9117_usb->i3c.i3c_devs);
    mutex_unlock(&ch9117_usb->i3c.dev_lock);

    DRV_DEBUG(&ch9117_usb->intf->dev, "%s: addr=0x%02x\n", __func__, desc->info.dyn_addr);
    return 0;
}

static int usb_i3c_reattach_i3c_dev(struct i3c_dev_desc *desc, u8 old_dyn_addr)
{
    struct ch9117_usb_dev *ch9117_usb = to_ch9117_usb_dev(desc->common.master);
    struct usb_i3c_dev *udev = i3c_dev_get_master_data(desc);

    DRV_DEBUG(&ch9117_usb->intf->dev, "%s\n", __func__);

    if (udev) {
        mutex_lock(&ch9117_usb->i3c.dev_lock);
        udev->addr = desc->info.dyn_addr;
        mutex_unlock(&ch9117_usb->i3c.dev_lock);
    }

    DRV_DEBUG(&ch9117_usb->intf->dev, "%s: addr=0x%02x old_dyn_addr=0x%02x\n", __func__,
              desc->info.dyn_addr, old_dyn_addr);

    return 0;
}

static void usb_i3c_detach_i3c_dev(struct i3c_dev_desc *desc)
{
    struct ch9117_usb_dev *ch9117_usb = to_ch9117_usb_dev(desc->common.master);
    struct usb_i3c_dev *udev = i3c_dev_get_master_data(desc);
    struct i3c_generic_ibi_pool *pool = NULL;

    DRV_DEBUG(&ch9117_usb->intf->dev, "%s: addr=0x%02x\n", __func__, desc->info.dyn_addr);

    if (!udev)
        return;

    cancel_work_sync(&ch9117_usb->i3c.ibi_work);

    mutex_lock(&ch9117_usb->i3c.dev_lock);
    list_del(&udev->node);
    pool = udev->ibi_pool;
    udev->ibi_pool = NULL;
    if (ch9117_usb->i3c.dbg_udev == udev) {
        ch9117_usb->i3c.dbg_udev = NULL;
        ch9117_usb->i3c.dbg_ibi_enabled = false;
    }
    mutex_unlock(&ch9117_usb->i3c.dev_lock);

    i3c_dev_set_master_data(desc, NULL);
    if (pool)
        i3c_generic_ibi_free_pool(pool);
    kfree(udev);
}

const struct i3c_master_controller_ops usb_i3c_ops = {
    .bus_init = usb_i3c_bus_init,
    .do_daa = usb_i3c_do_daa,
    .send_ccc_cmd = usb_i3c_send_ccc_cmd,
#if LINUX_VERSION_CODE >= KERNEL_VERSION(7, 0, 0)
    .i3c_xfers = usb_i3c_i3c_xfers,
#else
    .priv_xfers = usb_i3c_priv_xfers,
#endif
    .i2c_xfers = usb_i3c_i2c_xfers,
    .request_ibi = usb_i3c_request_ibi,
    .free_ibi = usb_i3c_free_ibi,
    .enable_ibi = usb_i3c_enable_ibi,
    .disable_ibi = usb_i3c_disable_ibi,
    .recycle_ibi_slot = usb_i3c_recycle_ibi_slot,
    .bus_cleanup = usb_i3c_bus_cleanup,
    .attach_i3c_dev = usb_i3c_attach_i3c_dev,
    .reattach_i3c_dev = usb_i3c_reattach_i3c_dev,
    .detach_i3c_dev = usb_i3c_detach_i3c_dev,
};

/*
 * I3C resource registration: initialize I3C private state and register the embedded
 * I3C master with the I3C core. Release is handled by ch9117_i3c_unregister().
 */
int ch9117_i3c_register(struct ch9117_usb_dev *ch9117_usb)
{
    int ret;

    if (!ch9117_usb->i3c.initialized) {
        mutex_init(&ch9117_usb->i3c.dev_lock);
        INIT_LIST_HEAD(&ch9117_usb->i3c.i3c_devs);
        INIT_KFIFO(ch9117_usb->i3c.ibi_ring);
        spin_lock_init(&ch9117_usb->i3c.ibi_ring_lock);
        atomic_set(&ch9117_usb->i3c.ibi_bulk_pending, 0);
        INIT_WORK(&ch9117_usb->i3c.ibi_work, usb_i3c_ibi_work);
        init_completion(&ch9117_usb->i3c.bus_init_done);
        init_completion(&ch9117_usb->i3c.discovery_done);
        init_completion(&ch9117_usb->i3c.addr_change_done);
        ch9117_usb->i3c.stopping = false;

        ch9117_usb->i3c.ibi_wq = alloc_ordered_workqueue("usb_i3c_ibi", WQ_MEM_RECLAIM);
        if (!ch9117_usb->i3c.ibi_wq) {
            dev_err(&ch9117_usb->intf->dev, "failed to allocate IBI workqueue\n");
            return -ENOMEM;
        }

        ch9117_usb->i3c.initialized = true;
    }

    ret = i3c_master_register(&ch9117_usb->i3c.i3c_master, &ch9117_usb->intf->dev, &usb_i3c_ops,
                              false);
    if (ret) {
        dev_err(&ch9117_usb->intf->dev, "i3c_master_register failed: %d\n", ret);
        return ret;
    }

    ch9117_usb->i3c.i3c_registered = true;

    dev_info(&ch9117_usb->intf->dev, "USB I3C master registered as %s\n",
             dev_name(&ch9117_usb->i3c.i3c_master.dev));
    return 0;
}

void ch9117_i3c_unregister(struct ch9117_usb_dev *ch9117_usb)
{
    if (!ch9117_usb)
        return;

    WRITE_ONCE(ch9117_usb->i3c.stopping, true);

    if (ch9117_usb->i3c.i3c_registered) {
        i3c_master_unregister(&ch9117_usb->i3c.i3c_master);
        ch9117_usb->i3c.i3c_registered = false;
    }

    if (ch9117_usb->i3c.initialized) {
        WRITE_ONCE(ch9117_usb->i3c.stopping, true);
        cancel_work_sync(&ch9117_usb->i3c.ibi_work);

        kfree(ch9117_usb->i3c.tdt);
        ch9117_usb->i3c.tdt = NULL;
        ch9117_usb->i3c.tdt_count = 0;
        ch9117_usb->i3c.ibi_credits_done = false;
        ch9117_usb->i3c.ibi_rx_active = false;
        ch9117_usb->i3c.ibi_rx_len = 0;
        atomic_set(&ch9117_usb->i3c.ibi_bulk_pending, 0);
        kfifo_reset(&ch9117_usb->i3c.ibi_ring);

        ch9117_usb->i3c.dbg_udev = NULL;
        ch9117_usb->i3c.dbg_ibi_enabled = false;

        if (ch9117_usb->i3c.ibi_wq) {
            destroy_workqueue(ch9117_usb->i3c.ibi_wq);
            ch9117_usb->i3c.ibi_wq = NULL;
        }

        WARN_ON(!list_empty(&ch9117_usb->i3c.i3c_devs));
        ch9117_usb->i3c.initialized = false;
    }
}
