#ifndef __CH9117_USB_H__
#define __CH9117_USB_H__

#include <linux/types.h>
#include <linux/usb.h>
#include <linux/ioctl.h>
#include <linux/mutex.h>
#include <linux/completion.h>
#include <linux/list.h>
#include <linux/spinlock.h>
#include <linux/workqueue.h>
#include <linux/kfifo.h>
#include <linux/atomic.h>
#include <linux/refcount.h>
#include <linux/fs.h>
#include <linux/printk.h>
#include <linux/gpio/driver.h>
#include <linux/i2c.h>
#include <linux/spi/spi.h>
#include <linux/i3c/device.h>
#include <linux/i3c/master.h>

/*
 * Dynamic debug switch:
 *   drv_debug_enable = 0: disable debug output
 *   drv_debug_enable = 1: output DRV_DEBUG() logs
 *   drv_debug_enable = 2: also output DRV_DEBUG_HEXDUMP() data
 *
 * It can be changed at runtime through the module parameter:
 *   /sys/module/ch9117_i3c_module/parameters/drv_debug_enable
 */
extern int drv_debug_enable;

#define DRV_DEBUG(dev, format, ...)               \
    do {                                          \
        if (dev && drv_debug_enable >= 1)         \
            dev_info(dev, format, ##__VA_ARGS__); \
    } while (0)

#define DRV_DEBUG_HEXDUMP(prefix_str, prefix_type, rowsize, groupsize, buf, len, ascii)      \
    do {                                                                                     \
        if (drv_debug_enable >= 2)                                                           \
            print_hex_dump(KERN_INFO, prefix_str, prefix_type, rowsize, groupsize, buf, len, \
                           ascii);                                                           \
    } while (0)

/* GPIO class commands (CH9117 USB_I2C_SPI protocol, section 2.4) */
#define CH9117_GPIO_REQ_SET_PARAM 0x51
#define CH9117_GPIO_REQ_GET_PARAM 0x52
#define CH9117_GPIO_REQ_GET_STATE 0x53

/* Default sizes for the IBI reassembly buffer, IBI ring buffer, and Bulk transfer buffers */
#define USB_I3C_IBI_MAX_PAYLOAD 4096
#define USB_I3C_IBI_RING_SIZE   4096
#define USB_I3C_BULK_BUF_SIZE   4096

/* Interrupt endpoint notification types (USB I3C Device Class Rev 1.1 / CH9117 protocol) */
#define USB_I3C_NOTIF_BUS_INIT          0x01
#define USB_I3C_NOTIF_ADDR_CHANGE       0x02
#define USB_I3C_NOTIF_BUS_ERROR         0x03
#define USB_I3C_NOTIF_IBI               0x04
#define USB_I3C_NOTIF_ACTIVE_CTRL_EVENT 0x05
#define USB_I3C_NOTIF_STALL_ON_NACK     0x06
#define USB_I3C_NOTIF_DEVICE_STATUS     0x07
#define USB_I3C_NOTIF_TARGET_DISCOVERY  0x08
#define USB_I3C_NOTIF_GPIO_INTERRUPT    0x11
#define USB_I3C_NOTIF_GPIO_CONFIG       0x12

/* CH9117 GPIO: GPIO0..GPIO9, 10 lines in total; GPIO_PARAM is 11 bytes */
#define CH9117_GPIO_NUM       10
#define CH9117_GPIO_PARAM_LEN 11

/* Character device nodes: /dev/ch9117_iodev0 .. /dev/ch9117_iodev7 */
#define CH9117_MAX_CNT    8
#define CH9117_IODRV_NAME "ch9117_io"

#define CH9117_IOCTL_MAGIC       'C'
#define CH9117_IOCTL_GET_VERSION _IOR(CH9117_IOCTL_MAGIC, 0x00, int)
#define CH9117_IOCTL_CONTROL     _IOWR(CH9117_IOCTL_MAGIC, 0x01, struct ch9117_io_control)
#define CH9117_IOCTL_BULK_OUT    _IOWR(CH9117_IOCTL_MAGIC, 0x02, struct ch9117_io_bulk)
#define CH9117_IOCTL_BULK_IN     _IOWR(CH9117_IOCTL_MAGIC, 0x03, struct ch9117_io_bulk)

/* Generic control transfer: corresponds to usb_control_msg() */
struct ch9117_io_control {
    __u8 request_type;   /* bmRequestType */
    __u8 request;        /* bRequest */
    __u16 value;         /* wValue */
    __u16 index;         /* wIndex */
    __u16 length;        /* wLength: length of the control data stage */
    __u16 timeout_ms;    /* 0 means use the driver default timeout */
    __s32 actual_length; /* Output: actual transfer length */
    __u32 reserved;
    __u64 data; /* Userspace data buffer address */
};

/* Generic Bulk transfer: corresponds to usb_bulk_msg() */
struct ch9117_io_bulk {
    __u32 length;        /* Request length */
    __u32 timeout_ms;    /* 0 means use the driver default timeout */
    __s32 actual_length; /* Output: actual transfer length */
    __u32 reserved;
    __u64 data; /* Userspace data buffer address */
};

/* I3C device capabilities: parsed result of the GET_I3C_CAPABILITY (0x04) response */
struct usb_i3c_caps {
    bool valid;       /* Whether the capability structure was parsed successfully */
    u16 total_length; /* Total capability structure length in bytes, including the DW0 header */

    /* I3C Capability Header (DW0) */
    u8 device_role; /* 1=Controller, 2=Target, 3=Secondary Target */
    u8 data_type;   /* Data Type (DT): 1=Aware, 2=Not Aware, 3=Aware From Host */
    u8 error_code;  /* 0=capability structure included, 0xFF=not included */

    /* I3C Device Data (DW1..DW9) */
    u8 static_addr;       /* DW1[7:0], bit7 reserved */
    u8 devices_present;   /* DW1[15:8], I2C Target type */
    bool hcr;             /* DW1[20] Handoff Controller Role */
    bool hjc;             /* DW1[21] Hot-Join Capability */
    bool ibic;            /* DW1[22] In-Band Interrupt Capability */
    bool bus_init;        /* DW1[23] 0=Host triggered, 1=controller self-initialized */
    bool prc;             /* DW1[24] Pending Read Capability */
    bool si;              /* DW1[25] Self-Initiated */
    bool dpr;             /* DW1[26] Delayed Pending Read */
    bool psdr;            /* DW1[27] Pending Read SDR */
    bool phdr;            /* DW1[28] Pending Read HDR */
    bool scpr;            /* DW1[31] Single Command Pending Read */
    u16 mipi_i3c_major;   /* DW2[31:16] */
    u16 mipi_i3c_minor;   /* DW2[15:0] */
    u16 mipi_disco_major; /* DW3[31:16] */
    u16 mipi_disco_minor; /* DW3[15:0] */
    u8 i2c_dtr;           /* DW4[7:0] I2C rate bitmap */
    u16 i2c_udr1_khz;     /* DW4[31:16] */
    u16 i2c_udr2_khz;     /* DW5[15:0] */
    u16 i2c_udr3_khz;     /* DW5[31:16] */
    u8 i3c_dtm;           /* DW6[7:0] I3C transfer mode bitmap */
    u8 i3c_dtr;           /* DW6[15:8] I3C rate bitmap */
    u16 tmec_len;         /* DW6[31:16] TMEC length in bytes */
    u32 i3c_udr1_khz;     /* DW7[31:0] */
    u32 i3c_udr2_khz;     /* DW8[31:0] */
    u32 max_ibi_payload;  /* DW9[31:0], 0=unlimited */
};

/* Target device table entry: one entry (16 bytes) in GET_TARGET_DEVICE_TABLE (0x06) */
struct usb_i3c_target {
    u8 addr;             /* Target Address, 7 bits, bit7=0 */
    u8 target_type;      /* Target Type: 0=I3C, 1=I2C */
    u8 change_flags;     /* Change Flags: 0=none, 1=address, 2=TIR,
                          * 3=CRR, 4=IBIT, 5=Hot-Join
                          */
    u8 asa;              /* ASA: 0=no SA, 1=SETDASA, 2=SETAASA, 3=both supported */
    bool tir;            /* Target Interrupt Request: 0=accept, 1=reject */
    bool crr;            /* Controller Role Request: 0=accept, 1=reject */
    bool ibit;           /* IBI Timestamp: 0=disabled, 1=enabled */
    bool daa;            /* Dynamic Address Assignment with ENTDAA */
    bool eir;            /* End IBI Read: 0=stop when credits reach 0, 1=continue */
    bool pending_read;   /* Pending Read Capability */
    bool valid_pid;      /* Valid PID (VPID) */
    u32 max_ibi_payload; /* DW2: maximum IBI payload, 0=unlimited */
    u8 bcr;              /* DW3[7:0] Bus Characteristic Register */
    u8 dcr;              /* DW3[15:8] DCR (LVR for I2C devices) */
    u16 pid_lo;          /* DW3[31:16] Provisional ID Low */
    u32 pid_hi;          /* DW4[31:0] Provisional ID High */
};

/*
 * Private data for each registered I3C Target. The IBI slot pool must be
 * kept per device because the core's i3c_device_request_ibi() requests
 * it per device.
 */
struct usb_i3c_dev {
    struct list_head node;
    struct i3c_dev_desc *desc;
    struct i3c_generic_ibi_pool *ibi_pool;
    u8 addr;
    bool ibi_enabled;
    bool credits_granted;
    u16 nack_debt;       /* Accumulated credit debt from code=4 NACKs (to be replenished) */
    u16 credits;         /* Available credits reported by the controller's latest Tag=3 ack */
    u16 credit_pending;  /* Credits for ACKed IBIs that are pending return */
    u16 credit_inflight; /* Credits for the IBI_CREDIT_UPDATE currently in flight */
};

/*
 * The interrupt URB callback cannot sleep. Enqueue into the IBI ring first
 * and let ibi_work handle it in process context.
 */
struct usb_i3c_ibi_ring_entry {
    u8 addr;
    u8 code;
    u16 credits;
};

/*
 * I3C controller resources.
 */
struct ch9117_i3c {
    /* Embedded I3C master controller, registered with the I3C core */
    struct i3c_master_controller i3c_master;

    struct usb_i3c_caps caps; /* Cached GET_I3C_CAPABILITY parse result */
    struct usb_i3c_target *tdt;
    int tdt_count;

    /* List of private data for registered I3C devices; protects IBI pool allocation/free/lookup
     */
    struct list_head i3c_devs;
    struct mutex dev_lock;

    /* IBI notification ring buffer (kfifo): the interrupt URB callback only
     * enqueues; Bulk/control transfers are done in the work item.
     */
    struct workqueue_struct *ibi_wq;
    struct work_struct ibi_work;
    spinlock_t ibi_ring_lock;
    DECLARE_KFIFO(ibi_ring, struct usb_i3c_ibi_ring_entry, USB_I3C_IBI_RING_SIZE);
    atomic_t ibi_bulk_pending; /* Number of IBIs notified but not yet read from Bulk IN */

    /*
     * IBI Bulk Response reassembly state. Protected by
     * ch9117_usb_dev.io_mutex: one IBI may be split into multiple
     * Tag=1 Bulk Responses until LB=1.
     */
    bool ibi_rx_active;
    u16 ibi_rx_next_seq;
    u8 ibi_rx_addr;
    unsigned int ibi_rx_len;
    u8 ibi_rx_buf[USB_I3C_IBI_MAX_PAYLOAD];

    u32 buffer_available;   /* GET_BUFFER_AVAILABLE return value */
    bool ibi_credits_done;  /* Whether the initial credits were successfully issued */
    u32 ibi_count;          /* Statistics: number of complete IBIs received */
    u32 ibi_credit_updates; /* Statistics: number of credit updates */
    unsigned long ibi_last_credit_topup; /* Last NACK credit top-up time (throttling) */
    struct usb_i3c_dev *dbg_udev;
    bool dbg_ibi_enabled;

    /* Wait for the bus initialization status notification (type=0x01) */
    struct completion bus_init_done;
    /* Wait for the target discovery completion notification (type=0x08) */
    struct completion discovery_done;
    /* Wait for the address change notification (type=0x02) */
    struct completion addr_change_done;
    bool bus_init_done_flag; /* Bus initialization done flag; prevents a notification
                              * arriving before the waiter from being lost
                              */
    int bus_init_code;       /* Bus init notification status (0=success) */
    int discovery_code;      /* Target discovery completion status */
    int addr_change_code;    /* Address change status */
    int bus_error_code;      /* Bus error code */
    int device_status_code;  /* Device status code */

    bool initialized;    /* Whether the I3C private resources have been initialized */
    bool i3c_registered; /* Whether i3c_master_register succeeded */
    bool stopping;       /* Teardown started: drop new notifications/work */
};

#define CH9117_SPI_MAX_SLAVES 4

/*
 * SPI controller resources.
 */
struct ch9117_spi {
    struct spi_controller *controller;
    struct spi_device
        *slaves[CH9117_SPI_MAX_SLAVES]; /* Automatically created SPI slave devices */
    unsigned int num_slaves;            /* Number of slave devices created */
    bool registered;
    u8 param[8];
    bool param_valid;
    bool cs_enabled[4]; /* SPI_PARAM bit0..bit3 correspond to CS0..CS3 */
};

/*
 * I2C controller resources.
 */
struct ch9117_i2c {
    struct i2c_adapter adapter;
    struct i2c_client *client; /* Automatically created I2C client device */
    bool registered;
    u8 param[8];
    bool param_valid;
};

/*
 * GPIO controller resources.
 */
struct ch9117_gpio {
    struct gpio_chip chip;
    u8 param[CH9117_GPIO_PARAM_LEN]; /* Shadow GPIO_PARAM, protected by io_mutex */
    bool registered;
    int irq_base;                 /* Dynamically allocated IRQ base, <0 means not allocated */
    unsigned long irq_enabled;    /* bit0..bit9 correspond to GPIO0..GPIO9 */
    u8 irq_type[CH9117_GPIO_NUM]; /* Trigger type: 0=falling edge, 1=rising edge, 2=both edges
                                   */
    spinlock_t irq_lock;          /* Protects irq_enabled / irq_type */
    /* IRQ callback cannot sleep; dispatch configuration to a workqueue */
    struct work_struct irq_work;
    struct completion config_done; /* Wait for the GPIO_CONFIG (0x12) notification */
    int config_status;             /* GPIO_CONFIG NotificationCode: 0=success, 1=failure */
};

struct ch9117_usb_dev {
    struct usb_device *udev;    /* USB device */
    struct usb_interface *intf; /* Bound USB interface (logging/lifetime) */

    int minor;                /* Character device minor, <0 means not allocated */
    struct device *class_dev; /* Class device for /dev/ch9117_iodev%d */

    struct usb_endpoint_descriptor *ep_int_in; /* Interrupt IN endpoint: device notifications */
    struct usb_endpoint_descriptor *ep_bulk_in;  /* Bulk IN endpoint: responses/read data */
    struct usb_endpoint_descriptor *ep_bulk_out; /* Bulk OUT endpoint: requests/write data */

    u8 *int_buf;        /* DMA-coherent interrupt URB buffer */
    dma_addr_t int_dma; /* DMA address of int_buf */
    size_t int_size;    /* Size of int_buf (= interrupt endpoint wMaxPacketSize) */
    u8 *bulk_in_buf;    /* Bulk IN receive buffer (USB_I3C_BULK_BUF_SIZE) */
    u8 *bulk_out_buf;   /* Bulk OUT transmit buffer (USB_I3C_BULK_BUF_SIZE) */

    u8 bInterval;
    struct urb *int_urb; /* Persistent interrupt URB; resubmitted by the callback */

    u16 next_request_id;   /* Bulk request ID, incremented per request (0 skipped) */
    struct mutex io_mutex; /* Serializes Bulk request/response transactions */
    bool disconnected; /* USB disconnected flag; prevents resubmission of the interrupt URB */

    /*
     * Lifetime reference: one reference is held by the bound USB device,
     * each open /dev/ch9117_iodevN takes an additional reference.  This lets
     * disconnect() wait for open file descriptors before freeing the device.
     */
    refcount_t refs;
    struct completion release_done;

    struct ch9117_i3c i3c;
    struct ch9117_spi spi;
    struct ch9117_i2c i2c;
    struct ch9117_gpio gpio;
};

extern const struct i3c_master_controller_ops usb_i3c_ops;

void ch9117_i3c_handle_notification(struct ch9117_usb_dev *ch9117_usb, u8 type, u16 code,
                                    const u8 *data);
void ch9117_gpio_handle_notification(struct ch9117_usb_dev *ch9117_usb, u8 type, u16 code);

/* IBI workqueue handler, defined in ch9117_i3c_master.c */
void usb_i3c_ibi_work(struct work_struct *work);

/* I3C resource registration/unregistration, defined in ch9117_i3c_master.c */
int ch9117_i3c_register(struct ch9117_usb_dev *ch9117_usb);
void ch9117_i3c_unregister(struct ch9117_usb_dev *ch9117_usb);

/*
 * Handle non-Regular I3C responses on Bulk IN (Tag=1 IBI / Tag=3 credit ack).
 * Defined in ch9117_i3c_master.c. When their own Bulk transfers read these
 * responses, SPI/I2C call this function and I3C performs the parsing;
 * returning true means the response was handled.
 * The caller must hold ch9117_usb->io_mutex.
 */
bool ch9117_i3c_handle_bulk_event(struct ch9117_usb_dev *ch9117_usb, const u8 *buf, int len);

/* SPI resource registration/unregistration, defined in ch9117_spi_master.c */
int ch9117_spi_register(struct ch9117_usb_dev *ch9117_usb);
void ch9117_spi_unregister(struct ch9117_usb_dev *ch9117_usb);

/* I2C resource registration/unregistration, defined in ch9117_i2c.c */
int ch9117_i2c_register(struct ch9117_usb_dev *ch9117_usb);
void ch9117_i2c_unregister(struct ch9117_usb_dev *ch9117_usb);

/* GPIO resource registration/unregistration, defined in ch9117_gpiochip.c */
int ch9117_gpio_register(struct ch9117_usb_dev *ch9117_usb);
void ch9117_gpio_unregister(struct ch9117_usb_dev *ch9117_usb);

/* GPIO interrupt notification entry, called by the interrupt endpoint notification handler */
void ch9117_gpio_irq_notify(struct ch9117_usb_dev *ch9117_usb, u16 code);

int ch9117_gpio_read_param(struct ch9117_usb_dev *ch9117_usb, u8 param[CH9117_GPIO_PARAM_LEN]);
int ch9117_gpio_write_param(struct ch9117_usb_dev *ch9117_usb,
                            const u8 param[CH9117_GPIO_PARAM_LEN]);

#endif /* __CH9117_USB_H__ */
