/*
 * Built-in USB host for the i.MX RT1062 device controller
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * Plays the part of the computer the board is plugged into. Once the guest
 * starts its controller this resets the bus, enumerates the device and
 * selects its first configuration. Functions it recognises are connected
 * to QEMU backends:
 *
 *   CDC ACM serial ports  ->  character devices
 *
 * Everything else in the configuration is left alone.
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/timer.h"
#include "hw/arm/imxrt1062.h"

#define ATTACH_DELAY_NS     (100 * SCALE_MS)
#define ENUM_DELAY_NS       (20 * SCALE_MS)
#define WORK_DELAY_NS       (20 * SCALE_US)
#define EP0_MAX_PACKET      64

enum { CTRL_IDLE, CTRL_DATA_IN, CTRL_DATA_OUT, CTRL_STATUS_IN,
       CTRL_STATUS_OUT };

enum { ENUM_NONE, ENUM_DEV_DESC, ENUM_SET_ADDRESS, ENUM_CFG_HEADER,
       ENUM_CFG_DESC, ENUM_SET_CONFIG, ENUM_FUNCTIONS, ENUM_DONE };

#define USB_DT_DEVICE       1
#define USB_DT_CONFIG       2
#define USB_DT_INTERFACE    4
#define USB_DT_ENDPOINT     5

#define USB_CLASS_COMM      0x02
#define USB_CLASS_CDC_DATA  0x0a

static void host_enum_next(IMXRTUSBState *s, bool ok);

#define host_log(s, fmt, ...) \
    do { \
        if ((s)->host.debug) { \
            qemu_log("imxrt-usb-host: " fmt, ## __VA_ARGS__); \
        } \
    } while (0)

static void host_schedule(IMXRTUSBState *s)
{
    timer_mod(s->host.work_timer,
              qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + WORK_DELAY_NS);
}

/* ---- control transfers on endpoint 0 --------------------------------- */

static void host_control(IMXRTUSBState *s, uint8_t type, uint8_t request,
                         uint16_t value, uint16_t index, uint16_t length,
                         const uint8_t *data)
{
    IMXRTUSBHost *h = &s->host;

    h->setup[0] = type;
    h->setup[1] = request;
    stw_le_p(h->setup + 2, value);
    stw_le_p(h->setup + 4, index);
    stw_le_p(h->setup + 6, length);
    h->ctrl_len = MIN(length, sizeof(h->ctrl_buf));
    h->ctrl_done = 0;
    if (length == 0) {
        h->ctrl_state = CTRL_STATUS_IN;
    } else if (type & 0x80) {
        h->ctrl_state = CTRL_DATA_IN;
    } else {
        memcpy(h->ctrl_buf, data, h->ctrl_len);
        h->ctrl_state = CTRL_DATA_OUT;
    }
    imxrt_usb_send_setup(s, h->setup);
}

static void host_control_work(IMXRTUSBState *s)
{
    IMXRTUSBHost *h = &s->host;
    int n;

    switch (h->ctrl_state) {
    case CTRL_DATA_IN:
        while (h->ctrl_done < h->ctrl_len) {
            n = imxrt_usb_packet_in(s, 0, h->ctrl_buf + h->ctrl_done,
                                    h->ctrl_len - h->ctrl_done);
            if (n < 0) {
                /* No more data but the status stage is ready: short reply */
                if (h->ctrl_done && imxrt_usb_ep_primed(s, 0, false)) {
                    break;
                }
                return;
            }
            h->ctrl_done += n;
            if (n < EP0_MAX_PACKET) {
                break;
            }
        }
        h->ctrl_state = CTRL_STATUS_OUT;
        /* fall through */
    case CTRL_STATUS_OUT:
        if (imxrt_usb_packet_out(s, 0, NULL, 0) < 0) {
            return;
        }
        break;
    case CTRL_DATA_OUT:
        while (h->ctrl_done < h->ctrl_len) {
            n = imxrt_usb_packet_out(s, 0, h->ctrl_buf + h->ctrl_done,
                                     MIN(h->ctrl_len - h->ctrl_done,
                                         EP0_MAX_PACKET));
            if (n < 0) {
                return;
            }
            h->ctrl_done += n;
        }
        h->ctrl_state = CTRL_STATUS_IN;
        /* fall through */
    case CTRL_STATUS_IN:
        if (imxrt_usb_packet_in(s, 0, h->ctrl_buf, 0) < 0) {
            return;
        }
        break;
    default:
        return;
    }
    h->ctrl_state = CTRL_IDLE;
    host_enum_next(s, true);
}

void imxrt_usb_host_stalled(IMXRTUSBState *s)
{
    IMXRTUSBHost *h = &s->host;

    if (h->ctrl_state != CTRL_IDLE) {
        host_log(s, "request %02x %02x stalled\n", h->setup[0], h->setup[1]);
        h->ctrl_state = CTRL_IDLE;
        host_enum_next(s, false);
    }
}

/* ---- CDC ACM serial ports -------------------------------------------- */

static int serial_can_receive(void *opaque)
{
    IMXRTUSBSerial *ser = opaque;
    IMXRTUSBState *s = ser->usb;

    if (!s->host.configured || !ser->out.addr ||
        !imxrt_usb_ep_primed(s, ser->out.addr & 0xf, false)) {
        return 0;
    }
    return ser->out.max_packet;
}

static void serial_receive(void *opaque, const uint8_t *buf, int size)
{
    IMXRTUSBSerial *ser = opaque;

    imxrt_usb_packet_out(ser->usb, ser->out.addr & 0xf, buf, size);
}

static void serial_work(IMXRTUSBState *s, IMXRTUSBSerial *ser)
{
    uint8_t buf[IMXRT_USB_MAX_PKT];
    int n;

    while (ser->in.addr &&
           (n = imxrt_usb_packet_in(s, ser->in.addr & 0xf, buf,
                                    sizeof(buf))) >= 0) {
        if (n) {
            qemu_chr_fe_write_all(&ser->chr, buf, n);
        }
    }
    qemu_chr_fe_accept_input(&ser->chr);
}

/* ---- enumeration ------------------------------------------------------ */

static void host_parse_config(IMXRTUSBState *s)
{
    IMXRTUSBHost *h = &s->host;
    IMXRTUSBSerial *ser = NULL;
    int comm_iface = -1;
    uint8_t iface_class = 0;

    h->num_serial = 0;
    for (uint32_t i = 0; i + 2 <= h->cfg_len && h->cfg_desc[i] >= 2;
         i += h->cfg_desc[i]) {
        const uint8_t *d = &h->cfg_desc[i];

        if (i + d[0] > h->cfg_len) {
            break;
        }
        if (d[1] == USB_DT_INTERFACE && d[0] >= 9) {
            iface_class = d[5];
            ser = NULL;
            host_log(s, "interface %d alt %d class %02x/%02x\n", d[2], d[3],
                     d[5], d[6]);
            if (iface_class == USB_CLASS_COMM) {
                comm_iface = d[2];
            } else if (iface_class == USB_CLASS_CDC_DATA &&
                       h->num_serial < IMXRT_USB_SERIALS) {
                ser = &h->serial[h->num_serial++];
                ser->comm_iface = comm_iface < 0 ? d[2] : comm_iface;
                ser->in.addr = ser->out.addr = 0;
            }
        } else if (d[1] == USB_DT_ENDPOINT && d[0] >= 7) {
            IMXRTUSBEndpoint ep = {
                .addr = d[2],
                .max_packet = lduw_le_p(d + 4) & 0x7ff,
            };

            host_log(s, "  endpoint %02x attr %02x max packet %d\n", d[2],
                     d[3], ep.max_packet);
            if (ser && (d[3] & 3) == 2) {       /* bulk */
                if (ep.addr & 0x80) {
                    ser->in = ep;
                } else {
                    ser->out = ep;
                }
            }
        }
    }
}

static void host_enum_next(IMXRTUSBState *s, bool ok)
{
    IMXRTUSBHost *h = &s->host;
    static const uint8_t line_coding[7] = {
        0x00, 0xc2, 0x01, 0x00,     /* 115200 baud */
        0, 0, 8,                    /* 1 stop bit, no parity, 8 data bits */
    };

    switch (h->enum_step) {
    case ENUM_NONE:
        h->enum_step = ENUM_DEV_DESC;
        host_control(s, 0x80, 6, USB_DT_DEVICE << 8, 0, 18, NULL);
        return;
    case ENUM_DEV_DESC:
        memcpy(h->dev_desc, h->ctrl_buf, sizeof(h->dev_desc));
        host_log(s, "device %04x:%04x\n", lduw_le_p(h->dev_desc + 8),
                 lduw_le_p(h->dev_desc + 10));
        h->enum_step = ENUM_SET_ADDRESS;
        host_control(s, 0x00, 5, 1, 0, 0, NULL);
        return;
    case ENUM_SET_ADDRESS:
        h->enum_step = ENUM_CFG_HEADER;
        host_control(s, 0x80, 6, USB_DT_CONFIG << 8, 0, 9, NULL);
        return;
    case ENUM_CFG_HEADER:
        h->cfg_len = MIN(lduw_le_p(h->ctrl_buf + 2), sizeof(h->cfg_desc));
        h->enum_step = ENUM_CFG_DESC;
        host_control(s, 0x80, 6, USB_DT_CONFIG << 8, 0, h->cfg_len, NULL);
        return;
    case ENUM_CFG_DESC:
        h->cfg_len = MIN(h->cfg_len, h->ctrl_done);
        memcpy(h->cfg_desc, h->ctrl_buf, h->cfg_len);
        host_parse_config(s);
        h->enum_step = ENUM_SET_CONFIG;
        host_control(s, 0x00, 9, h->cfg_desc[5], 0, 0, NULL);
        return;
    case ENUM_SET_CONFIG:
        h->enum_step = ENUM_FUNCTIONS;
        h->enum_sub = 0;
        /* fall through */
    case ENUM_FUNCTIONS:
        /* Two class requests per serial port: line coding, then DTR/RTS */
        if (h->enum_sub < h->num_serial * 2) {
            IMXRTUSBSerial *ser = &h->serial[h->enum_sub / 2];

            if (h->enum_sub++ % 2 == 0) {
                host_control(s, 0x21, 0x20, 0, ser->comm_iface,
                             sizeof(line_coding), line_coding);
            } else {
                host_control(s, 0x21, 0x22, 3, ser->comm_iface, 0, NULL);
            }
            return;
        }
        h->enum_step = ENUM_DONE;
        h->configured = true;
        host_log(s, "configured, %d serial port(s)\n", h->num_serial);
        host_schedule(s);
        return;
    }
    (void)ok;
}

/* ---- scheduling -------------------------------------------------------- */

static void host_work(void *opaque)
{
    IMXRTUSBState *s = opaque;
    IMXRTUSBHost *h = &s->host;

    if (!h->attached) {
        return;
    }
    host_control_work(s);
    if (h->configured) {
        for (int i = 0; i < h->num_serial; i++) {
            serial_work(s, &h->serial[i]);
        }
    }
}

static void host_attach(void *opaque)
{
    IMXRTUSBState *s = opaque;
    IMXRTUSBHost *h = &s->host;

    if (!h->attached) {
        /* Device connected: reset the bus, then start talking to it. */
        h->attached = true;
        imxrt_usb_bus_reset(s);
        timer_mod(h->attach_timer,
                  qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + ENUM_DELAY_NS);
    } else if (h->enum_step == ENUM_NONE) {
        host_enum_next(s, true);
    }
}

void imxrt_usb_host_kick(IMXRTUSBState *s)
{
    if (s->host.attached) {
        host_schedule(s);
    }
}

void imxrt_usb_host_run_stop(IMXRTUSBState *s, bool run)
{
    IMXRTUSBHost *h = &s->host;

    imxrt_usb_host_reset(s);
    if (run) {
        timer_mod(h->attach_timer,
                  qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + ATTACH_DELAY_NS);
    }
}

void imxrt_usb_host_reset(IMXRTUSBState *s)
{
    IMXRTUSBHost *h = &s->host;

    if (h->attach_timer) {
        timer_del(h->attach_timer);
        timer_del(h->work_timer);
    }
    h->attached = h->configured = false;
    h->ctrl_state = CTRL_IDLE;
    h->enum_step = ENUM_NONE;
    h->num_serial = 0;
}

void imxrt_usb_host_init(IMXRTUSBState *s)
{
    for (int i = 0; i < IMXRT_USB_SERIALS; i++) {
        s->host.serial[i].usb = s;
    }
}

void imxrt_usb_host_realize(IMXRTUSBState *s)
{
    IMXRTUSBHost *h = &s->host;

    h->attach_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, host_attach, s);
    h->work_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, host_work, s);
    for (int i = 0; i < IMXRT_USB_SERIALS; i++) {
        qemu_chr_fe_set_handlers(&h->serial[i].chr, serial_can_receive,
                                 serial_receive, NULL, NULL, &h->serial[i],
                                 NULL, true);
    }
}
