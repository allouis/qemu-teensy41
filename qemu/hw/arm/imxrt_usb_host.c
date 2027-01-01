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
 *   CDC ACM serial ports           ->  character devices
 *   MIDI streaming                 ->  a character device carrying raw MIDI
 *   Audio streaming, device to host ->  the audio backend (16-bit PCM)
 *
 * Everything else in the configuration is left alone, including audio from
 * the host to the device.
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/timer.h"
#include "hw/arm/imxrt1062.h"

#define ATTACH_DELAY_NS     (100 * SCALE_MS)
#define ENUM_DELAY_NS       (20 * SCALE_MS)
#define EP0_MAX_PACKET      64

enum { CTRL_IDLE, CTRL_DATA_IN, CTRL_DATA_OUT, CTRL_STATUS_IN,
       CTRL_STATUS_OUT };

enum { ENUM_NONE, ENUM_DEV_DESC, ENUM_SET_ADDRESS, ENUM_CFG_HEADER,
       ENUM_CFG_DESC, ENUM_SET_CONFIG, ENUM_FUNCTIONS, ENUM_DONE };

#define USB_DT_DEVICE       1
#define USB_DT_CONFIG       2
#define USB_DT_INTERFACE    4
#define USB_DT_ENDPOINT     5

#define USB_DT_CS_INTERFACE 0x24

#define USB_CLASS_AUDIO     0x01
#define USB_CLASS_COMM      0x02
#define USB_CLASS_CDC_DATA  0x0a
#define USB_AUDIO_STREAMING 0x02
#define USB_MIDI_STREAMING  0x03
#define USB_AC_HEADER       0x01
#define USB_AC_CLOCK_SOURCE 0x0a
#define USB_AS_GENERAL      0x01
#define USB_AS_FORMAT_TYPE  0x02
#define UAC2_CUR            0x01
#define UAC2_SAM_FREQ       0x0100

#define MICROFRAME_NS       125000

static void host_enum_next(IMXRTUSBState *s, bool ok);

#define host_log(s, fmt, ...) \
    do { \
        if ((s)->host.debug) { \
            qemu_log("imxrt-usb-host: " fmt, ## __VA_ARGS__); \
        } \
    } while (0)

static void host_schedule(IMXRTUSBState *s)
{
    /*
     * A host talks to a high-speed device once a microframe. Keeping to
     * that grid also means the tokens, the start-of-frame and the audio
     * poll are all served in one pass of the main loop.
     */
    if (!timer_pending(s->host.work_timer)) {
        timer_mod(s->host.work_timer,
                  (qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) / MICROFRAME_NS + 1) *
                  MICROFRAME_NS);
    }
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

/* ---- browser bridge ---------------------------------------------------- */

/*
 * A WebAssembly build has no sockets or sound card to attach to. Instead the
 * first USB serial port and the audio stream are exposed to the page through
 * single-producer, single-consumer rings in the (shared) wasm memory: the
 * page gets their addresses from imxrt_web_ring() and then reads and writes
 * them directly, from its main thread or an audio worklet.
 */
#ifdef __EMSCRIPTEN__
#include <emscripten.h>

#define WEB_RING_SIZE   (1u << 18)      /* power of two */

typedef struct WebRing {
    uint32_t wr;                /* free-running, written by the producer */
    uint32_t rd;                /* free-running, written by the consumer */
    uint32_t rate;              /* audio only: sample rate, 0 when idle */
    uint32_t channels;          /* audio only: 16-bit signed LE channels */
    uint8_t data[WEB_RING_SIZE];
} WebRing;

/* 0: serial device to page, 1: serial page to device, 2: audio to page */
static WebRing web_ring[3];

void *imxrt_web_ring(int which);
EMSCRIPTEN_KEEPALIVE void *imxrt_web_ring(int which)
{
    return which >= 0 && which < 3 ? &web_ring[which] : NULL;
}

static void web_put(WebRing *r, const uint8_t *buf, uint32_t len)
{
    uint32_t wr = r->wr;

    if (len > WEB_RING_SIZE - (wr - qatomic_read(&r->rd))) {
        return;                 /* the page is not reading: drop */
    }
    for (uint32_t i = 0; i < len; i++) {
        r->data[(wr + i) & (WEB_RING_SIZE - 1)] = buf[i];
    }
    qatomic_set(&r->wr, wr + len);
}
#endif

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
#ifdef __EMSCRIPTEN__
            if (ser == &s->host.serial[0]) {
                web_put(&web_ring[0], buf, n);
            }
#endif
        }
    }
    qemu_chr_fe_accept_input(&ser->chr);
}

#ifdef __EMSCRIPTEN__
static void web_serial_poll(void *opaque)
{
    IMXRTUSBState *s = opaque;
    IMXRTUSBSerial *ser = &s->host.serial[0];
    WebRing *r = &web_ring[1];
    uint8_t buf[IMXRT_USB_MAX_PKT];
    int max;

    while (r->rd != qatomic_read(&r->wr) &&
           (max = serial_can_receive(ser)) > 0) {
        uint32_t n = MIN((uint32_t)max, qatomic_read(&r->wr) - r->rd);

        n = MIN(n, sizeof(buf));
        for (uint32_t i = 0; i < n; i++) {
            buf[i] = r->data[(r->rd + i) & (WEB_RING_SIZE - 1)];
        }
        qatomic_set(&r->rd, r->rd + n);
        serial_receive(ser, buf, n);
    }
    timer_mod(s->host.web_timer,
              qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + 2 * SCALE_MS);
}
#endif

/* ---- MIDI streaming --------------------------------------------------- */

/* Bytes of MIDI data in a USB MIDI event packet, by code index number */
static const uint8_t midi_cin_len[16] = {
    0, 0, 2, 3, 3, 1, 2, 3, 3, 3, 3, 3, 2, 2, 3, 1,
};

static int midi_can_receive(void *opaque)
{
    IMXRTUSBMidi *m = opaque;
    IMXRTUSBState *s = m->usb;

    if (!s->host.configured || !m->out.addr ||
        !imxrt_usb_ep_primed(s, m->out.addr & 0xf, false)) {
        return 0;
    }
    /* Each MIDI byte can grow into a whole 4-byte event packet. */
    return m->out.max_packet / 4;
}

static int midi_message_len(uint8_t status)
{
    if (status < 0xf0) {
        return (status & 0xe0) == 0xc0 ? 2 : 3;
    }
    switch (status) {
    case 0xf1: case 0xf3:
        return 2;
    case 0xf2:
        return 3;
    default:
        return 1;
    }
}

static void midi_receive(void *opaque, const uint8_t *buf, int size)
{
    IMXRTUSBMidi *m = opaque;
    uint8_t pkt[IMXRT_USB_MAX_PKT];
    int n = 0;

    for (int i = 0; i < size && n + 4 <= m->out.max_packet; i++) {
        uint8_t b = buf[i];
        uint8_t cin = 0;

        if (b >= 0xf8) {                    /* real-time: single byte */
            pkt[n++] = 0x0f;
            pkt[n++] = b;
            pkt[n++] = 0;
            pkt[n++] = 0;
            continue;
        }
        if (b == 0xf0) {                    /* start of system exclusive */
            m->status = 0xf0;
            m->msg[0] = b;
            m->msg_len = 1;
            continue;
        }
        if (m->status == 0xf0) {
            if (b & 0x80) {                 /* end (0xf7) or interruption */
                m->msg[m->msg_len++] = 0xf7;
                cin = 0x4 + m->msg_len;     /* 5, 6, 7: ends with 1-3 bytes */
                m->status = 0;
            } else {
                m->msg[m->msg_len++] = b;
                if (m->msg_len == 3) {
                    cin = 0x4;              /* sysex continues */
                }
            }
        } else if (b & 0x80) {
            m->status = b;
            m->msg[0] = b;
            m->msg_len = 1;
            m->msg_want = midi_message_len(b);
            if (m->msg_want == 1) {
                cin = 0x5;
            }
        } else if (m->status) {
            if (m->msg_len == 0) {          /* running status */
                m->msg[0] = m->status;
                m->msg_len = 1;
            }
            m->msg[m->msg_len++] = b;
            if (m->msg_len == m->msg_want) {
                cin = m->status < 0xf0 ? m->status >> 4 : m->msg_want;
            }
        }
        if (cin) {
            pkt[n++] = cin;
            memcpy(pkt + n, m->msg, 3);
            memset(pkt + n + m->msg_len, 0, 3 - m->msg_len);
            n += 3;
            m->msg_len = 0;
            if (m->status >= 0xf0 && m->status != 0xf0) {
                m->status = 0;              /* no running status for these */
            }
        }
    }
    if (n) {
        imxrt_usb_packet_out(m->usb, m->out.addr & 0xf, pkt, n);
    }
}

static void midi_work(IMXRTUSBState *s, IMXRTUSBMidi *m)
{
    uint8_t buf[IMXRT_USB_MAX_PKT];
    int n;

    while (m->in.addr &&
           (n = imxrt_usb_packet_in(s, m->in.addr & 0xf, buf,
                                    sizeof(buf))) >= 0) {
        for (int i = 0; i + 4 <= n; i += 4) {
            int len = midi_cin_len[buf[i] & 0xf];

            if (len) {
                qemu_chr_fe_write_all(&m->chr, buf + i + 1, len);
            }
        }
    }
    qemu_chr_fe_accept_input(&m->chr);
}

/* ---- audio streaming -------------------------------------------------- */

static void audio_flush(IMXRTUSBAudio *a)
{
    while (a->voice && a->ring_len) {
        uint32_t chunk = MIN(a->ring_len, sizeof(a->ring) - a->ring_rd);
        size_t done = audio_be_write(a->be, a->voice, a->ring + a->ring_rd,
                                     chunk);

        a->ring_rd = (a->ring_rd + done) % sizeof(a->ring);
        a->ring_len -= done;
        if (done < chunk) {
            break;
        }
    }
}

static void audio_out_callback(void *opaque, int avail)
{
    audio_flush(opaque);
}

static void audio_push(IMXRTUSBAudio *a, const uint8_t *buf, uint32_t len)
{
    a->packets++;
    a->bytes += len;
#ifdef __EMSCRIPTEN__
    web_ring[2].rate = a->as.freq;
    web_ring[2].channels = a->as.nchannels;
    web_put(&web_ring[2], buf, len);
#endif
    if (!a->voice) {
        return;
    }
    if (len > sizeof(a->ring) - a->ring_len) {
        /* The host is not keeping up: drop what is queued, stay current. */
        a->dropped += a->ring_len;
        a->ring_len = 0;
    }
    for (uint32_t i = 0; i < len; i++) {
        a->ring[(a->ring_rd + a->ring_len + i) % sizeof(a->ring)] = buf[i];
    }
    a->ring_len += len;
    audio_flush(a);
}

/* One isochronous IN token per service interval */
static void audio_tick(void *opaque)
{
    IMXRTUSBState *s = opaque;
    IMXRTUSBAudio *a = &s->host.audio;
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    int64_t period = MICROFRAME_NS << (a->interval - 1);
    uint8_t buf[IMXRT_USB_MAX_PKT * 3];
    int n;

    if (!a->streaming) {
        return;
    }
    n = imxrt_usb_packet_in(s, a->in.addr & 0xf, buf, sizeof(buf));
    if (n > 0) {
        audio_push(a, buf, n);
    } else {
        a->missed++;
    }
    if (++a->ticks % (NANOSECONDS_PER_SECOND / period) == 0) {
        host_log(s, "audio: %" PRIu64 " packets, %" PRIu64 " bytes, %"
                 PRIu64 " intervals without data, %" PRIu64
                 " bytes dropped\n", a->packets, a->bytes, a->missed,
                 a->dropped);
    }
    a->next_ns += period;
    if (a->next_ns < now - 20 * period) {
        /* fell far behind: resynchronise, on the microframe grid */
        a->next_ns = (now / MICROFRAME_NS + 1) * MICROFRAME_NS;
    }
    timer_mod(a->timer, a->next_ns);
}

static void audio_start(IMXRTUSBState *s)
{
    IMXRTUSBAudio *a = &s->host.audio;

    if (!a->in.addr) {
        return;
    }
    if (a->be) {
        a->voice = audio_be_open_out(a->be, a->voice, "imxrt-usb", a,
                                     audio_out_callback, &a->as);
        audio_be_set_active_out(a->be, a->voice, true);
    }
    a->ring_rd = a->ring_len = 0;
    a->streaming = true;
    /* Tokens go out at microframe boundaries, as start-of-frames do. */
    a->next_ns = (qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) / MICROFRAME_NS + 1) *
                 MICROFRAME_NS;
    timer_mod(a->timer, a->next_ns);
}

static void audio_stop(IMXRTUSBState *s)
{
    IMXRTUSBAudio *a = &s->host.audio;

    a->streaming = false;
    if (a->timer) {
        timer_del(a->timer);
    }
    if (a->be && a->voice) {
        audio_be_set_active_out(a->be, a->voice, false);
    }
}

/* ---- enumeration ------------------------------------------------------ */

static IMXRTUSBRequest *host_queue_request(IMXRTUSBState *s, uint8_t type,
                                           uint8_t request, uint16_t value,
                                           uint16_t index, uint16_t length,
                                           const uint8_t *data)
{
    IMXRTUSBHost *h = &s->host;
    IMXRTUSBRequest *r;

    if (h->num_reqs >= ARRAY_SIZE(h->reqs)) {
        return NULL;
    }
    r = &h->reqs[h->num_reqs++];
    r->echo = false;
    r->type = type;
    r->request = request;
    r->value = value;
    r->index = index;
    r->length = MIN(length, sizeof(r->data));
    if (data) {
        memcpy(r->data, data, r->length);
    }
    return r;
}

static void host_parse_config(IMXRTUSBState *s)
{
    IMXRTUSBHost *h = &s->host;
    IMXRTUSBAudio *a = &h->audio;
    IMXRTUSBSerial *ser = NULL;
    static const uint8_t line_coding[7] = {
        0x00, 0xc2, 0x01, 0x00,     /* 115200 baud */
        0, 0, 8,                    /* 1 stop bit, no parity, 8 data bits */
    };
    int comm_iface = -1;
    uint8_t iface = 0, alt = 0, class = 0, subclass = 0;
    bool uac2 = false;
    struct audsettings as = { .freq = 44100, .nchannels = 2,
                              .fmt = AUDIO_FORMAT_S16 };

    h->num_serial = 0;
    h->num_reqs = 0;
    h->midi.in.addr = h->midi.out.addr = 0;
    a->in.addr = 0;

    for (uint32_t i = 0; i + 2 <= h->cfg_len && h->cfg_desc[i] >= 2;
         i += h->cfg_desc[i]) {
        const uint8_t *d = &h->cfg_desc[i];

        if (i + d[0] > h->cfg_len) {
            break;
        }
        if (h->debug) {
            g_autoptr(GString) hex = g_string_new(NULL);

            for (int j = 0; j < d[0]; j++) {
                g_string_append_printf(hex, " %02x", d[j]);
            }
            host_log(s, "descriptor:%s\n", hex->str);
        }
        if (d[1] == USB_DT_INTERFACE && d[0] >= 9) {
            iface = d[2];
            alt = d[3];
            class = d[5];
            subclass = d[6];
            ser = NULL;
            host_log(s, "interface %d alt %d class %02x/%02x\n", iface, alt,
                     class, subclass);
            if (class == USB_CLASS_COMM) {
                comm_iface = iface;
            } else if (class == USB_CLASS_CDC_DATA &&
                       h->num_serial < IMXRT_USB_SERIALS) {
                ser = &h->serial[h->num_serial++];
                ser->comm_iface = comm_iface < 0 ? iface : comm_iface;
                ser->in.addr = ser->out.addr = 0;
                host_queue_request(s, 0x21, 0x20, 0, ser->comm_iface,
                                   sizeof(line_coding), line_coding);
                /* DTR and RTS asserted: a terminal has the port open */
                host_queue_request(s, 0x21, 0x22, 3, ser->comm_iface, 0,
                                   NULL);
            }
        } else if (d[1] == USB_DT_CS_INTERFACE && d[0] >= 5 &&
                   class == USB_CLASS_AUDIO && subclass == 1 &&
                   d[2] == USB_AC_HEADER) {
            uac2 = lduw_le_p(d + 3) >= 0x200;
        } else if (d[1] == USB_DT_CS_INTERFACE && d[0] >= 8 && uac2 &&
                   class == USB_CLASS_AUDIO && subclass == 1 &&
                   d[2] == USB_AC_CLOCK_SOURCE) {
            IMXRTUSBRequest *r;

            /*
             * Audio class 2.0: a host selects the sample rate before it
             * streams. Read the clock's current rate and set it again.
             */
            host_queue_request(s, 0xa1, UAC2_CUR, UAC2_SAM_FREQ,
                               d[3] << 8 | iface, 4, NULL);
            r = host_queue_request(s, 0x21, UAC2_CUR, UAC2_SAM_FREQ,
                                   d[3] << 8 | iface, 4, NULL);
            if (r) {
                r->echo = true;
            }
        } else if (d[1] == USB_DT_CS_INTERFACE && d[0] >= 11 && uac2 &&
                   class == USB_CLASS_AUDIO &&
                   subclass == USB_AUDIO_STREAMING &&
                   d[2] == USB_AS_GENERAL) {
            as.nchannels = d[10];
        } else if (d[1] == USB_DT_CS_INTERFACE && d[0] >= 6 && uac2 &&
                   class == USB_CLASS_AUDIO &&
                   subclass == USB_AUDIO_STREAMING &&
                   d[2] == USB_AS_FORMAT_TYPE) {
            as.fmt = d[4] == 2 ? AUDIO_FORMAT_S16 : AUDIO_FORMAT_S32;
            host_log(s, "  format: %d channels, %d bytes/sample\n",
                     as.nchannels, d[4]);
        } else if (d[1] == USB_DT_CS_INTERFACE && d[0] >= 11 && !uac2 &&
                   class == USB_CLASS_AUDIO &&
                   subclass == USB_AUDIO_STREAMING &&
                   d[2] == USB_AS_FORMAT_TYPE) {
            as.nchannels = d[4];
            as.fmt = d[5] == 2 ? AUDIO_FORMAT_S16 : AUDIO_FORMAT_S32;
            as.freq = d[8] | (d[9] << 8) | (d[10] << 16);
            host_log(s, "  format: %d channels, %d bytes/sample, %d Hz\n",
                     d[4], d[5], as.freq);
        } else if (d[1] == USB_DT_ENDPOINT && d[0] >= 7) {
            IMXRTUSBEndpoint ep = {
                .addr = d[2],
                .max_packet = lduw_le_p(d + 4) & 0x7ff,
            };
            bool in = ep.addr & 0x80;
            int type = d[3] & 3;

            host_log(s, "  endpoint %02x attr %02x max packet %d "
                     "interval %d\n", d[2], d[3], ep.max_packet, d[6]);
            if (ser && type == 2) {
                *(in ? &ser->in : &ser->out) = ep;
            } else if (class == USB_CLASS_AUDIO &&
                       subclass == USB_MIDI_STREAMING && type == 2) {
                *(in ? &h->midi.in : &h->midi.out) = ep;
            } else if (class == USB_CLASS_AUDIO &&
                       subclass == USB_AUDIO_STREAMING && type == 1 && in &&
                       (d[3] & 0x30) == 0 && !a->in.addr &&
                       as.fmt == AUDIO_FORMAT_S16) {
                /* An isochronous data endpoint carrying audio to the host */
                a->in = ep;
                a->iface = iface;
                a->alt = alt;
                a->interval = CLAMP(d[6], 1, 4);
                a->as = as;
                host_queue_request(s, 0x01, 11, alt, iface, 0, NULL);
            }
        }
    }
}

static void host_enum_next(IMXRTUSBState *s, bool ok)
{
    IMXRTUSBHost *h = &s->host;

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
        if (h->enum_sub > 0 && (h->reqs[h->enum_sub - 1].type & 0x80)) {
            IMXRTUSBRequest *prev = &h->reqs[h->enum_sub - 1];

            memcpy(h->reply, h->ctrl_buf, sizeof(h->reply));
            if (ok && prev->request == UAC2_CUR &&
                prev->value == UAC2_SAM_FREQ && ldl_le_p(h->reply)) {
                h->audio.as.freq = ldl_le_p(h->reply);
                host_log(s, "audio clock: %d Hz\n", h->audio.as.freq);
            }
        }
        if (!ok && h->enum_sub < h->num_reqs && h->reqs[h->enum_sub].echo) {
            h->enum_sub++;              /* nothing to send back */
        }
        if (h->enum_sub < h->num_reqs) {
            IMXRTUSBRequest *r = &h->reqs[h->enum_sub++];

            host_control(s, r->type, r->request, r->value, r->index,
                         r->length, r->echo ? h->reply : r->data);
            return;
        }
        h->enum_step = ENUM_DONE;
        h->configured = true;
        host_log(s, "configured: %d serial port(s)%s%s\n", h->num_serial,
                 h->midi.in.addr ? ", MIDI" : "",
                 h->audio.in.addr ? ", audio" : "");
        audio_start(s);
        host_schedule(s);
        return;
    }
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
        midi_work(s, &h->midi);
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
    audio_stop(s);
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
    s->host.midi.usb = s;
}

void imxrt_usb_host_realize(IMXRTUSBState *s)
{
    IMXRTUSBHost *h = &s->host;

    h->attach_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, host_attach, s);
    h->work_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, host_work, s);
    h->audio.timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, audio_tick, s);
#ifdef __EMSCRIPTEN__
    h->web_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, web_serial_poll, s);
    timer_mod(h->web_timer, 0);
#endif
    qemu_chr_fe_set_handlers(&h->midi.chr, midi_can_receive, midi_receive,
                             NULL, NULL, &h->midi, NULL, true);
    for (int i = 0; i < IMXRT_USB_SERIALS; i++) {
        qemu_chr_fe_set_handlers(&h->serial[i].chr, serial_can_receive,
                                 serial_receive, NULL, NULL, &h->serial[i],
                                 NULL, true);
    }
}
