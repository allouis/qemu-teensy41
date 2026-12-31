/*
 * i.MX RT1062 SAI (I2S) audio interface
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * Models the frame clock: while the transmitter or receiver is enabled
 * with DMA requests on, one request per word is issued at the configured
 * sample rate. Transmitted stereo frames are played through the audio
 * backend when one is attached; the receiver reads silence. The FIFO
 * interrupt path is not implemented.
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qemu/timer.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "hw/arm/imxrt1062.h"

#define R_TCSR      0x08
#define R_TCR2      0x10
#define R_TCR4      0x18
#define R_TCR5      0x1c
#define R_TDR0      0x20
#define R_TFR0      0x40
#define R_RCSR      0x88
#define R_RDR0      0xa0
#define R_RFR0      0xc0

#define CSR_ENABLE  (1u << 31)
#define CSR_SR      (1u << 24)
#define CSR_FWF     (1u << 17)
#define CSR_FRF     (1u << 16)
#define CSR_FRDE    (1u << 0)
#define CSR_W1C     0x001c0000

/* Frames clocked per timer tick */
#define FRAMES_PER_TICK 8

static uint32_t sai_words_per_frame(IMXRTSAIState *s)
{
    return extract32(s->regs[R_TCR4 / 4], 16, 5) + 1;
}

static uint32_t sai_sample_rate(IMXRTSAIState *s)
{
    uint32_t mclk = s->ccm ? imxrt_ccm_get_hz(s->ccm, s->clk) : 0;
    uint32_t div = (extract32(s->regs[R_TCR2 / 4], 0, 8) + 1) * 2;
    uint32_t bits = sai_words_per_frame(s) *
                    (extract32(s->regs[R_TCR5 / 4], 16, 5) + 1);
    uint32_t rate = mclk / div / bits;

    /* Externally clocked or not understood: assume CD-quality timing. */
    return (rate >= 4000 && rate <= 400000) ? rate : 44100;
}

static bool sai_running(IMXRTSAIState *s, hwaddr csr)
{
    return (s->regs[csr / 4] & (CSR_ENABLE | CSR_FRDE)) ==
           (CSR_ENABLE | CSR_FRDE);
}

static void sai_flush(IMXRTSAIState *s)
{
    while (s->voice && s->out_len) {
        uint32_t chunk = MIN(s->out_len, sizeof(s->out) - s->out_rd);
        size_t done = audio_be_write(s->audio_be, s->voice,
                                     s->out + s->out_rd, chunk);

        s->out_rd = (s->out_rd + done) % sizeof(s->out);
        s->out_len -= done;
        if (done < chunk) {
            break;
        }
    }
}

static void sai_out_callback(void *opaque, int avail)
{
    sai_flush(opaque);
}

static void sai_tick(void *opaque)
{
    IMXRTSAIState *s = opaque;
    uint32_t words = sai_words_per_frame(s) * FRAMES_PER_TICK;
    bool tx = sai_running(s, R_TCSR), rx = sai_running(s, R_RCSR);
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);

    if (!tx && !rx) {
        s->ticking = false;
        return;
    }
    if (tx && s->dma) {
        imxrt_dma_request(s->dma, s->tx_source, words);
    }
    if (rx && s->dma) {
        imxrt_dma_request(s->dma, s->rx_source, words);
    }
    s->frames += FRAMES_PER_TICK;
    if (s->frames >= s->rate) {
        s->frames -= s->rate;
        s->epoch_ns += NANOSECONDS_PER_SECOND;
    }
    if (now - s->epoch_ns > 2 * NANOSECONDS_PER_SECOND) {
        s->epoch_ns = now;          /* fell far behind: resynchronise */
        s->frames = 0;
    }
    timer_mod(s->timer, s->epoch_ns +
              muldiv64(s->frames, NANOSECONDS_PER_SECOND, s->rate));
}

static void sai_start(IMXRTSAIState *s)
{
    if (s->ticking) {
        return;
    }
    s->ticking = true;
    s->rate = sai_sample_rate(s);
    s->frames = 0;
    s->word = 0;
    s->epoch_ns = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    if (s->audio_be && sai_words_per_frame(s) == 2) {
        struct audsettings as = {
            .freq = s->rate,
            .nchannels = 2,
            .fmt = AUDIO_FORMAT_S16,
        };

        s->voice = audio_be_open_out(s->audio_be, s->voice, "imxrt-sai", s,
                                     sai_out_callback, &as);
        audio_be_set_active_out(s->audio_be, s->voice, true);
    }
    timer_mod(s->timer, s->epoch_ns);
}

/* A sample written to the transmit FIFO, as the top 16 bits of the word */
static void sai_transmit(IMXRTSAIState *s, int16_t sample)
{
    uint32_t pos;

    if (!s->voice) {
        return;
    }
    if (s->out_len + 2 > sizeof(s->out)) {
        s->out_len = 0;             /* host not keeping up */
        s->out_rd = 0;
    }
    pos = (s->out_rd + s->out_len) % sizeof(s->out);
    s->out[pos] = sample;
    s->out[(pos + 1) % sizeof(s->out)] = sample >> 8;
    s->out_len += 2;
    if (++s->word % (2 * FRAMES_PER_TICK) == 0) {
        sai_flush(s);
    }
}

static uint64_t sai_read(void *opaque, hwaddr addr, unsigned size)
{
    IMXRTSAIState *s = opaque;
    uint32_t val = s->regs[(addr & ~3) / 4];

    switch (addr & ~3) {
    case R_TCSR:
        if (val & CSR_ENABLE) {
            val |= CSR_FRF | CSR_FWF;       /* FIFO always has room */
        }
        break;
    case R_RCSR:
    case R_RDR0 ... R_RDR0 + 0xc:
    case R_TFR0 ... R_TFR0 + 0xc:
    case R_RFR0 ... R_RFR0 + 0xc:
        if ((addr & ~3) != R_RCSR) {
            val = 0;
        }
        break;
    }
    return extract32(val, (addr & 3) * 8, size * 8);
}

static void sai_write(void *opaque, hwaddr addr, uint64_t val, unsigned size)
{
    IMXRTSAIState *s = opaque;
    hwaddr reg = addr & ~3;
    uint32_t old = s->regs[reg / 4];
    uint32_t new = deposit32(old, (addr & 3) * 8, size * 8, val);

    switch (reg) {
    case R_TCSR:
    case R_RCSR:
        s->regs[reg / 4] = new & ~(CSR_W1C | 0x02000000);
        if (sai_running(s, reg)) {
            sai_start(s);
        }
        break;
    case R_TDR0:
        if (size == 4) {
            int width = extract32(s->regs[R_TCR5 / 4], 16, 5) + 1;

            sai_transmit(s, width > 16 ? new >> (width - 16) : new);
        } else if (size == 2) {
            /* 16-bit samples written to the upper or lower half-word */
            sai_transmit(s, val);
        }
        break;
    case R_TDR0 + 4 ... R_TDR0 + 0xc:
    case R_TFR0 ... R_TFR0 + 0xc:
    case R_RDR0 ... R_RDR0 + 0xc:
    case R_RFR0 ... R_RFR0 + 0xc:
        break;
    default:
        s->regs[reg / 4] = new;
        break;
    }
}

static const MemoryRegionOps sai_ops = {
    .read = sai_read,
    .write = sai_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    /* LDRD/STRD arrive as one 8-byte access; let the core split them. */
    .valid = { .min_access_size = 1, .max_access_size = 8 },
    .impl = { .min_access_size = 1, .max_access_size = 4 },
};

static void imxrt_sai_reset(DeviceState *dev)
{
    IMXRTSAIState *s = IMXRT_SAI(dev);

    memset(s->regs, 0, sizeof(s->regs));
    s->ticking = false;
    s->out_rd = s->out_len = 0;
    timer_del(s->timer);
}

static void imxrt_sai_realize(DeviceState *dev, Error **errp)
{
    IMXRTSAIState *s = IMXRT_SAI(dev);

    s->timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, sai_tick, s);
}

static void imxrt_sai_init(Object *obj)
{
    IMXRTSAIState *s = IMXRT_SAI(obj);

    memory_region_init_io(&s->mr, obj, &sai_ops, s, "imxrt-sai", 0x100);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->mr);
    sysbus_init_irq(SYS_BUS_DEVICE(obj), &s->irq);
}

static const Property imxrt_sai_properties[] = {
    DEFINE_AUDIO_PROPERTIES(IMXRTSAIState, audio_be),
};

static void imxrt_sai_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    device_class_set_legacy_reset(dc, imxrt_sai_reset);
    device_class_set_props(dc, imxrt_sai_properties);
    dc->realize = imxrt_sai_realize;
}

static const TypeInfo imxrt_sai_info = {
    .name          = TYPE_IMXRT_SAI,
    .parent        = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(IMXRTSAIState),
    .instance_init = imxrt_sai_init,
    .class_init    = imxrt_sai_class_init,
};

static void imxrt_sai_register_types(void)
{
    type_register_static(&imxrt_sai_info);
}

type_init(imxrt_sai_register_types)
