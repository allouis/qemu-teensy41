/*
 * i.MX RT1062 LPUART
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * Transmission is instantaneous, so the transmit FIFO is always empty.
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "hw/core/qdev-properties-system.h"
#include "hw/arm/imxrt1062.h"

#define LPUART_VERID    0x00
#define LPUART_PARAM    0x04
#define LPUART_GLOBAL   0x08
#define LPUART_PINCFG   0x0c
#define LPUART_BAUD     0x10
#define LPUART_STAT     0x14
#define LPUART_CTRL     0x18
#define LPUART_DATA     0x1c
#define LPUART_MATCH    0x20
#define LPUART_MODIR    0x24
#define LPUART_FIFO     0x28
#define LPUART_WATER    0x2c

#define STAT_TDRE       (1u << 23)
#define STAT_TC         (1u << 22)
#define STAT_RDRF       (1u << 21)
#define STAT_IDLE       (1u << 20)
#define STAT_OR         (1u << 19)
#define STAT_W1C        0xc01fc000

#define CTRL_TIE        (1u << 23)
#define CTRL_TCIE       (1u << 22)
#define CTRL_RIE        (1u << 21)
#define CTRL_ILIE       (1u << 20)
#define CTRL_TE         (1u << 19)
#define CTRL_RE         (1u << 18)
#define CTRL_ORIE       (1u << 27)

#define DATA_RXEMPT     (1u << 12)
#define FIFO_TXEMPT     (1u << 23)
#define FIFO_RXEMPT     (1u << 22)
#define FIFO_RXFE       (1u << 3)

static unsigned lpuart_rx_depth(IMXRTLPUARTState *s)
{
    return (s->fifo & FIFO_RXFE) ? IMXRT_LPUART_FIFO : 1;
}

static uint32_t lpuart_stat(IMXRTLPUARTState *s)
{
    uint32_t stat = s->stat | STAT_TDRE | STAT_TC;
    unsigned water = (s->fifo & FIFO_RXFE) ? extract32(s->water, 16, 2) : 0;

    if (s->rx_count > water) {
        stat |= STAT_RDRF;
    }
    return stat;
}

static void lpuart_update_irq(IMXRTLPUARTState *s)
{
    uint32_t stat = lpuart_stat(s);
    bool level = false;

    if (s->ctrl & CTRL_TE) {
        level |= (s->ctrl & CTRL_TIE) || (s->ctrl & CTRL_TCIE);
    }
    level |= (s->ctrl & CTRL_RIE) && (stat & STAT_RDRF);
    level |= (s->ctrl & CTRL_ILIE) && (stat & STAT_IDLE);
    level |= (s->ctrl & CTRL_ORIE) && (stat & STAT_OR);
    qemu_set_irq(s->irq, level);
}

static int lpuart_can_receive(void *opaque)
{
    IMXRTLPUARTState *s = opaque;

    if (!(s->ctrl & CTRL_RE)) {
        return 0;
    }
    return lpuart_rx_depth(s) - s->rx_count;
}

static void lpuart_receive(void *opaque, const uint8_t *buf, int size)
{
    IMXRTLPUARTState *s = opaque;

    for (int i = 0; i < size && s->rx_count < lpuart_rx_depth(s); i++) {
        s->rx[s->rx_count++] = buf[i];
    }
    /* The line goes idle after each burst from the host. */
    s->stat |= STAT_IDLE;
    lpuart_update_irq(s);
}

static uint64_t lpuart_read(void *opaque, hwaddr addr, unsigned size)
{
    IMXRTLPUARTState *s = opaque;
    uint32_t val;

    switch (addr) {
    case LPUART_VERID:
        return 0x04010003;
    case LPUART_PARAM:
        return 0x00000202;      /* 4-entry transmit and receive FIFOs */
    case LPUART_GLOBAL:
        return s->global;
    case LPUART_PINCFG:
        return s->pincfg;
    case LPUART_BAUD:
        return s->baud;
    case LPUART_STAT:
        return lpuart_stat(s);
    case LPUART_CTRL:
        return s->ctrl;
    case LPUART_DATA:
        if (!s->rx_count) {
            return DATA_RXEMPT;
        }
        val = s->rx[0];
        s->rx_count--;
        memmove(s->rx, s->rx + 1, s->rx_count);
        if (!s->rx_count) {
            val |= DATA_RXEMPT;
        }
        lpuart_update_irq(s);
        qemu_chr_fe_accept_input(&s->chr);
        return val;
    case LPUART_MATCH:
        return s->match;
    case LPUART_MODIR:
        return s->modir;
    case LPUART_FIFO:
        return (s->fifo & 0x0000ff88) | 0x00000022 | FIFO_TXEMPT |
               (s->rx_count ? 0 : FIFO_RXEMPT);
    case LPUART_WATER:
        return (s->water & 0x00030003) | (s->rx_count << 24);
    }
    qemu_log_mask(LOG_GUEST_ERROR, "imxrt-lpuart: bad read offset 0x%"
                  HWADDR_PRIx "\n", addr);
    return 0;
}

static void lpuart_write(void *opaque, hwaddr addr, uint64_t val,
                         unsigned size)
{
    IMXRTLPUARTState *s = opaque;
    uint8_t ch;

    switch (addr) {
    case LPUART_GLOBAL:
        s->global = val & 2;
        if (val & 2) {              /* software reset */
            s->ctrl = s->stat = s->fifo = s->water = 0;
            s->rx_count = 0;
        }
        break;
    case LPUART_PINCFG:
        s->pincfg = val;
        break;
    case LPUART_BAUD:
        s->baud = val;
        break;
    case LPUART_STAT:
        s->stat &= ~(val & STAT_W1C);
        s->stat = (s->stat & STAT_W1C) | (val & ~STAT_W1C & 0x3e000000);
        break;
    case LPUART_CTRL:
        s->ctrl = val;
        qemu_chr_fe_accept_input(&s->chr);
        break;
    case LPUART_DATA:
        if (s->ctrl & CTRL_TE) {
            ch = val;
            qemu_chr_fe_write_all(&s->chr, &ch, 1);
        }
        break;
    case LPUART_MATCH:
        s->match = val;
        break;
    case LPUART_MODIR:
        s->modir = val;
        break;
    case LPUART_FIFO:
        s->fifo = val & 0x0000ff88;
        if (val & (1 << 14)) {      /* RXFLUSH */
            s->rx_count = 0;
        }
        break;
    case LPUART_WATER:
        s->water = val & 0x00030003;
        break;
    default:
        qemu_log_mask(LOG_GUEST_ERROR, "imxrt-lpuart: bad write offset 0x%"
                      HWADDR_PRIx "\n", addr);
        return;
    }
    lpuart_update_irq(s);
}

static const MemoryRegionOps lpuart_ops = {
    .read = lpuart_read,
    .write = lpuart_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl = { .min_access_size = 4, .max_access_size = 4 },
};

static void imxrt_lpuart_reset(DeviceState *dev)
{
    IMXRTLPUARTState *s = IMXRT_LPUART(dev);

    s->global = s->pincfg = s->stat = s->ctrl = s->match = s->modir = 0;
    s->fifo = s->water = 0;
    s->baud = 0x0f000004;
    s->rx_count = 0;
}

static void imxrt_lpuart_realize(DeviceState *dev, Error **errp)
{
    IMXRTLPUARTState *s = IMXRT_LPUART(dev);

    qemu_chr_fe_set_handlers(&s->chr, lpuart_can_receive, lpuart_receive,
                             NULL, NULL, s, NULL, true);
}

static void imxrt_lpuart_init(Object *obj)
{
    IMXRTLPUARTState *s = IMXRT_LPUART(obj);
    SysBusDevice *sbd = SYS_BUS_DEVICE(obj);

    memory_region_init_io(&s->mr, obj, &lpuart_ops, s, "imxrt-lpuart",
                          0x4000);
    sysbus_init_mmio(sbd, &s->mr);
    sysbus_init_irq(sbd, &s->irq);
}

static const Property imxrt_lpuart_properties[] = {
    DEFINE_PROP_CHR("chardev", IMXRTLPUARTState, chr),
};

static void imxrt_lpuart_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    device_class_set_legacy_reset(dc, imxrt_lpuart_reset);
    device_class_set_props(dc, imxrt_lpuart_properties);
    dc->realize = imxrt_lpuart_realize;
}

static const TypeInfo imxrt_lpuart_info = {
    .name          = TYPE_IMXRT_LPUART,
    .parent        = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(IMXRTLPUARTState),
    .instance_init = imxrt_lpuart_init,
    .class_init    = imxrt_lpuart_class_init,
};

static void imxrt_lpuart_register_types(void)
{
    type_register_static(&imxrt_lpuart_info);
}

type_init(imxrt_lpuart_register_types)
