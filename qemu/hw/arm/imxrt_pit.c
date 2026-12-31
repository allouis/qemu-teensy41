/*
 * i.MX RT1062 Periodic Interrupt Timer
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * Four 32-bit down counters clocked from PERCLK. Chained mode is not
 * implemented.
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "hw/core/irq.h"
#include "hw/arm/imxrt1062.h"

#define PIT_MCR         0x000
#define PIT_CH_BASE     0x100
#define PIT_LDVAL       0x0
#define PIT_CVAL        0x4
#define PIT_TCTRL       0x8
#define PIT_TFLG        0xc

#define MCR_MDIS        (1 << 1)
#define TCTRL_TEN       (1 << 0)
#define TCTRL_TIE       (1 << 1)
#define TCTRL_CHN       (1 << 2)

static void pit_update_irq(IMXRTPITState *s)
{
    bool level = false;

    for (int i = 0; i < 4; i++) {
        level |= (s->ch[i].tctrl & TCTRL_TIE) && s->ch[i].tflg;
    }
    qemu_set_irq(s->irq, level);
}

static void pit_channel_hit(void *opaque)
{
    IMXRTPITChannel *ch = opaque;

    ch->tflg = 1;
    pit_update_irq(ch->pit);
}

static void pit_channel_update(IMXRTPITChannel *ch)
{
    IMXRTPITState *s = ch->pit;
    bool run = !(s->mcr & MCR_MDIS) && (ch->tctrl & TCTRL_TEN);

    ptimer_transaction_begin(ch->timer);
    ptimer_set_freq(ch->timer, imxrt_ccm_get_hz(s->ccm, IMXRT_CLK_PERCLK));
    /* A new LDVAL takes effect at the next reload, not immediately. */
    ptimer_set_limit(ch->timer, (uint64_t)ch->ldval + 1, 0);
    if (run) {
        ptimer_run(ch->timer, 0);
    } else {
        ptimer_stop(ch->timer);
        ptimer_set_count(ch->timer, (uint64_t)ch->ldval + 1);
    }
    ptimer_transaction_commit(ch->timer);
}

static uint64_t pit_read(void *opaque, hwaddr addr, unsigned size)
{
    IMXRTPITState *s = opaque;
    IMXRTPITChannel *ch;

    if (addr == PIT_MCR) {
        return s->mcr;
    }
    if (addr >= PIT_CH_BASE && addr < PIT_CH_BASE + 0x40) {
        ch = &s->ch[(addr - PIT_CH_BASE) / 0x10];
        switch (addr & 0xf) {
        case PIT_LDVAL:
            return ch->ldval;
        case PIT_CVAL:
            return ptimer_get_count(ch->timer) - 1;
        case PIT_TCTRL:
            return ch->tctrl;
        case PIT_TFLG:
            return ch->tflg;
        }
    }
    return 0;
}

static void pit_write(void *opaque, hwaddr addr, uint64_t val, unsigned size)
{
    IMXRTPITState *s = opaque;
    IMXRTPITChannel *ch;

    if (addr == PIT_MCR) {
        s->mcr = val & 3;
        for (int i = 0; i < 4; i++) {
            pit_channel_update(&s->ch[i]);
        }
        return;
    }
    if (addr < PIT_CH_BASE || addr >= PIT_CH_BASE + 0x40) {
        return;
    }
    ch = &s->ch[(addr - PIT_CH_BASE) / 0x10];
    switch (addr & 0xf) {
    case PIT_LDVAL:
        ch->ldval = val;
        pit_channel_update(ch);
        break;
    case PIT_TCTRL:
        if (val & TCTRL_CHN) {
            qemu_log_mask(LOG_UNIMP, "imxrt-pit: chained mode\n");
        }
        ch->tctrl = val & 7;
        pit_channel_update(ch);
        break;
    case PIT_TFLG:
        ch->tflg &= ~val;
        break;
    }
    pit_update_irq(s);
}

static const MemoryRegionOps pit_ops = {
    .read = pit_read,
    .write = pit_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl = { .min_access_size = 4, .max_access_size = 4 },
};

static void imxrt_pit_reset(DeviceState *dev)
{
    IMXRTPITState *s = IMXRT_PIT(dev);

    s->mcr = MCR_MDIS;
    for (int i = 0; i < 4; i++) {
        s->ch[i].ldval = s->ch[i].tctrl = s->ch[i].tflg = 0;
        pit_channel_update(&s->ch[i]);
    }
}

static void imxrt_pit_realize(DeviceState *dev, Error **errp)
{
    IMXRTPITState *s = IMXRT_PIT(dev);

    for (int i = 0; i < 4; i++) {
        s->ch[i].pit = s;
        s->ch[i].timer = ptimer_init(pit_channel_hit, &s->ch[i],
                                     PTIMER_POLICY_LEGACY);
    }
}

static void imxrt_pit_init(Object *obj)
{
    IMXRTPITState *s = IMXRT_PIT(obj);
    SysBusDevice *sbd = SYS_BUS_DEVICE(obj);

    memory_region_init_io(&s->mr, obj, &pit_ops, s, "imxrt-pit", 0x4000);
    sysbus_init_mmio(sbd, &s->mr);
    sysbus_init_irq(sbd, &s->irq);
}

static void imxrt_pit_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    device_class_set_legacy_reset(dc, imxrt_pit_reset);
    dc->realize = imxrt_pit_realize;
}

static const TypeInfo imxrt_pit_info = {
    .name          = TYPE_IMXRT_PIT,
    .parent        = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(IMXRTPITState),
    .instance_init = imxrt_pit_init,
    .class_init    = imxrt_pit_class_init,
};

static void imxrt_pit_register_types(void)
{
    type_register_static(&imxrt_pit_info);
}

type_init(imxrt_pit_register_types)
