/*
 * i.MX RT1062 OCOTP fuses, SNVS real-time clock and ADC
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qemu/timer.h"
#include "system/system.h"
#include "hw/core/qdev-properties.h"
#include "hw/arm/imxrt1062.h"

/* ---- OCOTP ---------------------------------------------------------- */

#define OCOTP_CTRL      0x000
#define OCOTP_VERSION   0x090
#define OCOTP_CFG0      0x410
#define OCOTP_CFG1      0x420
#define OCOTP_ANA1      0x4e0
#define OCOTP_MAC0      0x620
#define OCOTP_MAC1      0x630

static uint64_t ocotp_read(void *opaque, hwaddr addr, unsigned size)
{
    IMXRTOCOTPState *s = opaque;

    return s->regs[(addr & ~0xf) / 4];
}

static void ocotp_write(void *opaque, hwaddr addr, uint64_t val,
                        unsigned size)
{
    IMXRTOCOTPState *s = opaque;
    uint32_t *reg = &s->regs[(addr & ~0xf) / 4];

    if (addr >= 0x400) {
        return;                 /* fuse shadows are read-only here */
    }
    switch (addr & 0xc) {
    case 0x0:
        *reg = val;
        break;
    case 0x4:
        *reg |= val;
        break;
    case 0x8:
        *reg &= ~val;
        break;
    case 0xc:
        *reg ^= val;
        break;
    }
    /* Fuse operations complete at once and never fail. */
    s->regs[OCOTP_CTRL / 4] &= ~0x00000300;
}

static const MemoryRegionOps ocotp_ops = {
    .read = ocotp_read,
    .write = ocotp_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl = { .min_access_size = 4, .max_access_size = 4 },
};

static void imxrt_ocotp_reset(DeviceState *dev)
{
    IMXRTOCOTPState *s = IMXRT_OCOTP(dev);

    memset(s->regs, 0, sizeof(s->regs));
    s->regs[OCOTP_VERSION / 4] = 0x06000000;
    s->regs[OCOTP_CFG0 / 4] = 0x51454d55;
    s->regs[OCOTP_CFG1 / 4] = s->serial;
    /* Temperature calibration: 1500 counts at 25 C, 1200 counts at 85 C */
    s->regs[OCOTP_ANA1 / 4] = (1500u << 20) | (1200u << 8) | 85;
    /* PJRC's MAC prefix is 04:E9:E5; the low three bytes are the serial. */
    s->regs[OCOTP_MAC0 / 4] = 0xe5000000 | (s->serial & 0x00ffffff);
    s->regs[OCOTP_MAC1 / 4] = 0x000004e9;
}

static void imxrt_ocotp_init(Object *obj)
{
    IMXRTOCOTPState *s = IMXRT_OCOTP(obj);

    memory_region_init_io(&s->mr, obj, &ocotp_ops, s, "imxrt-ocotp",
                          sizeof(s->regs));
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->mr);
}

static const Property imxrt_ocotp_properties[] = {
    DEFINE_PROP_UINT32("serial", IMXRTOCOTPState, serial, 1234567),
};

static void imxrt_ocotp_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    device_class_set_legacy_reset(dc, imxrt_ocotp_reset);
    device_class_set_props(dc, imxrt_ocotp_properties);
}

/* ---- SNVS ----------------------------------------------------------- */

#define SNVS_HPRTCMR    0x24
#define SNVS_HPRTCLR    0x28
#define SNVS_LPSRTCMR   0x50
#define SNVS_LPSRTCLR   0x54

/* The counter is 47 bits wide and runs at 32768 Hz. */
static uint64_t snvs_srtc(IMXRTSNVSState *s)
{
    int64_t ticks = muldiv64(qemu_clock_get_ns(rtc_clock), 32768,
                             NANOSECONDS_PER_SECOND);

    return (ticks + s->srtc_offset) & MAKE_64BIT_MASK(0, 47);
}

static uint64_t snvs_read(void *opaque, hwaddr addr, unsigned size)
{
    IMXRTSNVSState *s = opaque;

    switch (addr) {
    case SNVS_HPRTCMR:
    case SNVS_LPSRTCMR:
        return snvs_srtc(s) >> 32;
    case SNVS_HPRTCLR:
    case SNVS_LPSRTCLR:
        return (uint32_t)snvs_srtc(s);
    }
    return s->regs[addr / 4];
}

static void snvs_write(void *opaque, hwaddr addr, uint64_t val, unsigned size)
{
    IMXRTSNVSState *s = opaque;
    uint64_t now = snvs_srtc(s);
    uint64_t want;

    switch (addr) {
    case SNVS_HPRTCMR:
    case SNVS_LPSRTCMR:
        want = deposit64(now, 32, 15, val);
        break;
    case SNVS_HPRTCLR:
    case SNVS_LPSRTCLR:
        want = deposit64(now, 0, 32, val);
        break;
    default:
        s->regs[addr / 4] = val;
        return;
    }
    s->srtc_offset += want - now;
}

static const MemoryRegionOps snvs_ops = {
    .read = snvs_read,
    .write = snvs_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl = { .min_access_size = 4, .max_access_size = 4 },
};

static void imxrt_snvs_reset(DeviceState *dev)
{
    IMXRTSNVSState *s = IMXRT_SNVS(dev);

    memset(s->regs, 0, sizeof(s->regs));
}

static void imxrt_snvs_init(Object *obj)
{
    IMXRTSNVSState *s = IMXRT_SNVS(obj);

    memory_region_init_io(&s->mr, obj, &snvs_ops, s, "imxrt-snvs",
                          sizeof(s->regs));
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->mr);
}

static void imxrt_snvs_class_init(ObjectClass *klass, const void *data)
{
    device_class_set_legacy_reset(DEVICE_CLASS(klass), imxrt_snvs_reset);
}

/* ---- ADC ------------------------------------------------------------ */

#define ADC_HC0         0x00
#define ADC_HS          0x20
#define ADC_R0          0x24
#define ADC_CFG         0x44
#define ADC_GC          0x48
#define ADC_GS          0x4c

static uint64_t adc_read(void *opaque, hwaddr addr, unsigned size)
{
    IMXRTADCState *s = opaque;
    static const uint16_t full_scale[4] = { 0xff, 0x3ff, 0xfff, 0xfff };

    switch (addr) {
    case ADC_HS:
        return s->coco;
    case ADC_R0:
        s->coco = false;
        return full_scale[extract32(s->regs[ADC_CFG / 4], 2, 2)] / 2;
    case ADC_GS:
        return 0;
    }
    return s->regs[addr / 4];
}

static void adc_write(void *opaque, hwaddr addr, uint64_t val, unsigned size)
{
    IMXRTADCState *s = opaque;

    switch (addr) {
    case ADC_HC0:
        s->coco = (val & 0x1f) != 0x1f;     /* 0x1f disables conversion */
        break;
    case ADC_GC:
        val &= ~0x80;                       /* calibration is instant */
        break;
    }
    s->regs[addr / 4] = val;
}

static const MemoryRegionOps adc_ops = {
    .read = adc_read,
    .write = adc_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl = { .min_access_size = 4, .max_access_size = 4 },
};

static void imxrt_adc_reset(DeviceState *dev)
{
    IMXRTADCState *s = IMXRT_ADC(dev);

    memset(s->regs, 0, sizeof(s->regs));
    s->regs[ADC_HC0 / 4] = 0x1f;
    s->regs[ADC_CFG / 4] = 0x200;
    s->coco = false;
}

static void imxrt_adc_init(Object *obj)
{
    IMXRTADCState *s = IMXRT_ADC(obj);

    memory_region_init_io(&s->mr, obj, &adc_ops, s, "imxrt-adc",
                          sizeof(s->regs));
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->mr);
}

static void imxrt_adc_class_init(ObjectClass *klass, const void *data)
{
    device_class_set_legacy_reset(DEVICE_CLASS(klass), imxrt_adc_reset);
}

static const TypeInfo imxrt_misc_types[] = {
    {
        .name          = TYPE_IMXRT_ADC,
        .parent        = TYPE_SYS_BUS_DEVICE,
        .instance_size = sizeof(IMXRTADCState),
        .instance_init = imxrt_adc_init,
        .class_init    = imxrt_adc_class_init,
    },
    {
        .name          = TYPE_IMXRT_OCOTP,
        .parent        = TYPE_SYS_BUS_DEVICE,
        .instance_size = sizeof(IMXRTOCOTPState),
        .instance_init = imxrt_ocotp_init,
        .class_init    = imxrt_ocotp_class_init,
    }, {
        .name          = TYPE_IMXRT_SNVS,
        .parent        = TYPE_SYS_BUS_DEVICE,
        .instance_size = sizeof(IMXRTSNVSState),
        .instance_init = imxrt_snvs_init,
        .class_init    = imxrt_snvs_class_init,
    },
};

DEFINE_TYPES(imxrt_misc_types)
