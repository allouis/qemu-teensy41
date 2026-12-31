/*
 * i.MX RT1062 clock controller (CCM), analog block and DCDC
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * Everything locks and settles instantly. Dividers and muxes are stored so
 * that the resulting core and peripheral clock rates can be derived.
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "hw/arm/imxrt1062.h"

/* CCM register offsets */
#define CCM_CCSR        0x0c
#define CCM_CACRR       0x10
#define CCM_CBCDR       0x14
#define CCM_CBCMR       0x18
#define CCM_CSCMR1      0x1c
#define CCM_CS1CDR      0x28
#define CCM_CDHIPR      0x48

/* CCM_ANALOG / PMU / XTALOSC / TEMPMON offsets */
#define AN_PLL_ARM      0x000
#define AN_PLL_USB1     0x010
#define AN_PLL_USB2     0x020
#define AN_PLL_SYS      0x030
#define AN_PLL_AUDIO    0x070
#define AN_PLL_AUDIO_NUM    0x080
#define AN_PLL_AUDIO_DENOM  0x090
#define AN_MISC2        0x170
#define AN_PLL_VIDEO    0x0a0
#define AN_PLL_ENET     0x0e0
#define AN_PFD_480      0x0f0
#define AN_PFD_528      0x100
#define AN_REG_1P1      0x110
#define AN_REG_3P0      0x120
#define AN_REG_2P5      0x130
#define AN_MISC0        0x150
#define AN_TEMPSENSE0   0x180
#define AN_DIGPROG      0x260
#define AN_LOWPWR_CTRL  0x270

#define OSC_HZ          24000000u

static uint32_t pfd_hz(uint64_t pll_hz, uint32_t pfd_reg, int n)
{
    uint32_t frac = extract32(pfd_reg, n * 8, 6);

    return frac ? pll_hz * 18 / frac : pll_hz;
}

static uint64_t audio_pll_hz(IMXRTCCMState *s)
{
    static const uint8_t post_div[4] = { 4, 2, 1, 1 };
    uint32_t pll = s->analog[AN_PLL_AUDIO / 4];
    uint32_t misc2 = s->analog[AN_MISC2 / 4];
    uint32_t denom = s->analog[AN_PLL_AUDIO_DENOM / 4];
    uint64_t hz = (uint64_t)OSC_HZ * extract32(pll, 0, 7);

    if (denom) {
        hz += (uint64_t)OSC_HZ * s->analog[AN_PLL_AUDIO_NUM / 4] / denom;
    }
    hz /= post_div[extract32(pll, 19, 2)];
    if (misc2 & (1 << 15)) {            /* AUDIO_DIV_LSB */
        hz /= (misc2 & (1 << 23)) ? 4 : 2;
    }
    return hz;
}

uint32_t imxrt_ccm_get_hz(IMXRTCCMState *s, IMXRTClock clk)
{
    uint32_t ccsr = s->ccm[CCM_CCSR / 4];
    uint32_t cbcdr = s->ccm[CCM_CBCDR / 4];
    uint32_t cbcmr = s->ccm[CCM_CBCMR / 4];
    uint32_t cscmr1 = s->ccm[CCM_CSCMR1 / 4];
    uint32_t pfd528 = s->analog[AN_PFD_528 / 4];
    uint32_t pll1, periph, ahb, ipg;

    pll1 = (OSC_HZ / 2) * extract32(s->analog[AN_PLL_ARM / 4], 0, 7);
    if (ccsr & (1 << 2)) {              /* PLL1_SW_CLK_SEL: step clock */
        pll1 = OSC_HZ;
    }
    if (cbcdr & (1 << 25)) {            /* PERIPH_CLK_SEL: periph_clk2 */
        switch (extract32(cbcmr, 12, 2)) {
        case 0:
            periph = 480000000;
            break;
        default:
            periph = OSC_HZ;
            break;
        }
        periph /= extract32(cbcdr, 27, 3) + 1;
    } else {
        switch (extract32(cbcmr, 18, 2)) {  /* PRE_PERIPH_CLK_SEL */
        case 0:
            periph = 528000000;
            break;
        case 1:
            periph = pfd_hz(528000000, pfd528, 2);
            break;
        case 2:
            periph = pfd_hz(528000000, pfd528, 0);
            break;
        default:
            periph = pll1 / (extract32(s->ccm[CCM_CACRR / 4], 0, 3) + 1);
            break;
        }
    }
    ahb = periph / (extract32(cbcdr, 10, 3) + 1);
    ipg = ahb / (extract32(cbcdr, 8, 2) + 1);

    switch (clk) {
    case IMXRT_CLK_CPU:
        return ahb;
    case IMXRT_CLK_IPG:
        return ipg;
    case IMXRT_CLK_PERCLK:
        return ((cscmr1 & (1 << 6)) ? OSC_HZ : ipg) /
               (extract32(cscmr1, 0, 6) + 1);
    case IMXRT_CLK_SAI1: {
        uint32_t cs1cdr = s->ccm[CCM_CS1CDR / 4];
        uint64_t src;

        switch (extract32(cscmr1, 10, 2)) {
        case 0:
            src = pfd_hz(480000000, s->analog[AN_PFD_480 / 4], 2);
            break;
        case 2:
            src = audio_pll_hz(s);
            break;
        default:
            return 0;
        }
        return src / (extract32(cs1cdr, 6, 3) + 1) /
               (extract32(cs1cdr, 0, 6) + 1);
    }
    }
    return ahb;
}

static uint64_t ccm_read(void *opaque, hwaddr addr, unsigned size)
{
    IMXRTCCMState *s = opaque;

    if (addr == CCM_CDHIPR) {
        return 0;                       /* no divider handshake is ever busy */
    }
    return s->ccm[addr / 4];
}

static void ccm_write(void *opaque, hwaddr addr, uint64_t val, unsigned size)
{
    IMXRTCCMState *s = opaque;

    s->ccm[addr / 4] = val;
}

static const MemoryRegionOps ccm_ops = {
    .read = ccm_read,
    .write = ccm_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl = { .min_access_size = 4, .max_access_size = 4 },
};

static uint64_t analog_read(void *opaque, hwaddr addr, unsigned size)
{
    IMXRTCCMState *s = opaque;
    uint32_t val = s->analog[(addr & ~0xf) / 4];

    switch (addr & ~0xf) {
    case AN_PLL_ARM:
    case AN_PLL_USB1:
    case AN_PLL_USB2:
    case AN_PLL_SYS:
    case AN_PLL_AUDIO:
    case AN_PLL_VIDEO:
    case AN_PLL_ENET:
        val |= 1u << 31;                /* LOCK */
        break;
    case AN_REG_1P1:
    case AN_REG_3P0:
    case AN_REG_2P5:
        val |= 1u << 17;                /* regulator output OK */
        break;
    case AN_MISC0:
        val |= 1u << 7;                 /* REFTOP_VBGUP */
        break;
    case AN_TEMPSENSE0:
        /* Measurement always finished; count matches the OCOTP defaults. */
        val = (val & 0x3) | (1 << 2) | (1425 << 8);
        break;
    case AN_LOWPWR_CTRL:
        val |= 1u << 16;                /* XTALOSC_PWRUP_STAT */
        break;
    }
    return val;
}

static void analog_write(void *opaque, hwaddr addr, uint64_t val,
                         unsigned size)
{
    IMXRTCCMState *s = opaque;
    uint32_t *reg = &s->analog[(addr & ~0xf) / 4];

    /* Each register has SET, CLR and TOG aliases at +4, +8 and +12. */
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
}

static const MemoryRegionOps analog_ops = {
    .read = analog_read,
    .write = analog_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl = { .min_access_size = 4, .max_access_size = 4 },
};

static uint64_t dcdc_read(void *opaque, hwaddr addr, unsigned size)
{
    IMXRTCCMState *s = opaque;
    uint32_t val = s->dcdc[addr / 4];

    if (addr == 0) {
        val |= 1u << 31;                /* STS_DC_OK */
    }
    return val;
}

static void dcdc_write(void *opaque, hwaddr addr, uint64_t val, unsigned size)
{
    IMXRTCCMState *s = opaque;

    s->dcdc[addr / 4] = val;
}

static const MemoryRegionOps dcdc_ops = {
    .read = dcdc_read,
    .write = dcdc_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl = { .min_access_size = 4, .max_access_size = 4 },
};

static void imxrt_ccm_reset(DeviceState *dev)
{
    IMXRTCCMState *s = IMXRT_CCM(dev);
    static const struct { uint16_t off; uint32_t val; } ccm_init[] = {
        { 0x00, 0x0401167f }, { 0x08, 0x00000010 }, { 0x0c, 0x00000100 },
        { 0x10, 0x00000001 }, { 0x14, 0x000a8200 }, { 0x18, 0x2daa8324 },
        { 0x1c, 0x04900080 }, { 0x20, 0x13192f06 }, { 0x24, 0x06490b00 },
        { 0x28, 0x0ec102c1 }, { 0x2c, 0x000336c1 }, { 0x30, 0x33f71f92 },
        { 0x38, 0x00029b48 }, { 0x3c, 0x00030841 }, { 0x54, 0x00000079 },
        { 0x5c, 0xffffffff }, { 0x60, 0x000a0001 }, { 0x64, 0x0000fe62 },
        { 0x68, 0xffffffff }, { 0x6c, 0xffffffff }, { 0x70, 0xffffffff },
        { 0x74, 0xffffffff }, { 0x78, 0xffffffff }, { 0x7c, 0xffffffff },
        { 0x80, 0xffffffff }, { 0x84, 0xffffffff }, { 0x88, 0xffffffff },
    };
    static const struct { uint16_t off; uint32_t val; } analog_init[] = {
        { AN_PLL_ARM, 0x00002042 },     /* 24 MHz * 66 / 2 = 792 MHz */
        { AN_PLL_USB1, 0x00012000 }, { AN_PLL_USB2, 0x00012000 },
        { AN_PLL_SYS, 0x00002001 }, { AN_PLL_AUDIO, 0x00011006 },
        { AN_PLL_VIDEO, 0x0001100c }, { AN_PLL_ENET, 0x00001001 },
        { AN_PFD_480, 0x1311100c }, { AN_PFD_528, 0x1018101b },
        { AN_REG_1P1, 0x00001073 }, { AN_REG_3P0, 0x00000f74 },
        { AN_REG_2P5, 0x00001073 }, { 0x140, 0x00482012 },
        { AN_MISC0, 0x04000000 }, { 0x170, 0x00272727 },
        { 0x190, 0x00000001 }, { AN_DIGPROG, 0x006b0001 },
        { AN_LOWPWR_CTRL, 0x00004009 },
    };

    memset(s->ccm, 0, sizeof(s->ccm));
    memset(s->analog, 0, sizeof(s->analog));
    memset(s->dcdc, 0, sizeof(s->dcdc));
    for (int i = 0; i < ARRAY_SIZE(ccm_init); i++) {
        s->ccm[ccm_init[i].off / 4] = ccm_init[i].val;
    }
    for (int i = 0; i < ARRAY_SIZE(analog_init); i++) {
        s->analog[analog_init[i].off / 4] = analog_init[i].val;
    }
}

static void imxrt_ccm_init(Object *obj)
{
    IMXRTCCMState *s = IMXRT_CCM(obj);
    SysBusDevice *sbd = SYS_BUS_DEVICE(obj);

    memory_region_init_io(&s->ccm_mr, obj, &ccm_ops, s, "imxrt-ccm",
                          sizeof(s->ccm));
    sysbus_init_mmio(sbd, &s->ccm_mr);
    memory_region_init_io(&s->analog_mr, obj, &analog_ops, s,
                          "imxrt-ccm-analog", sizeof(s->analog));
    sysbus_init_mmio(sbd, &s->analog_mr);
    memory_region_init_io(&s->dcdc_mr, obj, &dcdc_ops, s, "imxrt-dcdc",
                          sizeof(s->dcdc));
    sysbus_init_mmio(sbd, &s->dcdc_mr);
}

static void imxrt_ccm_class_init(ObjectClass *klass, const void *data)
{
    device_class_set_legacy_reset(DEVICE_CLASS(klass), imxrt_ccm_reset);
}

static const TypeInfo imxrt_ccm_info = {
    .name          = TYPE_IMXRT_CCM,
    .parent        = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(IMXRTCCMState),
    .instance_init = imxrt_ccm_init,
    .class_init    = imxrt_ccm_class_init,
};

static void imxrt_ccm_register_types(void)
{
    type_register_static(&imxrt_ccm_info);
}

type_init(imxrt_ccm_register_types)
