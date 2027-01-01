/*
 * i.MX RT1062 USB OTG controller, device mode
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * Implements the device controller interface: the endpoint queue head
 * list, transfer descriptors, setup packet delivery, priming, flushing and
 * completion, plus the two general purpose timers. Host mode is not
 * implemented.
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qemu/timer.h"
#include "system/address-spaces.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "hw/core/qdev-properties-system.h"
#include "hw/arm/imxrt1062.h"

#define R_GPTIMER0LD        0x080
#define R_GPTIMER0CTRL      0x084
#define R_GPTIMER1LD        0x088
#define R_GPTIMER1CTRL      0x08c
#define R_CAPLENGTH         0x100
#define R_HCSPARAMS         0x104
#define R_HCCPARAMS         0x108
#define R_DCIVERSION        0x120
#define R_DCCPARAMS         0x124
#define R_USBCMD            0x140
#define R_USBSTS            0x144
#define R_USBINTR           0x148
#define R_FRINDEX           0x14c
#define R_DEVICEADDR        0x154
#define R_ENDPTLISTADDR     0x158
#define R_PORTSC1           0x184
#define R_OTGSC             0x1a4
#define R_USBMODE           0x1a8
#define R_ENDPTSETUPSTAT    0x1ac
#define R_ENDPTPRIME        0x1b0
#define R_ENDPTFLUSH        0x1b4
#define R_ENDPTSTAT         0x1b8
#define R_ENDPTCOMPLETE     0x1bc
#define R_ENDPTCTRL0        0x1c0

#define USBCMD_RS           (1u << 0)
#define USBCMD_RST          (1u << 1)

#define USBSTS_UI           (1u << 0)
#define USBSTS_PCI          (1u << 2)
#define USBSTS_URI          (1u << 6)
#define USBSTS_SRI          (1u << 7)
#define MICROFRAME_NS       125000
#define USBSTS_TI0          (1u << 24)
#define USBSTS_W1C          0x030d01ff

#define PORTSC_CCS          (1u << 0)
#define PORTSC_PE           (1u << 2)
#define PORTSC_HSP          (1u << 9)
#define PORTSC_PSPD_HIGH    (2u << 26)

#define GPT_RUN             (1u << 31)
#define GPT_RST             (1u << 30)
#define GPT_REPEAT          (1u << 24)

#define ENDPTCTRL_RXS       (1u << 0)
#define ENDPTCTRL_TXS       (1u << 16)

/* Queue head (dQH) and transfer descriptor (dTD) layout, in words */
#define QH_SIZE             64
#define QH_CONFIG           0
#define QH_CURRENT          1
#define QH_NEXT             2
#define QH_SETUP            10
#define TD_NEXT             0
#define TD_TOKEN            1
#define TD_PAGE0            2
#define TD_WORDS            7
#define PTR_TERMINATE       1
#define TOKEN_ACTIVE        (1u << 7)
#define TOKEN_IOC           (1u << 15)

#define REG(s, r)           ((s)->regs[(r) / 4])

static uint32_t ep_bit(int ep, bool in)
{
    return 1u << (ep + (in ? 16 : 0));
}

static void mem_read(hwaddr addr, void *buf, hwaddr len)
{
    address_space_read(&address_space_memory, addr, MEMTXATTRS_UNSPECIFIED,
                       buf, len);
}

static void mem_write(hwaddr addr, const void *buf, hwaddr len)
{
    address_space_write(&address_space_memory, addr, MEMTXATTRS_UNSPECIFIED,
                        buf, len);
}

static uint32_t mem_readl(hwaddr addr)
{
    uint32_t val;

    mem_read(addr, &val, 4);
    return le32_to_cpu(val);
}

static void mem_writel(hwaddr addr, uint32_t val)
{
    val = cpu_to_le32(val);
    mem_write(addr, &val, 4);
}

static hwaddr qh_addr(IMXRTUSBState *s, int ep, bool in)
{
    return (REG(s, R_ENDPTLISTADDR) & ~0x7ffu) + (ep * 2 + in) * QH_SIZE;
}

static void usb_update_irq(IMXRTUSBState *s)
{
    qemu_set_irq(s->irq, (REG(s, R_USBSTS) & REG(s, R_USBINTR)) != 0);
}

static void usb_raise(IMXRTUSBState *s, uint32_t sts)
{
    REG(s, R_USBSTS) |= sts;
    usb_update_irq(s);
}

bool imxrt_usb_ep_primed(IMXRTUSBState *s, int ep, bool in)
{
    return REG(s, R_ENDPTSTAT) & ep_bit(ep, in);
}

static void usb_prime(IMXRTUSBState *s, uint32_t mask)
{
    for (int ep = 0; ep < IMXRT_USB_EPS; ep++) {
        for (int in = 0; in < 2; in++) {
            hwaddr qh = qh_addr(s, ep, in);
            uint32_t next;

            if (!(mask & ep_bit(ep, in))) {
                continue;
            }
            next = mem_readl(qh + QH_NEXT * 4);
            if (next & PTR_TERMINATE) {
                continue;
            }
            if (!imxrt_usb_ep_primed(s, ep, in)) {
                mem_writel(qh + QH_CURRENT * 4, next & ~0x1fu);
                s->td_done[ep][in] = 0;
                REG(s, R_ENDPTSTAT) |= ep_bit(ep, in);
            }
        }
    }
    imxrt_usb_host_kick(s);
}

/* Finish the current dTD of an endpoint and move on to the next one. */
static void usb_retire(IMXRTUSBState *s, int ep, bool in, hwaddr td,
                       uint32_t token, uint32_t remaining)
{
    hwaddr qh = qh_addr(s, ep, in);
    uint32_t next = mem_readl(td + TD_NEXT * 4);

    token = deposit32(token & ~0xffu, 16, 15, remaining);
    mem_writel(td + TD_TOKEN * 4, token);
    /* The queue head overlay mirrors the retired descriptor. */
    mem_writel(qh + QH_NEXT * 4, next);
    mem_writel(qh + (QH_NEXT + 1) * 4, token);

    if (next & PTR_TERMINATE) {
        REG(s, R_ENDPTSTAT) &= ~ep_bit(ep, in);
    } else {
        mem_writel(qh + QH_CURRENT * 4, next & ~0x1fu);
    }
    if (token & TOKEN_IOC) {
        REG(s, R_ENDPTCOMPLETE) |= ep_bit(ep, in);
        usb_raise(s, USBSTS_UI);
    }
}

/* Copy between a packet buffer and the pages a dTD points at. */
static void usb_td_copy(hwaddr td, uint32_t offset, uint8_t *buf,
                        uint32_t len, bool to_guest)
{
    uint32_t page0 = mem_readl(td + TD_PAGE0 * 4);

    offset += page0 & 0xfff;
    while (len) {
        uint32_t page = mem_readl(td + (TD_PAGE0 + offset / 4096) * 4);
        uint32_t chunk = MIN(len, 4096 - offset % 4096);
        hwaddr addr = (page & ~0xfffu) + offset % 4096;

        if (offset / 4096 >= 5) {
            break;
        }
        if (to_guest) {
            mem_write(addr, buf, chunk);
        } else {
            mem_read(addr, buf, chunk);
        }
        buf += chunk;
        offset += chunk;
        len -= chunk;
    }
}

static int usb_packet(IMXRTUSBState *s, int ep, bool in, uint8_t *buf,
                      int len)
{
    hwaddr qh = qh_addr(s, ep, in);
    hwaddr td;
    uint32_t config, token, total, max_packet, done, n;
    bool iso;

    if (!imxrt_usb_ep_primed(s, ep, in)) {
        return -1;
    }
    config = mem_readl(qh + QH_CONFIG * 4);
    max_packet = extract32(config, 16, 11);
    iso = extract32(REG(s, R_ENDPTCTRL0 + ep * 4), in ? 18 : 2, 2) == 1;
    td = mem_readl(qh + QH_CURRENT * 4);
    token = mem_readl(td + TD_TOKEN * 4);
    if (!(token & TOKEN_ACTIVE)) {
        REG(s, R_ENDPTSTAT) &= ~ep_bit(ep, in);
        return -1;
    }
    total = extract32(token, 16, 15);
    /* Bytes already moved by earlier packets of this dTD */
    done = s->td_done[ep][in];

    if (iso) {
        max_packet *= MAX(1u, extract32(config, 30, 2));
    }
    n = MIN(total, MIN((uint32_t)len, max_packet));
    usb_td_copy(td, done, buf, n, !in);
    total -= n;
    if (total == 0 || n < max_packet || iso) {
        s->td_done[ep][in] = 0;
        usb_retire(s, ep, in, td, token, total);
    } else {
        s->td_done[ep][in] = done + n;
        mem_writel(td + TD_TOKEN * 4, deposit32(token, 16, 15, total));
    }
    return n;
}

int imxrt_usb_packet_in(IMXRTUSBState *s, int ep, uint8_t *buf, int size)
{
    return usb_packet(s, ep, true, buf, size);
}

int imxrt_usb_packet_out(IMXRTUSBState *s, int ep, const uint8_t *buf,
                         int len)
{
    return usb_packet(s, ep, false, (uint8_t *)buf, len);
}

void imxrt_usb_send_setup(IMXRTUSBState *s, const uint8_t *setup)
{
    /* A setup packet cancels whatever was queued on endpoint 0. */
    REG(s, R_ENDPTSTAT) &= ~(ep_bit(0, false) | ep_bit(0, true));
    REG(s, R_ENDPTCTRL0) &= ~(ENDPTCTRL_RXS | ENDPTCTRL_TXS);
    mem_write(qh_addr(s, 0, false) + QH_SETUP * 4, setup, 8);
    REG(s, R_ENDPTSETUPSTAT) |= 1;
    usb_raise(s, USBSTS_UI);
}

static void usb_sof_update(IMXRTUSBState *s);

void imxrt_usb_bus_reset(IMXRTUSBState *s)
{
    REG(s, R_DEVICEADDR) = 0;
    REG(s, R_ENDPTSTAT) = 0;
    REG(s, R_PORTSC1) |= PORTSC_CCS | PORTSC_PE | PORTSC_HSP |
                         PORTSC_PSPD_HIGH;
    usb_raise(s, USBSTS_URI | USBSTS_PCI);
    usb_sof_update(s);
}

static void usb_gpt_arm(IMXRTUSBState *s, int n)
{
    uint32_t ld = REG(s, R_GPTIMER0LD + n * 8) & 0xffffff;

    timer_mod(s->gpt[n], qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
              ((int64_t)ld + 1) * 1000);
}

static void usb_gpt_expire(IMXRTUSBState *s, int n)
{
    uint32_t *ctrl = &REG(s, R_GPTIMER0CTRL + n * 8);

    if (!(*ctrl & GPT_RUN)) {
        return;
    }
    if (*ctrl & GPT_REPEAT) {
        usb_gpt_arm(s, n);
    } else {
        *ctrl &= ~GPT_RUN;
    }
    usb_raise(s, USBSTS_TI0 << n);
}

/*
 * Start-of-frame interrupts, one per high-speed microframe. The timer only
 * runs while the guest has the interrupt enabled on a connected port.
 */
static void usb_sof_update(IMXRTUSBState *s)
{
    bool want = (REG(s, R_USBINTR) & USBSTS_SRI) &&
                (REG(s, R_PORTSC1) & PORTSC_PE);

    if (!want) {
        timer_del(s->sof_timer);
    } else if (!timer_pending(s->sof_timer)) {
        /* Microframes sit on a fixed grid, shared with the host's polls. */
        timer_mod(s->sof_timer,
                  (qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) / MICROFRAME_NS + 1) *
                  MICROFRAME_NS);
    }
}

static void usb_sof_expire(void *opaque)
{
    IMXRTUSBState *s = opaque;

    usb_raise(s, USBSTS_SRI);
    usb_sof_update(s);
}

static void usb_gpt0_expire(void *opaque)
{
    usb_gpt_expire(opaque, 0);
}

static void usb_gpt1_expire(void *opaque)
{
    usb_gpt_expire(opaque, 1);
}

static void usb_controller_reset(IMXRTUSBState *s)
{
    memset(s->regs, 0, sizeof(s->regs));
    memset(s->td_done, 0, sizeof(s->td_done));
    REG(s, 0x000) = 0xe4a1fa05;             /* ID */
    REG(s, R_CAPLENGTH) = 0x01000040;
    REG(s, R_HCSPARAMS) = 0x00010011;
    REG(s, R_HCCPARAMS) = 0x00000006;
    REG(s, R_DCIVERSION) = 0x00000001;
    REG(s, R_DCCPARAMS) = 0x00000188;       /* device + host, 8 endpoints */
    REG(s, R_USBCMD) = 0x00080000;
    REG(s, R_PORTSC1) = 0x10000000;
    REG(s, R_OTGSC) = 0x00001120;
    REG(s, R_USBMODE) = 0x00005000;
    REG(s, R_ENDPTCTRL0) = 0x00800080;
    timer_del(s->gpt[0]);
    timer_del(s->gpt[1]);
    timer_del(s->sof_timer);
    imxrt_usb_host_reset(s);
    usb_update_irq(s);
}

static uint64_t usb_read(void *opaque, hwaddr addr, unsigned size)
{
    IMXRTUSBState *s = opaque;

    switch (addr) {
    case R_FRINDEX:
        /* Microframes, 125 us each */
        return (qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) / 125000) & 0x3fff;
    case R_ENDPTPRIME:
    case R_ENDPTFLUSH:
        return 0;                           /* both complete instantly */
    }
    return s->regs[addr / 4];
}

static void usb_write(void *opaque, hwaddr addr, uint64_t val, unsigned size)
{
    IMXRTUSBState *s = opaque;
    uint32_t old = s->regs[addr / 4];
    int n;

    switch (addr) {
    case R_USBCMD:
        if (val & USBCMD_RST) {
            usb_controller_reset(s);
            return;
        }
        REG(s, R_USBCMD) = val;
        if ((old ^ val) & USBCMD_RS) {
            if (!(val & USBCMD_RS)) {
                REG(s, R_PORTSC1) &= ~(PORTSC_CCS | PORTSC_PE);
            }
            usb_sof_update(s);
            imxrt_usb_host_run_stop(s, val & USBCMD_RS);
        }
        break;
    case R_USBSTS:
        REG(s, R_USBSTS) &= ~(val & USBSTS_W1C);
        usb_update_irq(s);
        break;
    case R_USBINTR:
        REG(s, R_USBINTR) = val;
        usb_update_irq(s);
        usb_sof_update(s);
        break;
    case R_GPTIMER0CTRL:
    case R_GPTIMER1CTRL:
        n = (addr - R_GPTIMER0CTRL) / 8;
        s->regs[addr / 4] = val & (GPT_RUN | GPT_REPEAT);
        if (val & GPT_RUN) {
            if ((val & GPT_RST) || !(old & GPT_RUN)) {
                usb_gpt_arm(s, n);
            }
        } else {
            timer_del(s->gpt[n]);
        }
        break;
    case R_PORTSC1:
        /* Status bits are owned by the controller. */
        REG(s, R_PORTSC1) = (old & 0x0c000f05) | (val & ~0x0c000f05);
        break;
    case R_ENDPTSETUPSTAT:
    case R_ENDPTCOMPLETE:
        s->regs[addr / 4] &= ~val;
        break;
    case R_ENDPTPRIME:
        usb_prime(s, val);
        break;
    case R_ENDPTFLUSH:
        REG(s, R_ENDPTSTAT) &= ~val;
        break;
    case R_ENDPTSTAT:
    case R_FRINDEX:
        break;
    case R_ENDPTCTRL0:
        REG(s, R_ENDPTCTRL0) = val | 0x00800080;    /* always enabled */
        if (val & (ENDPTCTRL_RXS | ENDPTCTRL_TXS)) {
            imxrt_usb_host_stalled(s);
        }
        break;
    default:
        if (addr >= R_CAPLENGTH && addr < R_USBCMD) {
            break;                          /* capability registers */
        }
        s->regs[addr / 4] = val;
        break;
    }
}

static const MemoryRegionOps usb_ops = {
    .read = usb_read,
    .write = usb_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl = { .min_access_size = 4, .max_access_size = 4 },
};

static uint64_t usbphy_read(void *opaque, hwaddr addr, unsigned size)
{
    IMXRTUSBState *s = opaque;

    return s->phy[(addr & ~0xf) / 4];
}

static void usbphy_write(void *opaque, hwaddr addr, uint64_t val,
                         unsigned size)
{
    IMXRTUSBState *s = opaque;
    uint32_t *reg = &s->phy[(addr & ~0xf) / 4];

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

static const MemoryRegionOps usbphy_ops = {
    .read = usbphy_read,
    .write = usbphy_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl = { .min_access_size = 4, .max_access_size = 4 },
};

static void imxrt_usb_reset(DeviceState *dev)
{
    IMXRTUSBState *s = IMXRT_USB(dev);

    memset(s->phy, 0, sizeof(s->phy));
    s->phy[0x00 / 4] = 0x001e1c00;          /* PWD */
    s->phy[0x10 / 4] = 0x10060607;          /* TX */
    s->phy[0x30 / 4] = 0xc0200000;          /* CTRL: SFTRST | CLKGATE */
    s->phy[0x80 / 4] = 0x04030000;          /* VERSION */
    usb_controller_reset(s);
}

static void imxrt_usb_realize(DeviceState *dev, Error **errp)
{
    IMXRTUSBState *s = IMXRT_USB(dev);

    s->gpt[0] = timer_new_ns(QEMU_CLOCK_VIRTUAL, usb_gpt0_expire, s);
    s->gpt[1] = timer_new_ns(QEMU_CLOCK_VIRTUAL, usb_gpt1_expire, s);
    s->sof_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, usb_sof_expire, s);
    imxrt_usb_host_realize(s);
}

static void imxrt_usb_init(Object *obj)
{
    IMXRTUSBState *s = IMXRT_USB(obj);
    SysBusDevice *sbd = SYS_BUS_DEVICE(obj);

    memory_region_init_io(&s->mr, obj, &usb_ops, s, "imxrt-usb",
                          sizeof(s->regs));
    sysbus_init_mmio(sbd, &s->mr);
    memory_region_init_io(&s->phy_mr, obj, &usbphy_ops, s, "imxrt-usbphy",
                          sizeof(s->phy));
    sysbus_init_mmio(sbd, &s->phy_mr);
    sysbus_init_irq(sbd, &s->irq);
    imxrt_usb_host_init(s);
}

static const Property imxrt_usb_properties[] = {
    DEFINE_PROP_CHR("chardev", IMXRTUSBState, host.serial[0].chr),
    DEFINE_PROP_CHR("chardev1", IMXRTUSBState, host.serial[1].chr),
    DEFINE_PROP_CHR("chardev2", IMXRTUSBState, host.serial[2].chr),
    DEFINE_PROP_CHR("midi-chardev", IMXRTUSBState, host.midi.chr),
    DEFINE_AUDIO_PROPERTIES(IMXRTUSBState, host.audio.be),
    DEFINE_PROP_BOOL("debug", IMXRTUSBState, host.debug, false),
};

static void imxrt_usb_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    device_class_set_legacy_reset(dc, imxrt_usb_reset);
    device_class_set_props(dc, imxrt_usb_properties);
    dc->realize = imxrt_usb_realize;
}

static const TypeInfo imxrt_usb_info = {
    .name          = TYPE_IMXRT_USB,
    .parent        = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(IMXRTUSBState),
    .instance_init = imxrt_usb_init,
    .class_init    = imxrt_usb_class_init,
};

static void imxrt_usb_register_types(void)
{
    type_register_static(&imxrt_usb_info);
}

type_init(imxrt_usb_register_types)
