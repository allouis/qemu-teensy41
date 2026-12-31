/*
 * i.MX RT1062 GPIO
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "hw/core/irq.h"
#include "hw/arm/imxrt1062.h"

#define GPIO_DR         0x00
#define GPIO_GDIR       0x04
#define GPIO_PSR        0x08
#define GPIO_ICR1       0x0c
#define GPIO_ICR2       0x10
#define GPIO_IMR        0x14
#define GPIO_ISR        0x18
#define GPIO_EDGE_SEL   0x1c
#define GPIO_DR_SET     0x84
#define GPIO_DR_CLEAR   0x88
#define GPIO_DR_TOGGLE  0x8c

enum { ICR_LOW, ICR_HIGH, ICR_RISING, ICR_FALLING };

static uint32_t gpio_pins(IMXRTGPIOState *s)
{
    return (s->dr & s->gdir) | (s->in & ~s->gdir);
}

static unsigned gpio_icr(IMXRTGPIOState *s, int pin)
{
    return extract32(s->icr[pin / 16], (pin % 16) * 2, 2);
}

static void gpio_update_irq(IMXRTGPIOState *s)
{
    uint32_t pins = gpio_pins(s);
    uint32_t pending;

    /* Level-sensitive pins track the pin state continuously. */
    for (int pin = 0; pin < 32; pin++) {
        if (s->edge_sel & (1u << pin)) {
            continue;
        }
        switch (gpio_icr(s, pin)) {
        case ICR_LOW:
            s->isr = deposit32(s->isr, pin, 1, !extract32(pins, pin, 1));
            break;
        case ICR_HIGH:
            s->isr = deposit32(s->isr, pin, 1, extract32(pins, pin, 1));
            break;
        }
    }
    pending = s->isr & s->imr;
    qemu_set_irq(s->irq[0], (pending & 0xffff) != 0);
    qemu_set_irq(s->irq[1], (pending >> 16) != 0);
}

static void gpio_pins_changed(IMXRTGPIOState *s, uint32_t old)
{
    uint32_t pins = gpio_pins(s);
    uint32_t changed = old ^ pins;

    for (int pin = 0; pin < 32; pin++) {
        uint32_t bit = 1u << pin;
        bool level = pins & bit;

        if (!(changed & bit)) {
            continue;
        }
        if (s->gdir & bit) {
            qemu_set_irq(s->out[pin], level);
        }
        if ((s->edge_sel & bit) ||
            (gpio_icr(s, pin) == ICR_RISING && level) ||
            (gpio_icr(s, pin) == ICR_FALLING && !level)) {
            s->isr |= bit;
        }
    }
    gpio_update_irq(s);
}

static void gpio_set_input(void *opaque, int pin, int level)
{
    IMXRTGPIOState *s = opaque;
    uint32_t old = gpio_pins(s);

    s->in = deposit32(s->in, pin, 1, !!level);
    gpio_pins_changed(s, old);
}

static uint64_t gpio_read(void *opaque, hwaddr addr, unsigned size)
{
    IMXRTGPIOState *s = opaque;

    switch (addr) {
    case GPIO_DR:
    case GPIO_PSR:
        return gpio_pins(s);
    case GPIO_GDIR:
        return s->gdir;
    case GPIO_ICR1:
        return s->icr[0];
    case GPIO_ICR2:
        return s->icr[1];
    case GPIO_IMR:
        return s->imr;
    case GPIO_ISR:
        return s->isr;
    case GPIO_EDGE_SEL:
        return s->edge_sel;
    case GPIO_DR_SET:
    case GPIO_DR_CLEAR:
    case GPIO_DR_TOGGLE:
        return 0;
    }
    qemu_log_mask(LOG_GUEST_ERROR, "imxrt-gpio: bad read offset 0x%"
                  HWADDR_PRIx "\n", addr);
    return 0;
}

static void gpio_write(void *opaque, hwaddr addr, uint64_t val, unsigned size)
{
    IMXRTGPIOState *s = opaque;
    uint32_t old = gpio_pins(s);

    switch (addr) {
    case GPIO_DR:
        s->dr = val;
        break;
    case GPIO_DR_SET:
        s->dr |= val;
        break;
    case GPIO_DR_CLEAR:
        s->dr &= ~val;
        break;
    case GPIO_DR_TOGGLE:
        s->dr ^= val;
        break;
    case GPIO_GDIR:
        s->gdir = val;
        break;
    case GPIO_ICR1:
        s->icr[0] = val;
        break;
    case GPIO_ICR2:
        s->icr[1] = val;
        break;
    case GPIO_IMR:
        s->imr = val;
        break;
    case GPIO_ISR:
        s->isr &= ~val;
        break;
    case GPIO_EDGE_SEL:
        s->edge_sel = val;
        break;
    case GPIO_PSR:
        break;
    default:
        qemu_log_mask(LOG_GUEST_ERROR, "imxrt-gpio: bad write offset 0x%"
                      HWADDR_PRIx "\n", addr);
        return;
    }
    gpio_pins_changed(s, old);
}

static const MemoryRegionOps gpio_ops = {
    .read = gpio_read,
    .write = gpio_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl = { .min_access_size = 4, .max_access_size = 4 },
};

static void imxrt_gpio_reset(DeviceState *dev)
{
    IMXRTGPIOState *s = IMXRT_GPIO(dev);

    s->dr = s->gdir = s->imr = s->isr = s->edge_sel = 0;
    s->icr[0] = s->icr[1] = 0;
}

static void imxrt_gpio_init(Object *obj)
{
    IMXRTGPIOState *s = IMXRT_GPIO(obj);
    SysBusDevice *sbd = SYS_BUS_DEVICE(obj);

    memory_region_init_io(&s->mr, obj, &gpio_ops, s, "imxrt-gpio", 0x4000);
    sysbus_init_mmio(sbd, &s->mr);
    sysbus_init_irq(sbd, &s->irq[0]);
    sysbus_init_irq(sbd, &s->irq[1]);
    qdev_init_gpio_in(DEVICE(obj), gpio_set_input, 32);
    qdev_init_gpio_out(DEVICE(obj), s->out, 32);
}

static void imxrt_gpio_class_init(ObjectClass *klass, const void *data)
{
    device_class_set_legacy_reset(DEVICE_CLASS(klass), imxrt_gpio_reset);
}

static const TypeInfo imxrt_gpio_info = {
    .name          = TYPE_IMXRT_GPIO,
    .parent        = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(IMXRTGPIOState),
    .instance_init = imxrt_gpio_init,
    .class_init    = imxrt_gpio_class_init,
};

static void imxrt_gpio_register_types(void)
{
    type_register_static(&imxrt_gpio_info);
}

type_init(imxrt_gpio_register_types)
