/*
 * i.MX RT1062 uSDHC SD host controller
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * Implements the register interface as bare-metal drivers use it:
 * commands, programmed I/O through the data port, simple DMA, and the
 * stop-at-block-gap / continue protocol for open-ended multi-block
 * transfers. ADMA, tuning and SDIO interrupts are not implemented.
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qemu/timer.h"
#include "system/address-spaces.h"
#include "hw/core/irq.h"
#include "hw/sd/sd.h"
#include "hw/arm/imxrt1062.h"

#define R_DSADDR        0x00
#define R_BLKATTR       0x04
#define R_CMDARG        0x08
#define R_XFERTYP       0x0c
#define R_CMDRSP0       0x10
#define R_DATPORT       0x20
#define R_PRSSTAT       0x24
#define R_PROCTL        0x28
#define R_SYSCTL        0x2c
#define R_IRQSTAT       0x30
#define R_IRQSTATEN     0x34
#define R_IRQSIGEN      0x38
#define R_HTCAPBLT      0x40
#define R_WML           0x44
#define R_MIX_CTRL      0x48
#define R_DLLSTS        0x64
#define R_VENDSPEC      0xc0

#define XFERTYP_RSPTYP(x)   extract32(x, 16, 2)
#define XFERTYP_DPSEL       (1u << 21)
#define XFERTYP_CMDINX(x)   extract32(x, 24, 6)
#define RSPTYP_NONE         0
#define RSPTYP_136          1
#define RSPTYP_48_BUSY      3

#define MIX_DMAEN           (1u << 0)
#define MIX_BCEN            (1u << 1)
#define MIX_AC12EN          (1u << 2)
#define MIX_DTDSEL          (1u << 4)   /* 1: read from card */
#define MIX_MSBSEL          (1u << 5)

#define PRSSTAT_CDIHB       (1u << 1)
#define PRSSTAT_DLA         (1u << 2)
#define PRSSTAT_SDSTB       (1u << 3)
#define PRSSTAT_WTA         (1u << 8)
#define PRSSTAT_RTA         (1u << 9)
#define PRSSTAT_BWEN        (1u << 10)
#define PRSSTAT_BREN        (1u << 11)
#define PRSSTAT_CINS        (1u << 16)
#define PRSSTAT_LINES_IDLE  0xff800000  /* CMD and DAT[7:0] all high */

#define PROCTL_SABGREQ      (1u << 16)
#define PROCTL_CREQ         (1u << 17)

#define SYSCTL_RSTA         (1u << 24)
#define SYSCTL_RSTD         (1u << 26)
#define SYSCTL_SELF_CLEAR   0x0f000000

#define IRQ_CC              (1u << 0)
#define IRQ_TC              (1u << 1)
#define IRQ_BGE             (1u << 2)
#define IRQ_DINT            (1u << 3)
#define IRQ_BWR             (1u << 4)
#define IRQ_BRR             (1u << 5)
#define IRQ_CTOE            (1u << 16)
#define IRQ_AC12E           (1u << 24)

/* Delay between a command completing and its data phase completing */
#define DATA_DELAY_NS       (20 * SCALE_US)

enum { XFER_NONE, XFER_READ, XFER_WRITE };

static void usdhc_update_irq(IMXRTUSDHCState *s)
{
    qemu_set_irq(s->irq, (s->irqstat & s->irqsigen) != 0);
}

static void usdhc_raise(IMXRTUSDHCState *s, uint32_t bits)
{
    s->irqstat |= bits & s->irqstaten;
    usdhc_update_irq(s);
}

static uint32_t usdhc_blksize(IMXRTUSDHCState *s)
{
    return MIN(extract32(s->blkattr, 0, 13), sizeof(s->fifo));
}

static void usdhc_auto_cmd12(IMXRTUSDHCState *s)
{
    SDRequest req = { .cmd = 12 };
    uint8_t resp[16];

    if ((s->mix_ctrl & MIX_AC12EN) && (s->mix_ctrl & MIX_MSBSEL)) {
        if (sdbus_do_command(&s->sdbus, &req, resp, sizeof(resp)) == 4) {
            s->cmdrsp[3] = ldl_be_p(resp);
        } else {
            usdhc_raise(s, IRQ_AC12E);
        }
    }
}

static void usdhc_data_done(void *opaque)
{
    IMXRTUSDHCState *s = opaque;
    uint32_t bits = s->deferred_irqstat;

    s->deferred_irqstat = 0;
    usdhc_raise(s, bits);
}

static void usdhc_defer(IMXRTUSDHCState *s, uint32_t bits)
{
    s->deferred_irqstat |= bits;
    timer_mod(s->data_timer,
              qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + DATA_DELAY_NS);
}

/* Programmed I/O: make the next block available in the data buffer. */
static void usdhc_pio_next_block(IMXRTUSDHCState *s)
{
    s->paused = false;
    s->fifo_pos = 0;
    if (s->xfer == XFER_READ) {
        sdbus_read_data(&s->sdbus, s->fifo, usdhc_blksize(s));
        usdhc_raise(s, IRQ_BRR);
    } else {
        usdhc_raise(s, IRQ_BWR);
    }
}

static void usdhc_pio_block_done(IMXRTUSDHCState *s)
{
    if (s->counted) {
        s->blocks_left--;
        s->blkattr = deposit32(s->blkattr, 16, 16, s->blocks_left);
    }
    if (s->counted && s->blocks_left == 0) {
        s->xfer = XFER_NONE;
        usdhc_auto_cmd12(s);
        usdhc_raise(s, IRQ_TC);
    } else if (s->proctl & PROCTL_SABGREQ) {
        /* Stopping at a block gap also reports transfer complete. */
        s->paused = true;
        usdhc_raise(s, IRQ_TC | IRQ_BGE);
    } else {
        usdhc_pio_next_block(s);
    }
}

static void usdhc_dma_transfer(IMXRTUSDHCState *s)
{
    uint32_t blksize = usdhc_blksize(s);
    uint32_t count = s->blocks_left;

    while (count--) {
        if (s->mix_ctrl & MIX_DTDSEL) {
            sdbus_read_data(&s->sdbus, s->fifo, blksize);
            address_space_write(&address_space_memory, s->dsaddr,
                                MEMTXATTRS_UNSPECIFIED, s->fifo, blksize);
        } else {
            address_space_read(&address_space_memory, s->dsaddr,
                               MEMTXATTRS_UNSPECIFIED, s->fifo, blksize);
            sdbus_write_data(&s->sdbus, s->fifo, blksize);
        }
        s->dsaddr += blksize;
    }
    if (s->counted) {
        s->blkattr = deposit32(s->blkattr, 16, 16, 0);
    }
    usdhc_auto_cmd12(s);
    usdhc_defer(s, IRQ_TC | IRQ_DINT);
}

static void usdhc_send_command(IMXRTUSDHCState *s)
{
    SDRequest req = {
        .cmd = XFERTYP_CMDINX(s->xfertyp),
        .arg = s->cmdarg,
    };
    uint32_t rsptyp = XFERTYP_RSPTYP(s->xfertyp);
    uint8_t resp[16];
    size_t rlen;

    if (req.cmd == 12) {
        s->xfer = XFER_NONE;        /* abort an open-ended transfer */
        s->paused = false;
    }
    rlen = sdbus_do_command(&s->sdbus, &req, resp, sizeof(resp));

    if (rsptyp != RSPTYP_NONE) {
        if (rlen == 4) {
            s->cmdrsp[0] = ldl_be_p(resp);
            s->cmdrsp[1] = s->cmdrsp[2] = s->cmdrsp[3] = 0;
        } else if (rlen == 16) {
            s->cmdrsp[0] = ldl_be_p(&resp[11]);
            s->cmdrsp[1] = ldl_be_p(&resp[7]);
            s->cmdrsp[2] = ldl_be_p(&resp[3]);
            s->cmdrsp[3] = (resp[0] << 16) | (resp[1] << 8) | resp[2];
        } else {
            usdhc_raise(s, IRQ_CTOE);
            return;
        }
    }
    usdhc_raise(s, IRQ_CC);

    if (!(s->xfertyp & XFERTYP_DPSEL)) {
        if (rsptyp == RSPTYP_48_BUSY) {
            usdhc_defer(s, IRQ_TC);
        }
        return;
    }
    if (!usdhc_blksize(s)) {
        return;
    }
    s->counted = s->mix_ctrl & MIX_BCEN;
    if (!(s->mix_ctrl & MIX_MSBSEL)) {
        s->counted = true;
        s->blocks_left = 1;
    } else {
        s->blocks_left = extract32(s->blkattr, 16, 16);
    }
    if (s->mix_ctrl & MIX_DMAEN) {
        if (extract32(s->proctl, 8, 2)) {
            qemu_log_mask(LOG_UNIMP, "imxrt-usdhc: ADMA not implemented\n");
        }
        if (!s->counted) {
            qemu_log_mask(LOG_GUEST_ERROR,
                          "imxrt-usdhc: DMA transfer without a block count\n");
            return;
        }
        usdhc_dma_transfer(s);
    } else {
        s->xfer = (s->mix_ctrl & MIX_DTDSEL) ? XFER_READ : XFER_WRITE;
        usdhc_pio_next_block(s);
    }
}

static uint32_t usdhc_prsstat(IMXRTUSDHCState *s)
{
    uint32_t val = PRSSTAT_SDSTB | PRSSTAT_LINES_IDLE;

    if (sdbus_get_inserted(&s->sdbus)) {
        val |= PRSSTAT_CINS;
    }
    if (s->deferred_irqstat) {
        val |= PRSSTAT_CDIHB | PRSSTAT_DLA;
    }
    if (s->xfer != XFER_NONE && !s->paused) {
        val |= PRSSTAT_CDIHB | PRSSTAT_DLA;
        if (s->xfer == XFER_READ) {
            val |= PRSSTAT_RTA | PRSSTAT_BREN;
        } else {
            val |= PRSSTAT_WTA | PRSSTAT_BWEN;
        }
    }
    return val;
}

static void usdhc_soft_reset(IMXRTUSDHCState *s, bool all)
{
    s->xfer = XFER_NONE;
    s->paused = false;
    s->fifo_pos = 0;
    s->deferred_irqstat = 0;
    timer_del(s->data_timer);
    if (all) {
        memset(s->regs, 0, sizeof(s->regs));
        s->dsaddr = s->blkattr = s->cmdarg = s->xfertyp = 0;
        memset(s->cmdrsp, 0, sizeof(s->cmdrsp));
        s->proctl = 0x08800020;
        s->sysctl = 0x0080800f;
        s->irqstat = 0;
        s->irqstaten = 0x117f013f;
        s->irqsigen = 0;
        s->wml = 0x08100810;
        s->mix_ctrl = 0x80000000;
        s->regs[R_VENDSPEC / 4] = 0x20007809;
    }
    usdhc_update_irq(s);
}

static uint64_t usdhc_read(void *opaque, hwaddr addr, unsigned size)
{
    IMXRTUSDHCState *s = opaque;
    uint32_t val;

    switch (addr) {
    case R_DSADDR:
        return s->dsaddr;
    case R_BLKATTR:
        return s->blkattr;
    case R_CMDARG:
        return s->cmdarg;
    case R_XFERTYP:
        return s->xfertyp;
    case R_CMDRSP0 ... R_CMDRSP0 + 0xc:
        return s->cmdrsp[(addr - R_CMDRSP0) / 4];
    case R_DATPORT:
        if (s->xfer != XFER_READ || s->paused) {
            return 0;
        }
        val = ldl_le_p(s->fifo + s->fifo_pos);
        s->fifo_pos += 4;
        if (s->fifo_pos >= usdhc_blksize(s)) {
            usdhc_pio_block_done(s);
        }
        return val;
    case R_PRSSTAT:
        return usdhc_prsstat(s);
    case R_PROCTL:
        return s->proctl;
    case R_SYSCTL:
        return s->sysctl;
    case R_IRQSTAT:
        return s->irqstat;
    case R_IRQSTATEN:
        return s->irqstaten;
    case R_IRQSIGEN:
        return s->irqsigen;
    case R_HTCAPBLT:
        return 0x07f3b407;
    case R_WML:
        return s->wml;
    case R_MIX_CTRL:
        return s->mix_ctrl;
    case R_DLLSTS:
        return 0x3;                 /* delay lines locked */
    }
    return s->regs[addr / 4];
}

static void usdhc_write(void *opaque, hwaddr addr, uint64_t val,
                        unsigned size)
{
    IMXRTUSDHCState *s = opaque;

    switch (addr) {
    case R_DSADDR:
        s->dsaddr = val;
        break;
    case R_BLKATTR:
        s->blkattr = val;
        break;
    case R_CMDARG:
        s->cmdarg = val;
        break;
    case R_XFERTYP:
        /* Bits 15:0 moved to MIX_CTRL on uSDHC and are ignored here. */
        s->xfertyp = val & 0x3ffb0000;
        usdhc_send_command(s);
        break;
    case R_DATPORT:
        if (s->xfer != XFER_WRITE || s->paused) {
            break;
        }
        stl_le_p(s->fifo + s->fifo_pos, val);
        s->fifo_pos += 4;
        if (s->fifo_pos >= usdhc_blksize(s)) {
            sdbus_write_data(&s->sdbus, s->fifo, usdhc_blksize(s));
            usdhc_pio_block_done(s);
        }
        break;
    case R_PROCTL:
        s->proctl = val & ~PROCTL_CREQ;
        if ((val & PROCTL_CREQ) && s->xfer != XFER_NONE && s->paused) {
            usdhc_pio_next_block(s);
        }
        break;
    case R_SYSCTL:
        s->sysctl = val & ~SYSCTL_SELF_CLEAR;
        if (val & SYSCTL_RSTA) {
            usdhc_soft_reset(s, true);
        } else if (val & SYSCTL_RSTD) {
            usdhc_soft_reset(s, false);
        }
        break;
    case R_IRQSTAT:
        s->irqstat &= ~val;
        usdhc_update_irq(s);
        break;
    case R_IRQSTATEN:
        s->irqstaten = val;
        break;
    case R_IRQSIGEN:
        s->irqsigen = val;
        usdhc_update_irq(s);
        break;
    case R_WML:
        s->wml = val;
        break;
    case R_MIX_CTRL:
        s->mix_ctrl = val;
        break;
    case R_PRSSTAT:
    case R_HTCAPBLT:
    case R_CMDRSP0 ... R_CMDRSP0 + 0xc:
        break;
    default:
        s->regs[addr / 4] = val;
        break;
    }
}

static const MemoryRegionOps usdhc_ops = {
    .read = usdhc_read,
    .write = usdhc_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl = { .min_access_size = 4, .max_access_size = 4 },
};

static void imxrt_usdhc_reset(DeviceState *dev)
{
    usdhc_soft_reset(IMXRT_USDHC(dev), true);
}

static void imxrt_usdhc_realize(DeviceState *dev, Error **errp)
{
    IMXRTUSDHCState *s = IMXRT_USDHC(dev);

    s->data_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, usdhc_data_done, s);
}

static void imxrt_usdhc_init(Object *obj)
{
    IMXRTUSDHCState *s = IMXRT_USDHC(obj);
    SysBusDevice *sbd = SYS_BUS_DEVICE(obj);

    memory_region_init_io(&s->mr, obj, &usdhc_ops, s, "imxrt-usdhc",
                          sizeof(s->regs));
    sysbus_init_mmio(sbd, &s->mr);
    sysbus_init_irq(sbd, &s->irq);
    qbus_init(&s->sdbus, sizeof(s->sdbus), TYPE_SD_BUS, DEVICE(obj),
              "sd-bus");
}

static void imxrt_usdhc_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    device_class_set_legacy_reset(dc, imxrt_usdhc_reset);
    dc->realize = imxrt_usdhc_realize;
}

static const TypeInfo imxrt_usdhc_info = {
    .name          = TYPE_IMXRT_USDHC,
    .parent        = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(IMXRTUSDHCState),
    .instance_init = imxrt_usdhc_init,
    .class_init    = imxrt_usdhc_class_init,
};

static void imxrt_usdhc_register_types(void)
{
    type_register_static(&imxrt_usdhc_info);
}

type_init(imxrt_usdhc_register_types)
