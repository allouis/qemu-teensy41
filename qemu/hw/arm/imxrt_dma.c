/*
 * i.MX RT1062 eDMA controller and DMAMUX
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * 32 channels with the usual transfer control descriptors. Peripheral
 * models request service with imxrt_dma_request(), naming their DMAMUX
 * source; software can start channels through SSRT or TCD.CSR[START].
 * Channel linking, scatter-gather and address modulo are not implemented.
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "system/address-spaces.h"
#include "hw/core/irq.h"
#include "hw/arm/imxrt1062.h"

#define R_CR        0x00
#define R_ES        0x04
#define R_ERQ       0x0c
#define R_EEI       0x14
#define R_CEEI      0x18    /* byte-wide set/clear registers 0x18..0x1f */
#define R_SEEI      0x19
#define R_CERQ      0x1a
#define R_SERQ      0x1b
#define R_CDNE      0x1c
#define R_SSRT      0x1d
#define R_CERR      0x1e
#define R_CINT      0x1f
#define R_INT       0x24
#define R_ERR       0x2c
#define R_HRS       0x34
#define R_EARS      0x44
#define R_DCHPRI    0x100
#define R_TCD       0x1000

#define CR_EMLM         (1u << 7)

#define CSR_START       (1u << 0)
#define CSR_INTMAJOR    (1u << 1)
#define CSR_INTHALF     (1u << 2)
#define CSR_DREQ        (1u << 3)
#define CSR_ESG         (1u << 4)
#define CSR_MAJORELINK  (1u << 5)
#define CSR_ACTIVE      (1u << 6)
#define CSR_DONE        (1u << 7)

#define MUX_ENBL        (1u << 31)

static void dma_update_irq(IMXRTDMAState *s)
{
    for (int i = 0; i < 16; i++) {
        qemu_set_irq(s->irq[i], (s->intr & (0x10001u << i)) != 0);
    }
}

static uint32_t dma_nbytes(IMXRTDMAState *s, IMXRTDMATcd *t)
{
    if ((s->cr & CR_EMLM) && (t->nbytes & 0xc0000000)) {
        return extract32(t->nbytes, 0, 10);
    }
    return (s->cr & CR_EMLM) ? extract32(t->nbytes, 0, 30) : t->nbytes;
}

/* Run one minor loop of a channel. */
static void dma_minor_loop(IMXRTDMAState *s, int ch)
{
    IMXRTDMATcd *t = &s->tcd[ch];
    uint32_t ssize = 1u << MIN(extract32(t->attr, 8, 3), 3);
    uint32_t dsize = 1u << MIN(extract32(t->attr, 0, 3), 3);
    uint32_t nbytes = dma_nbytes(s, t);
    uint8_t buf[64];

    t->csr &= ~(CSR_START | CSR_DONE);
    while (nbytes) {
        uint32_t chunk = MIN(nbytes, sizeof(buf));

        chunk -= chunk % MAX(ssize, dsize);
        if (!chunk) {
            break;
        }
        for (uint32_t i = 0; i < chunk; i += ssize) {
            address_space_read(&address_space_memory, t->saddr,
                               MEMTXATTRS_UNSPECIFIED, buf + i, ssize);
            t->saddr += (int16_t)t->soff;
        }
        for (uint32_t i = 0; i < chunk; i += dsize) {
            address_space_write(&address_space_memory, t->daddr,
                                MEMTXATTRS_UNSPECIFIED, buf + i, dsize);
            t->daddr += (int16_t)t->doff;
        }
        nbytes -= chunk;
    }

    t->citer = (t->citer & 0x8000) | ((t->citer - 1) & 0x7fff);
    if ((t->citer & 0x7fff) == 0) {
        t->saddr += t->slast;
        t->daddr += t->dlastsga;
        t->citer = t->biter;
        t->csr |= CSR_DONE;
        if (t->csr & (CSR_ESG | CSR_MAJORELINK)) {
            qemu_log_mask(LOG_UNIMP, "imxrt-dma: channel %d uses "
                          "scatter-gather or linking\n", ch);
        }
        if (t->csr & CSR_DREQ) {
            s->erq &= ~(1u << ch);
        }
        if (t->csr & CSR_INTMAJOR) {
            s->intr |= 1u << ch;
        }
    } else if ((t->csr & CSR_INTHALF) &&
               (t->citer & 0x7fff) == (t->biter & 0x7fff) / 2) {
        s->intr |= 1u << ch;
    }
}

uint32_t imxrt_dma_request(IMXRTDMAState *s, int source, uint32_t count)
{
    uint32_t done = 0;

    for (int ch = 0; ch < IMXRT_DMA_CHANNELS; ch++) {
        if ((s->mux[ch] & MUX_ENBL) &&
            extract32(s->mux[ch], 0, 7) == source) {
            while (done < count && (s->erq & (1u << ch))) {
                dma_minor_loop(s, ch);
                done++;
            }
            dma_update_irq(s);
            break;
        }
    }
    return done;
}

static uint32_t *dma_bit_reg(IMXRTDMAState *s, hwaddr addr, bool *set)
{
    *set = addr & 1;
    switch (addr) {
    case R_CEEI: case R_SEEI:
        return &s->eei;
    case R_CERQ: case R_SERQ:
        return &s->erq;
    case R_CERR:
        *set = false;
        return &s->err;
    case R_CINT:
        *set = false;
        return &s->intr;
    }
    return NULL;
}

static void dma_write_byte_reg(IMXRTDMAState *s, hwaddr addr, uint8_t val)
{
    uint32_t mask = (val & 0x40) ? ~0u : 1u << (val & 0x1f);
    bool set;
    uint32_t *reg = dma_bit_reg(s, addr, &set);

    if (val & 0x80) {       /* NOP */
        return;
    }
    if (reg) {
        *reg = set ? *reg | mask : *reg & ~mask;
    } else if (addr == R_CDNE) {
        for (int ch = 0; ch < IMXRT_DMA_CHANNELS; ch++) {
            if (mask & (1u << ch)) {
                s->tcd[ch].csr &= ~CSR_DONE;
            }
        }
    } else if (addr == R_SSRT) {
        for (int ch = 0; ch < IMXRT_DMA_CHANNELS; ch++) {
            if (mask & (1u << ch)) {
                dma_minor_loop(s, ch);
            }
        }
    }
}

static uint64_t dma_tcd_read(IMXRTDMATcd *t, hwaddr off, unsigned size)
{
    switch (off & ~3) {
    case 0x00:
        return t->saddr;
    case 0x04:
        return (off & 2) ? t->attr : size == 4 ? t->soff | t->attr << 16
                                               : t->soff;
    case 0x08:
        return t->nbytes;
    case 0x0c:
        return t->slast;
    case 0x10:
        return t->daddr;
    case 0x14:
        return (off & 2) ? t->citer : size == 4 ? t->doff | t->citer << 16
                                                : t->doff;
    case 0x18:
        return t->dlastsga;
    default:
        return (off & 2) ? t->biter : size == 4 ? t->csr | t->biter << 16
                                                : t->csr;
    }
}

static void dma_tcd_write(IMXRTDMATcd *t, hwaddr off, uint32_t val,
                          unsigned size)
{
    uint16_t lo = val, hi = val >> 16;
    bool both = size == 4;

    switch (off & ~3) {
    case 0x00:
        t->saddr = val;
        break;
    case 0x04:
        if (off & 2) {
            t->attr = lo;
        } else {
            t->soff = lo;
            t->attr = both ? hi : t->attr;
        }
        break;
    case 0x08:
        t->nbytes = val;
        break;
    case 0x0c:
        t->slast = val;
        break;
    case 0x10:
        t->daddr = val;
        break;
    case 0x14:
        if (off & 2) {
            t->citer = lo;
        } else {
            t->doff = lo;
            t->citer = both ? hi : t->citer;
        }
        break;
    case 0x18:
        t->dlastsga = val;
        break;
    default:
        if (off & 2) {
            t->biter = lo;
        } else {
            t->csr = lo & ~CSR_ACTIVE;
            t->biter = both ? hi : t->biter;
        }
        break;
    }
}

static uint64_t dma_read(void *opaque, hwaddr addr, unsigned size)
{
    IMXRTDMAState *s = opaque;

    if (addr >= R_TCD) {
        int ch = (addr - R_TCD) / 32;

        return ch < IMXRT_DMA_CHANNELS ?
               dma_tcd_read(&s->tcd[ch], addr & 0x1f, size) : 0;
    }
    if (addr >= R_DCHPRI && addr < R_DCHPRI + IMXRT_DMA_CHANNELS) {
        uint32_t val = 0;

        for (unsigned i = 0; i < size; i++) {
            val |= s->dchpri[addr - R_DCHPRI + i] << (i * 8);
        }
        return val;
    }
    switch (addr) {
    case R_CR:
        return s->cr;
    case R_ERQ:
        return s->erq;
    case R_EEI:
        return s->eei;
    case R_INT:
        return s->intr;
    case R_ERR:
        return s->err;
    }
    return 0;
}

static void dma_write(void *opaque, hwaddr addr, uint64_t val, unsigned size)
{
    IMXRTDMAState *s = opaque;

    if (addr >= R_TCD) {
        int ch = (addr - R_TCD) / 32;

        if (ch < IMXRT_DMA_CHANNELS) {
            dma_tcd_write(&s->tcd[ch], addr & 0x1f, val, size);
            if (s->tcd[ch].csr & CSR_START) {
                dma_minor_loop(s, ch);
            }
        }
    } else if (addr >= R_DCHPRI && addr < R_DCHPRI + IMXRT_DMA_CHANNELS) {
        for (unsigned i = 0; i < size; i++) {
            s->dchpri[addr - R_DCHPRI + i] = val >> (i * 8);
        }
    } else if (addr >= R_CEEI && addr <= R_CINT) {
        for (unsigned i = 0; i < size && addr + i <= R_CINT; i++) {
            dma_write_byte_reg(s, addr + i, val >> (i * 8));
        }
    } else {
        switch (addr) {
        case R_CR:
            s->cr = val;
            break;
        case R_ERQ:
            s->erq = val;
            break;
        case R_EEI:
            s->eei = val;
            break;
        case R_INT:
            s->intr &= ~val;
            break;
        case R_ERR:
            s->err &= ~val;
            break;
        }
    }
    dma_update_irq(s);
}

static const MemoryRegionOps dma_ops = {
    .read = dma_read,
    .write = dma_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    /* LDRD/STRD arrive as one 8-byte access; let the core split them. */
    .valid = { .min_access_size = 1, .max_access_size = 8 },
    .impl = { .min_access_size = 1, .max_access_size = 4 },
};

static uint64_t dmamux_read(void *opaque, hwaddr addr, unsigned size)
{
    IMXRTDMAState *s = opaque;

    return s->mux[addr / 4];
}

static void dmamux_write(void *opaque, hwaddr addr, uint64_t val,
                         unsigned size)
{
    IMXRTDMAState *s = opaque;

    s->mux[addr / 4] = val;
}

static const MemoryRegionOps dmamux_ops = {
    .read = dmamux_read,
    .write = dmamux_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 8 },
    .impl = { .min_access_size = 4, .max_access_size = 4 },
};

static void imxrt_dma_reset(DeviceState *dev)
{
    IMXRTDMAState *s = IMXRT_DMA(dev);

    s->cr = 0x400;
    s->erq = s->eei = s->intr = s->err = 0;
    memset(s->tcd, 0, sizeof(s->tcd));
    memset(s->mux, 0, sizeof(s->mux));
    memset(s->dchpri, 0, sizeof(s->dchpri));
    dma_update_irq(s);
}

static void imxrt_dma_init(Object *obj)
{
    IMXRTDMAState *s = IMXRT_DMA(obj);
    SysBusDevice *sbd = SYS_BUS_DEVICE(obj);

    memory_region_init_io(&s->mr, obj, &dma_ops, s, "imxrt-dma", 0x1400);
    memory_region_init_io(&s->mux_mr, obj, &dmamux_ops, s, "imxrt-dmamux",
                          IMXRT_DMA_CHANNELS * 4);
    sysbus_init_mmio(sbd, &s->mr);
    sysbus_init_mmio(sbd, &s->mux_mr);
    for (int i = 0; i < 16; i++) {
        sysbus_init_irq(sbd, &s->irq[i]);
    }
}

static void imxrt_dma_class_init(ObjectClass *klass, const void *data)
{
    device_class_set_legacy_reset(DEVICE_CLASS(klass), imxrt_dma_reset);
}

static const TypeInfo imxrt_dma_info = {
    .name          = TYPE_IMXRT_DMA,
    .parent        = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(IMXRTDMAState),
    .instance_init = imxrt_dma_init,
    .class_init    = imxrt_dma_class_init,
};

static void imxrt_dma_register_types(void)
{
    type_register_static(&imxrt_dma_info);
}

type_init(imxrt_dma_register_types)
