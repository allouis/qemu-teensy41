/*
 * i.MX RT1062 FlexSPI controller with an optional serial NOR flash
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * Memory-mapped (AHB) reads are served directly by the flash memory region
 * owned by the board. This model handles IP commands: it interprets the
 * selected LUT sequence far enough to recognise the standard SPI NOR
 * commands for status, identification, read, program and erase, which all
 * complete instantly.
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "system/memory.h"
#include "hw/arm/imxrt1062.h"

#define FSPI_MCR0       0x00
#define FSPI_INTR       0x14
#define FSPI_IPCR0      0xa0
#define FSPI_IPCR1      0xa4
#define FSPI_IPCMD      0xb0
#define FSPI_IPRXFCR    0xb8
#define FSPI_IPTXFCR    0xbc
#define FSPI_STS0       0xe0
#define FSPI_STS2       0xe8
#define FSPI_IPRXFSTS   0xf0
#define FSPI_IPTXFSTS   0xf4
#define FSPI_RFDR       0x100
#define FSPI_TFDR       0x180
#define FSPI_LUT        0x200

#define INTR_IPCMDDONE  (1 << 0)
#define INTR_IPRXWA     (1 << 5)
#define INTR_IPTXWE     (1 << 6)

#define LUT_CMD_SDR     0x01
#define LUT_WRITE_SDR   0x08
#define LUT_READ_SDR    0x09

static void flexspi_flash_changed(IMXRTFlexSPIState *s, uint32_t addr,
                                  uint32_t len)
{
    memory_region_set_dirty(s->flash, addr, len);
}

static void flexspi_erase(IMXRTFlexSPIState *s, uint32_t addr, uint32_t len)
{
    uint8_t *flash = memory_region_get_ram_ptr(s->flash);
    uint32_t size = memory_region_size(s->flash);

    addr &= ~(len - 1);
    if (addr >= size) {
        return;
    }
    len = MIN(len, size - addr);
    memset(flash + addr, 0xff, len);
    flexspi_flash_changed(s, addr, len);
}

static void flexspi_program(IMXRTFlexSPIState *s)
{
    uint8_t *flash = memory_region_get_ram_ptr(s->flash);
    uint32_t size = memory_region_size(s->flash);
    uint32_t addr = s->regs[FSPI_IPCR0 / 4];

    for (uint32_t i = 0; i < s->data_len; i++) {
        if (addr + i < size) {
            flash[addr + i] &= s->data[i];      /* NOR: bits only clear */
        }
    }
    if (addr < size) {
        flexspi_flash_changed(s, addr, MIN(s->data_len, size - addr));
    }
}

static void flexspi_fill_rx(IMXRTFlexSPIState *s, uint8_t cmd, uint32_t len)
{
    static const uint8_t jedec_id[3] = { 0xef, 0x40, 0x17 }; /* W25Q64 */
    uint32_t addr = s->regs[FSPI_IPCR0 / 4];
    uint8_t *rx = (uint8_t *)&s->regs[FSPI_RFDR / 4];

    len = MIN(len, 0x80);
    memset(rx, s->flash ? 0x00 : 0xff, 0x80);
    s->rx_len = len;
    if (!s->flash) {
        return;
    }
    switch (cmd) {
    case 0x9f:                  /* read JEDEC id */
        memcpy(rx, jedec_id, MIN(len, sizeof(jedec_id)));
        break;
    case 0x35:                  /* read status register 2: quad enabled */
        rx[0] = 0x02;
        break;
    case 0x03: case 0x0b: case 0x6b: case 0xeb: /* read data */
        if (addr < memory_region_size(s->flash)) {
            len = MIN(len, memory_region_size(s->flash) - addr);
            memcpy(rx, (uint8_t *)memory_region_get_ram_ptr(s->flash) + addr,
                   len);
        }
        break;
    default:                    /* status and anything else: idle, zero */
        break;
    }
}

static void flexspi_finish(IMXRTFlexSPIState *s)
{
    if (s->flash && (s->cmd == 0x02 || s->cmd == 0x32)) {
        flexspi_program(s);
    }
    s->writing = false;
    s->regs[FSPI_INTR / 4] |= INTR_IPCMDDONE;
}

static void flexspi_trigger(IMXRTFlexSPIState *s)
{
    uint32_t ipcr1 = s->regs[FSPI_IPCR1 / 4];
    uint32_t seq = extract32(ipcr1, 16, 4);
    uint32_t datsz = extract32(ipcr1, 0, 16);
    uint32_t addr = s->regs[FSPI_IPCR0 / 4];
    bool have_cmd = false;

    s->cmd = 0;
    s->writing = false;
    for (int i = 0; i < 8; i++) {
        uint32_t word = s->regs[FSPI_LUT / 4 + seq * 4 + i / 2];
        uint16_t instr = extract32(word, (i & 1) * 16, 16);
        uint8_t opcode = instr >> 10;

        if (opcode == 0) {
            break;
        }
        if (opcode == LUT_CMD_SDR && !have_cmd) {
            s->cmd = instr & 0xff;
            have_cmd = true;
        } else if (opcode == LUT_READ_SDR) {
            flexspi_fill_rx(s, s->cmd, datsz ? datsz : (instr & 0xff));
            s->regs[FSPI_INTR / 4] |= INTR_IPRXWA;
        } else if (opcode == LUT_WRITE_SDR && datsz) {
            s->writing = true;
            s->data_len = 0;
            s->data_want = MIN(datsz, sizeof(s->data));
        }
    }

    if (s->flash) {
        switch (s->cmd) {
        case 0x20:
            flexspi_erase(s, addr, 4096);
            break;
        case 0x52:
            flexspi_erase(s, addr, 32768);
            break;
        case 0xd8:
            flexspi_erase(s, addr, 65536);
            break;
        case 0x60: case 0xc7:
            flexspi_erase(s, 0, memory_region_size(s->flash));
            break;
        }
    }
    if (!s->writing) {
        flexspi_finish(s);
    }
}

/* The guest acknowledges IPTXWE to push one watermark's worth of data. */
static void flexspi_tx_push(IMXRTFlexSPIState *s)
{
    uint32_t water = (extract32(s->regs[FSPI_IPTXFCR / 4], 2, 4) + 1) * 8;
    uint32_t n = MIN(water, s->data_want - s->data_len);

    memcpy(s->data + s->data_len, &s->regs[FSPI_TFDR / 4], n);
    s->data_len += n;
    if (s->data_len >= s->data_want) {
        flexspi_finish(s);
    }
}

static uint64_t flexspi_read(void *opaque, hwaddr addr, unsigned size)
{
    IMXRTFlexSPIState *s = opaque;
    uint32_t val = s->regs[addr / 4];

    switch (addr & ~3) {
    case FSPI_INTR:
        val |= INTR_IPTXWE;             /* always room in the TX FIFO */
        break;
    case FSPI_STS0:
        val = 0x3;                      /* sequencer and arbiter idle */
        break;
    case FSPI_STS2:
        val = 0x00030003;               /* DLLs locked */
        break;
    case FSPI_IPRXFSTS:
        val = DIV_ROUND_UP(s->rx_len, 8);
        break;
    case FSPI_IPTXFSTS:
        val = 0;
        break;
    }
    return extract32(val, (addr & 3) * 8, size * 8);
}

static void flexspi_write(void *opaque, hwaddr addr, uint64_t val,
                          unsigned size)
{
    IMXRTFlexSPIState *s = opaque;
    uint32_t *reg = &s->regs[addr / 4];

    if (size != 4) {
        /* Byte-wise FIFO fills, e.g. memcpy() into TFDR */
        *reg = deposit32(*reg, (addr & 3) * 8, size * 8, val);
        return;
    }
    switch (addr) {
    case FSPI_MCR0:
        *reg = val & ~1u;               /* SWRESET clears itself */
        break;
    case FSPI_INTR:
        *reg &= ~val;
        if ((val & INTR_IPTXWE) && s->writing) {
            flexspi_tx_push(s);
        }
        break;
    case FSPI_IPCMD:
        if (val & 1) {
            flexspi_trigger(s);
        }
        break;
    case FSPI_IPRXFCR:
        *reg = val & ~1u;
        if (val & 1) {
            s->rx_len = 0;
        }
        break;
    case FSPI_IPTXFCR:
        *reg = val & ~1u;
        break;
    default:
        *reg = val;
        break;
    }
}

static const MemoryRegionOps flexspi_ops = {
    .read = flexspi_read,
    .write = flexspi_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 1, .max_access_size = 8 },
    .impl = { .min_access_size = 1, .max_access_size = 4 },
};

static void imxrt_flexspi_reset(DeviceState *dev)
{
    IMXRTFlexSPIState *s = IMXRT_FLEXSPI(dev);

    memset(s->regs, 0, sizeof(s->regs));
    s->regs[FSPI_MCR0 / 4] = 0xffff80c2;
    s->writing = false;
    s->rx_len = 0;
}

static void imxrt_flexspi_init(Object *obj)
{
    IMXRTFlexSPIState *s = IMXRT_FLEXSPI(obj);

    memory_region_init_io(&s->mr, obj, &flexspi_ops, s, "imxrt-flexspi",
                          0x4000);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->mr);
}

static void imxrt_flexspi_class_init(ObjectClass *klass, const void *data)
{
    device_class_set_legacy_reset(DEVICE_CLASS(klass), imxrt_flexspi_reset);
}

static const TypeInfo imxrt_flexspi_info = {
    .name          = TYPE_IMXRT_FLEXSPI,
    .parent        = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(IMXRTFlexSPIState),
    .instance_init = imxrt_flexspi_init,
    .class_init    = imxrt_flexspi_class_init,
};

static void imxrt_flexspi_register_types(void)
{
    type_register_static(&imxrt_flexspi_info);
}

type_init(imxrt_flexspi_register_types)
