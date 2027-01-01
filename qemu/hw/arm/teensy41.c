/*
 * PJRC Teensy 4.1 (NXP i.MX RT1062, Cortex-M7)
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * Board model. The firmware image is loaded into the FlexSPI NOR flash
 * window and started the way the SoC boot ROM would: by reading the
 * Image Vector Table at flash offset 0x1000 and jumping to its entry.
 */

#include "qemu/osdep.h"
#include "qemu/units.h"
#include "qemu/log.h"
#include "qemu/error-report.h"
#include "qapi/error.h"
#include "hw/core/boards.h"
#include "hw/core/loader.h"
#include "hw/core/qdev-properties.h"
#include "hw/core/qdev-clock.h"
#include "hw/core/sysbus.h"
#include "hw/core/or-irq.h"
#include "hw/arm/armv7m.h"
#include "hw/arm/boot.h"
#include "hw/arm/imxrt1062.h"
#include "hw/misc/led.h"
#include "hw/sd/sd.h"
#include "system/blockdev.h"
#include "system/block-backend.h"
#include "qemu/timer.h"
#include "system/address-spaces.h"
#include "system/reset.h"
#include "system/system.h"
#include "elf.h"
#include "target/arm/cpu.h"

#define TYPE_TEENSY41_MACHINE MACHINE_TYPE_NAME("teensy41")
OBJECT_DECLARE_SIMPLE_TYPE(Teensy41State, TEENSY41_MACHINE)

#define ITCM_BASE       0x00000000
#define ROM_BASE        0x00200000
#define DTCM_BASE       0x20000000
#define OCRAM_BASE      0x20200000
#define AIPS_BASE       0x40000000
#define AIPS_SIZE       (4 * MiB)
#define FASTGPIO_BASE   0x42000000
#define FASTGPIO_SIZE   (64 * KiB)
#define FLASH_BASE      0x60000000
#define FLASH_SIZE      (8 * MiB)
#define IVT_OFFSET      0x1000
#define IVT_HEADER      0x432000D1  /* tag 0xD1, length 0x0020, version 0x43 */

#define CPU_HZ          600000000
#define SYSTICK_REF_HZ  100000      /* SysTick external reference: 100 kHz */

/*
 * Fallback for peripherals without a model yet. Registers read back the
 * last value written, and the first access to each one is logged with
 * -d unimp so missing models are easy to spot.
 */
typedef struct RegBank {
    MemoryRegion mr;
    const char *name;
    hwaddr base;
    uint32_t *regs;
    unsigned long *seen;
} RegBank;

struct Teensy41State {
    MachineState parent_obj;

    ARMv7MState armv7m;
    MemoryRegion itcm, dtcm, ocram, flash, rom;
    RegBank aips, fastgpio;
    Clock *cpuclk, *refclk;

    IMXRTCCMState ccm;
    IMXRTGPIOState gpio[9];
    OrIRQState fastgpio_irq;
    IMXRTLPUARTState lpuart[8];
    IMXRTPITState pit;
    IMXRTOCOTPState ocotp;
    IMXRTSNVSState snvs;
    IMXRTFlexSPIState flexspi[2];
    IMXRTADCState adc[2];
    IMXRTUSBState usb;
    IMXRTUSDHCState usdhc;
    MemoryRegion mpu;
    uint32_t mpu_rnr, mpu_rasr[16];
    bool mpu_guards;
    IMXRTDMAState dma;
    IMXRTSAIState sai1;

    MemoryRegion dwt;
    uint32_t dwt_ctrl;
    uint32_t dwt_cyccnt_offset;
};

static const hwaddr gpio_base[9] = {
    0x401b8000, 0x401bc000, 0x401c0000, 0x401c4000, 0x400c0000,
    0x42000000, 0x42004000, 0x42008000, 0x4200c000,
};

/* LPUART instance (1-8) behind Arduino Serial1..Serial8, in that order */
static const uint8_t serial_lpuart[8] = { 6, 4, 2, 3, 8, 1, 7, 5 };

#define IRQ_LPUART1     20
#define IRQ_GPIO1_LOW   80
#define IRQ_USDHC1      110
#define IRQ_DMA_CH0     0
#define IRQ_SAI1        56
#define DMAMUX_SAI1_RX   19
#define DMAMUX_SAI1_TX   20
#define IRQ_USB1        113
#define IRQ_PIT         122
#define IRQ_GPIO6789    157

/*
 * Data Watchpoint and Trace unit: only the cycle counter, which the
 * Teensy core uses for microsecond timing. It advances with virtual time
 * at the core clock rate currently programmed into the CCM.
 */
#define DWT_BASE        0xe0001000
#define DWT_CTRL        0x0
#define DWT_CYCCNT      0x4

#ifdef __EMSCRIPTEN__
/*
 * Reading a clock means a call out to JavaScript, and firmware can read the
 * cycle counter hundreds of thousands of times a second. The main loop
 * publishes the time it last saw; that is at most a few tens of microseconds
 * old, which is good enough here.
 */
extern int64_t qemu_emscripten_now;

static int64_t dwt_clock_ns(void)
{
    static int64_t offset, last;
    int64_t now;

    if (!offset) {
        offset = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) - get_clock();
    }
    now = qemu_emscripten_now + offset;
    if (now < last) {
        now = last;
    }
    return last = now;
}
#else
#define dwt_clock_ns()  qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL)
#endif

static uint32_t dwt_cycles(Teensy41State *s)
{
    return muldiv64(dwt_clock_ns(),
                    imxrt_ccm_get_hz(&s->ccm, IMXRT_CLK_CPU),
                    NANOSECONDS_PER_SECOND);
}

static uint64_t dwt_read(void *opaque, hwaddr addr, unsigned size)
{
    Teensy41State *s = opaque;

    switch (addr) {
    case DWT_CTRL:
        return 0x40000000 | (s->dwt_ctrl & 1);
    case DWT_CYCCNT:
        return dwt_cycles(s) - s->dwt_cyccnt_offset;
    }
    return 0;
}

static void dwt_write(void *opaque, hwaddr addr, uint64_t val, unsigned size)
{
    Teensy41State *s = opaque;

    switch (addr) {
    case DWT_CTRL:
        s->dwt_ctrl = val;
        break;
    case DWT_CYCCNT:
        s->dwt_cyccnt_offset = dwt_cycles(s) - (uint32_t)val;
        break;
    }
}

static const MemoryRegionOps dwt_ops = {
    .read = dwt_read,
    .write = dwt_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl = { .min_access_size = 4, .max_access_size = 4 },
};

static uint64_t regbank_read(void *opaque, hwaddr addr, unsigned size)
{
    RegBank *b = opaque;
    uint64_t val = extract32(b->regs[addr >> 2], (addr & 3) * 8, size * 8);

    if (!test_and_set_bit(addr >> 2, b->seen)) {
        qemu_log_mask(LOG_UNIMP, "%s: unimplemented read  0x%08" HWADDR_PRIx
                      " -> 0x%" PRIx64 "\n", b->name, b->base + addr, val);
    }
    return val;
}

static void regbank_write(void *opaque, hwaddr addr, uint64_t val,
                          unsigned size)
{
    RegBank *b = opaque;

    if (!test_and_set_bit(addr >> 2, b->seen)) {
        qemu_log_mask(LOG_UNIMP, "%s: unimplemented write 0x%08" HWADDR_PRIx
                      " <- 0x%" PRIx64 "\n", b->name, b->base + addr, val);
    }
    b->regs[addr >> 2] = deposit32(b->regs[addr >> 2], (addr & 3) * 8,
                                   size * 8, val);
}

static const MemoryRegionOps regbank_ops = {
    .read = regbank_read,
    .write = regbank_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    /* LDRD/STRD arrive as one 8-byte access; let the core split them. */
    .valid = { .min_access_size = 1, .max_access_size = 8 },
    .impl = { .min_access_size = 1, .max_access_size = 4 },
};

static void regbank_init(RegBank *b, Object *owner, MemoryRegion *sysmem,
                         const char *name, hwaddr base, uint64_t size)
{
    b->name = name;
    b->base = base;
    b->regs = g_new0(uint32_t, size / 4);
    b->seen = bitmap_new(size / 4);
    memory_region_init_io(&b->mr, owner, &regbank_ops, b, name, size);
    /* Lowest priority: real device models map on top of this. */
    memory_region_add_subregion_overlap(sysmem, base, &b->mr, -1);
}

static void teensy41_load_firmware(const char *filename)
{
    AddressSpace *as = &address_space_memory;
    ssize_t r;

    if (!filename) {
        return;
    }
    if (g_str_has_suffix(filename, ".hex")) {
        hwaddr entry;
        r = load_targphys_hex_as(filename, &entry, as);
    } else {
        r = load_elf_as(filename, NULL, NULL, NULL, NULL, NULL, NULL, NULL,
                        ELFDATA2LSB, EM_ARM, 1, 0, as);
        if (r == ELF_LOAD_NOT_ELF) {
            r = load_image_targphys(filename, FLASH_BASE, FLASH_SIZE, NULL);
        }
    }
    if (r < 0) {
        error_report("could not load firmware image '%s'", filename);
        exit(1);
    }
}

static bool teensy41_read_ivt(uint32_t *ivt)
{
    AddressSpace *as = &address_space_memory;
    hwaddr addr = FLASH_BASE + IVT_OFFSET;
    /* On the first reset the ROM blobs are not in guest memory yet. */
    void *rom = rom_ptr_for_as(as, addr, 8 * sizeof(uint32_t));

    if (rom) {
        memcpy(ivt, rom, 8 * sizeof(uint32_t));
    } else if (address_space_read(as, addr, MEMTXATTRS_UNSPECIFIED, ivt,
                                  8 * sizeof(uint32_t)) != MEMTX_OK) {
        return false;
    }
    for (int i = 0; i < 8; i++) {
        ivt[i] = le32_to_cpu(ivt[i]);
    }
    return ivt[0] == IVT_HEADER;
}

/* Stand in for the boot ROM: enter the image through its IVT. */
static void teensy41_cpu_reset(void *opaque)
{
    Teensy41State *s = opaque;
    ARMCPU *cpu = s->armv7m.cpu;
    CPUARMState *env = &cpu->env;
    uint32_t ivt[8];

    cpu_reset(CPU(cpu));

    if (!teensy41_read_ivt(ivt)) {
        if (MACHINE(s)->kernel_filename) {
            error_report("teensy41: no Image Vector Table at 0x%08x",
                         FLASH_BASE + IVT_OFFSET);
        }
        return;
    }
    /* The ROM runs with its stack in OCRAM; images set up their own. */
    env->regs[13] = OCRAM_BASE + 0x2000;
    env->regs[15] = ivt[1] & ~1u;
    env->thumb = true;
}

/*
 * MPU regions smaller than a page force QEMU to treat the whole page as a
 * special case: code in it is retranslated one instruction at a time on
 * every execution and data accesses never use the fast path. The Teensy
 * core programs two such regions, 32-byte no-access traps for NULL
 * pointers and stack overflow, and the NULL trap shares a page with the
 * start of the firmware's RAM code. Unless mpu-guards=on, those regions
 * are left disabled; the guest still reads back what it wrote.
 */
#define MPU_BASE        0xe000ed98
#define MPU_SIZE        0x28
#define NVIC_MPU_RNR    0xd98
#define MPU_RASR_ENABLE 1u
#define MPU_SMALLEST    9       /* RASR.SIZE of a 1 KiB region */

static MemoryRegion *teensy41_nvic_mr(Teensy41State *s)
{
    return sysbus_mmio_get_region(SYS_BUS_DEVICE(&s->armv7m.nvic), 0);
}

static bool mpu_is_rasr(hwaddr addr)
{
    return addr >= 8 && (addr & 7) == 0;
}

static bool mpu_region_dropped(Teensy41State *s, uint32_t rasr)
{
    return !s->mpu_guards && (rasr & MPU_RASR_ENABLE) &&
           extract32(rasr, 1, 5) < MPU_SMALLEST;
}

static MemTxResult mpu_read(void *opaque, hwaddr addr, uint64_t *data,
                            unsigned size, MemTxAttrs attrs)
{
    Teensy41State *s = opaque;
    MemTxResult r;

    r = memory_region_dispatch_read(teensy41_nvic_mr(s), NVIC_MPU_RNR + addr,
                                    data, MO_32, attrs);
    if (r == MEMTX_OK && mpu_is_rasr(addr)) {
        uint32_t shadow = s->mpu_rasr[s->mpu_rnr];

        if (mpu_region_dropped(s, shadow)) {
            *data = shadow;
        }
    }
    return r;
}

static MemTxResult mpu_write(void *opaque, hwaddr addr, uint64_t data,
                             unsigned size, MemTxAttrs attrs)
{
    Teensy41State *s = opaque;

    if (addr == 0) {
        s->mpu_rnr = data & 0xf;
    } else if (mpu_is_rasr(addr)) {
        s->mpu_rasr[s->mpu_rnr] = data;
        if (mpu_region_dropped(s, data)) {
            data &= ~MPU_RASR_ENABLE;
        }
    } else if (data & 0x10) {           /* RBAR.VALID selects the region */
        s->mpu_rnr = data & 0xf;
    }
    return memory_region_dispatch_write(teensy41_nvic_mr(s),
                                        NVIC_MPU_RNR + addr, data, MO_32,
                                        attrs);
}

static const MemoryRegionOps mpu_ops = {
    .read_with_attrs = mpu_read,
    .write_with_attrs = mpu_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

static bool teensy41_get_mpu_guards(Object *obj, Error **errp)
{
    return TEENSY41_MACHINE(obj)->mpu_guards;
}

static void teensy41_set_mpu_guards(Object *obj, bool value, Error **errp)
{
    TEENSY41_MACHINE(obj)->mpu_guards = value;
}

static void teensy41_create_soc(Teensy41State *s, DeviceState *armv7m)
{
    Object *obj = OBJECT(s);
    SysBusDevice *sbd;
    DeviceState *led, *card;
    DriveInfo *di;

    object_initialize_child(obj, "ccm", &s->ccm, TYPE_IMXRT_CCM);
    sbd = SYS_BUS_DEVICE(&s->ccm);
    sysbus_realize(sbd, &error_fatal);
    sysbus_mmio_map(sbd, 0, 0x400fc000);
    sysbus_mmio_map(sbd, 1, 0x400d8000);
    sysbus_mmio_map(sbd, 2, 0x40080000);

    object_initialize_child(obj, "ocotp", &s->ocotp, TYPE_IMXRT_OCOTP);
    sbd = SYS_BUS_DEVICE(&s->ocotp);
    sysbus_realize(sbd, &error_fatal);
    sysbus_mmio_map(sbd, 0, 0x401f4000);

    object_initialize_child(obj, "snvs", &s->snvs, TYPE_IMXRT_SNVS);
    sbd = SYS_BUS_DEVICE(&s->snvs);
    sysbus_realize(sbd, &error_fatal);
    sysbus_mmio_map(sbd, 0, 0x400d4000);

    object_initialize_child(obj, "pit", &s->pit, TYPE_IMXRT_PIT);
    s->pit.ccm = &s->ccm;
    sbd = SYS_BUS_DEVICE(&s->pit);
    sysbus_realize(sbd, &error_fatal);
    sysbus_mmio_map(sbd, 0, 0x40084000);
    sysbus_connect_irq(sbd, 0, qdev_get_gpio_in(armv7m, IRQ_PIT));

    /* Built-in microSD socket on uSDHC1; the card is -drive if=sd,... */
    object_initialize_child(obj, "dma", &s->dma, TYPE_IMXRT_DMA);
    sbd = SYS_BUS_DEVICE(&s->dma);
    sysbus_realize(sbd, &error_fatal);
    sysbus_mmio_map(sbd, 0, 0x400e8000);
    sysbus_mmio_map(sbd, 1, 0x400ec000);
    for (int i = 0; i < 16; i++) {
        sysbus_connect_irq(sbd, i, qdev_get_gpio_in(armv7m, IRQ_DMA_CH0 + i));
    }

    object_initialize_child(obj, "sai1", &s->sai1, TYPE_IMXRT_SAI);
    s->sai1.ccm = &s->ccm;
    s->sai1.clk = IMXRT_CLK_SAI1;
    s->sai1.dma = &s->dma;
    s->sai1.tx_source = DMAMUX_SAI1_TX;
    s->sai1.rx_source = DMAMUX_SAI1_RX;
    sbd = SYS_BUS_DEVICE(&s->sai1);
    sysbus_realize(sbd, &error_fatal);
    sysbus_mmio_map(sbd, 0, 0x40384000);
    sysbus_connect_irq(sbd, 0, qdev_get_gpio_in(armv7m, IRQ_SAI1));

    object_initialize_child(obj, "usdhc1", &s->usdhc, TYPE_IMXRT_USDHC);
    sbd = SYS_BUS_DEVICE(&s->usdhc);
    sysbus_realize(sbd, &error_fatal);
    sysbus_mmio_map(sbd, 0, 0x402c0000);
    sysbus_connect_irq(sbd, 0, qdev_get_gpio_in(armv7m, IRQ_USDHC1));
    di = drive_get(IF_SD, 0, 0);
    if (di) {
        card = qdev_new(TYPE_SD_CARD);
        qdev_prop_set_drive_err(card, "drive", blk_by_legacy_dinfo(di),
                                &error_fatal);
        qdev_realize_and_unref(card,
                               qdev_get_child_bus(DEVICE(&s->usdhc),
                                                  "sd-bus"),
                               &error_fatal);
    }

    if (MACHINE(s)->audiodev) {
        qdev_prop_set_string(DEVICE(&s->usb), "audiodev",
                             MACHINE(s)->audiodev);
    }
    sbd = SYS_BUS_DEVICE(&s->usb);
    sysbus_realize(sbd, &error_fatal);
    sysbus_mmio_map(sbd, 0, 0x402e0000);
    sysbus_mmio_map(sbd, 1, 0x400d9000);
    sysbus_connect_irq(sbd, 0, qdev_get_gpio_in(armv7m, IRQ_USB1));

    for (int i = 0; i < 2; i++) {
        g_autofree char *name = g_strdup_printf("adc%d", i + 1);

        object_initialize_child(obj, name, &s->adc[i], TYPE_IMXRT_ADC);
        sbd = SYS_BUS_DEVICE(&s->adc[i]);
        sysbus_realize(sbd, &error_fatal);
        sysbus_mmio_map(sbd, 0, i == 0 ? 0x400c4000 : 0x400c8000);
    }

    /* FlexSPI1 drives the program flash; nothing is fitted on FlexSPI2. */
    for (int i = 0; i < 2; i++) {
        g_autofree char *name = g_strdup_printf("flexspi%d", i + 1);

        object_initialize_child(obj, name, &s->flexspi[i],
                                TYPE_IMXRT_FLEXSPI);
        s->flexspi[i].flash = i == 0 ? &s->flash : NULL;
        sbd = SYS_BUS_DEVICE(&s->flexspi[i]);
        sysbus_realize(sbd, &error_fatal);
        sysbus_mmio_map(sbd, 0, i == 0 ? 0x402a8000 : 0x402a4000);
    }

    /* GPIO6-9 are the fast-access views and share one interrupt line. */
    object_initialize_child(obj, "fastgpio-irq", &s->fastgpio_irq,
                            TYPE_OR_IRQ);
    qdev_prop_set_uint16(DEVICE(&s->fastgpio_irq), "num-lines", 8);
    qdev_realize(DEVICE(&s->fastgpio_irq), NULL, &error_fatal);
    qdev_connect_gpio_out(DEVICE(&s->fastgpio_irq), 0,
                          qdev_get_gpio_in(armv7m, IRQ_GPIO6789));

    for (int i = 0; i < 9; i++) {
        g_autofree char *name = g_strdup_printf("gpio%d", i + 1);

        object_initialize_child(obj, name, &s->gpio[i], TYPE_IMXRT_GPIO);
        sbd = SYS_BUS_DEVICE(&s->gpio[i]);
        sysbus_realize(sbd, &error_fatal);
        sysbus_mmio_map(sbd, 0, gpio_base[i]);
        for (int n = 0; n < 2; n++) {
            qemu_irq irq = i < 5
                ? qdev_get_gpio_in(armv7m, IRQ_GPIO1_LOW + i * 2 + n)
                : qdev_get_gpio_in(DEVICE(&s->fastgpio_irq), (i - 5) * 2 + n);
            sysbus_connect_irq(sbd, n, irq);
        }
    }

    for (int i = 0; i < 8; i++) {
        int n = serial_lpuart[i];
        g_autofree char *name = g_strdup_printf("lpuart%d", n);
        IMXRTLPUARTState *uart = &s->lpuart[n - 1];

        object_initialize_child(obj, name, uart, TYPE_IMXRT_LPUART);
        qdev_prop_set_chr(DEVICE(uart), "chardev", serial_hd(i));
        sbd = SYS_BUS_DEVICE(uart);
        sysbus_realize(sbd, &error_fatal);
        sysbus_mmio_map(sbd, 0, 0x40184000 + (n - 1) * 0x4000);
        sysbus_connect_irq(sbd, 0,
                           qdev_get_gpio_in(armv7m, IRQ_LPUART1 + n - 1));
    }

    /* On-board LED: Arduino pin 13, pad B0_03, GPIO7 (or GPIO2) bit 3 */
    led = DEVICE(led_create_simple(obj, GPIO_POLARITY_ACTIVE_HIGH,
                                   LED_COLOR_ORANGE, "LED"));
    qdev_connect_gpio_out(DEVICE(&s->gpio[6]), 3, qdev_get_gpio_in(led, 0));
}

static void teensy41_init(MachineState *machine)
{
    Teensy41State *s = TEENSY41_MACHINE(machine);
    MemoryRegion *sysmem = get_system_memory();
    DeviceState *armv7m;

    s->cpuclk = clock_new(OBJECT(machine), "cpuclk");
    clock_set_hz(s->cpuclk, CPU_HZ);
    s->refclk = clock_new(OBJECT(machine), "refclk");
    clock_set_hz(s->refclk, SYSTICK_REF_HZ);

    /*
     * FlexRAM is 512K shared between ITCM and DTCM, with the split set by
     * IOMUXC_GPR17. Providing the full size for both covers every split.
     */
    memory_region_init_ram(&s->itcm, NULL, "teensy41.itcm", 512 * KiB,
                           &error_fatal);
    memory_region_add_subregion(sysmem, ITCM_BASE, &s->itcm);
    memory_region_init_ram(&s->dtcm, NULL, "teensy41.dtcm", 512 * KiB,
                           &error_fatal);
    memory_region_add_subregion(sysmem, DTCM_BASE, &s->dtcm);
    memory_region_init_ram(&s->ocram, NULL, "teensy41.ocram", 512 * KiB,
                           &error_fatal);
    memory_region_add_subregion(sysmem, OCRAM_BASE, &s->ocram);
    memory_region_init_rom(&s->rom, NULL, "teensy41.rom", 128 * KiB,
                           &error_fatal);
    memory_region_add_subregion(sysmem, ROM_BASE, &s->rom);
    memory_region_init_rom(&s->flash, NULL, "teensy41.flash", FLASH_SIZE,
                           &error_fatal);
    memory_region_add_subregion(sysmem, FLASH_BASE, &s->flash);
    /* Erased NOR flash reads as all ones. */
    memset(memory_region_get_ram_ptr(&s->flash), 0xff, FLASH_SIZE);
    /*
     * The top of the flash is not erased on a real board: it is write
     * protected and holds the factory recovery program, whose last sector
     * starts with a FlexSPI configuration block. Programs can tell a board
     * with blank top flash from a factory one, so put the block's tag there.
     */
    {
        static const uint8_t fcfb[8] = { 'F', 'C', 'F', 'B', 0, 0, 1, 'V' };
        memcpy((uint8_t *)memory_region_get_ram_ptr(&s->flash) +
               FLASH_SIZE - 4 * KiB, fcfb, sizeof(fcfb));
    }

    regbank_init(&s->aips, OBJECT(machine), sysmem, "imxrt.aips",
                 AIPS_BASE, AIPS_SIZE);
    regbank_init(&s->fastgpio, OBJECT(machine), sysmem, "imxrt.fastgpio",
                 FASTGPIO_BASE, FASTGPIO_SIZE);

    object_initialize_child(OBJECT(machine), "armv7m", &s->armv7m,
                            TYPE_ARMV7M);
    armv7m = DEVICE(&s->armv7m);
    qdev_prop_set_uint32(armv7m, "num-irq", 160);
    qdev_prop_set_uint8(armv7m, "num-prio-bits", 4);
    qdev_prop_set_string(armv7m, "cpu-type", machine->cpu_type);
    qdev_prop_set_uint32(armv7m, "mpu-ns-regions", 16);
    qdev_connect_clock_in(armv7m, "cpuclk", s->cpuclk);
    qdev_connect_clock_in(armv7m, "refclk", s->refclk);
    object_property_set_link(OBJECT(armv7m), "memory", OBJECT(sysmem),
                             &error_abort);
    sysbus_realize(SYS_BUS_DEVICE(armv7m), &error_fatal);

    memory_region_init_io(&s->dwt, OBJECT(machine), &dwt_ops, s,
                          "armv7m.dwt", 0x1000);
    /* The cycle counter is read very often and only needs the clock. */
    memory_region_enable_lockless_io(&s->dwt);
    memory_region_add_subregion_overlap(&s->armv7m.container, DWT_BASE,
                                        &s->dwt, 1);

    memory_region_init_io(&s->mpu, OBJECT(machine), &mpu_ops, s,
                          "armv7m.mpu-filter", MPU_SIZE);
    memory_region_add_subregion_overlap(&s->armv7m.container, MPU_BASE,
                                        &s->mpu, 1);

    teensy41_create_soc(s, armv7m);

    teensy41_load_firmware(machine->kernel_filename);
    qemu_register_reset(teensy41_cpu_reset, s);
}

static void teensy41_instance_init(Object *obj)
{
    Teensy41State *s = TEENSY41_MACHINE(obj);

    /*
     * Created here rather than in init so that its backends can be chosen
     * with machine options, e.g. -machine teensy41,usb-serial=<chardev id>
     */
    object_initialize_child(obj, "usb-otg1", &s->usb, TYPE_IMXRT_USB);
    object_property_add_alias(obj, "usb-serial", OBJECT(&s->usb), "chardev");
    object_property_add_alias(obj, "usb-serial1", OBJECT(&s->usb),
                              "chardev1");
    object_property_add_alias(obj, "usb-serial2", OBJECT(&s->usb),
                              "chardev2");
    object_property_add_alias(obj, "usb-midi", OBJECT(&s->usb),
                              "midi-chardev");
}

static void teensy41_class_init(ObjectClass *oc, const void *data)
{
    MachineClass *mc = MACHINE_CLASS(oc);
    static const char * const valid_cpu_types[] = {
        ARM_CPU_TYPE_NAME("cortex-m7"),
        NULL
    };

    mc->desc = "PJRC Teensy 4.1 (i.MX RT1062, Cortex-M7)";
    mc->init = teensy41_init;
    mc->default_cpu_type = ARM_CPU_TYPE_NAME("cortex-m7");
    mc->valid_cpu_types = valid_cpu_types;
    mc->ignore_memory_transaction_failures = false;
    machine_add_audiodev_property(mc);
    object_class_property_add_bool(oc, "mpu-guards", teensy41_get_mpu_guards,
                                   teensy41_set_mpu_guards);
    object_class_property_set_description(oc, "mpu-guards",
        "Honour MPU regions smaller than 1 KiB (accurate but much slower)");
}

static const TypeInfo teensy41_info = {
    .name = TYPE_TEENSY41_MACHINE,
    .parent = TYPE_MACHINE,
    .instance_size = sizeof(Teensy41State),
    .instance_init = teensy41_instance_init,
    .class_init = teensy41_class_init,
};

static void teensy41_register_types(void)
{
    type_register_static(&teensy41_info);
}

type_init(teensy41_register_types)
