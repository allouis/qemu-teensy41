/*
 * Teensy 4.1 board for the standalone runtime: memory map, peripheral
 * wiring (same as the emulator's board model), firmware loading and main().
 */
#define AOT_STANDALONE 1
#include "../aot_rt.h"
#include "qshim.h"
#include "hw/arm/imxrt1062.h"
#include "sa.h"
#include <signal.h>
#include <setjmp.h>
#include "sa_embed.h"

#define ITCM_BASE 0x00000000u
#define ROM_BASE 0x00200000u
#define DTCM_BASE 0x20000000u
#define OCRAM_BASE 0x20200000u
#define FLASH_BASE 0x60000000u
#define FLASH_SIZE (8 * MiB)
#define RAM_SIZE (512 * KiB)
#define IVT_OFFSET 0x1000
#define IVT_HEADER 0x432000D1

#define IRQ_LPUART1 20
#define IRQ_GPIO1_LOW 80
#define IRQ_USDHC1 110
#define IRQ_DMA_CH0 0
#define IRQ_SAI1 56
#define DMAMUX_SAI1_RX 19
#define DMAMUX_SAI1_TX 20
#define IRQ_USB1 113
#define IRQ_PIT 122
#define IRQ_GPIO6789 157

static uint8_t *itcm, *dtcm, *ocram, *flash, *rom;
static struct {
    IMXRTCCMState ccm;
    IMXRTGPIOState gpio[9];
    IMXRTLPUARTState lpuart[8];
    IMXRTPITState pit;
    IMXRTOCOTPState ocotp;
    IMXRTSNVSState snvs;
    IMXRTFlexSPIState flexspi[2];
    IMXRTADCState adc[2];
    IMXRTUSBState usb;
    IMXRTUSDHCState usdhc;
    IMXRTDMAState dma;
    IMXRTSAIState sai1;
    MemoryRegion flash_mr;
    int fast_level[8];
} b;
static const hwaddr gpio_base[9] = {
    0x401b8000, 0x401bc000, 0x401c0000, 0x401c4000, 0x400c0000,
    0x42000000, 0x42004000, 0x42008000, 0x4200c000,
};
static const uint8_t serial_lpuart[8] = { 6, 4, 2, 3, 8, 1, 7, 5 };
static CPUARMState cpu;

uint32_t sa_cpu_hz(void) { return imxrt_ccm_get_hz(&b.ccm, IMXRT_CLK_CPU); }

uint8_t *sa_ptr_n(uint32_t a, uint32_t len)
{
    if (a - DTCM_BASE <= RAM_SIZE - len) return dtcm + (a - DTCM_BASE);
    if (a - OCRAM_BASE <= RAM_SIZE - len) return ocram + (a - OCRAM_BASE);
    if (a <= RAM_SIZE - len) return itcm + a;
    if (a - FLASH_BASE <= FLASH_SIZE - len) return flash + (a - FLASH_BASE);
    if (a - ROM_BASE <= 128 * KiB - len) return rom + (a - ROM_BASE);
    return NULL;
}
uint8_t *qshim_ram_ptr(hwaddr addr, hwaddr len, bool write)
{
    uint8_t *p;
    if (addr > 0xffffffffu || len > RAM_SIZE) return NULL;
    p = sa_ptr_n(addr, len);
    if (write && p && (addr - FLASH_BASE < FLASH_SIZE || addr - ROM_BASE < 128 * KiB)) return NULL;
    return p;
}

/* peripherals without a model: registers read back what was written */
static uint32_t *aips, *fastgpio;
static uint32_t *bank(uint32_t a)
{
    if (a - 0x40000000u < 4 * MiB) return &aips[(a - 0x40000000u) >> 2];
    if (a - 0x42000000u < 64 * KiB) return &fastgpio[(a - 0x42000000u) >> 2];
    return NULL;
}
uint32_t sa_unmapped_read(uint32_t a, int size)
{
    uint32_t *r = bank(a);
    if (!r) { qemu_log_mask(LOG_GUEST_ERROR, "read of unmapped address %08x\n", a); return 0; }
    return extract32(*r, (a & 3) * 8, size * 8);
}
void sa_unmapped_write(uint32_t a, uint32_t v, int size)
{
    uint32_t *r = bank(a);
    if (!r) { qemu_log_mask(LOG_GUEST_ERROR, "write to unmapped address %08x\n", a); return; }
    *r = deposit32(*r, (a & 3) * 8, size * 8, v);
}
static volatile int stop_requested;
static jmp_buf stop_jmp;
void sa_poll(void) { if (stop_requested) longjmp(stop_jmp, 1); }

static void fast_irq(void *opaque, int n, int level)
{
    int any = 0;
    b.fast_level[n] = level;
    for (int i = 0; i < 8; i++) any |= b.fast_level[i];
    qemu_set_irq(sa_irq(IRQ_GPIO6789), any);
}

static void dev(void *child, const char *type) { object_initialize_child(NULL, type, child, type); }
static void up(void *child, int n, hwaddr a) { sysbus_mmio_map(SYS_BUS_DEVICE(child), n, a); }

static void create_soc(const char *serial_path, const char *sd_path, const SaEmbed *emb)
{
    SysBusDevice *sbd;

    dev(&b.ccm, TYPE_IMXRT_CCM); sysbus_realize(SYS_BUS_DEVICE(&b.ccm), NULL);
    up(&b.ccm, 0, 0x400fc000); up(&b.ccm, 1, 0x400d8000); up(&b.ccm, 2, 0x40080000);
    dev(&b.ocotp, TYPE_IMXRT_OCOTP); sysbus_realize(SYS_BUS_DEVICE(&b.ocotp), NULL); up(&b.ocotp, 0, 0x401f4000);
    dev(&b.snvs, TYPE_IMXRT_SNVS); sysbus_realize(SYS_BUS_DEVICE(&b.snvs), NULL); up(&b.snvs, 0, 0x400d4000);

    dev(&b.pit, TYPE_IMXRT_PIT); b.pit.ccm = &b.ccm;
    sbd = SYS_BUS_DEVICE(&b.pit); sysbus_realize(sbd, NULL); up(&b.pit, 0, 0x40084000);
    sysbus_connect_irq(sbd, 0, sa_irq(IRQ_PIT));

    dev(&b.dma, TYPE_IMXRT_DMA);
    sbd = SYS_BUS_DEVICE(&b.dma); sysbus_realize(sbd, NULL); up(&b.dma, 0, 0x400e8000); up(&b.dma, 1, 0x400ec000);
    for (int i = 0; i < 16; i++) sysbus_connect_irq(sbd, i, sa_irq(IRQ_DMA_CH0 + i));

    dev(&b.sai1, TYPE_IMXRT_SAI);
    b.sai1.ccm = &b.ccm; b.sai1.clk = IMXRT_CLK_SAI1; b.sai1.dma = &b.dma;
    b.sai1.tx_source = DMAMUX_SAI1_TX; b.sai1.rx_source = DMAMUX_SAI1_RX;
    sbd = SYS_BUS_DEVICE(&b.sai1); sysbus_realize(sbd, NULL); up(&b.sai1, 0, 0x40384000);
    sysbus_connect_irq(sbd, 0, sa_irq(IRQ_SAI1));

    if (sd_path && !qshim_sd_open(sd_path)) exit(1);
    dev(&b.usdhc, TYPE_IMXRT_USDHC);
    sbd = SYS_BUS_DEVICE(&b.usdhc); sysbus_realize(sbd, NULL); up(&b.usdhc, 0, 0x402c0000);
    sysbus_connect_irq(sbd, 0, sa_irq(IRQ_USDHC1));

    dev(&b.usb, TYPE_IMXRT_USB);
    if (emb) {
        if (emb->serial_out) qshim_chr_attach(&b.usb.host.serial[0].chr, emb->serial_out, emb->user);
        b.usb.host.audio.be = emb->audio_out ? qshim_audio_callback(emb->audio_out, emb->user) : NULL;
    } else {
        if (serial_path && !qshim_chr_listen(&b.usb.host.serial[0].chr, serial_path)) exit(1);
        b.usb.host.audio.be = qshim_audio_backend();
    }
    b.usb.host.debug = getenv("SA_USB_DEBUG") != NULL;
    sbd = SYS_BUS_DEVICE(&b.usb); sysbus_realize(sbd, NULL); up(&b.usb, 0, 0x402e0000); up(&b.usb, 1, 0x400d9000);
    sysbus_connect_irq(sbd, 0, sa_irq(IRQ_USB1));

    for (int i = 0; i < 2; i++) {
        dev(&b.adc[i], TYPE_IMXRT_ADC); sysbus_realize(SYS_BUS_DEVICE(&b.adc[i]), NULL);
        up(&b.adc[i], 0, i == 0 ? 0x400c4000 : 0x400c8000);
    }
    b.flash_mr.ram = flash; b.flash_mr.size = FLASH_SIZE;
    for (int i = 0; i < 2; i++) {
        dev(&b.flexspi[i], TYPE_IMXRT_FLEXSPI);
        b.flexspi[i].flash = i == 0 ? &b.flash_mr : NULL;
        sysbus_realize(SYS_BUS_DEVICE(&b.flexspi[i]), NULL);
        up(&b.flexspi[i], 0, i == 0 ? 0x402a8000 : 0x402a4000);
    }
    for (int i = 0; i < 9; i++) {
        dev(&b.gpio[i], TYPE_IMXRT_GPIO);
        sbd = SYS_BUS_DEVICE(&b.gpio[i]); sysbus_realize(sbd, NULL); up(&b.gpio[i], 0, gpio_base[i]);
        for (int n = 0; n < 2; n++) {
            sysbus_connect_irq(sbd, n, i < 5 ? sa_irq(IRQ_GPIO1_LOW + i * 2 + n)
                                             : qemu_allocate_irq(fast_irq, NULL, (i - 5) * 2 + n));
        }
    }
    for (int i = 0; i < 8; i++) {
        int n = serial_lpuart[i];
        IMXRTLPUARTState *uart = &b.lpuart[n - 1];
        dev(uart, TYPE_IMXRT_LPUART);
        sbd = SYS_BUS_DEVICE(uart); sysbus_realize(sbd, NULL); up(uart, 0, 0x40184000 + (n - 1) * 0x4000);
        sysbus_connect_irq(sbd, 0, sa_irq(IRQ_LPUART1 + n - 1));
    }
}

/* Intel HEX with extended linear addresses */
static bool load_hex(const char *path)
{
    FILE *f = fopen(path, "r");
    char line[600]; uint32_t upper = 0; size_t total = 0;
    if (!f) { perror(path); return false; }
    while (fgets(line, sizeof line, f)) {
        unsigned len, addr, type, byte;
        if (line[0] != ':' || sscanf(line + 1, "%2x%4x%2x", &len, &addr, &type) != 3) continue;
        if (type == 4) { sscanf(line + 9, "%4x", &upper); upper <<= 16; }
        else if (type == 2) { sscanf(line + 9, "%4x", &upper); upper <<= 4; }
        else if (type == 0) {
            for (unsigned i = 0; i < len; i++) {
                uint32_t a = upper + addr + i; uint8_t *p = sa_ptr_n(a, 1);
                sscanf(line + 9 + 2 * i, "%2x", &byte);
                if (p) { *p = byte; total++; }
            }
        }
    }
    fclose(f);
    return total > 0;
}

static void report(int sig)
{
    static const int show[] = { 15, 16, 86, 129 };
    fprintf(stderr, "\nlast pc %08x lr %08x sp %08x r0-r3 %08x %08x %08x %08x primask %d\n", cpu.regs[15], cpu.regs[14], cpu.regs[13],
            cpu.regs[0], cpu.regs[1], cpu.regs[2], cpu.regs[3], cpu.primask);
    for (unsigned i = 0; i < ARRAY_SIZE(show); i++) {
        int n = show[i];
        if (sa_exc_count[n]) fprintf(stderr, "exception %d: %" PRIu64 " entries, %.1f us each\n", n, sa_exc_count[n], sa_exc_ns[n] / 1e3 / sa_exc_count[n]);
    }
    exit(0);
}

/* load the firmware and bring the board up to the reset vector */
static int boot(const char *fw, const char *serial, const char *sd, const SaEmbed *emb)
{
    uint32_t ivt[8];
    if (!fw) { fprintf(stderr, "no firmware given\n"); return 1; }
    itcm = calloc(1, RAM_SIZE); dtcm = calloc(1, RAM_SIZE); ocram = calloc(1, RAM_SIZE);
    rom = calloc(1, 128 * KiB); flash = malloc(FLASH_SIZE);
    aips = calloc(1, 4 * MiB); fastgpio = calloc(1, 64 * KiB);
    memset(flash, 0xff, FLASH_SIZE);
    memcpy(flash + FLASH_SIZE - 4 * KiB, "FCFB\0\0\1V", 8);
    if (!load_hex(fw)) { fprintf(stderr, "could not load %s\n", fw); return 1; }
    memcpy(ivt, flash + IVT_OFFSET, sizeof ivt);
    if (ivt[0] != IVT_HEADER) { fprintf(stderr, "no Image Vector Table in the firmware\n"); return 1; }
    sa_cpu_init(&cpu, itcm, dtcm, ocram, flash);
    create_soc(serial, sd, emb);
    cpu.regs[13] = OCRAM_BASE + 0x2000;
    cpu.regs[14] = 0xffffffffu;
    cpu.regs[15] = ivt[1] & ~1u;
    return 0;
}

int sa_embed_init(const SaEmbed *cfg) { return boot(cfg->firmware, NULL, cfg->sdcard, cfg); }
void sa_embed_run(void) { if (!setjmp(stop_jmp)) sa_run(&cpu); }
void sa_embed_stop(void) { stop_requested = 1; }
void sa_embed_set_clock_rate(double rate) { qshim_clock_set_rate(rate); }
int sa_embed_serial_in(const uint8_t *data, int len) { return qshim_chr_feed(&b.usb.host.serial[0].chr, data, len); }

/* the command-line program; see main.c */
int sa_cli_main(int argc, char **argv)
{
    const char *fw = NULL, *sd = NULL, *serial = NULL;
    for (int i = 1; i < argc; i++) {
        if (!strcmp(argv[i], "--sd") && i + 1 < argc) sd = argv[++i];
        else if (!strcmp(argv[i], "--serial") && i + 1 < argc) serial = argv[++i];
        else if (!strcmp(argv[i], "--verbose")) qshim_log = 3;
        else if (argv[i][0] != '-') fw = argv[i];
        else { fprintf(stderr, "usage: %s firmware.hex [--sd image] [--serial socket-path] [--verbose]\n"
                               "  SA_WAV=file or SA_AUDIO_FD=n selects where 44.1 kHz stereo audio goes\n", argv[0]); return 1; }
    }
    if (boot(fw, serial, sd, NULL)) return 1;
    signal(SIGINT, report); signal(SIGTERM, report);
    sa_run(&cpu);
    return 0;
}
