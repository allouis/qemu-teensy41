/*
 * Cortex-M7 core state for translated code running without an emulator:
 * memory, system control registers, interrupt controller, exceptions.
 *
 * Exceptions are taken between guest instructions at the points where the
 * translated code polls (loop back-edges, register writes, wfi). The
 * interrupted context is kept on the host side instead of being pushed on
 * the guest stack, so a handler is just a nested run of translated code
 * that ends when it branches to its EXC_RETURN value.
 */
#define AOT_STANDALONE 1
#include "../aot_rt.h"
#include "qshim.h"
#include "sa.h"
#include <time.h>
#ifdef __linux__
#include <sys/prctl.h>
#endif

uint8_t *aot_ram0, *aot_ram1, *aot_itcm, *aot_flash;
uint32_t aot_ram0_lim, aot_ram1_lim, aot_itcm_lim, aot_flash_lim;
uint8_t *aot_ok;
int aot_budget;
#define BUDGET 512

#define NEXC (16 + 160)
static struct {
    uint8_t enabled[NEXC], pending[NEXC], active[NEXC], level[NEXC], prio[NEXC];
    int stack[32], depth;                 /* active exception numbers, innermost last */
    uint32_t vtor, regs[0x1000 / 4];
    uint32_t syst_csr, syst_rvr; int64_t syst_next; QEMUTimer *syst;
    uint32_t dwt_ctrl, dwt_off;
    bool dirty;                           /* something may have become deliverable */
} nv;
static int64_t next_poll;
#define next_deadline qshim_deadline
static struct IRQState irq_lines[160];
uint64_t sa_exc_count[NEXC], sa_exc_ns[NEXC];
static uint64_t exc_total;

void aot_untranslated(CPUARMState *env, uint32_t pc)
{
    fprintf(stderr, "fatal: no translated code for guest pc %08x (lr %08x sp %08x, exception %d)\n",
            pc, env->regs[14], env->regs[13], nv.depth ? nv.stack[nv.depth - 1] : 0);
    exit(2);
}

/* ---- host floating-point mode follows the guest's flush-to-zero bit */
#if defined(__x86_64__)
#include <xmmintrin.h>
static void host_fz(int on) { _mm_setcsr((_mm_getcsr() & ~0x8040u) | (on ? 0x8040u : 0)); }
#elif defined(__aarch64__)
static void host_fz(int on)
{
    uint64_t v; __asm__("mrs %0, fpcr" : "=r"(v));
    v = (v & ~(1ull << 24)) | ((uint64_t)!!on << 24);
    __asm__("msr fpcr, %0" : : "r"(v));
}
#else
static void host_fz(int on) { }
#endif
uint32_t aot_vmrs(CPUARMState *env, uint32_t fpnzcv) { return (env->fpscr & 0x0fffffffu) | (fpnzcv << 28); }
uint32_t aot_vmsr(CPUARMState *env, uint32_t v)
{
    if ((v ^ env->fpscr) & (1u << 24)) host_fz((v >> 24) & 1);
    if (v & 0x00c00000u) fprintf(stderr, "warning: guest selected a rounding mode that is not supported\n");
    env->fpscr = v & 0x0fffffffu;
    return v >> 28;
}

/* ---- interrupt controller */
static int exec_prio(CPUARMState *env)
{
    int p = 256;
    for (int i = 0; i < nv.depth; i++) p = MIN(p, nv.prio[nv.stack[i]]);
    if (env->basepri & 0xf0) p = MIN(p, (int)(env->basepri & 0xf0));
    if (env->primask & 1) p = MIN(p, 0);
    if (env->faultmask & 1) p = MIN(p, -1);
    return p;
}
static int pick(CPUARMState *env)
{
    int best = 0, bp = exec_prio(env);
    for (int n = 2; n < NEXC; n++) {
        if (nv.pending[n] && nv.enabled[n] && nv.prio[n] < bp) { best = n; bp = nv.prio[n]; }
    }
    return best;
}
static void set_line(void *opaque, int n, int level)
{
    n += 16;
    if (level && !nv.level[n]) { nv.pending[n] = 1; nv.dirty = true; aot_budget = 0; }
    nv.level[n] = level;
}
struct IRQState *sa_irq(int n) { return &irq_lines[n]; }

static int64_t now_ns(void) { return qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL); }
static void take(CPUARMState *env, int n)
{
    CPUARMState saved = *env;
    uint32_t handler; int64_t t0 = now_ns();
    memcpy(&handler, sa_ptr(nv.vtor + 4 * n), 4);
    nv.pending[n] = 0; nv.active[n] = 1;
    assert(nv.depth < 32); nv.stack[nv.depth++] = n;
    env->regs[13] = (env->regs[13] - 0x68) & ~7u;
    env->regs[14] = 0xfffffff9u;
    env->regs[15] = handler & ~1u;
    env->condexec_bits = 0; env->exclusive_addr = ~0u;
    sa_run(env);
    nv.depth--; nv.active[n] = 0;
    if (nv.level[n]) nv.pending[n] = 1;   /* line still asserted */
    {   /* what the handler did to the masks and FP mode stays; its registers do not */
        uint32_t pm = env->primask, bp = env->basepri, fm = env->faultmask, fpscr = env->fpscr;
        *env = saved;
        env->primask = pm; env->basepri = bp; env->faultmask = fm; env->fpscr = fpscr;
    }
    sa_exc_count[n]++; sa_exc_ns[n] += now_ns() - t0; exc_total++;
}

void aot_service(CPUARMState *env)
{
    int64_t now = now_ns();
    int n;
    aot_budget = BUDGET;
    if (now >= qshim_deadline) qshim_run_timers();
    if (now >= next_poll) { next_poll = now + 1000000; qshim_chr_poll(); qshim_audio_poll(); sa_poll(); }
    nv.dirty = false;
    while ((n = pick(env)) != 0) take(env, n);
}

uint64_t sa_wfi_count, sa_sleep_ns;
void aot_idle_point(CPUARMState *env);
void aot_wfi(CPUARMState *env)
{
    sa_wfi_count++;
    for (;;) {
        int64_t now, until;
        aot_service(env);
        for (int n = 2; n < NEXC; n++) if (nv.pending[n] && nv.enabled[n]) return;
        now = now_ns(); until = MIN(next_deadline, MIN(next_poll, now + 1000000));
        if (until > now) { struct timespec ts = { 0, until - now }; nanosleep(&ts, NULL); qshim_clock_slept(until - now); sa_sleep_ns += until - now; }
    }
}

/*
 * Firmware written for a microcontroller usually spins in its main loop
 * instead of waiting. Where the translator was told the address that loop
 * passes once per turn, a turn in which nothing happened (it was short and
 * no interrupt was taken) is followed by a sleep until the next event.
 */
#define IDLE_TURN_NS 20000
uint64_t sa_idle_turns, sa_idle_sleeps;
void aot_idle_point(CPUARMState *env)
{
    static int64_t last; static uint64_t last_exc;
    int64_t now = now_ns();
    sa_idle_turns++;
    if (now - last < IDLE_TURN_NS && exc_total == last_exc && !(env->primask & 1)) {
        int64_t until = MIN(qshim_deadline, next_poll);
        if (until > now) {
            struct timespec ts = { 0, MIN(until - now, 1000000) };
            nanosleep(&ts, NULL); qshim_clock_slept(ts.tv_nsec);
            sa_sleep_ns += ts.tv_nsec; sa_idle_sleeps++;
        }
        aot_service(env);
        now = now_ns();
    }
    last = now; last_exc = exc_total;
}

void aot_cps(CPUARMState *env, int disable, int fault)
{
    if (fault) env->faultmask = disable; else env->primask = disable;
    if (!disable) aot_service(env);
}
uint32_t aot_mrs(CPUARMState *env, int sysm)
{
    switch (sysm) {
    case 5: return nv.depth ? nv.stack[nv.depth - 1] : 0;
    case 8: case 9: return env->regs[13];
    case 16: return env->primask & 1;
    case 17: case 18: return env->basepri & 0xf0;
    case 19: return env->faultmask & 1;
    case 20: return env->control;
    }
    return 0;
}
void aot_msr(CPUARMState *env, int sysm, uint32_t v)
{
    switch (sysm) {
    case 8: case 9: env->regs[13] = v & ~3u; return;
    case 16: env->primask = v & 1; break;
    case 17: env->basepri = v & 0xf0; break;
    case 18: if ((v & 0xf0) && ((v & 0xf0) < (env->basepri & 0xf0) || !(env->basepri & 0xf0))) env->basepri = v & 0xf0; break;
    case 19: env->faultmask = v & 1; break;
    case 20: env->control = v & 7; return;
    }
    aot_service(env);
}

/* ---- SysTick */
static int64_t syst_period(void)
{
    uint64_t hz = (nv.syst_csr & 4) ? sa_cpu_hz() : 100000;
    return (int64_t)((uint64_t)(nv.syst_rvr + 1) * 1000000000ull / hz);
}
static void syst_hit(void *opaque)
{
    if (!(nv.syst_csr & 1)) return;
    nv.syst_csr |= 1u << 16;
    if (nv.syst_csr & 2) { nv.pending[15] = 1; nv.dirty = true; }
    nv.syst_next += syst_period();
    if (nv.syst_next < now_ns()) nv.syst_next = now_ns() + syst_period();   /* fell behind: do not burst */
    timer_mod(nv.syst, nv.syst_next);
}

/* ---- system control space, 32-bit registers */
static uint32_t bits_get(const uint8_t *a, int base) { uint32_t v = 0; for (int i = 0; i < 32 && base + i < NEXC; i++) v |= (uint32_t)a[base + i] << i; return v; }
static uint32_t scs_read(uint32_t a)
{
    uint32_t o = a - 0xe000e000u;
    if (a == 0xe0001000u) return 0x40000000u | (nv.dwt_ctrl & 1);
    if (a == 0xe0001004u) return (uint32_t)((__uint128_t)now_ns() * sa_cpu_hz() / 1000000000ull) - nv.dwt_off;
    if (o >= 0x1000) return 0;
    if (o >= 0x100 && o < 0x380) {
        int base = 16 + (o & 0x7c) * 8;
        switch (o & 0xf80) {
        case 0x100: case 0x180: return bits_get(nv.enabled, base);
        case 0x200: case 0x280: return bits_get(nv.pending, base);
        case 0x300: return bits_get(nv.active, base);
        }
    }
    if (o >= 0x400 && o < 0x400 + 160) { uint32_t v; memcpy(&v, &nv.prio[16 + o - 0x400], 4); return v; }
    switch (o) {
    case 0x010: { uint32_t v = nv.syst_csr; nv.syst_csr &= ~(1u << 16); return v; }
    case 0x014: return nv.syst_rvr;
    case 0x018: {
        int64_t left = nv.syst_next - now_ns(), per = syst_period();
        if (!(nv.syst_csr & 1) || left <= 0 || per <= 0) return 0;
        return (uint32_t)((__int128)left * (nv.syst_rvr + 1) / per);
    }
    case 0x01c: return 0x800003e7u;
    case 0xd00: return 0x411fc272u;
    case 0xd04: {
        uint32_t v = nv.depth ? nv.stack[nv.depth - 1] : 0;
        if (nv.pending[14]) v |= 1u << 28;
        if (nv.pending[15]) v |= 1u << 26;
        return v;
    }
    case 0xd08: return nv.vtor;
    case 0xd0c: return 0xfa050000u;
    case 0xd18: case 0xd1c: case 0xd20: { uint32_t v; memcpy(&v, &nv.prio[4 + o - 0xd18], 4); return v; }
    case 0xd78: return 0x09200003u;           /* CLIDR */
    case 0xd7c: return 0x8303c003u;           /* CTR */
    case 0xd80: return (nv.regs[0xd84 / 4] & 1) ? 0xf00fe009u : 0xf01fe019u;
    case 0xf40: return 0x10110221u;           /* MVFR0 */
    case 0xf44: return 0x12000011u;
    case 0xf48: return 0x00000040u;
    }
    return nv.regs[o / 4];
}
static void bits_apply(uint8_t *a, int base, uint32_t v, int to)
{
    for (int i = 0; i < 32 && base + i < NEXC; i++) if (v & (1u << i)) a[base + i] = to;
}
static void scs_write(uint32_t a, uint32_t v)
{
    uint32_t o = a - 0xe000e000u;
    if (a == 0xe0001000u) { nv.dwt_ctrl = v; return; }
    if (a == 0xe0001004u) { nv.dwt_off = (uint32_t)((__uint128_t)now_ns() * sa_cpu_hz() / 1000000000ull) - v; return; }
    if (o >= 0x1000) return;
    if (o >= 0x100 && o < 0x300) {
        int base = 16 + (o & 0x7c) * 8;
        switch (o & 0xf80) {
        case 0x100: bits_apply(nv.enabled, base, v, 1); break;
        case 0x180: bits_apply(nv.enabled, base, v, 0); break;
        case 0x200: bits_apply(nv.pending, base, v, 1); break;
        case 0x280: bits_apply(nv.pending, base, v, 0); break;
        }
        nv.dirty = true; return;
    }
    if (o >= 0x400 && o < 0x400 + 160) {
        for (int i = 0; i < 4; i++) nv.prio[16 + o - 0x400 + i] = (v >> (8 * i)) & 0xf0;
        nv.dirty = true; return;
    }
    switch (o) {
    case 0x010:
        if ((v & 1) && !(nv.syst_csr & 1)) { nv.syst_csr = (nv.syst_csr & ~7u) | (v & 7); nv.syst_next = now_ns() + syst_period(); timer_mod(nv.syst, nv.syst_next); }
        else if (!(v & 1)) timer_del(nv.syst);
        nv.syst_csr = (nv.syst_csr & ~7u) | (v & 7); return;
    case 0x014: nv.syst_rvr = v & 0xffffff; return;
    case 0x018: nv.syst_csr &= ~(1u << 16); return;
    case 0xd04:
        if (v & (1u << 28)) nv.pending[14] = 1;
        if (v & (1u << 27)) nv.pending[14] = 0;
        if (v & (1u << 26)) nv.pending[15] = 1;
        if (v & (1u << 25)) nv.pending[15] = 0;
        nv.dirty = true; return;
    case 0xd08: nv.vtor = v & ~0x7fu; return;
    case 0xd0c:
        if ((v >> 16) == 0x05fa && (v & 4)) { fprintf(stderr, "guest requested a reset\n"); exit(0); }
        return;
    case 0xd18: case 0xd1c: case 0xd20:
        for (int i = 0; i < 4; i++) nv.prio[4 + o - 0xd18 + i] = (v >> (8 * i)) & 0xf0;
        nv.dirty = true; return;
    }
    nv.regs[o / 4] = v;
}

/* ---- memory outside the directly mapped RAM */
uint32_t aot_ld_slow(CPUARMState *env, uint32_t a, int size)
{
    bool ok = true; uint32_t v;
    uint8_t *p = sa_ptr_n(a, size);
    if (p) { v = 0; memcpy(&v, p, size); return v; }
    if (a >= 0xe0000000u) {
        v = scs_read(a & ~3u) >> (8 * (a & 3));
        return size == 4 ? v : v & ((1u << (8 * size)) - 1);
    }
    v = qshim_io_read(a, size, &ok);
    if (!ok) v = sa_unmapped_read(a, size);
    return v;
}
void aot_st_slow(CPUARMState *env, uint32_t a, uint32_t v, int size)
{
    bool ok = true;
    if (a < 0x80000u - 3) {
        memcpy(aot_itcm + a, &v, size);
        memset(aot_ok, 0, aot_nfuncs);        /* code memory changed: re-check functions on next use */
        return;
    }
    if (a >= 0xe0000000u) {
        if (size != 4) {
            uint32_t old = scs_read(a & ~3u), sh = 8 * (a & 3), m = ((1u << (8 * size)) - 1) << sh;
            v = (old & ~m) | ((v << sh) & m);
        }
        scs_write(a & ~3u, v);
    } else {
        qshim_io_write(a, v, size, &ok);
        if (!ok) sa_unmapped_write(a, v, size);
    }
    if (nv.dirty) aot_service(env);
}

/* ---- running translated code */
static uint32_t crc32(uint32_t crc, const uint8_t *p, size_t n)   /* same polynomial as zlib */
{
    static uint32_t tab[256];
    if (!tab[1]) {
        for (uint32_t i = 0; i < 256; i++) {
            uint32_t c = i;
            for (int k = 0; k < 8; k++) c = (c >> 1) ^ (0xedb88320u & -(c & 1));
            tab[i] = c;
        }
    }
    crc = ~crc;
    while (n--) crc = tab[(crc ^ *p++) & 0xff] ^ (crc >> 8);
    return ~crc;
}
static const AotFunc *lookup(uint32_t pc, unsigned *idx)
{
    for (unsigned m = 0; m < aot_nmaps; m++) {
        uint32_t off = pc - aot_maps[m].base;
        if ((off >> 1) < aot_maps[m].n) {
            unsigned i = aot_maps[m].idx[off >> 1];
            if (!i) return NULL;
            *idx = i - 1;
            return aot_funcs[i - 1];
        }
    }
    return NULL;
}
static bool usable(const AotFunc *f, unsigned idx)
{
    uint32_t crc = 0;
    if (likely(aot_ok[idx] == 1)) return true;
    for (unsigned r = 0; r < f->nranges; r++) {
        uint8_t *p = sa_ptr_n(f->ranges[r].addr, f->ranges[r].len);
        if (!p) return false;
        crc = crc32(crc, p, f->ranges[r].len);
    }
    if (crc != f->crc) return false;
    aot_ok[idx] = 1;
    return true;
}
int aot_icall(CPUARMState *env, uint32_t target)
{
    unsigned idx;
    const AotFunc *f = lookup(target, &idx);
    if (likely(f && f->entry == target && usable(f, idx))) return f->fn(env);
    return AOT_ST_OK;                         /* the run loop will sort it out */
}
/* run until the guest branches to an exception-return value */
void sa_run(CPUARMState *env)
{
    for (;;) {
        unsigned idx;
        uint32_t pc = env->regs[15];
        const AotFunc *f;
        if (pc >= 0xf0000000u) return;
        f = lookup(pc, &idx);
        if (!f || !usable(f, idx)) {
            fprintf(stderr, "guest code at %08x %s\n", pc, f ? "differs from what was translated" : "was never translated");
            aot_untranslated(env, pc);
        }
        if (f->fn(env) != AOT_ST_OK) aot_untranslated(env, env->regs[15]);
    }
}

void sa_cpu_init(CPUARMState *env, uint8_t *itcm, uint8_t *ram0, uint8_t *ram1, uint8_t *flash)
{
    aot_itcm = itcm; aot_ram0 = ram0; aot_ram1 = ram1; aot_flash = flash;
    aot_ram0_lim = aot_ram1_lim = aot_itcm_lim = 0x80000u - 3; aot_flash_lim = 0x800000u - 3;
    aot_ok = calloc(aot_nfuncs, 1);
#ifdef __linux__
    prctl(PR_SET_TIMERSLACK, 1);              /* short sleeps should end on time */
#endif
    memset(env, 0, sizeof(*env));
    env->thumb = 1; env->ZF = 1; env->exclusive_addr = ~0u;
    for (int n = 0; n < 16; n++) nv.enabled[n] = 1;
    for (int i = 0; i < 160; i++) { irq_lines[i].handler = set_line; irq_lines[i].n = i; }
    nv.syst = timer_new_ns(QEMU_CLOCK_VIRTUAL, syst_hit, NULL);
}
