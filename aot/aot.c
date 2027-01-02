/*
 * Glue between the emulator and ahead-of-time translated guest code.
 * AOT=1     run translated functions, fall back to the emulator elsewhere
 * AOT=check run every translated block a second time in the emulator
 *           (needs -accel tcg,one-insn-per-tb=on) and compare the results
 */
#include "aot_rt.h"
#include "exec/translation-block.h"
#include "qemu/crc32c.h"
#include <zlib.h>
#include "accel/tcg/aot_hook.h"
#include "system/system.h"
#include "system/address-spaces.h"
#include "system/memory.h"
#include "hw/core/cpu.h"
#include "qemu/notify.h"

uint8_t *aot_ram0, *aot_ram1, *aot_itcm, *aot_flash;
uint32_t aot_ram0_lim, aot_ram1_lim, aot_itcm_lim, aot_flash_lim;
int aot_verify, aot_count;

uint8_t *aot_ok;                      /* 0 unchecked, 1 usable, 2.. stale */
#define fn_state aot_ok
static uint64_t n_calls, n_tcg, n_blocks_ok, n_blocks_bad, n_skipped, n_lost;

/* host flush-to-zero mode follows the guest's FPSCR.FZ while translated code runs */
#if defined(__x86_64__)
#include <xmmintrin.h>
static inline void host_fz(int on) { _mm_setcsr((_mm_getcsr() & ~0x8040u) | (on ? 0x8040u : 0)); }
#elif defined(__aarch64__)
static inline void host_fz(int on)
{
    uint64_t v; __asm__("mrs %0, fpcr" : "=r"(v));
    v = (v & ~(1ull << 24)) | ((uint64_t)!!on << 24);
    __asm__("msr fpcr, %0" : : "r"(v));
}
#else
static inline void host_fz(int on) { }
#endif
static int fz_now;
#define FZ_SYNC(env) do { int w = ((env)->vfp.fpcr >> 24) & 1; if (unlikely(w != fz_now)) { host_fz(w); fz_now = w; } } while (0)
#define FZ_OFF() do { if (fz_now) { host_fz(0); fz_now = 0; } } while (0)

/* ---- checking mode state */
#define LOG_MAX 256
static struct { uint32_t a, v; int size; } wlog[LOG_MAX];
static int nlog, v_abort;
static struct Shadow {
    uint32_t regs[16], nf, zf, cf, vf, s[32], fpnzcv;
} v_res, v_in;
static bool v_pending;
static int v_steps, v_n, v_exc;
static uint32_t v_pc0;

static uint8_t *host(uint32_t a, int size)
{
    if (a - AOT_RAM0 <= 0x80000u - size) return aot_ram0 + (a - AOT_RAM0);
    if (a - AOT_RAM1 <= 0x80000u - size) return aot_ram1 + (a - AOT_RAM1);
    if (a <= 0x80000u - size) return aot_itcm + a;
    if (a - AOT_FLASH <= 0x800000u - size) return aot_flash + (a - AOT_FLASH);
    return NULL;
}

static struct { uint32_t page; uint64_t rd, wr; } io_hist[4096];
static void io_note(uint32_t a, int wr)
{
    uint32_t page = a >> 14; unsigned h = (page * 2654435761u) >> 20;
    while (io_hist[h].page && io_hist[h].page != page) h = (h + 1) & 4095;
    io_hist[h].page = page;
    if (wr) io_hist[h].wr++; else io_hist[h].rd++;
}

uint32_t aot_ld_slow(CPUARMState *env, uint32_t a, int size)
{
    if (aot_verify) {
        uint8_t *p = host(a, size);
        uint32_t v = 0;
        if (!p) { v_abort = 1; return 0; }
        memcpy(&v, p, size);
        for (int i = nlog - 1; i >= 0; i--) {
            if (wlog[i].a == a && wlog[i].size == size) return wlog[i].v;
            if (wlog[i].a < a + size && a < wlog[i].a + wlog[i].size) {
                /* partial overlap: rebuild byte by byte */
                uint8_t b[4]; memcpy(b, p, size);
                for (int j = 0; j < nlog; j++) {
                    for (int k = 0; k < wlog[j].size; k++) {
                        uint32_t x = wlog[j].a + k;
                        if (x - a < (uint32_t)size) b[x - a] = wlog[j].v >> (8 * k);
                    }
                }
                v = 0; memcpy(&v, b, size); return v;
            }
        }
        return v;
    }
    {
        AddressSpace *as = env_cpu(env)->as;
        io_note(a, 0);
        switch (size) {
        case 1: return address_space_ldub(as, a, MEMTXATTRS_UNSPECIFIED, NULL);
        case 2: return address_space_lduw_le(as, a, MEMTXATTRS_UNSPECIFIED, NULL);
        default: return address_space_ldl_le(as, a, MEMTXATTRS_UNSPECIFIED, NULL);
        }
    }
}

void aot_st_slow(CPUARMState *env, uint32_t a, uint32_t v, int size)
{
    if (aot_verify) {
        if (!host(a, size) || a - AOT_FLASH < 0x800000u || nlog == LOG_MAX) { v_abort = 1; return; }
        wlog[nlog].a = a; wlog[nlog].v = size == 4 ? v : v & ((1u << (8 * size)) - 1); wlog[nlog].size = size; nlog++;
        return;
    }
    if (a < 0x80000u && fn_state) {
        /* code memory changed: every translated function must be re-checked */
        memset(fn_state, 0, aot_nfuncs);
    }
    {
        AddressSpace *as = env_cpu(env)->as;
        if (a >= 0x80000u) io_note(a, 1);
        switch (size) {
        case 1: address_space_stb(as, a, v, MEMTXATTRS_UNSPECIFIED, NULL); break;
        case 2: address_space_stw_le(as, a, v, MEMTXATTRS_UNSPECIFIED, NULL); break;
        default: address_space_stl_le(as, a, v, MEMTXATTRS_UNSPECIFIED, NULL); break;
        }
    }
}

bool aot_fp_slow(CPUARMState *env)
{
    static int shown;
    if (shown++ % 400000 < 3) fprintf(stderr, "AOT fp not ready: pc %x control %x/%x fpccr %x/%x fpcr %" PRIx64 " exc %d\n", env->regs[15], env->v7m.control[0], env->v7m.control[1], env->v7m.fpccr[0], env->v7m.fpccr[1], (uint64_t)env->vfp.fpcr, env->v7m.exception);
    (void)0;
    return true;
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

static bool usable(const AotFunc *f, unsigned idx);
int aot_icall(CPUARMState *env, uint32_t target)
{
    unsigned idx;
    const AotFunc *f = lookup(target, &idx);
    if (likely(f && f->entry == target && aot_ok[idx] == 1)) return f->fn(env);
    return AOT_ST_OK;                 /* pc is at the target: the dispatcher takes over */
}

static bool usable(const AotFunc *f, unsigned idx)
{
    uint32_t crc = 0;
    if (likely(fn_state[idx] == 1)) return true;
    if (fn_state[idx] >= 2 && ++fn_state[idx] != 0) return false;   /* stale: retry now and then */
    for (unsigned r = 0; r < f->nranges; r++) {
        uint8_t *p = host(f->ranges[r].addr, f->ranges[r].len);
        if (!p) { fn_state[idx] = 2; return false; }
        crc = crc32(crc, p, f->ranges[r].len);
    }
    fn_state[idx] = crc == f->crc ? 1 : 2;
    return fn_state[idx] == 1;
}

static void snap(CPUARMState *env, struct Shadow *s)
{
    memcpy(s->regs, env->regs, sizeof(s->regs));
    s->nf = env->NF; s->zf = env->ZF; s->cf = env->CF; s->vf = env->VF;
    for (int k = 0; k < 32; k++) s->s[k] = AOT_S(env, k);
    s->fpnzcv = AOT_FPNZCV_GET(env);
}

static void unsnap(CPUARMState *env, const struct Shadow *s)
{
    memcpy(env->regs, s->regs, sizeof(s->regs));
    env->NF = s->nf; env->ZF = s->zf; env->CF = s->cf; env->VF = s->vf;
    for (int k = 0; k < 32; k++) AOT_S(env, k) = s->s[k];
    AOT_FPNZCV_SET(env, s->fpnzcv);
}

static void report(CPUARMState *env, const char *what, uint32_t got, uint32_t want)
{
    static int shown;
    if (shown++ < 200) {
        fprintf(stderr, "AOT MISMATCH block %08x (%d insns) %s: translated %08x emulator %08x\n",
                v_pc0, v_n, what, got, want);
    }
}

static void compare(CPUARMState *env)
{
    struct Shadow now;
    bool bad = false;
    char nm[16];
    snap(env, &now);
    for (int k = 0; k < 16; k++) {
        if (now.regs[k] != v_res.regs[k]) { snprintf(nm, sizeof nm, "r%d", k); report(env, nm, v_res.regs[k], now.regs[k]); bad = true; }
    }
    if ((now.nf ^ v_res.nf) >> 31) { report(env, "N", v_res.nf >> 31, now.nf >> 31); bad = true; }
    if (!now.zf != !v_res.zf) { report(env, "Z", !v_res.zf, !now.zf); bad = true; }
    if (now.cf != v_res.cf) { report(env, "C", v_res.cf, now.cf); bad = true; }
    if ((now.vf ^ v_res.vf) >> 31) { report(env, "V", v_res.vf >> 31, now.vf >> 31); bad = true; }
    for (int k = 0; k < 32; k++) {
        if (now.s[k] != v_res.s[k]) { snprintf(nm, sizeof nm, "s%d", k); report(env, nm, v_res.s[k], now.s[k]); bad = true; }
    }
    if (now.fpnzcv != v_res.fpnzcv) { report(env, "fpnzcv", v_res.fpnzcv, now.fpnzcv); bad = true; }
    for (int i = 0; i < nlog; i++) {
        uint32_t v = 0, want;
        bool later = false;
        for (int j = i + 1; j < nlog; j++) {
            if (wlog[j].a < wlog[i].a + wlog[i].size && wlog[i].a < wlog[j].a + wlog[j].size) later = true;
        }
        if (later) continue;
        memcpy(&v, host(wlog[i].a, wlog[i].size), wlog[i].size);
        want = wlog[i].v;
        if (v != want) { snprintf(nm, sizeof nm, "mem%08x", wlog[i].a); report(env, nm, want, v); bad = true; }
    }
    if (bad) n_blocks_bad++; else n_blocks_ok++;
}

/* returns true while the emulator still has to finish the block being checked */
static bool verify_step(CPUARMState *env)
{
    if (v_pending) {
        v_steps++;
        if (env->v7m.exception != v_exc) {
            v_pending = false; n_skipped++;
        } else if (v_steps >= v_n && env->regs[15] == v_res.regs[15]) {
            compare(env); v_pending = false;
        } else if (v_steps > v_n + 4) {
            static int shown;
            if (shown++ < 20) fprintf(stderr, "AOT LOST block %08x (%d insns): emulator at %08x, expected %08x\n",
                                      v_pc0, v_n, env->regs[15], v_res.regs[15]);
            v_pending = false; n_lost++;
        } else {
            return true;
        }
    }
    return false;
}

/* run one translated block without side effects and keep its result for comparison */
static bool verify_start(CPUARMState *env, const AotFunc *f)
{
    snap(env, &v_in);
    FZ_SYNC(env);
    nlog = 0; v_abort = 0; aot_count = 0; v_pc0 = env->regs[15];
    f->fn(env);
    FZ_OFF();
    snap(env, &v_res);
    unsnap(env, &v_in);
    env->condexec_bits = 0;
    v_n = aot_count;
    if (v_abort || v_n == 0) { n_skipped++; return false; }
    v_pending = true; v_steps = 0; v_exc = env->v7m.exception;
    return true;
}

static int verify_hook(CPUState *cs, CPUARMState *env)
{
    unsigned idx;
    const AotFunc *f;
    if (verify_step(env)) return 0;
    if (!env->thumb || env->condexec_bits) return 0;
    f = lookup(env->regs[15], &idx);
    if (f && usable(f, idx)) verify_start(env, f);
    return 0;
}

static unsigned f_lo, f_hi = ~0u;
static uint32_t *quota, quota_max;
static struct { uint32_t pc; uint64_t n; } hist[65536];
static void note(uint32_t pc)
{
    unsigned h = (pc * 2654435761u) >> 16;
    if (hist[h].pc != pc) { hist[h].pc = pc; hist[h].n = 0; }
    hist[h].n++;
}

static uint64_t exc_ns[256], exc_n[256], exc_t;
static int exc_cur, time_only;
static inline void exc_track(CPUARMState *env)
{
    int e = env->v7m.exception & 255;
    if (unlikely(e != exc_cur)) {
        struct timespec ts; uint64_t now;
        clock_gettime(CLOCK_MONOTONIC, &ts); now = ts.tv_sec * 1000000000ull + ts.tv_nsec;
        exc_ns[exc_cur] += now - exc_t; exc_t = now;
        if (e > exc_cur) exc_n[e]++;
        exc_cur = e;
    }
}

/* sampling profiler (AOT_PROF=<exception number>): host pc histogram while that exception is active */
#include <signal.h>
#include <sys/time.h>
#include <ucontext.h>
static int prof_exc = -1;
static CPUARMState *prof_env;
static uintptr_t prof_pc[200000];
static int prof_n, prof_timer_set;
extern char __executable_start;
static void prof_sig(int sig, siginfo_t *si, void *uc)
{
#if defined(__x86_64__)
    if (prof_env && (int)prof_env->v7m.exception == prof_exc && prof_n < 200000) {
        prof_pc[prof_n++] = ((ucontext_t *)uc)->uc_mcontext.gregs[REG_RIP] ;
    }
#endif
}
static void prof_dump(void)
{
    FILE *f = fopen("aot.prof", "w"), *m = fopen("/proc/self/maps", "r");
    unsigned long base = 0;
    if (m) { if (fscanf(m, "%lx", &base) != 1) base = 0; fclose(m); }
    fprintf(f, "%lx\n", base);
    for (int i = 0; i < prof_n; i++) fprintf(f, "%lx\n", (unsigned long)prof_pc[i]);
    fclose(f);
}

static int run_hook(CPUState *cs)
{
    CPUARMState *env = cpu_env(cs);
    int ran = 0;

    exc_track(env);
    if (unlikely(prof_exc >= 0 && !prof_timer_set)) {
        struct sigevent sev = { .sigev_notify = SIGEV_THREAD_ID, .sigev_signo = SIGPROF };
        struct itimerspec its = { { 0, 200000 }, { 0, 200000 } };
        timer_t t;
        sev._sigev_un._tid = gettid();
        { sigset_t ss; sigemptyset(&ss); sigaddset(&ss, SIGPROF); pthread_sigmask(SIG_UNBLOCK, &ss, NULL); }
        timer_create(CLOCK_THREAD_CPUTIME_ID, &sev, &t); timer_settime(t, 0, &its, NULL);
        prof_timer_set = 1;
    }
    if (time_only) return 0;
    if (quota && v_pending) {
        if (verify_step(env)) { cs->cflags_next_tb = (cs->tcg_cflags & ~CF_COUNT_MASK) | 1; return 0; }
    }

    if (aot_verify) return verify_hook(cs, env);
    for (;;) {
        unsigned idx;
        const AotFunc *f;
        if (!env->thumb || env->condexec_bits) { FZ_OFF(); return ran; }
        f = lookup(env->regs[15], &idx);
        if (!f || idx < f_lo || idx >= f_hi || !usable(f, idx)) { FZ_OFF(); n_tcg++; note(env->regs[15]); return ran; }
        n_calls++;
        if (quota && quota[idx] < quota_max) {
            /* young function: check this block against the emulator first */
            uint32_t l0 = aot_ram0_lim, l1 = aot_ram1_lim, l2 = aot_itcm_lim, l3 = aot_flash_lim;
            bool started;
            quota[idx]++; FZ_OFF();
            aot_ram0_lim = aot_ram1_lim = aot_itcm_lim = aot_flash_lim = 0; aot_verify = 1;
            started = verify_start(env, f);
            aot_verify = 0; aot_ram0_lim = l0; aot_ram1_lim = l1; aot_itcm_lim = l2; aot_flash_lim = l3;
            if (started) { cs->cflags_next_tb = (cs->tcg_cflags & ~CF_COUNT_MASK) | 1; return 2; }
            n_tcg++; return ran ? 2 : 0;
        }
        FZ_SYNC(env);
        if (f->fn(env) != AOT_ST_OK) {
            FZ_OFF();
            n_tcg++; note(env->regs[15] | 1);
            cs->cflags_next_tb = (cs->tcg_cflags & ~CF_COUNT_MASK) | 1;   /* just that instruction */
            return 2;
        }
        ran = 1;
        if (AOT_EXIT_REQ(env)) { FZ_OFF(); return 1; }
    }
}

#include <sys/resource.h>
static void stats(void)
{
    struct rusage ru;
    getrusage(RUSAGE_SELF, &ru);
    fprintf(stderr, "cpu user %.2f s sys %.2f s\n", ru.ru_utime.tv_sec + ru.ru_utime.tv_usec / 1e6, ru.ru_stime.tv_sec + ru.ru_stime.tv_usec / 1e6);
    if (!tcg_aot_hook) return;
    for (int e = 0; e < 256; e++) {
        if (exc_n[e] > 100) fprintf(stderr, "  exception %d: %" PRIu64 " entries, %.1f us each, %.2f s total\n", e, exc_n[e], exc_ns[e] / 1e3 / exc_n[e], exc_ns[e] / 1e9);
    }
    fprintf(stderr, "  thread mode: %.2f s\n", exc_ns[0] / 1e9);
    if (getenv("AOT_IO")) {
        for (int i = 0; i < 4096; i++) {
            if (io_hist[i].page) fprintf(stderr, "  io %08x: %" PRIu64 " reads %" PRIu64 " writes\n", io_hist[i].page << 14, io_hist[i].rd, io_hist[i].wr);
        }
    }
    fprintf(stderr, "AOT: %" PRIu64 " calls, %" PRIu64 " emulator fallbacks", n_calls, n_tcg);
    if (aot_verify || quota) {
        fprintf(stderr, "; checked blocks: %" PRIu64 " match, %" PRIu64 " MISMATCH, %" PRIu64 " not comparable, %" PRIu64 " lost",
                n_blocks_ok, n_blocks_bad, n_skipped, n_lost);
    }
    fprintf(stderr, "\n");
    for (int k = 0; k < 12; k++) {
        int best = 0;
        for (int i = 1; i < 65536; i++) if (hist[i].n > hist[best].n) best = i;
        if (!hist[best].n) break;
        fprintf(stderr, "  fallback at %08x%s: %" PRIu64 "\n", hist[best].pc & ~1u, hist[best].pc & 1 ? " (untranslated insn)" : " (no code)", hist[best].n);
        hist[best].n = 0;
    }
}

static uint8_t *ram_at(hwaddr a)
{
    MemoryRegionSection s = memory_region_find(get_system_memory(), a, 4);
    if (!s.mr || !memory_region_is_ram(s.mr)) { fprintf(stderr, "AOT: no RAM at %" HWADDR_PRIx "\n", a); exit(1); }
    return (uint8_t *)memory_region_get_ram_ptr(s.mr) + s.offset_within_region;
}

static void aot_start(Notifier *n, void *data)
{
    const char *mode = getenv("AOT");
    CPUState *cs = first_cpu;
    if (!mode) return;
    atexit(stats);
    if (!strcmp(mode, "0")) return;
    if (!strcmp(mode, "time")) { time_only = 1; }
    aot_itcm = ram_at(0); aot_ram0 = ram_at(AOT_RAM0); aot_ram1 = ram_at(AOT_RAM1); aot_flash = ram_at(AOT_FLASH);
    fn_state = g_malloc0(aot_nfuncs);
    if (getenv("AOT_LO")) f_lo = atoi(getenv("AOT_LO"));
    if (getenv("AOT_HI")) f_hi = atoi(getenv("AOT_HI"));
    if (!strcmp(mode, "check")) {
        aot_verify = 1;
    } else {
        if (!strncmp(mode, "quick", 5)) {
            quota = g_new0(uint32_t, aot_nfuncs);
            quota_max = mode[5] == '=' ? atoi(mode + 6) : 3000;
        }
        aot_ram0_lim = aot_ram1_lim = aot_itcm_lim = 0x80000u - 3;
        aot_flash_lim = 0x800000u - 3;
    }
    if (!time_only) cs->tcg_cflags |= CF_NO_GOTO_TB | CF_NO_GOTO_PTR | (aot_verify ? 1 : 0);
    tcg_aot_hook = run_hook;
    if (getenv("AOT_PROF")) {
        struct sigaction sa = { .sa_sigaction = prof_sig, .sa_flags = SA_SIGINFO | SA_RESTART };
        struct itimerval it = { { 0, 500 }, { 0, 500 } };
        prof_exc = atoi(getenv("AOT_PROF")); prof_env = cpu_env(cs);
        sigaction(SIGPROF, &sa, NULL); atexit(prof_dump); (void)it;
    }
    fprintf(stderr, "AOT: %u translated functions, mode %s\n", aot_nfuncs, mode);
}

static Notifier aot_notifier = { .notify = aot_start };
static void __attribute__((constructor)) aot_register(void)
{
    qemu_add_machine_init_done_notifier(&aot_notifier);
}
