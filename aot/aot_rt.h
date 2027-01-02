/*
 * Runtime interface for code produced by lift.py.
 * Guest state lives in the emulator's CPUARMState; the generated functions
 * keep the registers they use in locals and write them back on every exit.
 */
#ifndef AOT_RT_H
#define AOT_RT_H

#ifdef AOT_STANDALONE
/* no emulator underneath: the runtime in sa/ provides the CPU state and devices */
#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include <math.h>
#define likely(x) __builtin_expect(!!(x), 1)
#define unlikely(x) __builtin_expect(!!(x), 0)
typedef struct CPUARMState {
    uint32_t regs[16];
    uint32_t NF, ZF, CF, VF, QF, GE;
    uint32_t thumb, condexec_bits;
    uint32_t s[32];
    uint32_t fpnzcv, fpscr;             /* fpscr without the NZCV bits */
    uint32_t exclusive_addr, exclusive_val;
    uint32_t primask, basepri, faultmask, control;
} CPUARMState;
#else
#include "qemu/osdep.h"
#include "cpu.h"
#include <math.h>
#endif

enum { AOT_ST_OK = 0, AOT_ST_TCG = 1, AOT_ST_MISS = 2 };

typedef struct { uint32_t addr; uint32_t len; } AotRange;
typedef struct AotFunc {
    int (*fn)(CPUARMState *env);
    const AotRange *ranges;
    unsigned nranges;
    uint32_t crc;
    uint32_t entry;
} AotFunc;
typedef struct { uint32_t base; uint32_t n; const uint16_t *idx; } AotMap;

extern const AotFunc *const aot_funcs[];
extern const unsigned aot_nfuncs;
extern const AotMap aot_maps[];
extern const unsigned aot_nmaps;

/* direct-mapped memory: limits are zero while checking against the emulator */
extern uint8_t *aot_ram0, *aot_ram1, *aot_itcm, *aot_flash;
extern uint32_t aot_ram0_lim, aot_ram1_lim, aot_itcm_lim, aot_flash_lim;
#ifdef AOT_STANDALONE
#define aot_verify 0
#else
extern int aot_verify, aot_count;
#endif

uint32_t aot_ld_slow(CPUARMState *env, uint32_t a, int size);
void aot_st_slow(CPUARMState *env, uint32_t a, uint32_t v, int size);
bool aot_fp_slow(CPUARMState *env);

#define AOT_RAM0 0x20000000u
#define AOT_RAM1 0x20200000u
#define AOT_FLASH 0x60000000u

#define AOT_LD(name, type, size)                                            \
static inline uint32_t name(CPUARMState *env, uint32_t a)                   \
{                                                                           \
    type v;                                                                 \
    if (likely(a - AOT_RAM0 < aot_ram0_lim)) {                              \
        memcpy(&v, aot_ram0 + (a - AOT_RAM0), size);                        \
    } else if (a - AOT_RAM1 < aot_ram1_lim) {                               \
        memcpy(&v, aot_ram1 + (a - AOT_RAM1), size);                        \
    } else if (a < aot_itcm_lim) {                                          \
        memcpy(&v, aot_itcm + a, size);                                     \
    } else if (a - AOT_FLASH < aot_flash_lim) {                             \
        memcpy(&v, aot_flash + (a - AOT_FLASH), size);                      \
    } else {                                                                \
        return aot_ld_slow(env, a, size);                                   \
    }                                                                       \
    return v;                                                               \
}
AOT_LD(aot_ld32, uint32_t, 4)
AOT_LD(aot_ld16, uint16_t, 2)
AOT_LD(aot_ld8, uint8_t, 1)

#define AOT_ST(name, type, size)                                            \
static inline void name(CPUARMState *env, uint32_t a, uint32_t val)         \
{                                                                           \
    type v = val;                                                           \
    if (likely(a - AOT_RAM0 < aot_ram0_lim)) {                              \
        memcpy(aot_ram0 + (a - AOT_RAM0), &v, size);                        \
    } else if (a - AOT_RAM1 < aot_ram1_lim) {                               \
        memcpy(aot_ram1 + (a - AOT_RAM1), &v, size);                        \
    } else {                                                                \
        aot_st_slow(env, a, val, size);                                     \
    }                                                                       \
}
AOT_ST(aot_st32, uint32_t, 4)
AOT_ST(aot_st16, uint16_t, 2)
AOT_ST(aot_st8, uint8_t, 1)

#define AOT_SP (env->regs[13])         /* always live, so an interrupt can be taken anywhere */
int aot_icall(CPUARMState *env, uint32_t target);

#ifdef AOT_STANDALONE
#define AOT_S(env, k) ((env)->s[k])
#define AOT_FPNZCV_GET(env) ((env)->fpnzcv)
#define AOT_FPNZCV_SET(env, v) ((env)->fpnzcv = (v))
extern int aot_budget;
void aot_service(CPUARMState *env);
void aot_untranslated(CPUARMState *env, uint32_t pc) __attribute__((noreturn));
void aot_cps(CPUARMState *env, int disable, int fault);
uint32_t aot_mrs(CPUARMState *env, int sysm);
void aot_msr(CPUARMState *env, int sysm, uint32_t v);
void aot_wfi(CPUARMState *env);
uint32_t aot_vmrs(CPUARMState *env, uint32_t fpnzcv);
uint32_t aot_vmsr(CPUARMState *env, uint32_t v);
#define AOT_POLL() do { if (unlikely(--aot_budget <= 0)) aot_service(env); } while (0)
#define AOT_TCG(a) aot_untranslated(env, a)
#define AOT_TCG_IT(a, it) aot_untranslated(env, a)
#define AOT_TCG_SELF(a) aot_untranslated(env, a)
#define AOT_JUMP(a, label) goto label
#define AOT_BACK(a, label) do { AOT_POLL(); goto label; } while (0)
#define AOT_I(n) do { } while (0)
#define AOT_FP_ACCESS(a, it) do { } while (0)
#define AOT_SYS(a, stmt) do { stmt; } while (0)
/* an exception return value in pc ends the handler: hand it to whoever started it */
#define AOT_TARGET(t, a) do { if (unlikely(!((t) & 1))) aot_untranslated(env, a); \
                              if (unlikely((t) >= 0xf0000000u)) AOT_LEAVE(t); } while (0)
#else
/* S registers overlay the emulator's D registers (little-endian host) */
#define AOT_S(env, k) (((uint32_t *)&(env)->vfp.zregs[(k) >> 2].d[((k) >> 1) & 1])[(k) & 1])
#define AOT_FPNZCV_GET(env) ((uint32_t)((env)->vfp.fpsr >> 28) & 0xf)
#define AOT_FPNZCV_SET(env, v) ((env)->vfp.fpsr = ((env)->vfp.fpsr & ~0xf0000000ull) | ((uint64_t)(v) << 28))
#define AOT_SYS(a, stmt) AOT_TCG_SELF(a)
#define AOT_TARGET(t, a) do { if (unlikely(!((t) & 1) || (t) >= 0xf0000000u)) AOT_TCG_SELF(a); } while (0)
#endif

#define AOT_LEAVE(a) do { npc = (a); goto out; } while (0)
#ifndef AOT_STANDALONE
#define AOT_TCG(a) do { npc = (a); st = AOT_ST_TCG; goto out; } while (0)
#define AOT_TCG_IT(a, it) do { env->condexec_bits = (it); AOT_TCG(a); } while (0)
#define AOT_TCG_SELF(a) do { aot_count--; AOT_TCG(a); } while (0)
#define AOT_JUMP(a, label) do { if (unlikely(aot_verify)) AOT_LEAVE(a); goto label; } while (0)
#define AOT_EXIT_REQ(env) ((int32_t)qatomic_read(&env_cpu(env)->neg.icount_decr.u32) < 0)
#define AOT_BACK(a, label) do { if (unlikely(aot_verify | AOT_EXIT_REQ(env))) AOT_LEAVE(a); goto label; } while (0)
#endif
#define AOT_BLOCK() do { } while (0)
/* once per turn of the guest's main loop (lift.py --idle-point) */
#ifdef AOT_STANDALONE
void aot_idle_point(CPUARMState *env);
#define AOT_IDLE_POINT() aot_idle_point(env)
#else
#define AOT_IDLE_POINT() do { } while (0)
#endif
/* direct call: the callee comes back with pc at our return address, or something else happened */
extern uint8_t *aot_ok;
#define AOT_CALL(fn, idx, target, ret) do {                                 \
    if (unlikely(aot_verify | (aot_ok[idx] != 1))) AOT_LEAVE(target);       \
    AOT_SAVE(); env->regs[15] = (target); st = fn(env);                     \
    if (unlikely(st != AOT_ST_OK || env->regs[15] != (ret))) return st;     \
    AOT_LOAD();                                                             \
} while (0)
#define AOT_TAIL(fn, idx, target) do {                                      \
    if (unlikely(aot_verify | (aot_ok[idx] != 1))) AOT_LEAVE(target);       \
    AOT_SAVE(); env->regs[15] = (target); return fn(env);                   \
} while (0)
/* indirect call: through the lookup table when the target is a known function entry */
#define AOT_CALLR(target, ret) do {                                         \
    if (unlikely(aot_verify)) AOT_LEAVE(target);                            \
    AOT_SAVE(); env->regs[15] = (target); st = aot_icall(env, (target));    \
    if (unlikely(st != AOT_ST_OK || env->regs[15] != (ret))) return st;     \
    AOT_LOAD();                                                             \
} while (0)
#define AOT_NOCALL(fn, idx, target, ret) AOT_LEAVE(target)
#define AOT_NOTAIL(fn, idx, target) AOT_LEAVE(target)
#ifndef AOT_STANDALONE
#define AOT_I(n) do { if (unlikely(aot_verify)) aot_count += (n); } while (0)
/* FP may be used directly only once the emulator has set up the FP context */
#define AOT_FP_READY(env) (((env)->v7m.control[M_REG_S] & 4) && !((env)->v7m.fpccr[0] & 1) && \
                           (((env)->vfp.fpcr & 0x07c00000u) == 0 || ((env)->vfp.fpcr & 0x07c00000u) == 0x03000000u))
#define AOT_FP_ACCESS(a, it) do { if (unlikely(!AOT_FP_READY(env)) && aot_fp_slow(env)) AOT_TCG_IT(a, it); } while (0)
#endif

static inline float aot_f(uint32_t u) { float f; memcpy(&f, &u, 4); return f; }
static inline uint32_t aot_u(float f) { uint32_t u; memcpy(&u, &f, 4); return u; }
static inline double aot_d(uint32_t lo, uint32_t hi) { uint64_t u = ((uint64_t)hi << 32) | lo; double d; memcpy(&d, &u, 8); return d; }
static inline uint64_t aot_ud(double d) { uint64_t u; memcpy(&u, &d, 8); return u; }

static inline uint32_t aot_ror(uint32_t v, unsigned n) { return (v >> n) | (v << (32 - n)); }
static inline uint32_t aot_rbit(uint32_t v)
{
    v = ((v >> 1) & 0x55555555u) | ((v & 0x55555555u) << 1);
    v = ((v >> 2) & 0x33333333u) | ((v & 0x33333333u) << 2);
    v = ((v >> 4) & 0x0f0f0f0fu) | ((v & 0x0f0f0f0fu) << 4);
    return __builtin_bswap32(v);
}
static inline uint32_t aot_sdiv(uint32_t a, uint32_t b)
{
    if (b == 0) return 0;
    if (a == 0x80000000u && b == 0xffffffffu) return a;
    return (uint32_t)((int32_t)a / (int32_t)b);
}
/* register-specified shifts: amount is 0..255, carry updated in place */
static inline uint32_t aot_lsl(uint32_t v, uint32_t n, uint32_t *c)
{
    if (n == 0) return v;
    if (n < 32) { *c = (v >> (32 - n)) & 1; return v << n; }
    *c = n == 32 ? v & 1 : 0; return 0;
}
static inline uint32_t aot_lsr(uint32_t v, uint32_t n, uint32_t *c)
{
    if (n == 0) return v;
    if (n < 32) { *c = (v >> (n - 1)) & 1; return v >> n; }
    *c = n == 32 ? v >> 31 : 0; return 0;
}
static inline uint32_t aot_asr(uint32_t v, uint32_t n, uint32_t *c)
{
    if (n == 0) return v;
    if (n < 32) { *c = (v >> (n - 1)) & 1; return (uint32_t)((int32_t)v >> n); }
    *c = v >> 31; return (uint32_t)((int32_t)v >> 31);
}
static inline uint32_t aot_ror_r(uint32_t v, uint32_t n, uint32_t *c)
{
    if (n == 0) return v;
    n &= 31;
    if (n) v = (v >> n) | (v << (32 - n));
    *c = v >> 31; return v;
}

/* NZCV nibble of a floating-point compare */
static inline uint32_t aot_fcmpf(float a, float b) { return a == b ? 6 : a < b ? 8 : a > b ? 2 : 3; }
static inline uint32_t aot_fcmpd(double a, double b) { return a == b ? 6 : a < b ? 8 : a > b ? 2 : 3; }
static inline int32_t aot_d2s(double d)
{
    if (d != d) return 0;
    if (d >= 2147483647.0) return INT32_MAX;
    if (d <= -2147483648.0) return INT32_MIN;
    return (int32_t)d;
}
static inline uint32_t aot_d2u(double d)
{
    if (!(d > 0)) return 0;
    if (d >= 4294967295.0) return UINT32_MAX;
    return (uint32_t)d;
}
static inline int32_t aot_f2s(float f) { return aot_d2s(f); }
static inline uint32_t aot_f2u(float f) { return aot_d2u(f); }
static inline float aot_fmaf(float a, float b, float c) { return __builtin_fmaf(a, b, c); }
static inline double aot_fmad(double a, double b, double c) { return __builtin_fma(a, b, c); }
static inline float aot_mlaf(float a, float b, float c) { volatile float p = a * b; return c + p; }
static inline double aot_mlad(double a, double b, double c) { volatile double p = a * b; return c + p; }
/* maxNum/minNum: a quiet NaN loses against a number; -0 < +0 */
static inline float aot_maxf(float a, float b)
{
    if (a != a) return b != b ? a : b;
    if (b != b) return a;
    if (a == b) return signbit(a) ? b : a;
    return a > b ? a : b;
}
static inline float aot_minf(float a, float b)
{
    if (a != a) return b != b ? a : b;
    if (b != b) return a;
    if (a == b) return signbit(a) ? a : b;
    return a < b ? a : b;
}
static inline double aot_maxd(double a, double b)
{
    if (a != a) return b != b ? a : b;
    if (b != b) return a;
    if (a == b) return signbit(a) ? b : a;
    return a > b ? a : b;
}
static inline double aot_mind(double a, double b)
{
    if (a != a) return b != b ? a : b;
    if (b != b) return a;
    if (a == b) return signbit(a) ? a : b;
    return a < b ? a : b;
}

#endif
