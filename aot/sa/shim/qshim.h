/*
 * Just enough of the emulator's device API to build the board's peripheral
 * models into a standalone program: memory-mapped regions, timers on a
 * single thread, interrupt lines, a byte-stream backend, audio out, SD card.
 */
#ifndef QSHIM_H
#define QSHIM_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <inttypes.h>
#include <assert.h>

typedef uint64_t hwaddr;
#define HWADDR_PRIx PRIx64
#define KiB 1024
#define MiB (1024 * 1024)
#define NANOSECONDS_PER_SECOND 1000000000LL
#ifndef MIN
#define MIN(a, b) ((a) < (b) ? (a) : (b))
#define MAX(a, b) ((a) > (b) ? (a) : (b))
#endif
#define CLAMP(x, lo, hi) ((x) < (lo) ? (lo) : (x) > (hi) ? (hi) : (x))
#define ARRAY_SIZE(x) (sizeof(x) / sizeof((x)[0]))
#define DIV_ROUND_UP(n, d) (((n) + (d) - 1) / (d))
#define MAKE_64BIT_MASK(shift, length) (((~0ULL) >> (64 - (length))) << (shift))
#define likely(x) __builtin_expect(!!(x), 1)
#define unlikely(x) __builtin_expect(!!(x), 0)
#define QEMU_PACKED __attribute__((packed))
#define G_GNUC_UNUSED __attribute__((unused))
#define HOST_BIG_ENDIAN 0
#define container_of(ptr, type, member) ((type *)((char *)(ptr) - offsetof(type, member)))

static inline uint32_t extract32(uint32_t v, int start, int len) { return (v >> start) & (~0U >> (32 - len)); }
static inline uint64_t extract64(uint64_t v, int start, int len) { return (v >> start) & (~0ULL >> (64 - len)); }
static inline uint32_t deposit32(uint32_t v, int start, int len, uint32_t f)
{ uint32_t m = (~0U >> (32 - len)) << start; return (v & ~m) | ((f << start) & m); }
static inline uint64_t deposit64(uint64_t v, int start, int len, uint64_t f)
{ uint64_t m = (~0ULL >> (64 - len)) << start; return (v & ~m) | ((f << start) & m); }
static inline uint64_t muldiv64(uint64_t a, uint32_t b, uint32_t c) { return (uint64_t)(((__uint128_t)a * b) / c); }
static inline uint32_t ldl_le_p(const void *p) { uint32_t v; memcpy(&v, p, 4); return v; }
static inline uint16_t lduw_le_p(const void *p) { uint16_t v; memcpy(&v, p, 2); return v; }
static inline void stl_le_p(void *p, uint32_t v) { memcpy(p, &v, 4); }
static inline void stw_le_p(void *p, uint16_t v) { memcpy(p, &v, 2); }
static inline uint32_t ldl_be_p(const void *p) { uint32_t v; memcpy(&v, p, 4); return __builtin_bswap32(v); }
static inline void stl_be_p(void *p, uint32_t v) { v = __builtin_bswap32(v); memcpy(p, &v, 4); }
#define le32_to_cpu(x) (x)
#define cpu_to_le32(x) (x)
#define le16_to_cpu(x) (x)
#define cpu_to_le16(x) (x)
#define qatomic_read(p) (*(p))
#define qatomic_set(p, v) (*(p) = (v))

#define g_new0(type, n) ((type *)calloc((n), sizeof(type)))
#define g_new(type, n) ((type *)malloc((n) * sizeof(type)))
#define g_malloc0(n) calloc(1, (n))
#define g_malloc(n) malloc(n)
#define g_free(p) free(p)

#define SCALE_MS 1000000
#define SCALE_US 1000
#define SCALE_NS 1
#define rtc_clock QEMU_CLOCK_HOST
typedef struct GString { char *str; size_t len; } GString;
GString *g_string_new(const char *init);
void g_string_append_printf(GString *s, const char *fmt, ...);
#define g_autoptr(T) T *
#define DEFINE_TYPES(arr) static void __attribute__((constructor)) arr##_ctor(void) \
    { for (size_t i = 0; i < ARRAY_SIZE(arr); i++) type_register_static(&arr[i]); }

/* logging */
#define LOG_UNIMP 1
#define LOG_GUEST_ERROR 2
extern int qshim_log;
#define qemu_log_mask(mask, ...) do { if (qshim_log & (mask)) fprintf(stderr, __VA_ARGS__); } while (0)
#define qemu_log(...) fprintf(stderr, __VA_ARGS__)
#define error_report(...) do { fprintf(stderr, __VA_ARGS__); fputc('\n', stderr); } while (0)
#define warn_report(...) error_report(__VA_ARGS__)
typedef struct Error Error;
extern Error *error_fatal, *error_abort;

/* ---- objects: only what embedded device structs need */
typedef struct Object Object;
typedef struct ObjectClass ObjectClass;
typedef struct DeviceState DeviceState;
typedef struct Property { int unused; } Property;
typedef struct VMStateDescription VMStateDescription;
typedef struct DeviceClass {
    void (*realize)(DeviceState *dev, Error **errp);
    void (*legacy_reset)(DeviceState *dev);
    const char *desc;
    const VMStateDescription *vmsd;
    bool user_creatable;
    unsigned long categories[1];
} DeviceClass;
struct ObjectClass { DeviceClass dc; };
typedef struct TypeInfo {
    const char *name, *parent;
    size_t instance_size;
    void (*instance_init)(Object *obj);
    void (*class_init)(ObjectClass *klass, const void *data);
    ObjectClass *klass;
} TypeInfo;
struct Object { TypeInfo *type; };
typedef struct IRQState *qemu_irq;
typedef void (*qemu_irq_handler)(void *opaque, int n, int level);
struct IRQState { qemu_irq_handler handler; void *opaque; int n; };
struct DeviceState {
    Object parent_obj;
    struct IRQState *gpio_in; int n_gpio_in;
    qemu_irq *gpio_out; int n_gpio_out;
};
typedef struct MemoryRegion MemoryRegion;
typedef struct SysBusDevice {
    DeviceState parent_obj;
    MemoryRegion *mmio[8]; int n_mmio;
    qemu_irq *irqp[32]; int n_irq;
} SysBusDevice;

#define TYPE_SYS_BUS_DEVICE "sys-bus-device"
#define TYPE_DEVICE "device"
#define OBJECT(x) ((Object *)(x))
#define DEVICE(x) ((DeviceState *)(x))
#define SYS_BUS_DEVICE(x) ((SysBusDevice *)(x))
#define DEVICE_CLASS(k) (&(k)->dc)
#define OBJECT_DECLARE_SIMPLE_TYPE(State, NAME) \
    typedef struct State State; \
    static inline G_GNUC_UNUSED State *NAME(const void *obj) { return (State *)obj; }
#define DEVICE_CATEGORY_MISC 0
#define DEVICE_CATEGORY_USB 0
#define DEVICE_CATEGORY_INPUT 0
#define DEVICE_CATEGORY_SOUND 0
#define DEVICE_CATEGORY_STORAGE 0
#define set_bit(n, addr) ((void)0)
void type_register_static(const TypeInfo *info);
#define type_init(fn) static void __attribute__((constructor)) fn##_ctor(void) { fn(); }
void object_initialize_child(Object *parent, const char *name, void *child, const char *type);
bool sysbus_realize(SysBusDevice *dev, Error **errp);
void device_class_set_legacy_reset(DeviceClass *dc, void (*reset)(DeviceState *));
#define device_class_set_props(dc, props) ((void)(props))
#define DEFINE_PROP_CHR(name, State, field) { 0 }
#define DEFINE_PROP_BOOL(name, State, field, def) { 0 }
#define DEFINE_PROP_UINT32(name, State, field, def) { 0 }
#define DEFINE_AUDIO_PROPERTIES(State, field) { 0 }

/* ---- interrupt lines */
static inline void qemu_set_irq(qemu_irq irq, int level) { if (irq) irq->handler(irq->opaque, irq->n, level); }
static inline void qemu_irq_raise(qemu_irq irq) { qemu_set_irq(irq, 1); }
static inline void qemu_irq_lower(qemu_irq irq) { qemu_set_irq(irq, 0); }
static inline void qemu_irq_pulse(qemu_irq irq) { qemu_set_irq(irq, 1); qemu_set_irq(irq, 0); }
qemu_irq qemu_allocate_irq(qemu_irq_handler handler, void *opaque, int n);
void qdev_init_gpio_in(DeviceState *dev, qemu_irq_handler handler, int n);
void qdev_init_gpio_out(DeviceState *dev, qemu_irq *pins, int n);
qemu_irq qdev_get_gpio_in(DeviceState *dev, int n);
void qdev_connect_gpio_out(DeviceState *dev, int n, qemu_irq irq);
void sysbus_init_irq(SysBusDevice *dev, qemu_irq *p);
void sysbus_connect_irq(SysBusDevice *dev, int n, qemu_irq irq);

/* ---- memory-mapped regions */
typedef uint32_t MemTxResult;
typedef struct MemTxAttrs { int unspecified; } MemTxAttrs;
#define MEMTX_OK 0
#define MEMTX_ERROR 1
#define MEMTXATTRS_UNSPECIFIED ((MemTxAttrs){ 1 })
enum device_endian { DEVICE_NATIVE_ENDIAN, DEVICE_BIG_ENDIAN, DEVICE_LITTLE_ENDIAN };
typedef struct MemoryRegionOps {
    uint64_t (*read)(void *opaque, hwaddr addr, unsigned size);
    void (*write)(void *opaque, hwaddr addr, uint64_t data, unsigned size);
    enum device_endian endianness;
    struct { unsigned min_access_size, max_access_size; bool unaligned; } valid;
    struct { unsigned min_access_size, max_access_size; bool unaligned; } impl;
} MemoryRegionOps;
struct MemoryRegion {
    const MemoryRegionOps *ops; void *opaque; const char *name;
    uint64_t size; hwaddr base; uint8_t *ram; bool mapped;
};
void memory_region_init_io(MemoryRegion *mr, Object *owner, const MemoryRegionOps *ops,
                           void *opaque, const char *name, uint64_t size);
static inline uint64_t memory_region_size(MemoryRegion *mr) { return mr->size; }
static inline void *memory_region_get_ram_ptr(MemoryRegion *mr) { return mr->ram; }
static inline void memory_region_set_dirty(MemoryRegion *mr, hwaddr a, hwaddr n) { }
void sysbus_init_mmio(SysBusDevice *dev, MemoryRegion *mr);
void sysbus_mmio_map(SysBusDevice *dev, int n, hwaddr addr);
void qshim_map(MemoryRegion *mr, hwaddr addr);
typedef struct AddressSpace { int unused; } AddressSpace;
extern AddressSpace address_space_memory;
MemTxResult address_space_read(AddressSpace *as, hwaddr addr, MemTxAttrs attrs, void *buf, hwaddr len);
MemTxResult address_space_write(AddressSpace *as, hwaddr addr, MemTxAttrs attrs, const void *buf, hwaddr len);
/* CPU-side access to device registers; *ok is cleared when nothing is mapped */
uint32_t qshim_io_read(hwaddr addr, unsigned size, bool *ok);
void qshim_io_write(hwaddr addr, uint32_t val, unsigned size, bool *ok);
/* guest RAM lookup provided by the board */
uint8_t *qshim_ram_ptr(hwaddr addr, hwaddr len, bool write);

/* ---- timers */
typedef enum { QEMU_CLOCK_REALTIME, QEMU_CLOCK_VIRTUAL, QEMU_CLOCK_HOST } QEMUClockType;
typedef void QEMUTimerCB(void *opaque);
typedef struct QEMUTimer {
    QEMUTimerCB *cb; void *opaque; int64_t expire; bool pending;
    struct QEMUTimer *next;
} QEMUTimer;
int64_t qemu_clock_get_ns(QEMUClockType type);
static inline int64_t qemu_clock_get_ms(QEMUClockType t) { return qemu_clock_get_ns(t) / 1000000; }
static inline int64_t get_clock(void) { return qemu_clock_get_ns(QEMU_CLOCK_REALTIME); }
QEMUTimer *timer_new_ns(QEMUClockType type, QEMUTimerCB *cb, void *opaque);
void timer_mod(QEMUTimer *t, int64_t expire_ns);
void timer_del(QEMUTimer *t);
static inline bool timer_pending(QEMUTimer *t) { return t->pending; }
/* run expired timers; returns the next deadline or INT64_MAX */
int64_t qshim_run_timers(void);
void qshim_clock_slept(int64_t intended_ns);   /* guest nanoseconds the caller meant to sleep */
void qshim_clock_set_rate(double rate);   /* 1.0 = host speed; call on the guest's thread */
extern int64_t qshim_deadline;

/* periodic down counter */
typedef struct ptimer_state ptimer_state;
typedef void (*ptimer_cb)(void *opaque);
#define PTIMER_POLICY_LEGACY 0
#define PTIMER_POLICY_WRAP_AFTER_ONE_PERIOD 0
#define PTIMER_POLICY_CONTINUOUS_TRIGGER 0
#define PTIMER_POLICY_NO_IMMEDIATE_TRIGGER 0
#define PTIMER_POLICY_NO_IMMEDIATE_RELOAD 0
#define PTIMER_POLICY_NO_COUNTER_ROUND_DOWN 0
#define PTIMER_POLICY_TRIGGER_ONLY_ON_DECREMENT 0
ptimer_state *ptimer_init(ptimer_cb cb, void *opaque, uint8_t policy);
void ptimer_transaction_begin(ptimer_state *s);
void ptimer_transaction_commit(ptimer_state *s);
void ptimer_set_freq(ptimer_state *s, uint32_t freq);
void ptimer_set_limit(ptimer_state *s, uint64_t limit, int reload);
void ptimer_set_count(ptimer_state *s, uint64_t count);
uint64_t ptimer_get_count(ptimer_state *s);
void ptimer_run(ptimer_state *s, int oneshot);
void ptimer_stop(ptimer_state *s);

/* ---- byte-stream backend (a Unix socket) */
typedef int IOCanReadHandler(void *opaque);
typedef void IOReadHandler(void *opaque, const uint8_t *buf, int size);
typedef void IOEventHandler(void *opaque, int event);
typedef struct CharFrontend {
    int listen_fd, fd;
    void (*out)(void *user, const uint8_t *data, int len); void *out_user;   /* in-process peer */
    struct QshimPipe *in;
    IOCanReadHandler *can_read; IOReadHandler *read; void *opaque;
    struct CharFrontend *next;
} CharFrontend;
typedef CharFrontend CharBackend;
void qemu_chr_fe_set_handlers(CharFrontend *c, IOCanReadHandler *can_read, IOReadHandler *read,
                              IOEventHandler *event, void *be_change, void *opaque,
                              void *context, bool set_open);
int qemu_chr_fe_write_all(CharFrontend *c, const uint8_t *buf, int len);
void qemu_chr_fe_accept_input(CharFrontend *c);
bool qshim_chr_listen(CharFrontend *c, const char *path);
void qshim_chr_attach(CharFrontend *c, void (*out)(void *, const uint8_t *, int), void *user);
int qshim_chr_feed(CharFrontend *c, const uint8_t *data, int len);      /* any thread */
void qshim_chr_poll(void);

/* ---- audio out */
typedef struct AudioBackend AudioBackend;
typedef struct SWVoiceOut SWVoiceOut;
typedef enum { AUDIO_FORMAT_U8, AUDIO_FORMAT_S8, AUDIO_FORMAT_U16, AUDIO_FORMAT_S16, AUDIO_FORMAT_S32 } AudioFormat;
struct audsettings { int freq; int nchannels; AudioFormat fmt; int endianness; };
typedef void audio_callback_fn(void *opaque, int avail);
SWVoiceOut *audio_be_open_out(AudioBackend *be, SWVoiceOut *sw, const char *name, void *opaque,
                              audio_callback_fn *cb, const struct audsettings *as);
size_t audio_be_write(AudioBackend *be, SWVoiceOut *sw, void *buf, size_t size);
void audio_be_set_active_out(AudioBackend *be, SWVoiceOut *sw, bool on);
void qshim_audio_poll(void);
AudioBackend *qshim_audio_backend(void);
AudioBackend *qshim_audio_callback(void (*cb)(void *, const int16_t *, int), void *user);

/* ---- SD card */
typedef struct SDRequest { uint8_t cmd; uint32_t arg; uint8_t crc; } SDRequest;
typedef struct SDBus { int unused; } SDBus;
#define TYPE_SD_BUS "sd-bus"
size_t sdbus_do_command(SDBus *bus, SDRequest *req, uint8_t *resp, size_t respsz);
void sdbus_read_data(SDBus *bus, void *buf, size_t len);
void sdbus_write_data(SDBus *bus, const void *buf, size_t len);
bool sdbus_get_inserted(SDBus *bus);
bool sdbus_data_ready(SDBus *bus);
#define qbus_init(bus, size, type, dev, name) ((void)0)
bool qshim_sd_open(const char *path);

#endif
