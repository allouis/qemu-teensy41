/* Implementation of the device API in shim/qshim.h. Everything runs on one thread. */
#include "qshim.h"
#include <stdarg.h>
#include <time.h>
#include <unistd.h>
#include <fcntl.h>
#include <errno.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <signal.h>
#ifndef MSG_NOSIGNAL          /* macOS: the signal is ignored instead, see below */
#define MSG_NOSIGNAL 0
#define SA_IGNORE_SIGPIPE 1
#endif
#include <pthread.h>

int qshim_log;
Error *error_fatal, *error_abort;
AddressSpace address_space_memory;

/* ---- objects */
static TypeInfo types[64];
static int ntypes;

void type_register_static(const TypeInfo *info)
{
    assert(ntypes < 64);
    types[ntypes++] = *info;
}

void device_class_set_legacy_reset(DeviceClass *dc, void (*reset)(DeviceState *)) { dc->legacy_reset = reset; }

void object_initialize_child(Object *parent, const char *name, void *child, const char *type)
{
    for (int i = 0; i < ntypes; i++) {
        TypeInfo *t = &types[i];
        if (strcmp(t->name, type)) continue;
        memset(child, 0, t->instance_size);
        ((Object *)child)->type = t;
        if (!t->klass) {
            t->klass = calloc(1, sizeof(ObjectClass));
            if (t->class_init) t->class_init(t->klass, NULL);
        }
        if (t->instance_init) t->instance_init(child);
        return;
    }
    fprintf(stderr, "unknown device type %s\n", type);
    exit(1);
}

bool sysbus_realize(SysBusDevice *dev, Error **errp)
{
    DeviceClass *dc = &OBJECT(dev)->type->klass->dc;
    if (dc->realize) dc->realize(DEVICE(dev), errp);
    if (dc->legacy_reset) dc->legacy_reset(DEVICE(dev));
    return true;
}

GString *g_string_new(const char *init) { GString *s = calloc(1, sizeof(*s)); s->str = calloc(1, 1); return s; }
void g_string_append_printf(GString *s, const char *fmt, ...)
{
    char tmp[256]; va_list ap; int n;
    va_start(ap, fmt); n = vsnprintf(tmp, sizeof tmp, fmt, ap); va_end(ap);
    s->str = realloc(s->str, s->len + n + 1); memcpy(s->str + s->len, tmp, n + 1); s->len += n;
}

/* ---- interrupt lines */
qemu_irq qemu_allocate_irq(qemu_irq_handler handler, void *opaque, int n)
{
    qemu_irq irq = calloc(1, sizeof(*irq));
    irq->handler = handler; irq->opaque = opaque; irq->n = n;
    return irq;
}
void qdev_init_gpio_in(DeviceState *dev, qemu_irq_handler handler, int n)
{
    dev->gpio_in = calloc(n, sizeof(struct IRQState)); dev->n_gpio_in = n;
    for (int i = 0; i < n; i++) { dev->gpio_in[i].handler = handler; dev->gpio_in[i].opaque = dev; dev->gpio_in[i].n = i; }
}
void qdev_init_gpio_out(DeviceState *dev, qemu_irq *pins, int n) { dev->gpio_out = pins; dev->n_gpio_out = n; }
qemu_irq qdev_get_gpio_in(DeviceState *dev, int n) { assert(n < dev->n_gpio_in); return &dev->gpio_in[n]; }
void qdev_connect_gpio_out(DeviceState *dev, int n, qemu_irq irq) { assert(n < dev->n_gpio_out); dev->gpio_out[n] = irq; }
void sysbus_init_irq(SysBusDevice *dev, qemu_irq *p) { assert(dev->n_irq < 32); dev->irqp[dev->n_irq++] = p; }
void sysbus_connect_irq(SysBusDevice *dev, int n, qemu_irq irq) { assert(n < dev->n_irq); *dev->irqp[n] = irq; }

/* ---- memory-mapped regions */
static MemoryRegion *regions[128];
static int nregions;
#define PAGE_LO 0x40000000u
#define NPAGES 1024                       /* 4 KiB pages covering the peripheral bus */
static MemoryRegion *page[NPAGES];

void memory_region_init_io(MemoryRegion *mr, Object *owner, const MemoryRegionOps *ops,
                           void *opaque, const char *name, uint64_t size)
{
    memset(mr, 0, sizeof(*mr));
    mr->ops = ops; mr->opaque = opaque; mr->name = name; mr->size = size;
}
void sysbus_init_mmio(SysBusDevice *dev, MemoryRegion *mr) { assert(dev->n_mmio < 8); dev->mmio[dev->n_mmio++] = mr; }
void qshim_map(MemoryRegion *mr, hwaddr addr)
{
    assert(nregions < 128);
    mr->base = addr; mr->mapped = true; regions[nregions++] = mr;
    if ((addr & 0xfff) == 0 && (mr->size & 0xfff) == 0) {
        for (hwaddr a = addr; a < addr + mr->size; a += 0x1000) {
            if (a - PAGE_LO < NPAGES * 0x1000ull) page[(a - PAGE_LO) >> 12] = mr;
        }
    }
}
void sysbus_mmio_map(SysBusDevice *dev, int n, hwaddr addr) { assert(n < dev->n_mmio); qshim_map(dev->mmio[n], addr); }

static MemoryRegion *find(hwaddr addr)
{
    if (addr - PAGE_LO < NPAGES * 0x1000ull && page[(addr - PAGE_LO) >> 12]) return page[(addr - PAGE_LO) >> 12];
    for (int i = nregions - 1; i >= 0; i--) {
        if (addr - regions[i]->base < regions[i]->size) return regions[i];
    }
    return NULL;
}

/* same splitting rules as the emulator: access in units the device implements */
uint32_t qshim_io_read(hwaddr addr, unsigned size, bool *ok)
{
    MemoryRegion *mr = find(addr);
    unsigned lo, hi, unit; uint64_t val = 0;
    if (!mr) { *ok = false; return 0; }
    lo = mr->ops->impl.min_access_size ? mr->ops->impl.min_access_size : 1;
    hi = mr->ops->impl.max_access_size ? mr->ops->impl.max_access_size : 4;
    unit = CLAMP(size, lo, hi); addr -= mr->base;
    for (unsigned i = 0; i < size; i += unit) {
        uint64_t mask = unit >= 8 ? ~0ULL : (1ULL << (unit * 8)) - 1;
        val |= (mr->ops->read(mr->opaque, addr + i, unit) & mask) << (i * 8);
    }
    return size >= 4 ? (uint32_t)val : (uint32_t)(val & ((1u << (size * 8)) - 1));
}
void qshim_io_write(hwaddr addr, uint32_t val, unsigned size, bool *ok)
{
    MemoryRegion *mr = find(addr);
    unsigned lo, hi, unit;
    if (!mr) { *ok = false; return; }
    lo = mr->ops->impl.min_access_size ? mr->ops->impl.min_access_size : 1;
    hi = mr->ops->impl.max_access_size ? mr->ops->impl.max_access_size : 4;
    unit = CLAMP(size, lo, hi); addr -= mr->base;
    for (unsigned i = 0; i < size; i += unit) {
        uint64_t mask = unit >= 8 ? ~0ULL : (1ULL << (unit * 8)) - 1;
        mr->ops->write(mr->opaque, addr + i, ((uint64_t)val >> (i * 8)) & mask, unit);
    }
}

MemTxResult address_space_read(AddressSpace *as, hwaddr addr, MemTxAttrs attrs, void *buf, hwaddr len)
{
    uint8_t *p = qshim_ram_ptr(addr, len, false), *b = buf;
    bool ok = true;
    if (p) { memcpy(buf, p, len); return MEMTX_OK; }
    for (hwaddr i = 0; i < len; i++) b[i] = qshim_io_read(addr + i, 1, &ok);
    return ok ? MEMTX_OK : MEMTX_ERROR;
}
MemTxResult address_space_write(AddressSpace *as, hwaddr addr, MemTxAttrs attrs, const void *buf, hwaddr len)
{
    uint8_t *p = qshim_ram_ptr(addr, len, true); const uint8_t *b = buf;
    bool ok = true;
    if (p) { memcpy(p, buf, len); return MEMTX_OK; }
    for (hwaddr i = 0; i < len; i++) qshim_io_write(addr + i, b[i], 1, &ok);
    return ok ? MEMTX_OK : MEMTX_ERROR;
}

/* ---- timers: a list sorted by expiry */
static QEMUTimer *timers;
int64_t qshim_deadline = INT64_MAX;
/*
 * Guest time follows the host's monotonic clock, with two refinements.
 *
 * Its rate can be trimmed (qshim_clock_set_rate), so the guest can be
 * locked to another clock such as a sound card's.
 *
 * It never jumps. If this thread was held up (descheduled, blocked in a
 * file write, overslept), delivering the missed time in one lump would
 * make every timer come due at once, and the guest's audio path, which
 * expects its clocks to tick in step, drops or pads samples. Instead the
 * missed time is owed, and paid back by letting guest time run at up to
 * CLK_CATCH_UP times normal speed, in steps of at most CLK_MAX_STEP_NS.
 * Meanwhile the guest runs a little behind the host and whoever plays the
 * audio absorbs that in its buffer.
 */
#define CLK_MAX_STEP_NS 100000     /* normal gaps between clock reads are a few microseconds */
#define CLK_CATCH_UP 2             /* leaves the guest enough host time to do its work per unit of guest time */
#define CLK_MAX_DEBT_NS 200000000  /* further behind than this: give up and resynchronise */
static int64_t clk_last_host, clk_virt, clk_debt;
static double clk_rate = 1.0;
static int clk_slow = 1;
static int64_t host_mono(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return ts.tv_sec * 1000000000LL + ts.tv_nsec;
}
static int64_t virt_now(void)
{
    int64_t now = host_mono(), dt, owed, step;
    if (!clk_last_host) {
        clk_last_host = now; clk_virt = 1;
        if (getenv("SA_TIMESCALE")) clk_slow = atoi(getenv("SA_TIMESCALE"));   /* n times slower, for testing */
    }
    dt = now - clk_last_host; clk_last_host = now;
    owed = (int64_t)((double)dt * clk_rate) + clk_debt;
    step = MIN(owed, MIN(dt * CLK_CATCH_UP, (int64_t)CLK_MAX_STEP_NS * clk_slow));
    clk_virt += step; clk_debt = owed - step;
    if (clk_debt > (int64_t)CLK_MAX_DEBT_NS * clk_slow) clk_debt = 0;
    return clk_virt;
}
/* After sleeping on purpose: the intended time did pass for the guest; a long oversleep is owed. */
void qshim_clock_slept(int64_t intended_ns)
{
    int64_t now = host_mono(), dt = now - clk_last_host;
    clk_last_host = now;
    /* a sleep always overshoots a little; up to one ordinary step of that simply counts */
    intended_ns = MIN(intended_ns * clk_slow + (int64_t)CLK_MAX_STEP_NS * clk_slow, dt);
    clk_virt += (int64_t)((double)intended_ns * clk_rate);
    clk_debt += (int64_t)((double)(dt - intended_ns) * clk_rate);
}
void qshim_clock_set_rate(double rate) { clk_rate = rate; }
int64_t qemu_clock_get_ns(QEMUClockType type)
{
    struct timespec ts;
    if (type == QEMU_CLOCK_HOST) { clock_gettime(CLOCK_REALTIME, &ts); return ts.tv_sec * 1000000000LL + ts.tv_nsec; }
    return virt_now() / clk_slow;
}
QEMUTimer *timer_new_ns(QEMUClockType type, QEMUTimerCB *cb, void *opaque)
{
    QEMUTimer *t = calloc(1, sizeof(*t)); t->cb = cb; t->opaque = opaque; return t;
}
void timer_del(QEMUTimer *t)
{
    if (!t->pending) return;
    for (QEMUTimer **p = &timers; *p; p = &(*p)->next) {
        if (*p == t) { *p = t->next; break; }
    }
    t->pending = false;
}
extern int aot_budget;
void timer_mod(QEMUTimer *t, int64_t expire)
{
    QEMUTimer **p;
    timer_del(t);
    t->expire = expire; t->pending = true;
    for (p = &timers; *p && (*p)->expire <= expire; p = &(*p)->next) { }
    t->next = *p; *p = t;
    if (timers == t) { qshim_deadline = expire; aot_budget = 0; }   /* new earliest deadline: look at the clock soon */
}
int64_t qshim_run_timers(void)
{
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    while (timers && timers->expire <= now) {
        QEMUTimer *t = timers;
        timers = t->next; t->pending = false;
        t->cb(t->opaque);
    }
    return qshim_deadline = timers ? timers->expire : INT64_MAX;
}

struct ptimer_state {
    QEMUTimer *t; ptimer_cb cb; void *opaque;
    uint32_t freq; uint64_t limit, count; int64_t start; bool running, oneshot;
};
static int64_t pt_period(ptimer_state *s, uint64_t ticks) { return s->freq ? (int64_t)((__uint128_t)ticks * 1000000000ull / s->freq) : INT64_MAX / 4; }
static void pt_arm(ptimer_state *s)
{
    s->start = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    timer_mod(s->t, s->start + pt_period(s, s->count ? s->count : 1));
}
static void pt_hit(void *opaque)
{
    ptimer_state *s = opaque;
    s->count = s->limit;
    if (s->oneshot || !s->limit) {
        s->running = false;
    } else {
        /* The next period starts when this one was due, not when the callback
           got to run: otherwise every late callback would slow the timer down. */
        int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL), due = s->t->expire;
        if (now - due > 50 * 1000000) due = now;       /* hopelessly late: start afresh */
        s->start = due;
        timer_mod(s->t, due + pt_period(s, s->count));
    }
    s->cb(s->opaque);
}
ptimer_state *ptimer_init(ptimer_cb cb, void *opaque, uint8_t policy)
{
    ptimer_state *s = calloc(1, sizeof(*s)); s->cb = cb; s->opaque = opaque;
    s->t = timer_new_ns(QEMU_CLOCK_VIRTUAL, pt_hit, s); return s;
}
uint64_t ptimer_get_count(ptimer_state *s)
{
    uint64_t done;
    if (!s->running || !s->freq) return s->count;
    done = (uint64_t)((__uint128_t)(qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) - s->start) * s->freq / 1000000000ull);
    return done >= s->count ? 0 : s->count - done;
}
void ptimer_transaction_begin(ptimer_state *s) { if (s->running) { s->count = ptimer_get_count(s); timer_del(s->t); } }
void ptimer_transaction_commit(ptimer_state *s) { if (s->running) pt_arm(s); }
void ptimer_set_freq(ptimer_state *s, uint32_t freq) { s->freq = freq; }
void ptimer_set_limit(ptimer_state *s, uint64_t limit, int reload) { s->limit = limit; if (reload) s->count = limit; }
void ptimer_set_count(ptimer_state *s, uint64_t count) { s->count = count; }
void ptimer_run(ptimer_state *s, int oneshot) { s->running = true; s->oneshot = oneshot; if (!s->count) s->count = s->limit; }
void ptimer_stop(ptimer_state *s) { if (s->running) { s->count = ptimer_get_count(s); timer_del(s->t); s->running = false; } }

/* ---- byte streams over Unix sockets */
static CharFrontend *chrs;
void qemu_chr_fe_set_handlers(CharFrontend *c, IOCanReadHandler *can_read, IOReadHandler *read,
                              IOEventHandler *event, void *be_change, void *opaque, void *context, bool set_open)
{
    c->can_read = can_read; c->read = read; c->opaque = opaque;
}
bool qshim_chr_listen(CharFrontend *c, const char *path)
{
#ifdef SA_IGNORE_SIGPIPE
    signal(SIGPIPE, SIG_IGN);
#endif
    struct sockaddr_un sa = { .sun_family = AF_UNIX };
    int fd = socket(AF_UNIX, SOCK_STREAM, 0);
    strncpy(sa.sun_path, path, sizeof(sa.sun_path) - 1);
    unlink(path);
    if (fd < 0 || bind(fd, (struct sockaddr *)&sa, sizeof sa) < 0 || listen(fd, 1) < 0) { perror(path); return false; }
    fcntl(fd, F_SETFL, O_NONBLOCK);
    c->listen_fd = fd + 1; c->fd = 0; c->next = chrs; chrs = c;
    return true;
}
/* input from another thread of the same program */
struct QshimPipe { pthread_mutex_t lock; uint8_t buf[4096]; unsigned head, tail; };
void qshim_chr_attach(CharFrontend *c, void (*out)(void *, const uint8_t *, int), void *user)
{
    c->out = out; c->out_user = user;
    c->in = calloc(1, sizeof(*c->in)); pthread_mutex_init(&c->in->lock, NULL);
    c->next = chrs; chrs = c;
}
int qshim_chr_feed(CharFrontend *c, const uint8_t *data, int len)
{
    struct QshimPipe *p = c->in;
    int n = 0;
    if (!p) return 0;
    pthread_mutex_lock(&p->lock);
    while (n < len && p->head - p->tail < sizeof p->buf) p->buf[p->head++ % sizeof p->buf] = data[n++];
    pthread_mutex_unlock(&p->lock);
    return n;
}
static void pipe_poll(CharFrontend *c)
{
    struct QshimPipe *p = c->in;
    while (c->can_read && c->read) {
        uint8_t tmp[256]; int room = c->can_read(c->opaque), n = 0;
        if (room <= 0) break;
        pthread_mutex_lock(&p->lock);
        while (n < room && n < (int)sizeof tmp && p->tail != p->head) tmp[n++] = p->buf[p->tail++ % sizeof p->buf];
        pthread_mutex_unlock(&p->lock);
        if (!n) break;
        c->read(c->opaque, tmp, n);
    }
}

int qemu_chr_fe_write_all(CharFrontend *c, const uint8_t *buf, int len)
{
    int done = 0, spins = 0;
    if (c->out) { c->out(c->out_user, buf, len); return len; }
    if (!c->fd) return len;
    while (done < len) {
        ssize_t n = send(c->fd - 1, buf + done, len - done, MSG_NOSIGNAL);
        if (n > 0) { done += n; continue; }
        if (n < 0 && (errno == EAGAIN || errno == EINTR) && spins++ < 2000) { usleep(100); continue; }
        close(c->fd - 1); c->fd = 0; break;       /* client gone or not reading */
    }
    return len;
}
void qemu_chr_fe_accept_input(CharFrontend *c) { }
void qshim_chr_poll(void)
{
    for (CharFrontend *c = chrs; c; c = c->next) {
        if (c->in) { pipe_poll(c); continue; }
        if (!c->fd) {
            int fd = accept(c->listen_fd - 1, NULL, NULL);
            if (fd < 0) continue;
            fcntl(fd, F_SETFL, O_NONBLOCK);
            c->fd = fd + 1;
        }
        while (c->can_read && c->read) {
            uint8_t buf[256]; int room = c->can_read(c->opaque); ssize_t n;
            if (room <= 0) break;
            n = recv(c->fd - 1, buf, MIN(room, (int)sizeof buf), 0);
            if (n > 0) { c->read(c->opaque, buf, n); continue; }
            if (n == 0 || (errno != EAGAIN && errno != EINTR)) { close(c->fd - 1); c->fd = 0; }
            break;
        }
    }
}

/* ---- audio out: signed 16-bit PCM to a file descriptor or a WAV file */
struct SWVoiceOut { audio_callback_fn *cb; void *opaque; struct audsettings as; bool active; };
struct AudioBackend { int fd; bool wav; uint32_t bytes; void (*cb)(void *, const int16_t *, int); void *user; };
static struct AudioBackend audio_be;
static SWVoiceOut voices[4];
static int nvoices;

static void wav_header(int fd, uint32_t bytes)
{
    uint8_t h[44] = "RIFF\0\0\0\0WAVEfmt \x10\0\0\0\x01\0\x02\0\x44\xac\0\0\x10\xb1\x02\0\x04\0\x10\0data";
    uint32_t r = bytes + 36;
    memcpy(h + 4, &r, 4); memcpy(h + 40, &bytes, 4);
    if (pwrite(fd, h, 44, 0) != 44) { }
}
static void wav_finish(void) { if (audio_be.wav) wav_header(audio_be.fd, audio_be.bytes); }

AudioBackend *qshim_audio_backend(void)
{
    const char *wav = getenv("SA_WAV"), *fd = getenv("SA_AUDIO_FD");
    if (wav) {
        audio_be.fd = open(wav, O_WRONLY | O_CREAT | O_TRUNC, 0644); audio_be.wav = true;
        wav_header(audio_be.fd, 0); lseek(audio_be.fd, 44, SEEK_SET); atexit(wav_finish);
    } else if (fd) {
        audio_be.fd = atoi(fd); fcntl(audio_be.fd, F_SETFL, O_NONBLOCK);
    } else {
        return NULL;
    }
    return &audio_be;
}
AudioBackend *qshim_audio_callback(void (*cb)(void *, const int16_t *, int), void *user)
{
    audio_be.cb = cb; audio_be.user = user;
    return &audio_be;
}
SWVoiceOut *audio_be_open_out(AudioBackend *be, SWVoiceOut *sw, const char *name, void *opaque,
                              audio_callback_fn *cb, const struct audsettings *as)
{
    if (!sw) { assert(nvoices < 4); sw = &voices[nvoices++]; }
    sw->cb = cb; sw->opaque = opaque; sw->as = *as;
    return sw;
}
void audio_be_set_active_out(AudioBackend *be, SWVoiceOut *sw, bool on) { if (sw) sw->active = on; }
size_t audio_be_write(AudioBackend *be, SWVoiceOut *sw, void *buf, size_t size)
{
    ssize_t n;
    if (be->cb) { be->cb(be->user, buf, size / 4); return size; }
    n = write(be->fd, buf, size);
    if (n < 0) return (errno == EAGAIN) ? 0 : size;   /* a broken sink must not stall the guest */
    be->bytes += n;
    return n;
}
void qshim_audio_poll(void)
{
    for (int i = 0; i < nvoices; i++) {
        if (voices[i].active && voices[i].cb) voices[i].cb(voices[i].opaque, 65536);
    }
}
