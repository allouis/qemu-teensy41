#ifndef SA_H
#define SA_H
/* between the CPU core (cpu.c) and the board (board.c) */
struct IRQState *sa_irq(int n);
void sa_cpu_init(CPUARMState *env, uint8_t *itcm, uint8_t *ram0, uint8_t *ram1, uint8_t *flash);
void sa_run(CPUARMState *env);
uint32_t sa_cpu_hz(void);
uint8_t *sa_ptr_n(uint32_t addr, uint32_t len);
static inline uint8_t *sa_ptr(uint32_t addr) { return sa_ptr_n(addr, 4); }
uint32_t sa_unmapped_read(uint32_t addr, int size);
void sa_unmapped_write(uint32_t addr, uint32_t val, int size);
void sa_poll(void);
extern uint64_t sa_exc_count[], sa_exc_ns[];
extern uint64_t sa_wfi_count, sa_sleep_ns, sa_idle_turns, sa_idle_sleeps;      /* times the guest waited for an interrupt, and time slept */
#endif
