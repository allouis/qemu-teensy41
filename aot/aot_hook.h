#ifndef AOT_HOOK_H
#define AOT_HOOK_H
/* Set by a board to run ahead-of-time translated code before each TB lookup.
 * Returns 0 if nothing ran, 1 if guest state advanced (re-check interrupts),
 * 2 if it advanced and the emulator must run the block at the current pc. */
extern int (*tcg_aot_hook)(CPUState *cs);
#endif
