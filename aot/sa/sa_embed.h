#ifndef SA_EMBED_H
#define SA_EMBED_H
/*
 * Running the translated firmware inside another program.
 *
 * The firmware runs on one thread of its own (whichever calls
 * sa_embed_run). The two callbacks are invoked on that thread;
 * sa_embed_serial_in and sa_embed_stop may be called from any thread.
 */
#include <stdint.h>

typedef struct SaEmbed {
    const char *firmware;       /* Intel HEX file */
    const char *sdcard;         /* SD card image, or NULL for no card */
    /* bytes the firmware sends on its first USB serial port */
    void (*serial_out)(void *user, const uint8_t *data, int len);
    /* USB audio from the firmware: interleaved stereo, 44.1 kHz, signed 16-bit */
    void (*audio_out)(void *user, const int16_t *frames, int nframes);
    void *user;
} SaEmbed;

int sa_embed_init(const SaEmbed *cfg);                  /* 0 on success */
void sa_embed_run(void);                                /* returns after sa_embed_stop */
void sa_embed_stop(void);
int sa_embed_serial_in(const uint8_t *data, int len);   /* bytes for the firmware; returns how many were queued */

#endif
