// C versions of the Audio library's assembly interleaving helpers, which
// the core's makefile has no rule to build. Each call handles half a block.
#include <stdint.h>

#define AUDIO_BLOCK_SAMPLES 128

void memcpy_tointerleaveLR(int16_t *dst, const int16_t *srcL,
                           const int16_t *srcR)
{
    for (int i = 0; i < AUDIO_BLOCK_SAMPLES / 2; i++) {
        *dst++ = srcL[i];
        *dst++ = srcR[i];
    }
}

void memcpy_tointerleaveL(int16_t *dst, const int16_t *srcL)
{
    for (int i = 0; i < AUDIO_BLOCK_SAMPLES / 2; i++) {
        dst[2 * i] = srcL[i];
    }
}

void memcpy_tointerleaveR(int16_t *dst, const int16_t *srcR)
{
    for (int i = 0; i < AUDIO_BLOCK_SAMPLES / 2; i++) {
        dst[2 * i + 1] = srcR[i];
    }
}
