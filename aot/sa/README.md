# Standalone runtime

Runs firmware translated by `../lift.py` as an ordinary Linux program: no
emulator underneath. The translated functions are linked with the board's
peripheral models (built unchanged against the small API shim in `shim/`)
and a Cortex-M core in `cpu.c` (memory, interrupt controller, exceptions).

    python3 ../lift.py -o gen --files 64 --ro itcm.bin@0 --ro flash.bin@0x60000000
    make GEN=gen OUT=build                       # host build
    make GEN=gen OUT=build-arm64 CC=aarch64-linux-gnu-gcc LDFLAGS=-static

    SA_WAV=out.wav build/firmware firmware.hex --sd card.img --serial /tmp/serial.sock
    SA_AUDIO_FD=1 build/firmware firmware.hex --sd card.img --serial /tmp/serial.sock | aplay -f cd

`itcm.bin` is a dump of the firmware's RAM-resident code once it has booted
(for example `pmemsave 0 0x30000 itcm.bin` in the emulator's monitor), and
`flash.bin` the flash image as a flat binary. The program still loads the
original `.hex` at run time and refuses to run code that differs from what
was translated.

`SA_TIMESCALE=n` slows guest time n times, to test a build on a slow host.
The generated C and any binary built from it are derived from the input
firmware: do not publish them.

## Embedding

`sa_embed.h` runs the firmware inside another program: serial output and
audio arrive through callbacks, serial input is queued from any thread.
Link `firmware-lib.o` (built next to the `firmware` program) and leave out
`main.o`.

## Idle sleep

Microcontroller firmware usually spins in its main loop instead of
waiting. Give `lift.py --idle-point <address>` the address that loop passes
once per turn; the runtime then sleeps until the next event after a turn in
which nothing happened. Exiting the command-line program prints how much of
the time was slept.
