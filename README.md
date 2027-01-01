# qemu-teensy41

A QEMU machine model for the [PJRC Teensy 4.1](https://www.pjrc.com/store/teensy41.html)
development board (NXP i.MX RT1062, ARM Cortex-M7). It runs unmodified
Teensy 4.1 firmware images (`.hex`, `.elf` or raw flash images) on Linux
and macOS hosts.

This is an out-of-tree addition to QEMU: the board sources live in `qemu/`
and are copied into a pinned QEMU release at build time.

## Status

Early. Enough is modelled to boot programs built with the Teensyduino core
to `main()` and run them with correct timing.

| Hardware | State |
|---|---|
| Cortex-M7 core, FPU, 16-region MPU, NVIC, SysTick | from QEMU |
| Boot via the Image Vector Table in flash | done |
| ITCM, DTCM, OCRAM, 8 MB program flash | done |
| CCM clocks, PLLs, PMU, DCDC, temperature monitor | done (instant lock) |
| DWT cycle counter (`micros()`, `delayMicroseconds()`) | done |
| GPIO1-9 with interrupts, on-board LED | done |
| LPUART1-8 (`Serial1`..`Serial8`) | done |
| PIT (`IntervalTimer`) | done |
| FlexSPI flash program and erase (EEPROM emulation) | done, not persistent |
| OCOTP fuses, SNVS real-time clock, ADC | minimal |
| USB device controller, with a built-in host | done |
| USB functions bridged by the host | CDC serial, MIDI, audio to the host (class 1 and 2) |
| SD card (uSDHC1): PIO, simple DMA, block-gap streaming | done |
| eDMA and DMAMUX | done, without linking or scatter-gather |
| SAI1 (I2S): DMA-driven transmit and receive clocking | done; receive reads silence |
| GPT, QuadTimer, FlexPWM, I2C, SPI, CAN, Ethernet | not yet |

Registers without a model read back what was written; the first access to
each is reported with `-d unimp`.

## Build

Needs the usual QEMU build dependencies (a C compiler, Python 3, ninja,
glib, pixman).

    ./build.sh

## Run

The quick way, with sound on the host's speakers, the USB serial port on a
Unix socket and an optional microSD image (created blank if missing):

    scripts/run.sh [-s /tmp/teensy.sock] firmware.hex [sd.img]

Or by hand:

    build/qemu/build/qemu-system-arm -M teensy41 -kernel firmware.hex \
        -display none -serial stdio

`-serial` options attach to `Serial1`, `Serial2`, ... in Arduino order.

The USB port has no real bus behind it. A built-in host enumerates whatever
USB device the firmware implements and bridges the functions it knows. The
USB serial port (`Serial`) goes to a character device:

    -chardev socket,id=usb0,path=/tmp/teensy.sock,server=on,wait=off \
    -machine teensy41,usb-serial=usb0

USB MIDI is carried as a raw MIDI byte stream on another character device
(`-machine teensy41,usb-midi=<chardev id>`), and audio that the firmware
sends to the host over USB plays on the machine's audio backend:

    -audiodev pa,id=snd -machine teensy41,audiodev=snd

(`coreaudio` on macOS, or `wav,path=out.wav` to record). Audio from the host
to the device is not bridged. I2S output on SAI1 can be heard separately
with `-global imxrt-sai.audiodev=<id>`.

The microSD socket takes a raw card image: `-drive if=sd,format=raw,file=sd.img`
(the size must be a power of two).

The Teensy core guards against NULL pointers and stack overflow with two
32-byte MPU regions. QEMU cannot use its fast paths on pages that contain
regions smaller than 1 KiB, so by default the board leaves such regions
disabled; `-machine teensy41,mpu-guards=on` restores them.

`-global imxrt-usb.debug=on` together with `-D logfile` logs enumeration
and audio stream statistics.
Add `-trace 'led_*'` to watch the LED and `-d unimp,guest_errors` to see
accesses to hardware that is not modelled.

## Test sketches

`tests/build.sh tests/blink` builds a sketch against the PJRC core (needs
`arm-none-eabi-gcc`) and prints the path of the resulting `.hex`.

| Sketch | Exercises |
|---|---|
| `tests/blink` | LED, `Serial1`, USB serial, timing |
| `tests/audio` (build with `-DUSB_MIDI_AUDIO_SERIAL`) | a 440 Hz sine on I2S and USB audio, USB MIDI echo |

## Licence

GPL-2.0-or-later, the same as QEMU.
