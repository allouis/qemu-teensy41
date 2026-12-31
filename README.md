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
| USB device controller, with a built-in host | done: enumeration, CDC serial |
| USB audio and MIDI functions | not yet |
| SD card (uSDHC1): PIO, simple DMA, block-gap streaming | done |
| GPT, QuadTimer, FlexPWM, SAI, DMA, I2C, SPI, CAN, Ethernet | not yet |

Registers without a model read back what was written; the first access to
each is reported with `-d unimp`.

## Build

Needs the usual QEMU build dependencies (a C compiler, Python 3, ninja,
glib, pixman).

    ./build.sh

## Run

    build/qemu/build/qemu-system-arm -M teensy41 -kernel firmware.hex \
        -display none -serial stdio

`-serial` options attach to `Serial1`, `Serial2`, ... in Arduino order.

The USB port has no real bus behind it. A built-in host enumerates whatever
USB device the firmware implements and bridges the functions it knows. The
USB serial port (`Serial`) goes to a character device:

    -chardev socket,id=usb0,path=/tmp/teensy.sock,server=on,wait=off \
    -machine teensy41,usb-serial=usb0

The microSD socket takes a raw card image: `-drive if=sd,format=raw,file=sd.img`
(the size must be a power of two).

`-global imxrt-usb.debug=on` together with `-D logfile` logs enumeration.
Add `-trace 'led_*'` to watch the LED and `-d unimp,guest_errors` to see
accesses to hardware that is not modelled.

## Test sketches

`tests/build.sh tests/blink` builds a sketch against the PJRC core (needs
`arm-none-eabi-gcc`) and prints the path of the resulting `.hex`.

## Licence

GPL-2.0-or-later, the same as QEMU.
