# Running in a browser

`wasm/build.sh` builds the emulator as WebAssembly using the
[qemu-wasm](https://github.com/ktock/qemu-wasm) fork of QEMU 8.2, whose TCG
backend compiles hot guest code to WebAssembly modules at run time.

    wasm/build.sh            # emsdk 3.1.50, zlib, libffi, pcre2, glib, QEMU
    cd wasm/web && python3 serve.py
    
The result lands in `wasm/web/`. The page that loads it must be served with
cross-origin isolation headers (threads need `SharedArrayBuffer`);
`serve.py` does that.

| File | |
|---|---|
| `build.sh`, `deps.sh` | build the dependencies and the emulator |
| `port.sh` | adapts the board sources, written for QEMU 11, to QEMU 8.2 |
| `qemu-wasm.patch` | changes to the fork (commit `0ef7b4e`), see below |
| `web/emulator.js` | starts the emulator in a page; serial and audio bridge |
| `web/audio-worklet.js` | plays the USB audio stream |
| `web/serve.py` | static server with the required headers |

## Talking to the firmware from a page

There are no sockets or host audio in a browser. Under Emscripten the USB
host model exports `imxrt_web_ring(n)`, three single-producer rings in the
shared WebAssembly memory: 0 is USB serial from the device, 1 is USB serial
to the device, 2 is the USB audio stream (16-bit PCM). `emulator.js` wraps
them:

    import { Emulator } from './emulator.js';
    const emu = await Emulator.start({
        firmware,                    // Uint8Array, an Intel hex file
        firmwareName: 'sketch.hex',
        sd,                          // optional Uint8Array card image
        onSerial: (bytes) => { ... },
    });
    emu.write([0x68, 0x69]);         // to the device's USB serial port
    await emu.startAudio();          // from a user gesture
    const card = emu.readSd();

## Changes to the fork

A browser makes some things expensive that are cheap natively: leaving
translated code with `longjmp`, sleeping on a contended lock, calls that are
proxied to the page's main thread, and reading the clock. The patch:

- does not end a block at each device access unless `-icount` is used;
- replaces descriptor polling in the main loop with a precise timed wait,
  woken through memory instead of an eventfd write;
- spins briefly on the global lock before sleeping;
- returns from M-profile exceptions without `longjmp`;
- lets a device region opt out of the global lock (used by the cycle
  counter), and gives that counter a cheap clock;
- makes the fused multiply-add and min/max float helpers cheaper;
- adds the board to the build.

## State

Tested in headless Chromium only. Expect guest code to run several times
slower than in a native build: firmware that does heavy DSP at interrupt
level may not keep up on a slow machine. `build.sh` was assembled from the
steps used for the tested build; a from-scratch run of the whole script has
not been repeated.
