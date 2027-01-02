# Ahead-of-time translator for Thumb-2 firmware (work in progress)

- `lift.py`  finds code in a memory image and translates each function to C
- `aot_rt.h` runtime used by the generated C (memory access, flags, FP helpers)
- `aot.c`    glue that runs the generated C inside the QEMU board model
- `aot_hook.h`, `qemu-hook.patch`  the small hook in QEMU's execution loop
- `prof.py`  profiling helper
- `sa/`  standalone runtime: the translated code as a normal program, without the emulator

Generate: `python3 lift.py -o <qemu>/hw/arm/aot --files 64 --ro itcm.bin@0 --ro flash.bin@0x60000000`
Run modes (environment variable): `AOT=1` run translated code, `AOT=quick` also check each
function's first 3000 block executions against the emulator, `AOT=check` check everything
(slow), `AOT=time` timing only. `AOT_PROF=<exception>` samples host time inside that handler.

The generated C is derived from the input firmware and must not be published.
