#!/bin/sh
# Build a test sketch against the PJRC Teensy core.
# Usage: tests/build.sh <sketch-dir> [extra -D options]
# Needs arm-none-eabi-gcc with newlib. Output: build/<sketch>/main.hex
set -eu

here=$(cd "$(dirname "$0")/.." && pwd)
sketch=${1:?usage: build.sh <sketch-dir> [options]}
shift
name=$(basename "$sketch")
cores=$here/build/pjrc-cores
out=$here/build/$name

[ -d "$cores" ] || git clone --depth 1 https://github.com/PaulStoffregen/cores "$cores"
rm -rf "$out"
mkdir -p "$out"
cp -r "$cores/teensy4/." "$out/"
cp "$sketch"/* "$out/"
if [ -f "$sketch/audio-lib.txt" ]; then
    # Files the sketch needs from the PJRC Audio library
    audio=$here/build/pjrc-audio
    [ -d "$audio" ] || git clone --depth 1 https://github.com/PaulStoffregen/Audio "$audio"
    mkdir -p "$out/utility"
    while read -r f; do
        cp "$audio/$f" "$out/$f"
        case $f in utility/*) cp "$audio/$f" "$out/" ;; esac
    done <"$sketch/audio-lib.txt"
fi
cd "$out"
sed -i.bak \
    -e 's/^MCU_LD = imxrt1062.ld/MCU_LD = imxrt1062_t41.ld/' \
    -e 's/^MCU_DEF = ARDUINO_TEENSY40/MCU_DEF = ARDUINO_TEENSY41/' \
    -e 's/-larm_cortexM7lfsp_math //' Makefile
if [ $# -gt 0 ]; then
    sed -i.bak "s/-DUSB_SERIAL /$* /" Makefile
fi
NO_ARDUINO=1 make -j"$(getconf _NPROCESSORS_ONLN)" >build.log 2>&1 || {
    tail -20 build.log
    exit 1
}
echo "$out/main.hex"
