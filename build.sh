#!/bin/sh
# Fetch QEMU, add the Teensy 4.1 board and build qemu-system-arm.
# Output: build/qemu/build/qemu-system-arm
set -eu

QEMU_TAG=${QEMU_TAG:-v11.2.0}
here=$(cd "$(dirname "$0")" && pwd)
src=$here/build/qemu

if [ ! -d "$src" ]; then
    git clone --depth 1 -b "$QEMU_TAG" https://github.com/qemu/qemu "$src"
    for p in "$here"/patches/*.patch; do
        (cd "$src" && git apply "$p")
    done
fi
"$here/scripts/apply.sh" "$src"

mkdir -p "$src/build"
cd "$src/build"
[ -f build.ninja ] || ../configure --target-list=arm-softmmu \
    --disable-docs --disable-tools --disable-guest-agent --disable-werror "$@"
ninja qemu-system-arm
echo "$src/build/qemu-system-arm"
