#!/bin/sh
# Install the Teensy 4.1 board into a QEMU source tree.
# Usage: scripts/apply.sh /path/to/qemu [--link]
#   --link  symlink the sources instead of copying (handy while developing)
set -eu

here=$(cd "$(dirname "$0")/.." && pwd)
qemu=${1:?usage: apply.sh /path/to/qemu [--link]}
mode=${2:-}

(cd "$here/qemu" && find . -type f) | while read -r f; do
    mkdir -p "$qemu/$(dirname "$f")"
    if [ "$mode" = "--link" ]; then
        ln -sf "$here/qemu/$f" "$qemu/$f"
    else
        cp "$here/qemu/$f" "$qemu/$f"
    fi
done

if ! grep -q 'config TEENSY41' "$qemu/hw/arm/Kconfig"; then
    cat >> "$qemu/hw/arm/Kconfig" <<'KCONFIG'

config TEENSY41
    bool
    default y
    depends on TCG && ARM
    select ARM_V7M
    select OR_IRQ
    select LED
    select PTIMER
    select SD
KCONFIG
fi

if ! grep -q 'CONFIG_TEENSY41' "$qemu/hw/arm/meson.build"; then
    srcs=$(cd "$here/qemu/hw/arm" && ls *.c | sed "s/.*/'&'/" | paste -sd, -)
    echo "arm_common_ss.add(when: 'CONFIG_TEENSY41', if_true: files($srcs))" \
        >> "$qemu/hw/arm/meson.build"
fi
