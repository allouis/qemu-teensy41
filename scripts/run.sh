#!/bin/sh
# Run a firmware image with sound on the host's speakers, the USB serial
# port on a Unix socket and, optionally, a microSD card image.
# Usage: scripts/run.sh [-s socket] [-a audiodev] firmware.hex [sd.img]
#   -s  path of the USB serial socket      (default /tmp/teensy.sock)
#   -a  QEMU audio backend                 (default coreaudio on macOS, else pa)
# A missing sd.img is created as a blank 1 GiB FAT32 card when the host has
# mkfs.fat (Linux) or newfs_msdos (macOS).
set -eu

here=$(cd "$(dirname "$0")/.." && pwd)
qemu=${QEMU:-$here/build/qemu/build/qemu-system-arm}
sock=/tmp/teensy.sock
case $(uname) in Darwin) audio=coreaudio ;; *) audio=pa ;; esac

while getopts s:a: o; do
    case $o in
    s) sock=$OPTARG ;;
    a) audio=$OPTARG ;;
    *) sed -n '2,8p' "$0"; exit 2 ;;
    esac
done
shift $((OPTIND - 1))
fw=${1:?usage: run.sh [-s socket] [-a audiodev] firmware.hex [sd.img]}
sd=${2:-}

[ -x "$qemu" ] || { echo "no $qemu: run ./build.sh first" >&2; exit 1; }

set -- -M "teensy41,usb-serial=usb0,audiodev=snd" -audiodev "$audio,id=snd" \
    -chardev "socket,id=usb0,path=$sock,server=on,wait=off" \
    -kernel "$fw" -display none -monitor none -serial null

if [ -n "$sd" ]; then
    if [ ! -f "$sd" ]; then
        echo "creating blank 1 GiB card $sd"
        dd if=/dev/zero of="$sd" bs=1048576 count=0 seek=1024 2>/dev/null
        if command -v mkfs.fat >/dev/null; then
            mkfs.fat -F 32 "$sd" >/dev/null
        elif command -v newfs_msdos >/dev/null; then
            newfs_msdos -F 32 "$sd" >/dev/null
        else
            echo "no FAT formatter found; the card is unformatted" >&2
        fi
    fi
    set -- "$@" -drive "if=sd,format=raw,file=$sd"
fi

rm -f "$sock"
echo "USB serial on $sock, audio on '$audio'. Ctrl-C to stop."
exec "$qemu" "$@"
