#!/bin/sh
# Build the emulator for the browser with the qemu-wasm fork, whose TCG
# backend compiles hot guest code to WebAssembly.
# Usage: wasm/build.sh [work-dir]     (default build/wasm; needs ~6 GB)
# Output: wasm/web/qemu-system-aarch64{,.wasm,.worker.js}
set -eu
here=$(cd "$(dirname "$0")" && pwd)
export WORK=$(mkdir -p "${1:-$here/../build/wasm}" && cd "${1:-$here/../build/wasm}" && pwd)
FORK=0ef7b4e                    # ktock/qemu-wasm commit the patch applies to

[ -f "$WORK/target/lib/libglib-2.0.a" ] || bash "$here/deps.sh"
if [ ! -d "$WORK/qemu-wasm" ]; then
    git clone -q https://github.com/ktock/qemu-wasm "$WORK/qemu-wasm"
    (cd "$WORK/qemu-wasm" && git checkout -q $FORK && git apply "$here/qemu-wasm.patch")
fi
sh "$here/port.sh" "$WORK/qemu-wasm"

. "$WORK/emsdk/emsdk_env.sh" >/dev/null 2>&1
export CPATH=$WORK/target/include PKG_CONFIG_PATH=$WORK/target/lib/pkgconfig
export EM_PKG_CONFIG_PATH=$PKG_CONFIG_PATH
FLAGS="-O3 -Wno-error=unused-command-line-argument -matomics -mbulk-memory \
-DNDEBUG -DG_DISABLE_ASSERT -D_GNU_SOURCE -sASYNCIFY=1 -pthread \
-sPROXY_TO_PTHREAD=1 -sFORCE_FILESYSTEM -sALLOW_TABLE_GROWTH \
-sTOTAL_MEMORY=2300MB -sWASM_BIGINT -sMALLOC=mimalloc -sEXPORT_ES6=1 \
-sASYNCIFY_IMPORTS=ffi_call_js"
RT=getTempRet0,setTempRet0,addFunction,removeFunction,TTY,FS,HEAPU8,wasmMemory
mkdir -p "$WORK/out" && cd "$WORK/out"
[ -f build.ninja ] || emconfigure ../qemu-wasm/configure --static \
    --target-list=aarch64-softmmu --cpu=wasm32 --cross-prefix= \
    --without-default-features --enable-system --with-coroutine=fiber \
    --disable-werror --disable-debug-info \
    --extra-cflags="$FLAGS" --extra-cxxflags="$FLAGS" \
    --extra-ldflags="-L$WORK/target/lib -sEXPORTED_RUNTIME_METHODS=$RT"
ninja qemu-system-aarch64
cp qemu-system-aarch64 qemu-system-aarch64.wasm qemu-system-aarch64.worker.js \
    "$here/web/"
