#!/bin/bash
# wasm32 dependencies for the qemu-wasm fork (emsdk 3.1.50), after its Dockerfile.
set -eu
K=${WORK:?set WORK to a build directory}
[ -d $K/emsdk ] || git clone -q --depth 1 https://github.com/emscripten-core/emsdk $K/emsdk
(cd $K/emsdk && ./emsdk install 3.1.50 >/dev/null 2>&1 && ./emsdk activate 3.1.50 >/dev/null 2>&1)
. $K/emsdk/emsdk_env.sh >/dev/null 2>&1
export TARGET=$K/target
export CFLAGS="-O2 -matomics -mbulk-memory -DNDEBUG -sWASM_BIGINT -DWASM_BIGINT -pthread -sMALLOC=mimalloc -sASYNCIFY=1"
export CXXFLAGS="$CFLAGS" LDFLAGS="-L$TARGET/lib -O2" CPATH="$TARGET/include"
export PKG_CONFIG_PATH="$TARGET/lib/pkgconfig" EM_PKG_CONFIG_PATH="$TARGET/lib/pkgconfig" CHOST=wasm32-unknown-linux MAKEFLAGS=-j4
mkdir -p $TARGET/lib; cd $K
[ -d zlib ] || git clone -q --depth 1 -b v1.3.1 https://github.com/madler/zlib
(cd zlib && emconfigure ./configure --prefix=$TARGET --static && make install) >zlib.log 2>&1; echo zlib ok
if [ ! -d libffi ]; then git clone -q https://github.com/libffi/libffi && (cd libffi && git checkout -q adbcf2b247696dde2667ab552cb93e0c79455c84); fi
(cd libffi && autoreconf -fiv && LDFLAGS="$LDFLAGS -sEXPORTED_RUNTIME_METHODS='getTempRet0,setTempRet0'" emconfigure ./configure --host=$CHOST --prefix=$TARGET --enable-static --disable-shared --disable-dependency-tracking --disable-builddir --disable-multi-os-directory --disable-raw-api --disable-structs --disable-docs && emmake make install SUBDIRS='include') >ffi.log 2>&1; echo ffi ok
[ -d pcre2-10.44 ] || curl -sL https://github.com/PCRE2Project/pcre2/releases/download/pcre2-10.44/pcre2-10.44.tar.gz | tar xz
(cd pcre2-10.44 && emconfigure ./configure --host=$CHOST --prefix=$TARGET --enable-static --disable-shared --disable-jit && emmake make install) >pcre.log 2>&1; echo pcre ok
cat > res_query.c <<'EOT'
#include <netdb.h>
int res_query(const char *name, int class, int type, unsigned char *dest, int len)
{ h_errno = HOST_NOT_FOUND; return -1; }
EOT
emcc $CFLAGS -c res_query.c -fPIC -o libresolv.o && emar rcs $TARGET/lib/libresolv.a libresolv.o
[ -d glib ] || git clone -q --depth 1 -b 2.75.0 https://github.com/GNOME/glib
export CFLAGS="-Wno-error=incompatible-function-pointer-types -Wincompatible-function-pointer-types -O2 -matomics -mbulk-memory -DNDEBUG -pthread -sWASM_BIGINT -sMALLOC=mimalloc -sASYNCIFY=1"
export CXXFLAGS="$CFLAGS"
cat > $K/emcc-meson-wrap.sh <<'EOT'
#!/bin/bash
set -euo pipefail
cmd="$1"; shift; new_args=()
for arg in "$@"; do new_args+=("${arg//-Werror=unused-command-line-argument/-Wno-error=unused-command-line-argument}"); done
"$cmd" "${new_args[@]}"
EOT
cat > $K/cross.meson <<EOT
[host_machine]
system = 'emscripten'
cpu_family = 'wasm32'
cpu = 'wasm32'
endian = 'little'
[binaries]
c = ['bash', '$K/emcc-meson-wrap.sh', 'emcc']
cpp = ['bash', '$K/emcc-meson-wrap.sh', 'em++']
ar = 'emar'
ranlib = 'emranlib'
pkgconfig = ['pkg-config', '--static']
EOT
(cd glib && rm -rf _build && meson setup _build --prefix=$TARGET --cross-file=$K/cross.meson --default-library=static --buildtype=release -Dselinux=disabled -Dxattr=false -Dlibmount=disabled -Dnls=disabled -Dtests=false -Dglib_assert=false -Dglib_checks=false && sed -i -E "/#define HAVE_CLOSE_RANGE 1/d;/#define HAVE_EPOLL_CREATE 1/d;/#define HAVE_KQUEUE 1/d;/#define HAVE_POSIX_SPAWN 1/d;/#define HAVE_FALLOCATE 1/d" _build/config.h && meson install -C _build) >glib.log 2>&1; echo glib ok
