#!/bin/sh
# Adapt the board sources (written for QEMU 11) to the QEMU 8.2 based JIT fork.
# Usage: port.sh <fork tree>   (re-copies from the repo, then rewrites)
set -eu
T=$1; R=$(cd "$(dirname "$0")/../qemu" && pwd)
cp -r $R/. $T/
F="$T/include/hw/arm/imxrt1062.h $(ls $R/hw/arm/*.c | sed "s#$R#$T#")"
sed -i -E \
 -e 's#"hw/core/(irq|qdev-properties|qdev-properties-system|sysbus|qdev-clock|ptimer|or-irq|loader|boards)\.h"#"hw/\1.h"#' \
 -e 's#"system/address-spaces\.h"#"exec/address-spaces.h"#' \
 -e 's#"system/memory\.h"#"exec/memory.h"#' \
 -e 's#"system/(system|reset|blockdev|block-backend)\.h"#"sysemu/\1.h"#' \
 -e 's#"system/system\.h"#"sysemu/sysemu.h"#' \
 -e 's#"qemu/audio\.h"#"audio/audio.h"#' \
 $F
sed -i 's#"sysemu/system.h"#"sysemu/sysemu.h"#' $F
# API differences are papered over in one compat header.
cat > $T/include/hw/arm/imxrt_compat.h <<'EOT'
/* QEMU 8.2 compatibility for the board sources. Audio goes through the
 * browser bridge, so the audio backend calls are stubbed out. */
#ifndef IMXRT_COMPAT_H
#define IMXRT_COMPAT_H
#include "chardev/char-fe.h"
#include "audio/audio.h"
#include "hw/sd/sd.h"
#include "hw/loader.h"
typedef CharBackend CharFrontend;
typedef struct AudioBackend AudioBackend;
#define audio_be_write(be, v, buf, n) ((void)(be), (void)(v), (size_t)(n))
#define audio_be_open_out(be, v, name, opaque, cb, as) ((void)(cb), (SWVoiceOut *)NULL)
#define audio_be_set_active_out(be, v, on) ((void)0)
#define sdbus_do_command(bus, req, resp, n) sdbus_do_command(bus, req, resp)
#define load_image_targphys(f, a, s, e) load_image_targphys(f, a, s)
#endif
EOT
sed -i 's|#include "hw/sysbus.h"|#include "hw/sysbus.h"\n#include "hw/arm/imxrt_compat.h"|' $T/include/hw/arm/imxrt1062.h
sed -i '/DEFINE_AUDIO_PROPERTIES/d' $T/hw/arm/imxrt_usb.c $T/hw/arm/imxrt_sai.c
sed -i 's|^#endif$|#define device_class_set_legacy_reset(dc, fn) ((dc)->reset = (fn))\n#endif|' $T/include/hw/arm/imxrt_compat.h
# Property tables need a terminator in 8.2.
python3 - $T/hw/arm/*.c <<'PY'
import re,sys
for p in sys.argv[1:]:
    if not re.search(r'/(imxrt_\w+|teensy41)\.c$', p): continue
    s=open(p).read()
    n=re.sub(r'(static const Property \w+\[\] = \{.*?)(\n\};)', lambda m: m.group(1)+'\n    DEFINE_PROP_END_OF_LIST(),'+m.group(2), s, flags=re.S)
    if n!=s: open(p,'w').write(n)
PY
sed -i -E 's/(_class_init\(ObjectClass \*[a-z]+, )const void \*/\1void */' $T/hw/arm/imxrt_*.c $T/hw/arm/teensy41.c
sed -i '/"num-prio-bits"/d' $T/hw/arm/teensy41.c
python3 - $T/hw/arm/teensy41.c <<'PY'
import re,sys
p=sys.argv[1]; s=open(p).read()
s=re.sub(r'    if \(MACHINE\(s\)->audiodev\) \{.*?\n    \}\n','',s,flags=re.S)
open(p,'w').write(s)
PY
