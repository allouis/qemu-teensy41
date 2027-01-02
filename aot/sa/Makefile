# Standalone runtime: translated firmware + peripheral models, no emulator.
#   make GEN=<dir with lift.py output> MODELS=<qemu-teensy41>/qemu/hw/arm OUT=<build dir>
GEN ?= gen
MODELS ?= ../../qemu/hw/arm
DEVINC ?= $(MODELS)/../../include
OUT ?= build
CC ?= cc
CFLAGS ?= -O2 -g
SA := $(dir $(abspath $(lastword $(MAKEFILE_LIST))))
COMMON := -DAOT_STANDALONE=1 -fno-strict-aliasing -fwrapv -ffp-contract=off -Wall -Wno-unused
GENSRC := $(wildcard $(GEN)/aot_gen_*.c) $(GEN)/aot_table.c
DEVSRC := $(wildcard $(MODELS)/imxrt_*.c)
RTSRC := $(SA)cpu.c $(SA)board.c $(SA)shim.c $(SA)sdcard.c
OBJ := $(patsubst $(GEN)/%.c,$(OUT)/gen/%.o,$(GENSRC)) $(patsubst $(MODELS)/%.c,$(OUT)/dev/%.o,$(DEVSRC)) \
       $(patsubst $(SA)%.c,$(OUT)/rt/%.o,$(RTSRC))

$(OUT)/firmware: $(OUT)/firmware-lib.o $(OUT)/rt/main.o
	$(CC) -o $@ $(OUT)/rt/main.o $(OUT)/firmware-lib.o -lm -lpthread $(LDFLAGS)
# Everything except main() as one object: link it to embed the firmware in
# another program (sa_embed.h). One object rather than an archive, because
# the peripheral models register themselves from constructors, which a
# linker would drop from an archive.
$(OUT)/firmware-lib.o: $(OBJ)
	$(CC) -r -nostdlib -o $@ $(OBJ)
$(OUT)/rt/main.o: $(SA)main.c
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS) -c -o $@ $<
$(OUT)/gen/%.o: $(GEN)/%.c $(SA)../aot_rt.h
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS) $(COMMON) -I$(SA).. -I$(GEN) -c -o $@ $<
$(OUT)/dev/%.o: $(MODELS)/%.c $(SA)shim/qshim.h
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS) $(COMMON) -I$(SA)shim -I$(DEVINC) -c -o $@ $<
$(OUT)/rt/%.o: $(SA)%.c $(SA)shim/qshim.h $(SA)sa.h $(SA)sa_embed.h $(SA)../aot_rt.h
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS) $(COMMON) -I$(SA)shim -I$(DEVINC) -I$(SA) -c -o $@ $<
