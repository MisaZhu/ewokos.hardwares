# SPDX-License-Identifier: Apache-2.0
# Freestanding RVV 1.0 + Zfh/Zvfh + IME2 AI operator library for SpacemiT K3 (A100).

include ../../make.inc
SYS_DIR=$(ewokos)/system
include $(SYS_DIR)/platform/$(ARCH)/make.rule

BUILD_DIR = $(SYS_DIR)/build_$(ARCH)/$(HW)
LIB_OUT = $(BUILD_DIR)/lib/libk3ai.a
HDR_OUT = $(BUILD_DIR)/include/k3ai.h

K3AI_MARCH ?= rv64gcv_zba_zbb_zbs_zfh_zvfh_zicbop
K3AI_MABI ?= lp64d
K3AI_CFLAGS = -march=$(K3AI_MARCH) -mabi=$(K3AI_MABI) -mlittle-endian \
	-msmall-data-limit=1 -mno-relax -fPIC -O3 -ffreestanding -fno-builtin \
	-Wall -Wextra -std=c99 -Iinclude -Isrc

SRCS = src/k3ai_gemm.c src/k3ai_quant.c src/k3ai_quant_extra.c \
	src/k3ai_attn_rope.c src/k3ai_norm_act.c src/k3ai_ime2.c
OBJS = $(patsubst src/%.c,$(ARCH)/%.o,$(SRCS))

all: $(HDR_OUT) $(LIB_OUT)

$(HDR_OUT): include/k3ai.h
	@mkdir -p $(dir $@)
	cp -p $< $@

$(ARCH)/%.o: src/%.c include/k3ai.h src/k3ai_internal.h src/k3ai_ime2.h
	@mkdir -p $(dir $@)
	$(CC) $(K3AI_CFLAGS) -c $< -o $@

$(LIB_OUT): $(OBJS)
	@mkdir -p $(dir $@)
	rm -f $@
	$(AR) rcs $@ $(OBJS)

clean:
	rm -rf $(ARCH) $(LIB_OUT) $(HDR_OUT)

.PHONY: all clean
