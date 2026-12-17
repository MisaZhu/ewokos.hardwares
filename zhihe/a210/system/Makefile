# SPDX-License-Identifier: Apache-2.0

export ARCH := riscv
export HW := a210
export BSP_LFLAGS := -lbsp

EWOKOS_ROOT_DIR := $(abspath ../../../..)
SYS_ROOT_DIR := $(EWOKOS_ROOT_DIR)/system
BUILD_DIR := $(SYS_ROOT_DIR)/build_$(ARCH)/$(HW)
TARGET_DIR := $(BUILD_DIR)/rootfs
BOARD_INCLUDE := ../include
BSP_INCLUDE := libs/bsp/include

MKE2FS ?= mke2fs
ROOTFS := $(BUILD_DIR)/rootfs.ext2

include $(SYS_ROOT_DIR)/platform/make.inc
include $(SYS_ROOT_DIR)/platform/$(ARCH)/make.rule

.DEFAULT_GOAL := all
CFLAGS += -I$(BUILD_DIR)/include -I$(BOARD_INCLUDE) -I$(BSP_INCLUDE) \
	-I$(SYS_ROOT_DIR)/basic/libs/sd/include

BSP := $(BUILD_DIR)/lib/libbsp.a
BSP_OBJS := $(addprefix $(ARCH)/libs/bsp/,bsp_ramdisk.o bsp_init.o bsp_nvme.o)
UARTD := $(TARGET_DIR)/drivers/$(HW)/uartd
UARTD_OBJS := $(ARCH)/drivers/uartd/uartd.o
BASIC_DIR := $(SYS_ROOT_DIR)/basic
BASIC_PROGRAMS := sys/core sys/vfsd sys/init sys/rootfs sbin/sessiond \
	bin/bgrun bin/session bin/login bin/shell \
	bin/cat bin/echo bin/ls bin/pwd bin/uname bin/whoami

.PHONY: all rootfs stage headers basic uartd clean
all: stage
rootfs: $(ROOTFS)

headers: kernel_heads ewok_heads
	@mkdir -p $(BUILD_DIR)/include/bsp
	@cp -p $(BSP_INCLUDE)/bsp/*.h $(BUILD_DIR)/include/bsp/

$(BSP_OBJS): | headers
$(BSP): $(BSP_OBJS)
	$(AR) rcs $@ $(BSP_OBJS)

basic: $(BSP)
	$(MAKE) -C $(BASIC_DIR) mkdirs
	$(MAKE) -C $(BASIC_DIR)/libc
	$(MAKE) -C $(BASIC_DIR)/libs sd ext2 ext3 tinyjson
	# Expose openlibm's own BSD prototypes (j0, lgamma_r, etc.) on bare metal.
	$(MAKE) -C $(BASIC_DIR)/libs/openlibm CC="$(CC) -D__BSD_VISIBLE=1"
	@for dir in $(BASIC_PROGRAMS); do \
		$(MAKE) -C $(BASIC_DIR)/$$dir || exit 1; \
	done

$(UARTD_OBJS): | headers
uartd: basic $(UARTD_OBJS)
	@mkdir -p $(dir $(UARTD))
	$(LD_BIN) -Ttext=100 $(UARTD_OBJS) -o $(UARTD) -L$(BUILD_DIR)/lib $(EWOK_LIBC)

TORQ_AUTO_FETCH ?= 0
TORQ_LOCAL_DIR := $(EWOKOS_ROOT_DIR)/third_party/torq-tile
ifeq ($(origin TORQ_TILE_DIR),undefined)
ifneq ($(origin TOQR_TILE_DIR),undefined)
TORQ_TILE_DIR := $(TOQR_TILE_DIR)
else ifneq ($(wildcard $(TORQ_LOCAL_DIR)/src/common/tqt_common.h),)
TORQ_TILE_DIR := $(TORQ_LOCAL_DIR)
else ifeq ($(TORQ_AUTO_FETCH),1)
TORQ_FETCH_BUILD := $(BUILD_DIR)/torq-tile-fetch
TORQ_TILE_DIR := $(TORQ_FETCH_BUILD)/src

.PHONY: fetch-torq-tile
torq: fetch-torq-tile
fetch-torq-tile:
	cmake -S libs/kuda/fetch-torq-tile -B "$(TORQ_FETCH_BUILD)"
endif
endif

TORQ_MODEL ?= $(TOQR_MODEL)

.PHONY: torq toqr model-rootfs
toqr: torq
ifneq ($(strip $(TORQ_TILE_DIR)),)
torq: basic
	@test -f "$(TORQ_TILE_DIR)/src/common/tqt_common.h" || \
		{ echo "Invalid TORQ_TILE_DIR: $(TORQ_TILE_DIR)" >&2; exit 1; }
	CC="$(CC)" LD_BIN="$(LD_BIN)" LIBGCC="$(LIBGCC)" python3 libs/kuda/compile_torq.py \
		"$(EWOKOS_ROOT_DIR)" "$(BUILD_DIR)" "$(TORQ_TILE_DIR)"
stage: torq

model-rootfs: stage
	@test -n "$(TORQ_MODEL)" || { echo "set TORQ_MODEL to a local GGUF"; exit 1; }
	python3 libs/kuda/model_rootfs.py "$(TARGET_DIR)" "$(TORQ_MODEL)" \
		"$(BUILD_DIR)/a210-model.ext2" "$(MKE2FS)"
else
torq model-rootfs:
	@echo "Set TORQ_TILE_DIR to a TORQ-Tile checkout or use TORQ_AUTO_FETCH=1" >&2
	@exit 1
endif

stage: uartd
	@cp -Rp etc/. $(TARGET_DIR)/etc/
	@mkdir -p $(TARGET_DIR)/dev $(TARGET_DIR)/tmp
ifeq ($(strip $(TORQ_TILE_DIR)),)
	@rm -f "$(TARGET_DIR)/bin/a210-rvv-check" "$(TARGET_DIR)/bin/a210-rvv-bench" \
	    "$(TARGET_DIR)/bin/a210-rvv-graph" \
	    "$(TARGET_DIR)/bin/toqr-check" "$(TARGET_DIR)/bin/toqr-bench" \
	    "$(TARGET_DIR)/etc/toqr/ops.torq" "$(TARGET_DIR)/etc/toqr/llama-torq-tile.torq" \
	    "$(TARGET_DIR)/etc/toqr/ops.toqr" "$(TARGET_DIR)/etc/toqr/llama-torq-tile.toqr" \
	    "$(TARGET_DIR)/etc/toqr/tiny-llama.gguf"
endif

# 32768 one-kilobyte blocks fit the board's 32 MiB embedded-image limit.
# Keep these filesystem features compatible with the kernel ext2 reader.
$(ROOTFS): stage
	$(MKE2FS) -q -F -t ext2 -b 1024 -O none,filetype,sparse_super,large_file -d $(TARGET_DIR) $@.tmp 32768
	mv $@.tmp $@

clean:
	$(MAKE) -C $(BASIC_DIR)/libc clean
	@for dir in libs/sd libs/ext2 libs/ext3 libs/tinyjson libs/openlibm $(BASIC_PROGRAMS); do \
		$(MAKE) -C $(BASIC_DIR)/$$dir clean || exit 1; \
	done
	rm -rf $(ARCH) $(BUILD_DIR)
