include ../../make.inc
SYS_DIR=$(ewokos)/system
include $(SYS_DIR)/platform/$(ARCH)/make.rule

BUILD_DIR = $(SYS_DIR)/build_$(ARCH)/$(HW)
CORE_DIR = $(ewokos)/projects/kuda/libs/kuda
OPS_DIR = $(ewokos)/projects/kuda/libs/kuda/ops
KUDA_LIB = $(BUILD_DIR)/lib/libkuda.a
BSP_LIB = $(BUILD_DIR)/lib/libkudabsp.a
IMAGE = $(BUILD_DIR)/rootfs/lib/kuda/ops.v3d
TEST = $(BUILD_DIR)/rootfs/bin/kuda_vec_add
GRAPH_TEST = $(BUILD_DIR)/rootfs/bin/kuda_graph

# kudacc is a host tool (clang/gcc), built like the other Makefile.host flows;
# the raspi5 target packs the V3D QPU image into ops.v3d.  Prefer clang, fall
# back to gcc/g++ when clang is absent (mirrors the q8b tools/Makefile.host).
KUDACC_DIR = $(ewokos)/projects/kudacc
KUDACC ?= $(KUDACC_DIR)/bin/kudacc
HOST_CC ?= $(shell command -v clang >/dev/null 2>&1 && echo clang || echo gcc)
HOST_CXX ?= $(shell command -v clang++ >/dev/null 2>&1 && echo clang++ || echo g++)

CFLAGS += -I$(CORE_DIR)/include -I$(CORE_DIR)/src -Iinclude \
	-I$(OPS_DIR) \
	-I$(SYS_DIR)/gui/libs/g2dclient/include \
	-I$(SYS_DIR)/basic/libc/libewoksys/ewoksys/include \
	-I$(BUILD_DIR)/include

BSP_OBJS = $(ARCH)/src/backend.o $(ARCH)/src/image.o
OPS_CU = $(wildcard $(OPS_DIR)/*.cu)
# The projects/kuda ops tree is optional: when absent, libkuda.a's weak
# kuda_sim_module_ops fallback (bsp_default.c) applies and the v3d image
# path still works, so only pull sim objects whose sources exist.
OPS_SIM_SRC = $(wildcard $(OPS_DIR)/sim_kernels.c $(OPS_DIR)/sim_perf.c)
OPS_OBJS = $(patsubst $(OPS_DIR)/%.cu,$(ARCH)/ops/%.o,$(OPS_CU)) \
	$(patsubst $(OPS_DIR)/%.c,$(ARCH)/ops/%.o,$(OPS_SIM_SRC))

all: $(KUDA_LIB) $(BSP_LIB) $(IMAGE)

# The test links libg2dclient/libewoksys/libgloss/libopenlibm, which are not
# staged yet during the basic_sys libs phase on a fresh SDK; the machine
# gui_sys target builds it after gui/libs installs libg2dclient.
test: $(TEST) $(GRAPH_TEST)

$(KUDA_LIB):
	$(MAKE) -C $(CORE_DIR) ARCH=$(ARCH) HW=$(HW)

$(BSP_LIB): $(BSP_OBJS) $(OPS_OBJS)
	@mkdir -p $(dir $@)
	rm -f $@
	$(AR) rcs $@ $(BSP_OBJS) $(OPS_OBJS)
	@mkdir -p $(BUILD_DIR)/include
	cp include/v3d_kuda_image.h $(BUILD_DIR)/include/

$(ARCH)/src/%.o: src/%.c
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS) -c $< -o $@

$(ARCH)/ops/%.o: $(OPS_DIR)/%.cu
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS) -DKUDA_SIM -x c -c $< -o $@

$(ARCH)/ops/%.o: $(OPS_DIR)/%.c
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS) -DKUDA_SIM -c $< -o $@

$(TEST): $(ARCH)/test/vec_add.o $(KUDA_LIB) $(BSP_LIB)
	@mkdir -p $(dir $@)
	$(LD) -Ttext=100 $< -u kuda_backend_bsp -u kuda_sim_module_ops \
		--start-group $(BSP_LIB) $(KUDA_LIB) --end-group \
		-L$(BUILD_DIR)/lib -lg2dclient -lopenlibm $(EWOK_LIBC) -o $@

$(GRAPH_TEST): $(ARCH)/test/graph.o $(KUDA_LIB) $(BSP_LIB)
	@mkdir -p $(dir $@)
	$(LD) -Ttext=100 $< -u kuda_backend_bsp -u kuda_sim_module_ops \
		--start-group $(BSP_LIB) $(KUDA_LIB) --end-group \
		-L$(BUILD_DIR)/lib -lg2dclient -lopenlibm $(EWOK_LIBC) -o $@

$(ARCH)/test/%.o: test/%.c
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS) -c $< -o $@

# Build the host compiler + raspi5 backend, then compile the ops TU into the
# V3D image.  CC/HOST_CC are pinned to host compilers so a cross-build env
# (aarch64-none-elf-gcc) never leaks into the host tool build.  The compiler
# sources are prerequisites too: a codegen fix must regenerate the image,
# not leave a stale one behind (the recipe's sub-make rebuilds the tools).
KUDACC_SRC = $(wildcard $(KUDACC_DIR)/src/*.c $(KUDACC_DIR)/src/kfe/*.c \
	$(KUDACC_DIR)/src/codegen/*.c $(KUDACC_DIR)/src/codegen/targets/*.c \
	$(KUDACC_DIR)/backends/v3d/*.c)
V3DC_SRC = $(wildcard $(SYS_DIR)/libs/v3dcompiler/*.c $(SYS_DIR)/libs/v3dcompiler/*.cpp)
$(IMAGE): $(OPS_CU) $(CORE_DIR)/../../scripts/ops_all.cu $(KUDACC_SRC) $(V3DC_SRC)
	@mkdir -p $(dir $@)
	$(MAKE) -C $(KUDACC_DIR) bin/kudacc bin/kudacc-v3d \
		CC=cc HOST_CC=$(HOST_CC) HOST_CXX=$(HOST_CXX) AR=ar
	$(KUDACC) --target raspi5 -o $@ $(CORE_DIR)/../../scripts/ops_all.cu

clean:
	rm -rf $(ARCH)
	rm -f $(BSP_LIB) $(IMAGE) $(TEST) $(GRAPH_TEST)
	$(MAKE) -C $(CORE_DIR) ARCH=$(ARCH) HW=$(HW) clean

.PHONY: all test clean