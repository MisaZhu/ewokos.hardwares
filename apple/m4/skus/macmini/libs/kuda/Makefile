include ../../../sku.mk
SYS_DIR=$(ewokos)/system
include $(SYS_DIR)/platform/$(ARCH)/make.rule

BUILD_DIR = $(SYS_DIR)/build_$(ARCH)/$(HW)
CORE_DIR = $(ewokos)/projects/kuda/libs/kuda
OPS_DIR = $(ewokos)/projects/kuda/libs/kuda/ops
KUDA_LIB = $(BUILD_DIR)/lib/libkuda.a
BSP_LIB = $(BUILD_DIR)/lib/libkudabsp.a
IMAGE = $(BUILD_DIR)/rootfs/lib/kuda/ops.m4
TEST = $(BUILD_DIR)/rootfs/bin/kuda_vec_add
GRAPH_TEST = $(BUILD_DIR)/rootfs/bin/kuda_graph

# kudacc is a host tool (clang/gcc); the m4 target packs the AGX Apple9
# main/launch blobs into ops.m4.  Prefer clang, fall back to gcc/g++ when
# clang is absent (mirrors the raspi5 kuda flow).
KUDACC_DIR = $(ewokos)/projects/kudacc
KUDACC ?= $(KUDACC_DIR)/bin/kudacc
M4COMP = $(M4_SYSTEM)/libs/agxcompiler
HOST_CC ?= $(shell command -v clang >/dev/null 2>&1 && echo clang || echo gcc)
HOST_CXX ?= $(shell command -v clang++ >/dev/null 2>&1 && echo clang++ || echo g++)

OBJDIR = $(SKU_OBJ_ROOT)/libs/kuda
VPATH = $(SKU_SYSTEM)/libs/kuda:$(M4_SYSTEM)/libs/kuda

CFLAGS += -I$(CORE_DIR)/include -I$(CORE_DIR)/src \
	$(call m4inc,system/libs/kuda/include) \
	-I$(OPS_DIR) \
	-I$(SYS_DIR)/basic/libc/libewoksys/ewoksys/include \
	-I$(BUILD_DIR)/include $(SKU_CFLAGS)

# GPU transport: g2d (default) rides g2dd's kllm IPC (register/map/submit),
# so the client coexists with desktop GPU offload; direct links libagx and
# owns AGX in-process (sole-owner boot only, see backend.c).
KUDA_M4_BACKEND ?= g2d
ifeq ($(KUDA_M4_BACKEND),g2d)
CFLAGS += -DKUDA_M4_G2D -I$(SYS_DIR)/gui/libs/g2dclient/include \
	-I$(SKU_INC_DIR)
TEST_GPU_LIB = -lg2dclient
else
TEST_GPU_LIB = -lagx
endif

BSP_OBJS = $(OBJDIR)/src/backend.o $(OBJDIR)/src/image.o
OPS_CU = $(wildcard $(OPS_DIR)/*.cu)
# The projects/kuda ops tree is optional: when absent, libkuda.a's weak
# kuda_sim_module_ops fallback (bsp_default.c) applies and the m4k image
# path still works, so only pull sim objects whose sources exist.
OPS_SIM_SRC = $(wildcard $(OPS_DIR)/sim_kernels.c $(OPS_DIR)/sim_perf.c)
OPS_OBJS = $(patsubst $(OPS_DIR)/%.cu,$(OBJDIR)/ops/%.o,$(OPS_CU)) \
	$(patsubst $(OPS_DIR)/%.c,$(OBJDIR)/ops/%.o,$(OPS_SIM_SRC))

all: $(KUDA_LIB) $(BSP_LIB) $(IMAGE)

# g2d transport: tests link libg2dclient, staged by gui/libs, so they must
# link after that phase (see the SKU Makefile ordering).  direct transport
# only needs libagx (libs phase) plus the basic-phase libc archives.
test: $(TEST) $(GRAPH_TEST)

$(KUDA_LIB):
	$(MAKE) -C $(CORE_DIR) ARCH=$(ARCH) HW=$(HW)

$(BSP_LIB): $(BSP_OBJS) $(OPS_OBJS)
	@mkdir -p $(dir $@)
	rm -f $@
	$(AR) rcs $@ $(BSP_OBJS) $(OPS_OBJS)
	@mkdir -p $(BUILD_DIR)/include
	cp $(call m4src,system/libs/kuda/include/m4_kuda_image.h) $(BUILD_DIR)/include/

$(OBJDIR)/src/%.o: src/%.c
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS) -c $< -o $@

$(OBJDIR)/ops/%.o: $(OPS_DIR)/%.cu
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS) -DKUDA_SIM -x c -c $< -o $@

$(OBJDIR)/ops/%.o: $(OPS_DIR)/%.c
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS) -DKUDA_SIM -c $< -o $@

$(TEST): $(OBJDIR)/test/vec_add.o $(KUDA_LIB) $(BSP_LIB)
	@mkdir -p $(dir $@)
	$(LD) -Ttext=100 $< -u kuda_backend_bsp -u kuda_sim_module_ops \
		--start-group $(BSP_LIB) $(KUDA_LIB) --end-group \
		-L$(BUILD_DIR)/lib $(TEST_GPU_LIB) $(EWOK_LIBC) -o $@

$(GRAPH_TEST): $(OBJDIR)/test/graph.o $(KUDA_LIB) $(BSP_LIB)
	@mkdir -p $(dir $@)
	$(LD) -Ttext=100 $< -u kuda_backend_bsp -u kuda_sim_module_ops \
		--start-group $(BSP_LIB) $(KUDA_LIB) --end-group \
		-L$(BUILD_DIR)/lib $(TEST_GPU_LIB) $(EWOK_LIBC) -o $@

JOBCOST = $(BUILD_DIR)/rootfs/bin/kuda_jobcost
jobcost: $(JOBCOST)
$(JOBCOST): $(OBJDIR)/test/jobcost.o $(KUDA_LIB) $(BSP_LIB)
	@mkdir -p $(dir $@)
	$(LD) -Ttext=100 $< -u kuda_backend_bsp -u kuda_sim_module_ops \
		--start-group $(BSP_LIB) $(KUDA_LIB) --end-group \
		-L$(BUILD_DIR)/lib $(TEST_GPU_LIB) $(EWOK_LIBC) -o $@

$(OBJDIR)/test/%.o: test/%.c
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS) -c $< -o $@

# Build the host compiler + m4 backend, then compile the ops TU into the
# m4k image.  CC/HOST_CC are pinned to host compilers so a cross-build env
# (aarch64-none-elf-gcc) never leaks into the host tool build.  The glue
# sources are prerequisites too: a codegen fix must regenerate the image,
# not leave a stale one behind (the recipe's sub-make rebuilds the tools).
KUDACC_SRC = $(wildcard $(KUDACC_DIR)/src/*.c $(KUDACC_DIR)/src/kfe/*.c \
	$(KUDACC_DIR)/src/codegen/*.c $(KUDACC_DIR)/src/codegen/targets/*.c \
	$(KUDACC_DIR)/backends/m4/*.c)
M4COMP_SRC = $(wildcard $(M4COMP)/m4_pglc.c $(M4COMP)/m4_blob.c \
	$(M4COMP)/src/asahi/compiler/*.c)
# The shared NIR frontend is part of the compiler too: a vectorizer or
# lowering fix there must regenerate the image, not leave a stale one.
M4FE_SRC = $(wildcard \
	$(ewokos)/projects/opengl/libs/gles/pglcompiler/mesa/src/compiler/nir/*.c \
	$(ewokos)/projects/opengl/libs/gles/pglcompiler/mesa/src/compiler/glsl/*.c \
	$(ewokos)/projects/opengl/libs/gles/pglcompiler/mesa/src/compiler/*.c \
	$(ewokos)/projects/opengl/libs/gles/pglcompiler/*.c)
$(IMAGE): $(OPS_CU) $(CORE_DIR)/../../scripts/ops_all.cu $(KUDACC_SRC) \
		$(M4COMP_SRC) $(M4FE_SRC) \
		$(call m4src,system/libs/kuda/include/m4_kuda_image.h)
	@mkdir -p $(dir $@)
	$(MAKE) -C $(KUDACC_DIR) bin/kudacc bin/kudacc-m4 \
		CC=cc HOST_CC=$(HOST_CC) HOST_CXX=$(HOST_CXX) AR=ar
	$(KUDACC) --target apple.m4 -o $@ $(CORE_DIR)/../../scripts/ops_all.cu

clean:
	rm -rf $(OBJDIR)
	rm -f $(BSP_LIB) $(IMAGE) $(TEST) $(GRAPH_TEST)
	$(MAKE) -C $(CORE_DIR) ARCH=$(ARCH) HW=$(HW) clean

.PHONY: all test clean