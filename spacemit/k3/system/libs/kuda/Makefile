include ../../make.inc
SYS_DIR=$(ewokos)/system
include $(SYS_DIR)/platform/$(ARCH)/make.rule

BUILD_DIR = $(SYS_DIR)/build_$(ARCH)/$(HW)
CORE_DIR = $(ewokos)/projects/kuda/libs/kuda
OPS_DIR = $(CORE_DIR)/ops
BSP_LIB = $(BUILD_DIR)/lib/libkudabsp.a
TEST = $(BUILD_DIR)/rootfs/bin/k3_kuda_check
GRAPH_TEST = $(BUILD_DIR)/rootfs/bin/k3_kuda_graph
A100_TEST = $(BUILD_DIR)/rootfs/bin/k3_a100_job
A100_KUDA_TEST = $(BUILD_DIR)/rootfs/bin/k3_a100_kuda
FILECRC = $(BUILD_DIR)/rootfs/bin/filecrc
MATHTEST = $(BUILD_DIR)/rootfs/bin/mathtest
BLOBMATH = $(BUILD_DIR)/rootfs/bin/blobmath
A100_QUANT = $(BUILD_DIR)/rootfs/bin/a100_quant
A100_GQA = $(BUILD_DIR)/rootfs/bin/a100_gqa
A100_ROPE = $(BUILD_DIR)/rootfs/bin/a100_rope
A100_LARGE = $(BUILD_DIR)/rootfs/bin/a100_large
MALLOCTEST = $(BUILD_DIR)/rootfs/bin/malloctest
K3_KUDA_BACKEND ?= k3ai
K3AI_LIB = $(BUILD_DIR)/lib/libk3ai.a
K3AI_BENCH = $(BUILD_DIR)/rootfs/bin/k3ai_bench
K3_RVK_CHECK = $(BUILD_DIR)/rootfs/bin/k3_rvk_check
OPS_IMAGE = $(BUILD_DIR)/rootfs/lib/kuda/ops.cubin
RVK_IMAGE = $(BUILD_DIR)/rootfs/lib/kuda/ops_rv.kfatbin
KUDACC ?= $(ewokos)/projects/kudacc/bin/kudacc
A100_IMAGE = $(BUILD_DIR)/rootfs/lib/kuda/ops.a100
A100_BLOB = $(ARCH)/a100/blob.bin
TORQ_TILE_DIR ?= /tmp/torq-tile-k3
OBJCOPY ?= $(CROSS_COMPILE)objcopy

CFLAGS += -I$(CORE_DIR)/include -I$(CORE_DIR)/src -Iinclude \
	-I$(OPS_DIR) -I$(BUILD_DIR)/include -I../../../include

ifeq ($(K3_KUDA_BACKEND),a100_blob)
BSP_OBJS = $(ARCH)/src/image.o $(ARCH)/src/k3_model.o $(ARCH)/src/backend_a100.o
KUDA_EXTRA_LIBS =
else
BSP_OBJS = $(ARCH)/src/k3_kuda_backend.o
KUDA_EXTRA_LIBS = -lk3ai
endif
# CPU twins of the nvcc operator set: same single-source .cu files the
# sm_87 cubin is built from, compiled as C under KUDA_SIM.  The sim backend
# binds cubin kernels to these by name.
OPS_CU = $(wildcard $(OPS_DIR)/*.cu)
OPS_SIM_SRC = $(wildcard $(OPS_DIR)/sim_kernels.c $(OPS_DIR)/sim_perf.c)
OPS_OBJS = $(patsubst $(OPS_DIR)/%.cu,$(ARCH)/ops/%.o,$(OPS_CU)) \
	$(patsubst $(OPS_DIR)/%.c,$(ARCH)/ops/%.o,$(OPS_SIM_SRC))

all: core k3ai $(BSP_LIB)

k3ai:
	$(MAKE) -C ../k3ai ARCH=$(ARCH) HW=$(HW)

# Always recurse: the core Makefile tracks its own object deps, while a
# bare file target here would be skipped once libkuda.a exists (stale lib).
core:
	$(MAKE) -C $(CORE_DIR) ARCH=$(ARCH) HW=$(HW)

$(BSP_LIB): k3ai $(BSP_OBJS) $(OPS_OBJS)
	@mkdir -p $(dir $@)
	rm -f $@
	$(AR) rcs $@ $(BSP_OBJS) $(OPS_OBJS)

# On-board smoke test; built after the system libs phase staged ewok libc.
test: $(TEST) $(GRAPH_TEST) $(K3AI_BENCH) $(K3_RVK_CHECK) $(OPS_IMAGE) $(A100_TEST) $(A100_IMAGE) $(A100_KUDA_TEST) $(FILECRC) $(MATHTEST) $(BLOBMATH) $(A100_QUANT) $(A100_GQA) $(A100_ROPE) $(A100_LARGE) $(MALLOCTEST)

rvk: $(K3_RVK_CHECK) $(RVK_IMAGE)

# A100 RVV ops blob + K3A1 module image (header + blob).
$(A100_BLOB): $(wildcard a100/*.c a100/*.h a100/*.lds) tools/build_blob.sh
	TORQ_TILE_DIR=$(TORQ_TILE_DIR) CC="$(CC)" CXX="$(CXX)" \
		OBJCOPY=$(OBJCOPY) sh tools/build_blob.sh $(A100_BLOB)

$(A100_IMAGE): $(A100_BLOB)
	@mkdir -p $(dir $@)
	python3 -c "import struct,sys; blob=open('$(A100_BLOB)','rb').read(); \
		open('$(A100_IMAGE)','wb').write(struct.pack('<IIII',0x3141334b,13,len(blob),0)+blob)"

$(TEST): $(ARCH)/test/vec_add.o $(BSP_LIB)
	@mkdir -p $(dir $@)
	$(LD) -Ttext=100 $< -u kuda_backend_bsp -u kuda_sim_module_ops \
		--start-group $(BSP_LIB) $(BUILD_DIR)/lib/libkuda.a $(KUDA_EXTRA_LIBS) --end-group \
		-L$(BUILD_DIR)/lib -lopenlibm $(EWOK_LIBC) -o $@

$(GRAPH_TEST): $(ARCH)/test/graph.o $(BSP_LIB)
	@mkdir -p $(dir $@)
	$(LD) -Ttext=100 $< -u kuda_backend_bsp -u kuda_sim_module_ops \
		--start-group $(BSP_LIB) $(BUILD_DIR)/lib/libkuda.a $(KUDA_EXTRA_LIBS) --end-group \
		-L$(BUILD_DIR)/lib -lopenlibm $(EWOK_LIBC) -o $@

$(K3AI_BENCH): $(ARCH)/test/k3ai_bench.o k3ai
	@mkdir -p $(dir $@)
	$(LD) -Ttext=100 $< -L$(BUILD_DIR)/lib -lk3ai -lopenlibm $(EWOK_LIBC) -o $@

$(K3_RVK_CHECK): $(ARCH)/test/k3_rvk_check.o $(BSP_LIB)
	@mkdir -p $(dir $@)
	$(LD) -z norelro -Ttext=100 $< -u kuda_backend_bsp -u kuda_sim_module_ops \
		--start-group $(BSP_LIB) $(BUILD_DIR)/lib/libkuda.a $(KUDA_EXTRA_LIBS) --end-group \
		-L$(BUILD_DIR)/lib -lopenlibm $(EWOK_LIBC) -o $@

$(RVK_IMAGE): $(OPS_CU) $(CORE_DIR)/../../scripts/ops_all.cu
	@mkdir -p $(dir $@)
	$(KUDACC) --target spacemit.k3 -o $@ $(CORE_DIR)/../../scripts/ops_all.cu

# A100 job test: upload an RVV kernel blob to the kernel code page and
# dispatch through the mailbox (X100 userspace -> A100 hart8).
$(A100_TEST): $(ARCH)/test/a100_job.o
	@mkdir -p $(dir $@)
	$(LD) -Ttext=100 $< -L$(BUILD_DIR)/lib $(EWOK_LIBC) -o $@

$(A100_KUDA_TEST): $(ARCH)/test/a100_kuda.o $(BSP_LIB)
	@mkdir -p $(dir $@)
	$(LD) -Ttext=100 $< -u kuda_backend_bsp -u kuda_sim_module_ops \
		--start-group $(BSP_LIB) $(BUILD_DIR)/lib/libkuda.a $(KUDA_EXTRA_LIBS) --end-group \
		-L$(BUILD_DIR)/lib -lopenlibm $(EWOK_LIBC) -o $@

$(FILECRC): $(ARCH)/test/filecrc.o
	@mkdir -p $(dir $@)
	$(LD) -Ttext=100 $< -L$(BUILD_DIR)/lib $(EWOK_LIBC) -o $@

$(MATHTEST): $(ARCH)/test/mathtest.o
	@mkdir -p $(dir $@)
	$(LD) -Ttext=100 $< -L$(BUILD_DIR)/lib -lopenlibm $(EWOK_LIBC) -o $@

$(ARCH)/a100_math.o: a100/a100_math.c
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS) -fPIC -fvisibility=hidden -mcmodel=medany -mno-relax -c $< -o $@

$(BLOBMATH): $(ARCH)/test/blobmath.o $(ARCH)/a100_math.o
	@mkdir -p $(dir $@)
	$(LD) -Ttext=100 $(ARCH)/test/blobmath.o $(ARCH)/a100_math.o \
		-L$(BUILD_DIR)/lib $(EWOK_LIBC) -o $@

$(A100_QUANT): $(ARCH)/test/a100_quant.o $(BSP_LIB)
	@mkdir -p $(dir $@)
	$(LD) -Ttext=100 $< -u kuda_backend_bsp -u kuda_sim_module_ops \
		--start-group $(BSP_LIB) $(BUILD_DIR)/lib/libkuda.a $(KUDA_EXTRA_LIBS) \
		$(BUILD_DIR)/lib/libllmgguf.a --end-group \
		-L$(BUILD_DIR)/lib -lopenlibm $(EWOK_LIBC) -o $@

$(A100_GQA): $(ARCH)/test/a100_gqa.o $(BSP_LIB)
	@mkdir -p $(dir $@)
	$(LD) -Ttext=100 $< -u kuda_backend_bsp -u kuda_sim_module_ops \
		--start-group $(BSP_LIB) $(BUILD_DIR)/lib/libkuda.a $(KUDA_EXTRA_LIBS) --end-group \
		-L$(BUILD_DIR)/lib -lopenlibm $(EWOK_LIBC) -o $@

$(A100_ROPE): $(ARCH)/test/a100_rope.o $(BSP_LIB)
	@mkdir -p $(dir $@)
	$(LD) -Ttext=100 $< -u kuda_backend_bsp -u kuda_sim_module_ops \
		--start-group $(BSP_LIB) $(BUILD_DIR)/lib/libkuda.a $(KUDA_EXTRA_LIBS) --end-group \
		-L$(BUILD_DIR)/lib -lopenlibm $(EWOK_LIBC) -o $@

$(A100_LARGE): $(ARCH)/test/a100_large.o $(BSP_LIB)
	@mkdir -p $(dir $@)
	$(LD) -Ttext=100 $< -u kuda_backend_bsp -u kuda_sim_module_ops \
		--start-group $(BSP_LIB) $(BUILD_DIR)/lib/libkuda.a $(KUDA_EXTRA_LIBS) --end-group \
		-L$(BUILD_DIR)/lib -lopenlibm $(EWOK_LIBC) -o $@

$(MALLOCTEST): $(ARCH)/test/malloctest.o
	@mkdir -p $(dir $@)
	$(LD) -Ttext=100 $< -L$(BUILD_DIR)/lib $(EWOK_LIBC) -o $@

$(ARCH)/test/a100_job.o: test/a100_job.c $(ARCH)/test/a100_vec_add_blob.h
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS) -Iinclude -I../../../include -I$(ARCH)/test \
		-I$(SYS_DIR)/basic/libc/libewoksys/ewoksys/include -c $< -o $@

$(ARCH)/test/a100_vec_add_blob.h: test/a100_vec_add.S
	@mkdir -p $(dir $@)
	$(CC) -march=rv64gcv_zicbom -mabi=lp64d -mno-relax -c $< -o $(ARCH)/test/a100_vec_add.o
	$(OBJCOPY) -O binary -j .text $(ARCH)/test/a100_vec_add.o $(ARCH)/test/a100_vec_add_blob
	cd $(ARCH)/test && xxd -i a100_vec_add_blob > a100_vec_add_blob.h

$(OPS_IMAGE): $(CORE_DIR)/../../cubin/ops.cubin
	@mkdir -p $(dir $@)
	cp $< $@

$(ARCH)/src/k3_kuda_backend.o: src/k3_kuda_backend.c k3ai
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS) -march=rv64gcv_zba_zbb_zbs -mabi=lp64d -c $< -o $@

$(ARCH)/test/k3ai_bench.o: test/k3ai_bench.c k3ai
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS) -march=rv64gcv_zba_zbb_zbs -mabi=lp64d -I$(SYS_DIR)/basic/libc/libewoksys/ewoksys/include -c $< -o $@

$(ARCH)/src/%.o: src/%.c
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS) -c $< -o $@

$(ARCH)/test/%.o: test/%.c
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS) -I$(SYS_DIR)/basic/libc/libewoksys/ewoksys/include -c $< -o $@

$(ARCH)/ops/%.o: $(OPS_DIR)/%.cu
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS) -Wno-unused-parameter -Wno-sign-compare -DKUDA_SIM -x c -c $< -o $@

$(ARCH)/ops/%.o: $(OPS_DIR)/%.c
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS) -Wno-unused-parameter -Wno-sign-compare -DKUDA_SIM -c $< -o $@

clean:
	rm -rf $(ARCH)
	rm -f $(BSP_LIB) $(TEST) $(K3AI_BENCH) $(K3_RVK_CHECK) $(RVK_IMAGE)
	$(MAKE) -C $(CORE_DIR) ARCH=$(ARCH) HW=$(HW) clean

.PHONY: all test rvk clean core k3ai