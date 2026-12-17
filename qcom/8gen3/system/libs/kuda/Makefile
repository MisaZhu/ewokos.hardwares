include ../../make.inc
SYS_DIR=$(ewokos)/system
include $(SYS_DIR)/platform/$(ARCH)/make.rule

BUILD_DIR = $(SYS_DIR)/build_$(ARCH)/$(HW)
CORE_DIR = $(ewokos)/projects/kuda/libs/kuda
OPS_DIR = $(ewokos)/projects/kuda/libs/kuda/ops
KUDA_LIB = $(BUILD_DIR)/lib/libkuda.a
BSP_LIB = $(BUILD_DIR)/lib/libkudabsp.a
IMAGE = $(BUILD_DIR)/rootfs/lib/kuda/ops.q8b
TEST = $(BUILD_DIR)/rootfs/bin/kuda_vec_add
GRAPH_TEST = $(BUILD_DIR)/rootfs/bin/kuda_graph

CFLAGS += -I$(CORE_DIR)/include -I$(CORE_DIR)/src -Iinclude \
	-I$(OPS_DIR) -I../adreno/include \
	-I$(SYS_DIR)/gui/libs/g2dclient/include \
	-I$(SYS_DIR)/basic/libc/libewoksys/ewoksys/include \
	-I$(BUILD_DIR)/include

BSP_OBJS = $(ARCH)/src/backend.o $(ARCH)/src/image.o
OPS_CU = $(wildcard $(OPS_DIR)/*.cu)
# The projects/kuda ops tree is optional: when absent, libkuda.a's weak
# kuda_sim_module_ops fallback (bsp_default.c) applies and the Adreno image
# path still works, so only pull sim objects whose sources exist.
OPS_SIM_SRC = $(wildcard $(OPS_DIR)/sim_kernels.c $(OPS_DIR)/sim_perf.c)
OPS_OBJS = $(patsubst $(OPS_DIR)/%.cu,$(ARCH)/ops/%.o,$(OPS_CU)) \
	$(patsubst $(OPS_DIR)/%.c,$(ARCH)/ops/%.o,$(OPS_SIM_SRC))

all: $(KUDA_LIB) $(BSP_LIB) $(IMAGE)

# The test links libg2dclient/libewoksys/libgloss/libopenlibm, which are not
# staged yet during the basic_sys libs phase on a fresh SDK; the machine
# gui_sys target builds it after gui/libs installs libg2dclient.
test: $(TEST) $(GRAPH_TEST)

# Always recurse: the core Makefile owns object staleness.  A plain rule
# here would never fire once libkuda.a exists, leaving a stale archive whose
# launch-cfg ABI can mismatch freshly compiled BSP objects.
.PHONY: $(KUDA_LIB)
$(KUDA_LIB):
	$(MAKE) -C $(CORE_DIR) ARCH=$(ARCH) HW=$(HW)

$(BSP_LIB): $(BSP_OBJS) $(OPS_OBJS)
	@mkdir -p $(dir $@)
	rm -f $@
	$(AR) rcs $@ $(BSP_OBJS) $(OPS_OBJS)
	@mkdir -p $(BUILD_DIR)/include
	cp include/q8b_kuda_image.h $(BUILD_DIR)/include/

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

$(IMAGE): $(wildcard shaders/*.comp) tools/generate.c tools/Makefile.host include/q8b_kuda_image.h
	@mkdir -p $(dir $@)
	$(MAKE) -f tools/Makefile.host image IMAGE=$(IMAGE)

clean:
	rm -rf $(ARCH)
	rm -f $(BSP_LIB) $(IMAGE) $(TEST) $(GRAPH_TEST)
	$(MAKE) -C $(CORE_DIR) ARCH=$(ARCH) HW=$(HW) clean

.PHONY: all test clean
