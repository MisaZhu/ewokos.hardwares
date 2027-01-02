include ../../../sku.mk
SYS_DIR=$(ewokos)/system
include $(SYS_DIR)/platform/$(ARCH)/make.rule

BUILD_DIR = $(SYS_DIR)/build_$(ARCH)/$(HW)
# Headers only: the shared kuda core (libkuda.a) and the ops image are built
# from projects/, never from this system Makefile.
CORE_DIR = $(ewokos)/projects/kuda/libs/kuda
KUDA_LIB = $(BUILD_DIR)/lib/libkuda.a
BSP_LIB = $(BUILD_DIR)/lib/libkudabsp.a
TEST = $(BUILD_DIR)/rootfs/bin/kuda_vec_add
GRAPH_TEST = $(BUILD_DIR)/rootfs/bin/kuda_graph
APROBE_TEST = $(BUILD_DIR)/rootfs/bin/kuda_atomic_probe

OBJDIR = $(SKU_OBJ_ROOT)/libs/kuda
VPATH = $(SKU_SYSTEM)/libs/kuda:$(M4_SYSTEM)/libs/kuda

CFLAGS += -I$(CORE_DIR)/include -I$(CORE_DIR)/src \
	$(call m4inc,system/libs/kuda/include) \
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

all: $(BSP_LIB)

# g2d transport: tests link libg2dclient, staged by gui/libs, so they must
# link after that phase.  libkuda.a is staged by the projects/kuda build;
# nothing here compiles projects sources.
test: $(TEST) $(GRAPH_TEST)

atomic_probe: $(APROBE_TEST)

$(BSP_LIB): $(BSP_OBJS) $(call m4src,system/libs/kuda/include/m4_kuda_image.h)
	@mkdir -p $(dir $@)
	rm -f $@
	$(AR) rcs $@ $(BSP_OBJS)
	@mkdir -p $(BUILD_DIR)/include
	cp $(call m4src,system/libs/kuda/include/m4_kuda_image.h) $(BUILD_DIR)/include/

$(OBJDIR)/src/%.o: src/%.c
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS) -c $< -o $@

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

$(APROBE_TEST): $(OBJDIR)/test/atomic_probe.o $(KUDA_LIB) $(BSP_LIB)
	@mkdir -p $(dir $@)
	$(LD) -Ttext=100 $< -u kuda_backend_bsp -u kuda_sim_module_ops \
		--start-group $(BSP_LIB) $(KUDA_LIB) --end-group \
		-L$(BUILD_DIR)/lib $(TEST_GPU_LIB) $(EWOK_LIBC) -o $@

$(OBJDIR)/test/%.o: test/%.c
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS) -c $< -o $@

clean:
	rm -rf $(OBJDIR)
	rm -f $(BSP_LIB) $(TEST) $(GRAPH_TEST)

.PHONY: all test atomic_probe clean