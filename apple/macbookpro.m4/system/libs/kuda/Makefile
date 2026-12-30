include ../../make.inc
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

CFLAGS += -I$(CORE_DIR)/include -I$(CORE_DIR)/src -Iinclude \
	-I$(SYS_DIR)/basic/libc/libewoksys/ewoksys/include \
	-I$(BUILD_DIR)/include

# GPU transport: g2d (default) rides g2dd's kllm IPC (register/map/submit),
# so the client coexists with desktop GPU offload; direct links libagx and
# owns AGX in-process (sole-owner boot only, see backend.c).
KUDA_M4_BACKEND ?= g2d
ifeq ($(KUDA_M4_BACKEND),g2d)
CFLAGS += -DKUDA_M4_G2D -I$(SYS_DIR)/gui/libs/g2dclient/include \
	-I$(MAKEINC_DIR)/../include
TEST_GPU_LIB = -lg2dclient
else
TEST_GPU_LIB = -lagx
endif

BSP_OBJS = $(ARCH)/src/backend.o $(ARCH)/src/image.o

all: $(BSP_LIB)

# g2d transport: tests link libg2dclient, staged by gui/libs, so they must
# link after that phase.  libkuda.a is staged by the projects/kuda build;
# nothing here compiles projects sources.
test: $(TEST) $(GRAPH_TEST)

$(BSP_LIB): $(BSP_OBJS) include/m4_kuda_image.h
	@mkdir -p $(dir $@)
	rm -f $@
	$(AR) rcs $@ $(BSP_OBJS)
	@mkdir -p $(BUILD_DIR)/include
	cp include/m4_kuda_image.h $(BUILD_DIR)/include/

$(ARCH)/src/%.o: src/%.c
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS) -c $< -o $@

$(TEST): $(ARCH)/test/vec_add.o $(KUDA_LIB) $(BSP_LIB)
	@mkdir -p $(dir $@)
	$(LD) -Ttext=100 $< -u kuda_backend_bsp -u kuda_sim_module_ops \
		--start-group $(BSP_LIB) $(KUDA_LIB) --end-group \
		-L$(BUILD_DIR)/lib $(TEST_GPU_LIB) $(EWOK_LIBC) -o $@

$(GRAPH_TEST): $(ARCH)/test/graph.o $(KUDA_LIB) $(BSP_LIB)
	@mkdir -p $(dir $@)
	$(LD) -Ttext=100 $< -u kuda_backend_bsp -u kuda_sim_module_ops \
		--start-group $(BSP_LIB) $(KUDA_LIB) --end-group \
		-L$(BUILD_DIR)/lib $(TEST_GPU_LIB) $(EWOK_LIBC) -o $@

$(ARCH)/test/%.o: test/%.c
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS) -c $< -o $@

clean:
	rm -rf $(ARCH)
	rm -f $(BSP_LIB) $(TEST) $(GRAPH_TEST)

.PHONY: all test clean