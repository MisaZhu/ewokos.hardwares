include ../../make.inc
SYS_DIR=$(ewokos)/system
include $(SYS_DIR)/platform/$(ARCH)/make.rule

BUILD_DIR = $(SYS_DIR)/build_$(ARCH)/$(HW)
CORE_DIR = $(ewokos)/projects/kuda/libs/kuda
KUDA_LIB = $(BUILD_DIR)/lib/libkuda.a
BSP_LIB = $(BUILD_DIR)/lib/libkudabsp.a
IMAGE = $(BUILD_DIR)/rootfs/lib/kuda/ops.gfx1151
IMAGE_SRC = $(ewokos)/projects/kuda/scripts/ops_all.cu
KUDACC ?= $(ewokos)/projects/kudacc/bin/kudacc

CFLAGS += -I$(CORE_DIR)/include -I$(CORE_DIR)/src -Iinclude \
	-I../bsp/include \
	-I$(SYS_DIR)/basic/libs/bsp/include \
	-I$(SYS_DIR)/basic/libc/libewoksys/ewoksys/include \
	-I$(SYS_DIR)/gui/libs/g2dclient/include \
	-I$(BUILD_DIR)/include

# Backend variant: "backend" cold-initializes the compute queue in the client
# process (exclusive - needs a boot without g2dd); "backend_g2d" rides the
# g2dd CL transport so compute coexists with the GUI.  Select at build time:
#   make KUDA_BACKEND=backend_g2d
KUDA_BACKEND ?= backend
BSP_OBJS = $(ARCH)/src/$(KUDA_BACKEND).o

TEST = $(BUILD_DIR)/rootfs/bin/kuda_vec_add
OPTEST = $(BUILD_DIR)/rootfs/bin/kuda_op_check

all: $(KUDA_LIB) $(BSP_LIB) $(IMAGE)

test: $(TEST) $(OPTEST)

$(TEST): $(ARCH)/test/vec_add.o $(KUDA_LIB) $(BSP_LIB)
	@mkdir -p $(dir $@)
	$(LD) -Ttext=100 $< -u kuda_backend_bsp -u kuda_sim_module_ops \
		--start-group $(BSP_LIB) $(KUDA_LIB) --end-group \
		-L$(BUILD_DIR)/lib -lbsp -lg2dclient -lopenlibm $(EWOK_LIBC) -o $@

$(OPTEST): $(ARCH)/test/op_check.o $(KUDA_LIB) $(BSP_LIB)
	@mkdir -p $(dir $@)
	$(LD) -Ttext=100 $< -u kuda_backend_bsp -u kuda_sim_module_ops \
		--start-group $(BSP_LIB) $(KUDA_LIB) --end-group \
		-L$(BUILD_DIR)/lib -lbsp -lg2dclient -lopenlibm $(EWOK_LIBC) -o $@

$(ARCH)/test/%.o: test/%.c
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS) -c $< -o $@

.PHONY: $(KUDA_LIB)
$(KUDA_LIB):
	$(MAKE) -C $(CORE_DIR) ARCH=$(ARCH) HW=$(HW)

$(BSP_LIB): $(BSP_OBJS)
	@mkdir -p $(dir $@)
	rm -f $@
	$(AR) rcs $@ $(BSP_OBJS)
	@mkdir -p $(BUILD_DIR)/include
	cp include/gfx1151_kuda_image.h $(BUILD_DIR)/include/

$(ARCH)/src/%.o: src/%.c include/gfx1151_kuda_image.h
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS) -c $< -o $@

image: $(IMAGE)

$(IMAGE): $(IMAGE_SRC) tools/build_image.sh
	@mkdir -p $(dir $@)
	KUDACC=$(KUDACC) tools/build_image.sh $@

clean:
	rm -rf $(ARCH)
	rm -f $(BSP_LIB) $(IMAGE) $(TEST) $(OPTEST)
	$(MAKE) -C $(CORE_DIR) ARCH=$(ARCH) HW=$(HW) clean

.PHONY: all test image clean
