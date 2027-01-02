# Family forwarding entry.  projects/kllm and projects/llm regenerate the
# ops.m4 device image through this historical path with HW=macmini.m4; the real
# build rules live in the SKU tree (skus/<sku>/libs/kuda), selected
# here from HW (macmini.m4 -> macmini, macbookpro.m4 -> macbookpro).
include ../../../skus/sku.mk

.PHONY: all test jobcost atomic_probe clean
all test jobcost atomic_probe clean:
	$(MAKE) -C $(SKU_SYSTEM)/libs/kuda $@