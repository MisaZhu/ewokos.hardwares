# Apple M4 family: SKU resolution for every build entry.
#
# apple/m4 is a SoC family, not a single machine.  kernel/, efi/, include/
# and system/ hold the sources both SKUs share; skus/<sku>/ holds the build
# entry (Makefile + make.inc), the boot profiles and every source file that
# differs between the Mac mini and the MacBook Pro.
# system/ deliberately has no Makefile/make.inc of its own: a module Makefile
# includes this fragment, which selects the SKU from SKU= (explicit) or HW=
# (macmini.m4 [legacy: m4] -> macmini, macbookpro.m4 -> macbookpro) and pulls in that SKU's
# make.inc.  Source files resolve SKU-first through VPATH / $(call m4src,...),
# objects are keyed by SKU so the two boards never share a .o.
M4_DIR := $(patsubst %/,%,$(abspath $(dir $(lastword $(MAKEFILE_LIST)))/..))
# Explicit SKU= wins, then HW= (macmini.m4 [legacy: m4] -> macmini,
# macbookpro.m4 -> macbookpro).  A bare `make` in the shared kernel/efi dirs
# follows the SKU that already has build outputs on this machine (staged
# rootfs first, then objects); macmini stays the last-resort default.
ifeq ($(origin SKU),undefined)
SKU := $(if $(filter macbookpro.m4,$(HW)),macbookpro,)
ifeq ($(SKU),)
SKU := $(firstword $(foreach s,macmini macbookpro,$(if $(wildcard $(M4_DIR)/skus/$(s)/build_$(if $(ARCH),$(ARCH),aarch64)/sbin/init),$(s),)))
endif
ifeq ($(SKU),)
SKU := $(firstword $(foreach s,macmini macbookpro,$(if $(wildcard $(M4_DIR)/skus/$(s)/build/obj),$(s),)))
endif
ifeq ($(SKU),)
SKU := macmini
endif
endif
include $(M4_DIR)/skus/$(SKU)/make.inc