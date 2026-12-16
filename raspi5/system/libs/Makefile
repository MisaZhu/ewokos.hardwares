all: basic_libs
	@echo "all done."

DIRS = arch_bcm2712 videocore bsp kuda

# videocore and bsp include headers installed by arch_bcm2712 into the SDK
# include dir; bsp_g2d additionally includes videocore/vc_g2d.h
videocore: arch_bcm2712
bsp: arch_bcm2712 videocore
# kuda's V3D BSP compiles against the g2dclient source headers and the shared
# kuda core; it does not link the videocore backend lib, so it builds alongside
# bsp.  Its on-board test links libg2dclient and is built later (gui_sys).

basic_libs: $(DIRS)

$(DIRS):
	@$(MAKE) -C $@

clean:
	@for dir in $(DIRS); do \
		$(MAKE) -C $$dir clean; \
	done

.PHONY: all basic_libs clean $(DIRS)
