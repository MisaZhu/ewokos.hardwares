all: ga10b bsp kuda
	@echo "all done."

# ga10b builds before bsp: bsp_g3d forwards into the GA10B driver library
# and includes its installed <ga10b/*.h> headers.
ga10b:
	@$(MAKE) -C ga10b

bsp: ga10b
	@$(MAKE) -C bsp

# kuda BSP (libkudabsp.a) links against the ga10b device surface and the
# projects kuda core; it also stages libkuda.a for the llm apps.
kuda: ga10b
	@$(MAKE) -C kuda

clean:
	@$(MAKE) -C bsp clean
	@$(MAKE) -C ga10b clean
	@$(MAKE) -C kuda clean

.PHONY: all bsp ga10b kuda clean
