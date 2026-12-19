all: basic_libs
	@echo "all done."

basic_libs: bsp kuda

bsp:
	@$(MAKE) -C bsp

kuda:
	@$(MAKE) -C kuda

clean:
	@$(MAKE) -C bsp clean
	@$(MAKE) -C kuda clean

.PHONY: all basic_libs clean bsp kuda
