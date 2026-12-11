# Machine-local user binaries for K3.  Each subdir links against the SDK
# libs staged by the basic phase.
all: nvmetest
	@echo "bin done."

nvmetest:
	@$(MAKE) -C nvmetest

clean:
	@$(MAKE) -C nvmetest clean

.PHONY: all clean nvmetest