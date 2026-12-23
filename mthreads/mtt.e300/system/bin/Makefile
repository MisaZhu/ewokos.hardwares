include ../make.inc

all: hwprobe gpucube netget
	@echo "bin done."

hwprobe:
	@$(MAKE) -C hwprobe

nettest:
	@$(MAKE) -C nettest

gpucube:
	@$(MAKE) -C gpucube

netget:
	@$(MAKE) -C netget

clean:
	@$(MAKE) -C hwprobe clean
	@$(MAKE) -C gpucube clean
	@$(MAKE) -C netget clean
	$(MAKE) -C nettest clean

.PHONY: all hwprobe nettest gpucube netget clean
