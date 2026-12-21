include ../make.inc

all: hwprobe
	@echo "bin done."

hwprobe:
	@$(MAKE) -C hwprobe

nettest:
	@$(MAKE) -C nettest

clean:
	@$(MAKE) -C hwprobe clean
	$(MAKE) -C nettest clean

.PHONY: all hwprobe nettest clean
