# fbdisplayd is this machine's own; the other drivers are orin.nano's.
NANO_DRIVERS = ../../../orin.nano/system/drivers

BASIC_DIRS = uartd net pcied i2cd orinmon gpiod sdprobe bpmpdiag fand vicprobe dceprobe gpud ga10bd
GUI_DIRS = fbdisplayd

basic: $(BASIC_DIRS)

gui: $(GUI_DIRS)

$(BASIC_DIRS):
	@$(MAKE) -C $(NANO_DRIVERS)/$@

$(GUI_DIRS):
	@$(MAKE) -C $@

clean:
	@for dir in $(BASIC_DIRS); do \
		$(MAKE) -C $(NANO_DRIVERS)/$$dir clean; \
	done
	@for dir in $(GUI_DIRS); do \
		$(MAKE) -C $$dir clean; \
	done

.PHONY: basic gui clean $(BASIC_DIRS) $(GUI_DIRS)
