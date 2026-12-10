# fbdisplayd/keybd/moused are the ramfb + virtio-input GUI stack; they link
# gui libs, and the system Makefile runs this phase after gui
DIRS = virt_uartd fbdisplayd keybd moused

all: $(DIRS)

$(DIRS):
	@$(MAKE) -C $@

clean:
	@for dir in $(DIRS); do \
		$(MAKE) -C $$dir clean; \
	done

.PHONY: all clean $(DIRS)
