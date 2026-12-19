BASIC_DIRS = powerd tempd cs35info gpiod nvmefsd atafsd vgacond sdhcid gpuinfo npuinfo audioinfo soundd tempinfo ethinfo rtcinfo rtsxinfo btinfo ecinfo acpinfo dmicd kmsg pciinfo acpiinfo pmcinfo iommuinfo usb4info ccpinfo mt7925info
ifeq ($(PROFILE),qemu)
BASIC_DIRS += ttyd
endif
basic: $(BASIC_DIRS)

GUI_DIRS = fbdisplayd ps2keybd ps2moused
gui: $(GUI_DIRS)

NET_DIRS = net wlan
network: $(NET_DIRS)

CLEAN_DIRS = $(sort msixtest ttyd $(BASIC_DIRS) $(GUI_DIRS) $(NET_DIRS))
$(CLEAN_DIRS):
	@$(MAKE) -C $@
clean:
	@for dir in $(CLEAN_DIRS); do \
		$(MAKE) -C $$dir clean; \
	done

.PHONY: basic gui network clean $(CLEAN_DIRS)
