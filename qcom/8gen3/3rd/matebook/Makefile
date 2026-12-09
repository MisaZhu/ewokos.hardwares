all: 
	mkdir -p build
	cd drivers/himaxd; $(MAKE)
	cd drivers/rtc; $(MAKE)
	cd drivers/powerd; $(MAKE)

clean:	
	cd drivers/himaxd; $(MAKE) clean
	cd drivers/rtc; $(MAKE) clean
	cd drivers/powerd; $(MAKE) clean
	rm -fr build
