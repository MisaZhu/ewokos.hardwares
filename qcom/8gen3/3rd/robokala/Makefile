all: 
	mkdir -p build
	cd drivers/goodixd; $(MAKE)
	cd drivers/powerd; $(MAKE)
	# tw220-only etc overlay (init.rd + cap.json): staged next to the drivers
	# so the whole build/ tree can be scp'd onto the device in one pass.
	mkdir -p build/etc
	cp -Rp etc/. build/etc/

clean:	
	cd drivers/goodixd; $(MAKE) clean
	cd drivers/powerd; $(MAKE) clean
	rm -fr build
