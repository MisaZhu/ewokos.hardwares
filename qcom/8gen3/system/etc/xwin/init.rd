@export TZ=CST-8
@/bin/ipcserv /drivers/logd              /dev/log

# QCOM8GEN3 xwin profile.
#
# gaokun3 / TW220 note: those panels have no wired UART17 debug port, so the
# serial console is disabled and the desktop owns the panel.  The optional
# user-mode GOP console (consoled + /dev/console0) is disabled by default;
# uncomment the consoled block below to get a boot log/shell on screen.
# To get the UART17 /dev/tty0 console back (QCOM8GEN3), uncomment the uartd line
# and the tty0 session below and make sure serial is enabled in the kernel.
@/bin/ipcserv /drivers/piped             /dev/pipe0
@/bin/ipcserv /drivers/nulld             /dev/null
#@/bin/ipcserv /drivers/8gen3/uartd         /dev/tty0
# Start the PCIe host owner from the persistent root before endpoint drivers.
@/bin/ipcserv /drivers/8gen3/pcied         /dev/pcie0
# Minimal power daemon: root-gated PSCI shutdown/reboot on /dev/power0
# ("devcmd /dev/power0 shutdown|reboot").  Battery reads report [0,0,0];
# variant overlays with real battery hardware replace this init.rd and
# run their own daemon (e.g. /drivers/robokala/powerd).
@/bin/ipcserv /drivers/8gen3/powerd        /dev/power0
# gaokun3 (MateBook E Go): battery from the Huawei EC; swap it for the line above.
#@/bin/ipcserv /drivers/matebook/powerd    /dev/power0
# LPASS/ADSP/WSA883x sound card: same interface as the ewokos reference snd
# driver (/dev/sound0, CTRL_PCM_* / 0..100 volume).  adspas authenticates the
# ADSP firmware (PAS id 1); soundd waits for the audio channel and brings up
# the AudioReach playback graph.  adspas MUST run synchronously (no bgrun):
# its PAS_BOOT GLINK handshake races soundd's 1ms feeder door calls when run
# concurrently, wedging the whole box mid-boot (verified on Radxa Q8B).
@/bin/adspas
@/bin/ipcserv /drivers/8gen3/soundd        /dev/sound0
# QCOM8GEN3 full window system on the UEFI GOP framebuffer.

@/bin/bgrun /sbin/sudod

@export ADRENO_ENABLE=1
@/bin/ipcserv /drivers/8gen3/g2dd          /dev/g2d

# PCIe3a/TC9563 Ethernet and DHCP network stack.
#@/bin/ipcserv /drivers/8gen3/net           /dev/eth0
#@/bin/ipcserv /drivers/netd              /dev/net0 /dev/eth0

# Start QCNFA765 before its network stack.  The driver shares the raspi5
# interface: node /dev/wl0, "devcmd /dev/wl0 connect|scan|list|state" and the
# network list in /etc/wlan/network.json.  It scans and joins the highest
# priority configured network on its own; a legacy /etc/wlan.conf is still
# honoured when network.json has no entry.  The netd instance has no static
# address arguments, so it starts its DHCP client automatically on /dev/wl0.
@/bin/ipcserv /drivers/8gen3/wlan          /dev/wl0 --start
@/bin/ipcserv /drivers/netd              /dev/net0 /dev/wl0
@/bin/ipcserv /drivers/timed
# gaokun3 (MateBook E Go): /dev/time from the PMK8350 RTC instead of timed
# (both publish /dev/time, never both; no NTP then).
#@/bin/ipcserv /drivers/matebook/rtc       /dev/time
@/bin/bgrun /sbin/sshd
#@/bin/ipcserv /drivers/8gen3/fand          /dev/fan

# init starts usbhostd in the boot RAMFS so it can probe a USB rootfs before
# switching to this persistent root.  Do not start a second xHCI owner here.
@/bin/ipcserv /drivers/8gen3/hid_keybd     /dev/keyb0  /dev/usb0
@/bin/ipcserv /drivers/8gen3/hid_moused    /dev/mouse0 /dev/usb0
@/bin/ipcserv /drivers/8gen3/hid_touchpadd /dev/touchpad0 /dev/usb0
# USB touch consumer: usbhostd dispatches every touch source (MT digitizer,
# legacy panel, absolute mouse) to the HID touch queue on /dev/usb0; without
# this daemon /dev/touch0 never exists and xtouch below waits forever.
@/bin/ipcserv /drivers/8gen3/hid_touchd    /dev/touch0 /dev/usb0

# btd may be launched concurrently by ipcserv, but the QCOM8GEN3 transport gates
# UART Bluetooth setup until wlan has completed WCN startup and published MAC.
# The device surface and the subscribers are the raspi5 ones: btd owns
# /dev/bt0, xbt and devcmd use it, and the shared hid_* daemons register as
# "bt" subscribers. Their nodes exist before a device is paired, so the X
# input processes below can open them at boot.
@/bin/ipcserv /drivers/8gen3/btd           /dev/bt0
@/bin/ipcserv /drivers/8gen3/hid_moused    /dev/mouse1 /dev/bt0 bt
@/bin/ipcserv /drivers/8gen3/hid_keybd     /dev/keyb1  /dev/bt0 bt
@/bin/ipcserv /drivers/8gen3/hid_joystickd /dev/js1    /dev/bt0 bt

@/bin/ipcserv /sbin/sessiond
#@/bin/bgrun /bin/session -r -t /dev/tty0

@/bin/ipcserv /drivers/displaymand
@/bin/ipcserv /drivers/8gen3/fbdisplayd    /dev/disp0
@/bin/ipcserv /drivers/fontd
# Preload the installed fonts (fonts.json, incl. the 10MB CJK face) HERE,
# synchronously, before xserverd and any X client exist. fontd is single-task:
# a whole-file font load monopolizes it, and if that overlaps X startup the
# xserverd -> xwm -> fontd render chain queues behind the load and wedges on
# the init logo. Loading in this quiet window is the same condition that makes
# a manual load_font from xterm safe. Do NOT move this into x/xinit.rd.
@/bin/load_font
# User-mode GOP console disabled: the desktop owns the panel.
# Uncomment these three lines (boards without a wired debug UART) to show the
# boot log and a shell on screen through /dev/console0.
#@/bin/ipcserv /drivers/consoled
#@set_stdio /dev/console0
#@/bin/bgrun /bin/session -r -t /dev/console0

@/bin/ipcserv /drivers/xserverd          /dev/x
@/bin/bgrun /sbin/x/xtouch  /dev/touch0
# gaokun (gaokun3) only: himaxd reports the same /dev/touch0 records, but the
# panel orientation lives in /etc/x/xtouch-himax.json.
#@/bin/bgrun /sbin/x/xtouch -c /etc/x/xtouch-himax.json /dev/touch0
@/bin/bgrun /sbin/x/xtouch -m
@/bin/bgrun /sbin/x/xmouse /dev/mouse0
@/bin/bgrun /sbin/x/xmouse /dev/mouse1
@/bin/bgrun /sbin/x/xim_none /dev/keyb0
@/bin/bgrun /sbin/x/xim_none /dev/keyb1
@/bin/bgrun /sbin/x/xim_vkey &
@/bin/bgrun /bin/x/xsession misa
