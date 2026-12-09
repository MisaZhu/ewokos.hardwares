@/bin/ipcserv /drivers/8gen3/uartd         /dev/tty0
# The persistent root owns PCIe power, resources and the device snapshot.
@/bin/ipcserv /drivers/8gen3/pcied         /dev/pcie0
# Minimal power daemon: root-gated PSCI shutdown/reboot on /dev/power0.
@/bin/ipcserv /drivers/8gen3/powerd        /dev/power0
# gaokun3 (MateBook E Go): battery from the Huawei EC; swap it for the line above.
#@/bin/ipcserv /drivers/matebook/powerd    /dev/power0
# adspas must finish PAS_BOOT before soundd's feeder starts (concurrent
# GLINK handshake + 1ms door polling wedges the box; see xwin/init.rd).
@/bin/adspas
@/bin/ipcserv /drivers/8gen3/soundd        /dev/sound0
#@/bin/ipcserv /drivers/8gen3/fand          /dev/fan
@/bin/ipcserv /drivers/timerd
# gaokun3 (MateBook E Go): /dev/time from the PMK8350 RTC, no network needed;
# this profile starts no /dev/time daemon, so add the line.
#@/bin/ipcserv /drivers/matebook/rtc       /dev/time
@/bin/ipcserv /drivers/piped           /dev/pipe0
@/bin/ipcserv /drivers/ramfsd          /tmp
@/bin/ipcserv /drivers/nulld           /dev/null
@/bin/ipcserv /sbin/sessiond
@/bin/bgrun /bin/session -r -t /dev/tty0
