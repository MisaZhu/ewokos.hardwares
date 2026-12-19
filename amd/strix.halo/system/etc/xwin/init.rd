@export TZ=CST-8
@/bin/ipcserv /drivers/logd  /dev/log

#@/bin/ipcserv /drivers/strix.halo/ttyd /dev/tty0
@/bin/ipcserv /sbin/sessiond
#@/bin/bgrun /bin/session -r -t /dev/tty0

@/bin/ipcserv /drivers/displaymand
# GPU compute owner: 2D scan-out blit + portablegl 3D programs
@/bin/ipcserv /drivers/strix.halo/g2dd /dev/g2d
@/bin/ipcserv /drivers/strix.halo/fbdisplayd /dev/disp0
@/bin/ipcserv /drivers/fontd

@/bin/ipcserv /sbin/splashd -w 320 -h 240 -f 12 -d
@/bin/splash -i /usr/system/images/logos/ewokos.png -m "start..."

@/bin/splash -m "start /dev/timer" -p 30
@/bin/ipcserv /drivers/timerd

@/bin/splash -m "start /dev/null" -p 40
@/bin/ipcserv /drivers/nulld /dev/null
@/bin/ipcserv /drivers/piped  /dev/pipe0
@/bin/ipcserv /drivers/ramfsd /tmp

# DIAG (no serial port on this board): leave /dev/log in logd's ring so the
# full boot/driver log can be snapshotted to the NVMe data disk at the end.
#@/bin/bgrun /bin/cat /dev/log > /tmp/boot.log

# NVMe data disk (Strix Halo has no SATA; this is the only storage path)
# NVMe 根盘由 sdfsd -n 独占 (含 bootfs switchroot), 不再启动数据盘 nvmefsd
# (legacy RAM 根下仍需数据盘时可手工 bgrun nvmefsd /mnt/nvme)。
@/bin/bgrun /drivers/strix.halo/sdhcid /mnt/sd

#@/bin/ipcserv /drivers/strix.halo/ps2keybd /dev/keyb0
#@/bin/ipcserv /drivers/strix.halo/ps2moused /dev/mouse0

@/bin/splash -m "start /dev/hid0" -p 50
@/bin/ipcserv /drivers/strix.halo/usbhostd    /dev/hid0

@/bin/splash -m "start /dev/keyb0" -p 60
@/bin/ipcserv /drivers/strix.halo/hid_keybd   /dev/keyb0  /dev/hid0

@/bin/splash -m "start /dev/mouse0" -p 65
@/bin/ipcserv /drivers/strix.halo/hid_moused  /dev/mouse0 /dev/hid0

# bluetooth: btd idles in its bounded retry loop when no Intel combo card
# (or its firmware) is present, so the lines are safe on every PC
@/bin/splash -m "start /dev/bt0" -p 66
# DISABLED for the board input A/B test: bsp_usb_bt_probe() runs the whole
# MT7925 WMT firmware download inside usbhostd's locked usb_step() scan, and
# bsp_usb_poll()/usb_poll_inputs() sit after that scan in the same locked
# section - a download that stalls on a WMT event deadline leaves HID input
# dead for the whole download. Re-enable once the download is off that path.
#@/bin/ipcserv /drivers/strix.halo/btd         /dev/bt0
#@/bin/ipcserv /drivers/strix.halo/hid_moused  /dev/mouse1 /dev/bt0 bt
#@/bin/ipcserv /drivers/strix.halo/hid_keybd   /dev/keyb1  /dev/bt0 bt

# Intel WLAN (BE202 / AX211 / AX411): to use wifi instead of the wired
# NIC, comment the two wired lines above and uncomment these:
#@/bin/ipcserv /drivers/strix.halo/wland /dev/wl0
#@/bin/ipcserv /drivers/netd /dev/net0 /dev/wl0

@/bin/splash -m "start /dev/eth0" -p 70
@/bin/ipcserv /drivers/strix.halo/net /dev/eth0

@/bin/splash -m "start /dev/net0" -p 72
@/bin/ipcserv /drivers/netd /dev/net0 /dev/eth0

@/bin/splash -m "start /dev/time" -p 74
@/bin/ipcserv /drivers/timed    /dev/time

@/bin/splash -m "start telnetd" -p 76
@/bin/bgrun /sbin/telnetd

@/bin/splash -m "start sshd" -p 78
@/bin/bgrun /sbin/sshd

@/bin/splash -m "load fonts" -p 80
@/bin/load_font

@/bin/splash -m "start x" -p 88
@/bin/ipcserv /drivers/xserverd        /dev/x

@/bin/splash -m "start xmouse" -p 92
@/bin/bgrun /sbin/x/xmouse

@/bin/splash -m "start xim" -p 96
@/bin/bgrun /sbin/x/xim_none

@/bin/splash -m "start session" -p 100
@/bin/bgrun /bin/x/xsession  misa

# DIAG: leave /dev/log in logd's ring so the full boot/network-driver log can
# be snapshotted to the NVMe data disk (Linux /mnt/ewokos) at the end.
@/bin/sleep 60
@/bin/ps > /mnt/nvme/ps.log
@/bin/cat /dev/log > /mnt/nvme/boot.log
