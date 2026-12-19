# Strix Halo bootstrap initramfs profile.
#
# /sbin/init runs this while the boot initramfs (sdfsd -b /) is mounted as /,
# then selects the persistent NVMe rootfs (sdfsd -n /) and switchroots to it.
# Start no daemons here: the persistent /etc/init.rd on the NVMe root starts
# the full stack (logd/timerd/network/GUI) after switchroot.  Strix Halo has
# no serial console, so a blocking bootstrap daemon would only stall rootfs
# selection without giving a rescue shell.
