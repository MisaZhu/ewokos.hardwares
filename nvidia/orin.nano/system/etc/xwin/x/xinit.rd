# Orin Nano desktop session (run by xsession misa as the misa user).
# statusbar + launcher; the misawm window manager is started by xserverd
# ("xwm"/"theme" in /etc/x/x.json).  No mp3player/start sound:
# Orin has no audio driver.  CPU-rendered over fbdisplayd (no GPU/g2dd).

@/bin/x/statusbar &
@/bin/x/xlauncher &