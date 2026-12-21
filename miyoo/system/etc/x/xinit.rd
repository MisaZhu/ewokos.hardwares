#@export X_AUTO_FULL_SCREEN=yes

#xwm and theme are set by "xwm"/"theme" in /etc/x/x.json, xserverd starts the xwm

@/bin/x/statusbar &
@/bin/x/xlauncher &
#@/apps/xapps/xapps -l --item_size=120 --font_size=16 &

@/bin/mp3player /usr/system/sounds/start.mp3 &
