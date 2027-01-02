#ifndef DSI_PANEL_H
#define DSI_PANEL_H

/* TW220 AMOLED panel power control over the DSI controller's command DMA
 * engine (see dsi_panel.c).  Registered as fbdisplayd's dev.cmd handler on
 * TW220 (gaokun3 selects gaokun_backlight_dev_cmd instead);
 * "sleep"/"wake" send the DCS sleep-in/sleep-out sequence to both pipes of
 * the bonded panel, "brightness [0-255]" sets (or queries, without an
 * argument) the 11-bit DCS WRDISBV emission level, "panel" reports state,
 * "probe" runs the read-only register-layout gate and reports what it saw,
 * "nop" sends a DCS NOP to both pipes to exercise the command-DMA path
 * without touching panel state, and "help" lists the verbs.  Returns
 * malloc'ed text (freed by libfbdisplayd), NULL when the command is
 * unknown. */
extern char* dsi_panel_dev_cmd(int from_pid, int argc, char** argv);

#endif
