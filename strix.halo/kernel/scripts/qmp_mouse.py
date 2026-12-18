#!/usr/bin/env python3
"""qmp_mouse.py — move the pointer and click via QMP input-send-event.

usage: qmp_mouse.py QMP.SOCK X Y [click|move]

Coordinates are absolute guest pixels.  A click is press+hold+release so the
xHCI interrupt polling and hid_moused snapshot window see a real button edge.
"""
import json
import socket
import sys
import time


def main():
    sock_path, x, y = sys.argv[1], int(sys.argv[2]), int(sys.argv[3])
    action = sys.argv[4] if len(sys.argv) > 4 else "click"

    s = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
    s.connect(sock_path)
    f = s.makefile("rw")
    f.readline()
    f.write(json.dumps({"execute": "qmp_capabilities"}) + "\n")
    f.flush()
    f.readline()

    def send(events):
        f.write(json.dumps({"execute": "input-send-event",
                            "arguments": {"events": events}}) + "\n")
        f.flush()
        f.readline()

    send([{"type": "abs", "data": {"axis": "x", "value": x}},
          {"type": "abs", "data": {"axis": "y", "value": y}}])
    time.sleep(0.2)
    if action == "click":
        send([{"type": "btn", "data": {"down": True, "button": "left"}}])
        time.sleep(0.25)
        send([{"type": "btn", "data": {"down": False, "button": "left"}}])
    s.close()


if __name__ == "__main__":
    main()