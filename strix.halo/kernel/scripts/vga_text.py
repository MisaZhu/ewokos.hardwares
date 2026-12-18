#!/usr/bin/env python3
"""Read the guest VGA text console through the QEMU HMP monitor.

The board's basic profile routes login/shell to /dev/vga0, not the serial
port, so a headless boot is verified by decoding the 80x25 text buffer at
physical 0xB8000 instead of waiting for serial output that never comes.

usage: vga_text.py MON.SOCK [--send KEYSTRING]
"""
import re
import socket
import sys
import time


def hmp(sock_path, cmd, timeout=8.0):
    s = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
    s.settimeout(timeout)
    s.connect(sock_path)
    time.sleep(0.2)
    try:
        s.recv(65536)
    except socket.timeout:
        pass
    s.sendall((cmd + "\n").encode())
    time.sleep(0.8)
    out = b""
    try:
        while True:
            chunk = s.recv(65536)
            if not chunk:
                break
            out += chunk
    except socket.timeout:
        pass
    s.close()
    return out.decode(errors="replace")


def vga_text(sock_path):
    raw = hmp(sock_path, "xp /4000bx 0xb8000")
    vals = [int(v, 16) for v in re.findall(r"0x([0-9a-fA-F]{2})\b", raw)]
    if len(vals) < 4000:
        return None
    rows = []
    for r in range(25):
        line = ""
        for c in range(80):
            ch = vals[(r * 80 + c) * 2]
            line += chr(ch) if 32 <= ch < 127 else " "
        rows.append(line.rstrip())
    while rows and not rows[-1]:
        rows.pop()
    return "\n".join(rows)


def main():
    if len(sys.argv) < 2:
        sys.exit(__doc__)
    sock = sys.argv[1]
    if "--send" in sys.argv:
        keys = sys.argv[sys.argv.index("--send") + 1]
        for ch in keys:
            name = {"\n": "ret", "\r": "ret", " ": "spc"}.get(ch, ch)
            hmp(sock, "sendkey %s" % name)
            time.sleep(0.05)
        time.sleep(2)
    text = vga_text(sock)
    if text is None:
        sys.exit("could not read VGA text buffer (guest not in text mode?)")
    print(text)


if __name__ == "__main__":
    main()