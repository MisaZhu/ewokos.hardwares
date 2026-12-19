#!/usr/bin/env python3
"""Drive the guest serial console over the QEMU chardev socket.

usage: console.py SOCK [--wait REGEX] [--send TEXT] [--timeout SEC]

With no --send it just drains and prints pending output.  Each --send is
followed by a read window so the command's echo and result are captured.
"""
import re
import socket
import sys
import time


def drain(s, window=1.0):
    s.settimeout(window)
    out = b""
    try:
        while True:
            chunk = s.recv(65536)
            if not chunk:
                break
            out += chunk
    except socket.timeout:
        pass
    return out.decode(errors="replace")


def main():
    if len(sys.argv) < 2:
        sys.exit(__doc__)
    path = sys.argv[1]
    args = sys.argv[2:]
    timeout = 20.0
    if "--timeout" in args:
        i = args.index("--timeout")
        timeout = float(args[i + 1])
        del args[i:i + 2]

    s = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
    s.connect(path)

    if "--wait" in args:
        i = args.index("--wait")
        pattern = args[i + 1]
        del args[i:i + 2]
        deadline = time.time() + timeout
        buf = ""
        while time.time() < deadline:
            buf += drain(s, 1.0)
            if re.search(pattern, buf):
                sys.stdout.write(buf)
                break
        else:
            sys.stdout.write(buf)
            sys.exit("timeout waiting for %r" % pattern)

    while "--send" in args:
        i = args.index("--send")
        text = args[i + 1]
        del args[i:i + 2]
        for esc, ch in (("\\r", "\r"), ("\\n", "\n"), ("\\t", "\t")):
            text = text.replace(esc, ch)
        s.sendall(text.encode())
        time.sleep(0.4)
        sys.stdout.write(drain(s, 1.5))

    if not any(a in args for a in ("--wait", "--send")):
        sys.stdout.write(drain(s, 1.5))
    s.close()


if __name__ == "__main__":
    main()