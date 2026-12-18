#!/usr/bin/env python3
"""Linux eventfd-triggered guest MSI-X regression on a copied image, never a physical disk."""
import argparse
import array
import ast
import errno
import os
from pathlib import Path
import re
import select
import shutil
import socket
import stat
import struct
import subprocess
import sys
import tempfile
import time

ansi = re.compile(r"\x1b\[[0-?]*[ -/]*[@-~]")
prompt = r"\[/dev/tty0:root\]:[^\n]*# "
fatal = re.compile(r"read_fs failed|initial IO failed|out of memory|trapped addr|sem timeout|kernel panic|invalid exception|nvme: .*timeout|sd: nvme .*?(?:timeout|failed|unsupported|cap=0|cfs)|sd: no boot disk|sd: no nvme bar|\bMSIX_FAIL[^\n]*\n|\bterminated\b|\bkilled\b|segmentation fault|open failed|write failed|not found|inexecutable|MSI-X: .*?(?:denied|quarantined)", re.I)
console = None
process = None
pending = ""
raw = ""

# These two functions are unchanged (AST-identical) from test_qemu_nvme.py.
# In particular, complete prompts and exact command-echo removal are mandatory.
def wait(pattern, phase, timeout=90):
    global pending, raw
    end = time.monotonic() + timeout
    report = time.monotonic() + 5
    while time.monotonic() < end:
        pending = ansi.sub("", pending.replace("\r", ""))
        error = fatal.search(pending)
        if error:
            raise RuntimeError(f"{phase}: terminal failure {error.group(0)}\n{pending[-2000:]}")
        match = re.search(pattern, pending, re.M)
        if match:
            result = pending[:match.end()]
            pending = pending[match.end():]
            return result
        if process.poll() is not None:
            raise RuntimeError(f"QEMU exited during {phase}\n{pending[-2000:]}")
        readable, _, _ = select.select([console], [], [], 0.5)
        if readable:
            data = console.recv(65536)
            if not data:
                raise RuntimeError(f"serial closed during {phase}")
            text = data.decode(errors="replace")
            raw += text
            pending += text
        if time.monotonic() >= report:
            print(f"Waiting for {phase}; last output: {pending[-300:]!r}", flush=True)
            report = time.monotonic() + 5
    raise TimeoutError(f"{phase} timed out\n{pending[-4000:]}")


def run(cmd, expected=None):
    global pending
    pending = ""
    console.sendall((cmd + "\r").encode())
    reply = wait(prompt, cmd, 45)
    body = re.sub(prompt, "", reply)
    body = "\n".join(line for line in body.split("\n") if line.strip() != cmd)
    if expected is not None and expected not in body:
        raise RuntimeError(f"Command completed without expected output {expected!r}: {cmd}\n{body}")
    if expected is None and re.search(r"open failed|write failed|not found|inexecutable", body, re.I):
        raise RuntimeError(f"Command failed: {cmd}\n{body}")
    return body


def require_eventfd():
    if not sys.platform.startswith("linux") or not hasattr(os, "eventfd"):
        raise RuntimeError("Linux Python with os.eventfd is required; pipes are not valid ivshmem eventfds")


def send_record(connection, value, fd=None):
    """QEMU protocol: one signed little-endian int64, optionally one SCM_RIGHTS fd."""
    message = struct.pack("<q", value)
    if fd is None:
        connection.sendall(message)
        return
    rights = [(socket.SOL_SOCKET, socket.SCM_RIGHTS, array.array("i", [fd]))]
    sent = connection.sendmsg([message], rights)
    if sent <= 0:
        raise RuntimeError("ivshmem sendmsg made no progress")
    # Ancillary data must only be sent once, even on a short stream write.
    if sent < len(message):
        connection.sendall(message[sent:])


def send_setup(connection, shm_fd, eventfds):
    if len(eventfds) != 2:
        raise ValueError("ivshmem fixture requires exactly two vectors")
    # ivshmem_recv_setup: version -> our peer ID -> shared RAM (-1).
    # process_msg_connect counts subsequent peer-0 messages as vectors 0, 1.
    send_record(connection, 0)
    send_record(connection, 0)
    send_record(connection, -1, shm_fd)
    for fd in eventfds:
        send_record(connection, 0, fd)


class DoorbellServer:
    def __init__(self, out):
        require_eventfd()
        self.listener = None
        self.peer = None
        self.shm = None
        self.eventfds = []
        self.path = out / "ivshmem.sock"
        try:
            self.shm = tempfile.TemporaryFile(dir=out)
            self.shm.truncate(1024 * 1024)
            for _ in range(2):
                self.eventfds.append(os.eventfd(0, os.EFD_CLOEXEC | os.EFD_NONBLOCK))
            self.listener = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
            self.listener.bind(str(self.path))
            self.listener.listen(1)  # Must exist before our QEMU Popen.
        except BaseException:
            self.close()
            raise

    def accept(self, child):
        end = time.monotonic() + 10
        while True:
            if child.poll() is not None:
                raise RuntimeError("our QEMU exited before ivshmem connected; inspect qemu.log")
            remaining = end - time.monotonic()
            if remaining <= 0:
                raise TimeoutError("ivshmem connection timed out after 10 seconds")
            ready, _, _ = select.select([self.listener], [], [], min(remaining, 0.25))
            if ready:
                self.peer, _ = self.listener.accept()
                self.peer.settimeout(10)
                return

    def setup(self):
        send_setup(self.peer, self.shm.fileno(), self.eventfds)

    def ring_pair(self):
        # Consecutive writes without sleeps: vector 1 can become pending while
        # vector 0's first guest handler holds for 20 ms. Never read/drain here.
        for fd in self.eventfds:
            if os.write(fd, struct.pack("=Q", 1)) != 8:
                raise RuntimeError("short real eventfd write")

    def close(self):
        for connection in (self.peer, self.listener):
            if connection is not None:
                connection.close()
        self.peer = self.listener = None
        for fd in self.eventfds:
            os.close(fd)
        self.eventfds = []
        if self.shm is not None:
            self.shm.close()
            self.shm = None
        # Keep artifacts; no recursive deletion or cleanup of other sockets.


class RecordingConsole:
    def __init__(self, connection, logfile):
        self.connection, self.logfile = connection, logfile

    def fileno(self):
        return self.connection.fileno()

    def recv(self, size):
        data = self.connection.recv(size)
        self.logfile.write(data)
        self.logfile.flush()
        return data

    def sendall(self, data):
        self.connection.sendall(data)

    def close(self):
        self.connection.close()


def connect_serial(path, child):
    # QEMU is blocked on the ivshmem handshake, so connect serial before sending
    # the handshake and do not lose the early SMP/boot messages (wait=off).
    end = time.monotonic() + 10
    connection = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
    try:
        while True:
            if child.poll() is not None:
                raise RuntimeError("our QEMU exited before serial connect; inspect qemu.log")
            try:
                connection.connect(str(path))
                return connection
            except OSError as error:
                if error.errno not in (errno.ENOENT, errno.ECONNREFUSED):
                    raise
            remaining = end - time.monotonic()
            if remaining <= 0:
                raise TimeoutError("QEMU serial socket not ready")
            # Only socket creation is polled. IRQ rounds below wait for actual
            # serial events, never timer sleeps or speculative ring retries.
            select.select([], [], [], min(remaining, 0.05))
    except BaseException:
        connection.close()
        raise


class DriverEvidence:
    ready_pattern = re.compile(r"MSIX_READY vector0=(\d+) vector1=(\d+)")
    callback_pattern = re.compile(r"MSIX_CALLBACK index=(\d+) vector=(\d+) count=(\d+)")
    pass_pattern = re.compile(r"MSIX_PASS counts=(\d+)/(\d+) hardware=(\d+)/(\d+)")

    def __init__(self):
        self.vectors = None
        self.counts = [0, 0]
        self.rings = 0
        self.result = None
        self.shell = False

    def feed(self, text, command):
        error = fatal.search(text)
        if error:
            raise RuntimeError(f"driver terminal failure: {error.group(0)}")
        # Same echo/prompt semantics as run(), but the foreground driver stays
        # active between host rings. Never match success inside an echoed line.
        body = re.sub(prompt, "", text)
        body = "\n".join(line for line in body.split("\n") if line.strip() != command)
        for line in body.splitlines():
            if not line.startswith("MSIX_"):
                continue
            ready = self.ready_pattern.fullmatch(line)
            callback = self.callback_pattern.fullmatch(line)
            passed = self.pass_pattern.fullmatch(line)
            if ready:
                if self.vectors is not None or self.result is not None:
                    raise RuntimeError("duplicate/out-of-order MSIX_READY")
                self.vectors = tuple(map(int, ready.groups()))
                if len(set(self.vectors)) != 2 or any(v < 0x40 or v > 0x7f for v in self.vectors):
                    raise RuntimeError("MSIX_READY vectors are not two distinct lease vectors")
            elif callback:
                index, vector, count = map(int, callback.groups())
                if (self.vectors is None or self.result is not None or index not in (0, 1)
                        or vector != self.vectors[index] or count != self.counts[index] + 1
                        or count > self.rings):
                    raise RuntimeError(f"invalid/unsolicited callback identity/count: {line}")
                self.counts[index] = count
            elif passed:
                if self.result is not None or self.vectors is None:
                    raise RuntimeError("duplicate/out-of-order MSIX_PASS")
                c0, c1, h0, h1 = map(int, passed.groups())
                if min(c0, c1) < 2 or [c0, c1] != self.counts or h0 < c0 or h1 < c1:
                    raise RuntimeError(f"MSIX_PASS lacks real callback/physical IRQ counts: {line}")
                self.result = (c0, c1, h0, h1)
            else:
                raise RuntimeError(f"malformed/unknown driver marker: {line}")
        if re.search(prompt, text):
            self.shell = True
            if self.result is None:
                raise RuntimeError("driver returned to a complete shell prompt without MSIX_PASS")

    def validate(self):
        if self.vectors is None or self.result is None or not self.shell or self.rings < 2:
            raise RuntimeError("missing READY, two real eventfd rounds, valid PASS, or complete shell prompt")
        return self.result


def exercise_driver(server):
    global pending
    command = "/drivers/strix.halo/msixtest"
    event = r"^MSIX_[^\n]*\n|" + prompt
    evidence = DriverEvidence()
    pending = ""
    console.sendall((command + "\r").encode())
    evidence.feed(wait(event, "MSIX_READY", 15), command)
    if evidence.vectors is None or evidence.counts != [0, 0] or evidence.result is not None:
        raise RuntimeError("first driver event must be MSIX_READY, before host writes")
    end = time.monotonic() + 12  # Never wait 90 seconds for a success marker.
    for _ in range(8):
        if time.monotonic() >= end:
            raise TimeoutError("real MSI-X callback deadline exceeded")
        before = evidence.counts.copy()
        evidence.rings += 1
        server.ring_pair()
        round_end = min(end, time.monotonic() + 3)
        # A still-pending vector may coalesce eventfd writes. Require real new
        # callback progress before another pair, but do not assume one callback
        # per write. Final PASS must nevertheless prove >=2 on BOTH vectors.
        while evidence.counts == before:
            remaining = round_end - time.monotonic()
            if remaining <= 0:
                raise TimeoutError("no new physical-vector callbacks after an eventfd pair")
            evidence.feed(wait(event, "new physical-vector callback progress", remaining), command)
            if evidence.shell:
                return evidence.validate()
        if min(evidence.counts) >= 2:
            break
    if min(evidence.counts) < 2:
        raise RuntimeError("eight eventfd rounds did not produce two callbacks per vector")
    # No further writes after sufficient callbacks: observe STATUS, checked
    # release, PASS and the complete foreground-command prompt.
    while not evidence.shell:
        remaining = end - time.monotonic()
        if remaining <= 0:
            raise TimeoutError("MSIX_PASS/full shell prompt missing after callbacks")
        evidence.feed(wait(event, "checked driver teardown and shell prompt", remaining), command)
    return evidence.validate()


def extract_rootfs(disk, out):
    # MBR partition copy used by test_qemu_nvme.py, with explicit bounds checks.
    with disk.open("rb") as source:
        mbr = source.read(512)
        if len(mbr) != 512 or mbr[510:512] != b"\x55\xaa":
            raise RuntimeError("copied disk has no valid MBR for rootfs readback")
        partitions = [mbr[446 + i * 16:462 + i * 16] for i in range(4)]
        linux = [p for p in partitions if p[4] == 0x83]
        if len(linux) != 1:
            raise RuntimeError("rootfs readback needs exactly one MBR Linux partition")
        start, sectors = struct.unpack_from("<II", linux[0], 8)
        if not start or not sectors or (start + sectors) * 512 > disk.stat().st_size:
            raise RuntimeError("rootfs partition outside copied disk")
        source.seek(start * 512)
        remaining = sectors * 512
        with (out / "rootfs.img").open("xb") as target:
            while remaining:
                block = source.read(min(1024 * 1024, remaining))
                if not block:
                    raise RuntimeError("truncated guest disk")
                target.write(block)
                remaining -= len(block)


def build_command(args, out, disk, server):
    executable = shutil.which("qemu-system-x86_64")
    if executable is None:
        raise RuntimeError("qemu-system-x86_64 is not in PATH")
    command = [executable, "-accel", args.accel, "-M", "q35", "-cpu",
               "EPYC-Genoa" if args.accel == "tcg" else "host",
               "-m", "2048", "-smp", str(args.smp), "-display", "none",
               "-no-reboot", "-no-shutdown",
               "-chardev", f"socket,id=ser0,path={out / 'serial.sock'},server=on,wait=off,logfile={out / 'serial.log'}",
               "-serial", "chardev:ser0", "-monitor", "none", "-net", "none",
               "-drive", f"if=none,id=nvdrv,format=raw,file={disk}",
               "-device", "nvme,id=nv0,serial=ewok-msix-root,addr=2.0",
               "-device", "nvme-ns,bus=nv0,drive=nvdrv,bootindex=1",
               "-device", "amd-iommu",
               "-chardev", f"socket,id=ivchr,path={server.path},server=off",
               "-device", "ivshmem-doorbell,id=iv0,vectors=2,chardev=ivchr"]
    if args.ovmf:
        firmware = args.ovmf.resolve()
        if not stat.S_ISREG(firmware.stat().st_mode):
            raise RuntimeError("OVMF must be a regular firmware file")
        command += ["-drive", f"if=pflash,format=raw,readonly=on,file={firmware}"]
    if args.trace:
        help_result = subprocess.run([executable, "-trace", "help"], capture_output=True,
                                     text=True, timeout=10, check=True)
        events = {line.split()[0] for line in (help_result.stdout + help_result.stderr).splitlines() if line.split()}
        if "msix_notify" not in events:
            raise RuntimeError("requested trace event msix_notify is absent from QEMU -trace help")
        command += ["-trace", "enable=msix_notify", "-D", str(out / "msix.trace")]
    return command


def test_markers():
    command = "/drivers/strix.halo/msixtest"
    shell = "[/dev/tty0:root]:/home/root# "
    ready = "MSIX_READY vector0=64 vector1=65\n"
    callbacks = ("MSIX_CALLBACK index=0 vector=64 count=1\n"
                 "MSIX_CALLBACK index=1 vector=65 count=1\n"
                 "MSIX_CALLBACK index=0 vector=64 count=2\n"
                 "MSIX_CALLBACK index=1 vector=65 count=2\n")
    passed = "MSIX_PASS counts=2/2 hardware=2/3\n"
    def evidence():
        item = DriverEvidence()
        item.feed(command + "\n" + ready, command)
        item.rings = 2
        return item
    good = evidence()
    good.feed(callbacks + passed + shell, command)
    assert good.validate() == (2, 2, 2, 3)
    cases = ["MSIX_FAIL ARM\n" + passed, "terminated\n" + passed,
             "MSIX_CALLBACK index=1 vector=64 count=1\n",
             "MSIX_CALLBACK index=2 vector=65 count=1\n",
             "MSIX_CALLBACK index=0 vector=64 count=2\n",
             callbacks + "MSIX_PASS counts=2/2 hardware=1/2\n",
             callbacks + "MSIX_PASS counts=3/2 hardware=3/2\n",
             "MSIX_PASS counts=0/0 hardware=0/0\n", shell,
             "MSIX_READY vector0=64 vector1=65\n", "MSIX_PASS counts=2/2 hardware=x/2\n"]
    for text in cases:
        try:
            evidence().feed(text, command)
        except RuntimeError:
            continue
        raise AssertionError(f"accepted invalid driver evidence: {text!r}")
    incomplete = evidence()
    incomplete.feed(callbacks + passed, command)
    try:
        incomplete.validate()
    except RuntimeError:
        pass
    else:
        raise AssertionError("accepted missing full prompt")
    unsolicited = evidence()
    unsolicited.rings = 0
    try:
        unsolicited.feed("MSIX_CALLBACK index=0 vector=64 count=1\n", command)
    except RuntimeError:
        pass
    else:
        raise AssertionError("accepted callback before host eventfd write")


def test_protocol():
    require_eventfd()
    eventfds, received_fds = [], []
    sender, receiver = socket.socketpair()
    with sender, receiver, tempfile.TemporaryFile() as shm:
        sender.settimeout(2)
        receiver.settimeout(2)
        shm.truncate(1024 * 1024)
        try:
            for _ in range(2):
                eventfds.append(os.eventfd(0, os.EFD_CLOEXEC | os.EFD_NONBLOCK))
            send_setup(sender, shm.fileno(), eventfds)
            values, descriptors = [], []
            for _ in range(5):
                data, ancillary, flags, _ = receiver.recvmsg(8, socket.CMSG_SPACE(array.array("i").itemsize))
                if flags & (socket.MSG_CTRUNC | socket.MSG_TRUNC):
                    raise AssertionError("truncated protocol message")
                while len(data) < 8:
                    block = receiver.recv(8 - len(data))
                    if not block:
                        raise AssertionError("short protocol message")
                    data += block
                values.append(struct.unpack("<q", data)[0])
                fds = []
                for level, kind, payload in ancillary:
                    assert (level, kind) == (socket.SOL_SOCKET, socket.SCM_RIGHTS)
                    rights = array.array("i")
                    rights.frombytes(payload)
                    fds.extend(rights)
                    received_fds.extend(rights)
                descriptors.append(fds)
            assert values == [0, 0, -1, 0, 0]
            assert [len(fds) for fds in descriptors] == [0, 0, 1, 1, 1]
            assert os.fstat(descriptors[2][0]).st_size == 1024 * 1024
            for index in (0, 1):
                os.write(eventfds[index], struct.pack("=Q", index + 1))
                assert struct.unpack("=Q", os.read(descriptors[index + 3][0], 8))[0] == index + 1
        finally:
            for fd in received_fds + eventfds:
                os.close(fd)


def self_test():
    tree = ast.parse(Path(__file__).read_text())
    reference = Path(__file__).with_name("test_qemu_nvme.py")
    if reference.is_file():
        original = ast.parse(reference.read_text())
        for name in ("wait", "run"):
            current = next(node for node in ast.walk(tree) if isinstance(node, ast.FunctionDef) and node.name == name)
            prior = next(node for node in ast.walk(original) if isinstance(node, ast.FunctionDef) and node.name == name)
            assert ast.dump(current, include_attributes=False) == ast.dump(prior, include_attributes=False), name
    test_markers()
    if sys.platform.startswith("linux") and hasattr(os, "eventfd"):
        test_protocol()
        print("SELF_TEST: AST/marker/count and real eventfd SCM_RIGHTS protocol checks passed; no guest IRQ test")
    else:
        print("SELF_TEST: AST/marker/count checks passed; Linux eventfd SCM_RIGHTS NOT RUN; no guest IRQ test")


def main():
    global console, process, pending, raw
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--disk", type=Path, help="required regular image file, copied before QEMU writes")
    parser.add_argument("--out", "--outnewdir", dest="out", type=Path, help="new artifact directory; must not already exist")
    parser.add_argument("--smp", type=int, default=32)
    parser.add_argument("--ovmf", type=Path)
    parser.add_argument("--accel", choices=("tcg", "kvm"), default="tcg")
    parser.add_argument("--trace", action="store_true", help="enable msix_notify only if QEMU advertises it")
    parser.add_argument("--self-test", action="store_true", help="parser/protocol unit checks only; does not launch QEMU")
    args = parser.parse_args()
    if args.self_test:
        self_test()
        return
    if args.disk is None:
        parser.error("--disk is required unless --self-test is used")
    if not 1 <= args.smp <= 32:
        parser.error("--smp must be between 1 and 32")
    require_eventfd()
    source = args.disk.resolve()
    if not stat.S_ISREG(source.stat().st_mode):
        raise RuntimeError("--disk must be a regular image; real disks/block devices are forbidden")
    if args.out:
        args.out.mkdir(exist_ok=False)
        out = args.out.resolve()
    else:
        out = Path(tempfile.mkdtemp(prefix="strix-qemu-msix-")).resolve()
    # Short Unix socket paths and unambiguous QEMU comma-separated options.
    if len(os.fsencode(str(out / "ivshmem.sock"))) >= 104 or "," in str(out):
        raise RuntimeError("artifact path too long for Unix sockets or contains a QEMU option comma")
    disk = out / "disk.img"
    pending = raw = ""
    console = process = None
    server = None
    result = None
    print(f"Artifacts: {out}", flush=True)
    try:
        shutil.copyfile(source, disk)
        server = DoorbellServer(out)
        command = build_command(args, out, disk, server)
        (out / "qemu.argv").write_text("\n".join(command) + "\n")
        with (out / "qemu.log").open("wb") as log, (out / "serial.raw").open("wb") as serial_raw:
            try:
                process = subprocess.Popen(command, stdout=log, stderr=log)
                server.accept(process)
                console = RecordingConsole(connect_serial(out / "serial.sock", process), serial_raw)
                server.setup()
                state = wait(r"login:|" + prompt, "NVMe boot with ivshmem", 90)
                if "login:" in state:
                    console.sendall(b"root\r")
                    state = wait(r"password:|" + prompt, "login", 20)
                    if "password:" in state:
                        console.sendall(b"root\r")
                        wait(prompt, "authenticated shell", 20)
                boot = ansi.sub("", raw.replace("\r", ""))
                cores = re.search(r"^\s*cores\s+(\d+)\s*$", boot, re.M)
                if not cores or int(cores.group(1)) != args.smp:
                    raise RuntimeError(f"guest did not report all {args.smp} logical cores")
                missing = [core for core in range(1, args.smp) if f"[s{core}]" not in boot]
                if missing:
                    raise RuntimeError(f"guest scheduler startup missing cores: {missing}")
                if re.search(r"sd: .*nvme", boot, re.I) is None:
                    raise RuntimeError("guest boot log does not establish the virtual NVMe root path")
                run("echo AIMAX_MSIX_BOOT_7e8ae434", "AIMAX_MSIX_BOOT_7e8ae434")
                result = exercise_driver(server)
                filename = "/mnt/nvme/home/root/aimax-msix.txt" if "sd: ramdisk " in boot else "/home/root/aimax-msix.txt"
                run("echo AIMAX_MSIX_RETURNED_7e8ae434", "AIMAX_MSIX_RETURNED_7e8ae434")
                run(f"echo AIMAX_MSIX_NVME_DATA_7e8ae434 > {filename}")
                body = run(f"cat {filename}", "AIMAX_MSIX_NVME_DATA_7e8ae434")
                if body.strip() != "AIMAX_MSIX_NVME_DATA_7e8ae434":
                    raise RuntimeError("NVMe file readback content mismatch after MSI-X teardown")
                run("echo AIMAX_MSIX_COMPLETE_7e8ae434", "AIMAX_MSIX_COMPLETE_7e8ae434")
                error = fatal.search(ansi.sub("", raw.replace("\r", "")) + pending)
                if error:
                    raise RuntimeError(f"terminal failure anywhere in transcript: {error.group(0)}")
                if process.poll() is not None:
                    raise RuntimeError("our QEMU exited before all guest checks completed")
            finally:
                if console is not None:
                    console.close()
                    console = None
                if process is not None and process.poll() is None:
                    process.terminate()  # This Popen's process only, never pkill.
                    try:
                        process.wait(timeout=10)
                    except subprocess.TimeoutExpired:
                        process.kill()
                        process.wait(timeout=10)
        extract_rootfs(disk, out)
    finally:
        (out / "interaction.log").write_text(raw)
        (out / "console.log").write_text(ansi.sub("", raw.replace("\r", "")))
        if server is not None:
            server.close()
    if result is None:
        raise RuntimeError("no complete guest MSI-X result")
    c0, c1, h0, h1 = result
    print(f"PASS: actual guest MSI-X counts={c0}/{c1} hardware={h0}/{h1}; both physical vectors, checked lease teardown, {args.smp} cores and post-test NVMe file I/O", flush=True)
    print(f"Host readback rootfs: {out / 'rootfs.img'}", flush=True)


if __name__ == "__main__":
    try:
        main()
    except Exception as error:
        print(f"FAIL: {error}", file=sys.stderr, flush=True)
        sys.exit(1)
