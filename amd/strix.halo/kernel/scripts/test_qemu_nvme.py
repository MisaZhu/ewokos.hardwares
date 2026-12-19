#!/usr/bin/env python3
import argparse
from pathlib import Path
import re
import select
import shutil
import socket
import struct
import subprocess
import tempfile
import time

parser = argparse.ArgumentParser()
parser.add_argument("--disk", required=True, type=Path)
parser.add_argument("--out", type=Path)
parser.add_argument("--ovmf", type=Path)
parser.add_argument("--smp", type=int, default=32)
parser.add_argument("--usb", action="store_true")
parser.add_argument("--kmsg", action="store_true")
parser.add_argument("--ecam", action="store_true")
parser.add_argument("--acpi-tables", action="store_true")
parser.add_argument("--vfct", type=Path)
parser.add_argument("--iommu-state", action="store_true")
args = parser.parse_args()
if args.out:
    args.out.mkdir(parents=True, exist_ok=False)
    out = args.out.resolve()
else:
    out = Path(tempfile.mkdtemp(prefix="strix-qemu-nvme-"))
disk = out / "disk.img"
shutil.copyfile(args.disk, disk)
serial = out / "serial.sock"
trace = out / "nvme.trace"
command = ["qemu-system-x86_64", "-accel", "tcg", "-M", "q35", "-cpu", "EPYC-Genoa",
           "-m", "2048", "-smp", str(args.smp), "-display", "none", "-no-reboot", "-no-shutdown",
           "-chardev", f"socket,id=ser0,path={serial},server=on,wait=off,logfile={out / 'serial.log'}",
           "-serial", "chardev:ser0", "-monitor", "none", "-net", "none",
           "-drive", f"if=none,id=nvdrv,format=raw,file={disk}",
           "-device", "nvme,id=nv0,serial=ewok0",
           "-device", "nvme-ns,bus=nv0,drive=nvdrv,bootindex=1",
           "-trace", "enable=pci_nvme_io_cmd", "-trace", "enable=pci_nvme_flush_ns",
           "-trace", "enable=pci_nvme_enqueue_req_completion", "-D", str(trace)]
if args.ecam:
    controller = command.index("nvme,id=nv0,serial=ewok0")
    command[controller] += ",subsys=sub0,sriov_max_vfs=1,sriov_vq_flexible=2,sriov_vi_flexible=1"
    command[controller - 1:controller - 1] = ["-device", "nvme-subsys,id=sub0"]
if args.acpi_tables:
    command += ["-device", "amd-iommu"]
if args.vfct:
    command += ["-acpitable", f"file={args.vfct.resolve()}"]
if args.ovmf:
    command += ["-drive", f"if=pflash,format=raw,readonly=on,file={args.ovmf}"]
monitor = out / "monitor.sock"
if args.usb:
    command += ["-monitor", f"unix:{monitor},server=on,wait=off",
                "-device", "qemu-xhci,id=xh0",
                "-device", "usb-kbd,id=usbk0,bus=xh0.0",
                "-device", "usb-mouse,id=usbm0,bus=xh0.0"]
ansi = re.compile(r"\x1b\[[0-?]*[ -/]*[@-~]")
prompt = r"\[/dev/tty0:root\]:[^\n]*# "
fatal = re.compile(r"read_fs failed|initial IO failed|out of memory|trapped addr|sem timeout|kernel panic|invalid exception|nvme: .*timeout|sd: nvme .*?(?:timeout|failed|unsupported|cap=0|cfs)|sd: no boot disk|sd: no nvme bar", re.I)
console = None
pending = ""
raw = ""

with (out / "qemu.log").open("wb") as log:
    process = subprocess.Popen(command, stdout=log, stderr=log)
    try:
        deadline = time.monotonic() + 15
        while not serial.exists():
            if process.poll() is not None:
                raise RuntimeError((out / "qemu.log").read_text(errors="replace"))
            if time.monotonic() >= deadline:
                raise TimeoutError("QEMU serial socket not ready")
            time.sleep(0.05)
        console = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        console.connect(str(serial))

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

        def monitor_command(cmd):
            with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as connection:
                connection.settimeout(5)
                connection.connect(str(monitor))

                def receive_prompt():
                    response = b""
                    while b"(qemu)" not in response:
                        block = connection.recv(65536)
                        if not block:
                            raise RuntimeError("QEMU monitor closed")
                        response += block
                    return response.decode(errors="replace")

                receive_prompt()
                connection.sendall((cmd + "\n").encode())
                response = receive_prompt()
                if re.search(r"Error|error|not found", response):
                    raise RuntimeError(f"Monitor command failed: {cmd}\n{response}")
                return response

        def capture_input(node, count, injection, pattern):
            global pending
            pending = ""
            cmd = f"head -c {count} {node}"
            console.sendall((cmd + "\r").encode())
            wait(re.escape(cmd), f"start input reader {node}", 20)
            monitor_command(injection)
            reply = wait(prompt, f"complete USB input reader {node}", 45)
            if re.search(pattern, reply) is None:
                raise RuntimeError(f"USB reader completed without matching input: {node}\n{reply!r}")

        def keyboard_present():
            end = time.monotonic() + 30
            while time.monotonic() < end:
                if "keyboard=1" in run("devcmd /dev/hid0 kbd_state"):
                    return
            raise TimeoutError("USB keyboard did not enumerate")

        state = wait(r"login:|" + prompt, "NVMe boot")
        if "login:" in state:
            console.sendall(b"root\r")
            state = wait(r"password:|" + prompt, "login")
            if "password:" in state:
                console.sendall(b"root\r")
                wait(prompt, "authenticated shell")
        boot = ansi.sub("", raw.replace("\r", ""))
        cores = re.search(r"^\s*cores\s+(\d+)\s*$", boot, re.M)
        if not cores or int(cores.group(1)) != args.smp:
            raise RuntimeError(f"Guest did not report all {args.smp} logical cores")
        missing = [core for core in range(1, args.smp) if f"[s{core}]" not in boot]
        if missing:
            raise RuntimeError(f"Guest scheduler startup missing cores: {missing}")
        run("echo AIMAX_BOOT_COMPLETE_7e8ae434", "AIMAX_BOOT_COMPLETE_7e8ae434")
        if args.ecam:
            if args.ovmf:
                regions = run("/drivers/strix.halo/pciinfo", "pciinfo: ecam regions=1")
                inspected = run("/drivers/strix.halo/pciinfo 0 0 2 0", "pciinfo: legacy agreement=5")
                if "pciinfo: ecap off=0x100 id=0x000e" not in inspected:
                    raise RuntimeError("ECAM did not expose the fixture's ARI extended capability")
                if re.search(r"pciinfo:.*(?:failed|invalid|mismatch|cycle|all-ones)", regions + inspected):
                    raise RuntimeError("PCIe diagnostics reported a partial failure")
                print("PASS: actual UEFI MCFG, ECAM/CF8 agreement and extended-capability reads (no VF enable)", flush=True)
            else:
                run("/drivers/strix.halo/pciinfo", "ECAM query unavailable")
                print("PASS: BIOS legacy PCI path safely rejects unavailable MCFG handoff", flush=True)
            run("echo AIMAX_ECAM_TEST_COMPLETE_7e8ae434", "AIMAX_ECAM_TEST_COMPLETE_7e8ae434")
        if args.usb:
            run("/bin/ipcserv /drivers/strix.halo/usbhostd /dev/hid0")
            run("/bin/ipcserv /drivers/strix.halo/hid_keybd /dev/keyb0 /dev/hid0")
            run("/bin/ipcserv /drivers/strix.halo/hid_moused /dev/mouse0 /dev/hid0")
            nodes = run("ls /dev")
            if not all(node in nodes for node in ("hid0", "keyb0", "mouse0")):
                raise RuntimeError("USB HID device nodes missing")
            keyboard_present()
            capture_input("/dev/keyb0", 1, "sendkey z 800", r"(?:^|\n)z")
            monitor_command("device_del usbk0")
            capture_input("/dev/mouse0", 8, "mouse_move 10 5",
                          re.escape("\x01\x01\x00\x00\x0a\x00\x05\x00"))
            monitor_command("device_add usb-kbd,id=usbk1,bus=xh0.0")
            keyboard_present()
            capture_input("/dev/keyb0", 1, "sendkey z 800", r"(?:^|\n)z")
            run("echo AIMAX_USB_TEST_COMPLETE_7e8ae434", "AIMAX_USB_TEST_COMPLETE_7e8ae434")
            print(f"PASS: actual xHCI keyboard/mouse input and keyboard hotplug in the {args.smp}-core guest", flush=True)
        filename = "/mnt/nvme/home/root/aimax-nvme.txt" if "sd: ramdisk " in boot else "/home/root/aimax-nvme.txt"
        if args.acpi_tables:
            if args.ovmf:
                ivrs = run("/drivers/strix.halo/acpiinfo IVRS", "acpiinfo: IVHD type=0x10")
                if "acpiinfo: IVHD type=0x11" not in ivrs or re.search(r"malformed|unsupported|exceeded|invalid", ivrs):
                    raise RuntimeError("IVRS diagnostic did not fully parse the virtual IOMMU definitions")
                rawname = filename.replace("aimax-nvme.txt", "aimax-ivrs.bin")
                run(f"/drivers/strix.halo/acpiinfo IVRS {rawname}", "raw table saved to new file")
                run(f"/drivers/strix.halo/acpiinfo IVRS {rawname}", "existing files are never overwritten")
                print("PASS: generated IVRS query/fetch/typed decode and exclusive raw export; no IOMMU programming", flush=True)
            else:
                run("/drivers/strix.halo/acpiinfo IVRS", "IVRS query unavailable")
        if args.vfct:
            vfct = run("/drivers/strix.halo/acpiinfo VFCT", "ATOM structure/signature valid")
            if re.search(r"malformed|unsupported|exceeded|invalid", vfct):
                raise RuntimeError("Synthetic VFCT diagnostic reported an error")
            rawname = filename.replace("aimax-nvme.txt", "aimax-vfct.bin")
            run(f"/drivers/strix.halo/acpiinfo VFCT {rawname}", "raw table saved to new file")
            print("PASS: synthetic VFCT/ATOM acquisition and export only; no real GPU/board VBIOS claim", flush=True)
        elif args.acpi_tables:
            run("/drivers/strix.halo/acpiinfo VFCT", "VFCT query unavailable")
        if args.acpi_tables or args.vfct:
            run("echo AIMAX_ACPI_TABLE_TEST_COMPLETE_7e8ae434", "AIMAX_ACPI_TABLE_TEST_COMPLETE_7e8ae434")
        if args.iommu_state:
            early = run("/drivers/strix.halo/iommuinfo", "early immutable snapshot version=1 count=1")
            unit = re.search(r"iommuinfo: early segment=0x([0-9a-f]{4}) iommu-devid=0x([0-9a-f]{4})", early)
            if unit is None or "incomplete/error/unstable" in early:
                raise RuntimeError("IOMMU early snapshot is incomplete or unstable")
            cmd = f"/drivers/strix.halo/iommuinfo 0x{unit.group(1)} 0x{unit.group(2)}"
            live = run(cmd, "control/devtable-changed=no")
            if "actual DMA/IRQ not verified" not in live or re.search(r"iommuinfo:.*(?:failed|invalid|refused|unstable)", live):
                raise RuntimeError("IOMMU live diagnostic reported a partial failure")
            if "DeviceTable=0x0000000000000000" in live:
                run(cmd + " 0", "DeviceTable=0; DTE is not readable")
            record = filename.replace("aimax-nvme.txt", "aimax-iommu.txt")
            run(f"/drivers/strix.halo/iommuinfo > {record}")
            run(f"chmod 600 {record}")
            run(f"cat {record}", "early immutable snapshot")
            run("echo AIMAX_IOMMU_TEST_COMPLETE_7e8ae434", "AIMAX_IOMMU_TEST_COMPLETE_7e8ae434")
            print("PASS: pre-NVMe early snapshot and live IOMMU read-only observations; no isolation/IRQ claim", flush=True)
        if args.kmsg:
            messages = run("/drivers/strix.halo/kmsg", "=== ewokos booting ===")
            if "kernel: start cores" not in messages or (args.smp > 1 and f"[s{args.smp - 1}]" not in messages):
                raise RuntimeError("RAM log lost the post-handoff SMP startup records")
            if args.usb and "bsp_usb: xhci" not in messages:
                raise RuntimeError("RAM log missing runtime xHCI messages")
            if re.search(r"^kmsg: (?:allocation failed|kernel log unavailable|write failed)", messages, re.M):
                raise RuntimeError("kmsg reported a failure after partial log output")
            logname = filename.replace("aimax-nvme.txt", "aimax-kmsg.txt")
            run(f"/drivers/strix.halo/kmsg > {logname}")
            run(f"chmod 600 {logname}")
            run(f"cat {logname}", "=== ewokos booting ===")
            run("/drivers/strix.halo/kmsg", "kernel: start cores")
            run("echo AIMAX_KMSG_TEST_COMPLETE_7e8ae434", "AIMAX_KMSG_TEST_COMPLETE_7e8ae434")
            print("PASS: privileged, non-destructive RAM log includes early boot and post-handoff runtime records", flush=True)
        run(f"echo AIMAX_NVME_DATA_7e8ae434 > {filename}")
        run(f"cat {filename}", "AIMAX_NVME_DATA_7e8ae434")
        run("/drivers/strix.halo/gpuinfo", "gpuinfo: GPU probe failed")
        run("echo tiny-test-input > /tmp/npu-test.sbin")
        run("/drivers/strix.halo/npuinfo /tmp/npu-test.sbin", "npuinfo: NPU probe failed")
        run("echo AIMAX_NVME_TEST_COMPLETE_7e8ae434", "AIMAX_NVME_TEST_COMPLETE_7e8ae434")
        print("PASS: NVMe boot/filesystem I/O and GPU/NPU absence paths in the actual guest", flush=True)
    finally:
        (out / "interaction.log").write_text(raw)
        if console:
            console.close()
        process.terminate()
        try:
            process.wait(timeout=10)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait(timeout=10)

text = trace.read_text(errors="replace")
submissions = list(re.finditer(r"pci_nvme_io_cmd cid (\d+) nsid 0x1 sqid 1 opc 0x0\b", text))
if "pci_nvme_flush_ns" not in text or not submissions:
    raise RuntimeError(f"Guest did not issue a real namespace-1 NVMe FLUSH; inspect {trace}")
for i, submission in enumerate(submissions):
    end = submissions[i + 1].start() if i + 1 < len(submissions) else len(text)
    completion = re.search(r"pci_nvme_enqueue_req_completion cid " + submission.group(1) +
                           r" cqid 1\b[^\n]*status 0x([0-9a-fA-F]+)", text[submission.end():end])
    if not completion or int(completion.group(1), 16) != 0:
        raise RuntimeError(f"NVMe FLUSH cid {submission.group(1)} did not complete successfully")
with disk.open("rb") as source:
    mbr = source.read(512)
    partitions = [mbr[446 + i * 16:462 + i * 16] for i in range(4)]
    entry = next(p for p in partitions if p[4] == 0x83)
    start, sectors = struct.unpack_from("<II", entry, 8)
    source.seek(start * 512)
    remaining = sectors * 512
    with (out / "rootfs.img").open("wb") as target:
        while remaining:
            block = source.read(min(1024 * 1024, remaining))
            if not block:
                raise RuntimeError("truncated guest disk")
            target.write(block)
            remaining -= len(block)
print(f"PASS: {len(submissions)} namespace-1 NVMe FLUSH commands completed successfully", flush=True)
print(f"Host readback rootfs: {out / 'rootfs.img'}", flush=True)
print(f"Artifacts: {out}", flush=True)
