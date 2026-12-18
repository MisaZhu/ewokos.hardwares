#!/usr/bin/env python3
"""Board-local image builder: ext2 rootfs via mke2fs+debugfs, ESP via FAT16.

Replaces e2cp/mtools so the port builds on a host that only has e2fsprogs and
dosfstools.  The ext2 feature set stays inside what kernel/lib/ext3's
ext3_validate_super() accepts (no extents, no 64bit, no metadata_csum).
"""
import os
import struct
import subprocess
import sys
from pathlib import Path

SECTOR = 512
ROOT_ENTRIES = 512
ROOT_DIR_SECTORS = ROOT_ENTRIES * 32 // SECTOR


def run(cmd):
    subprocess.run(cmd, check=True, stdout=subprocess.DEVNULL)


# ---------------------------------------------------------------- ext2 rootfs

def build_rootfs(staging, out, size_mb, fstype="ext3"):
    staging = Path(staging).resolve()
    out = Path(out)
    with open(out, "wb") as f:
        f.truncate(size_mb * 1024 * 1024)
    run(["mke2fs", "-t", fstype, "-b", "4096", "-I", "128", "-F", "-q", str(out)])

    dirs, files, links = [], [], []
    for root, dnames, fnames in os.walk(staging):
        rel = Path(root).relative_to(staging)
        for d in dnames:
            p = rel / d
            if (staging / p).is_symlink():
                links.append((p, os.readlink(staging / p)))
            else:
                dirs.append(p)
        for fn in fnames:
            p = rel / fn
            if (staging / p).is_symlink():
                links.append((p, os.readlink(staging / p)))
            else:
                files.append(p)

    dirs.sort(key=lambda p: (len(p.parts), str(p)))
    lines = []
    for d in dirs:
        lines.append('mkdir "/%s"' % d.as_posix())
    for p, target in links:
        lines.append('symlink "/%s" "%s"' % (p.as_posix(), target))
    for p in files:
        dst = "/%s" % p.as_posix()
        host = staging / p
        lines.append('write "%s" "%s"' % (host, dst))
        mode = 0o100755 if os.access(host, os.X_OK) else 0o100644
        lines.append('sif "%s" mode 0%o' % (dst, mode))
        lines.append('sif "%s" uid 0' % dst)
        lines.append('sif "%s" gid 0' % dst)

    script = out.with_suffix(".debugfs")
    script.write_text("\n".join(lines) + "\n")
    res = subprocess.run(["debugfs", "-w", "-f", str(script), str(out)],
                         stdout=subprocess.DEVNULL, stderr=subprocess.PIPE, text=True)
    script.unlink()
    if res.returncode != 0 or "Could not allocate block" in res.stderr:
        sys.stderr.write(res.stderr)
        raise RuntimeError(
            "rootfs image too small: debugfs ran out of blocks (staging exceeds "
            "%dMB). Increase ROOTFS_MB so every file gets real data blocks; a "
            "sparse rootfs boots to a zero-filled /bin/shell and hangs." % size_mb)
    print("%s: %s (%d files, %d dirs)" % (fstype, out, len(files), len(dirs)))


# ------------------------------------------------------------------- FAT16 ESP

def fat16_geometry(total_sectors, spc):
    fat_size = 1
    for _ in range(16):
        data_start = 1 + 2 * fat_size + ROOT_DIR_SECTORS
        clusters = (total_sectors - data_start) // spc
        need = (clusters + 2) * 2
        new = (need + SECTOR - 1) // SECTOR
        if new == fat_size:
            return fat_size, data_start, clusters
        fat_size = new
    raise RuntimeError("FAT16 geometry did not converge")


def pick_spc(total_sectors):
    for spc in (1, 2, 4, 8, 16, 32, 64, 128):
        _, _, clusters = fat16_geometry(total_sectors, spc)
        if 4085 <= clusters <= 65525:
            return spc
    raise RuntimeError("no FAT16 geometry for %d sectors" % total_sectors)


def name83(name):
    if name in (".", ".."):
        return name.encode().ljust(11)
    if "." in name:
        base, ext = name.rsplit(".", 1)
    else:
        base, ext = name, ""
    if len(base) > 8 or len(ext) > 3 or not base:
        raise RuntimeError("not an 8.3 name: %s" % name)
    return (base.upper().ljust(8) + ext.upper().ljust(3)).encode()


class Node:
    def __init__(self, name, is_dir):
        self.name = name
        self.is_dir = is_dir
        self.data = b""
        self.children = {}
        self.cluster = 0
        self.size = 0


def direntry(name, attr, cluster, size):
    return (name83(name) + struct.pack("<BBBHHHHHHHI", attr, 0, 0, 0, 0, 0,
                                     cluster >> 16, 0, 0, cluster & 0xFFFF,
                                     size))


def build_esp(out, size_mb, placements):
    total_sectors = size_mb * 1024 * 1024 // SECTOR
    spc = pick_spc(total_sectors)
    fat_size, data_start, clusters = fat16_geometry(total_sectors, spc)

    root = Node("", True)
    for host, dest in placements:
        parts = [p for p in dest.split("/") if p]
        node = root
        for part in parts[:-1]:
            if part not in node.children:
                node.children[part] = Node(part, True)
            node = node.children[part]
            if not node.is_dir:
                raise RuntimeError("%s is not a directory" % part)
        leaf = Node(parts[-1], False)
        leaf.data = Path(host).read_bytes()
        leaf.size = len(leaf.data)
        node.children[parts[-1]] = leaf

    fat = [0] * (clusters + 2)
    fat[0] = 0xFFF8
    fat[1] = 0xFFFF
    next_free = 2
    disk = bytearray(total_sectors * SECTOR)

    def alloc(payload_clusters):
        nonlocal next_free
        first = next_free
        for i in range(payload_clusters):
            c = next_free + i
            fat[c] = c + 1 if i + 1 < payload_clusters else 0xFFFF
        next_free += payload_clusters
        if next_free > clusters + 2:
            raise RuntimeError("ESP full")
        return first

    def write_dir(node, cluster):
        entries = []
        if not node.is_root:
            entries.append(direntry(".", 0x10, cluster, 0))
            entries.append(direntry("..", 0x10, node.parent_cluster, 0))
        for child in node.children.values():
            if child.is_dir:
                n = max(1, (len(child.data) + spc * SECTOR - 1) // (spc * SECTOR))
                child.cluster = alloc(n)
                entries.append(direntry(child.name, 0x10, child.cluster, 0))
            else:
                n = max(1, (child.size + spc * SECTOR - 1) // (spc * SECTOR))
                child.cluster = alloc(n)
                entries.append(direntry(child.name, 0x20, child.cluster, child.size))
        blob = b"".join(entries)
        if len(blob) > spc * SECTOR and not node.is_root:
            raise RuntimeError("directory %s spans more than one cluster" % node.name)
        off = (data_start + (cluster - 2) * spc) * SECTOR if not node.is_root \
            else (1 + 2 * fat_size) * SECTOR
        disk[off:off + len(blob)] = blob
        for child in node.children.values():
            if child.is_dir:
                child.parent_cluster = cluster
                child.is_root = False
                write_dir(child, child.cluster)
            else:
                off = (data_start + (child.cluster - 2) * spc) * SECTOR
                disk[off:off + child.size] = child.data

    root.is_root = True
    root.parent_cluster = 0
    for child in root.children.values():
        child.is_root = False
    write_dir(root, 0)

    bpb = bytearray(SECTOR)
    bpb[0:3] = b"\xEB\x3C\x90"
    bpb[3:11] = b"EWOKOS  "
    struct.pack_into("<H", bpb, 11, SECTOR)
    bpb[13] = spc
    struct.pack_into("<H", bpb, 14, 1)
    bpb[16] = 2
    struct.pack_into("<H", bpb, 17, ROOT_ENTRIES)
    struct.pack_into("<H", bpb, 19, 0)
    bpb[21] = 0xF8
    struct.pack_into("<H", bpb, 22, fat_size)
    struct.pack_into("<H", bpb, 24, 32)
    struct.pack_into("<H", bpb, 26, 8)
    struct.pack_into("<I", bpb, 28, 0)
    struct.pack_into("<I", bpb, 32, total_sectors)
    bpb[36] = 0x80
    bpb[38] = 0x29
    struct.pack_into("<I", bpb, 39, 0x45574F4B)
    bpb[43:54] = b"EFI        "
    bpb[54:62] = b"FAT16   "
    bpb[510:512] = b"\x55\xAA"
    disk[0:SECTOR] = bpb

    fatblob = b"".join(struct.pack("<H", v & 0xFFFF) for v in fat)
    fatblob = fatblob.ljust(fat_size * SECTOR, b"\0")
    for copy in range(2):
        off = (1 + copy * fat_size) * SECTOR
        disk[off:off + len(fatblob)] = fatblob

    Path(out).write_bytes(disk)
    print("esp: %s (%dMB FAT16, %d sectors/cluster, %d clusters)"
          % (out, size_mb, spc, clusters))


def main():
    if len(sys.argv) < 2:
        sys.exit("usage: mkimage.py {ext2|esp} ...")
    cmd = sys.argv[1]
    if cmd == "rootfs":
        if len(sys.argv) not in (5, 6):
            sys.exit("usage: mkimage.py rootfs STAGING OUT SIZE_MB [FSTYPE]")
        build_rootfs(sys.argv[2], sys.argv[3], int(sys.argv[4]),
                     sys.argv[5] if len(sys.argv) == 6 else "ext3")
    elif cmd == "esp":
        if len(sys.argv) < 5:
            sys.exit("usage: mkimage.py esp OUT SIZE_MB HOST:DEST ...")
        placements = [a.split(":", 1) for a in sys.argv[4:]]
        build_esp(sys.argv[2], int(sys.argv[3]), placements)
    else:
        sys.exit("unknown command: %s" % cmd)


if __name__ == "__main__":
    main()