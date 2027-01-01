#!/usr/bin/env python3
"""Prepare direct-m1n1 stage1 assets for Mac mini M4 (J773g).

Builds a self-contained asset directory:
  restore/   files copied into the stub Preboot <VGID>/restore bundle
  system/    files copied into the stub System volume (excluding runtime-generated boot.bin)
  base/      m1n1 stage1/stage2, decoded 26.6.2 Recovery dmg, helper, scripts

Only board-specific restore members missing from --base-dir are fetched from
the Apple 26.6.2 IPSW using HTTP range requests. The large decoded BaseSystem
dmg is taken from --recovery-dmg (must match --recovery-sha).

The AGX initdata blobs (agx_boot_blobs.h) are generated from the GravityLinux
26.6.2 GPU firmware; a newer stub OS firmware (e.g. 27.2.1) never acks the
initdata publish and the GPU falls back to CPU. Keep the stub pinned to 26.6.2.
"""
import argparse, hashlib, json, os, plistlib, shutil, struct, sys, urllib.request, zlib

HERE = os.path.dirname(os.path.abspath(__file__))
if HERE not in sys.path:
    sys.path.insert(0, HERE)
from patch_m1n1_logo import patch_stage2

RESTORE_VERSION = "26.6.2"
IPSW_URL = "https://updates.cdn-apple.com/2026SummerFCS/fullrestores/140-75212/A2A24B94-1FC1-45A3-93F7-C51B02AF1F4D/UniversalMac_26.6.2_25G83_Restore.ipsw"
STAGE1_URL = "https://cdn.gravitylinux.org/boot/m1n1.bin"
STAGE1_SHA = "2d365ba416a76aa4ffbc78d27a5833c0a169c3ecab7ae8c37d835052ce073827"
STAGE2_SHA = "e03f8678355e8fdeb6d4906f526a30d25d9896b1d35ac0c7ce774f82aed20ac6"


def sha256_file(path):
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for b in iter(lambda: f.read(1 << 20), b""):
            h.update(b)
    return h.hexdigest()


def http_range(url, start, end):
    req = urllib.request.Request(url, headers={"Range": f"bytes={start}-{end}"})
    with urllib.request.urlopen(req, timeout=120) as r:
        data = r.read()
    if len(data) != end - start + 1:
        raise RuntimeError(f"short range read {start}-{end}: {len(data)}")
    return data


class Zip64Reader:
    def __init__(self, url):
        self.url = url
        req = urllib.request.Request(url, method="HEAD")
        with urllib.request.urlopen(req, timeout=60) as r:
            self.size = int(r.headers["Content-Length"])
        tail_start = max(0, self.size - 200000)
        tail = http_range(url, tail_start, self.size - 1)
        idx = tail.rfind(b"PK\x05\x06")
        if idx < 0:
            raise RuntimeError("EOCD not found")
        sig, _, _, _, _, cd_size, cd_off, _ = struct.unpack("<IHHHHIIH", tail[idx:idx+22])
        if cd_off == 0xffffffff or cd_size == 0xffffffff:
            loc = tail[idx-20:idx]
            lsig, _, off64, _ = struct.unpack("<IIQI", loc)
            if lsig != 0x07064b50:
                raise RuntimeError("zip64 locator missing")
            z = http_range(url, off64, off64 + 55)
            _, _, _, _, _, _, _, _, cd_size, cd_off = struct.unpack("<IQHHIIQQQQ", z[:56])
        cd = http_range(url, cd_off, cd_off + cd_size - 1)
        self.entries = {}
        pos = 0
        while pos + 46 <= len(cd) and cd[pos:pos+4] == b"PK\x01\x02":
            (sig, ver, verneed, flag, comp, mt, md, crc, csize, usize, nlen, elen, clen,
             diskno, iattr, eattr, off) = struct.unpack("<IHHHHHHIIIHHHHHII", cd[pos:pos+46])
            name = cd[pos+46:pos+46+nlen].decode("utf-8", "replace")
            extra = cd[pos+46+nlen:pos+46+nlen+elen]
            if csize == 0xffffffff or usize == 0xffffffff or off == 0xffffffff:
                ep = 0
                while ep + 4 <= len(extra):
                    hsig, hsize = struct.unpack("<HH", extra[ep:ep+4])
                    if hsig == 1:
                        vals = extra[ep+4:ep+4+hsize]
                        k = 0
                        if usize == 0xffffffff:
                            usize = struct.unpack("<Q", vals[k:k+8])[0]; k += 8
                        if csize == 0xffffffff:
                            csize = struct.unpack("<Q", vals[k:k+8])[0]; k += 8
                        if off == 0xffffffff:
                            off = struct.unpack("<Q", vals[k:k+8])[0]; k += 8
                        break
                    ep += 4 + hsize
            self.entries[name] = dict(csize=csize, usize=usize, comp=comp, off=off, crc=crc, flag=flag)
            pos += 46 + nlen + elen + clen

    def extract(self, name, dst):
        e = self.entries[name]
        # local file header
        lh = http_range(self.url, e["off"], e["off"] + 29)
        if lh[:4] != b"PK\x03\x04":
            raise RuntimeError("bad local header for " + name)
        _, _, _, _, _, _, _, _, _, fnlen, exlen = struct.unpack("<IHHHHHIIIHH", lh[:30])
        data_start = e["off"] + 30 + fnlen + exlen
        raw = http_range(self.url, data_start, data_start + e["csize"] - 1) if e["csize"] else b""
        if e["comp"] == 0:
            data = raw
        elif e["comp"] == 8:
            data = zlib.decompress(raw, -15)
        else:
            raise RuntimeError(f"unsupported compression {e['comp']} for {name}")
        if len(data) != e["usize"]:
            raise RuntimeError(f"size mismatch for {name}: {len(data)} != {e['usize']}")
        if (zlib.crc32(data) & 0xffffffff) != e["crc"]:
            raise RuntimeError(f"crc mismatch for {name}")
        os.makedirs(os.path.dirname(dst), exist_ok=True)
        with open(dst, "wb") as f:
            f.write(data)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--base-dir", required=True, help="local extracted 26.6.2 restore assets (apple-stub-26.6.2)")
    ap.add_argument("--recovery-dmg", required=True, help="decoded Universal 26.6.2 BaseSystem dmg")
    ap.add_argument("--stage1", required=True, help="local m1n1 stage1 binary")
    ap.add_argument("--stage2", required=True, help="local m1n1/boot.bin stage2 binary")
    ap.add_argument("--helper", required=True, help="compiled m1n1_helper")
    ap.add_argument("--icon", default=os.path.join(HERE, "ewokos_startup_disk.icns"),
                    help=".VolumeIcon.icns (default: board EwokOS startup disk icon)")
    ap.add_argument("--logo-png",
                    default=os.path.join(HERE, "../../../../../../../docs/images/ewokos_boot_logo_inverted.png"),
                    help="m1n1 boot logo PNG flattened on black (default: ewokos_boot_logo_inverted.png)")
    ap.add_argument("--recovery-sha", required=True,
                    help="qualified SHA-256 of the decoded 26.6.2 BaseSystem dmg")
    ap.add_argument("--out", required=True)
    args = ap.parse_args()

    out = os.path.abspath(args.out)
    if os.path.exists(out):
        raise SystemExit("output directory exists: " + out)
    restore = os.path.join(out, "restore")
    system = os.path.join(out, "system")
    base = os.path.join(out, "base")
    for d in (restore, system, base):
        os.makedirs(d, exist_ok=True)

    with open(os.path.join(args.base_dir, "BuildManifest.plist"), "rb") as f:
        manifest = plistlib.load(f)
    ident = None
    for i in manifest.get("BuildIdentities", []):
        info = i.get("Info", {})
        if (str(i.get("ApBoardID", "")).lower() == "0x2a"
                and str(i.get("ApChipID", "")).lower() == "0x8132"
                and str(info.get("DeviceClass", "")).lower() == "j773gap"
                and info.get("RestoreBehavior") == "Erase"
                and info.get("Variant") == "macOS Customer"):
            ident = i
            break
    if ident is None:
        raise SystemExit("j773g macOS Customer Erase identity not found")
    pruned = dict(manifest)
    pruned["BuildIdentities"] = [ident]
    with open(os.path.join(restore, "BuildManifest.plist"), "wb") as f:
        plistlib.dump(pruned, f)

    # root restore files
    for name in ("SystemVersion.plist", "RestoreVersion.plist"):
        shutil.copy2(os.path.join(args.base_dir, name), os.path.join(restore, name))
    os.makedirs(os.path.join(restore, "usr/standalone"), exist_ok=True)
    shutil.copy2(os.path.join(args.base_dir, "usr/standalone/bootcaches.plist"),
                 os.path.join(restore, "usr/standalone/bootcaches.plist"))

    # Bootability tree and trustcache
    src_boot = os.path.join(args.base_dir, "BootabilityBundle/Restore/Bootability")
    shutil.copytree(src_boot, os.path.join(restore, "Bootability"), symlinks=True)
    shutil.copy2(os.path.join(args.base_dir, "BootabilityBundle/Restore/Firmware/Bootability.dmg.trustcache"),
                 os.path.join(restore, "Bootability/Bootability.trustcache"))

    # Firmware/Manifests/restore/macOS Customer contents -> restore/ (prefix stripped)
    man_src = os.path.join(args.base_dir, "Firmware/Manifests/restore/macOS Customer")
    for root, dirs, files in os.walk(man_src):
        rel = os.path.relpath(root, man_src)
        dst_root = restore if rel == "." else os.path.join(restore, rel)
        os.makedirs(dst_root, exist_ok=True)
        for fn in files:
            shutil.copy2(os.path.join(root, fn), os.path.join(dst_root, fn))

    # Identity firmware paths
    skip = {"BaseSystem", "OS", "Ap,SystemVolumeCanonicalMetadata",
            "RestoreRamDisk", "RestoreTrustCache"}
    needed = set()
    for key, val in ident.get("Manifest", {}).items():
        if key in skip or key.startswith("Cryptex"):
            continue
        p = val.get("Info", {}).get("Path")
        if p:
            needed.add(p)
    missing = []
    for p in sorted(needed):
        src = os.path.join(args.base_dir, p)
        dst = os.path.join(restore, p)
        if os.path.exists(src):
            os.makedirs(os.path.dirname(dst), exist_ok=True)
            shutil.copy2(src, dst)
        else:
            missing.append(p)
    if missing:
        print(f"fetching {len(missing)} missing members from IPSW ...", file=sys.stderr)
        z = Zip64Reader(IPSW_URL)
        for p in missing:
            if p not in z.entries:
                raise SystemExit("missing member not in IPSW: " + p)
            z.extract(p, os.path.join(restore, p))
            print("  fetched", p, z.entries[p]["csize"], file=sys.stderr)

    # System volume files
    shutil.copy2(os.path.join(args.base_dir, "PlatformSupport.plist"),
                 os.path.join(system, "PlatformSupport.plist"))
    os.makedirs(os.path.join(system, "usr/standalone"), exist_ok=True)
    shutil.copy2(os.path.join(args.base_dir, "usr/standalone/bootcaches.plist"),
                 os.path.join(system, "usr/standalone/bootcaches.plist"))
    with open(os.path.join(args.base_dir, "SystemVersion.plist"), "rb") as f:
        sysver = plistlib.load(f)
    puv = sysver.get("ProductUserVisibleVersion")
    if puv is not None and not str(puv).endswith(" (stub)"):
        sysver["ProductUserVisibleVersion"] = str(puv) + " (stub)"
    with open(os.path.join(system, "SystemVersion.plist"), "wb") as f:
        plistlib.dump(sysver, f)
    physical = {
        "AppName": "Finish Installation.app",
        "ProductBuildVersion": sysver.get("ProductBuildVersion", "25G83"),
        "ProductVersion": sysver.get("ProductVersion", RESTORE_VERSION),
    }
    with open(os.path.join(system, ".IAPhysicalMedia"), "wb") as f:
        plistlib.dump(physical, f)
    shutil.copy2(args.icon, os.path.join(system, ".VolumeIcon.icns"))

    # Base files
    shutil.copy2(args.stage1, os.path.join(base, "m1n1-stage1.bin"))
    shutil.copy2(args.stage2, os.path.join(base, "m1n1-boot-stage2-base.bin"))
    shutil.copy2(args.stage2, os.path.join(base, "m1n1-boot.bin"))
    shutil.copy2(args.helper, os.path.join(base, "m1n1_helper"))
    os.chmod(os.path.join(base, "m1n1_helper"), 0o755)
    rec_dst = os.path.join(base, f"Recovery-{RESTORE_VERSION}.dmg")
    print("copying decoded recovery dmg ...", file=sys.stderr)
    shutil.copy2(args.recovery_dmg, rec_dst)
    if sha256_file(rec_dst) != args.recovery_sha:
        raise SystemExit("decoded recovery SHA-256 mismatch")
    if sha256_file(os.path.join(base, "m1n1-stage1.bin")) != STAGE1_SHA:
        raise SystemExit("stage1 m1n1 SHA-256 mismatch")
    if sha256_file(os.path.join(base, "m1n1-boot.bin")) != STAGE2_SHA:
        raise SystemExit("stage2 m1n1/boot.bin SHA-256 mismatch")
    stage2_tmp = os.path.join(base, "m1n1-boot.bin.tmp")
    patch_stage2(os.path.join(base, "m1n1-boot.bin"), args.logo_png, stage2_tmp)
    os.replace(stage2_tmp, os.path.join(base, "m1n1-boot.bin"))
    stage2_sha = sha256_file(os.path.join(base, "m1n1-boot.bin"))
    # copy board scripts next to base assets
    here = HERE
    for name in ("finish_1tr.sh", "stage1_bless.sh", "stage1_install.pl", "stage1_reset.pl"):
        shutil.copy2(os.path.join(here, name), os.path.join(base, name))
    meta = {
        "version": 1,
        "board": "j773g",
        "restore_version": RESTORE_VERSION,
        "stage1_sha256": STAGE1_SHA,
        "stage2_sha256": stage2_sha,
        "stage2_base_sha256": STAGE2_SHA,
        "m1n1_logo_png_sha256": sha256_file(args.logo_png),
        "recovery_dmg_sha256": args.recovery_sha,
        "restore_files": sum(len(fs) for _, _, fs in os.walk(restore)),
        "missing_fetched": [p for p in missing],
    }
    with open(os.path.join(out, "manifest.json"), "w") as f:
        json.dump(meta, f, indent=2)
    print("assets ready:", out, file=sys.stderr)


if __name__ == "__main__":
    main()
