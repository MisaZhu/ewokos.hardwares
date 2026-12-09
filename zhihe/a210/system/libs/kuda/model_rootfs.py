# SPDX-License-Identifier: Apache-2.0
"""Create the read-only boot filesystem passed separately from the Image."""
import hashlib
from pathlib import Path
import shlex
import shutil
import subprocess
import sys
import tempfile

MIB = 1024 ** 2
MAX_IMAGE = 896 * MIB

def main():
    root, model, output = map(Path, sys.argv[1:4])
    mke2fs = shlex.split(sys.argv[4])
    files = ("bin/toqr-bench", "etc/toqr/llama-torq-tile.toqr")
    if any(not (root / name).is_file() for name in files):
        raise SystemExit("Build the TORQ-Tile rootfs with TOQR_TILE_DIR first")
    size = model.stat().st_size
    with model.open("rb") as source:
        if source.read(4) != b"GGUF":
            raise SystemExit("Model must be an uncompressed GGUF file")
    # Include the staged system plus ext2 inode tables and block metadata.
    size_mib = (size + MIB - 1) // MIB + 64
    if size_mib * MIB > MAX_IMAGE:
        raise SystemExit(f"Model rootfs exceeds the {MAX_IMAGE // MIB} MiB board window")

    with tempfile.TemporaryDirectory(dir=output.parent, prefix="model-rootfs-") as tmp:
        staged = Path(tmp) / "rootfs"
        shutil.copytree(root, staged, symlinks=True)
        models = staged / "models"
        models.mkdir()
        with model.open("rb") as source, (models / "model.gguf").open("wb") as dest:
            checksum = hashlib.sha256()
            while block := source.read(MIB):
                checksum.update(block)
                dest.write(block)
        (models / "model.gguf").chmod(0o644)
        (models / "SHA256").write_text(f"{checksum.hexdigest()}  model.gguf\n")
        image = Path(tmp) / "rootfs.ext2"
        subprocess.run([*mke2fs, "-q", "-F", "-m", "0", "-t", "ext2", "-b", "1024",
                        "-O", "none,filetype,sparse_super,large_file",
                        "-d", str(staged), str(image), str(1024 * size_mib)], check=True)
        image.replace(output)
    print(f"{output} ({size_mib} MiB), model SHA-256 {checksum.hexdigest()}")

if __name__ == "__main__":
    main()
