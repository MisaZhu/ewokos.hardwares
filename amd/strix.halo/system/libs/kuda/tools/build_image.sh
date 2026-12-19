#!/bin/sh
# Build the gfx1151 KUDA image from the shared operator sources.
# If the host kudacc compiler is available it is used; otherwise the checked-in
# prebuilt image is installed so a target-only build still works.
set -e

out=$1
[ -n "$out" ] || { echo "usage: build_image.sh <out.gfx1151>" >&2; exit 2; }

here=$(cd "$(dirname "$0")" && pwd)
root=$(cd "$here/../../../../../../.." && pwd)
src="$root/projects/kuda/scripts/ops_all.cu"
prebuilt="$root/projects/kuda/cubin/ops.gfx1151"
kudacc=${KUDACC:-$root/projects/kudacc/bin/kudacc}

mkdir -p "$(dirname "$out")"
tmp="$out.tmp"
rm -f "$tmp"

if [ -x "$kudacc" ]; then
	"$kudacc" --target strix.halo -o "$tmp" "$src"
	echo "kuda: built $(basename "$out") from ops_all.cu"
else
	[ -f "$prebuilt" ] || {
		echo "kuda: no kudacc and no prebuilt image at $prebuilt" >&2
		exit 1
	}
	cp "$prebuilt" "$tmp"
	echo "kuda: kudacc not found; installed prebuilt $(basename "$prebuilt")"
fi

mv "$tmp" "$out"
