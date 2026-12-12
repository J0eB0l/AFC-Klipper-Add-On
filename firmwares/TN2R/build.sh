#!/bin/bash
# Builds the TN2R standalone firmware on top of a pinned Klipper tree.
#   ./build.sh            -> out/tn2r.bin (app at 0x08002000) and its manifest, .json
#   KLIPPER_DIR=... ./build.sh  uses an existing Klipper checkout instead
# Needs gcc-arm-none-eabi and libnewlib-arm-none-eabi.
set -euo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
KLIPPER_COMMIT=af81d23
WORK="${WORK:-$HERE/.build}"
KDIR="${KLIPPER_DIR:-$WORK/klipper}"

if [ ! -d "$KDIR/.git" ]; then
    mkdir -p "$WORK"
    git clone -q https://github.com/Klipper3d/klipper.git "$KDIR"
fi
git -C "$KDIR" fetch -q origin 2>/dev/null || true
git -C "$KDIR" checkout -q -f "$KLIPPER_COMMIT"
git -C "$KDIR" clean -qfdx src
git -C "$KDIR" apply "$HERE/klipper.patch"
rm -rf "$KDIR/src/tn2r"
cp -r "$HERE/src/tn2r" "$KDIR/src/tn2r"
cp "$HERE/defconfig" "$KDIR/.config"
make -C "$KDIR" olddefconfig >/dev/null
make -C "$KDIR" clean >/dev/null
make -C "$KDIR" -j"$(nproc)"
mkdir -p "$HERE/out"
cp "$KDIR/out/klipper.bin" "$HERE/out/tn2r.bin"
cp "$KDIR/out/klipper.elf" "$HERE/out/tn2r.elf"
python3 - "$HERE/out/tn2r.bin" "$HERE/src/tn2r/board.h" <<'PY'
import hashlib, json, re, sys
image = open(sys.argv[1], "rb").read()
board = open(sys.argv[2]).read()
manifest = {"format": "TN2RFW1",
            "version": re.search(r'#define FW_VERSION "([^"]+)"', board).group(1),
            "proto": re.search(r'#define FW_PROTO "([^"]+)"', board).group(1),
            "len": len(image), "sha256": hashlib.sha256(image).hexdigest()}
open(sys.argv[1] + ".json", "w").write(json.dumps(manifest, indent=2) + "\n")
open(sys.argv[1] + ".sha256", "w").write(
    "%s  %s\n" % (manifest["sha256"], sys.argv[1].rsplit("/", 1)[-1]))
PY
ls -l "$HERE/out/tn2r.bin" "$HERE/out/tn2r.bin.json"
