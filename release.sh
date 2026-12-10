#!/bin/sh
# Build the NanoDS5 release package: the kernel, the home-screen launcher
# and a zip whose Apps/ folder goes onto the iPod.
#
# Usage: sh release.sh DEPS OUT
#
# DEPS holds these checkouts and files:
#   tinyusb/    TinyUSB 0.19.0
#   NanoOS/     j-w-i/NanoOS f852e4784e93
#   NanoApps/   nfzerox/NanoApps 40e92c8 (a git checkout)
#   opus/       xiph/opus 2d862ea14b23, as pinned by DS5Dongle
#   fonts/NotoSansSC-Regular.otf, fonts/NotoSansSC-Bold.otf
# Tools: arm-none-eabi-gcc (13.2.rel1 for the kernel; the launcher was
# built with 14.3.rel1: set LAUNCHER_GCC to its bin/), cmake, Python 3
# with Pillow.
set -eu
here=$(cd "$(dirname "$0")" && pwd)
deps=$(cd "${1:?dependency directory}" && pwd)
mkdir -p "${2:?output directory}"
out=$(cd "$2" && pwd)
version=$(git -C "$here" describe --tags --always --dirty 2>/dev/null || echo dev)
work=$(mktemp -d)
trap 'rm -rf "$work"' EXIT

sh "$here/audio/build_codec.sh" "$deps/opus" "$work/codec.a" nanoos > "$work/codec.log" 2>&1 ||
    { tail -20 "$work/codec.log"; exit 1; }

N31_USB_PROFILE=dualsense N31_POLL_MODE=3 N31_FAST_UART=1 \
N31_SPEAKER_CODEC="$work/codec.a" N31_OPUS_INCLUDE="$deps/opus/include" \
N31_DS5_LIGHTBAR_RGB=B60000 N31_AFH_ASSESSMENT=0 N31_UNBONDED_WAKE=1 N31_INPUT_STATS=0 \
N31_GUI_FONT="$deps/fonts/NotoSansSC-Regular.otf" N31_GUI_FONT_BOLD="$deps/fonts/NotoSansSC-Bold.otf" \
N31_ELF_OUT="$out/kernel.elf" \
    sh "$here/n31/build.sh" "$deps/tinyusb" "$deps/NanoOS" "$work/kernel" > "$work/kernel.log" 2>&1 ||
    { tail -20 "$work/kernel.log"; exit 1; }

PATH="${LAUNCHER_GCC:+$LAUNCHER_GCC:}$PATH" sh "$here/loader/build.sh" "$deps/NanoApps" "$work/launcher.zip" \
    > "$work/launcher.log" 2>&1 || { tail -20 "$work/launcher.log"; exit 1; }

package="NanoDS5-$version"
mkdir -p "$work/$package/Apps/NanoDS5"
cp "$work/kernel/n31-ds5.bin" "$work/$package/Apps/NanoDS5/kernel.bin"
(cd "$work/$package/Apps" && unzip -q "$work/launcher.zip")
rm -f "$out/$package.zip"
if command -v zip >/dev/null 2>&1; then
    (cd "$work/$package" && zip -qrX "$out/$package.zip" Apps)
else
    python3 - "$work/$package" "$out/$package.zip" <<'PY'
import sys, zipfile
from pathlib import Path
root, out = Path(sys.argv[1]), sys.argv[2]
with zipfile.ZipFile(out, "w", zipfile.ZIP_DEFLATED) as zf:
    for p in sorted((root / "Apps").rglob("*")):
        if p.is_file():
            zf.write(p, p.relative_to(root).as_posix())
PY
fi
if command -v shasum >/dev/null 2>&1; then
    (cd "$work/$package" && shasum -a 256 Apps/NanoDS5/kernel.bin Apps/NanoDS5.nanoapp/*) > "$out/$package.sha256"
else
    (cd "$work/$package" && sha256sum Apps/NanoDS5/kernel.bin Apps/NanoDS5.nanoapp/*) > "$out/$package.sha256"
fi
echo "$out/$package.zip"
