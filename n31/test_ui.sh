#!/bin/sh
# Host test of the settings screen: bakes the glyphs, builds ui.c with
# test_ui.c and renders every page to PNG.
# Usage: sh n31/test_ui.sh OUTPUT_DIR [BODY_FONT TITLE_FONT]
# (default: $N31_GUI_FONT and $N31_GUI_FONT_BOLD)
set -eu
here=$(cd "$(dirname "$0")" && pwd)
out=${1:?output directory}
font=${2:-${N31_GUI_FONT:?body font}}
bold=${3:-${N31_GUI_FONT_BOLD:?title font}}
mkdir -p "$out"
work=$(mktemp -d)
trap 'rm -rf "$work"' EXIT
python3 "$here/ui_font.py" "$font" "$bold" "$work/ui_font.h" "$here/ui.c"
cc -std=c11 -O1 -g -DUI_TEST -Wall -Wextra -Werror -Wno-unused-function -I"$work" -I"$here" \
    "$here/ui.c" "$here/test_ui.c" -o "$work/test_ui"
"$work/test_ui" "$out"
python3 - "$out" <<'PY'
import sys
from pathlib import Path
from PIL import Image
for ppm in sorted(Path(sys.argv[1]).glob("*.ppm")):
    Image.open(ppm).save(ppm.with_suffix(".png"))
    ppm.unlink()
PY
