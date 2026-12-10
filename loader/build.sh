#!/bin/sh
# Build the NanoOS home-screen launcher as a standalone NanoApps package.
# Usage: sh loader/build.sh /path/to/NanoApps output.zip
set -eu
here=$(cd "$(dirname "$0")" && pwd)
sdk=$(cd "${1:?NanoApps checkout}" && pwd)
out=${2:?output ZIP path}
case "$out" in /*) ;; *) out="$(pwd)/$out" ;; esac
work=$(mktemp -d)
trap 'rm -rf "$work"' EXIT
git -C "$sdk" archive --format=tar --output="$work/sdk.tar" HEAD sdk tools
tar -xf "$work/sdk.tar" -C "$work"
mv "$work/tools/dependencies" "$work/archived-dependencies"
if [ "$(uname -s)" = Darwin ] || [ "$(uname -s)" = Linux ]; then
    ln -s "$sdk/tools/dependencies" "$work/tools/dependencies"
else
    cp -r "$sdk/tools/dependencies" "$work/tools/dependencies"
fi
app="$work/apps/nanoosboot"
mkdir -p "$app" "$(dirname "$out")"
cp "$here/Makefile" "$here/Info.plist" "$here/nanoosboot.c" "$here/gui_import.h" "$here/quiesce.c" "$here/takeover.S" "$app/"
cp "$here/../n31/gui_store.h" "$app/"
make -s -C "$app"
arm-none-eabi-objdump -d "$app/build/nanoosboot.reloc.elf" > "${out%.zip}.lst"
PYTHONPATH="$work/tools" python3 - "$out" <<'PY'
from pathlib import Path
import sys
from package_app import package_app
package_app("nanoosboot", Path(sys.argv[1]))
PY
