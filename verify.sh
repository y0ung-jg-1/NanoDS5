#!/bin/sh
# Usage: sh verify.sh /path/to/tinyusb-0.19.0 /path/to/NanoOS
set -eu
tiny=$(cd "${1:?TinyUSB checkout required}/src" && pwd)
nano=$(cd "${2:?NanoOS checkout required}/src" && pwd)
cd "$(dirname "$0")"
here=$(pwd)
bin=$(mktemp -d)
trap 'rm -rf "$bin"' EXIT

cc -std=c11 -Wall -Wextra -Werror -Ibluetooth bluetooth/test_panel.c -o "$bin/test_panel"
"$bin/test_panel"
cc -std=c11 -Wall -Wextra -Werror -Ibluetooth bluetooth/test_report.c -o "$bin/test_report"
"$bin/test_report"
cc -std=c11 -Wall -Wextra -Werror -In31 -I"$nano" n31/test_power.c n31/power.c -o "$bin/test_power"
"$bin/test_power"
cc -std=c11 -Wall -Wextra -Werror -Iloader -In31 loader/test_gui_import.c -o "$bin/test_gui_import"
"$bin/test_gui_import"

cp "$tiny/class/hid/hid_device.c" "$tiny/device/usbd_control.c" "$bin/"
(cd "$bin" && patch -s -p1 < "$here/n31/tinyusb_hid.patch")
verify_native() {
    mode=$1
    shift
    cc -std=c11 -Wall -Wextra -Wno-unused-parameter "$@" -DN31_STANDALONE_DS5 -DDS5_TEST_RGB=0xb60000 -DN31_POLL_MODE=$mode \
       -In31 -Ibluetooth -I"$tiny" -I"$tiny/class/hid" -I"$tiny/device" -I"$nano" \
       test_usb.c n31/ds5_usb.c n31/ds5_link.c n31/playback_usb.c "$tiny/tusb.c" "$tiny/common/tusb_fifo.c" \
       "$tiny/device/usbd.c" "$bin/usbd_control.c" "$bin/hid_device.c" -lz -lm -o "$bin/test_ds5"
    "$bin/test_ds5" FS
    "$bin/test_ds5" HS
}
for mode in 0 1 2 3; do
    verify_native "$mode"
    verify_native "$mode" -DN31_SPEAKER
done
