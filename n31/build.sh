#!/bin/sh
# Cross-link the standalone NanoDS5 kernel. All intermediate files are private.
set -eu
tiny=$(cd "${1:?TinyUSB 0.19.0 checkout}/src" && pwd)
nano=$(cd "${2:?NanoOS checkout}" && pwd)
here=$(cd "$(dirname "$0")" && pwd)
out=${3:-"$here/../dist"}
mkdir -p "$out"
work=$(mktemp -d)
trap 'rm -rf "$work"' EXIT

profile=${N31_USB_PROFILE:-dualsense}
case "$profile" in
    dualsense) ;;
    *) echo "Unknown standalone USB profile: $profile (only dualsense is supported)" >&2; exit 2 ;;
esac
case ${N31_POLL_MODE:-3} in 0|1|2|3) ;; *) echo "Invalid N31_POLL_MODE" >&2; exit 2 ;; esac
case ${N31_INPUT_STATS:-0} in 0|1) ;; *) echo "Invalid N31_INPUT_STATS" >&2; exit 2 ;; esac
case ${N31_AFH_ASSESSMENT:-controller} in controller|0|1) ;; *) echo "Expected N31_AFH_ASSESSMENT=controller, 0 or 1" >&2; exit 2 ;; esac
case ${N31_FAST_UART:-0} in 0|1) ;; *) echo "Invalid N31_FAST_UART" >&2; exit 2 ;; esac
case ${N31_UNBONDED_WAKE:-0} in 0|1) ;; *) echo "N31_UNBONDED_WAKE must be 0 or 1" >&2; exit 2 ;; esac
case ${N31_AUTO_DISCOVER:-0} in 0|1) ;; *) echo "N31_AUTO_DISCOVER must be 0 or 1" >&2; exit 2 ;; esac

driver="$tiny/portable/synopsys/dwc2"
cp "$driver/dcd_dwc2.c" "$driver/dwc2_common.c" "$driver/dwc2_type.h" "$work/"
# Add the N31 platform selector in the private build tree only.
sed '/^#if defined(TUP_USBIP_DWC2_STM32)/c\
#if defined(BRIDGE_N31)\
  #include "dwc2_n31.h"\
#elif defined(TUP_USBIP_DWC2_STM32)
' "$driver/dwc2_common.h" > "$work/dwc2_common.h"
(cd "$work" && patch -s -p1 < "$here/dwc2_tx.patch" && patch -s -F0 -p1 < "$here/dwc2_iso_out.patch")

cc=arm-none-eabi-gcc
arch="-mcpu=cortex-a5 -mthumb -mfloat-abi=soft -mno-unaligned-access"
revision=$(git -C "$here" describe --always --abbrev=12 --match '' --dirty 2>/dev/null || echo dev)
profile_flags="-DN31_STANDALONE_DS5 -DN31_POLL_MODE=${N31_POLL_MODE:-3} -DN31_PANEL_PEER -DN31_AUTO_PEER"
profile_flags="$profile_flags -DN31_GUI -DTOUCH_DIAG=0 -DTOUCH_DRAIN_MOVES_ONLY -DDRAIN_MAX=4u"
if [ "${N31_INPUT_STATS:-0}" = 1 ]; then profile_flags="$profile_flags -DN31_INPUT_STATS"; fi
if [ "${N31_AFH_ASSESSMENT:-controller}" != controller ]; then
    profile_flags="$profile_flags -DN31_AFH_ASSESSMENT=$N31_AFH_ASSESSMENT"
fi
if [ "${N31_FAST_UART:-0}" = 1 ]; then profile_flags="$profile_flags -DN31_FAST_UART"; fi
if [ "${N31_UNBONDED_WAKE:-0}" = 1 ]; then profile_flags="$profile_flags -DN31_UNBONDED_WAKE"; fi
if [ "${N31_AUTO_DISCOVER:-0}" = 1 ]; then profile_flags="$profile_flags -DN31_AUTO_DISCOVER"; fi

cp "$nano/src/touch.c" "$work/touch.c"
(cd "$work" && patch -s -p1 < "$here/touch.patch")
python3 "$here/ui_font.py" "${N31_GUI_FONT:?N31_GUI_FONT: body font, e.g. NotoSansSC-Regular.otf}" \
    "${N31_GUI_FONT_BOLD:?N31_GUI_FONT_BOLD: title font, e.g. NotoSansSC-Bold.otf}" \
    "$work/ui_font.h" "$here/ui.c"
# The glyphs need room beyond upstream's 256 KiB bound on code and data.
sed 's/ASSERT(\. <= 0x08040000, "code\/data past 0x08040000")/ASSERT(. <= 0x08080000, "code\/data past 0x08080000")/' \
    "$nano/kernel.ld" > "$work/kernel.ld"
grep -q 0x08080000 "$work/kernel.ld"
linker_script="$work/kernel.ld"

cp "$nano/src/input.c" "$work/input.c"
(cd "$work" && patch -s -p1 < "$here/home_poll.patch")
cp "$nano/src/bt.c" "$work/bt.c"
cp "$nano/src/report.h" "$work/report.h"
(cd "$work" && patch -s -p1 < "$here/nanoos_bt.patch")
cp "$tiny/class/hid/hid_device.c" "$tiny/device/usbd_control.c" "$work/"
(cd "$work" && patch -s -p1 < "$here/tinyusb_hid.patch")

codec_flags=
codec_source=
codec_switch=
codec_archive=
codec_wrap=
opus_headers=
if [ -n "${N31_SPEAKER_CODEC:-}" ]; then
    test "${N31_FAST_UART:-0}" = 1 || {
        echo "Speaker streaming needs the fast-UART build" >&2; exit 2;
    }
    (cd "$work" && patch -s -F0 -p1 < "$here/dwc2_mic.patch")
    codec_archive=$N31_SPEAKER_CODEC
    test -f "$codec_archive"
    opus_headers=${N31_OPUS_INCLUDE:?include directory from the pinned Opus checkout}
    test -f "$opus_headers/opus.h"
    codec_flags=-DN31_SPEAKER
    codec_source="$here/speaker.c"
    codec_switch="$here/codec_switch.S"
    for hook in $(awk '/^CHECKPOINT / {print $2}' "$codec_switch") memcpy memset memmove abort __chk_fail __stack_chk_fail; do
        codec_wrap="$codec_wrap -Wl,--wrap=$hook"
    done
fi

rgb=${N31_DS5_LIGHTBAR_RGB:-}
if [ -n "$rgb" ]; then
    case "$rgb" in
        *[!a-fA-F0-9]*) echo "Invalid lightbar RGB" >&2; exit 2 ;;
    esac
    if [ "${#rgb}" -ne 6 ]; then
        echo "Lightbar colour needs six RGB digits" >&2
        exit 2
    fi
    echo "#define DS5_TEST_RGB 0x${rgb}u" > "$work/lightbar_config.h"
else
    : > "$work/lightbar_config.h"
fi
printf '#define N31_BUILD_VERSION "nanoos-%s"\n' "$revision" >> "$work/lightbar_config.h"

N31_BCM_HCD= python3 "$here/../bluetooth/local_config.py" "$work"
cat > "$work/bt_target.c" <<'EOF'
#include <stdint.h>
#include "local_config.h"
#include "bt.c"
EOF

for src in "$here/kernel_memcpy.c" "$nano/src/asset.c" ${codec_source:+"$codec_source"} ${codec_switch:+"$codec_switch"} \
    "$here/bridge.c" "$here/ds5_usb.c" "$here/ds5_link.c" "$here/stack_switch.S" "$here/playback_usb.c" \
    "$work/dcd_dwc2.c" "$work/dwc2_common.c" \
    "$tiny/tusb.c" "$tiny/common/tusb_fifo.c" "$tiny/device/usbd.c" "$work/usbd_control.c" "$work/hid_device.c" \
    "$nano/src/startup.s" "$nano/src/mmu.c" "$nano/src/usb.c" "$nano/src/timer.c" \
    "$work/input.c" "$nano/src/lcd.c" "$nano/src/fmt.c" "$nano/src/font.c" "$nano/src/reset.c" \
    "$work/bt_target.c" "$nano/src/libc_shim.c" \
    "$work/touch.c" "$nano/src/spi.c" "$here/ui.c" "$here/ui_kernel.c" "$here/power.c"; do
    optimization=-Os
    if [ "$src" = "$here/speaker.c" ]; then optimization=-O3; fi
    if [ "$src" = "$here/ui.c" ]; then optimization=-O2; fi
    copy_flags=
    if [ "$src" = "$nano/src/libc_shim.c" ]; then
        copy_flags=-Dmemcpy=n31_memcpy_bytes
    fi
    "$cc" $arch "$optimization" $copy_flags -ffreestanding -fno-builtin -fno-common -fno-pic \
        -ffunction-sections -fdata-sections -DBRIDGE_N31 $profile_flags $codec_flags ${opus_headers:+-I"$opus_headers"} \
        -I"$here" -I"$work" -include "$work/lightbar_config.h" -I"$here/../bluetooth" \
        -I"$tiny" -I"$tiny/device" -I"$tiny/class/hid" -I"$nano/src" \
        -c "$src" -o "$work/$(basename "${src%.*}").o"
done

"$cc" $arch -nostdlib -Wl,--gc-sections,--build-id=none,--no-undefined \
    -T "$linker_script" $codec_wrap "$work"/*.o ${codec_archive:+"$codec_archive"} -lm -lc -lgcc -o "$work/bridge.elf"
arm-none-eabi-objcopy -O binary "$work/bridge.elf" "$work/bridge.bin"
arm-none-eabi-size "$work/bridge.elf"
cp "$work/bridge.bin" "$out/n31-ds5.bin"
if [ -n "${N31_ELF_OUT:-}" ]; then cp "$work/bridge.elf" "$N31_ELF_OUT"; fi
