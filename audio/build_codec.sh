#!/bin/sh
# Build the NanoOS audio codec archive and verify its wire frame sizes on host + ARM model.
set -eu
here=$(cd "$(dirname "$0")" && pwd)
src=$(cd "${1:?pinned DS5Dongle lib/opus checkout}" && pwd)
dest=${2:?output archive}
target=${3:-nanoos}
case "$target" in nanoos) ;; *) echo "Unknown target: $target (only nanoos is supported)" >&2; exit 2 ;; esac
test "$(git -C "$src" rev-parse HEAD)" = 2d862ea14b233e5a3f3afaf74d96050691af3cd5
work=$(mktemp -d)
trap 'rm -rf "$work"' EXIT
headers=$(arm-none-eabi-gcc -print-sysroot)/include
test -f "$headers/string.h"
set -- -DCMAKE_BUILD_TYPE=Release -DOPUS_FIXED_POINT=ON -DOPUS_DISABLE_INTRINSICS=ON -DOPUS_ENABLE_FLOAT_API=OFF
cmake -S "$src" -B "$work/host" "$@"
cmake --build "$work/host" --target opus --parallel 6
cc -Wall -Wextra -Werror -I"$src/include" "$here/codec.c" "$here/test_codec.c" \
    "$work/host/libopus.a" -lm -o "$work/test"
"$work/test"
cc -Wall -Wextra -Werror -I"$src/include" "$here/codec.c" "$here/test_stream.c" \
    "$work/host/libopus.a" -lm -o "$work/test_stream"
"$work/test_stream"

arm_src="$work/opus-nanoos"
mkdir "$arm_src"
git -C "$src" archive --format=tar --output="$work/opus.tar" HEAD
tar -xf "$work/opus.tar" -C "$arm_src"
(cd "$arm_src" && patch -s -p1 < "$here/../n31/opus_schedule.patch")
arch="-mcpu=cortex-a5 -mthumb -mfloat-abi=soft -mword-relocations"
flags="$arch -ffunction-sections -fdata-sections -fno-jump-tables -DOVERRIDE_celt_fatal"
cmake -S "$arm_src" -B "$work/arm" "$@" -DCMAKE_BUILD_TYPE=MinSizeRel \
    -DCMAKE_SYSTEM_NAME=Generic -DCMAKE_SYSTEM_PROCESSOR=arm \
    -DCMAKE_C_COMPILER=arm-none-eabi-gcc -DCMAKE_TRY_COMPILE_TARGET_TYPE=STATIC_LIBRARY \
    "-DCMAKE_C_FLAGS=$flags"
cmake --build "$work/arm" --target opus --parallel 6
arm-none-eabi-gcc $flags -Os -I"$src/include" -c "$here/codec.c" -o "$work/codec.o"
cp "$work/arm/libopus.a" "$work/combined.a"
arm-none-eabi-ar rcs "$work/combined.a" "$work/codec.o"
# Only the library self-test runs jobs synchronously. The standalone
# firmware supplies its real cooperative checkpoint when linking the archive.
checkpoint_object="$work/test_checkpoint.o"
printf '%s\n' 'void n31_codec_checkpoint(void) {}' | arm-none-eabi-gcc $arch -x c -c -o "$checkpoint_object" -
arm-none-eabi-gcc $arch -nostartfiles --specs=nosys.specs \
    -Wl,--gc-sections,-Ttext=0x10000,-e,ds5_speaker_init,-u,ds5_speaker_encode \
    -Wl,-u,ds5_mic_init,-u,ds5_mic_decode,-u,opus_encoder_get_size,-u,opus_decoder_get_size \
    "$work/combined.a" "$checkpoint_object" -lm -o "$work/codec.elf"
if [ "$(uname -s)" = Darwin ]; then
    ref="$work/reference.dylib"
    cc -dynamiclib "$here/codec.c" -I"$src/include" \
        -Xlinker -force_load -Xlinker "$work/host/libopus.a" -o "$ref"
else
    ref="$work/reference.dll"
    cc -shared "$here/codec.c" -I"$src/include" \
        -Wl,--whole-archive "$work/host/libopus.a" -Wl,--no-whole-archive -lm -o "$ref"
fi
python3 "$here/test_retail_codec.py" "$work/codec.elf" "$ref"
mkdir -p "$(dirname "$dest")"
cp "$work/combined.a" "$dest"
