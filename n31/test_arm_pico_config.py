"""Compare NanoOS live USB settings to the pinned Pico v5 normalizer."""
import argparse
import ctypes
from pathlib import Path
import random
from struct import pack
import subprocess
from tempfile import TemporaryDirectory

from test_arm_mouse import USBHost
from test_arm_transport import Board, SCRATCH, connect_peer, negotiate, reassemble, sealed


PIN = "5ecd384bff9e411a633fb8a93793be1ef8c44dad"


def reference(repo, tmp):
    def source(name):
        return subprocess.check_output(["git", "-C", repo, "show", f"{PIN}:src/{name}"], text=True)

    config = source("config.cpp")
    types = source("config.h")
    wire = types[types.index("struct __attribute__((packed)) Config_body"):types.index("static_assert(sizeof(Config_body)")]
    validation = config[config.index("void config_valid()"):config.index("void button_remap_valid() {")]
    prefix = config[config.index("    const uint8_t prev_sleep_on_dock", config.index("void set_config(const uint8_t")):]
    prefix = prefix[:prefix.index("    config_valid();")] + "    config_valid();"
    # Only board-specific capability here: the nano has no external status pin.
    (tmp / "touchpad_mouse.h").write_text(source("touchpad_mouse.h"))
    (tmp / "status_gpio.h").write_text(source("status_gpio.h"))
    (tmp / "reference.cpp").write_text("""
#include <cmath>
#include <cstring>
#include "touchpad_mouse.h"
#include "status_gpio.h"
#define printf(...) ((void)0)
""" + wire + """
constexpr unsigned CONFIG_MAGIC=0x66ccff00, CONFIG_VERSION=5;
static struct { unsigned magic=CONFIG_MAGIC, size=sizeof(Config_body); Config_body body; } config;
static_assert(sizeof(Config_body)==31);
static bool load_old_config(){return false;}
bool status_gpio_pin_valid(uint8_t pin){return pin==STATUS_GPIO_DISABLED;}
static void button_remap_valid(){}
static void shortcut_valid(){}
""" + validation + """
extern "C" void update(uint8_t *body, const uint8_t *new_config, uint16_t len){
    memcpy(&config.body,body,sizeof(config.body));
""" + prefix + """
    memcpy(body,&config.body,sizeof(config.body));
}
""")
    lib = tmp / "cfg.so"
    subprocess.run(["c++", "-std=c++20", "-shared", "-fPIC", str(tmp / "reference.cpp"), "-o", str(lib)], check=True)
    return ctypes.CDLL(str(lib)).update


def replay(elf, speed, normalize):
    b = Board(elf)
    usb = USBHost(b, speed)
    usb.enumerate()
    negotiate(b, 15, 0, 0)
    connect_peer(b)
    usb.tick(1)
    usb.tick(251)
    usb.enumerate()
    initial = usb.control(0xa1, 1, 0x3f7, 0, 32)
    assert initial[0] == 0xf7 and len(initial) == 32
    expected = ctypes.create_string_buffer(initial[1:], 31)
    count = 0

    def write(update, *, drain=True):
        nonlocal count
        normalize(expected, bytes(update), len(update))
        payload = b"\x01" + bytes(update)
        if count % 2:
            usb.control(0x41, 2, 0xf6, 4, len(payload), payload)
            actual = usb.control(0xa1, 1, 0x3f7, 0, 32)[1:]
        else:
            usb.control(0x21, 9, 0x3f6, 0, len(payload)+1, b"\xf6"+payload)
            actual = usb.control(0xc1, 1, 0xf7, 4, 31)
        assert actual == expected.raw, (count, actual.hex(), expected.raw.hex())
        count += 1
        # Drain radio-side settings updates after checking the control reply.
        # The sender returns immediately. Packet contents are tested separately.
        while drain and b.run("ds5_link_room") < 8:
            b.run("ds5_link_service", count, SCRATCH+513)

    b.cpu.mem_write(SCRATCH+512, b"\x70\x47")
    src = bytearray(initial[1:])
    src[10], src[18] = 99, 7
    write(src, drain=False)
    # Verify the applied setting in the actual outbound HID transaction.
    b.fifo_space = 2048
    wire = b.service() + b.service()
    b.give_credit(2)
    wire += b.service() + b.service()
    b.give_credit(2)
    report = reassemble(wire, 79)
    assert report == sealed(report[:-4])
    assert report[5] & 0x40 and report[40] >> 4 == 7
    for bits in (0, 0x3f7fffff, 0x3f800000, 0x3fffffff, 0x40000000, 0x40000001,
                 0x7f800000, 0x7fc00001, 0xff800000):
        write(b"\x05" + pack("<I", bits))
    rng = random.Random(0x50f6)
    for index in range(5,31):
        for value in (0, 1, 2, 3, 7, 10, 16, 20, 60, 127, 128, 255):
            partial = bytearray(expected.raw[:index+1])
            partial[index] = value
            write(partial)
    write(b"")
    for length in range(1,42):
        write(b"\x05" + rng.randbytes(length-1))
    write(b"\x04")  # legacy version must restore all v5 defaults
    usb.control(0x21, 9, 0x3f6, 0, 2, b"\xf6\x03")
    usb.tick(300)
    usb.tick(550)
    usb.enumerate()
    assert usb.opened[0x83][6] == (5 if speed else 2)  # 500 Hz on HS and FS
    print(f"{'HS' if speed else 'FS'}: {count} HID/vendor writes matched Pico v5; trigger 7 and 500 Hz applied")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("elf")
    parser.add_argument("pico_repo", type=Path)
    args = parser.parse_args()
    with TemporaryDirectory() as tmp:
        norm = reference(args.pico_repo, Path(tmp))
        for speed in (0, 2):
            replay(args.elf, speed, norm)
