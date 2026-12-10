"""Compare the Pico shortcut engine with the Nano's actual BT and USB paths."""

import argparse
import ast
import ctypes as C
import random
import runpy
import subprocess
import tempfile
from pathlib import Path
from struct import pack

from test_arm_dock import DISCONNECT
from test_arm_host_wake import reenumerate
from test_arm_mouse import USBHost
from test_arm_transport import Board, connect_peer, negotiate, sealed

PIN = "5ecd384bff9e411a633fb8a93793be1ef8c44dad"
EMPTY = bytes([255, 255, 0, 0, 0, 0, 0])


def oracle(repo, directory):
    def source(name):
        return subprocess.check_output(
            ["git", "-C", repo, "show", f"{PIN}:{name}"], text=True
        )

    for name in ("button_shortcut.cpp", "button_shortcut.h", "usb_descriptors.h"):
        (directory / name).write_text(source("src/" + name))
    tool_path = directory / "config_tool.py"
    tool_path.write_text(source("tools/config_tool.py"))
    companion = runpy.run_path(str(tool_path))
    # The upstream fixture models only the clock, button bits and endpoint calls.
    tree = ast.parse(source("tests/test_hold.py"))
    platform = next(
        n.value
        for n in ast.walk(tree)
        if isinstance(n, ast.Constant)
        and isinstance(n.value, str)
        and n.value.startswith("#pragma once")
    )
    (directory / "platform.h").write_text(platform)
    (directory / "pico").mkdir()
    for n in (
        "bt.h",
        "button_utils.h",
        "config.h",
        "utils.h",
        "usb.h",
        "tusb.h",
        "wake.h",
        "pico/time.h",
    ):
        (directory / n).write_text('#include "platform.h"\n')
    (directory / "oracle.cpp").write_text("""
#include "platform.h"
extern "C" {
void configure(const uint8_t *p) {
    memcpy(config.shortcuts,p,sizeof(config.shortcuts));
    button_shortcut_reset(); button_shortcut_task();
}
bool valid(const uint8_t *p) {
    ButtonShortcut slot; memcpy(&slot,p,sizeof(slot)); return shortcut_slot_valid(slot);
}
void sample(uint32_t t,uint32_t buttons,const uint8_t *axes) {
    now=t; USBGetStateData r{buttons,axes[0],axes[1],axes[2],axes[3]}; button_shortcut_tick(r);
}
void task(uint32_t t) { now=t; button_shortcut_task(); }
void learn() { button_shortcut_start_learning(); button_shortcut_task(); }
void output(uint8_t *p) { p[0]=mods;p[1]=0;memcpy(p+2,keys,6);memcpy(p+8,&consumer_usage,2); }
}
""")
    lib = directory / "oracle.so"
    subprocess.run(
        [
            "c++",
            "-std=c++17",
            "-DENABLE_WAKE_HID",
            "-shared",
            "-fPIC",
            "-I",
            str(directory),
            str(directory / "button_shortcut.cpp"),
            str(directory / "oracle.cpp"),
            "-o",
            str(lib),
        ],
        check=True,
    )
    ref = C.CDLL(str(lib))
    ref.valid.restype = C.c_bool
    return ref, companion


def replay(elf, speed, edge, ref, companion):
    b = Board(elf)
    usb = USBHost(b, speed)
    usb.enumerate()
    negotiate(b, 15, 0, 0)
    connect_peer(b, edge=edge)
    usb.tick(1)
    usb.tick(251)
    usb.enumerate()
    n = usb.control(0xC1, 1, 0xFB, 4, 63)
    assert n == EMPTY * 9
    settings = bytearray(usb.control(0xC1, 1, 0xF7, 4, 31))
    settings[14] = 1
    settings[25] = int(edge)
    usb.control(0x41, 2, 0xF6, 4, 32, b"\x01" + settings)
    reenumerate(usb, 300)
    cfg = usb.control(0x80, 6, 0x0200, 0, 400)
    assert cfg[4] == 7 and not cfg[7] & 0x20
    media = usb.control(0x81, 6, 0x2200, 5, 128)
    assert len(media) > 25 if edge else len(media) == 25
    assert media[:25] == bytes.fromhex(
        "05 0c 09 01 a1 01 85 01 15 00 26 ff 02 19 00 2a ff 02 75 10 95 01 81 00 c0"
    )
    assert usb.control(0x81, 6, 0x2200, 6, 128)[0:4] == bytes([5, 1, 9, 6])
    assert b"\x85\xfb\x09\x3c" in usb.control(0x81, 6, 0x2200, 0, 512)
    rng = random.Random(12)
    for trial in range(100):
        rows = []
        for i in range(9):
            a = rng.randrange(39)
            second = rng.choice([253, 254, rng.randrange(39)])
            rows.append(
                bytes(
                    [
                        a,
                        second,
                        rng.randrange(4),
                        rng.randrange(256),
                        rng.choice([0, 1, 2, 4, 5, 114, 116]),
                        42,
                        rng.randrange(8),
                    ]
                )
            )
        raw = b"".join(rows)
        transfer = b"\xfb" + raw if trial % 2 else raw
        usb.control(0x21, 9, 0x3FB, 0, len(transfer), transfer)
        expected = []
        for row in rows:
            expected.append(
                (row[:3] + (bytes(3) if row[2] == 1 else row[3:5] + b"\x00") + row[6:])
                if ref.valid(row)
                else EMPTY
            )
        assert usb.control(0xC1, 1, 0xFB, 4, 63) == b"".join(expected)
    # First button slot owns Ctrl+C while both shoulders are down, then retains
    # Ctrl while L1 is held. Other slots exercise chord claims and double taps.
    rows = [
        bytes([12, 13, 0, 1, 6, 0, 4]),
        bytes([8, 253, 0, 2, 5, 0, 2]),
        bytes([11, 253, 0, 0, 4, 0, 0]),
        bytes([11, 254, 0, 0, 7, 0, 0]),
        bytes([20, 28, 2, 0xE9, 0, 0, 0]),
        bytes([20, 253, 2, 0xE2, 0, 0, 0]),
        bytes([34, 253, 2, 0xCD, 0, 0, 0]),
        bytes([10, 253, 0, 0, 8, 0, 0]),
        EMPTY,
    ]
    raw = b"".join(rows)
    usb.control(0x41, 2, 0xFB, 4, 63, raw)
    usb.control(0x41, 2, 0xFB, 4, 3, raw[:3])
    assert usb.control(0xA1, 1, 0x3FB, 0, 64) == b"\xfb" + raw
    ref.configure(raw)
    output = C.create_string_buffer(10)

    def check(t):
        # Read only the emulated host. Mouse packets may share the media EP.
        for ep in (0x85, 0x86):
            for _ in range(4):
                if ep not in usb.armed:
                    break
                usb.complete(ep)
        got = (
            usb.control(0xA1, 1, 0x0100, 6, 8) + usb.control(0xA1, 1, 0x0101, 5, 3)[1:]
        )
        ref.output(output)
        assert got == output.raw, (t, got.hex(), output.raw.hex())

    def input_(t, buttons=(), axes=bytes([128] * 4)):
        usb.tick(t)
        ref.task(t)
        mask = sum(1 << v for v in buttons)
        body = bytearray(75)
        body[:7] = bytes([0xA1, 0x31, 1]) + axes
        body[10] = 8
        body[35] = body[39] = 128
        for btn in buttons:
            if btn < 8:
                body[10] = (body[10] & 0xF0) | btn
            else:
                bit = btn - 4 + int(btn >= 23)
                body[10 + bit // 8] |= 1 << (bit % 8)
        b.l2cap(0x42, sealed(body))
        ref.sample(t, mask, axes)
        check(t)

    t = 1000
    for buttons, ly in [
        ([], 128),
        ([12], 128),
        ([12, 13], 128),
        ([12, 8], 128),
        ([12, 8, 13], 128),
        ([], 128),
        ([20], 128),
        ([20], 55),
        ([20], 48),
        ([20], 68),
        ([20], 73),
        ([20], 41),
        ([], 128),
        ([20], 128),
        ([], 128),
        ([11], 128),
        ([], 128),
        ([11], 128),
        ([], 128),
        ([10], 128),
        ([], 128),
    ]:
        input_(t, buttons, bytes([128, ly, 128, 128]))
        t += 40
    input_(t, [11])
    input_(t + 1)
    input_(t + 251)
    input_(t + 282)
    # The five-second learning window accepts real input but suppresses actions.
    t += 300
    usb.tick(t)
    ref.task(t)
    usb.control(0x21, 9, 0x03F6, 0, 3, bytes([0xF6, 5, 1]))
    ref.learn()
    input_(t + 4999, [10])
    input_(t + 5000, [10])
    input_(t + 5031)

    # Use the upstream CLI parser and its actual USB feature-report helpers.
    class FirmwareHID:
        def get_feature_report(self, report, length):
            return usb.control(0xA1, 1, 0x0300 | report, 0, length)

        def send_feature_report(self, data):
            usb.control(0x21, 9, 0x0300 | data[0], 0, len(data), data)
            return len(data)

    dev = FirmwareHID()

    def configure_cli(assignments):
        rows = bytearray(EMPTY * 9)
        for assignment in assignments:
            slot, value = companion["parse_shortcut_assignment"](assignment)
            companion["pack_shortcut"](rows, slot, value)
        assert companion["write_shortcuts"](dev, rows, save=False) == rows
        ref.configure(bytes(rows))

    t += 5060
    configure_cli(["1=Triangle+Square*2:Ctrl+C", "2=Square+Triangle:Alt+Tab"])
    # Press in opposite orders on the two taps and cross the single timeout.
    for buttons in ([8], [8, 11], [], [11], [8, 11], [], [], [8, 11], []):
        input_(t, buttons)
        t += 40
    input_(t + 251)
    input_(t + 282)
    t += 320
    names = (
        "LeftStickUp",
        "LeftStickDown",
        "LeftStickLeft",
        "LeftStickRight",
        "RightStickUp",
        "RightStickDown",
        "RightStickLeft",
        "RightStickRight",
    )
    configure_cli(
        [f"{i + 1}={name}@hold:{chr(65 + i)}" for i, name in enumerate(names)]
    )
    for direction, axis in enumerate((1, 1, 0, 0, 3, 3, 2, 2)):
        for distance in (79, 80, 56, 55, 0):
            axes = bytearray([128] * 4)
            axes[axis] += distance if direction % 2 else -distance
            input_(t, axes=bytes(axes))
            t += 2
    # Over six held keys produce boot keyboard ErrorRollOver and recover.
    raw = b"".join(bytes([i + 8, 253, 0, 1, i + 4, 0, 2]) for i in range(7)) + EMPTY * 2
    usb.control(0x41, 2, 0xFB, 4, 63, raw)
    ref.configure(raw)
    t += 5100
    for keys in (range(8, 14), range(8, 15), range(9, 15), ()):
        input_(t, keys)
        t += 10

    # Failed transfers retry without forgetting either the press or release.
    def fail(ep):
        usb.armed.pop(ep)
        usb.event(7, pack("<BBxxI", ep, 1, 0))

    for bits, key in (([8], 4), ([], 0)):
        body = bytearray(75)
        body[:7] = bytes([0xA1, 0x31, 1, 128, 128, 128, 128])
        body[10] = 8 + (16 if bits else 0)
        body[35] = body[39] = 128
        b.l2cap(0x42, sealed(body))
        fail(0x86)
        usb.tick(t)
        t += 1
        assert usb.complete(0x86)[2] == key
    # Reconfiguration while an old held-key press is queued. The host must
    # see all keys up between the accepted old Ctrl+A and the new Alt+B.
    body[10] = 0x18
    b.l2cap(0x42, sealed(body))
    raw = bytes([8, 253, 0, 4, 5, 0, 2]) + EMPTY * 8
    usb.control(0x41, 2, 0xFB, 4, 63, raw)
    b.l2cap(0x42, sealed(body))
    assert usb.complete(0x86) == bytes([1, 0, 4, 0, 0, 0, 0, 0])
    assert usb.complete(0x86) == bytes(8)
    assert usb.complete(0x86) == bytes([4, 0, 5, 0, 0, 0, 0, 0])
    usb.event(4, b"")
    usb.tick(t + 10)
    assert 0x86 not in usb.armed
    usb.event(5, b"")
    usb.tick(t + 11)
    assert usb.complete(0x86) == bytes(8)
    # Deliberately leave the media endpoint busy, then fail the release.
    # USB acknowledgements alone must eventually clear the volume usage.
    raw = bytes([11, 253, 2, 0xE9, 0, 0, 0]) + EMPTY * 8
    usb.control(0x41, 2, 0xFB, 4, 63, raw)
    body[10] = 0x88
    b.l2cap(0x42, sealed(body))
    usb.tick(t + 100)
    assert usb.complete(0x85) == bytes([1, 0xE9, 0])
    usb.tick(t + 129)
    assert 0x85 not in usb.armed
    usb.tick(t + 130)
    fail(0x85)
    usb.tick(t + 131)
    assert usb.complete(0x85) == bytes([1, 0, 0])
    t += 150
    raw = bytes([11, 253, 1, 0, 0, 0, 0]) + EMPTY * 8
    # Disconnect is an action even if keyboard output is disabled.
    settings[14] = 0
    usb.control(0x41, 2, 0xF6, 4, 32, b"\x01" + settings)
    usb.control(0x41, 2, 0xFB, 4, 63, raw)
    b.receive(bytes.fromhex("04 0e 03 00 00 00"))
    body[10] = 0x88
    b.l2cap(0x42, sealed(body))
    b.receive(bytes.fromhex("04 0e 03 01 00 00"))
    usb.tick(t)
    assert b.take() == DISCONNECT
    print(
        f"ARM speed={speed} Edge={edge}: Pico slots, tap/chord/holds, media, learning, retries and disconnect passed"
    )


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("elf")
    p.add_argument("pico")
    args = p.parse_args()
    for speed, edge in ((0, False), (2, True), (2, False), (0, True)):
        with tempfile.TemporaryDirectory() as tmp:
            replay(args.elf, speed, edge, *oracle(args.pico, Path(tmp)))
