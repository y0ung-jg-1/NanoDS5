"""Verify the Pico wake-key bytes, transport failures and DWC2 keyboard layouts."""

import argparse
import re
import subprocess
from struct import pack

from test_arm_host_wake import observe_wake_pulse, reenumerate, set_wake
from test_arm_mouse import USBHost
from test_arm_transport import Board, connect_peer, negotiate, sealed

EP = 0x86
UP = bytes(8)
PICO_REV = "5ecd384b"


def expected_pico(checkout):
    def source(name):
        return subprocess.check_output(
            ["git", "-C", checkout, "show", f"{PICO_REV}:src/{name}"], text=True
        )

    code = re.search(r"^#define WAKE_KEYCODE_F15\s+(0x\w+)", source("wake.cpp"), re.MULTILINE)[
        1
    ]
    limit = re.search(
        r"SHORTCUT_KEY_USAGE_MAX\s*=\s*(0x\w+)", source("usb_descriptors.h")
    )[1]
    desc = (
        source("usb_descriptors.cpp")
        .split("desc_hid_report_kbd[] = {")[1]
        .split("};")[0]
    )
    desc = re.sub(r"//[^\n]*", "", desc).replace("SHORTCUT_KEY_USAGE_MAX", limit)
    return bytes(int(v, 0) for v in desc.split(",") if v.strip()), bytes(
        [0, 0, int(code, 0)]
    ) + bytes(5)


def strokes(usb, start, down, *, fail_release=False):
    for delay, report in ((150, down), (230, UP), (430, down), (510, UP)):
        usb.tick(start + delay - 1)
        assert EP not in usb.armed
        usb.tick(start + delay)
        if fail_release and delay == 230:
            usb.armed.pop(EP)
            usb.event(7, pack("<BBxxI", EP, 1, 0))
            usb.tick(start + delay)
        assert usb.complete(EP) == report
    usb.tick(start + 900)
    assert EP not in usb.armed


def replay(elf, speed, mouse, descriptor, down):
    b = Board(elf)
    usb = USBHost(b, speed)
    usb.enumerate()
    negotiate(b, 15, 0, 0)
    connect_peer(b)
    usb.tick(1)
    usb.tick(251)
    usb.enumerate()
    set_wake(usb, 1)
    if mouse:
        body = bytearray(usb.control(0xC1, 1, 0xF7, 4, 31))
        body[25] = 1
        usb.control(0x41, 2, 0xF6, 4, 32, bytes([1]) + body)
    reenumerate(usb, 252)
    edges = observe_wake_pulse(b)
    iface = 5 + int(mouse)
    assert usb.control(0x81, 6, 0x2200, iface, 128) == descriptor
    for cfg_type in (2, 7):
        cfg = usb.control(0x80, 6, cfg_type << 8, 0, 320)
        assert cfg[4] == iface + 1
        assert cfg[-25:-16] == bytes([9, 4, iface, 0, 1, 3, 1, 1, 0])
        assert cfg[-7:] == bytes([7, 5, EP, 3, 8, 0, 10])
    if mouse:
        assert 0x85 in usb.opened
        assert usb.control(0x81, 6, 0x2200, 5, 128)[:4] == bytes([5, 1, 9, 2])
    assert usb.control(0xA1, 1, 0x0100, iface, 3) == bytes(3)
    usb.control(0x21, 11, 0, iface, 0)  # boot protocol
    usb.control(0, 3, 1, 0, 0)

    def button_wake(now, resume_delay=0, reset=False):
        usb.tick(now)
        usb.event(4, b"")
        p = bytearray([0xA1, 0x31, 1, 128, 128, 128, 128]) + bytes(68)
        p[10], p[12] = 8, 1
        b.l2cap(0x42, sealed(p))
        usb.tick(now + 6)
        if resume_delay:
            usb.tick(now + 6 + resume_delay)
        if reset:
            usb.enumerate()
        else:
            usb.event(5, b"")
        return b.run("tusb_time_millis_api")

    origin = button_wake(600)
    strokes(usb, origin, down, fail_release=True)
    assert [e[0] for e in edges] == [1, 0]
    usb.control(0x21, 10, 0x100, iface, 0)
    usb.tick(origin + 910)
    assert usb.complete(EP) == UP
    usb.control(0x21, 10, 0, iface, 0)
    # Suspend while key down; a host-initiated resume must release the key.
    origin = button_wake(3000)
    usb.tick(origin + 150)
    assert usb.complete(EP) == down
    assert usb.control(0xA1, 1, 0x0100, iface, 8) == down
    usb.event(4, b"")
    usb.tick(origin + 360)
    assert EP not in usb.armed
    usb.event(5, b"")
    usb.tick(origin + 361)
    assert usb.complete(EP) == UP
    usb.tick(origin + 880)
    assert EP not in usb.armed
    # After peer loss, the host sees only a keyboard and no gamepad interrupt data.
    b.run("link_clear")
    usb.tick(5500)
    usb.tick(5750)
    assert usb.enumerate() == (0x4003CAFE, 1)
    assert EP in usb.opened and 0x83 not in usb.opened and 0x85 not in usb.opened
    assert usb.control(0x81, 6, 0x2200, 0, 128) == descriptor
    usb.tick(5751)
    assert EP not in usb.armed
    # The keyboard-only persona survives authorization, resume and both strokes.
    usb.control(0, 3, 1, 0, 0)
    usb.event(4, b"")
    connect_peer(b, edge=True)
    usb.tick(5800)
    assert usb.attached
    usb.event(5, b"")
    origin = b.run("tusb_time_millis_api")
    strokes(usb, origin, down)
    usb.tick(origin + 1999)
    assert usb.attached
    usb.tick(origin + 2000)
    assert not usb.attached
    usb.tick(origin + 2250)
    assert usb.enumerate() == (0x0DF2054C, 6 + int(mouse))
    usb.control(0, 3, 1, 0, 0)
    origin = button_wake(10_000, resume_delay=5100)
    usb.tick(origin + 200)
    assert EP not in usb.armed
    # Some hosts reset and configure the bus on wake instead of issuing RESUME.
    origin = button_wake(16_000, reset=True)
    strokes(usb, origin, down)
    # Simulate a hub missing the mode switch. A brief suspend during the handoff
    # must not start the three-second radio disconnect or stall enumeration.
    usb.control(0x21, 9, 0x3F6, 0, 2, bytes([0xF6, 3]))
    usb.tick(20_000)
    assert not usb.attached
    for attempt in range(3):
        t = 20_000 + 2000 * attempt
        usb.tick(t + 250)
        assert usb.attached
        usb.event(4, b"")
        usb.tick(t + 1999)
        assert usb.attached
        usb.tick(t + 2000)
        assert usb.attached == (attempt == 2)
        usb.event(5, b"")
    usb.tick(30_000)
    assert usb.attached and usb.enumerate()[0] == 0x0DF2054C
    reenumerate(usb, 30_100)
    usb.tick(32_200)
    assert usb.attached  # actual SetConfiguration cancelled the retry
    print(
        f"ARM {'HS' if speed else 'FS'}, mouse {mouse}: Pico keyboard descriptor and two wake strokes, retry, suspend, keyboard-only to Edge passed"
    )


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("elf")
    parser.add_argument("pico")
    args = parser.parse_args()
    desc, down = expected_pico(args.pico)
    for speed in (0, 2):
        for mouse in (False, True):
            replay(args.elf, speed, mouse, desc, down)
