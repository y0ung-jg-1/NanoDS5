"""Replay dock contact and read the sleep usage on an emulated USB bus."""

import argparse
import re
import subprocess
from struct import pack

from test_arm_dock import DISCONNECT
from test_arm_host_wake import reenumerate
from test_arm_mouse import USBHost
from test_arm_transport import Board, connect_peer, negotiate, sealed
from test_arm_wake_keyboard import PICO_REV

EP = 0x85
DOWN = bytes([2, 2])
UP = bytes([2, 0])


def descriptor(checkout):
    source = subprocess.check_output(
        ["git", "-C", checkout, "show", f"{PICO_REV}:src/usb_descriptors.cpp"],
        text=True,
    )
    body = source.split("desc_hid_report_system_control[] = {")[1].split("};")[0]
    return bytes(
        int(v, 0) for v in re.sub(r"//[^\n]*", "", body).split(",") if v.strip()
    )


def replay(elf, speed, edge, both, system_desc):
    b = Board(elf)
    usb = USBHost(b, speed)
    usb.enumerate()
    negotiate(b, 15, 0, 0)
    connect_peer(b, edge=edge)
    usb.tick(1)
    usb.tick(251)
    native = (0x0DF2054C if edge else 0x0CE6054C, 5)
    assert usb.enumerate() == native

    def report(t, status, *, bad=False, flags=1):
        usb.tick(t)
        body = bytearray(75)
        body[:7] = bytes([0xA1, 0x31, flags, 128, 128, 128, 128])
        body[10], body[56] = 8, status
        packet = bytearray(sealed(body))
        if bad:
            packet[-1] ^= 1
        b.l2cap(0x42, packet)
        usb.tick(t)

    def config(data):
        usb.control(0x41, 2, 0xF6, 4, 1 + len(data), b"\x01" + data)
        return usb.control(0xC1, 1, 0xF7, 4, 31)

    settings = bytearray(usb.control(0xC1, 1, 0xF7, 4, 31))
    assert settings[23:25] == bytes(2)
    settings[8], settings[17], settings[23], settings[24] = 0, int(both), int(both), 2
    assert config(settings)[24] == 0
    settings[24] = 1
    assert config(settings) == settings and config(settings[:24]) == settings
    if both:
        reenumerate(usb, 252)
    else:
        for interface in (2, 3):
            usb.control(1, 11, 1, interface, 0)
        assert {2, 0x81} <= usb.armed.keys()

    report(600, 0x40)
    report(2599, 0x40)
    report(2600, 0x38)  # cable, no dock
    report(3000, 0x40)
    report(5000, 0x40, bad=True)
    report(5000, 0x40, flags=2)
    assert usb.attached
    b.receive(bytes.fromhex("04 0e 03 01 00 00"))
    report(5000, 0x40)
    assert not usb.attached
    cmd = b.service(5000)
    if both:
        assert cmd == DISCONNECT
        b.receive(bytes.fromhex("04 0f 04 00 01 06 04"))
        b.receive(bytes.fromhex("04 05 04 00 11 00 16"))
    else:
        assert cmd[:4] != DISCONNECT[:4] and b.run("ds5_link_product")
    usb.tick(5250)
    assert usb.enumerate() == (0x4004CAFE, 2)
    assert set(usb.opened) == {0x86, EP}
    assert usb.control(0x81, 6, 0x2200, 1, 128) == system_desc
    for config_type in (2, 7):
        cfg = usb.control(0x80, 6, config_type << 8, 0, 128)
        assert cfg[4] == 2 and cfg[-7:] == bytes([7, 5, EP, 3, 8, 0, 10])

    def state():
        return usb.control(0xA1, 1, 0x0102, 1, 2)

    assert state() == UP
    for at, value in ((5400, DOWN), (5450, UP)):
        usb.tick(at - 1)
        assert EP not in usb.armed
        usb.tick(at)
        usb.armed.pop(EP)
        usb.event(7, pack("<BBxxI", EP, 1, 0))
        usb.tick(at)
        assert usb.complete(EP) == value and state() == value
    usb.control(0x21, 10, 0x0100, 1, 0)  # 4 ms neutral idle reports
    usb.tick(5453)
    assert EP not in usb.armed
    usb.tick(5454)
    assert usb.complete(EP) == UP
    usb.control(0x21, 10, 0, 1, 0)
    usb.tick(8449)
    assert usb.attached and EP not in usb.armed
    usb.tick(8450)
    assert not usb.attached
    usb.tick(8700)
    assert usb.enumerate() == ((0x4003CAFE, 1) if both else native)
    if not both:
        for interface in (2, 3):
            usb.control(1, 11, 1, interface, 0)
        assert {2, 0x81} <= usb.armed.keys()
        report(9000, 0x40)
        report(11000, 0x40)
        assert usb.attached  # still on the same dock
        report(11001, 0)
        report(11002, 0x40)
        report(13002, 0x40)
        assert not usb.attached
        usb.tick(13252)
        usb.tick(18002)  # no host mounted the sleep interfaces
        assert not usb.attached
        usb.tick(18252)
        assert usb.enumerate() == native
        report(19000, 0)
        report(19001, 0x40)
        report(21001, 0x40)
        usb.tick(21251)
        assert usb.enumerate() == (0x4004CAFE, 2)
        if edge:
            usb.event(2, b"")  # unplug while waiting to send the first press
        else:
            usb.event(4, b"")  # host suspended on its own
            usb.tick(21800)
            assert usb.attached and EP not in usb.armed
            usb.event(5, b"")
        usb.tick(21801)
        assert EP not in usb.armed and not usb.attached
        usb.tick(22051)
        assert usb.enumerate() == native
        report(23000, 0)
        report(23001, 0x40)
        report(25001, 0x40)
        usb.tick(25251)
        assert usb.enumerate() == (0x4004CAFE, 2)
        usb.tick(25401)
        assert usb.complete(EP) == DOWN
        usb.event(4, b"")
        usb.tick(35401)
        assert EP not in usb.armed and usb.attached
        usb.event(5, b"")
        usb.tick(35402)
        assert usb.complete(EP) == UP
    print(f"ARM speed={speed} edge={edge} disconnect+wake={both}: dock sleep passed")


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("elf")
    p.add_argument("pico")
    args = p.parse_args()
    expected = descriptor(args.pico)
    for speed in (0, 2):
        for edge in (False, True):
            for both in (False, True):
                replay(args.elf, speed, edge, both, expected)
