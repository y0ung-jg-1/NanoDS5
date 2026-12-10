"""Exercise peer identification and host model selection through ARM USB and H4."""

import argparse
import re
import subprocess

from test_arm_mouse import USBHost
from test_arm_speaker import drain
from test_arm_transport import Board, connect_peer, negotiate, sealed

STANDARD, EDGE = 0x0CE6, 0x0DF2


def expect_model(usb, peer, pid, standard_firmware):
    dev = usb.control(0x80, 6, 0x100, 0, 18)
    assert int.from_bytes(dev[10:12], "little") == pid
    name = usb.control(0x80, 6, 0x302, 0x409, 128)[2:].decode("utf-16-le")
    assert (
        name
        == ("DualSense Edge" if pid == EDGE else "DualSense") + " Wireless Controller"
    )
    desc = usb.control(0x81, 6, 0x2200, 0, 512)
    assert (b"\x85\x70\x09\x48" in desc) == (peer == EDGE and pid == EDGE)
    length = 63 if pid == EDGE else 47
    assert bytes([0x85, 2, 9, 0x23, 0x95, length, 0x91, 2]) in desc
    firmware = bytearray([0xA3, 0x20]) + bytes(59)
    if peer == EDGE:
        firmware[23] = 0x44
    expected = (
        standard_firmware if peer == EDGE and pid == STANDARD else sealed(firmware)[1:]
    )
    assert usb.control(0xA1, 1, 0x320, 0, 64) == expected
    for rid, n in ((5, 41), (9, 20)):
        assert (
            usb.control(0xA1, 1, 0x300 | rid, 0, n)
            == sealed(bytes([0xA3, rid]) + bytes(n - 5))[1:]
        )


def send_output(usb, pid, tag):
    length = 63 if pid == EDGE else 47
    if pid == STANDARD:
        # The Pico accepts a full interrupt packet on the standard descriptor too.
        usb.complete(4, bytes([2]) + bytes(47) + bytes(range(1, 17)))
        assert drain(usb.b, 79)[51:67] == bytes(range(1, 17))
    body = bytearray(length)
    body[-1] = tag
    usb.complete(4, bytes([2]) + body)
    msg = drain(usb.b, 79)
    assert msg[4 + length - 1] == tag and msg[4 + length : 67] == bytes(63 - length)


def replay(elf, speed, edge, standard_firmware):
    b = Board(elf)
    usb = USBHost(b, speed)
    assert usb.enumerate() == (0x4002CAFE, 1)
    negotiate(b, 15, 0, 0)
    connect_peer(b, edge)
    peer = EDGE if edge else STANDARD
    usb.tick(1)
    usb.tick(251)
    assert usb.enumerate() == (peer << 16 | 0x054C, 5)
    pid = peer
    now = 252
    for mode in (0, 1, 0, 2, 1, 255):
        expect_model(usb, peer, pid, standard_firmware)
        config = bytearray(usb.control(0xC1, 1, 0xF7, 4, 31))
        config[12] = mode
        if mode == 1:
            usb.control(0x41, 2, 0xF6, 4, 32, bytes([1]) + config)
        else:
            usb.control(0x21, 9, 0x3F6, 0, 33, bytes([0xF6, 1]) + config)
        assert usb.control(0xA1, 1, 0x3F7, 0, 32)[13] == min(mode, 2)
        usb.tick(now)
        assert usb.attached
        expect_model(usb, peer, pid, standard_firmware)
        send_output(usb, pid, 0x75)
        usb.control(0x21, 9, 0x3F6, 0, 2, bytes([0xF6, 3]))
        usb.tick(now + 1)
        assert not usb.attached
        usb.tick(now + 250)
        assert not usb.attached
        usb.tick(now + 251)
        pid = (STANDARD, EDGE, peer)[min(mode, 2)]
        assert usb.enumerate() == (pid << 16 | 0x054C, 5)
        expect_model(usb, peer, pid, standard_firmware)
        send_output(usb, pid, 0x47)
        now += 252
    # Replace the Bluetooth peer with the same USB cable and retain the desired
    # mode across the radio link reset. The new peer must supply a fresh cache.
    config[12] = 1
    usb.control(0x41, 2, 0xF6, 4, 32, bytes([1]) + config)
    b.run("link_clear")
    usb.tick(now)
    assert not usb.attached
    connect_peer(b, not edge)
    usb.tick(now + 250)
    assert usb.enumerate() == (EDGE << 16 | 0x054C, 5)
    expect_model(usb, STANDARD if edge else EDGE, EDGE, standard_firmware)
    print(
        f"ARM {'HS' if speed == 2 else 'FS'}, {peer:04x} peer: forced and automatic IDs, names, "
        "HID output length, all cached reports, deferred reconnect and peer replacement passed"
    )


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("elf")
    p.add_argument("pico", help="DS5Dongle checkout")
    args = p.parse_args()
    raw = subprocess.check_output(
        [
            "git",
            "-C",
            args.pico,
            "show",
            "5ecd384bff9e411a633fb8a93793be1ef8c44dad:src/fake_ds5.h",
        ],
        text=True,
    )
    data = bytes([0x20]) + bytes(
        int(x, 16)
        for x in re.findall(r"0x[0-9a-fA-F]+", raw.split("= {")[1].split("}")[0])
    )
    assert len(data) == 64
    for speed in (0, 2):
        for edge in (False, True):
            replay(args.elf, speed, edge, data)
