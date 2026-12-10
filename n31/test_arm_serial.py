"""Read the optional USB serial from actual TinyUSB and H4 firmware in ARM emulation."""

import argparse

from test_arm_mouse import USBHost
from test_arm_transport import Board, connect_peer, negotiate


def usb_string(usb, index):
    reply = usb.control(0x80, 6, 0x300 | index, 0x409, 128)
    assert reply[:2] == bytes([len(reply), 3])
    return reply[2:].decode("utf-16-le")


def descriptors(usb, serial):
    assert usb.control(0x80, 6, 0x100, 0, 18)[16] == (3 if serial else 0)
    if serial:
        assert usb_string(usb, 3) == serial
    else:
        assert not usb.b.run("tud_descriptor_string_cb", 3, 0x409)
    cfg = usb.control(0x80, 6, 0x200, 0, 320)
    offset = 0
    companion = []
    while offset < len(cfg):
        length = cfg[offset]
        assert length >= 2
        d = cfg[offset : offset + length]
        if d[1] == 4 and d[5] == 0xFF:
            companion.append(d[8])
        offset += length
    assert companion == [4] and usb_string(usb, 4) == "DS5 Bridge Config"


def replay(elf, speed, addr, late):
    b = Board(elf)
    usb = USBHost(b, speed)
    assert usb.enumerate() == (0x4002CAFE, 1)
    negotiate(b, 15, 0, 0)
    connect_peer(b)
    now = 1

    def attach():
        nonlocal now
        usb.tick(now)
        assert not usb.attached
        usb.tick(now + 250)
        usb.enumerate()
        now += 251

    def reconnect():
        usb.control(0x21, 9, 0x3F6, 0, 2, bytes([0xF6, 3]))
        attach()

    def setting(value):
        prefix = bytearray(usb.control(0xC1, 1, 0xF7, 4, 14))
        prefix[13] = value
        body = bytes([1]) + prefix
        if value == 1:
            usb.control(0x41, 2, 0xF6, 4, len(body), body)
        else:
            usb.control(0x21, 9, 0x3F6, 0, len(body) + 1, bytes([0xF6]) + body)
        assert usb.control(0xA1, 1, 0x3F7, 0, 15)[14] == int(value == 1)

    attach()
    descriptors(usb, None)
    setting(1)
    setting(255)
    b.receive(bytes.fromhex("04 0e 03 01 00 00"))
    assert not b.service()
    b.complete(0x1009, 0, addr)  # No solicited read yet.
    setting(1)
    read_local = bytes.fromhex("01 09 10 00")
    b.fifo_space = 2
    assert b.service() == read_local[:2] and not b.service()
    b.fifo_space = 1024
    assert b.service() == read_local[2:] and not b.service()
    for status, invalid in [
        (1, addr),
        (0, addr[:4]),
        (0, bytes(6)),
        (0, bytes([255]) * 6),
    ]:
        b.complete(0x1009, status, invalid)
        usb.tick(now)
        assert usb.attached
        descriptors(usb, None)
        setting(0)
        setting(1)
        assert b.service() == read_local
    if late:
        reconnect()
        descriptors(usb, None)
        assert not b.service()
    b.complete(0x1009, 0, addr)
    descriptors(usb, None)
    if late:
        attach()
    else:
        usb.tick(now)
        assert usb.attached
        reconnect()
    h = 14695981039346656037
    for octet in addr:
        h = ((h ^ octet) * 1099511628211) % (1 << 64)
    expected = f"{h:016X}2"
    descriptors(usb, expected)
    usb.tick(now)
    assert usb.attached and not b.service()
    b.run("link_clear")
    connect_peer(b, True)
    attach()
    assert usb.control(0x80, 6, 0x100, 0, 18)[10:12] == bytes.fromhex("f2 0d")
    descriptors(usb, expected)
    setting(0)
    descriptors(usb, expected)
    reconnect()
    descriptors(usb, None)
    setting(1)
    reconnect()
    descriptors(usb, expected)
    assert not b.service()
    return expected


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("elf")
    args = parser.parse_args()
    for speed in (0, 2):
        first = replay(args.elf, speed, bytes.fromhex("aabbcc112233"), False)
        second = replay(args.elf, speed, bytes.fromhex("aabbcc112244"), True)
        assert first != second
        print(
            f"ARM {'HS' if speed else 'FS'}: local serial, failure, late reply, peer swap and disable passed"
        )
