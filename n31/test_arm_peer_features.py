"""Compare the ARM USB Feature descriptor and Bluetooth reads to the pinned Pico source."""

import argparse
import re
import subprocess
from struct import pack

from test_arm_mouse import USBHost
from test_arm_rx import frame
from test_arm_transport import Board, connect_peer, negotiate, reassemble, sealed


def features(descriptor):
    items = {}
    i = 0
    while i < len(descriptor):
        tag = descriptor[i]
        size = (0, 1, 2, 4)[tag & 3]
        value = int.from_bytes(descriptor[i + 1 : i + 1 + size], "little")
        i += size + 1
        if tag == 0x85:
            rid = value
        elif tag == 0x09:
            usage = value
        elif tag == 0x95:
            count = value
        elif tag == 0x75:
            bits = value
        elif tag == 0xB1:
            assert rid not in items and bits == 8
            items[rid] = usage, count, value
    return items


def pico_descriptors(checkout):
    source = subprocess.check_output(
        ["git", "-C", checkout, "show", "5ecd384bff9e411a633fb8a93793be1ef8c44dad:src/usb_descriptors.cpp"],
        text=True,
    )
    source = re.sub(r"//[^\n]*", "", source)
    return [
        features(bytes(int(v, 16) for v in re.findall(r"0x[\da-fA-F]+", block)))
        for block in re.findall(r"desc_hid_report_dse?\[\] = \{(.*?)\};", source, re.S)
    ]


def replay(elf, speed, edge, reference):
    b = Board(elf)
    usb = USBHost(b, speed)
    usb.enumerate()
    negotiate(b, 15, 0, 0)
    connect_peer(b, edge)
    usb.tick(1)
    usb.tick(251)
    usb.enumerate()
    now = 252
    usb.tick(now)
    usb.complete(0x83)

    desc = usb.control(0x81, 6, 0x2200, 0, 512)
    assert features(desc) == reference
    for kind in (0x0200, 0x0700):
        cfg = usb.control(0x80, 6, kind, 0, 512)
        assert int.from_bytes(cfg[25:27], "little") == len(desc)
    assert not b.run("ds5_usb_readable", 0, 3, 0x23)

    def get(rid, length=64):
        return usb.control(0xA1, 1, 0x300 | rid, 0, length)

    def command(rid):
        packet = b.service(now) or b.service(now)
        assert reassemble(packet, 2, 0x60) == bytes([0x43, rid])
        b.give_credit(1)

    def start_live():
        usb.event(6, pack("<BBHHH", 0xA1, 1, 0x381, 0, 64))
        assert 0x80 not in usb.armed

    def finish_live():
        usb.tick(now)
        data = usb.complete(0x80)
        usb.complete(0, b"")
        return data

    # The 19 new reports exclude existing identity, config and Edge profiles.
    ids = set(reference) - {5, 9, 0x20, *range(0x60, 0x7C), *range(0xF6, 0xFC)}
    assert len(ids) == 19
    for rid in sorted(ids - {0x81}):
        _, size, _ = reference[rid]
        assert get(rid) == bytes([rid])
        assert get(rid) == bytes([rid])
        command(rid)
        assert get(rid) == bytes([rid])
        body = bytes((rid + i) & 255 for i in range(64))
        b.l2cap(0x41, bytes([0xA3, rid]) + body)
        assert get(rid) == bytes([rid]) + body[:size]
        assert get(rid, 2) == bytes([rid, rid])
        assert not b.service(now)

    # PC games using libScePad write vendor feature reports such as 0x08
    # (Bluetooth control) during USB initialization. Accept them locally
    # without transmitting anything over Bluetooth.
    bt_ctrl = bytes([0x08, 0x02]) + bytes(46)
    usb.control(0x21, 9, 0x308, 0, len(bt_ctrl), bt_ctrl)
    usb.control(0x21, 9, 0x385, 0, 3, bytes([0x85, 0, 0]))
    assert not b.service(now)

    # Live status reads on both models wait for the controller. Keep game input
    # moving throughout and fall back to the last response at the USB deadline.
    for tag in (0x11, 0x27):
        start_live()
        command(0x81)
        b.l2cap(0x41, bytes([0xA3, 0x80, 0xFF]))
        b.l2cap(0x41, bytes([0xA3, 0x81]))
        usb.tick(now)
        assert 0x80 not in usb.armed
        b.receive(frame(tag))
        assert usb.complete(0x83)[1] == tag + 1
        reply = bytes([0x81, tag, tag])
        b.l2cap(0x41, bytes([0xA3]) + reply)
        assert finish_live() == reply
    start_live()
    command(0x81)
    now += 250
    assert finish_live() == reply
    start_live()
    command(5)
    b.l2cap(0x41, bytes([0xA3, 0x81, 0xFF]))
    usb.tick(now)
    assert 0x80 not in usb.armed
    b.l2cap(0x41, sealed(bytes([0xA3, 5]) + bytes(36)))
    command(0x81)
    b.l2cap(0x41, bytes([0xA3, 0x81, 0x44]))
    assert finish_live() == bytes([0x81, 0x44])

    # A model change retains the same Bluetooth peer and cached report.
    # The new USB identity sets the length of F2, independently of the peer.
    # Command 1 precedes the complete v5 configuration payload.
    settings = bytearray(get(0xF7, 32)[1:])
    settings[12] = 0 if edge else 1
    usb.control(0x21, 9, 0x3F6, 0, 33, bytes([0xF6, 1]) + settings)
    usb.control(0x21, 9, 0x3F6, 0, 2, bytes([0xF6, 3]))
    usb.tick(now + 1)
    usb.tick(now + 251)
    forced, _ = usb.enumerate()
    assert forced == (0x0CE6054C if edge else 0x0DF2054C)
    desc = usb.control(0x81, 6, 0x2200, 0, 512)
    for rid in (0x60, 0x63, 0x65, 0x68):
        assert not b.run("ds5_usb_readable", 0, 3, rid)
    count = 15 if edge else 52
    assert features(desc)[0xF2][1] == count
    assert get(0xF2) == bytes([0xF2]) + bytes((0xF2 + i) & 255 for i in range(count))
    now += 251

    connect_peer(b, edge)
    usb.tick(now + 1)
    usb.tick(now + 251)
    usb.enumerate()
    # A different controller session must not inherit even one byte.
    assert get(0x22) == bytes([0x22])
    start_live()
    now += 501
    assert finish_live() == bytes([0x81])
    print(f"{'HS' if speed else 'FS'} {'Edge' if edge else 'DualSense'}: {len(reference)} descriptor entries, 19 peer reads, fresh input, live timeout and cache reset passed")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("elf")
    parser.add_argument("pico")
    args = parser.parse_args()
    standard, edge = pico_descriptors(args.pico)
    for speed in (0, 2):
        for model, reference in ((False, standard), (True, edge)):
            replay(args.elf, speed, model, reference)
