"""Replay Edge profile HID control transfers through the ARM USB and H4 stacks."""

import argparse
from struct import pack
from zlib import crc32

from test_arm_mouse import USBHost
from test_arm_rx import frame
from test_arm_transport import Board, connect_peer, negotiate, reassemble, sealed


def write_profile(usb, generation):
    slot = generation % 3
    rid = 0x60 + slot
    content = bytes((i * 17 + 11 * generation) & 255 for i in range(170))
    content += pack("<I", crc32(content))
    expected = []
    for part in range(3):
        chunk = bytes([part]) + content[58 * part : 58 * (part + 1)]
        body = chunk + bytes(4)
        data = bytes([rid]) + body if (slot + part) % 2 else body
        usb.control(0x21, 9, 0x300 | rid, 0, len(data), data)
        expected.append(sealed(bytes([0x53, rid]) + chunk))
    return expected


def replay(elf, speed):
    b = Board(elf)
    usb = USBHost(b, speed)
    usb.enumerate()
    negotiate(b, 15, 0, 0)
    connect_peer(b, edge=True)
    usb.tick(1)
    usb.tick(251)
    assert usb.enumerate()[0] == 0x0DF2054C
    cfg = usb.control(0x80, 6, 0x0200, 0, 512)
    other = usb.control(0x80, 6, 0x0700, 0, 512)
    desc = usb.control(0x81, 6, 0x2200, 0, 512)
    assert cfg[25:27] == other[25:27] == pack("<H", len(desc))
    for rid in (*range(0x60, 0x66), 0x68, *range(0x70, 0x7C)):
        assert (
            bytes(
                [
                    0x85,
                    rid,
                    9,
                    (0x47 if rid == 0x68 else rid - (0x1F if rid < 0x70 else 0x28)),
                    0xB1,
                    2,
                ]
            )
            in desc
        )

    now = 252

    def tick(delta=1):
        nonlocal now
        now += delta
        usb.tick(now)

    tick()
    usb.complete(0x83)

    def get(rid, length=64):
        usb.event(6, pack("<BBHHH", 0xA1, 1, 0x300 | rid, 0, length))
        assert 0x80 not in usb.armed

    def finish():
        data = usb.complete(0x80)
        usb.complete(0, b"")
        return data

    def outbound(size, cid=0x60):
        wire = bytearray()
        for _ in range(12):
            b.fifo_space = 1024
            fragment = b.service(now)
            if not fragment:
                continue
            b.give_credit(1)
            wire.extend(fragment)
            if len(wire) == size + 4 + 5 * ((size + 4 + 26) // 27):
                break
        return reassemble(wire, size, cid)

    def reply(rid, value):
        data = sealed(bytes([0xA3, rid]) + bytes([value]) * 59)
        b.l2cap(0x41, data)
        return data[1:]

    for rid in range(0x70, 0x7C):
        get(rid)
        assert outbound(2) == bytes([0x43, rid])
        b.l2cap(0x41, bytes([0xA3, rid, 0]))
        reply(rid ^ 1, 0xCC)
        tick()
        assert 0x80 not in usb.armed
        b.receive(frame(rid))
        assert usb.complete(0x83)[1] == rid + 1
        expected = reply(rid, rid)
        tick()
        assert finish() == expected

    # A matching reply can reach the radio after EP0 has returned its cached
    # fallback or after the host has replaced the SETUP. It still belongs to
    # this controller. Use it only as a fallback for a subsequent fresh GET.
    for rid, timeout, barrier in ((0x74, True, False), (0x75, False, False), (0x76, True, True)):
        get(rid)
        assert outbound(2) == bytes([0x43, rid])
        if timeout:
            tick(250)
            assert finish()[1] == rid
        else:
            assert usb.control(0x80, 6, 0x100, 0, 18)[1] == 1
        get(rid)
        if barrier:
            assert outbound(2) == b"\x43\x05"
        late = reply(rid, 0xb1)
        tick()
        assert 0x80 not in usb.armed
        if barrier:
            assert not b.service(now)
            b.l2cap(0x41, sealed(b"\xa3\x05" + bytes(36)))
        assert outbound(2) == bytes([0x43, rid])
        if barrier:
            b.l2cap(0x41, bytes([0xa3, rid, 7]))
            tick(250)
        else:
            b.l2cap(0x41, b"\x03")
            tick()
        assert finish() == late, "lost the last controller response after EP0 closed"
        if barrier:
            reply(rid, 0xb2)

    # Two reads for the same block across superseding SETUPs. A late first
    # reply must drain before the second BT GET, without completing its EP0.
    get(0x70)
    assert outbound(2) == b"\x43\x70"
    assert usb.control(0x80, 6, 0x100, 0, 18)[1] == 1
    get(0x70, 20)
    reply(0x70, 0x0A)
    tick()
    assert 0x80 not in usb.armed
    assert outbound(2) == b"\x43\x70"
    expected = reply(0x70, 0x0B)
    tick()
    assert finish() == expected[:20]

    # A delayed controller still has a usable last-known response on this link.
    get(0x70)
    assert outbound(2) == b"\x43\x70"
    tick(249)
    assert 0x80 not in usb.armed
    tick()
    assert finish() == expected
    # Queue all three profile blocks. An immediate read waits for the writes
    # and sees new controller data, including the controller's own trailer.
    writes = []
    for rid in range(0x60, 0x63):
        packet = bytes([rid]) + bytes(range(59)) + bytes(4)
        usb.control(0x21, 9, 0x300 | rid, 0, len(packet), packet)
        wire = b"\x53" + packet[:-4]
        writes.append(wire + pack("<I", crc32(wire)))
    get(0x70)
    assert outbound(2) == b"\x43\x05"
    reply(0x70, 0xDB)  # late reply from the previous, timed-out GET
    b.l2cap(0x41, sealed(b"\xa3\x05" + bytes(36)))
    for packet in writes:
        assert outbound(65) == packet
        b.l2cap(0x41, b"\x00")
    assert outbound(2) == b"\x43\x70"
    b.l2cap(0x41, b"\x03")
    tick()
    assert finish() == b"\x70"  # no stale profile after programming
    # Program all three user slots in one USB burst. Keep the CRC covering the
    # three fragments intact when replacing each individual report's trailer.
    stored = {}
    queued = []
    for slot in range(3):
        queued.extend(write_profile(usb, slot))
    for i, wire in enumerate(queued):
        actual = outbound(65)
        assert actual == wire
        stored[0x73 + i] = actual[2:61]
        b.l2cap(0x41, b"\x00")
    for rid, saved in stored.items():
        get(rid)
        assert outbound(2) == bytes([0x43, rid])
        data = sealed(bytes([0xA3, rid]) + saved)
        b.l2cap(0x41, data)
        tick()
        assert finish() == data[1:]
    # Auxiliary reports complete EP0 immediately, even when the controller
    # hasn't replied yet. Only the three changing status IDs refresh on hits.
    def cached(rid, length=64):
        return usb.control(0xa1, 1, 0x300 | rid, 0, length)

    for rid in (*range(0x60, 0x66), 0x68):
        assert bool(b.run("ds5_usb_can_write", 0x300 | rid)) == (rid <= 0x62)
        assert cached(rid) == bytes([rid])
        assert outbound(2) == bytes([0x43, rid])
        assert cached(rid) == bytes([rid])
        expected = reply(rid, 0x41)
        assert cached(rid, 17) == expected[:17]
        if 0x63 <= rid <= 0x65:
            assert outbound(2) == bytes([0x43, rid])
            assert cached(rid) == expected  # expose previous data while refreshing
            expected = reply(rid, 0x42)
            assert cached(rid) == expected
            assert outbound(2) == bytes([0x43, rid])
            reply(rid, 0x43)
        assert not b.service(now) and not b.service(now)

    # A cached read racing a profile update must never resurrect a reply
    # from before the write. A fresh GET runs after the SET handshake.
    cached(0x64)
    assert outbound(2) == bytes([0x43, 0x64])
    write = bytes([0x60]) + bytes(63)
    usb.control(0x21, 9, 0x360, 0, len(write), write)
    assert cached(0x64) == bytes([0x64])
    reply(0x64, 0xa1)
    assert cached(0x64) == bytes([0x64])
    assert outbound(65) == sealed(bytes([0x53]) + write[:-4])
    b.l2cap(0x41, b"\x00")
    assert outbound(2) == bytes([0x43, 0x64])
    expected = reply(0x64, 0xa2)
    assert cached(0x64) == expected
    assert outbound(2) == bytes([0x43, 0x64])
    reply(0x64, 0xa3)
    # Mix short and full transfers before releasing any control credits;
    # each write retains its own length and freshly computed trailing CRC.
    queued = []
    for i, size in enumerate((64, 5, 6, 63, 12, 32, 5, 7, 8, 16, 24, 64)):
        rid = 0x60 + i % 3
        data = bytes([rid]) + bytes((j + i) & 255 for j in range(size - 1))
        usb.control(0x21, 9, 0x300 | rid, 0, size, data)
        queued.append(sealed(bytes([0x53]) + data[:-4]))
    data = bytes([0x60, 91, 92, 93, 94, 95])
    usb.event(6, pack("<BBHHH", 0x21, 9, 0x360, 0, len(data)))
    usb.complete(0, data)
    tick()
    assert 0x80 not in usb.armed
    first = queued.pop(0)
    assert outbound(len(first)) == first
    tick()
    usb.complete(0x80)
    queued.append(sealed(bytes([0x53]) + data[:-4]))
    b.l2cap(0x41, bytes(1))
    for wire in queued:
        assert outbound(len(wire)) == wire
        b.l2cap(0x41, bytes(1))

    # Pico's HID callback gets the ID from SETUP. Only a matching first
    # byte of a multi-byte data stage is stripped. Short bodies have no CRC.
    for rid in range(0x60, 0x63):
        for size in range(65):
            for first in (rid, rid ^ 1):
                data = bytes(first if j == 0 else (j * 17 + rid) & 255 for j in range(size))
                usb.control(0x21, 9, 0x300 | rid, 0, size, data)
                body = data[1:] if size > 1 and first == rid else data
                if len(body) >= 4:
                    wire = sealed(bytes([0x53, rid]) + body[:-4])
                    assert outbound(len(wire)) == wire
                    b.l2cap(0x41, bytes(1))

    # A short report with no checksum is a no-op even with all write slots occupied.
    pending = []
    for generation in range(4):
        pending.extend(write_profile(usb, generation))
    assert not b.run("ds5_profile_write_room")
    usb.control(0x21, 9, 0x360, 0, 4, bytes([0x60, 1, 2, 3]))
    for wire in pending:
        assert outbound(len(wire)) == wire
        b.l2cap(0x41, bytes(1))

    # A new profile write invalidates the earlier GET even if its
    # calibration barrier is already in flight and the write is still queued.
    get(0x77)
    assert outbound(2) == b"\x43\x77"
    tick(250)
    assert finish() == b"\x77"
    get(0x77)
    assert outbound(2) == b"\x43\x05"
    block = bytes([0x60, 7, 0, 0, 0, 0])
    usb.control(0x21, 9, 0x360, 0, len(block), block)
    reply(0x77, 0xee)
    get(0x77)
    tick(250)
    assert finish() == b"\x77"
    b.l2cap(0x41, sealed(b"\xa3\x05" + bytes(36)))
    packet = sealed(b"\x53" + block[:-4])
    assert outbound(len(packet)) == packet
    b.l2cap(0x41, bytes(1))

    # Continuous polling of a lower report ID must not keep a second
    # configuration field at its empty initial value indefinitely.
    assert cached(0x63) == bytes([0x63])
    assert outbound(2) == bytes([0x43, 0x63])
    expected = reply(0x63, 0x31)
    assert cached(0x63) == expected
    assert cached(0x68) == bytes([0x68])
    assert outbound(2) == bytes([0x43, 0x68])
    expected = reply(0x68, 0x68)
    assert cached(0x68) == expected
    assert outbound(2) == bytes([0x43, 0x63])
    reply(0x63, 0x32)

    # A SETUP suspended mid-read is still the host's request after resume.
    get(0x73)
    assert outbound(2) == b"\x43\x73"
    usb.event(4, b"")
    expected = reply(0x73, 4)
    tick(260)
    assert 0x80 not in usb.armed
    usb.event(5, b"")
    tick()
    assert finish() == expected
    # Host cancels during an outstanding GET by resetting the USB bus.
    get(0x72)
    assert outbound(2) == b"\x43\x72"
    usb.enumerate()
    reply(0x72, 0x23)
    tick()
    assert 0x80 not in usb.armed

    get(0x70)
    assert outbound(2) == b"\x43\x70"
    expected = reply(0x70, 0x71)
    tick()
    assert finish() == expected
    connect_peer(b, edge=True)
    tick()
    tick(250)
    usb.enumerate()
    get(0x70)
    assert outbound(2) == b"\x43\x70"
    tick(250)
    assert finish() == b"\x70"
    print(
        f"ARM {'HS' if speed else 'FS'}: 12 live and 7 cached auxiliary profile reads, ordered variable-length writes, input, timeout, reset and replacement peer passed"
    )


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("elf")
    elf = p.parse_args().elf
    for speed in (0, 2):
        replay(elf, speed)
