"""Check the diagnostic HCI trace ring and the reconnect accept-role selector."""

import argparse
from struct import pack, unpack_from

from test_arm_mouse import USBHost
from test_arm_transport import Board, connect_peer, negotiate

PEER = bytes.fromhex("01 02 03 04 05 c2")
KEY = bytes(range(16))
SCAN_ON = bytes.fromhex("01 1a 0c 01 02")
PAGE_ACTIVITY = bytes.fromhex("01 1c 0c 04 12 00 12 00")
PAGE_INTERLACED = bytes.fromhex("01 47 0c 01 01")
TRACE_SIZE = 16 + 16 * 128


def entries(raw):
    magic, count, now, role = unpack_from("<4sIIB", raw)
    assert magic == b"TRC1"
    rows = []
    for k in range(max(0, count - 128), count):
        rows.append(unpack_from("<IBBH8s", raw, 16 + 16 * (k % 128)))
    return count, now, role, rows


def replay(elf, speed):
    b = Board(elf)
    usb = USBHost(b, speed)
    usb.enumerate()
    negotiate(b, 15, 0, 0)
    connect_peer(b)
    b.cpu.mem_write(b.symbols["cfg_addr"], PEER)
    b.cpu.mem_write(b.symbols["bt"] + 12, PEER)
    usb.tick(1)
    usb.tick(251)
    assert usb.enumerate() == (0x0CE6054C, 5)

    def event(code, data):
        b.receive(bytes([4, code, len(data)]) + data)
        return b.take()

    def status(op, error=0):
        assert not event(0x0F, pack("<BBH", error, 1, op))

    def outgoing():
        return b.service(b.run("tusb_time_millis_api"))

    assert not event(0x18, PEER + KEY + bytes([4]))
    # Reading leaves the role alone; 0x100 | role selects it.
    assert usb.control(0xC1, 0x55, 0, 4, 1) == b"\x01"
    assert usb.control(0xC1, 0x55, 0x100, 4, 1) == b"\x00"
    assert usb.control(0xC1, 0x55, 0, 4, 1) == b"\x00"
    count, now, role, rows = entries(usb.control(0xC1, 0x53, 2, 4, TRACE_SIZE))
    assert role == 0 and count == len(rows) and all(r[0] <= now for r in rows)
    kinds = {(r[1], r[2] if r[1] != 2 else r[3]) for r in rows}
    # The harness brings the radio up and then opens the link directly.
    assert {(2, 0x0C01), (2, 0x1005), (1, 0x0E), (1, 0x18), (5, 4)} <= kinds, kinds
    link_key = next(r for r in rows if r[1] == 1 and r[2] == 0x18)
    assert link_key[3] == 23 and link_key[4] == (PEER + KEY)[:8]

    # Idle disconnect of the connected pad, as in test_arm_wake.
    config = bytearray(usb.control(0xC1, 1, 0xF7, 4, 9))
    config[8] = 1
    usb.control(0x41, 2, 0xF6, 4, 10, b"\x01" + config)
    usb.tick(60_500)
    neutral = bytearray(75)
    neutral[:7] = bytes([0xA1, 0x31, 1, 128, 128, 128, 128])
    neutral[10] = 8
    from test_arm_transport import sealed
    b.l2cap(0x42, sealed(neutral))
    status(0)
    assert outgoing() == bytes.fromhex("01 06 04 03 11 00 13")
    status(0x0406)
    usb.tick(61_000)
    assert not event(5, pack("<BHB", 0, 17, 0x16))
    usb.tick(61_001)
    usb.tick(61_251)
    assert usb.enumerate() == (0x4002CAFE, 1)

    raw = bytes(b.cpu.mem_read(b.symbols["hci_trace"], TRACE_SIZE))
    count, _, _, rows = entries(raw)
    idle = [r for r in rows if r[1] == 6]
    assert idle and 400 <= idle[-1][3] <= 600, idle  # the last ACL arrived at 60.5 s
    disc = rows[rows.index(idle[-1]) + 1]
    assert disc[1:3] == (1, 0x05) and disc[4][:4] == pack("<BHB", 0, 17, 0x16)

    b.fifo_space = 1024
    assert outgoing() == SCAN_ON
    b.complete(0x0C1A, 0)
    status(0)
    assert outgoing() == PAGE_ACTIVITY
    b.complete(0x0C1C, 0)
    assert outgoing() == PAGE_INTERLACED
    b.complete(0x0C47, 0)
    assert not event(4, PEER + bytes([8, 5, 0, 1]))
    assert outgoing() == bytes.fromhex("01 09 04 07") + PEER + b"\x00"
    raw = bytes(b.cpu.mem_read(b.symbols["hci_trace"], TRACE_SIZE))
    rows = entries(raw)[3]
    accept = rows[-1]
    assert accept[1:4] == (2, 7, 0x0409) and accept[4][:7] == PEER + b"\x00"
    print(f"ARM {'HS' if speed == 2 else 'FS'}: trace read-back, ACL idle gap, "
          "disconnect reason and central accept role passed")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("elf")
    args = parser.parse_args()
    for speed in (0, 2):
        replay(args.elf, speed)
