"""Replay UART bursts and USB completion events on the compiled real-time bridge."""

import argparse
from struct import pack

from test_arm_mouse import USBHost
from test_arm_rx import frame
from test_arm_transport import SCRATCH, Board, connect_peer, negotiate


def replay(elf, speed, reference=False):
    board = Board(elf)
    usb = USBHost(board, speed)
    ep = 0x83
    assert usb.enumerate()[0] == 0x4002CAFE
    negotiate(board, 15, 0, 0)
    connect_peer(board)
    usb.tick(1)
    usb.tick(251)
    assert usb.enumerate()[0] == 0x0CE6054C
    usb.tick(252)
    usb.complete(ep)

    before_tick = sent = 0
    for cycle in range(48):
        first = 4 * cycle + 1
        last = first + 3
        board.receive(b"".join(frame(n) for n in range(first, last + 1)))
        early = ep in usb.armed
        before_tick += early
        # EP0 can see the latest axis even while an older IRQ report is in flight.
        snapshot = usb.control(0xA1, 1, 0x0101, 0, 64)
        assert snapshot[1] == last + 1 and snapshot[8] == 8
        if not early:
            usb.tick(253 + cycle)
        report = usb.complete(ep)
        sent += 1
        if early:
            assert report[1] == first + 1 and report[8] == 0x88
            # Old firmware coalesced the middle release and press. New firmware
            # delivers both before the final state without another main-loop tick.
            if not reference:
                for i in (first + 1, first + 2):
                    middle = usb.complete(ep)
                    assert (middle[1], middle[8]) == (i + 1, 0x88 if i & 1 else 8)
                    sent += 1
            report = usb.complete(ep)
            sent += 1
        assert report == snapshot
        usb.tick(253 + cycle)
        assert ep not in usb.armed

    if not reference:
        assert before_tick == 48 and sent == 192
        # A failed IN completion with no new radio input must retry the same state.
        board.receive(frame(200))
        ptr, size = usb.armed.pop(ep)
        expected = bytes(board.cpu.mem_read(ptr, size))
        # Short control reads must not consume or modify the staged interrupt.
        for length in range(1, 66):
            assert usb.control(0xA1, 1, 0x101, 0, length) == expected[:length]
        # Raw report snapshots also serve callers without word alignment.
        for offset in range(4):
            dst = SCRATCH + 8 + offset
            board.cpu.mem_write(dst - 1, bytes([0xA5]) * 66)
            board.run("ds5_link_input", dst)
            assert board.cpu.mem_read(dst - 1, 66) == b"\xa5" + expected + b"\xa5"
        usb.event(7, pack("<BBxxI", ep, 1, 0))  # XFER_RESULT_FAILED
        usb.tick(302)
        assert usb.complete(ep) == expected and ep not in usb.armed
        usb.event(4, b"")  # USB suspend
        board.receive(frame(201) + frame(202))
        usb.tick(303)
        assert ep not in usb.armed
        usb.event(5, b"")  # USB resume
        usb.tick(304)
        assert usb.complete(ep)[1] == 203 and ep not in usb.armed
        # An old transfer may complete after the radio session was cleared.
        board.receive(frame(203) + frame(204))
        board.run("link_clear")
        neutral = bytearray(64)
        neutral[:5] = bytes([1, 128, 128, 128, 128])
        neutral[8] = 8
        neutral[33] = neutral[37] = 128
        for length in (2, 31, 64):
            assert usb.control(0xA1, 1, 0x101, 0, length) == neutral[:length]
        assert usb.complete(ep)[1] == 204 and ep not in usb.armed
        usb.tick(305)
        assert not usb.attached
    print(f"ARM {'HS' if speed == 2 else 'FS'}: {before_tick}/48 first inputs armed inside "
          f"UART service, {sent}/192 input states delivered in four-report bursts")


def basic_buttons(elf, speed, edge):
    board = Board(elf)
    usb = USBHost(board, speed)
    usb.enumerate()
    negotiate(board, 15, 0, 0)
    connect_peer(board, edge=edge)
    usb.tick(1)
    usb.tick(251)
    assert usb.enumerate()[0] == (0x0df2054c if edge else 0x0ce6054c)
    usb.tick(252)
    usb.complete(0x83)

    def send(counter, buttons):
        packet = bytes([0xa1, 1, counter, 128, 128, 128, 8, 0, (counter << 2) | buttons, 34, 56])
        board.l2cap(0x42, packet)

    for counter in range(64):
        for buttons in range(4):
            send(counter, buttons)
            state = usb.complete(0x83)
            assert (state[1], state[5:7], state[8:11]) == (
                counter, bytes([34, 56]), bytes([8, 0, buttons])
            ), (counter, buttons, state[8:11].hex())

    # An Edge paddle mapped to triangle must stay released as the basic
    # counter wraps. Only the newest motion belongs behind the busy endpoint.
    mapping = bytearray(usb.control(0xa1, 1, 0x03fa, 0, 29))
    mapping[1+25] = 11
    usb.control(0x21, 9, 0x03fa, 0, len(mapping), bytes(mapping))
    send(60, 0)
    for counter in (61, 62, 63, 0, 1):
        send(counter, 0)
    current = usb.control(0xa1, 1, 0x0101, 0, 64)
    assert current[1] == 1 and current[8:11] == bytes([8, 0, 0])
    assert usb.complete(0x83)[1] == 60
    assert usb.complete(0x83) == current and 0x83 not in usb.armed


def attach_poll_mode(usb, mode):
    b = usb.b
    usb.enumerate()
    negotiate(b, 15, 0, 0)
    connect_peer(b, edge=True)
    usb.tick(1)
    usb.tick(251)
    usb.enumerate()
    # Change the shipped configuration using the same USB requests as the host.
    settings = bytearray(usb.control(0xA1, 1, 0x3F7, 0, 32)[1:])
    settings[10] = mode
    usb.control(0x21, 9, 0x3F6, 0, 33, bytes([0xF6, 1]) + settings)
    usb.control(0x21, 9, 0x3F6, 0, 2, bytes([0xF6, 3]))
    usb.tick(252)
    usb.tick(502)
    usb.enumerate()


def busy_endpoint(elf, speed, mode):
    b = Board(elf)
    usb = USBHost(b, speed)
    ep = 0x83
    attach_poll_mode(usb, mode)
    now = 503
    usb.tick(now)
    usb.complete(ep)

    def poll():
        nonlocal now
        now += (4, 2, 1, 1)[mode]
        usb.tick(now)
        return usb.complete(ep)

    def fail():
        usb.armed.pop(ep)
        usb.event(7, pack("<BBxxI", ep, 1, 0))

    # A failed in-flight triangle press must be retried byte-for-byte before
    # the queued hat/paddle and its release. EP0 always exposes the last axes.
    b.receive(frame(5))
    usb.tick(now)
    b.receive(frame(6, buttons=1, extra=0x80) + frame(7, buttons=8))
    assert usb.control(0xA1, 1, 0x101, 0, 64)[1] == 8
    fail()
    usb.tick(now)
    fail()
    for x, buttons, extra in ((6, 0x88, 0), (7, 1, 0x80), (8, 8, 0)):
        report = poll()
        assert (report[1], report[8], report[10]) == (x, buttons, extra)

    # One in-flight state plus the newest three transitions and current state.
    b.receive(frame(9))
    usb.tick(now)
    for i in range(10, 19):
        b.receive(frame(i))
    assert [poll()[1] for _ in range(5)] == [10, 16, 17, 18, 19]

    b.receive(frame(20, buttons=8))
    usb.tick(now)
    for i in range(21, 141):
        b.receive(frame(i, buttons=8))
    assert [poll()[1], poll()[1]] == [21, 141]
    if mode == 3:
        assert ep not in usb.armed
    # The link-copy API also accepts unaligned destinations, without touching
    # surrounding bytes. Compare the complete sensor, touch and button report.
    latest = usb.control(0xA1, 1, 0x101, 0, 64)
    for offset in range(4, 8):
        b.cpu.mem_write(SCRATCH, bytes([0xa5]) * 76)
        b.run("ds5_link_input", SCRATCH + offset)
        assert bytes(b.cpu.mem_read(SCRATCH, 76)) == (
            bytes([0xa5]) * offset + latest + bytes([0xa5]) * (12 - offset)
        )
    # Discard buffered changes on a same-peer USB reset and on remapping.
    b.receive(frame(150) + frame(151) + frame(152))
    usb.enumerate()
    assert poll()[1] == 153
    b.receive(frame(153))
    usb.tick(now)
    b.receive(frame(154) + frame(155))
    mapping = bytearray(usb.control(0xA1, 1, 0x3FA, 0, 64))
    mapping[12] = 8  # triangle -> square
    usb.control(0x21, 9, 0x3FA, 0, len(mapping), bytes(mapping))
    assert poll()[8] == 0x88  # original report already owned by the endpoint
    remapped = poll()
    assert remapped[1] == 156 and remapped[8] == 0x18
    print(f"ARM {'HS' if speed else 'FS'}, mode {mode}: busy USB, two retries, Edge buttons, "
          "overflow, analog coalescing, bus reset and remap passed")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("elf")
    parser.add_argument("--reference", help="compare an earlier real-time ELF")
    args = parser.parse_args()
    for speed in (0, 2):
        if args.reference:
            replay(args.reference, speed, reference=True)
        replay(args.elf, speed)
        for edge in (False, True):
            basic_buttons(args.elf, speed, edge)
        for mode in range(4):
            busy_endpoint(args.elf, speed, mode)
