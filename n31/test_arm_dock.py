"""Drive the dock flag from a synthetic DualSense through a linked NanoOS image."""

import argparse
from struct import pack

from test_arm_mouse import USBHost
from test_arm_speaker import drain
from test_arm_transport import TIMER, Board, connect_peer, negotiate, sealed

DISCONNECT = bytes.fromhex("01 06 04 03 11 00 13")


def replay(elf, speed, edge):
    board = Board(elf)
    usb = USBHost(board, speed)
    usb.enumerate()
    negotiate(board, 15, 0, 0)
    connect_peer(board, edge=edge)
    usb.tick(1)
    usb.tick(251)
    native = ((0x0DF2 if edge else 0x0CE6) << 16) | 0x054C
    assert usb.enumerate()[0] == native

    def config(value):
        previous = bytearray(usb.control(0xC1, 1, 0xF7, 4, 31))
        prefix = previous[:24]
        prefix[8] = 0  # disable the independent inactivity timeout
        prefix[23] = value
        usb.control(0x21, 9, 0x03F6, 0, 26, b"\xf6\x01" + prefix)
        previous[8] = 0
        previous[23] = int(value == 1)
        assert usb.control(0xA1, 1, 0x03F7, 0, 32) == b"\xf7" + previous

    def clock(us):
        board.cpu.mem_write(TIMER + 0x84, pack("<I", us & 0xFFFFFFFF))

    def report(us, status, flags=1, bad_crc=False, buttons=8):
        clock(us)
        body = bytearray(75)
        body[:7] = bytes([0xA1, 0x31, flags, 128, 128, 128, 128])
        body[10] = buttons
        body[56] = status
        packet = bytearray(sealed(body))
        if bad_crc:
            packet[-1] ^= 1
        board.l2cap(0x42, packet)

    def service():
        return board.service(board.run("tusb_time_millis_api"))

    def credit(n):
        board.receive(bytes([4, 0x0E, 3, n, 0, 0]))

    assert usb.control(0xC1, 1, 0xF7, 4, 31)[23:25] == b"\x00\x00"
    credit(1)
    for us in (300_000, 2_300_000):
        report(us, 0x40)
        assert not service()
    config(1)
    report(3_000_000, 0x40)
    report(4_999_999, 0x40)
    assert not service()
    # Cable flags, microphone and headset do not establish dock contact.
    for i, status in enumerate((0x38, 0x10, 0x3B, 0)):
        at = 5_000_000 + 2_100_000 * i
        report(at, status)
        report(at + 2_000_000, status)
        assert not service()
    t = 0xFFFFFFFF - 1_000_000
    report(t, 0x40)
    report(t + 2_000_000, 0x40, bad_crc=True)
    report(t + 2_000_000, 0x40, flags=2)
    board.l2cap(0x42, bytes([0xA1, 1]) + bytes(9))
    assert not service()
    # A dock removal during command backpressure cancels the decision.
    credit(0)
    report(t + 2_000_000, 0x40)
    assert not service()
    report(t + 2_000_001, 0)
    credit(1)
    assert not service()
    t += 3_000_000
    report(t, 0x40)
    credit(0)
    report(t + 2_000_000, 0x40)
    config(2)  # Pico normalizes invalid boolean values to disabled.
    config(1)
    credit(1)
    assert not service()
    t = (2 << 32) - 1_000_000  # require positive confirmation across a wrap
    report(t, 0x40)
    assert not service()
    report(t + 1_999_999, 0x40)
    assert not service()
    report(t + 2_000_000, 0x40)
    assert service() == DISCONNECT
    # Games can still write to the configured USB interface while HCI is
    # settling. A rejected disconnect must resume those outputs in order.
    for tag in (17, 23):
        usb.control(0x21, 9, 0x0202, 0, 5, bytes([2, 3, 0, tag, tag + 1]))
    report(t + 2_000_001, 0x40, buttons=0x88)
    assert usb.control(0xa1, 1, 0x0101, 0, 64)[8] == 0x88
    assert not service(), "new game output started after HCI Disconnect"
    if edge:
        board.receive(bytes.fromhex("04 0f 04 00 01 06 04"))
        assert not service()
        board.receive(bytes.fromhex("04 05 04 0c 11 00 00"))  # completion failed
    else:
        board.receive(bytes.fromhex("04 0f 04 0c 01 06 04"))  # command rejected
    for tag in (17, 23):
        wire = drain(board, 79)
        assert wire[6:8] == bytes([tag, tag + 1])
    assert not service()
    t += 2_100_000
    report(t, 0x40)
    report(t + 1_999_999, 0x40)
    assert not service()
    report(t + 2_000_000, 0x40)
    assert service() == DISCONNECT
    board.receive(bytes.fromhex("04 0f 04 00 01 06 04"))
    usb.complete(4, bytes([2, 3, 0, 31, 32]))
    assert not service(), "new rumble started before Disconnection Complete"
    board.receive(bytes.fromhex("04 05 04 00 11 00 16"))
    assert board.run("ds5_nano_idle_sleeping") and not board.run("ds5_link_product")
    board.run("gamepad_update", 0)
    assert not usb.attached
    clock(t + 2_251_000)
    board.run("gamepad_update", 0)
    assert usb.enumerate()[0] == 0x4002CAFE
    # Preserve configuration, but start a fresh contact window for the next peer.
    connect_peer(board, edge=edge)
    board.run("gamepad_update", 0)
    clock(t + 2_502_000)
    board.run("gamepad_update", 0)
    assert usb.enumerate()[0] == native
    assert usb.control(0xC1, 1, 0xF7, 4, 31)[23] == 1
    report(t + 2_502_001, 0x40)
    assert not service()
    print(f"ARM {'HS' if speed == 2 else 'FS'}, {'Edge' if edge else 'standard'}: "
          "dock timing, cable flags, cancellation, HCI refusal and reconnect passed")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("elf")
    args = parser.parse_args()
    for speed in (0, 2):
        for edge in (False, True):
            replay(args.elf, speed, edge)
