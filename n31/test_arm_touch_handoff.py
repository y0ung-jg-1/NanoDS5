"""Replay short native touch contacts through the compiled USB gamepad endpoint."""
import argparse
from struct import pack

from test_arm_button_handoff import GamepadHost
from test_arm_input_dispatch import attach_poll_mode
from test_arm_transport import sealed


def verify(elf, speed, mode):
    host = GamepadHost(elf, speed)
    attach_poll_mode(host, mode)
    host.tick(503)
    host.take()
    now = 504

    def send(id1=128, id2=128, x=0, buttons=8, *, second_y=0):
        body = bytearray(75)
        body[:3] = bytes([0xa1, 0x31, 1])
        body[10] = buttons
        body[35:43] = pack("<II", id1 | x << 8, id2 | second_y << 20)
        host.b.l2cap(0x42, sealed(body))

    def decode(report):
        return report[33], report[37], report[34] | (report[35] & 15) << 8, report[8]

    def start():
        nonlocal now
        now += 4
        send()
        host.tick(now)

    def drain(expected, read=decode):
        for sample in expected:
            # A pending edge must stage at the previous transfer's completion.
            assert host.dwc.staged, (mode, sample)
            actual = read(host.take())
            assert actual == sample, (mode, actual, sample)
        assert not host.dwc.staged

    start()
    send(7, x=30)
    for x in range(45, 750, 15):
        send(7, x=x)
    send(7, x=750)
    send(0x87)
    latest = decode(host.control(0xa1, 1, 0x101, 0, 64))
    assert latest == (0x87, 128, 0, 8)
    drain([(128,128,0,8), (7,128,30,8), (7,128,750,8), latest])

    start()
    send(9, x=1)
    send(9, 11, 2)
    send(12, 11, 3)
    send(0x8c, 0x8b)
    drain([(128,128,0,8), (9,128,1,8), (9,11,2,8), (12,11,3,8), (0x8c,0x8b,0,8)])

    # Slot two moves vertically while slot one remains held. Its starting
    # coordinate and last coordinate survive direct replacement by a new ID.
    start()
    send(1)
    assert decode(host.take()) == (128,128,0,8)
    send(1, 11, second_y=1000)
    for y in range(900, 100, -50):
        send(1, 11, second_y=y)
    send(1, 12, second_y=300)
    drain([(1,128,0), (1,11,1000), (1,11,150), (1,12,300)],
          lambda report: (report[33], report[37], int.from_bytes(report[37:41], "little") >> 20))

    # Returning to an already submitted position before lift needs no extra
    # packet. An old intermediate position must not be replayed on release.
    start()
    send(4, x=80)
    assert decode(host.take()) == (128,128,0,8)
    send(4, x=160)
    send(4, x=80)
    send()
    drain([(4,128,80,8), (128,128,0,8)])

    # A saturated queue preserves three button edges across additional touches.
    start()
    send(buttons=0x88)
    send(buttons=8)
    send(buttons=0x28)
    for finger in range(1,8):
        send(finger, buttons=0x28)
    send(buttons=8)
    drain([(128,128,0,8), (128,128,0,0x88), (128,128,0,8), (128,128,0,0x28), (128,128,0,8)])

    # Reuse a middle slot for a new button edge, leaving older button reports
    # and the newer contact snapshot in chronological order.
    start()
    send(buttons=0x88)
    send(3, buttons=0x88)
    send(5, buttons=0x88)
    send(5, buttons=8)
    send()
    drain([(128,128,0,8), (128,128,0,0x88), (5,128,0,0x88), (5,128,0,8), (128,128,0,8)])

    # Changing unused IDs while both slots are up must not generate a backlog.
    start()
    for finger in range(129,145):
        send(finger, finger)
    assert decode(host.take()) == (128,128,0,8)
    host.tick(now+4)
    drain([(144,144,0,8)])
    print(f"{'FS' if speed == 0 else 'HS'} mode {mode}: tap, slide, second finger, replacement and overflow passed")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("elf")
    args = parser.parse_args()
    for speed in (0,2):
        for mode in range(4):
            verify(args.elf, speed, mode)
