"""N31_UNBONDED_WAKE: after a kernel restart without keys, listen for the
configured pad, let it reconnect by itself and pair again (Just Works).

The pad is the one compiled in, or else one the settings screen remembered
(ds5_nano_set_peer); with neither, the kernel searches instead."""

import argparse
from struct import pack

from test_arm_mouse import USBHost
from test_arm_transport import Board, SCRATCH, negotiate

SCAN_ON = bytes.fromhex("01 1a 0c 01 02")
PAGE_ACTIVITY = bytes.fromhex("01 1c 0c 04 12 00 12 00")
PAGE_INTERLACED = bytes.fromhex("01 47 0c 01 01")
OTHER = bytes.fromhex("01 02 03 04 05 c2")
KEY = bytes(range(16, 32))
REMEMBERED = bytes.fromhex("36 35 34 33 32 31")
INQUIRY = bytes.fromhex("01 01 04 05 33 8b 9e 08 00")


def replay(elf, speed, remembered=None):
    link = 0x000B
    b = Board(elf)
    usb = USBHost(b, speed)
    usb.enumerate()
    if remembered:
        b.cpu.mem_write(SCRATCH, remembered)
        b.run("ds5_nano_set_peer", SCRATCH)
    negotiate(b, 15, 0, 0)
    pad = bytes(b.cpu.mem_read(b.symbols["cfg_addr"], 6))

    def event(code, data):
        b.receive(bytes([4, code, len(data)]) + data)
        return b.take()

    def status(op, error=0):
        assert not event(0x0F, pack("<BBH", error, 1, op))

    def outgoing():
        return b.service(b.run("tusb_time_millis_api"))

    b.complete(0x0C01, 0)
    assert b.take() == bytes.fromhex("01 56 0c 01 01")
    b.complete(0x0C56, 0)
    assert b.take() == bytes.fromhex("01 45 0c 01 02")
    b.complete(0x0C45, 0)
    if not any(pad):
        # No pad configured or remembered: search for one in pairing mode.
        assert b.take() == INQUIRY and not b.run("ds5_nano_wake_listening")
        return False
    # No key yet: listen for the configured pad instead of paging it.
    assert not b.take()
    assert outgoing() == SCAN_ON
    b.complete(0x0C1A, 0)
    assert outgoing() == PAGE_ACTIVITY
    b.complete(0x0C1C, 0)
    assert outgoing() == PAGE_INTERLACED
    b.complete(0x0C47, 0)
    assert b.run("ds5_nano_wake_listening") and not outgoing()

    # Any other unbonded gamepad is ignored.
    assert not event(4, OTHER + bytes([8, 5, 0, 1]))
    assert not outgoing()
    assert not event(4, pad + bytes([8, 5, 0, 1]))
    assert outgoing() == bytes.fromhex("01 09 04 07") + pad + b"\x01"
    status(0x0409)
    auth = bytes.fromhex("01 11 04 02") + pack("<H", link)
    assert event(3, pack("<BH", 0, link) + pad + bytes([1, 0])) == auth
    status(0x0411)
    assert event(0x17, pad) == bytes.fromhex("01 0c 04 06") + pad
    b.complete(0x040C, 0, pad)
    assert event(0x31, pad) == bytes.fromhex("01 2b 04 09") + pad + bytes([3, 0, 4])
    b.complete(0x042B, 0, pad)
    assert not event(0x32, pad + bytes([3, 0, 4]))
    assert event(0x33, pad + pack("<I", 123456)) == bytes.fromhex("01 2c 04 06") + pad
    b.complete(0x042C, 0, pad)
    assert not event(0x36, bytes([0]) + pad)
    assert not event(0x18, pad + KEY + bytes([4]))
    assert b.run("bond_index", b.symbols["cfg_addr"]) == 0
    assert event(6, pack("<BH", 0, link)) == bytes.fromhex("01 13 04 03") + pack("<HB", link, 1)
    status(0x0413)
    assert not event(8, pack("<BHB", 0, link, 1))
    assert b.cpu.mem_read(b.symbols["bt"], 4) == pack("<I", 8)  # BT_CTRL
    print(f"ARM {'HS' if speed == 2 else 'FS'}: boot listening, other pad ignored, "
          f"{'remembered' if remembered else 'configured'} pad accepted without a key, "
          "Just Works pairing, key stored and encryption passed")
    return True


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("elf")
    args = parser.parse_args()
    for speed in (0, 2):
        if not replay(args.elf, speed):
            print(f"ARM {'HS' if speed == 2 else 'FS'}: no pad configured, inquiry at boot")
            replay(args.elf, speed, REMEMBERED)
