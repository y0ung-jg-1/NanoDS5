"""Compare the gamepad HID fields served by NanoOS to an upstream Pico 2 W UF2."""

import argparse
from collections import defaultdict
from hashlib import sha256
from pathlib import Path
from struct import unpack_from

from test_arm_mouse import USBHost
from test_arm_transport import Board, connect_peer, negotiate

# Published SHA-256, RP2350 block count, and the standard/Edge descriptor offsets.
PICO_IMAGES = {
    "ef2e9594fd5fb462ab7e4b077872630fc4f23e15bac8eb6cf32a6094e6640f6d":
        ("5ecd384", 3105, (0x30704, 0x3053C)),
    "f28bce8b8e900641bd648113cbe2058474d00844849623a2e607d542b7420441":
        ("v0.8.0", 3009, (0x2DE38, 0x2DC70)),
}


def flash_image(path):
    uf2 = path.read_bytes()
    known = PICO_IMAGES.get(sha256(uf2).hexdigest())
    if known is None:
        raise ValueError("Expected the standard upstream v0.8.0 or 5ecd384 Pico 2 W UF2")
    version, blocks, offsets = known
    flash = bytearray()
    for pos in range(0, len(uf2), 512):
        address, size, index, total, family = unpack_from("<5I", uf2, pos + 12)
        if family == 0xE48BFF59:
            assert address == 0x10000000 + len(flash) and size == 256
            assert index * size == len(flash) and total == blocks
            flash.extend(uf2[pos + 32 : pos + 32 + size])
    assert len(flash) == blocks * 256
    return version, offsets, flash


def report_fields(desc):
    # These descriptors use short items, no global push/pop or local delimiters.
    globals_ = [0] * 10
    usages, collections = [], []
    fields = defaultdict(list)
    pos = 0
    while pos < len(desc):
        prefix = desc[pos]
        length = (0, 1, 2, 4)[prefix & 3]
        kind, tag = (prefix >> 2) & 3, prefix >> 4
        assert prefix != 0xFE and pos + 1 + length <= len(desc)
        raw = desc[pos + 1 : pos + 1 + length]
        value = int.from_bytes(raw, "little")
        pos += 1 + length
        if kind == 1:
            assert tag < len(globals_)
            if tag in (1, 3) or (tag in (2, 4) and globals_[tag - 1] < 0):
                value = int.from_bytes(raw, "little", signed=True)
            globals_[tag] = value
        elif kind == 2:
            assert tag in (0, 1, 2)
            usages.append((tag, globals_[0], value))
        else:
            assert kind == 0
            if tag == 10:
                collections.append((value, tuple(usages)))
            elif tag == 12:
                collections.pop()
            else:
                assert tag in (8, 9, 11)
                fields[tag, globals_[8]].append(
                    (tuple(collections), tuple(globals_), tuple(usages), value)
                )
            usages.clear()
    assert not collections and not usages
    return fields


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("elf")
    parser.add_argument("uf2", type=Path)
    args = parser.parse_args()
    version, offsets, flash = flash_image(args.uf2)
    for edge, offset, length in zip((False, True), offsets, (337, 453), strict=True):
        expected = report_fields(flash[offset : offset + length])
        for speed in (0, 2):
            board = Board(args.elf)
            usb = USBHost(board, speed)
            usb.enumerate()
            negotiate(board, 15, 0, 0)
            connect_peer(board, edge)
            usb.tick(1)
            usb.tick(251)
            pid, _ = usb.enumerate()
            assert pid == (0x0DF2054C if edge else 0x0CE6054C)
            desc = usb.control(0x81, 6, 0x2200, 0, 512)
            actual = report_fields(desc)
            for key in actual.keys() | expected.keys():
                assert actual.get(key) == expected.get(key), (hex(pid), speed, key)
            print(f"Pico {version}, {pid:08x} USB speed {speed}: {len(actual)} report/type pairs match")


if __name__ == "__main__":
    main()
