"""Exercise both status interfaces and HCI command flow in the linked NanoOS ELF."""

import argparse
from struct import pack

from test_arm_mouse import connect_mouse


def replay(elf, speed):
    b, usb = connect_mouse(elf, speed)
    version = usb.control(0xC1, 1, 0xF8, 4, 63)
    assert version.startswith(b"nanoos-") and len(version) > 7
    assert usb.control(0xA1, 1, 0x03F8, 0, 64) == b"\xf8" + version
    assert usb.control(0xA1, 1, 0x03F8, 0, 3) == b"\xf8na"
    read_rssi = bytes.fromhex("01 05 14 02 11 00")

    def cached():
        return int.from_bytes(usb.control(0xC1, 1, 0xF9, 4, 1), "little", signed=True)

    def complete(value, handle=17, status=0):
        b.complete(0x1405, status, pack("<Hb", handle, value))

    # The model finished its staged setup with no HCI command credits.
    assert cached() == 0 and not b.service(600)
    b.receive(bytes.fromhex("04 0e 03 01 00 00"))
    b.fifo_space = 2
    assert b.service(601) == read_rssi[:2]
    assert cached() == 0 and not b.service(602)
    b.fifo_space = 1024
    assert b.service(603) == read_rssi[2:]
    complete(-50, handle=18)
    assert cached() == 0 and not b.service(711)
    complete(-19)
    assert cached() == -19 and b.service(711) == read_rssi
    complete(0, status=1)
    assert cached() == -19 and not b.service(810)
    assert b.service(811) == read_rssi
    complete(127)  # Bluetooth's signal-unavailable sentinel.
    assert cached() == -19 and b.service(911) == read_rssi
    complete(0)
    assert cached() == 0 and b.service(1011) == read_rssi
    complete(8)
    assert cached() == 8 and b.service(1111) == read_rssi
    b.receive(bytes.fromhex("04 0f 04 0c 01 05 14"))  # Status error, one credit.
    assert cached() == 8 and b.service(1211) == read_rssi

    # A disconnect and immediate reuse of the same handle cannot publish the
    # previous connection's late response. The next request receives its own.
    b.run("link_clear")
    assert b.run("ds5_nano_read_rssi") == 0
    assert not b.service(1311)
    complete(-62)
    assert b.run("ds5_nano_read_rssi") == 0
    assert b.service(1312) == read_rssi
    complete(-24)
    assert b.run("ds5_nano_read_rssi") & 255 == 232
    print(f"ARM {'HS' if speed == 2 else 'FS'}: {version.decode()}, RSSI credits, partial "
          "UART, signed results, invalid readings and link replacement passed")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("elf")
    args = parser.parse_args()
    for speed in (0, 2):
        replay(args.elf, speed)
