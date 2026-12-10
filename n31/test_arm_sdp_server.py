"""A reconnecting DualSense opens SDP first; the empty server must answer it
without disturbing the HID link."""

import argparse
from struct import pack, unpack_from

from test_arm_mouse import USBHost
from test_arm_transport import Board, connect_peer, negotiate

PAD_SDP = 0x0070
OUR_SDP = 0x0044


def replay(elf, speed):
    b = Board(elf)
    usb = USBHost(b, speed)
    usb.enumerate()
    negotiate(b, 15, 0, 0)
    connect_peer(b)
    usb.tick(1)
    usb.tick(251)
    assert usb.enumerate() == (0x0CE6054C, 5)

    def outgoing():
        packet = b.service(b.run("tusb_time_millis_api"))
        if not packet:
            return None
        assert packet[0] == 2, packet.hex(" ")
        handle, size, length, cid = unpack_from("<HHHH", packet, 1)
        assert handle == 0x2011 and len(packet) == size + 5 == length + 9, packet.hex(" ")
        b.give_credit(1)
        return cid, packet[9:]

    def sig(code, ident, body):
        b.l2cap(1, pack("<BBH", code, ident, len(body)) + body)

    def expect_sig(code, ident, body):
        cid, data = outgoing()
        assert cid == 1 and data == pack("<BBH", code, ident, len(body)) + body, data.hex(" ")

    # Connection Request for SDP while HID is open.
    sig(2, 9, pack("<HH", 0x0001, PAD_SDP))
    expect_sig(3, 9, pack("<HHHH", OUR_SDP, PAD_SDP, 0, 0))
    cid, data = outgoing()
    assert cid == 1 and data[0] == 4 and data[4:] == pack("<HH", PAD_SDP, 0), data.hex(" ")
    sig(5, data[1], pack("<HHH", OUR_SDP, 0, 0))
    sig(4, 10, pack("<HH", OUR_SDP, 0) + bytes([1, 2]) + pack("<H", 672))
    expect_sig(5, 10, pack("<HHH", PAD_SDP, 0, 0))

    def sdp(request, response):
        b.l2cap(OUR_SDP, request)
        cid, data = outgoing()
        assert cid == PAD_SDP and data == response, data.hex(" ")

    sdp(bytes.fromhex("06 00 01 00 0f 35 03 19 11 24 ff ff 35 05 0a 00 00 ff ff 00"),
        bytes.fromhex("07 00 01 00 05 00 02 35 00 00"))
    sdp(bytes.fromhex("02 00 02 00 08 35 03 19 12 00 00 10 00"),
        bytes.fromhex("03 00 02 00 05 00 00 00 00 00"))
    sdp(bytes.fromhex("04 00 03 00 0e 00 01 00 00 00 10 35 05 0a 00 00 ff ff 00"),
        bytes.fromhex("01 00 03 00 02 00 02"))
    sdp(bytes.fromhex("09 00 04 00 00"), bytes.fromhex("01 00 04 00 02 00 03"))

    # Closing SDP leaves HID open: no HCI Disconnect, HID data still flows.
    sig(6, 11, pack("<HH", OUR_SDP, PAD_SDP))
    expect_sig(7, 11, pack("<HH", OUR_SDP, PAD_SDP))
    for t in range(10):
        usb.tick(300 + 100 * t)
        assert outgoing() is None
    assert b.run("ds5_link_product") == 0x0CE6
    b.l2cap(OUR_SDP, bytes.fromhex("02 00 05 00 00"))
    assert outgoing() is None  # the channel is gone

    # Other PSMs are refused rather than left unanswered.
    sig(2, 12, pack("<HH", 0x0003, 0x0071))
    expect_sig(3, 12, pack("<HHHH", 0, 0x0071, 2, 0))
    print(f"ARM {'HS' if speed == 2 else 'FS'}: SDP open/config, search, search-attribute, "
          "attribute and unknown PDUs, close with HID kept and refused PSM passed")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("elf")
    args = parser.parse_args()
    for speed in (0, 2):
        replay(args.elf, speed)
