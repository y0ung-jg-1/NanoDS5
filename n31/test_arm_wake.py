"""Exercise a bonded controller's incoming Classic connection through to USB HID."""

import argparse
from struct import pack, unpack_from

from test_arm_host_wake import observe_wake_pulse, reenumerate, set_wake
from test_arm_mouse import USBHost
from test_arm_transport import Board, connect_peer, negotiate, reassemble, sealed
from test_arm_wake_keyboard import strokes

PEER = bytes.fromhex("01 02 03 04 05 c2")
KEY = bytes(range(16))
SCAN_ON = bytes.fromhex("01 1a 0c 01 02")
SCAN_OFF = bytes.fromhex("01 1a 0c 01 00")
PAGE_ACTIVITY = bytes.fromhex("01 1c 0c 04 12 00 12 00")
PAGE_INTERLACED = bytes.fromhex("01 47 0c 01 01")


def replay(elf, speed, host_sleep=False, loss_reason=None):
    # The controller chooses its ACL handle, including either endpoint of the legal range.
    link = 0x0000 if speed == 0 else 0x0eff
    b = Board(elf)
    usb = USBHost(b, speed)
    pulses = observe_wake_pulse(b) if host_sleep else []
    usb.enumerate()
    negotiate(b, 15, 0, 0)
    connect_peer(b)
    b.cpu.mem_write(b.symbols["cfg_addr"], PEER)  # target of the red-light test build
    b.cpu.mem_write(b.symbols["bt"] + 12, PEER)  # previous paired link
    usb.tick(1)
    usb.tick(251)
    assert usb.enumerate() == (0x0CE6054C, 5)

    def event(code, data):
        b.receive(bytes([4, code, len(data)]) + data)
        return b.take()

    if "ds5_nano_mode_snapshot" in b.symbols:
        assert not event(0x14, pack("<BHBH", 0, 17, 2, 64))

    def status(op, error=0):
        assert not event(0x0F, pack("<BBH", error, 1, op))

    def request(addr=PEER, major=5, kind=1):
        assert not event(4, addr + bytes([8, major, 0, kind]))

    def conn_complete():
        return event(3, pack("<BH", 0, link) + PEER + bytes([1, 0]))

    def disconnected(reason=0x16, handle=link):
        assert not event(5, pack("<BHB", 0, handle, reason))

    def outgoing():
        return b.service(b.run("tusb_time_millis_api"))

    def interrupt(size, handle=link, cid=0x73):
        fragments = bytearray()
        for _ in range((size + 4 + 26) // 27):
            b.fifo_space = 1024  # the UART drained between HCI packet credits
            data = outgoing()
            assert data
            fragments.extend(data)
            b.give_credit(1, handle)
        packet = reassemble(fragments, size, cid, handle)
        assert packet == sealed(packet[:-4])
        return packet

    # The firmware learns the test key from HCI, just as on the prior pairing.
    assert not event(0x18, PEER + KEY + bytes([4]))
    neutral = bytearray(75)
    neutral[:7] = bytes([0xA1, 0x31, 1, 128, 128, 128, 128])
    neutral[10] = 8
    if loss_reason is not None:
        # An active bonded pad disappears without an orderly HID close. An
        # error completion or an event for another link must leave this one up.
        usb.tick(60_500)
        status(0)  # idle controller has returned its HCI command credit
        if loss_reason == 8:
            usb.control(1, 11, 1, 3, 0)
            assert interrupt(143, 17, 0x61)[3:6] == bytes([0x91, 1, 3])
        disconnected(handle=link, reason=loss_reason)
        assert not event(5, pack("<BHB", 1, 17, loss_reason))
        assert b.run("ds5_link_product") == 0x0CE6
        disconnected(handle=17, reason=loss_reason)
        assert not b.run("ds5_link_product") and b.run("ds5_nano_idle_sleeping")
    else:
        if host_sleep:
            set_wake(usb, 1)
            reenumerate(usb, 252)
            usb.control(0, 3, 1, 0, 0)
            usb.tick(57_500)
            usb.event(4, b"")
            status(0)
            usb.tick(60_499)
            assert not outgoing()
        else:
            config = bytearray(usb.control(0xC1, 1, 0xF7, 4, 9))
            config[8] = 1
            usb.control(0x41, 2, 0xF6, 4, 10, b"\x01" + config)
        usb.tick(60_500)
        b.l2cap(0x42, sealed(neutral))
        status(0)
        assert outgoing() == bytes.fromhex("01 06 04 03 11 00 13")
        status(0x0406)
        disconnected(handle=17)
    usb.tick(60_501)
    usb.tick(60_751)
    if host_sleep:
        assert usb.attached and not pulses and b.run("tud_suspended")
    else:
        assert usb.enumerate() == (0x4002CAFE, 1)
    assert not b.run("ds5_nano_wake_listening")

    # The scan command and address reply must both survive a short UART write.
    b.fifo_space = 2
    assert outgoing() == SCAN_ON[:2] and not outgoing()
    b.fifo_space = 1024
    assert outgoing() == SCAN_ON[2:]
    b.complete(0x0C1A, 0x0C)
    assert not outgoing()
    usb.tick(61_750)
    assert not outgoing()
    usb.tick(61_751)
    assert outgoing() == SCAN_ON
    b.complete(0x0C1A, 0)
    assert b.run("ds5_nano_wake_listening")
    # The controller can already be paged. Configuration must respect HCI
    # credits, short UART writes and exact command completion opcodes.
    assert not event(0x0E, bytes.fromhex("00 00 00"))
    assert not outgoing()
    status(0)
    b.fifo_space = 3
    assert outgoing() == PAGE_ACTIVITY[:3] and not outgoing()
    b.fifo_space = 1024
    assert outgoing() == PAGE_ACTIVITY[3:]
    b.complete(0x0C47, 0)  # stale completion for the other setting
    status(0x0C1C)  # a successful Command Status is not a completion
    assert not outgoing()
    if host_sleep:
        status(0x0C1C, 1)  # controller does not support the timing command
    else:
        b.complete(0x0C1C, 0)
    assert outgoing() == PAGE_INTERLACED
    status(0)  # radio can accept a second outstanding command
    request(addr=PEER[::-1])
    request(major=4)
    request(kind=0)
    assert not outgoing()
    accept = bytes.fromhex("01 09 04 07") + PEER + b"\x01"
    request()
    b.fifo_space = 3
    assert outgoing() == accept[:3]
    assert not outgoing()
    b.fifo_space = 1024
    assert outgoing() == accept[3:]
    # A pending scan option cannot delay accepting a known controller.
    b.complete(0x0C47, 0x11 if speed == 0 else 0)
    status(0x0409, 0x0C)
    assert b.run("ds5_nano_wake_listening") and not outgoing()

    request()
    assert outgoing() == accept
    status(0x0409)
    auth = bytes.fromhex("01 11 04 02") + pack("<H", link)
    assert conn_complete() == auth
    status(0x0411)
    # If the peer has lost the bond, wait for explicit pairing.
    assert event(0x31, PEER) == bytes.fromhex("01 06 04 03") + pack("<HB", link, 0x13)
    status(0x0406)
    disconnected()
    assert b.run("ds5_nano_wake_listening") and not outgoing()
    request()
    assert outgoing() == accept
    status(0x0409)
    assert conn_complete() == auth
    status(0x0411)
    assert event(0x17, PEER) == bytes.fromhex("01 0b 04 16") + PEER + KEY
    b.complete(0x040B, 0, PEER)
    assert event(6, pack("<BH", 0, link)) == bytes.fromhex("01 13 04 03") + pack(
        "<HB", link, 1
    )
    status(0x0413)
    assert not event(8, pack("<BHB", 0, link, 1))
    assert not b.run("ds5_link_product")

    def sig(code, ident, body):
        b.l2cap(1, pack("<BBH", code, ident, len(body)) + body, link)

    def acl(packet, cid):
        handle, size, length, channel = unpack_from("<HHHH", packet, 1)
        assert packet[:1] == b"\x02" and handle == link | 0x2000
        assert len(packet) == size + 5 == length + 9 and cid == channel
        b.give_credit(1, link)
        return packet[9:]

    mtu = {0x14: 79, 0x22: 142, 0x08: 143}.get(loss_reason, 672)
    for i, psm in enumerate((0x11, 0x13)):
        local, remote = 0x41 + i, 0x72 + i
        sig(2, 9, pack("<HH", psm, remote))
        assert acl(outgoing(), 1) == pack("<BBHHHHH", 3, 9, 8, local, remote, 0, 0)
        config_req = acl(outgoing(), 1)
        assert config_req[0] == 4 and config_req[2:] == pack("<HHH", 4, remote, 0)
        sig(4, 10, pack("<HHBBH", local, 0, 1, 2, mtu if i else 672))
        assert acl(outgoing(), 1) == pack("<BBHHHH", 5, 10, 6, remote, 0, 0)
        sig(5, config_req[1], pack("<HHH", local, 0, 0))
    first = outgoing()
    assert first.startswith(SCAN_OFF)
    b.complete(0x0C1A, 0x0C if speed == 0 else 0)
    assert not b.run("ds5_nano_wake_listening")
    frame = first[len(SCAN_OFF) :]
    for rid, size in ((5, 41), (9, 20), (0x20, 64)):
        assert not b.run("ds5_link_product")
        assert acl(frame or outgoing(), 0x72) == bytes([0x43, rid])
        if rid == 9 and loss_reason == 0x22 and speed == 2:
            # Miss two feature replies while USB remains in its waiting profile.
            start = b.run("tusb_time_millis_api")
            for elapsed in (800, 2400):
                assert not b.service(start + elapsed - 1)
                assert acl(b.service(start + elapsed), 0x72) == bytes([0x43, rid])
            assert not b.run("ds5_link_product") and usb.attached
        frame = b""
        feature = bytearray([0xA3, rid]) + bytes(size - 5)
        feature[3] = 0x56  # Identify the new peer-session's cache.
        b.l2cap(0x41, sealed(feature), link)
    # On every new peer, including a fresh link after active recording, the
    # connection state precedes game output and uses the negotiated channel.
    startup = interrupt(143 if mtu >= 143 else 79)
    prefix = bytes.fromhex("a2 32 10 90 3f") if mtu >= 143 else bytes.fromhex("a2 31 00 10")
    assert startup.startswith(prefix)
    state = startup[len(prefix):]
    assert (state[0], state[1], state[7], state[38], state[41]) == (128, 4, 8, 3, 2)
    assert state[44:47] == bytes.fromhex("b6 00 00")
    if mtu >= 143:
        assert interrupt(143)[3:6] == bytes([0x91, 1, 2])  # new USB mic starts closed
    assert acl(outgoing(), 0x72) == bytes([0x43, 0x22])
    if speed == 2:
        b.l2cap(0x41, bytes([0xa3, 0x22, 0x36]), link)
    usb.tick(61_760)
    if host_sleep:
        assert usb.attached and [level for level, _ in pulses] == [1, 0]
        assert 1000 <= pulses[1][1] - pulses[0][1] <= 15000
        usb.event(5, b"")
        resume = b.run("tusb_time_millis_api")
        strokes(usb, resume, bytes([0, 0, 0x68]) + bytes(5))
        usb.tick(resume + 2000)
        assert not usb.attached
        usb.tick(resume + 2250)
    else:
        usb.tick(62_012)
    assert usb.enumerate() == (0x0CE6054C, 6 if host_sleep else 5)
    if speed == 2:
        assert usb.control(0xa1, 1, 0x322, 0, 64) == bytes([0x22, 0x36])
    if "ds5_nano_mode_snapshot" in b.symbols:
        snapshot = usb.control(0xC1, 0x53, 1, 4, 128)
        assert snapshot[92:100] == b"LNK1" + bytes(4)  # reconnected ACL starts Active
    assert usb.control(0xA1, 1, 0x0320, 0, 64) == sealed(feature)[1:]
    assert usb.control(0x81, 10, 0, 3, 1) == bytes(1)
    if loss_reason == 8:
        usb.control(1, 11, 1, 3, 0)
        mic_on = interrupt(143)
        assert mic_on[3:6] == bytes([0x91, 1, 3])
        usb.control(1, 11, 0, 3, 0)
        assert interrupt(143)[3:6] == bytes([0x91, 1, 2])
    neutral[3], neutral[10] = 7, 0x88
    b.l2cap(0x42, sealed(neutral), link)
    usb.tick(b.run("tusb_time_millis_api") + 1)
    report = usb.complete(0x83)
    assert len(report) == 64 and (report[0], report[1], report[8]) == (1, 7, 0x88)
    if speed == 0:
        if not host_sleep:
            assert not outgoing()
        usb.tick(max(62_751, b.run("tusb_time_millis_api")))
        assert outgoing() == SCAN_OFF
        b.complete(0x0C1A, 0)
    else:
        assert not outgoing()
    # The saved colour is sent on this newly negotiated interrupt channel.
    # The setup report releases the startup animation before the colour write.
    setup_tick = 73_751
    if loss_reason is not None:
        setup_tick = b.run("tusb_time_millis_api") + 1
        usb.tick(setup_tick)
        # HIDP input offset 30 becomes offset 28 in the wired report.
        neutral[30:34] = pack("<I", 10_199_999)
        b.l2cap(0x42, sealed(neutral), link)
        assert not outgoing()
        neutral[30:34] = pack("<I", 10_200_000)
        broken = bytearray(sealed(neutral))
        broken[-1] ^= 1
        b.l2cap(0x42, broken, link)
        assert not outgoing()
        b.l2cap(0x42, sealed(neutral), link)
    for tick, setup in ((setup_tick, True), (setup_tick + 100, False)):
        usb.tick(tick)
        hid = interrupt(79)
        assert hid[:2] == bytes.fromhex("a2 31")
        if setup:
            assert hid[42] == hid[45] == 2
        else:
            assert hid[5] == 4 and hid[48:51] == bytes.fromhex("b6 00 00")
    if speed == 0:
        # The controller may close HID before turning off its radio.
        sig(6, 13, pack("<HH", 0x42, 0x73))
        assert acl(outgoing(), 1) == pack("<BBHHH", 7, 13, 4, 0x42, 0x73)
        assert outgoing() == bytes.fromhex("01 06 04 03") + pack("<HB", link, 0x13)
        status(0x0406)
        disconnected()
    else:
        disconnected(reason=0x15)
    assert b.run("ds5_nano_idle_sleeping") and outgoing() == SCAN_ON
    b.complete(0x0C1A, 0)
    assert b.run("ds5_nano_wake_listening")
    assert not outgoing()  # no repeated programming on the second ACL session
    # The settings and the scan-enable bit are controller-wide and revert
    # together on HCI Reset. Stale pre-reset replies cannot confirm setup.
    b.complete(0x0C03, 0)
    assert not b.run("ds5_nano_wake_listening")
    assert outgoing() == SCAN_ON
    b.complete(0x0C1C, 0)
    assert not outgoing()
    b.complete(0x0C1A, 0)
    assert outgoing() == PAGE_ACTIVITY
    b.complete(0x0C1C, 0)
    assert outgoing() == PAGE_INTERLACED
    b.complete(0x0C47, 0)
    assert not outgoing() and b.run("ds5_nano_wake_listening")
    scenario = f"link loss 0x{loss_reason:02x}" if loss_reason else (
        "host suspend/remote wake" if host_sleep else "idle"
    )
    print(
        f"ARM {'HS' if speed == 2 else 'FS'}, {scenario}, handle {link:#06x}: bonded incoming ACL, auth and "
        "encryption, two HID channels, three fresh features, USB stick/triangle, red light, page scan setup/fallback and reset passed"
    )


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("elf")
    args = parser.parse_args()
    for speed in (0, 2):
        replay(args.elf, speed)
        replay(args.elf, speed, host_sleep=True)
        for loss in (0x08, 0x14, 0x22):
            replay(args.elf, speed, loss_reason=loss)
