"""Replay inquiry, SDP Device ID and HID discovery through the NanoOS H4 driver."""
import argparse
from struct import pack, unpack_from

from test_arm_mouse import USBHost
from test_arm_transport import Board, TIMER, negotiate, sealed

PEER = bytes.fromhex("31 32 33 34 35 36")
OTHER = bytes.fromhex("21 22 23 24 25 26")
INQUIRY = bytes.fromhex("01 01 04 05 33 8b 9e 08 00")
CANCEL = bytes.fromhex("01 02 04 00")
AUTH = bytes.fromhex("01 11 04 02 11 00")
DISCONNECT = bytes.fromhex("01 06 04 03 11 00 13")
PAD = bytes.fromhex("08 05 00")
AUDIO = bytes.fromhex("04 04 20")


def event(b, code, data):
    b.receive(bytes([4, code, len(data)]) + data)
    return b.take()


def status(b, opcode, result=0):
    return event(b, 15, pack("<BBH", result, 1, opcode))


def start(elf, speed, mode_result=0, direct=False, board=None):
    b = Board(elf) if board is None else board
    usb = USBHost(b, speed)
    usb.enumerate()
    negotiate(b, 15, 0, 0)
    b.complete(0x0c01, 0)
    assert b.take() == bytes.fromhex("01 56 0c 01 01")
    b.complete(0x0c56, 0)
    assert b.take() == bytes.fromhex("01 45 0c 01 02")
    b.complete(0x0c45, mode_result)
    if direct:
        preset = bytes(b.cpu.mem_read(b.symbols["cfg_addr"], 6))
        assert any(preset) and b.take() == page_command(preset)
    else:
        assert b.take() == INQUIRY
        assert not status(b, 0x0401)
    return b, usb


def advert(addr, cod, fields):
    return (b"\x01" + addr + bytes([1, 0]) + cod + bytes(3)
            + fields.ljust(240, b"\x00"))


def name(label, kind=9):
    return bytes([1+len(label), kind]) + label


def page_command(addr):
    return bytes.fromhex("01 05 04 0d") + addr + bytes.fromhex("18 cc 01 00 00 00 01")


def connected(b, peer=PEER):
    assert not status(b, 0x0405)
    return event(b, 3, b"\x00\x11\x00" + peer + b"\x01\x00")


def select(b, label, peer=PEER):
    assert not event(b, 0x2f, advert(OTHER, PAD, name(b"Keyboard")))
    assert not event(b, 0x2f, advert(OTHER, AUDIO, name(b"Wireless Controller")))
    assert not event(b, 0x2f, advert(OTHER, PAD, name(b"DualSense",8)+name(b"Keyboard")))
    assert event(b, 0x2f, advert(peer, PAD, name(label))) == CANCEL
    assert not event(b, 0x2f, advert(OTHER, PAD, name(b"DualSense Edge Wireless Controller")))
    b.complete(0x0402, 0)
    assert b.take() == page_command(peer)


def sig(b, code, ident, data):
    b.l2cap(1, pack("<BBH", code, ident, len(data))+data)


def outgoing(b, cid, wire=None):
    if wire is None:
        wire = b.service()
    assert wire[0:3] == bytes.fromhex("02 11 20"), wire
    total, channel = unpack_from("<HH", wire, 5)
    assert channel == cid
    data = bytearray(wire[9:])
    b.give_credit(1)
    while len(data) < total:
        wire = b.service()
        assert wire[:3] == bytes.fromhex("02 11 10")
        data.extend(wire[5:])
        b.give_credit(1)
    assert len(data) == total
    return data


def configuration(b):
    req = outgoing(b, 1)
    assert req[:1] == b"\x02" and req[2:] == bytes.fromhex("04 00 01 00 43 00")
    sig(b, 3, req[1], pack("<HHHH", 0, 0x43, 1, 0))
    assert not b.service()
    sig(b, 3, req[1], pack("<HHHH", 0x71, 0x43, 0, 0))
    cfg = outgoing(b, 1)
    assert cfg[0] == 4 and cfg[2:] == bytes.fromhex("04 00 71 00 00 00")
    sig(b, 5, cfg[1], pack("<HHH", 0x43, 0, 4))
    assert not b.service()
    sig(b, 4, 10, pack("<HH",0x43,0)+bytes.fromhex("17 01 55"))
    assert outgoing(b,1) == bytes.fromhex("05 0a 09 00 71 00 00 00 03 00 17 01 55")
    sig(b, 4, 10, pack("<HH",0x43,1)+bytes.fromhex("01 02"))
    assert outgoing(b,1) == bytes.fromhex("05 0a 06 00 71 00 01 00 00 00")
    sig(b, 4, 11, pack("<HHH", 0x43, 0, 672))
    assert outgoing(b, 1) == bytes.fromhex("05 0b 06 00 71 00 00 00 00 00")
    sig(b, 5, cfg[1], pack("<HHH", 0x43, 0, 0))


def query(b, token=b""):
    req = outgoing(b, 0x71)
    assert req[0] == 6 and int.from_bytes(req[3:5], "big") == len(req)-5
    assert req[5:23] == bytes.fromhex("35 03 19 12 00 00 ff 35 09 09 02 01 09 02 02 09 02 05")
    assert req[23:] == bytes([len(token)]) + token
    return int.from_bytes(req[1:3], "big")


def reply(b, transaction, data, token=b""):
    params = pack(">H", len(data)) + data + bytes([len(token)]) + token
    b.l2cap(0x43, pack(">BHH", 7, transaction, len(params)) + params)


def record(fields):
    attrs = b"".join(pack(">BHBH", 9, k, 9, v) for k, v in fields)
    return bytes([0x36, 0, len(attrs)]) + attrs


IDENTITY = [(0x201, 0x054c), (0x202, 0x0ce6), (0x205, 2)]


def probe(b, records, valid, peer=PEER):
    select(b, b"Wireless Controller", peer)
    assert not connected(b, peer)
    # Device ID must precede any automatic pairing replies.
    assert not event(b, 0x31, peer)
    assert not event(b, 3, b"\x00\x11\x00" + peer + b"\x01\x00")
    configuration(b)
    tx = query(b)
    wire = bytes([0x35, len(records)])+records
    reply(b, (tx+1) & 0xffff, wire)
    assert not b.service()
    reply(b, tx, wire[:8], b"\xa0\xb1")
    tx2 = query(b, b"\xa0\xb1")
    assert tx2 != tx
    reply(b, tx2, wire[8:])
    if not valid:
        assert b.take() == DISCONNECT
        assert not status(b, 0x0406)
        assert event(b, 5, pack("<BHB", 0, 17, 0x13)) == INQUIRY
        assert not status(b, 0x0401)
        assert not event(b, 0x2f, advert(PEER, PAD, name(b"Wireless Controller")))
        assert event(b, 0x2f, advert(OTHER, PAD, name(b"DualSense Wireless Controller"))) == CANCEL
        return
    close = outgoing(b, 1)
    assert close[0] == 6 and close[2:] == bytes.fromhex("04 00 71 00 43 00")
    b.fifo_space = 0
    sig(b, 7, close[1], close[4:])
    assert not b.take()
    b.fifo_space = 1
    assert b.service() == AUTH[:1]
    b.fifo_space = 1024
    assert b.service() == AUTH[1:]


def open_hid(b, edge, from_idle=False, mtu=None):
    assert not status(b, 0x0411)
    assert event(b, 6, pack("<BH", 0, 17)) == bytes.fromhex("01 13 04 03 11 00 01")
    assert not status(b, 0x0413)
    assert not event(b, 8, pack("<BHB", 0,17,1))
    for i in range(2):
        local, remote = 0x41+i, 0x72+i
        sig(b, 2, 7, pack("<HH", 0x11+2*i, remote))
        assert outgoing(b,1) == pack("<BBHHHHH", 3,7,8,local,remote,0,0)
        cfg = outgoing(b,1)
        options = pack("<BBH", 1, 2, mtu) if mtu is not None and i == 1 else b""
        sig(b,4,8,pack("<HH",local,0) + options)
        assert outgoing(b,1)[:2] == bytes([5,8])
        sig(b,5,cfg[1],pack("<HHH",local,0,0))
    for rid, length in ((5,41),(9,20),(32,64)):
        wire = None
        if from_idle and rid == 5:
            from test_arm_wake import SCAN_OFF
            frame = b.service()
            assert frame.startswith(SCAN_OFF)
            b.complete(0x0c1a, 0)
            wire = frame[len(SCAN_OFF):] or None
        assert outgoing(b,0x72,wire) == bytes([0x43,rid])
        body = bytearray([0xa3,rid]) + bytes(length-5)
        if rid == 32 and edge:
            body[23] = 0x44
        b.l2cap(0x41,sealed(body))


def hid(b, usb, edge, color=bytes.fromhex("ff d7 00"), at=0, from_idle=False):
    open_hid(b, edge, from_idle)
    startup = outgoing(b,0x73)
    assert startup.startswith(bytes.fromhex("a2 32 10 90 3f"))
    assert startup[49:52] == color and startup == sealed(startup[:-4])
    usb.tick(at+1)
    usb.tick(at+251)
    assert usb.enumerate()[0] == (0x0df2054c if edge else 0x0ce6054c)
    usb.tick(at+252)
    usb.complete(0x83)
    pad = bytearray(75)
    pad[:4] = bytes([0xa1,0x31,1,7])
    pad[10] = 0x88
    b.l2cap(0x42,sealed(pad))
    data = usb.complete(0x83)
    assert data[1] == 7 and data[8] == 0x88
    return startup


def switch_pads(elf, speed):
    b, usb = start(elf, speed, direct=True)
    saved = bytes(b.cpu.mem_read(b.symbols["cfg_addr"],6))
    red = bytes.fromhex("b6 00 00")
    assert connected(b,saved) == AUTH
    hid(b,usb,False,red)
    # A full UART delays the disconnect. Repeated button edges cannot
    # start another search or send a new command before the old link closes.
    b.fifo_space = 0
    b.run("ds5_nano_pair_button")
    b.run("ds5_nano_pair_button")
    assert not b.take()
    usb.tick(253)
    usb.tick(503)
    assert usb.enumerate()[0] == 0x4002cafe
    b.fifo_space = 1024
    assert b.service(504) == DISCONNECT
    assert not status(b,0x0406)
    assert not event(b,5,pack("<BHB",0,18,0x13))
    assert event(b,5,pack("<BHB",0,17,0x13)) == INQUIRY
    assert not status(b,0x0401)
    b.run("ds5_nano_pair_button")
    assert not b.take()
    assert event(b,1,b"\x00") == INQUIRY   # empty inquiry retries, even in a direct image
    assert not status(b,0x0401)
    select(b,b"DualSense Edge Wireless Controller")
    assert connected(b) == AUTH
    hid(b,usb,True,at=505)
    # An unbonded loss returns to the controller selected in this session.
    assert event(b,5,pack("<BHB",0,17,0x13)) == page_command(PEER)
    assert connected(b) == AUTH
    hid(b,usb,True,at=800)


def switch_offline(elf, speed, scenario):
    from test_arm_wake import KEY, SCAN_ON, SCAN_OFF

    b, usb = start(elf, speed, direct=True)
    saved = bytes(b.cpu.mem_read(b.symbols["cfg_addr"],6))
    assert saved != PEER and connected(b,saved) == AUTH
    hid(b,usb,False,bytes.fromhex("b6 00 00"))
    if scenario == "unbonded":
        assert b.run("ds5_nano_request_disconnect")
        assert b.take() == DISCONNECT and not status(b,0x0406)
        assert not event(b,5,pack("<BHB",0,17,0x16))
    else:
        assert not event(b,0x18,saved+KEY+b"\x04")
        assert not event(b,5,pack("<BHB",0,17,0x13))
    usb.tick(253)
    usb.tick(503)
    assert usb.enumerate()[0] == 0x4002cafe
    assert b.run("ds5_nano_idle_sleeping")
    if scenario == "unbonded":
        b.run("ds5_nano_pair_button")
        assert b.service(504) == page_command(saved)
        assert not status(b,0x0405)
        assert event(b,3,pack("<BH",4,0)+saved+b"\x01\x00") == INQUIRY
    else:
        request = saved + bytes([8,5,0,1])
        if scenario == "scan_pending":
            b.fifo_space = 1
            assert b.service(504) == SCAN_ON[:1]
        else:
            assert b.service(504) == SCAN_ON
            b.complete(0x0c1a,0)
            assert b.run("ds5_nano_wake_listening")
        # An incoming request races the physical button. The explicit
        # switch wins even if the enabling scan command has only begun.
        assert not event(b,4,request)
        b.fifo_space = 0
        b.run("ds5_nano_pair_button")
        b.run("ds5_nano_pair_button")
        assert not b.take() and not b.run("ds5_nano_idle_sleeping")
        b.fifo_space = 1024
        if scenario == "scan_pending":
            assert b.service(505) == SCAN_ON[1:]
            b.complete(0x0c1a,0)
        assert b.service(506) == INQUIRY
        assert not event(b,4,request)
    assert not status(b,0x0401)
    if scenario != "unbonded":
        assert b.service(507) == SCAN_OFF
        # Optional scan disable may fail. Discovery still works and the
        # controller-wide command is retried after its cooldown.
        b.complete(0x0c1a,0x0c if scenario=="scan_pending" else 0)
        if scenario == "scan_pending":
            assert not b.service(b.run("tusb_time_millis_api")+999)
            assert b.service(b.run("tusb_time_millis_api")+1000) == SCAN_OFF
            b.complete(0x0c1a,0)
    select(b,b"DualSense Edge Wireless Controller")
    assert connected(b) == AUTH
    assert event(b,0x17,PEER) == bytes.fromhex("01 0c 04 06")+PEER
    b.complete(0x040c,0,PEER)
    assert not b.take()
    hid(b,usb,True,at=1600)


def switch_during_startup(elf, speed, outcome):
    b = Board(elf)
    usb = USBHost(b,speed)
    usb.enumerate()
    negotiate(b,15,0,0)
    b.complete(0x0c01,0)
    b.take()
    b.complete(0x0c56,0)
    b.take()
    saved = bytes(b.cpu.mem_read(b.symbols["cfg_addr"],6))
    page = page_command(saved)
    b.fifo_space = 0 if outcome=="queued" else 2
    b.complete(0x0c45,0)
    assert b.take() == (b"" if outcome=="queued" else page[:2])
    b.run("ds5_nano_pair_button")
    b.run("ds5_nano_pair_button")
    assert not b.take()
    b.fifo_space = 1024
    if outcome=="queued":
        assert b.service() == INQUIRY
    else:
        assert b.service() == page[2:]
        assert not status(b,0x0405)
        assert not event(b,0x31,saved)
        if outcome!="success":
            cancel_page = bytes.fromhex("01 08 04 06")+saved
            b.fifo_space = 0
            assert not b.service()
            b.fifo_space = 1
            assert b.service() == cancel_page[:1]
            b.fifo_space = 1024
            assert b.service() == cancel_page[1:]
            b.complete(0x0408,0x0c if outcome=="failed" else 0,saved)
            assert not b.take() and not b.service()
        if outcome in ("success","cancel_race"):
            assert event(b,3,b"\x00\x11\x00"+saved+b"\x01\x00") == DISCONNECT
            assert not status(b,0x0406)
            assert event(b,5,pack("<BHB",0,17,0x16)) == INQUIRY
        elif outcome=="missing":
            b.cpu.mem_write(TIMER+0x84,pack("<I",12_000_001))
            b.run("bt_service")
            assert b.take() == INQUIRY
        else:
            err = 2 if outcome=="cancelled" else 4
            assert event(b,3,pack("<BH",err,0)+saved+b"\x01\x00") == INQUIRY
    assert not status(b,0x0401)
    select(b,b"DualSense Edge Wireless Controller")
    assert connected(b) == AUTH
    hid(b,usb,True,at=12010)


def basic(elf, code, generic):
    b, _ = start(elf, 0, 0x11)
    extra = bytes(2) if code == 0x22 else b""
    reserved = 4 if code == 2 else 2
    grouped = b"\x02" + OTHER + PEER + bytes([1,1]) + bytes(reserved) + AUDIO + PAD + bytes(4) + extra
    assert not event(b, code, grouped)
    assert event(b, 1, b"\x00") == bytes.fromhex("01 19 04 0a")+PEER+bytes([1,0,0,0])
    assert not status(b, 0x0419)
    assert not event(b, 7, bytes([0])+OTHER+b"DualSense")
    label = b"Wireless Controller" if generic else b"DualSense Wireless Controller"
    assert event(b, 7, bytes([0])+PEER+label) == page_command(PEER)
    if generic:
        assert not connected(b)
        configuration(b)
        query(b)
    else:
        assert connected(b) == AUTH


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("inquiry_elf")
    parser.add_argument("--saved-color", action="store_true",
                        help="also discover the image's preset peer and check its deep red report")
    parser.add_argument("--switch-direct", help="preset-peer image for live controller handoff")
    parser.add_argument("--baseline", help="previous no-address image predating EIR selection")
    args = parser.parse_args()
    elf = args.inquiry_elf
    if args.baseline:
        old = Board(args.baseline)
        negotiate(old,15,0,0)
        old.complete(0x0c01,0)
        old.take()
        old.complete(0x0c56,0)
        assert old.take() == INQUIRY
        assert not status(old,0x0401)
        assert event(old,0x2f,advert(OTHER,PAD,name(b"Keyboard"))) == CANCEL
        old.complete(0x0402,0)
        assert old.take()[4:10] == OTHER
        print("Previous automatic inquiry selected the keyboard")
    for speed in (0,2):
        b, usb = start(elf,speed)
        select(b, b"DualSense Edge Wireless Controller")
        assert connected(b) == AUTH
        hid(b,usb,True)
        b, usb = start(elf,speed)
        probe(b,record(IDENTITY),True)
        hid(b,usb,False)
        b, usb = start(elf,speed)
        probe(b,record([IDENTITY[0],(0x202,0x0df2),IDENTITY[2]]),True)
        hid(b,usb,True)
        for records in (record([(0x201,0x1234),*IDENTITY[1:]]),
                        record(IDENTITY[:1])+record(IDENTITY[1:]),
                        record([*IDENTITY[:2],(0x205,1)]),
                        record([IDENTITY[0],(0x202,0x05c4),IDENTITY[2]])):
            b, _ = start(elf,speed)
            probe(b,records,False)
        print(f"{'HS' if speed else 'FS'}: named Edge and both SDP-identified models reached USB input; other peripherals skipped")
    for code in (2,0x22):
        for generic in (False,True):
            basic(elf,code,generic)
    print("Basic and RSSI inquiry fallback selected the second address using its remote name")

    b, _ = start(elf,0)
    select(b,b"Wireless Controller")
    assert not connected(b)
    configuration(b)
    query(b)
    b.cpu.mem_write(TIMER+0x84,pack("<I",12_000_001))
    b.run("bt_service")
    assert b.take() == DISCONNECT
    assert not status(b,0x0406)
    assert event(b,5,pack("<BHB",0,17,0x13)) == INQUIRY
    assert not status(b,0x0401)
    assert not event(b,0x2f,advert(PEER,PAD,name(b"Wireless Controller")))
    b.cpu.mem_write(TIMER+0x84,pack("<I",42_000_001))
    assert event(b,0x2f,advert(PEER,PAD,name(b"Wireless Controller"))) == CANCEL
    print("Unanswered SDP timed out, discovery resumed and the peer became eligible again")
    if args.saved_color:
        b, usb = start(elf,2)
        saved = bytes(b.cpu.mem_read(b.symbols["cfg_addr"],6))
        assert any(saved)
        probe(b,record(IDENTITY),True,saved)
        hid(b,usb,False,bytes.fromhex("b6 00 00"))
        print("Preset peer found by inquiry: deep red startup output and USB input passed")
    if args.switch_direct:
        for speed in (0,2):
            switch_pads(args.switch_direct,speed)
            for scenario in ("unbonded","scanning","scan_pending"):
                switch_offline(args.switch_direct,speed,scenario)
            for outcome in ("queued","success","cancel_race","missing","failed","cancelled"):
                switch_during_startup(args.switch_direct,speed,outcome)
        print("FS/HS: connected standard pad switched to Edge, new USB input and re-page passed")
        print("FS/HS: offline bonded switch, pending scan and one-shot unbonded re-page fallback passed")
        print("FS/HS: startup switch survived queued, partial, successful, failed and unanswered old pages")
