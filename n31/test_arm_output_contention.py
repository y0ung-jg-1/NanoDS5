"""Measure game output ordering behind an in-flight audio PDU and pending Edge profile writes."""
import argparse
from collections import deque
from struct import pack, unpack_from

from test_arm_edge_profiles import write_profile
from test_arm_mouse import USBHost
from test_arm_rx import frame
from test_arm_speaker import drain
from test_arm_transport import Board, SCRATCH, connect_peer, negotiate, reassemble, sealed


def config_queue(b, usb, size, vendor):
    initial = usb.control(0xa1, 1, 0x03f7, 0, 32)[1:]
    kind, request, value, interface = (0x41, 2, 0xf6, 4) if vendor else (0x21, 9, 0x03f6, 0)
    prefix = b"\x01" if vendor else b"\xf6\x01"
    now = 400 if vendor else 300

    def game(tag):
        report = bytearray(size)
        report[:5] = bytes([2, 0x73, 0x43, tag, 32 + tag])
        report[37] = 0x25
        return bytes(report)

    for tag in range(1, 8):
        usb.control(0x21, 9, 0x0202, 0, size, game(tag))
    local = bytearray(initial)
    local[26] = 11  # Touchpad mouse speed needs no Bluetooth output slot.
    usb.control(kind, request, value, interface, len(prefix)+31, prefix+local)
    assert usb.control(0xa1, 1, 0x03f7, 0, 32)[1:] == local
    updated = local.copy()
    updated[7], updated[15], updated[18], updated[19] = 4, 2, 6, 1
    payload = prefix + updated
    setup = pack("<BBHHH", kind, request, value, interface, len(payload))
    # The superseding GET cancels the first write without applying any field.
    usb.event(6, setup)
    usb.complete(0, payload)
    assert 0x80 not in usb.armed
    assert usb.control(0xa1, 1, 0x03f7, 0, 32)[1:] == local
    usb.event(6, setup)
    usb.complete(0, payload)
    assert 0x80 not in usb.armed
    usb.complete(4, game(8))
    b.receive(frame(35))
    assert usb.complete(0x83)[8] == 0x88
    assert drain(b, 79)[6] == 1
    usb.tick(now)
    usb.complete(0x80)
    assert usb.control(0xa1, 1, 0x03f7, 0, 32)[1:] == updated
    for tag in range(2, 8):
        wire = drain(b, 79)
        assert (wire[4], wire[6], wire[40]) == (0x73, tag, 0x25)
    settings = drain(b, 79)
    assert (settings[11], settings[40], settings[41] & 7) == (0x0a, 0x65, 4)
    for tag in (8, 9):
        if tag==9:
            usb.control(0x21, 9, 0x0202, 0, size, game(tag))
        wire = drain(b, 79)
        assert (wire[4], wire[5], wire[6], wire[11], wire[40], wire[41] & 7) == (0x83, 0xc0, tag, 0x0a, 0x65, 4)
    usb.control(kind, request, value, interface, len(prefix)+31, prefix+initial)
    drain(b, 79)
    usb.tick(now + 1)


def control_queue(elf, speed, edge):
    b = Board(elf)
    usb = USBHost(b, speed)
    usb.enumerate()
    negotiate(b, 15, 0, 0)
    connect_peer(b, edge=edge)
    usb.tick(1)
    usb.tick(251)
    assert usb.enumerate()[0] == (0x0df2054c if edge else 0x0ce6054c)
    usb.tick(252)
    usb.complete(0x83)
    size = 64 if edge else 48
    def game(tag):
        report = bytearray(size)
        report[:5] = bytes([2, 3, 0, tag, tag + 32])
        return bytes(report)

    for tag in range(1, 8):
        usb.control(0x21, 9, 0x0202, 0, size, game(tag))
    request = pack("<BBHHH", 0x21, 9, 0x0202, 0, size)
    usb.event(6, request)
    usb.complete(0, game(8))
    usb.tick(253)
    assert 0x80 not in usb.armed and 4 in usb.armed
    b.receive(frame(31))
    assert usb.complete(0x83)[8] == 0x88
    assert drain(b, 79)[6:8] == bytes([1, 33])
    # EP0 finished its data stage before interrupt OUT completed.
    usb.complete(4, game(9))
    assert 0x80 in usb.armed  # no extra gamepad_update when two slots were free
    usb.tick(254)
    usb.complete(0x80)
    # A superseding request cancels the unacknowledged command.
    usb.event(6, request)
    usb.complete(0, game(10))
    assert 0x80 not in usb.armed
    assert usb.control(0xa1, 1, 0x03f7, 0, 32)[0] == 0xf7
    for tag in range(2, 10):
        assert drain(b, 79)[6:8] == bytes([tag, tag + 32])
        usb.tick(254 + tag)
        assert 0x80 not in usb.armed
    assert b.run("ds5_link_room") == 8
    # While both transfers are waiting, another SETUP cancels just EP0.
    # The interrupt was already ACKed and must retain its data and position.
    for reset in (False, True):
        usb.tick(290)
        for tag in range(1, 8):
            usb.control(0x21, 9, 0x0202, 0, size, game(tag))
        usb.event(6, request)
        usb.complete(0, game(8))
        usb.complete(4, game(9))
        assert 4 not in usb.armed and 0x80 not in usb.armed
        if reset:
            usb.enumerate()
        else:
            assert usb.control(0xa1, 1, 0x0101, 0, 64)[0]==1
        for tag in (*range(1, 8), 9):
            assert drain(b,79)[6:8]==bytes([tag,tag+32])
        usb.tick(291)
        assert 4 in usb.armed and b.run("ds5_link_room")==8
    print(f"{'HS' if speed else 'FS'} {'Edge' if edge else 'standard'}: 9 ordered game outputs, input during EP0 wait and superseding SETUP passed")
    for vendor in (False, True):
        config_queue(b, usb, size, vendor)
    print("HID and vendor config updated in radio order under output pressure")

    # After a Bluetooth handoff even an already ACKed interrupt belongs to
    # the retired peer. Reset USB before polling the new attachment.
    for tag in range(1, 8):
        usb.control(0x21, 9, 0x0202, 0, size, game(tag))
    usb.event(6, request)
    usb.complete(0, game(8))
    usb.complete(4, game(9))
    connect_peer(b, edge=not edge)
    usb.armed.clear()
    usb.event(1, pack("<I", speed))
    assert b.run("ds5_link_room")==8
    usb.tick(600)
    usb.tick(851)
    usb.enumerate()
    usb.tick(852)
    usb.complete(4, game(11))
    assert drain(b,79)[6:8]==bytes([11,43])
    assert b.run("ds5_link_room")==8



def prepare_audio(elf, speed, size, acl_mtu=27):
    b = Board(elf)
    usb = USBHost(b, speed)
    usb.enumerate()
    negotiate(b, 15, 0, 0, acl_mtu=acl_mtu)
    connect_peer(b, edge=True)
    usb.tick(1)
    usb.tick(251)
    assert usb.enumerate()[0] == 0x0df2054c
    b.run("ds5_link_mtu", 548)
    cfg = bytearray(usb.control(0xa1,1,0x3f7,0,32)[1:])
    frames = 2 if size==548 else 1
    cfg[16] = 3 if size==143 else 0
    cfg[22] = int(frames==1)
    usb.control(0x21,9,0x3f6,0,33,b"\xf6\x01"+cfg)
    usb.control(1,11,1,2,0)

    # Keep three PDUs of audio ready while the game and profile traffic compete.
    for _ in range(frames*3*512//48):
        usb.complete(2, pack("<hhhh",500,-1000,8192,-8192)*48)
    if size!=143:
        for i in range(frames*3):
            assert b.run("ds5_codec_work",SCRATCH)
            b.cpu.mem_write(SCRATCH+8,bytes([i+10])*200)
            assert b.run("ds5_codec_result",SCRATCH)

    return b, usb


def disconnect_during_playback(elf, speed, size):
    mtu = 83
    b, usb = prepare_audio(elf, speed, size, acl_mtu=mtu)
    audio = bytearray(b.service())
    assert audio[:5] == bytes.fromhex("02 11 20 53 00")
    b.receive(bytes.fromhex("04 0e 03 01 00 00"))
    assert b.run("ds5_nano_request_disconnect")
    assert b.take() == bytes.fromhex("01 06 04 03 11 00 13")
    usb.complete(4, bytes([2, 3, 0, 61, 62]))
    for _ in range((size + 4 + mtu - 1) // mtu - 1):
        b.give_credit(1)
        b.fifo_space = 1024
        audio.extend(b.service())
    packet = reassemble(audio, size, link=17, mtu=mtu)
    assert packet == sealed(packet[:-4])
    b.give_credit(1)
    assert not b.service(), "next game or audio packet started during disconnect"
    b.receive(bytes.fromhex("04 0f 04 0c 01 06 04"))
    # The returned command credit can start the boot AFH policy on release builds.
    wire = b.service()
    if wire in (bytes.fromhex("01 49 0c 01 00"), bytes.fromhex("01 49 0c 01 01")):
        b.complete(0x0c49, 0)
        assert b.service() == bytes.fromhex("01 48 0c 00")
        b.complete(0x0c48, 0, wire[-1:])
        wire = b.service()
    game = reassemble(wire, 79, link=17, mtu=mtu)
    assert game[6:8] == bytes([61, 62]) and game == sealed(game[:-4])


def playback_restart(elf, speed, size, *, suspend, first_bytes):
    mtu = size + 4
    b, usb = prepare_audio(elf, speed, size, acl_mtu=mtu)
    b.fifo_space = first_bytes
    prefix = b.service()
    assert len(prefix) == first_bytes
    if suspend:
        usb.event(4, b"")
        usb.event(5, b"")
    else:
        usb.control(1, 11, 0, 2, 0)
        usb.control(1, 11, 1, 2, 0)

    # No new PCM yet. A started packet must finish, but an unsent packet
    # from the closed stream must not precede the new game's output.
    game = bytearray(64)
    game[:5] = bytes([2, 3, 0, 61, 62])
    usb.complete(4, bytes(game))
    b.fifo_space = 4096
    wire = prefix + b.service()
    if first_bytes:
        end = 9 + size
        audio = reassemble(wire[:end], size, mtu=mtu)
        assert audio == sealed(audio[:-4])
        b.give_credit(1)
        wire = wire[end:] or b.service()
    output = reassemble(wire, 79, mtu=mtu)
    assert output == sealed(output[:-4]) and output[6:8] == bytes([61, 62])
    b.give_credit(1)
    assert not b.service()

    # The previous stream carried nonzero vibration and distinct codec tags.
    # Feed exactly one new report's worth of silent haptics and new tags.
    frames = 2 if size == 548 else 1
    for _ in range((512 * frames + 47) // 48):
        usb.complete(2, bytes(8 * 48))
    codec_data = bytearray()
    if size != 143:
        for i in range(frames):
            assert b.run("ds5_codec_work", SCRATCH)
            tag = bytes([0xe0 + i]) * 200
            b.cpu.mem_write(SCRATCH + 8, tag)
            assert b.run("ds5_codec_result", SCRATCH)
            codec_data.extend(tag)
    fresh = reassemble(b.service(), size, mtu=mtu)
    assert fresh == sealed(fresh[:-4])
    start = fresh.index(bytes([0xd2 if frames == 2 else 0x92, 64])) + 2
    end = start + 64 * frames
    assert fresh[start:end] == bytes(64 * frames)
    if codec_data:
        assert fresh[end + 2:end + 2 + len(codec_data)] == codec_data


def replay(elf, speed, size, previous):
    b, usb = prepare_audio(elf, speed, size)
    # Congest both the UART FIFO and the controller's credit window, then
    # deliver real USB submissions while the first audio PDU is incomplete.
    b.fifo_space = 3
    first = b.service()
    assert len(first)==3 and not b.service()
    profiles = deque(write_profile(usb,0))
    games = deque()
    for tag in range(1,4):
        body = bytearray(63)
        body[0:2] = bytes([0x0f,4])
        body[2:4] = bytes([tag,tag+10])
        body[10] = body[21] = 5
        body[44:47] = bytes([tag*17,0,0])
        usb.complete(4,b"\x02"+body)
        body[1] |= 0x80  # retail speaker gain setting
        body[37] = 2
        games.append(body)
    b.fifo_space = 4096
    first += b.service()
    # Completing the partially written fragment may issue the next fragment
    # in the same service pass. Both negotiated credits must now be in use.
    assert len(first)==64 and not b.service()
    b.give_credit(2)
    wire = bytearray(first)
    expected_audio = 3
    order = []
    fragments = []
    while expected_audio or games or profiles:
        if not wire:
            for _ in range(3):
                wire.extend(b.service())
                if wire:
                    b.give_credit(1)
                    break
        assert len(wire)>=9, order
        length,cid = unpack_from("<HH",wire,5)
        count = (length+4+26)//27
        for _ in range(count-(2 if not order else 1)):
            chunk = b.service()
            assert chunk and chunk[:3]==bytes.fromhex("02 11 10")
            wire.extend(chunk)
            b.give_credit(1)
        report = reassemble(wire,length,cid=cid)
        assert report == sealed(report[:-4])
        if cid==0x60:
            assert report==profiles.popleft()
            order.append("profile")
            b.l2cap(0x41,b"\x00")
        elif report[1]==0x31:
            assert report[4:67]==games.popleft()
            order.append("game")
        else:
            assert cid==0x61 and length==size and expected_audio
            expected_audio -= 1
            order.append("audio")
        fragments.append(count)
        wire.clear()
    assert order[0]=="audio" and order.count("game")==order.count("profile")==3
    intervening = sum(fragments[1:order.index("game")])
    assert intervening==(3 if previous else 0), (order,intervening)
    if not previous:
        assert order == ["audio","game","profile"]*3, order

    # With no ready audio or game output, immediately acknowledge each SET
    # and count idle service calls before the next complete transaction.
    profiles = write_profile(usb,1)
    idle_between = 0
    for i, expected in enumerate(profiles):
        for attempt in range(3):
            chunk = b.service()
            if chunk:
                break
            if i:
                idle_between += 1
        assert chunk
        wire = bytearray(chunk)
        b.give_credit(1)
        for _ in range((len(expected)+4+26)//27-1):
            wire.extend(b.service())
            b.give_credit(1)
        assert reassemble(wire,len(expected),cid=0x60)==expected
        b.l2cap(0x41,b"\x00")
    assert idle_between == (2 if previous else 0), idle_between
    print(f"{'HS' if speed else 'FS'}, {size}-byte audio: {intervening} unrelated H4 fragments before first game output; {idle_between} idle profile-only service calls; {' '.join(order)}")


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("elf")
    p.add_argument("--previous",action="store_true",help="verify the prior profile-first ordering")
    args = p.parse_args()
    for speed in (0,2):
        if not args.previous:
            for edge in (False, True):
                control_queue(args.elf, speed, edge)
        for size in (143,399,548):
            replay(args.elf,speed,size,args.previous)
            if not args.previous:
                disconnect_during_playback(args.elf, speed, size)
                for suspend in (False, True):
                    for first_bytes in (0, 1):
                        playback_restart(args.elf, speed, size, suspend=suspend, first_bytes=first_bytes)
                print(f"{'HS' if speed else 'FS'}, {size}-byte audio: playback reopen and bus resume passed with zero or one UART byte sent")
