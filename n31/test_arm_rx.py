"""Compare valid H4 inputs with different UART batch sizes on linked ARM builds."""

import argparse
from struct import pack

from test_arm_transport import Board, SCRATCH, connect_peer, negotiate, sealed
from unicorn import UC_HOOK_CODE
from unicorn.arm_const import UC_ARM_REG_R1


def frame(i, *, buttons=None, extra=0, acl_bytes=None, no_contacts=False, touch_x=None):
    body = bytearray(75)
    body[:7] = bytes([0xA1, 0x31, 1, i + 1, 128, 128, 128])
    body[10] = (0x88 if i & 1 else 8) if buttons is None else buttons
    body[12] = extra
    if touch_x is not None:
        body[35:43] = pack("<II", 7 | (touch_x << 8), 0x80)
    elif no_contacts:
        body[35] = body[39] = 0x80
    return hid_frame(body, acl_bytes)


def hid_frame(body, acl_bytes):
    report = sealed(body)
    l2cap = pack("<HH",len(report),0x42) + report
    if acl_bytes is None:
        parts = [l2cap[:9], l2cap[9:]]
    else:
        parts = [l2cap[start:start+acl_bytes] for start in range(0,len(l2cap),acl_bytes)]
    return b"".join(
        b"\x02" + pack("<HH", 0x1011 if index else 0x2011, len(part)) + part
        for index, part in enumerate(parts)
    )


def replay(elf, batch):
    board = Board(elf)
    negotiate(board, 15, 0, 0)
    connect_peer(board)
    initial = board.run("ds5_link_input_revision")
    stream = b"".join(frame(i) for i in range(12))
    accounted, drains, insns = 0, 0, 0

    seen = []
    parser = board.symbols["ds5_link_receive"] & ~1

    def instruction(cpu, address, size, data):
        nonlocal insns
        insns += 1
        if address == parser:
            packet = cpu.mem_read(cpu.reg_read(UC_ARM_REG_R1), 11)
            seen.append((packet[3], packet[10]))

    hook = board.cpu.hook_add(UC_HOOK_CODE, instruction)
    board.cpu.ctl_flush_tb()
    total = 0
    frame_size = len(frame(0))
    for at in range(0, len(stream), batch):
        board.rx.extend(stream[at : at + batch])
        while board.rx:
            waiting = len(board.rx)
            insns = 0
            board.run("bt_service")
            total += insns
            drains += 1
            consumed = waiting - len(board.rx)
            assert consumed == min(waiting, 512)
            accounted += consumed
            complete = accounted // frame_size
            assert board.run("ds5_link_input_revision") == initial + complete
            if complete:
                board.run("ds5_link_input", SCRATCH)
                report = board.cpu.mem_read(SCRATCH, 64)
                assert report[1] == complete and report[8] == (
                    0x88 if complete % 2 == 0 else 8
                )
    board.cpu.hook_del(hook)
    assert accounted == len(stream)
    assert seen == [(i + 1, 0x88 if i & 1 else 8) for i in range(12)]

    # Match the board driver's 32-bit byte counter and first-48-byte log,
    # including a wrap partway through an otherwise ordinary input packet.
    rxn = board.symbols["bt"] + 68
    board.cpu.mem_write(rxn, pack("<I", 0xFFFFFFF0))
    board.cpu.mem_write(board.symbols["rxlog"], bytes(48))
    data = frame(12)
    for at in range(0, len(data), batch):
        board.receive(data[at : at + batch])
    assert board.cpu.mem_read(rxn, 4) == pack("<I", len(data) - 16)
    assert board.cpu.mem_read(board.symbols["rxlog"], 48) == data[16:64]
    return total, drains


def duplex_fragments(elf):
    from test_arm_mouse import USBHost

    board = Board(elf)
    usb = USBHost(board, 2)
    usb.enumerate()
    negotiate(board, 15, 0, 0)
    connect_peer(board)
    usb.tick(1)
    usb.tick(251)
    usb.enumerate()
    usb.tick(252)
    usb.complete(0x83)
    usb.control(1, 11, 1, 3, 0)
    for limit in range(4, 84):
        common = bytes((j*19+limit)&255 for j in range(63))
        voice = bytes((j*31-limit)&255 for j in range(71))
        mic = hid_frame(b"\xa1\x31\x02\x00" + voice, limit)
        pad = hid_frame(b"\xa1\x31\x01" + common + bytes(9), limit)
        board.receive(mic + pad)
        assert usb.complete(0x83) == b"\x01" + common
        assert board.run("ds5_capture_work", SCRATCH)
        assert bytes(board.cpu.mem_read(SCRATCH+8,71)) == voice
        assert not board.run("ds5_capture_work", SCRATCH)
    print("80 ACL fragment sizes delivered complete gamepad and microphone payloads")


def service_boundaries(elf):
    board = Board(elf)
    negotiate(board, 15, 0, 0)
    connect_peer(board)
    revision = board.run("ds5_link_input_revision")

    def vendor_event(length):
        return bytes([4, 0xff, length]) + bytes(length)

    # End a 512-byte service pass after every prefix of one fragmented input.
    # Back-to-back HCI events fill the preceding bytes without changing HID state.
    length = len(frame(0, acl_bytes=27))
    for prefix in range(length + 1):
        first = frame(prefix, acl_bytes=27)
        second = frame(prefix + 1, acl_bytes=27)
        padding = vendor_event(255) + vendor_event(251-prefix)
        assert len(padding) + prefix == 512
        board.rx.extend(padding + first + vendor_event(0) + second)
        board.run("bt_service")
        assert len(board.rx) == len(first) - prefix + 3 + len(second)
        assert board.run("ds5_link_input_revision") == revision + (prefix == length)
        board.run("bt_service")
        assert not board.rx
        revision += 2
        assert board.run("ds5_link_input_revision") == revision
        board.run("ds5_link_input", SCRATCH)
        assert board.cpu.mem_read(SCRATCH, 2) == bytes([1, prefix+2])
    print(f"{length+1} service boundaries across a fragmented input passed")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("elf", nargs="+")
    parser.add_argument("--duplex", action="store_true", help="check every fragment size on a duplex ELF")
    args = parser.parse_args()
    for name in args.elf:
        print(name, flush=True)
        service_boundaries(name)
        if args.duplex:
            duplex_fragments(name)
        for batch in (1, 4, 16, 64, 1024):
            total, drains = replay(name, batch)
            print(
                f"{batch:4d}-byte bursts: {total} ARM instructions, {drains} service passes, 12 ordered inputs",
                flush=True,
            )
