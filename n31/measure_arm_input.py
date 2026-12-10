"""Count ARM instructions for one idle HID pass and one incoming gamepad report.

The default fixture seeds the mounted flag without enumerating HID endpoints.
Use --dispatch to exercise a configured and polled gamepad endpoint. The receive count
covers the link parser and CRC for a 79-byte enhanced input, excluding UART,
HCI framing and USB. The H4 count feeds a neutral enhanced report in two ACL
fragments through the synthetic UART, NanoOS driver and idle check. Instruction
counts do not model elapsed bus or processor time.
"""

import argparse
from struct import pack

from test_arm_transport import SCRATCH, Board, exercise, negotiate, sealed
from unicorn import UC_HOOK_CODE


def measure(elf, remap):
    board = Board(elf)
    negotiate(board, 15, 0, 0)
    exercise(board)
    symbols = board.symbols
    write = board.cpu.mem_write
    write(symbols["product"], pack("<H", board.run("ds5_link_product")))
    write(symbols["usb_epoch"], pack("<I", board.run("ds5_link_epoch")))
    # cfg_num in this pinned TinyUSB 0.19.0 usbd_device_t.
    write(symbols["_usbd_dev"] + 1, b"\x01")
    assert board.run("tud_mounted")
    if remap:
        mapping = list(range(28))
        mapping[11] = 8
        write(SCRATCH, bytes([0xFA, *mapping]))
        assert board.run("ds5_usb_control_write", 0x03FA, SCRATCH, 29)
    write(SCRATCH, bytes(64))
    board.run("gamepad_update", SCRATCH)
    # End the synthetic previous submission before starting the comparison.
    report = bytes(board.cpu.mem_read(symbols["report"], 64))
    if "last" in symbols:
        write(symbols["last"], report)
    write(symbols["pending"], b"\x00")
    count = 0

    def instruction(*_):
        nonlocal count
        count += 1

    hook = board.cpu.hook_add(UC_HOOK_CODE, instruction)
    board.cpu.ctl_flush_tb()
    board.run("gamepad_update", SCRATCH)
    idle = count
    assert bytes(board.cpu.mem_read(symbols["report"], 64)) == report
    assert board.cpu.mem_read(symbols["pending"], 1) == b"\x00"
    packet = sealed(bytes([0xA1, 0x31, 0]) + bytes(range(72)))
    write(SCRATCH, packet)
    count = 0
    assert board.run("ds5_link_receive", 0, SCRATCH, len(packet))
    parse = count
    packet = bytearray(75)
    packet[:7] = bytes([0xA1, 0x31, 1, 128, 128, 128, 128])
    packet[10] = 8
    revision = board.run("ds5_link_input_revision")
    count = 0
    board.l2cap(0x42, sealed(packet))
    h4 = count
    assert board.run("ds5_link_input_revision") == revision + 1
    board.cpu.hook_del(hook)
    return idle, parse, h4


def dispatch(elf, ready, alternate, acl_bytes=None, remap=False, mouse_mode=0, swipe=False, mic_first=False):
    from test_arm_mouse import USBHost
    from test_arm_rx import frame, hid_frame
    from test_arm_transport import connect_peer

    from unicorn.arm_const import UC_ARM_REG_R1

    count = 0
    submissions = []

    class TimedHost(USBHost):
        def dcd(self, cpu, address, size, name):
            if name == "edpt_xfer" and cpu.reg_read(UC_ARM_REG_R1) == 0x83:
                submissions.append(count)
            super().dcd(cpu, address, size, name)

    b = Board(elf)
    usb = TimedHost(b, 2)
    usb.enumerate()
    negotiate(b, 15, 0, 0)
    connect_peer(b)
    usb.tick(1)
    usb.tick(251)
    usb.enumerate()
    usb.tick(252)
    usb.complete(0x83)
    if mouse_mode:
        settings = bytearray(usb.control(0xA1, 1, 0x03F7, 0, 32))
        settings[0] = 1
        settings[26] = mouse_mode
        usb.control(0x21, 9, 0x03F6, 0, 33, bytes([0xF6]) + settings)
        usb.control(0x21, 9, 0x03F6, 0, 2, bytes([0xF6, 3]))
        usb.tick(253)
        usb.tick(503)
        assert usb.enumerate()[1] == 6
        usb.tick(504)
        usb.complete(0x83)
    if remap:
        mapping = bytearray(usb.control(0xA1, 1, 0x03FA, 0, 64))
        mapping[12] = 8  # triangle -> square
        usb.control(0x21, 9, 0x03FA, 0, len(mapping), bytes(mapping))
    if mic_first:
        usb.control(1, 11, 1, 3, 0)
    submissions.clear()

    def instruction(*_):
        nonlocal count
        count += 1

    hook = b.cpu.hook_add(UC_HOOK_CODE, instruction)
    b.cpu.ctl_flush_tb()
    total = 0
    for i in range(33):
        count = 0
        game = frame(i, buttons=0x88 if alternate and i % 2 else 8, acl_bytes=acl_bytes,
                     no_contacts=bool(mouse_mode), touch_x=i*40 if swipe else None)
        if mic_first:
            audio = bytes((j+i)&255 for j in range(71))
            game = hid_frame(b"\xa1\x31\x02\x00"+audio, acl_bytes) + game
        b.receive(game)
        if i:  # Discard the first arrival, which primes the endpoint.
            total += count
        if mic_first:
            assert b.run("ds5_capture_work", SCRATCH)
            assert bytes(b.cpu.mem_read(SCRATCH+8,71)) == audio
            assert not b.run("ds5_capture_work", SCRATCH)
        if ready:
            assert usb.complete(0x83)[1] == i+1
    b.cpu.hook_del(hook)
    assert len(submissions) == (33 if ready else 1)
    before_usb = sum(submissions[1:]) / 32 if ready else None
    return total / 32, before_usb


def measure_control_reads(elf, speed):
    from measure_arm_output import InstructionCounter
    from test_arm_mouse import USBHost
    from test_arm_rx import frame
    from test_arm_transport import connect_peer

    board = Board(elf)
    usb = USBHost(board, speed)
    usb.enumerate()
    negotiate(board, 15, 0, 0)
    connect_peer(board)
    usb.tick(1)
    usb.tick(251)
    usb.enumerate()
    usb.tick(252)
    usb.complete(0x83)
    board.receive(frame(33))
    counter = InstructionCounter(board)
    for length in (2, 8, 32, 64):
        expected = usb.control(0xa1, 1, 0x101, 0, length)
        assert expected[:2] == bytes([1, 34]) and len(expected) == length
        start = counter.total
        for _ in range(8):
            assert usb.control(0xa1, 1, 0x101, 0, length) == expected
        print(f"{elf}, {'HS' if speed else 'FS'}, {length} bytes: "
              f"{(counter.total-start)/8:.2f} ARM instructions per control read")
    board.cpu.hook_del(counter.hook)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("elf", nargs="+", help="Fast-UART, duplex, real-time ARM ELF")
    modes = parser.add_mutually_exclusive_group()
    modes.add_argument("--control-reads", action="store_true", help="count complete USB EP0 input reads")
    modes.add_argument("--dispatch", action="store_true", help="count H4 arrival instructions on an enumerated HS gamepad")
    parser.add_argument("--acl-bytes", type=int, metavar="N",
                        help="HCI ACL payload limit for --dispatch, 4..83 (83 sends a complete input)")
    parser.add_argument("--remap", action="store_true", help="apply triangle-to-square in the dispatch fixture")
    parser.add_argument("--mouse-mode", type=int, choices=(1, 2), help="enumerate the shared or exclusive mouse, default to an untouched pad")
    parser.add_argument("--swipe", action="store_true", help="move one finger horizontally during each dispatch report")
    parser.add_argument("--mic-first", action="store_true",
                        help="deliver a microphone PDU immediately before each game input")
    args = parser.parse_args()
    if args.mic_first and not args.dispatch:
        parser.error("--mic-first requires --dispatch")
    if args.swipe and not args.dispatch:
        parser.error("--swipe requires --dispatch")
    if args.mouse_mode and not args.dispatch:
        parser.error("--mouse-mode requires --dispatch")
    if args.remap and not args.dispatch:
        parser.error("--remap requires --dispatch")
    if args.acl_bytes is not None and (not args.dispatch or not 4 <= args.acl_bytes <= 83):
        parser.error("--acl-bytes requires --dispatch and a payload limit from 4 to 83")
    for path in args.elf:
        if args.control_reads:
            for speed in (0, 2):
                measure_control_reads(path, speed)
            continue
        if args.dispatch:
            for ready in (False, True):
                for alternate in (False, True):
                    mean, before_usb = dispatch(path, ready, alternate, args.acl_bytes, args.remap, args.mouse_mode, args.swipe, args.mic_first)
                    detail = f", {before_usb:.2f} to USB submission" if ready else ""
                    motion = "swipe + axes" if args.swipe else "axes only"
                    if alternate:
                        motion = "swipe + alternating triangle" if args.swipe else "alternating triangle"
                    if args.mic_first:
                        motion = "microphone then " + motion
                    print(f"{path}: USB {'ready' if ready else 'busy'}, "
                          f"{motion}: {mean:.2f} ARM instructions/report{detail}")
            continue
        idle, receive, h4 = measure(path, False)
        remapped, receive_again, h4_again = measure(path, True)
        assert receive == receive_again and h4 == h4_again
        print(
            f"{path}: idle {idle}, idle with remap {remapped}, enhanced input parse {receive}, H4 input {h4} instructions"
        )
