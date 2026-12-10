"""Count ARM instructions for game outputs through TinyUSB and the H4 UART model."""
import argparse
from statistics import mean

from unicorn import UC_HOOK_CODE

from test_arm_mouse import USBHost
from test_arm_output_contention import prepare_audio
from test_arm_transport import Board, connect_peer, negotiate, reassemble, sealed


class InstructionCounter:
    def __init__(self, board):
        self.total = 0
        self.hook = board.cpu.hook_add(UC_HOOK_CODE, self.increment)
        board.cpu.ctl_flush_tb()

    def increment(self, *_):
        self.total += 1


def measure_transfer(board, instructions, acl_mtu, size):
    fragments = (4 + size + acl_mtu - 1) // acl_mtu
    board.fifo_space = size + 4 + 5 * fragments
    wire = bytearray()
    total = 0
    for index in range(fragments):
        start = instructions.total
        wire.extend(board.service())
        cost = instructions.total - start
        if index == 0:
            first = cost
        total += cost
        if index % 2 == 1:
            board.give_credit(2)
    if fragments % 2:
        board.give_credit(1)
    return reassemble(wire, size, mtu=acl_mtu), first, total


def measure_audio(elf, acl_mtu, size):
    board, _ = prepare_audio(elf, 2, size, acl_mtu)
    instructions = InstructionCounter(board)
    report, first, total = measure_transfer(board, instructions, acl_mtu, size)
    board.cpu.hook_del(instructions.hook)
    assert report[1] == {143: 0x32, 399: 0x36, 548: 0x39}[size]
    assert report == sealed(report[:-4])
    print(f"{elf}, ACL MTU {acl_mtu}, {size}-byte audio: {first} through first UART fragment, "
          f"{total} across all fragment service calls")
    return report


def measure(elf, acl_mtu):
    b = Board(elf)
    usb = USBHost(b, 2)
    usb.enumerate()
    negotiate(b, 15, 0, 0, acl_mtu=acl_mtu)
    connect_peer(b)
    usb.tick(1)
    usb.tick(251)
    usb.enumerate()
    usb.tick(300)

    instructions = InstructionCounter(b)
    sequence = 0
    for size in (1, 47, 63):
        accepted, first_fragment, all_fragments = [], [], []
        for i in range(17):
            state = bytearray((i + j * 11) & 255 for j in range(size))
            state[0] = 0x0f  # both triggers and compatibility rumble
            if size > 1:
                state[1] = 4  # RGB
            start = instructions.total
            usb.complete(4, b"\x02" + state)
            accepted.append(instructions.total - start)
            report, first, total = measure_transfer(b, instructions, acl_mtu, 79)
            first_fragment.append(first)
            all_fragments.append(total)
            common = state.ljust(63, b"\0")
            common[1] |= 0x80
            common[37] = (common[37] & 0xf8) | 2  # retail speaker gain setting
            expected = bytes([0xa2, 0x31, sequence << 4, 0x10]) + common + bytes(8)
            assert report == sealed(expected), (size, i)
            sequence = (sequence + 1) & 15
        print(f"{elf}, ACL MTU {acl_mtu}, {size} bytes: {mean(accepted[1:]):.1f} instructions for USB acceptance, "
              f"{mean(first_fragment[1:]):.1f} through first UART fragment, "
              f"{mean(all_fragments[1:]):.1f} across all fragment service calls")
    b.cpu.hook_del(instructions.hook)

    # Queue partial writes on either side of a trigger override, before giving
    # the radio any service. Verify every byte, also when the override returns
    # to Auto and restores the game's own motor-power value.
    expected = []
    config = bytearray(usb.control(0xa1, 1, 0x3f7, 0, 32)[1:])

    def expect(body):
        nonlocal sequence
        expected.append(sealed(bytes([0xa2, 0x31, sequence << 4, 0x10]) + body + bytes(8)))
        sequence = (sequence + 1) & 15

    def game(tag, length, reduction):
        body = bytearray((j*7 + tag) & 255 for j in range(length))
        body[:2] = bytes([0x0f, 0x44])  # rumble, both triggers, RGB, motor power
        usb.complete(4, b"\x02" + body)
        body = body.ljust(63, b"\0")
        raw_power = body[36]
        if reduction:
            body[36] = raw_power & 15 | reduction << 4
        body[1] |= 0x80
        body[37] = body[37] & 0xf8 | 2
        expect(body)
        return raw_power

    def override(reduction, raw_power):
        config[18] = reduction
        usb.control(0x21, 9, 0x3f6, 0, 33, bytes([0xf6, 1]) + config)
        body = bytearray(63)
        body[1] = 0xc0
        body[36] = raw_power & 15 | reduction << 4 if reduction else raw_power
        body[37] = 2
        expect(body)

    raw_power = game(1, 63, 0)
    override(6, raw_power)
    game(2, 47, 6)
    game(3, 11, 6)
    raw_power = game(4, 63, 6)
    override(0, raw_power)
    game(5, 47, 0)
    b.fifo_space = 2048
    for packet in expected:
        assert measure_transfer(b, instructions, acl_mtu, 79)[0] == packet
    print(f"{elf}: seven queued game/config writes kept their order, settings and checksums")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("elf", nargs="+", help="retail fast UART NanoOS image with default speaker gain 2")
    parser.add_argument("--acl-mtu", type=int, action="append", help="controller ACL payload limit (repeatable)")
    parser.add_argument("--audio", action="store_true", help="also measure and compare speaker and haptics reports")
    args = parser.parse_args()
    for mtu in args.acl_mtu or [27]:
        if not 6 <= mtu <= 65535:
            parser.error("ACL MTU must be 6 to 65535")
        for elf in args.elf:
            measure(elf, mtu)
        if args.audio:
            for size in (143, 399, 548):
                packets = [measure_audio(elf, mtu, size) for elf in args.elf]
                assert all(packet == packets[0] for packet in packets)
