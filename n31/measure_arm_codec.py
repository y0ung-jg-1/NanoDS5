"""Count ARM instructions per NanoOS codec job and between yield opportunities.

The timer is fixed by default, or advances with a synthetic instruction rate. The longest gap is the executed instruction
count between consecutive checkpoint entries, or either end of ds5_codec_step.
This excludes USB/BT, CPU timing, instruction-cache effects and scheduling.
"""

import argparse
import ctypes
from bisect import bisect_right
from collections import Counter
from statistics import median
from struct import pack, unpack

from elftools.elf.elffile import ELFFile
from test_arm_microphone import Voice
from test_arm_speaker import drain, feed
from test_arm_transport import TIMER, Board, exercise, negotiate
from unicorn import UC_HOOK_CODE, UC_HOOK_MEM_READ


def measure_job(board, expected, functions, starts, rate):
    checkpoint = board.symbols["n31_codec_checkpoint"] & ~1
    instructions = last = gap = 0
    samples = Counter()
    hottest = []

    def close_gap():
        nonlocal gap, last
        length = instructions - last
        if length > gap:
            gap = length
            hottest[:] = samples.most_common(3)
        last = instructions
        samples.clear()

    def count(cpu, address, size, user):
        nonlocal instructions
        if address == checkpoint:
            close_gap()
        if instructions % 64 == 0:
            samples[functions[bisect_right(starts, address) - 1][1]] += 1
        instructions += 1

    hook = board.cpu.hook_add(UC_HOOK_CODE, count)
    timer = TIMER + 0x84
    origin = unpack("<I", board.cpu.mem_read(timer, 4))[0]

    def advance(cpu, access, addr, size, value, user):
        cpu.mem_write(addr, pack("<I", (origin + instructions // rate) & 0xFFFFFFFF))

    if rate:
        clock_hook = board.cpu.hook_add(
            UC_HOOK_MEM_READ, advance, begin=timer, end=timer + 3
        )
    board.cpu.ctl_flush_tb()
    passes = []
    for _ in range(4096):
        entry = instructions
        board.run("ds5_codec_step", budget=8_000_000)
        passes.append(instructions - entry)
        if not any(board.cpu.mem_read(board.symbols["worker"], 4)):
            break
    if rate:
        board.cpu.hook_del(clock_hook)
    board.cpu.hook_del(hook)
    board.cpu.ctl_flush_tb()
    assert not any(board.cpu.mem_read(board.symbols["worker"], 4))
    decoding = bool(board.cpu.mem_read(board.symbols["decoding"], 1)[0])
    assert decoding == (expected == "mic") and last
    close_gap()
    return instructions, gap, hottest, passes


def measure(elf, lib, frames, rate):
    board = Board(elf)
    negotiate(board, 15, 0, 0)
    exercise(board)
    board.run("ds5_link_mtu", 548)
    board.run("ds5_link_playback", 1)
    assert board.run("ds5_capture_set", 1)
    assert drain(board, 143)[5] == 3
    voice = Voice(lib)
    counters = {}
    with open(elf, "rb") as f:
        functions = sorted(
            (s.entry.st_value & ~1, s.name)
            for s in ELFFile(f).get_section_by_name(".symtab").iter_symbols()
            if s.entry.st_info.type == "STT_FUNC" and s.entry.st_size
        )
    starts = [addr for addr, _ in functions]

    for i in range(frames):
        feed(board, i * 512, 512, noise=bool(i % 2))
        board.l2cap(0x42, voice.packet(i))
        for expected in ("mic", "speaker"):
            counters.setdefault(expected, []).append(
                measure_job(board, expected, functions, starts, rate)
            )
        if i % 2:
            assert drain(board, 548)[1] == 0x39

    for job, values in counters.items():
        counts = [row[0] for row in values]
        _, gap, samples, _ = max(values, key=lambda row: row[1])
        if rate:
            calls = [n for row in values for n in row[3]]
            print(
                f"{job} at {rate} virtual instructions/us: {len(calls)} service passes, "
                f"longest {max(calls)} instructions ({max(calls) / rate:.1f} virtual us)"
            )
        hottest = ", ".join(name for name, _ in samples)
        print(
            f"{job}: first {counts[0]}, steady range {min(counts[1:])}..{max(counts[1:])}, "
            f"steady median {median(counts[1:]):.0f}, largest checkpoint gap {gap} instructions; "
            f"most sampled functions in that gap: {hottest}"
        )


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("elf")
    parser.add_argument("libopus")
    parser.add_argument("--frames", type=int, default=8)
    parser.add_argument(
        "--instructions-per-us",
        type=int,
        default=0,
        help="advance the modeled timer and measure actual worker yields (default: frozen)",
    )
    args = parser.parse_args()
    if args.instructions_per_us < 0:
        parser.error("the modeled instruction rate must be nonnegative")
    if args.frames < 2:
        parser.error("at least two frames are needed")
    measure(args.elf, ctypes.CDLL(args.libopus), args.frames, args.instructions_per_us)
