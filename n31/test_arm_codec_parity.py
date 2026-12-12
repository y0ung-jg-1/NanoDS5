"""Compare two linked NanoOS codec builds at the Bluetooth and microphone outputs."""

import argparse
import ctypes as c
import math
from random import Random
from struct import pack

from test_arm_microphone import Voice
from test_arm_speaker import drain, input_report
from test_arm_transport import SCRATCH, Board, exercise, negotiate, sealed


def waveform(n, shape, rng):
    if shape == 0:
        return 0
    if shape == 1:
        return -32768 if n % 2 else 32767
    if shape == 2:
        return 32767 if n % 127 == 0 else 0
    if shape == 3:
        return ((n * 311) % 65536) - 32768
    if shape == 4:
        return round(28000 * math.sin(n * 0.077))
    return rng.randrange(-32768, 32768)


def setup(elf):
    b = Board(elf)
    negotiate(b, 15, 0, 0)
    exercise(b)
    b.run("ds5_link_mtu", 548)
    b.run("ds5_link_playback", 1)
    assert b.run("ds5_capture_set", 1)
    assert drain(b, 143)[5] == 3
    return b


def check_overlap(elf):
    b = Board(elf)
    # A fixed clock allows exercising the worker's production copy path on
    # the test stack. Include every alignment and both overlap directions.
    b.cpu.mem_write(b.symbols["in_codec"], bytes([1]))
    seed = Random(532).randbytes(4096)
    count = 0
    for size in (0, 1, 255, 256, 257, 511, 512, 513, 1024):
        for start in range(1024, 1028):
            for delta in (0, 1, 2, 3, 4, 8, 252, 255, 256, 257, 700):
                for end in {start + delta, start - delta}:
                    expected = bytearray(seed)
                    expected[end : end + size] = seed[start : start + size]
                    b.cpu.mem_write(SCRATCH, seed)
                    result = b.run(
                        "__wrap_memmove", SCRATCH + end, SCRATCH + start, size
                    )
                    assert result == SCRATCH + end
                    assert bytes(b.cpu.mem_read(SCRATCH, len(seed))) == expected
                    count += 1
    print(f"{count} aligned, unaligned and overlapping ARM memmove cases passed")
    for size in (*range(33), 63, 127, 192, 255, 256, 257, 511, 512, 513, 1024):
        for start in range(1024, 1028):
            expected = bytearray(seed)
            expected[start : start + size] = b"\xad" * size
            b.cpu.mem_write(SCRATCH, seed)
            result = b.run("__wrap_memset", SCRATCH + start, 0x1ad, size)
            assert result == SCRATCH + start
            assert bytes(b.cpu.mem_read(SCRATCH, len(seed))) == expected
    print("ARM codec memset preserved exact bounds across alignment and slice edges")


def compare(old, new, lib, frames):
    boards = [setup(old), setup(new)]
    rng = Random(768)
    voice = Voice(lib)
    capture_bytes = transmitted = 0
    for block in range(frames):
        mode = (block // 3) % 7
        stereo = bytearray()
        for n in range(block * 512, (block + 1) * 512):
            stereo.extend(
                pack(
                    "<4h",
                    waveform(n, mode, rng),
                    waveform(n, (mode + 3) % 7, rng),
                    waveform(n, 6, rng),
                    waveform(n, 3, rng),
                )
            )
        mono = (c.c_int16 * 480)(
            *(waveform(n, mode, rng) for n in range(block * 480, (block + 1) * 480))
        )
        compressed = c.create_string_buffer(71)
        assert lib.opus_encode(voice.enc, mono, 480, compressed, 71) == 71
        hid = sealed(bytes([0xA1, 0x31, 2, 0]) + compressed.raw)
        outputs = []
        # The attenuation path, buffers, report sequencing and CRC all run in
        # each production image. Switching the peer MTU exercises both framings.
        single = (block // 8) % 2 == 1
        for b in boards:
            b.run("ds5_link_mtu", 399 if single else 548)
            input_report(b, block & 255, bool((block // 4) % 2))
            for pos in range(0, len(stereo), 384):
                part = bytes(stereo[pos : pos + 384])
                b.cpu.mem_write(SCRATCH, part)
                b.run("ds5_link_pcm", SCRATCH, len(part))
            b.l2cap(0x42, hid)
            for _ in range(2):
                b.run("ds5_codec_step", budget=3_000_000)
            decoded = bytes(b.cpu.mem_read(b.symbols["mic_output"], 960))
            capture = bytearray()
            for _ in range(10):
                size = b.run("ds5_capture_usb", SCRATCH)
                assert size in (188, 192, 196)
                capture.extend(b.cpu.mem_read(SCRATCH, size))
            report = drain(b, 399 if single else 548) if single or block % 2 else b""
            if report:
                assert report[1] == (0x36 if single else 0x39)
            outputs.append((decoded, capture, report))
        assert outputs[0] == outputs[1], f"codec outputs diverged at frame {block}"
        capture_bytes += len(outputs[0][1])
        transmitted += bool(outputs[0][2])
    print(
        f"{frames} ARM speaker and mic frames, {transmitted} complete Bluetooth reports, "
        f"{frames * 480} decoded mic samples and {capture_bytes} USB capture bytes matched"
    )


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("baseline")
    parser.add_argument("candidate")
    parser.add_argument("libopus")
    parser.add_argument("--frames", type=int, default=256)
    args = parser.parse_args()
    if args.frames < 2 or args.frames % 2:
        parser.error("frame count must be positive and even")
    check_overlap(args.candidate)
    compare(args.baseline, args.candidate, c.CDLL(args.libopus), args.frames)
