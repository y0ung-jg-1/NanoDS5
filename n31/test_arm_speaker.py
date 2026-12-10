"""Run the NanoOS speaker image under Unicorn, decode its wire packets with host libopus."""

import argparse
import ctypes as c
import math
from random import Random
from struct import pack, unpack_from

from test_arm_transport import (
    SCRATCH,
    TIMER,
    UART,
    Board,
    exercise,
    negotiate,
    reassemble,
    sealed,
)
from unicorn import UC_HOOK_MEM_READ


def input_report(b, index, headset):
    report = bytearray(75)
    report[:4] = bytes((0xA1, 0x31, 0, index))
    report[56] = int(headset)
    b.l2cap(0x42, sealed(report))
    b.run("ds5_link_input", SCRATCH)
    assert b.cpu.mem_read(SCRATCH, 2) == bytes([1, index])


def feed(b, start, count, noise=False):
    rng = Random(start + 42)
    for pos in range(0, count, 48):
        pcm = bytearray()
        for n in range(start + pos, start + min(pos + 48, count)):
            left = int(12000 * math.sin(2 * math.pi * n * 8 / 512))
            pcm.extend(
                pack(
                    "<hhhh",
                    left if not noise else rng.randrange(-32768, 32768),
                    rng.randrange(-32768, 32768) if noise else 0,
                    8192,
                    -8192,
                )
            )
        b.cpu.mem_write(SCRATCH, bytes(pcm))
        b.run("ds5_link_pcm", SCRATCH, len(pcm))


def drain(b, size):
    data = bytearray()
    for _ in range((size + 4 + 26) // 27):
        b.fifo_space = 1024
        chunk = b.service()
        assert len(chunk) >= 5, "missing HCI fragment"
        data += chunk
        b.give_credit(1)
    report = reassemble(data, size)
    assert report == sealed(report[:-4])
    return report


def replay(elf, lib):
    b = Board(elf)
    negotiate(b, 15, 0, 0)
    exercise(b)
    # Stop mid-frame, after filling PCM, Opus and haptics slots with previous
    # stream data. The reopened stream must expose only new PCM to the codec.
    b.run("ds5_link_mtu", 548)
    b.run("ds5_link_playback", 1)
    old = pack("<hhhh", 1111, -2222, 7777, -8888)
    fresh = pack("<hhhh", -3333, 4444, -5555, 6666)

    def push(sample, frames):
        b.cpu.mem_write(SCRATCH, sample * frames)
        b.run("ds5_link_pcm", SCRATCH, 8 * frames, budget=500000)

    for _ in range(6):
        push(old, 512)
        assert b.run("ds5_codec_work", SCRATCH)
        tag = bytes(b.cpu.mem_read(SCRATCH, 8))
        b.cpu.mem_write(SCRATCH, tag + b"X" * 200)
        assert b.run("ds5_codec_result", SCRATCH)
    push(old, 511)
    b.run("ds5_link_playback", 0)
    b.run("ds5_link_playback", 1)
    push(fresh, 511)
    assert not b.run("ds5_codec_work", SCRATCH)
    push(fresh, 1)
    job_tag = SCRATCH+8192
    pcm = b.run("ds5_codec_work", job_tag)
    assert pcm
    # Earlier images store a private copy after the tag and return true.
    samples = job_tag+8 if pcm == 1 else pcm
    for _ in range(5):
        push(old, 512)
    push(old, 511)
    assert b.run("ds5_codec_current", job_tag)
    assert bytes(b.cpu.mem_read(samples, 2048)) == fresh[:4] * 512
    push(old, 1)
    assert not b.run("ds5_codec_current", job_tag)
    assert not b.run("ds5_codec_result", job_tag)
    push(old, 1)
    if pcm != 1:
        assert bytes(b.cpu.mem_read(samples, 8)) == old[:4] + fresh[:4]
    b.cpu.mem_write(SCRATCH, tag + b"X" * 200)
    assert not b.run("ds5_codec_result", SCRATCH)
    b.run("ds5_link_playback", 0)

    # Force a slice boundary at every available checkpoint, including across wrap.
    tick = 0xFFFFFF00

    def timer(cpu, access, addr, size, value, context):
        nonlocal tick
        tick = (tick + 200) & 0xFFFFFFFF
        cpu.mem_write(addr, pack("<I", tick))

    b.cpu.hook_add(UC_HOOK_MEM_READ, timer, begin=TIMER + 0x84, end=TIMER + 0x87)
    stack = b.symbols["stack"]
    b.cpu.mem_write(stack, bytes([0x5C]) * 65536)
    worker = b.symbols["worker"]

    def busy():
        return unpack_from("<I", b.cpu.mem_read(worker, 4))[0] != 0

    # Abort a suspended encode by closing and reopening the USB alternate.
    b.run("ds5_link_mtu", 548)
    b.run("ds5_link_playback", 1)
    feed(b, 0, 512)
    b.run("ds5_codec_step", budget=150000)
    assert busy()
    b.run("ds5_link_playback", 0)
    b.run("ds5_link_playback", 1)
    b.run("ds5_codec_step", budget=150000)
    assert not busy() and not b.service()

    pcm = (c.c_int16 * 960)()
    lib.opus_decoder_get_size.argtypes = [c.c_int]
    dec = c.create_string_buffer(lib.opus_decoder_get_size(2))
    lib.opus_decoder_init.argtypes = [c.c_void_p, c.c_int, c.c_int]
    lib.opus_decode.argtypes = [
        c.c_void_p,
        c.c_void_p,
        c.c_int,
        c.c_void_p,
        c.c_int,
        c.c_int,
    ]
    assert lib.opus_decoder_init(dec, 48000, 2) == 0
    # A producer can lap the six-frame ring while the encoder is suspended.
    # The next surviving job must replace the obsolete frame before it is sent.
    feed(b, 0, 512)
    b.run("ds5_codec_step", budget=150000)
    assert busy()
    job = b.symbols["work"] if "work" in b.symbols else b.symbols["frame"]
    old_frame = unpack_from("<I", b.cpu.mem_read(job + 4, 4))[0]
    feed(b, 0, 7 * 512)
    b.run("ds5_codec_step", budget=150000)
    assert busy() and unpack_from("<I", b.cpu.mem_read(job + 4, 4))[0] == old_frame + 2
    b.run("ds5_link_playback", 1)

    uninterrupted = Board(elf)
    negotiate(uninterrupted, 15, 0, 0)
    exercise(uninterrupted)
    uninterrupted.run("ds5_link_playback", 1)
    energy = [0, 0]
    cycles = []
    for group, (frames, headset) in enumerate(
        ((2, False), (1, True), (2, True), (1, False), (2, False), (1, True))
    ):
        mtu = 548 if frames == 2 else 547 if group == 3 else 399
        b.run("ds5_link_mtu", mtu)
        uninterrupted.run("ds5_link_mtu", mtu)
        for block in range(frames):
            feed(b, block * 512, 512, noise=group >= 4)
            feed(uninterrupted, block * 512, 512, noise=group >= 4)
            uninterrupted.run("ds5_codec_step", budget=2000000)
            calls = 0
            while True:
                b.run("ds5_codec_step", budget=150000)
                calls += 1
                if not busy():
                    break
                if calls == 2:
                    input_report(b, 30 + block + group, headset)
                    cmd = bytes([0x8C, 4]) + bytes(45)
                    b.cpu.mem_write(SCRATCH, cmd)
                    assert b.run(
                        "ds5_link_queue", b.run("ds5_link_epoch"), SCRATCH, len(cmd)
                    )
                    out = drain(b, 79)
                    expected_cmd = bytearray(cmd)
                    expected_cmd[1] |= 0x80
                    expected_cmd[7] |= 8
                    expected_cmd[37] = 2
                    assert out[1] == 0x31 and out[4:51] == expected_cmd
                assert calls < 1000
            assert calls > 2
            cycles.append(calls)
        out = drain(b, 548 if frames == 2 else 399)
        wave = 13 if frames == 2 else 14
        assert out[1] == (0x39 if frames == 2 else 0x36)
        assert out[wave : wave + frames * 64] == bytes([31, 225]) * (32 * frames)
        pos = wave + frames * 64
        assert out[pos : pos + 2] == bytes(
            [(0x16 if headset else 0x13) | (0xC0 if frames == 2 else 0x80), 200]
        )
        reference = drain(uninterrupted, 548 if frames == 2 else 399)
        assert (
            out[pos + 2 : pos + 2 + 200 * frames]
            == reference[pos + 2 : pos + 2 + 200 * frames]
        )
        for k in range(frames):
            data = bytes(out[pos + 2 + 200 * k : pos + 202 + 200 * k])
            assert lib.opus_decode(dec, data, 200, pcm, 480, 0) == 480
            for i, value in enumerate(pcm):
                if group < 4:
                    energy[i % 2] += value * value
    assert energy[0] > 100000000 and energy[0] > 8 * energy[1]
    # Falling back to the slower radio must still carry both rear channels.
    b.cpu.mem_write(UART + 0x28, pack("<I", 12))
    b.run("ds5_link_playback", 1)
    feed(b, 0, 1024)
    b.run("ds5_codec_step", budget=150000)
    assert not busy() and drain(b, 143)[1] == 0x32
    watermark = bytes(b.cpu.mem_read(stack, 65536))
    untouched = next(i for i, value in enumerate(watermark) if value != 0x5C)
    assert untouched > 16384
    print(
        f"ARM speaker: 9 Opus frames decoded; stack high water {65536 - untouched}/65536 bytes; {min(cycles)}–{max(cycles)} forced slices/frame; "
        "interleaved HID, headset routing, alternate reset and slow UART fallback passed"
    )


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("elf")
    parser.add_argument("libopus")
    args = parser.parse_args()
    replay(args.elf, c.CDLL(args.libopus))
