"""Compare full reports and count selected ARM jobs across silence and attacks."""

import argparse
from struct import pack

from test_arm_codec_parity import setup
from test_arm_speaker import drain
from test_arm_transport import SCRATCH
from unicorn import UC_HOOK_CODE


def encode(b, pcm, measure):
    b.cpu.mem_write(SCRATCH, pcm)
    b.run("ds5_link_pcm", SCRATCH, len(pcm), budget=500000)
    count = 0

    def step(*_):
        nonlocal count
        count += 1

    if measure:
        hook = b.cpu.hook_add(UC_HOOK_CODE, step)
        b.cpu.ctl_flush_tb()
    b.run("ds5_codec_step", budget=3000000)
    if measure:
        b.cpu.hook_del(hook)
        b.cpu.ctl_flush_tb()
    assert not any(b.cpu.mem_read(b.symbols["worker"], 4))
    return count


def compare(old, new):
    boards = [setup(old), setup(new)]
    candidate = boards[1]
    # Vary the two rear channels even during total front-channel silence.
    # Exercise the first and last stereo samples and a one-LSB departure.
    attacks = {32: (0, 1, 1), 33: (511, 0, -32768), 130: (0, 0, 18000)}
    probes = {
        15: "probe",
        31: "idle",
        33: "impulse",
        129: "idle after tail",
        130: "attack",
    }
    for i in range(228):
        pcm = bytearray(pack("<4h", 0, 0, i * 100, -i * 100) * 512)
        if i in attacks:
            pos, ch, value = attacks[i]
            pcm[pos * 8 + ch * 2 : pos * 8 + ch * 2 + 2] = pack("<h", value)
        if i == 226:
            for b in boards:
                b.run("ds5_link_playback", 0)
                b.run("ds5_link_playback", 1)
        single = 32 <= i < 130
        counts, packets = [], []
        for b in boards:
            b.run("ds5_link_mtu", 399 if single else 548)
            counts.append(encode(b, bytes(pcm), i in probes))
            if single or i % 2:
                packets.append(drain(b, 399 if single else 548))
        if packets:
            assert packets[0] == packets[1], f"wire mismatch at block {i}"
        cached = candidate.cpu.mem_read(candidate.symbols["repeat_silence"], 1)[0]
        if i in attacks or i == 226:
            assert not cached, f"stale silence at block {i}"
        if i in (31, 129, 225):
            assert cached and (i not in probes or counts[1] * 10 < counts[0])
        if i in probes:
            print(f"{probes[i]}: {counts[0]} -> {counts[1]} ARM instructions")
    print(
        "228 blocks matched across filter tails, changing haptics, impulses and restart"
    )


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("baseline")
    parser.add_argument("candidate")
    args = parser.parse_args()
    compare(args.baseline, args.candidate)
