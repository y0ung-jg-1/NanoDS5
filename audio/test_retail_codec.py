import ctypes as c
import math
import struct
import sys

from elftools.elf.elffile import ELFFile
from unicorn import UC_ARCH_ARM, UC_MODE_ARM, UC_MODE_LITTLE_ENDIAN, Uc
from unicorn.arm_const import (
    UC_ARM_REG_LR,
    UC_ARM_REG_PC,
    UC_ARM_REG_R0,
    UC_ARM_REG_R1,
    UC_ARM_REG_R2,
    UC_ARM_REG_R3,
    UC_ARM_REG_SP,
)

arm = Uc(UC_ARCH_ARM, UC_MODE_ARM | UC_MODE_LITTLE_ENDIAN)
arm.mem_map(0x1000, 0x200000 - 0x1000)
with open(sys.argv[1], "rb") as f:
    elf = ELFFile(f)
    for seg in elf.iter_segments():
        if seg["p_type"] == "PT_LOAD" and seg["p_filesz"]:
            arm.mem_write(seg["p_vaddr"], seg.data())
    addr = {
        s.name: s["st_value"]
        for s in elf.get_section_by_name(".symtab").iter_symbols()
        if s.name
    }


def run(name, *args):
    for reg, arg in zip(
        (UC_ARM_REG_R0, UC_ARM_REG_R1, UC_ARM_REG_R2, UC_ARM_REG_R3), args
    ):
        arm.reg_write(reg, arg)
    arm.reg_write(UC_ARM_REG_SP, 0x1FF000)
    arm.reg_write(UC_ARM_REG_LR, 0x1001)
    arm.emu_start(addr[name], 0x1000, timeout=4000000)
    assert arm.reg_read(UC_ARM_REG_PC) == 0x1000, name
    return c.c_int32(arm.reg_read(UC_ARM_REG_R0)).value


ref = c.CDLL(sys.argv[2])


def host(name, argtypes, *args):
    fn = getattr(ref, name)
    fn.argtypes = argtypes
    fn.restype = c.c_int
    return fn(*args)


vp = c.c_void_p
i = c.c_int
speaker, mic, pcm, pkt = 0x80000, 0xC0000, 0xF0000, 0xF1000
encsize = run("opus_encoder_get_size", 2)
decsize = run("opus_decoder_get_size", 1)
assert 0 < encsize < mic - speaker and 0 < decsize < pcm - mic
hdec = c.create_string_buffer(host("opus_decoder_get_size", [i], 1))
assert run("ds5_speaker_init", speaker) == 0
assert run("ds5_mic_init", mic) == host("ds5_mic_init", [vp], hdec) == 0
source = c.create_string_buffer(host("opus_encoder_get_size", [i], 1))
assert host("opus_encoder_init", [vp, i, i, i], source, 48000, 1, 2053) == 0
# opus_encoder_ctl is variadic; ARM64 macOS requires the fixed argument signature.
ctl = ref.opus_encoder_ctl
ctl.argtypes = [vp, i] if sys.platform == "darwin" else [vp, i, i]
ctl.restype = i
assert ctl(source, 4006, i(0)) == 0 and ctl(source, 4002, i(56800)) == 0
sink = c.create_string_buffer(host("opus_decoder_get_size", [i], 2))
assert host("opus_decoder_init", [vp, i, i], sink, 48000, 2) == 0
speaker_pcm = c.create_string_buffer(1920)
expected_left, got_left, got_right = [], [], []
mic_max_error = 0
voice = c.create_string_buffer(71)
refout = c.create_string_buffer(960)
for block in range(25):
    signal = [
        int(12000 * math.sin(2 * math.pi * (n + block * 480) * 440 / 48000))
        for n in range(480)
    ]
    stereo = struct.pack("<960h", *(v for a in signal for v in (a, 0)))
    arm.mem_write(pcm, stereo)
    assert run("ds5_speaker_encode", speaker, pcm, pkt) == 0
    data = bytes(arm.mem_read(pkt, 200))
    assert (
        host("opus_decode", [vp, vp, i, vp, i, i], sink, data, 200, speaker_pcm, 480, 0)
        == 480
    )
    recovered = struct.unpack("<960h", speaker_pcm.raw)
    expected_left.extend(signal)
    got_left.extend(recovered[::2])
    got_right.extend(recovered[1::2])
    mono = struct.pack("<480h", *signal)
    assert host("opus_encode", [vp, vp, i, vp, i], source, mono, 480, voice, 71) == 71
    arm.mem_write(pkt, voice.raw)
    omit = block == 12
    assert (
        run("ds5_mic_decode", mic, 0 if omit else pkt, 0 if omit else 71, pcm)
        == host(
            "ds5_mic_decode",
            [vp, vp, i, vp],
            hdec,
            None if omit else voice,
            0 if omit else 71,
            refout,
        )
        == 0
    )
    actual = struct.unpack("<480h", arm.mem_read(pcm, 960))
    expected = struct.unpack("<480h", refout.raw)
    mic_max_error = max(
        mic_max_error, max(abs(a - b) for a, b in zip(actual, expected))
    )
assert run("ds5_mic_decode", mic, pkt, 70, pcm) < 0
left_energy = sum(x * x for x in got_left)
right_energy = sum(x * x for x in got_right)
assert left_energy > 8 * right_energy and left_energy > 100_000_000


# CELT introduces an algorithmic delay. Align the waveform against the source.
def correlation(delay):
    actual = got_left[480:]
    source = expected_left[480 - delay : len(expected_left) - delay]
    scale = math.sqrt(sum(x * x for x in actual) * sum(x * x for x in source))
    return sum(x * y for x, y in zip(actual, source)) / scale


assert max(correlation(delay) for delay in range(0, 240, 4)) > 0.95
# ARM and macOS fixed-point paths can round differently, including after loss.
assert mic_max_error <= 32, mic_max_error
print(
    f"25 ARM speaker and microphone frames passed, including microphone loss concealment. "
    f"Peak microphone difference {mic_max_error}/32768. "
    f"Encoder {encsize} bytes, decoder {decsize} bytes."
)
