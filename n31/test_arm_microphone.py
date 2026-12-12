"""Replay DualSense mic packets through the full ARM codec and sample the USB capture buffer."""

import argparse
import ctypes as c
import math
from collections import deque
from struct import pack, unpack, unpack_from

from test_arm_home import HomeBus
from test_arm_edge_profiles import write_profile
from test_arm_host_wake import observe_wake_pulse
from test_arm_mouse import connect_mouse
from test_arm_speaker import drain, feed, input_report
from test_arm_transport import SCRATCH, TIMER, Board, exercise, negotiate, sealed
from unicorn import UC_HOOK_MEM_READ


class Voice:
    def __init__(self, lib):
        self.lib = lib
        vp, i = c.c_void_p, c.c_int
        lib.opus_encoder_get_size.argtypes = [i]
        lib.opus_decoder_get_size.argtypes = [i]
        lib.opus_encoder_init.argtypes = [vp, i, i, i]
        lib.opus_decoder_init.argtypes = [vp, i, i]
        lib.opus_encoder_ctl.argtypes = [vp, i]
        lib.opus_encode.argtypes = [vp, vp, i, vp, i]
        lib.opus_decode.argtypes = [vp, vp, i, vp, i, i]
        self.enc = c.create_string_buffer(lib.opus_encoder_get_size(1))
        self.dec = c.create_string_buffer(lib.opus_decoder_get_size(1))
        assert not lib.opus_encoder_init(self.enc, 48000, 1, 2053)
        assert not lib.opus_decoder_init(self.dec, 48000, 1)
        assert not lib.opus_encoder_ctl(self.enc, 4006, i(0))
        assert not lib.opus_encoder_ctl(self.enc, 4002, i(56800))
        self.expected = []

    def packet(self, block, muted=False):
        mono = (c.c_int16 * 480)()
        if not muted:
            mono[:] = [round(9000 * math.sin((block * 480 + n) * 0.049)) for n in range(480)]
        data = c.create_string_buffer(71)
        assert self.lib.opus_encode(self.enc, mono, 480, data, 71) == 71
        assert self.lib.opus_decode(self.dec, data, 71, mono, 480, 0) == 480
        self.expected.extend(mono)
        return sealed(bytes([0xA1, 0x31, 2, 0]) + data.raw)


def replay(elf, lib):
    b = Board(elf)
    negotiate(b, 15, 0, 0)
    exercise(b)
    b.run("ds5_link_mtu", 548)
    b.run("ds5_link_playback", 1)
    assert b.run("ds5_capture_set", 1)
    assert drain(b, 143)[5] == 3
    # Force a return to the foreground at every codec checkpoint.
    tick = 0

    def timer(cpu, access, addr, size, value, context):
        nonlocal tick
        tick = (tick + 200) & 0xFFFFFFFF
        cpu.mem_write(addr, pack("<I", tick))

    b.cpu.hook_add(UC_HOOK_MEM_READ, timer, begin=TIMER + 0x84, end=TIMER + 0x87)

    def busy():
        return any(b.cpu.mem_read(b.symbols["worker"], 4))

    def capture():
        assert b.run("ds5_capture_usb", SCRATCH) == 192
        result = unpack("<96h", b.cpu.mem_read(SCRATCH, 192))
        assert result[::2] == result[1::2]
        return result[::2]

    voice = Voice(lib)
    received = []
    for block in range(16):
        p = voice.packet(block)
        if block == 0:
            b.l2cap(0x42, p[:-1] + bytes([p[-1] ^ 1]))
            b.l2cap(0x42, p[:-2])
            b.run("ds5_codec_step")
            assert not busy() and capture() == (0,) * 48
        b.l2cap(0x42, p)
        feed(b, block * 512, 512)
        # Both jobs are pending; give each one frame before picking another.
        jobs = []
        for _ in range(2):
            calls = 0
            while True:
                b.run("ds5_codec_step", budget=170000)
                calls += 1
                if calls == 1:
                    assert busy()
                    jobs.append(int(b.cpu.mem_read(b.symbols["decoding"], 1)[0]))
                if calls == 2:
                    input_report(b, 70 + block, False)
                if not busy():
                    break
                assert calls < 1500
        assert sorted(jobs) == [0, 1]
        if block % 2 == 1:
            output = drain(b, 548)
            assert output[1] == 0x39 and (output[5] & 1)
        if block >= 4:
            for _ in range(10):
                received.extend(capture())
        else:
            assert capture() == (0,) * 48
    assert len(received) == 5760
    baseline = voice.expected[: len(received)]
    peak = max(abs(x - y) for x, y in zip(received[:480], baseline[:480]))
    dot = sum(x * y for x, y in zip(received, baseline))
    corr = dot / math.sqrt(sum(x * x for x in received) * sum(y * y for y in baseline))
    assert peak <= 32 and corr > 0.999, (peak, corr)

    b.l2cap(0x42, voice.packet(16))
    b.run("ds5_codec_step", budget=170000)
    assert busy()
    b.run("ds5_capture_set", 0)
    assert drain(b, 143)[5] == 2
    b.run("ds5_codec_step")
    assert not busy() and not b.run("ds5_capture_usb", SCRATCH)
    assert b.run("ds5_capture_set", 1)
    assert not any(capture())
    b.run("ds5_link_reset")
    assert not b.run("ds5_capture_usb", SCRATCH)
    print(
        f"Duplex ARM: {len(received)} microphone frames, reference correlation {corr:.7f}, "
        f"first 480 peak error {peak}; 16 simultaneous speaker frames and interleaved gamepad input passed"
    )


def game_effects(ms, edge):
    # Distinct bytes expose cross-wired motors, trigger blocks, LEDs and Edge tail.
    state = bytearray((ms // 16 + 13 * i) & 255 for i in range(63 if edge else 47))
    state[0:2] = bytes([0x0f, 0x14])
    state[10], state[21] = 0x21, 0x26
    state[32:36] = pack("<I", ms)
    return bytes(state)


def sustained(elf, lib, duration, usb_mouse=False, pmu_stall=False, mute_test=False, wake_keyboard=False, shortcuts=False, edge_profiles=False, afh_test=False):
    """Exercise wire capacity at fixed USB, pad and mic cadences; virtual time only."""

    usb = None
    radio_mode = 1
    if usb_mouse:
        b, usb = connect_mouse(elf, 2, wake_keyboard, edge=edge_profiles)
        # Drain the attachment report before timing the first live input.
        usb.tick(900)
        usb.complete(0x83)
        if wake_keyboard:
            edges = observe_wake_pulse(b)
            usb.control(0, 3, 1, 0, 0)
            usb.event(4, b"")
            state = bytearray(75)
            state[:7] = bytes([0xA1, 0x31, 1, 128, 128, 128, 128])
            state[10], state[12], state[35], state[39] = 8, 1, 128, 128
            b.l2cap(0x42, sealed(state))
            usb.tick(906)
            assert [level for level, _ in edges] == [1, 0]
            usb.event(5, b"")
            resume = b.run("tusb_time_millis_api")
            usb.tick(910)
            usb.complete(0x83)
            keys = []
            if shortcuts:
                # All nine slots enabled. The synthetic Mute button holds
                # Ctrl+C after the wake keyboard has finished both strokes.
                slots = b"".join(bytes([btn,253,0,1,6,0,2]) for btn in [22,*range(8,16)])
                usb.control(0x41,2,0xfb,4,len(slots),slots)
        b.receive(bytes.fromhex("04 0e 03 01 00 00"))  # One HCI command credit.
        if afh_test and "ds5_nano_afh_request" not in b.symbols:
            raise ValueError("--afh requires a diagnostic or AFH-enabled image")
        if "ds5_nano_afh_request" in b.symbols:
            # An image with a boot radio policy writes it and verifies it before audio starts.
            b.fifo_space = 1024
            boot_command = b.service()
            if boot_command:
                assert boot_command in (bytes.fromhex("01 49 0c 01 00"), bytes.fromhex("01 49 0c 01 01"))
                radio_mode = boot_command[-1]
                b.complete(0x0c49, 0)
                assert b.service() == bytes.fromhex("01 48 0c 00")
                b.complete(0x0c48, 0, bytes([radio_mode]))
        b.run("ds5_link_mtu", 548)
        usb.control(1, 11, 1, 2, 0)
        usb.control(1, 11, 1, 3, 0)
    else:
        b = Board(elf)
        negotiate(b, 15, 0, 0)
        exercise(b)
        b.run("ds5_link_mtu", 548)
        b.run("ds5_link_playback", 1)
        assert b.run("ds5_capture_set", 1)
    assert drain(b, 143)[5] == 3
    home = HomeBus(b) if pmu_stall else None
    if home:
        b.run("n31_home_enable")
    source = Voice(lib)
    wire = bytearray()
    msg = bytearray()
    credits = audio = commands = control_outputs = 0
    queries = measurements = 0
    signal = 0
    lengths = 0
    game_delays = []
    silent = 0
    afh_checks = 0
    live_reports = (*range(0x70, 0x7c), 0x81)
    profile_reads = 0
    profile_fragments = 0
    expected_fragments = deque()
    profile_sent = False
    lights = []
    for ms in range(duration + 30):
        b.fifo_space = 150  # 1.5 Mbaud, 8N1, one virtual millisecond
        if credits and ms % 97 >= 4:  # periodic four-ms pause in credit returns
            b.give_credit(credits)
            credits = 0
        if home:
            home.now = (1000 + ms) * 1000
            home.stuck = ms % 1000 < 650
            assert not home.poll() and home.peak < 180
        if ms < duration:
            muted = mute_test and bool((ms // 400) % 2)
            if edge_profiles:
                rid = live_reports[profile_reads % len(live_reports)]
                if ms % 100 == 21:
                    usb.event(6, pack("<BBHHH", 0xa1, 1, 0x300 | rid, 0, 64))
                    profile_sent = False
                if ms % 100 == 65:
                    assert profile_sent
                    answer = sealed(bytes([0xa3, rid]) + bytes([profile_reads & 255]) * 59)
                    b.l2cap(0x41, answer)
                if ms % 100 == 66:
                    expected_fragments.extend(write_profile(usb, ms // 100))
            if afh_test and ms % 1000 in (70, 90):
                record = usb.control(0xc1, 0x54, 0, 4, 12)
                magic, generation, requested, phase, observed, error = unpack("<4sIBBBB", record)
                assert magic == b"AFH1"
                if ms % 1000 == 70:
                    usb.control(0x41, 0x54, afh_checks % 2, 4, 4, pack("<I", generation))
                else:
                    assert (requested, phase, observed, error) == (afh_checks % 2, 5, afh_checks % 2, 0)
                    afh_checks += 1
            if usb and ms % 10 == 0 and not (edge_profiles and 21 < ms % 100 < 65):
                if queries % 2:
                    status = usb.control(0xC1, 1, 0xF9, 4, 2)
                else:
                    report = usb.control(0xA1, 1, 0x03F9, 0, 64)
                    assert report[0] == 0xF9
                    status = report[1:]
                assert status == bytes([signal & 255, 0x83])
                queries += 1
            if usb:
                usb.complete(2, pack("<4h", 1000, -1000, 8192, -8192) * 48)
            else:
                feed(b, ms * 48, 48)
            if ms % 10 == 0:
                b.l2cap(0x42, source.packet(ms // 10, muted))
            if ms % 4 == 0:
                if usb:
                    press = shortcuts and ms >= 1000 and (ms // 40) % 2
                    usb.touch(1000 + ms, 100 + 12 * ((ms // 4) % 2), 100, pad=4 if press else 0, status=int(muted) << 2)
                else:
                    input_report(b, (ms // 4) & 255, False)
            if ms % 16 == 0:
                cmd = game_effects(ms, edge_profiles)
                if usb:
                    # A live Edge profile read can already own the control pipe.
                    if ms % 48 and not (edge_profiles and 21 <= ms % 100 <= 65):
                        data = cmd if ms % 48 == 16 else b"\x02" + cmd
                        usb.control(0x21, 9, 0x0202, 0, len(data), data)
                        control_outputs += 1
                    else:
                        usb.complete(4, b"\x02" + cmd)
                else:
                    b.cpu.mem_write(SCRATCH, cmd)
                    assert b.run("ds5_link_queue", b.run("ds5_link_epoch"), SCRATCH, len(cmd))
            # The short replay above separately preempts both jobs at each checkpoint.
            # This test advances wire time independently of the emulator's CPU speed.
            for _ in range(2):
                b.run("ds5_codec_step", budget=2000000)
            if usb:
                usb.tick(1000 + ms)
                if edge_profiles and ms % 100 == 65:
                    assert usb.complete(0x80) == answer[1:]
                    usb.complete(0, b"")
                    profile_reads += 1
                if wake_keyboard and 0x86 in usb.armed:
                    keys.append((1000 + ms - resume, usb.complete(0x86)))
                if ms % 4 == 0:
                    game = usb.complete(0x83)
                    assert (
                        game[0] == 1
                        and game[33] == 135
                        and unpack_from("<I", game, 28)[0] == 1000 + ms
                    )
                    if ms:
                        pointer = usb.complete(0x85)
                        dx = int.from_bytes(pointer[2:3], "little", signed=True)
                        assert (
                            pointer[:2] == b"\x03\x00"
                            and (dx > 0) == bool((ms // 4) % 2)
                            and abs(dx) in (13, 14)
                        )
                assert 0x83 not in usb.armed and 0x85 not in usb.armed
                pcm = unpack("<96h", usb.complete(0x81))
            else:
                assert b.run("ds5_capture_usb", SCRATCH) == 192
                pcm = unpack("<96h", b.cpu.mem_read(SCRATCH, 192))
            assert pcm[::2] == pcm[1::2]
            if mute_test and ms % 400 >= 200:
                # Allow the codec and elastic capture buffer to settle at each edge.
                peak = max(map(abs, pcm))
                assert peak < 64 if muted else peak > 1000
            if not mute_test and ms >= 60 and not any(pcm):
                silent += 1
        for _ in range(8):
            part = b.service(200 + ms)
            if not part:
                break
            wire += part
            while len(wire) >= 4:
                if wire[0] == 1:
                    size = 4 + wire[3]
                    if len(wire) < size:
                        break
                    command = bytes(wire[:size])
                    del wire[:size]
                    if afh_test and command[:4] == bytes.fromhex("01 49 0c 01"):
                        radio_mode = command[4]
                        assert radio_mode in (0,1)
                        b.complete(0x0c49, 0)
                        continue
                    if afh_test and command == bytes.fromhex("01 48 0c 00"):
                        b.complete(0x0c48, 0, bytes([radio_mode]))
                        continue
                    assert command == bytes.fromhex("01 05 14 02 11 00")
                    measurements += 1
                    signal = -(1 + measurements % 35)
                    b.complete(0x1405, 0, pack("<Hb", 17, signal))
                    continue
                if len(wire) < 5 or len(wire) < 5 + unpack_from("<H", wire, 3)[0]:
                    break
                handle, n = unpack_from("<HH", wire, 1)
                assert wire[0] == 2 and n <= 27
                payload = wire[5 : 5 + n]
                del wire[: 5 + n]
                credits += 1
                if handle == 0x2011:
                    assert not msg
                    lengths, cid = unpack_from("<HH", payload)
                    assert cid == 0x61 or (edge_profiles and cid == 0x60)
                    payload = payload[4:]
                else:
                    assert handle == 0x1011 and msg
                msg += payload
                if len(msg) == lengths:
                    if cid == 0x60:
                        if msg[0] == 0x53:
                            assert expected_fragments and msg == expected_fragments.popleft()
                            b.l2cap(0x41, b"\x00")
                            profile_fragments += 1
                        else:
                            assert not profile_sent and msg == bytes([0x43, live_reports[profile_reads % len(live_reports)]])
                            profile_sent = True
                        msg.clear()
                        continue
                    assert msg == sealed(msg[:-4])
                    if msg[1] == 0x39:
                        assert lengths == 548 and msg[5] & 1
                        assert msg[13:141] == bytes([31, 225]) * 64
                        audio += 1
                    elif msg[1] == 0x32 and mute_test:
                        assert lengths == 143 and msg[2:7] == bytes.fromhex("10 90 3f 00 01")
                        lights.append(msg[13])
                    else:
                        assert msg[1] == 0x31 and lengths == 79
                        value = unpack_from("<I", msg, 36)[0]
                        assert value == commands * 16
                        expected = bytearray(game_effects(value, edge_profiles).ljust(63, b"\0"))
                        expected[1] |= 0x80  # Default speaker pre-gain overrides these bits.
                        expected[37] = (expected[37] & 0xf8) | 2
                        assert msg[4:67] == expected and msg[67:75] == bytes(8)
                        game_delays.append(ms - value)
                        commands += 1
                    msg.clear()
    assert not wire and not msg and not silent
    if afh_test:
        assert afh_checks == len(range(90,duration,1000))
        print(f"Verified {afh_checks} radio assessment changes and controller read-backs during streaming")
    assert audio == duration * 48 // 1024 and commands == (duration + 15) // 16
    if mute_test:
        assert lights == [i % 2 for i in range(1, (duration - 1) // 400 + 1)]
        print(f"Confirmed {len(lights)} ordered mute-light changes during duplex audio")
    if wake_keyboard:
        down = bytes([0, 0, 0x68]) + bytes(5)
        expected = [(150, down), (230, bytes(8)), (430, down), (510, bytes(8))]
        if shortcuts:
            for ms in range(1000,duration,40):
                state = bytes([1,0,6,0,0,0,0,0]) if (ms // 40) % 2 else bytes(8)
                expected.append((1000+ms-resume,state))
        assert keys == expected, keys
        if shortcuts:
            print(f"Verified {len(expected)-4} shortcut transitions with all nine slots enabled")
        print("Both wake-key presses and releases arrived on schedule during streaming")
    if home:
        _, _, good, failed = unpack("<4I", b.cpu.mem_read(b.symbols["input_debug"], 16))
        assert good and failed and home.word("input_i2c_n") > good
        print(
            f"PMU under load: {good} successful Home polls, {failed} failed, "
            f"longest input_poll {home.peak} virtual us"
        )
    if usb:
        if edge_profiles:
            assert profile_reads == duration // 100 and profile_fragments == 3 * profile_reads
            assert not expected_fragments
            print(f"Completed {profile_reads} live Edge reads and {profile_fragments} ordered profile fragments during streaming")
        assert queries == duration // 10 - 4 * profile_reads and measurements == duration // 100 + 1
        print(
            f"USB status: {queries} reads during streaming, {measurements} HCI measurements including final refresh"
        )
        print(
            f"USB endpoints: {duration // 4} ordered gamepad reports, {duration // 4 - 1} concurrent mouse reports, "
            f"{duration} speaker and mic transfers per direction, {commands-control_outputs} interrupt OUT "
            f"and {control_outputs} control SET_REPORT game effects"
        )
    game_delays.sort()
    # Each tag contains the virtual USB submission time in milliseconds.
    # Use observed nearest ranks so the tails stay in the model's time units.
    p50, p95, p99 = (game_delays[(len(game_delays)*p+99)//100-1] for p in (50,95,99))
    print(
        f"{duration} virtual ms: {audio} simultaneous haptic/stereo packets, "
        f"{commands} tagged outputs, {duration // 4} pad inputs, {duration // 10} mic packets; "
        f"all output tags in order, P50/P95/P99/max {p50}/{p95}/{p99}/{game_delays[-1]} virtual ms to last H4 byte; "
        + ("microphone tone/silence followed mute" if mute_test else "no silent capture slice after warmup")
    )


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("elf")
    parser.add_argument("libopus")
    parser.add_argument("--stress-ms", type=int, choices=(3200, 32000))
    parser.add_argument("--mute-light", action="store_true", help="alternate microphone tone and mute feedback every 400 ms")
    parser.add_argument(
        "--usb-mouse",
        action="store_true",
        help="drive sustained traffic through the compiled USB stack",
    )
    parser.add_argument(
        "--pmu-stall",
        action="store_true",
        help="run Home PMU polling with intermittent STOP failures during USB stress",
    )
    parser.add_argument("--wake-keyboard", action="store_true", help="exercise both post-resume wake strokes during USB streaming")
    parser.add_argument("--shortcuts", action="store_true", help="exercise shortcut holds alongside wake, input and audio")
    parser.add_argument("--edge-profiles", action="store_true", help="read live Edge reports and program three-part profiles during streaming")
    parser.add_argument("--afh", action="store_true", help="switch radio channel assessment on a diagnostic or AFH-enabled image")
    args = parser.parse_args()
    if args.afh and not args.usb_mouse:
        parser.error("--afh requires --usb-mouse")
    if args.edge_profiles and not args.usb_mouse:
        parser.error("--edge-profiles requires --usb-mouse")
    if args.shortcuts and not args.wake_keyboard:
        parser.error("--shortcuts requires --wake-keyboard")
    if args.wake_keyboard and not args.usb_mouse:
        parser.error("--wake-keyboard requires --usb-mouse")
    if args.pmu_stall and not args.usb_mouse:
        parser.error("--pmu-stall requires --usb-mouse")
    if args.mute_light and not args.usb_mouse:
        parser.error("--mute-light requires --usb-mouse")
    if args.usb_mouse and not args.stress_ms:
        parser.error("--usb-mouse requires --stress-ms")
    lib = c.CDLL(args.libopus)
    replay(args.elf, lib)
    if args.stress_ms:
        sustained(args.elf, lib, args.stress_ms, args.usb_mouse, args.pmu_stall, args.mute_light, args.wake_keyboard, args.shortcuts, args.edge_profiles, args.afh)
