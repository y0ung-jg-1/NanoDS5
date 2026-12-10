"""Exercise the benchmark's counter decoder against USB transfers on the ARM image."""

import argparse
from bisect import bisect_left
import csv
import gzip
import sys
from pathlib import Path
from struct import pack

from test_arm_mouse import USBHost
from test_arm_rx import frame
from test_arm_transport import TIMER, Board, connect_peer, negotiate, reassemble, sealed

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
from input_stages import CADENCE_END, LIMITS_US, COUNTERS, OUTPUT_END, SNAPSHOT_SIZE, STAGES_END, WIRE, decode, interval


def replay(elf, speed, slow, submit_stages):
    b = Board(elf)
    usb = USBHost(b, speed)
    usb.enumerate()
    negotiate(b, 15, 0, int(slow))
    connect_peer(b)
    usb.tick(1)
    usb.tick(251)
    assert usb.enumerate()[0] == 0x0CE6054C
    usb.tick(252)
    usb.complete(0x83)

    def stats():
        return decode(usb.control(0xC1, 0x53, 1, 4, WIRE.size))

    start = stats()
    full = decode(usb.control(0xC1, 0x53, 1, 4, SNAPSHOT_SIZE))
    assert full[:4] == start[:4]  # long read of legacy image returns a short packet
    assert start[4] is None
    assert start[0][2] == (115384 if slow else 1500000)
    assert usb.control(0xC1, 0x53, 1, 4, 4) == b"INP2"
    b.receive(b"\xff" + b"".join(frame(i) for i in range(4)))
    # Reading the latest state through EP0 must not change the revision bound to IN.
    assert usb.control(0xA1, 1, 0x101, 0, 64)[1] == 4
    assert [usb.complete(0x83)[1] for _ in range(4)] == [1, 2, 3, 4]
    b.receive(frame(4))
    usb.armed.pop(0x83)
    usb.event(7, pack("<BBxxI", 0x83, 1, 0))
    usb.tick(262)
    assert usb.complete(0x83)[1] == 5
    first = interval(start, stats())
    assert first["parsed_to_usb_complete"]["counts"] == [
        4,
        0,
        0,
        0,
        0,
        0,
        0,
        1,
        0,
        0,
        0,
    ]
    assert first["device_ms"] == 10
    assert list(first["counts"].values()) == [10, 1, 5, 6, 5, 5, 1], first
    # SET_IDLE asks for the most recent state again with no new Bluetooth reports.
    usb.control(0x21, 10, 0x100, 0, 0)
    start = stats()
    usb.tick(270)
    usb.complete(0x83)
    assert list(interval(start, stats())["counts"].values()) == [0, 0, 0, 1, 1, 0, 0]
    usb.control(0x21, 9, 0x3F6, 0, 2, bytes([0xF6, 3]))
    usb.tick(271)
    usb.tick(521)
    usb.enumerate()
    end = stats()
    usb.enumerate()  # USB bus reset with the same Bluetooth connection and product.
    assert stats()[0][1] != end[0][1]
    assert end[0][0] == start[0][0] and end[0][1] != start[0][1]
    try:
        interval(start, end)
    except ValueError:
        pass
    else:
        raise AssertionError("cross-attachment sample accepted")

    def clock(us):
        b.cpu.mem_write(TIMER + 0x84, pack("<I", us & 0xFFFFFFFF))
        b.run("tusb_time_millis_api")

    usb.tick(522)
    usb.complete(0x83)
    def full_stats():
        return decode(usb.control(0xC1, 0x53, 1, 4, SNAPSHOT_SIZE))

    clock(0xFFFFFE00)
    start = full_stats() if submit_stages else stats()
    b.receive(frame(11))
    clock(0xFFFFFE00 + 990)
    b.receive(frame(12))
    clock(0xFFFFFE00 + 1000)
    assert usb.complete(0x83)[1] == 12
    assert usb.complete(0x83)[1] == 13
    b.receive(frame(13))
    clock(0xFFFFFE00 + 101000)
    usb.complete(0x83)
    wrapped = interval(start, full_stats() if submit_stages else stats())
    if submit_stages:
        assert wrapped["parsed_to_usb_submit"]["counts"] == [3] + [0] * 10
        assert wrapped["usb_submit_to_complete"]["counts"] == [1, 0, 0, 1, 0, 0, 0, 0, 0, 0, 1]
    bins = wrapped["parsed_to_usb_complete"]["counts"]
    assert bins == [1, 0, 0, 1, 0, 0, 0, 0, 0, 0, 1], bins
    # Four source timestamps across four USB completion buckets. Retry a
    # middle transition after reading the latest state via endpoint zero.
    start = stats()
    base = 0xFFFFFE00 + 102000
    for offset, index in ((0, 14), (1500, 15), (2200, 16), (3100, 17)):
        clock(base + offset)
        b.receive(frame(index))
    clock(base + 3200)
    assert usb.control(0xA1, 1, 0x101, 0, 64)[1] == 18
    assert usb.complete(0x83)[1] == 15
    usb.armed.pop(0x83)
    usb.event(7, pack("<BBxxI", 0x83, 1, 0))
    b.run("gamepad_update", 0)
    assert [usb.complete(0x83)[1] for _ in range(3)] == [16, 17, 18]
    measured = interval(start, stats())
    assert measured["parsed_to_usb_complete"]["counts"] == [1, 0, 0, 1, 1, 1, 0, 0, 0, 0, 0]
    assert list(measured["counts"].values()) == [8, 0, 4, 5, 4, 4, 1]
    if submit_stages:
        baseline = full_stats()
        old = decode(usb.control(0xC1, 0x53, 1, 4, OUTPUT_END))
        assert old[:6] == baseline[:6] and old[6] is None
        base += 10000
        clock(base)
        b.receive(frame(18))
        clock(base + 1000)
        b.receive(frame(19))
        clock(base + 5000)
        assert usb.complete(0x83)[1] == 19
        clock(base + 6000)
        usb.armed.pop(0x83)
        usb.event(7, pack("<BBxxI", 0x83, 1, 0))
        clock(base + 9000)
        b.run("gamepad_update", 0)
        # A snapshot between retry and completion counts only the first revision.
        middle = full_stats()
        clock(base + 12000)
        assert usb.complete(0x83)[1] == 20
        end = full_stats()
        for before, after, expected in ((baseline, middle, (6, 0, 6)), (middle, end, (7, 6, 5))):
            measured = interval(before, after)
            for field, expected_bin in zip(("parsed_to_usb_complete", "parsed_to_usb_submit",
                                             "usb_submit_to_complete"), expected, strict=True):
                bins = measured[field]["counts"]
                assert sum(bins) == bins[expected_bin] == 1, (field, bins, expected_bin)
    print(
        f"ARM {'HS' if speed else 'FS'}: {first['uart_divisor_baud']} baud; ACL, "
        "framing error, burst, retry, duplicate, reconnect and short read passed"
    )


def cadence(elf, speed):
    b = Board(elf)
    usb = USBHost(b, speed)
    usb.enumerate()
    negotiate(b, 15, 0, 0)
    connect_peer(b)
    usb.tick(1)
    usb.tick(251)
    usb.enumerate()

    def read(size=SNAPSHOT_SIZE):
        return decode(usb.control(0xc1, 0x53, 1, 4, size))

    def clock(us):
        b.cpu.mem_write(TIMER+0x84, pack("<I", us & 0xffffffff))

    def enhanced(ticks, corrupt=False):
        body = bytearray(75)
        body[:3] = bytes([0xa1, 0x31, 1])
        body[30:34] = pack("<I", ticks & 0xffffffff)
        report = sealed(body)
        if corrupt:
            report[-1] ^= 1
        b.l2cap(0x42, report)

    # Withhold USB IN completions throughout. Two valid reports arrive
    # together despite separate controller samples. Both clocks wrap.
    now = 0xfffffe00
    ticks = 0xffffffe0
    clock(now)
    start = read()
    old = read(STAGES_END)
    assert old[:7] == start[:7] and old[7] is None
    enhanced(ticks)
    clock(now+1000)
    b.l2cap(0x42, b"\xa1\x01"+bytes(9))
    enhanced(ticks+1, corrupt=True)
    for elapsed, advance in ((44000, 12000), (0, 12001), (4000, 132000), (64001, 192001)):
        now += elapsed
        ticks += advance
        clock(now)
        enhanced(ticks)
    result = interval(start, read())
    observed = result["enhanced_input_intervals"]
    assert result["counts"]["accepted_radio_inputs"] == 6
    assert result["counts"]["usb_completions"] == 0
    assert observed["nano_parse_counts"] == [1,0,0,0,0,1,0,0,0,1,1], observed
    assert observed["controller_sensor_counts"] == [0,0,0,0,0,1,1,0,0,1,1], observed

    # Read each delta separately so a pair of misclassified edges cannot
    # cancel out in the totals. Sensor edges use native ticks, including
    # the ticks immediately on either side of a whole microsecond.
    for limit in LIMITS_US:
        for offset in (-1, 0, 1):
            elapsed = limit + offset
            advance = limit*3 + offset
            start = read()
            now += elapsed
            ticks += advance
            clock(now)
            enhanced(ticks)
            after = read()
            expected_bins = (bisect_left(LIMITS_US, elapsed), bisect_left(LIMITS_US, (advance+2)//3))
            for old, new, expected in zip(start[7], after[7], expected_bins, strict=True):
                changes = [end-begin for begin, end in zip(old, new, strict=True)]
                assert sum(changes) == changes[expected] == 1 and min(changes) >= 0

    # Retain totals but never pair the first sample from a new link with
    # the previous controller. Re-enumerate using normal foreground updates.
    connect_peer(b, edge=True)
    usb.tick(200)
    usb.tick(450)
    assert usb.enumerate()[0] == 0x0df2054c
    start = read()
    enhanced(77)
    usb.tick(451)
    result = interval(start, read())
    assert result["counts"]["accepted_radio_inputs"] == 1
    assert not any(result["enhanced_input_intervals"]["nano_parse_counts"])
    # Rebuild enhanced reports with the recorded sensor ticks. Host timing
    # drives the simulated UART only; there is no on-device timing in this CSV.
    capture = Path(__file__).resolve().parent / "testdata/idle120.csv.gz"
    nano_bins, sensor_bins = [0]*11, [0]*11
    previous = None
    with gzip.open(capture, "rt") as stream:
        for row in csv.DictReader(stream):
            us = 500000 + int(row["host_ns"])//1000
            ticks = int(row["sensor_ticks"])
            clock(us)
            enhanced(ticks)
            if previous is None:
                start = read()
            else:
                gap_us = us-previous[0]
                gap_ticks = (ticks-previous[1]) & 0xffffffff
                nano_bins[bisect_left(LIMITS_US, gap_us)] += 1
                sensor_bins[bisect_left(LIMITS_US, (gap_ticks+2)//3)] += 1
            previous = us, ticks
    observed = interval(start, read())["enhanced_input_intervals"]
    assert sum(nano_bins) == 2719
    assert observed["nano_parse_counts"] == nano_bins
    assert observed["controller_sensor_counts"] == sensor_bins
    print(f"Replayed {sum(nano_bins)} recorded intervals: (32,64] ms "
          f"host-paced parser {nano_bins[9]}, controller sensor {sensor_bins[9]}")
    print(f"ARM {'HS' if speed else 'FS'}: independent sensor/parse cadence with USB held, "
          "clock wraps, basic report, bad CRC and peer change passed")


def uart_timing(elf, speed):
    b = Board(elf)
    usb = USBHost(b, speed)
    usb.enumerate()
    negotiate(b, 15, 0, 0)
    connect_peer(b)
    usb.tick(1)
    usb.tick(251)
    usb.enumerate()

    def read(size=SNAPSHOT_SIZE):
        return decode(usb.control(0xc1, 0x53, 1, 4, size))

    def clock(us):
        b.cpu.mem_write(TIMER+0x84, pack("<I", us & 0xffffffff))

    # Cross the device's microsecond wrap during reception. Stop after
    # the H4 type byte, mid-header, and after the first complete fragment.
    now = 0xffffffff-44600
    clock(now)
    b.receive(frame(0, acl_bytes=83))
    baseline = read()
    legacy = read(CADENCE_END)
    assert legacy[:8] == baseline[:8] and legacy[8] is None
    for index, (before_first, receiving) in enumerate(((43000,1000), (1000,43000)), start=1):
        now += before_first
        clock(now)
        data = frame(index, acl_bytes=27)
        b.receive(data[:1])
        clock(now+receiving//3)
        b.receive(data[1:4])
        clock(now+receiving//2)
        b.receive(data[4:32])
        # A complete ACL on a different handle shares the UART but cannot
        # replace the start time of this controller's partial PDU.
        b.l2cap(0x42, bytes(11), handle=18)
        now += receiving
        clock(now)
        b.receive(data[32:])
        result = interval(baseline, read())
        elapsed = result["enhanced_uart_intervals"]
        for name, duration in (("previous_parse_to_first_h4_byte_counts", before_first),
                               ("first_h4_byte_to_parse_counts", receiving)):
            expected = [0]*11
            expected[bisect_left(LIMITS_US,duration)] = 1
            assert elapsed[name] == expected, (name, elapsed)
        assert result["enhanced_input_intervals"]["nano_parse_counts"][9] == 1
        baseline = read()

    usb.tick(851)
    bad = bytearray(frame(3))
    bad[-1] ^= 1
    b.receive(bad)
    b.l2cap(0x42, bytes([0xa1, 1])+bytes(9))
    rejected = interval(baseline, read())
    assert rejected["counts"]["accepted_radio_inputs"] == 1
    assert not any(rejected["enhanced_uart_intervals"]["first_h4_byte_to_parse_counts"])
    connect_peer(b, edge=True)
    usb.tick(852)
    usb.tick(1102)
    usb.enumerate()
    baseline = read()
    usb.tick(1103)
    b.receive(frame(4))
    after = interval(baseline, read())["enhanced_uart_intervals"]
    assert sum(after["first_h4_byte_to_parse_counts"]) == 1
    assert not any(after["previous_parse_to_first_h4_byte_counts"])
    print(f"ARM {'HS' if speed else 'FS'}: equal 44 ms parse gaps resolved as "
          "43+1 and 1+43 ms; wrap, unrelated ACL, rejected input and reconnect passed")


def modes(elf, speed):
    b = Board(elf)
    usb = USBHost(b, speed)
    usb.enumerate()
    negotiate(b, 15, 0, 0)
    connect_peer(b)
    usb.tick(1)
    usb.tick(251)
    usb.enumerate()

    def read():
        return decode(usb.control(0xC1, 0x53, 1, 4, SNAPSHOT_SIZE))

    def event(mode, slots, *, handle=17, error=0):
        b.receive(bytes([4, 0x14, 6]) + pack("<BHBH", error, handle, mode, slots))

    start = read()
    assert start[4][0] == 4  # fixture seeded HID, skipped Connection Complete
    assert read() == start
    usb.tick(261)
    event(2, 64)
    assert read()[4][:2] == (2, 64)
    usb.tick(271)
    event(0, 0, handle=18)
    event(0, 0, error=0x0C)
    event(4, 0)  # reserved mode, current observation is still valid
    b.receive(bytes.fromhex("04 14 05 00 11 00 00 00"))
    usb.tick(281)
    event(2, 72)
    usb.tick(291)
    # Link changes between EP0 packets. The second half belongs to SETUP time.
    usb.event(6, pack("<BBHHH", 0xC1, 0x53, 1, 4, SNAPSHOT_SIZE))
    head = usb.complete(0x80)
    event(1, 4)
    rest = bytearray()
    while 0x80 in usb.armed:
        rest.extend(usb.complete(0x80))
    usb.complete(0, b"")
    midway = interval(start, decode(head + rest))["bluetooth_link_mode"]
    assert midway["at_end"] == {"mode": "sniff", "sniff_interval_ms": 45}
    assert midway["residence_ms"] == {
        "active": 0,
        "hold": 0,
        "sniff": 30,
        "park": 0,
        "unknown": 10,
    }
    usb.tick(296)
    event(0, 11)  # active mode has no sniff interval
    usb.tick(306)
    result = interval(start, read())["bluetooth_link_mode"]
    assert result["residence_ms"] == {
        "active": 10,
        "hold": 5,
        "sniff": 30,
        "park": 0,
        "unknown": 10,
    }
    assert (
        result["successful_mode_events"] == 4
        and result["rejected_events_for_link"] == 2
    )
    assert result["at_end"] == {"mode": "active", "sniff_interval_ms": None}
    print(
        f"ARM {'HS' if speed else 'FS'}: link-mode events, interval units, dwell and EP0 snapshot passed"
    )


def output_pressure(elf, speed):
    b = Board(elf)
    usb = USBHost(b, speed)
    usb.enumerate()
    negotiate(b, 15, 0, 0)  # 27 ACL payload bytes, two HCI credits
    connect_peer(b)
    usb.tick(1)
    usb.tick(251)
    usb.enumerate()
    usb.tick(300)

    def read():
        return decode(usb.control(0xc1, 0x53, 1, 4, SNAPSHOT_SIZE))

    start = read()
    for i in range(7):
        usb.complete(4, bytes([2]) + bytes(32) + pack("<I", i + 1))
    assert 4 not in usb.armed  # one slot reserved for an already armed write
    usb.tick(305)
    wire = bytearray(b.service() + b.service())
    assert wire and not b.service()
    usb.tick(315)
    usb.event(6, pack("<BBHHH", 0xc1, 0x53, 1, 4, SNAPSHOT_SIZE))
    packet = bytearray(usb.complete(0x80))
    b.give_credit(10, handle=18)
    b.give_credit(10)  # two were outstanding, count only usable credits
    while 0x80 in usb.armed:
        packet.extend(usb.complete(0x80))
    usb.complete(0, b"")
    midway = interval(start, decode(packet))["output_pressure"]
    assert midway["counts"] == {
        "host_queued": 7, "internal_queued": 0, "handed_to_acl": 1,
        "acl_packets_issued": 2, "completion_events": 0, "credits_returned": 0,
    }, midway
    assert midway["at_end"] == {
        "game_queue_depth": 6, "acl_queue_depth": 1, "acl_in_flight": 2, "acl_credit_limit": 2, "uart_acl_remaining": 0,
    }
    assert midway["residence_ms"] == {
        "game_queue_nonempty": 15, "fewer_than_two_slots_free": 5,
        "game_queue_without_credit": 10, "acl_queue_without_credit": 10, "uart_acl_pending": 0,
    }
    # UART backpressure can delay real bytes even though the controller has
    # available credits. The credit counter measures H4 allocation, not wire TX.
    b.fifo_space = 0
    assert not b.service() and not b.service()
    usb.tick(325)
    paused = interval(start, read())["output_pressure"]
    assert paused["counts"]["acl_packets_issued"] == 3
    assert paused["counts"]["credits_returned"] == 2 and paused["counts"]["completion_events"] == 1
    assert paused["residence_ms"]["game_queue_without_credit"] == 10
    assert paused["residence_ms"]["game_queue_nonempty"] == 25
    assert paused["residence_ms"]["uart_acl_pending"] == 10
    assert paused["at_end"]["uart_acl_remaining"] > 0
    # A real configuration change goes through the same queue as USB output.
    cfg = bytearray(usb.control(0xa1, 1, 0x3f7, 0, 32)[1:])
    cfg[18] = 1  # trigger strength override
    usb.control(0x21, 9, 0x3f6, 0, 33, bytes([0xf6, 1]) + cfg)
    b.fifo_space = 16384
    for _ in range(60):
        wire.extend(b.service())
        b.give_credit(1)
    # Each 79-byte PDU has one L2CAP header and four 5-byte H4 headers.
    packet_size = 79 + 4 + 4 * 5
    assert len(wire) == packet_size * 8
    for tag, offset in enumerate(range(0, len(wire), packet_size), start=1):
        report = reassemble(wire[offset:offset + packet_size], 79)
        assert report == sealed(report[:-4])
        assert report[36:40] == pack("<I", tag if tag <= 7 else 0)
    usb.tick(335)
    result = interval(start, read())["output_pressure"]
    assert result["counts"]["host_queued"] == 7 and result["counts"]["internal_queued"] == 1
    assert result["counts"]["handed_to_acl"] == 8 and result["at_end"]["game_queue_depth"] == 0
    assert result["counts"]["acl_packets_issued"] == result["counts"]["credits_returned"] == 32
    # One USB write spent 5 ms, six spent 25 ms, the internal command left
    # immediately. The 125 us .. 64 ms bins account for all eight handoffs.
    assert result["queued_to_acl_handoff"]["counts"] == [1,0,0,0,0,0,1,0,6,0,0]
    assert 4 in usb.armed
    print(f"ARM {'HS' if speed else 'FS'}: seven USB writes, queue reserve, partial H4, "
          "ten ms without credit, ten ms of UART pressure and 32 fragments accounted for")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("elf")
    parser.add_argument("--uart-timing", action="store_true")
    parser.add_argument("--cadence", action="store_true")
    parser.add_argument("--link-mode", action="store_true")
    parser.add_argument("--output-pressure", action="store_true")
    parser.add_argument("--submit-stages", action="store_true")
    args = parser.parse_args()
    elf = args.elf
    for speed in (0, 2):
        if args.uart_timing:
            uart_timing(elf, speed)
        if args.cadence:
            cadence(elf, speed)
        if args.output_pressure:
            output_pressure(elf, speed)
        if args.link_mode:
            modes(elf, speed)
        for slow in (False, True):
            replay(elf, speed, slow, args.submit_stages)
    a = decode(
        WIRE.pack(
            b"INP2",
            1,
            2,
            0,
            0xFFFFFFFE,
            *([0xFFFFFFFF] * len(COUNTERS)),
            0xFFFFFFFF,
            *([0] * 10),
        )
    )
    b = decode(WIRE.pack(b"INP2", 1, 2, 0, 3, *([2] * len(COUNTERS)), 2, *([0] * 10)))
    result = interval(a, b)
    assert result["device_ms"] == 5 and result["uart_divisor_baud"] is None
    assert set(result["counts"].values()) == {3}
