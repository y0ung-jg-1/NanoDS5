"""Summarize timestamped input or tagged round trips without inferring one-way input latency."""

import csv
import gzip
import itertools
import json
import math
import sys
from collections import deque
from pathlib import Path


def distribution(values, *, signed=False):
    ordered = sorted(values)
    if not ordered:
        return None
    if (not signed and ordered[0] < 0) or not all(math.isfinite(v) for v in ordered):
        raise ValueError("invalid duration")
    return {
        key: round(ordered[math.ceil(q * len(ordered)) - 1], 3)
        for key, q in (("p50", 0.5), ("p95", 0.95), ("p99", 0.99), ("max", 1))
    }


def echo_summary(reader):
    rows = list(reader)
    if not rows:
        raise ValueError("empty echo capture")

    def durations(column, subset):
        return distribution(float(r[column]) / 1000 for r in subset if r[column])

    result = {
        "attempts": len(rows),
        "missing_echoes": sum(not r["roundtrip_us"] for r in rows),
        "usb_call_ms": durations("usb_call_us", rows),
        "roundtrip_ms": durations("roundtrip_us", rows),
    }
    if "usb_status" in reader.fieldnames:
        failed = sum(int(row["usb_status"], 0) != 0 for row in rows)
        result["failed_submissions"] = failed
        result["last_usb_status"] = int(rows[-1]["usb_status"], 0)
        result["submitted_without_echo"] = sum(
            not int(row["usb_status"], 0) and not row["roundtrip_us"] for row in rows
        )
    if "submit_offset_us" in reader.fieldnames:
        offsets = [float(r["submit_offset_us"]) for r in rows]
        if offsets[0] != 0 or any(not math.isfinite(t) for t in offsets):
            raise ValueError("invalid USB submit offsets")
        gaps = [b - a for a, b in zip(offsets, offsets[1:])]
        if any(gap <= 0 for gap in gaps):
            raise ValueError("USB submit offsets must increase")
        result["actual_submit_hz"] = round(len(gaps) * 1e6 / offsets[-1], 3) if gaps else None
        result["submit_interval_ms"] = distribution(gap / 1000 for gap in gaps)
        if {"input_reports", "fresh_inputs"}.issubset(reader.fieldnames):
            inputs = [int(r["input_reports"]) for r in rows[:-1]]
            fresh = [int(r["fresh_inputs"]) for r in rows[:-1]]
            if (rows[-1]["input_reports"] or rows[-1]["fresh_inputs"]
                    or any(not 0 <= f <= n for f, n in zip(fresh, inputs))):
                raise ValueError("invalid input counts between USB submissions")
            result["concurrent_input_reports"] = sum(inputs)
            result["concurrent_fresh_inputs"] = sum(fresh)
            result["concurrent_fresh_hz"] = round(sum(fresh) * 1e6 / offsets[-1], 3) if gaps else None
    if "fresh_in_call" in reader.fieldnames:
        # Retain the distribution of slower API calls even when USB rejected a
        # write. The time window is the host's synchronous SetReport invocation.
        slow = []
        for row in rows:
            span = float(row["usb_call_us"])
            n = int(row["fresh_in_call"])
            first, last = row["first_fresh_in_call_us"], row["last_fresh_in_call_us"]
            if (n < 0 or ((n > 0) != bool(first)) or ((n > 0) != bool(last))
                    or (n and not 0 <= float(first) <= float(last) <= span)):
                raise ValueError("Invalid input timestamps inside a USB write")
            if span >= 25000:
                slow.append(n)
        result["writes_at_least_25ms"] = {
            "calls": len(slow), "with_fresh_input": sum(n > 0 for n in slow),
            "fresh_inputs": sum(slow),
        }
    if "phase" in reader.fieldnames:
        result["incomplete_traces"] = sum(r["phase"] != "4" for r in rows)
        groups = {}
        for row in rows:
            if row["phase"]:
                groups.setdefault((row["epoch"], row["uart_baud"]), []).append(row)
        result["device_sessions"] = [
            {
                "epoch": int(epoch),
                "uart_baud": int(baud),
                "samples": len(samples),
                **{
                    field[:-3] + "_ms": durations(field, samples)
                    for field in (
                        "output_queue_us",
                        "bt_submit_to_echo_us",
                        "input_to_fifo_us",
                    )
                },
            }
            for (epoch, baud), samples in groups.items()
        ]
    return result


def delivery_variation_1s(samples):
    """Extrema of elapsed host time minus elapsed sensor time over spans <= 1 s."""
    lowest = deque()
    highest = deque()
    previous = None
    phase = 0  # Thirds of a nanosecond, so a 3 MHz sensor tick is exactly 1000.
    extrema = {}
    for host, tick in samples:
        if previous is not None:
            elapsed = host - previous[0]
            ticks = (tick - previous[1]) & 0xFFFFFFFF
            if elapsed > 1_000_000_000 or ticks >= 2**31:
                lowest.clear()
                highest.clear()
                phase = 0
            else:
                phase += 3 * elapsed - 1000 * ticks
        previous = host, tick
        for queue, direction, name in ((lowest, 1, "growth"), (highest, -1, "recovery")):
            while queue and host - queue[0][0] > 1_000_000_000:
                queue.popleft()
            if queue:
                start, baseline = queue[0]
                magnitude = max(0, direction * (phase - baseline))
                if name not in extrema or magnitude > extrema[name][0]:
                    extrema[name] = magnitude, start, host
            while queue and direction * (phase - queue[-1][1]) <= 0:
                queue.pop()
            queue.append((host, phase))
    if not extrema:
        return None
    return {
        name: {
            "ms": round(magnitude / 3_000_000, 3),
            "host_span_ns": [start, end] if magnitude else None,
        }
        for name, (magnitude, start, end) in extrema.items()
    }


def windows_without_fresh_input(rows, fresh):
    """Share of fully observed frame-length windows with no sensor-tick change."""
    first, last = rows[0][0], rows[-1][0]
    boundaries = itertools.chain((first,), (rows[i][0] for i in fresh), (last,))
    gaps = [end - start for start, end in itertools.pairwise(boundaries)]
    result = {}
    for hz in (60, 120, 240):
        # Scale nanoseconds by Hz so the frame duration is exact. A gap G
        # admits max(G - one frame, 0) starting time with no change.
        starts = (last - first) * hz - 1_000_000_000
        without_change = sum(max(0, gap * hz - 1_000_000_000) for gap in gaps)
        result[str(hz)] = round(100 * without_change / starts, 3) if starts > 0 else None
    return result


def summarize(path):
    opener = gzip.open if path.suffix == ".gz" else open
    with opener(path, "rt", newline="") as stream:
        reader = csv.DictReader(stream)
        if reader.fieldnames and "roundtrip_us" in reader.fieldnames:
            return echo_summary(reader)
        raw_counters = []
        device_times = []
        controls = []
        rows = []
        has_buttons = {"lx", "triangle"}.issubset(reader.fieldnames or ())
        for r in reader:
            rows.append((int(r["host_ns"]), int(r["sensor_ticks"])))
            if "device_time_raw" in r:
                value = int(r["device_time_raw"])
                if not 0 <= value <= 0xFFFFFFFF:
                    raise ValueError("Invalid 32-bit device timestamp")
                device_times.append(value)
            if "counter_low16" in r:
                counter = int(r["counter_low16"])
                if not 0 <= counter <= 0xFFFF:
                    raise ValueError("Invalid 16-bit controller field")
                raw_counters.append(counter)
            if has_buttons:
                controls.append((int(r["lx"]), int(r["triangle"])))
    if len(rows) < 2:
        raise ValueError(f"{path}: at least two reports required")
    intervals = sorted(b[0] - a[0] for a, b in itertools.pairwise(rows))
    span = (rows[-1][0] - rows[0][0]) / 1e9
    if intervals[0] < 0 or span <= 0:
        raise ValueError(f"{path}: invalid host timestamps")
    fresh = [i for i in range(1, len(rows)) if rows[i - 1][1] != rows[i][1]]
    changes = len(fresh)
    host_ms = []
    sensor_ms = []
    arrival_minus_sensor = []
    gaps_32ms = {"both": 0, "host_only": 0, "sensor_only": 0, "neither": 0}
    device_steps = []
    device_span_ns = 0
    # Each fresh report has two independent clocks. Differences in intervals
    # include clock error. Neither clock measures absolute delivery latency.
    for first, second in itertools.pairwise(fresh):
        host_a, tick_a = rows[first]
        host_b, tick_b = rows[second]
        interval = (host_b - host_a) / 1e6
        host_ms.append(interval)
        ticks = (tick_b - tick_a) & 0xFFFFFFFF
        if ticks >= 2**31 or interval >= 2**31 / 3000:
            continue
        sensor_ms.append(ticks / 3000)
        arrival_minus_sensor.append(interval - ticks / 3000)
        host_long = host_b - host_a >= 32_000_000
        sensor_long = ticks >= 96_000
        if host_long:
            category = "both" if sensor_long else "host_only"
        else:
            category = "sensor_only" if sensor_long else "neither"
        gaps_32ms[category] += 1
        if device_times:
            step = (device_times[second] - device_times[first]) & 0xFFFFFFFF
            if step < 2**31:
                device_steps.append(step)
                device_span_ns += host_b - host_a
    result = {
        "reports": len(rows),
        "span_s": round(span, 3),
        "report_hz": round((len(rows) - 1) / span, 2),
        "sensor_changes_hz": round(changes / span, 2),
        "repeated_sensor_ticks": len(intervals) - changes,
        "interval_ms": distribution(value / 1e6 for value in intervals),
        "fresh_interval_ms": distribution(host_ms),
        "frame_windows_without_fresh_input_pct": windows_without_fresh_input(rows, fresh),
        "paired_gaps_at_least_32ms": gaps_32ms,
        "sensor_interval_ms": distribution(sensor_ms),
        "arrival_minus_sensor_ms": distribution(arrival_minus_sensor, signed=True),
        "delivery_variation_1s": delivery_variation_1s(rows[i] for i in fresh),
        "unusable_clock_intervals": len(host_ms) - len(sensor_ms),
    }
    if device_times:
        result["device_time"] = {
            "step_ticks": distribution(device_steps),
            "unusable_pairs": len(host_ms) - len(device_steps),
            "ticks_per_host_second": (
                round(sum(device_steps) * 1e9 / device_span_ns, 1) if device_span_ns else None
            ),
        }
    if raw_counters:
        # The low word is reserved in the protocol. Count observed changes,
        # without treating unobserved values as dropped Bluetooth packets.
        groups = {
            clock: {"same": 0, "plus_one": 0, "other": 0}
            for clock in ("new_sensor", "same_sensor")
        }
        for i, (a, b) in enumerate(itertools.pairwise(raw_counters)):
            clock = "new_sensor" if rows[i][1] != rows[i + 1][1] else "same_sensor"
            delta = (b - a) & 0xFFFF
            step = "same" if delta == 0 else "plus_one" if delta == 1 else "other"
            groups[clock][step] += 1
        result["counter_low16_steps"] = groups
    if controls:
        # Compare arrival cadence during the requested two physical controls.
        # The first observed state has no witnessed sensor change. EP0 repeats
        # are excluded using the same indices as fresh_interval_ms.
        active = [bool(triangle or abs(x - 128) >= 80) for x, triangle in controls]
        intervals_by_state = {"held": [], "below_threshold": [], "transition": []}
        for (first, second), interval in zip(itertools.pairwise(fresh), host_ms):
            if active[first] != active[second]:
                group = "transition"
            else:
                group = "held" if active[first] else "below_threshold"
            intervals_by_state[group].append(interval)
        result["controls_fresh_intervals"] = {
            group: {"count": len(values), "interval_ms": distribution(values)}
            for group, values in intervals_by_state.items()
        }
        axes, buttons = zip(*controls)
        result["controls"] = {
            "lx_min": min(axes),
            "lx_max": max(axes),
            "triangle_down_reports": sum(buttons),
            "triangle_presses": sum(
                a == 0 and b == 1 for a, b in itertools.pairwise(buttons)
            ),
            "triangle_releases": sum(
                a == 1 and b == 0 for a, b in itertools.pairwise(buttons)
            ),
        }
    return result


if __name__ == "__main__":
    print(json.dumps({str(p): summarize(p) for p in map(Path, sys.argv[1:])}, indent=2))
