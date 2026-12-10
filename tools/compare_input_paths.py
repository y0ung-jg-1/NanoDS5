"""Compare concurrent gamepad interrupt and GET_REPORT observations from one Mac boot."""

import argparse
import csv
import gzip
import json
from pathlib import Path

from timing_summary import distribution


def first_observations(rows):
    states = {}
    previous = None
    last_time = -1
    for row in rows:
        time = int(row["host_monotonic_ns"])
        if time < 0 or time < last_time:
            raise ValueError("non-monotonic host timestamps")
        last_time = time
        state = (int(row["sensor_ticks"]), int(row["counter_low16"]))
        if not 0 <= state[0] < 2**32 or not 0 <= state[1] < 2**16:
            raise ValueError("invalid controller state identifier")
        if state != previous:
            if state in states:
                raise ValueError("ambiguous repeated state identifier")
            states[state] = time
        previous = state
    return states


def compare(interrupt, control):
    shared = [k for k in interrupt if k in control]
    if len(shared) < 3:
        raise ValueError("at least three shared states required")
    a, b = shared[0], shared[-1]
    if max(interrupt[a], control[a]) >= min(interrupt[b], control[b]):
        raise ValueError("shared states have no common host time window")
    if shared != [k for k in control if k in interrupt]:
        raise ValueError("shared states arrived out of order")
    # The first observation may just be a state held before either reader started.
    # Compare only changes witnessed by both readers.
    delta = [(control[k] - interrupt[k]) / 1e6 for k in shared[1:]]

    def interior(states):
        keys = list(states)
        return keys[keys.index(a):keys.index(b) + 1]

    irq_keys, ep0_keys = interior(interrupt), interior(control)
    ep0_adjacent = set(zip(ep0_keys, ep0_keys[1:]))
    paired = []
    for older, newer in zip(irq_keys[1:], irq_keys[2:]):
        if (older, newer) not in ep0_adjacent:
            continue
        irq_gap = (interrupt[newer] - interrupt[older]) / 1e6
        control_gap = (control[newer] - control[older]) / 1e6
        sensor_delta = (newer[0] - older[0]) & 0xFFFFFFFF
        paired.append((irq_gap, control_gap, sensor_delta))
    longest = None
    if paired:
        irq_gap, control_gap, sensor_delta = max(paired, key=lambda p: p[0])
        longest = {
            "interrupt_ms": round(irq_gap, 3), "control_ms": round(control_gap, 3),
            "sensor_ms": round(sensor_delta / 3000, 3)
            if sensor_delta < 2**31 and max(irq_gap, control_gap) < 2**31 / 3000 else None,
        }
    return {
        "matched_changes": len(delta),
        "interrupt_only_in_overlap": len(irq_keys) - len(shared),
        "control_only_in_overlap": len(ep0_keys) - len(shared),
        "control_first": sum(d < 0 for d in delta),
        "control_minus_interrupt_ms": {"min": round(min(delta), 3), **distribution(delta, signed=True)},
        "absolute_difference_ms": distribution(abs(d) for d in delta),
        "paired_intervals": len(paired),
        "longest_paired_interrupt_gap": longest,
    }


def read(path):
    opener = gzip.open if path.suffix == ".gz" else open
    with opener(path, "rt", newline="") as stream:
        return first_observations(csv.DictReader(stream))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("interrupt", type=Path)
    parser.add_argument("control", type=Path)
    args = parser.parse_args()
    print(json.dumps(compare(read(args.interrupt), read(args.control)), indent=2))
