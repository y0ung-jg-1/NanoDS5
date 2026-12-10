"""Count accepted radio inputs and USB gamepad transfers over one device-clock window."""

from contextlib import contextmanager
from struct import Struct

WIRE = Struct("<4s22I")
MODE_WIRE = Struct("<4sBxH7I")
MODES = ("active", "hold", "sniff", "park", "unknown")
MODE_END = WIRE.size + MODE_WIRE.size
OUTPUT_WIRE = Struct("<4s22I4HI")
OUTPUT_END = MODE_END + OUTPUT_WIRE.size
STAGES_WIRE = Struct("<4s22I")
STAGES_END = OUTPUT_END + STAGES_WIRE.size
CADENCE_WIRE = Struct("<4s22I")
CADENCE_END = STAGES_END + CADENCE_WIRE.size
RX_WIRE = Struct("<4s22I")
SNAPSHOT_SIZE = CADENCE_END + RX_WIRE.size
OUTPUT_COUNTERS = ("host_queued", "internal_queued", "handed_to_acl", "acl_packets_issued",
                   "completion_events", "credits_returned")
PRESSURE_TIMES = ("game_queue_nonempty", "fewer_than_two_slots_free",
                  "game_queue_without_credit", "acl_queue_without_credit", "uart_acl_pending")
GAUGES = ("game_queue_depth", "acl_queue_depth", "acl_in_flight", "acl_credit_limit", "uart_acl_remaining")
LIMITS_US = tuple(125 << i for i in range(10))
COUNTERS = (
    "acl_packets",
    "h4_framing_errors",
    "accepted_radio_inputs",
    "usb_submissions",
    "usb_completions",
    "distinct_input_revisions_delivered",
    "usb_failures",
)


def decode(data):
    if len(data) not in (WIRE.size, MODE_END, OUTPUT_END, STAGES_END, CADENCE_END, SNAPSHOT_SIZE):
        raise ValueError("Incomplete NanoOS input counters")
    mode = None
    if len(data) >= MODE_END:
        tag, index, slots, events, rejected, *times = MODE_WIRE.unpack_from(
            data, WIRE.size
        )
        if tag != b"LNK1" or index >= len(MODES):
            raise ValueError("Invalid NanoOS link mode snapshot")
        mode = (index, slots, events, rejected, times)
    output = None
    if len(data) >= OUTPUT_END:
        tag, *values = OUTPUT_WIRE.unpack_from(data, MODE_END)
        if tag != b"OUT1":
            raise ValueError("Invalid NanoOS output counter format")
        output = (dict(zip(OUTPUT_COUNTERS, values[:6], strict=True)),
                  dict(zip(PRESSURE_TIMES, values[6:11], strict=True)),
                  values[11:22], dict(zip(GAUGES, values[22:], strict=True)))
    stages = None
    if len(data) >= STAGES_END:
        tag, *bins = STAGES_WIRE.unpack_from(data, OUTPUT_END)
        if tag != b"SGT1":
            raise ValueError("Invalid input stage histograms")
        stages = (bins[:11], bins[11:])
    cadence = None
    if len(data) >= CADENCE_END:
        tag, *bins = CADENCE_WIRE.unpack_from(data, STAGES_END)
        if tag != b"CAD1":
            raise ValueError("Invalid enhanced input cadence histograms")
        cadence = (bins[:11], bins[11:])
    ingress = None
    if len(data) == SNAPSHOT_SIZE:
        tag, *bins = RX_WIRE.unpack_from(data, CADENCE_END)
        if tag != b"HRX1":
            raise ValueError("Invalid input UART timing histograms")
        ingress = (bins[:11], bins[11:])
    magic, epoch, attachment, baud, ms, *counts = WIRE.unpack_from(data)
    if magic != b"INP2":
        raise ValueError("Unknown NanoOS input counter format")
    return (
        (epoch, attachment, baud),
        ms,
        dict(zip(COUNTERS, counts[: len(COUNTERS)], strict=True)),
        counts[len(COUNTERS) :],
        mode,
        output,
        stages,
        cadence,
        ingress,
    )


def interval(before, after):
    if before[0] != after[0]:
        raise ValueError(
            "Bluetooth session, UART baud or USB attachment changed during capture"
        )
    milliseconds = (after[1] - before[1]) & 0xFFFFFFFF
    if not milliseconds:
        raise ValueError("Empty on-device measurement window")
    counts = {k: (after[2][k] - before[2][k]) & 0xFFFFFFFF for k in COUNTERS}
    bins = [(b - a) & 0xFFFFFFFF for a, b in zip(before[3], after[3], strict=True)]
    if sum(bins) != counts["distinct_input_revisions_delivered"]:
        raise ValueError("USB completion histogram and revision counts disagree")
    result = {
        "parsed_to_usb_complete": {
            "upper_bounds_us": [*LIMITS_US, None],
            "counts": bins,
        },
        "device_ms": milliseconds,
        "uart_divisor_baud": after[0][2] or None,
        "counts": counts,
        "rates_hz": {k: v * 1000 / milliseconds for k, v in counts.items()},
    }

    first, last = before[6], after[6]
    if (first is None) != (last is None):
        raise ValueError("Input stage histogram availability changed during capture")
    if first is not None:
        for name, old, new in zip(("parsed_to_usb_submit", "usb_submit_to_complete"), first, last, strict=True):
            stage_bins = [(b - a) & 0xFFFFFFFF for a, b in zip(old, new, strict=True)]
            if sum(stage_bins) != counts["distinct_input_revisions_delivered"]:
                raise ValueError("Input stage histogram and delivered revision counts disagree")
            result[name] = {"upper_bounds_us": [*LIMITS_US, None], "counts": stage_bins}
    first, last = before[7], after[7]
    if (first is None) != (last is None):
        raise ValueError("Input cadence availability changed during capture")
    if first is not None:
        parsed, sensor = ([(b - a) & 0xFFFFFFFF for a, b in zip(old, new, strict=True)]
                          for old, new in zip(first, last, strict=True))
        if sum(parsed) != sum(sensor) or sum(parsed) > counts["accepted_radio_inputs"]:
            raise ValueError("Enhanced input cadence counts disagree")
        result["enhanced_input_intervals"] = {
            "upper_bounds_us": [*LIMITS_US, None],
            "nano_parse_counts": parsed,
            "controller_sensor_counts": sensor,
        }
    first, last = before[8], after[8]
    if (first is None) != (last is None):
        raise ValueError("UART timing availability changed during capture")
    if first is not None:
        assembly, gap = ([(b - a) & 0xFFFFFFFF for a, b in zip(old, new, strict=True)]
                         for old, new in zip(first, last, strict=True))
        if sum(gap) != sum(parsed) or not sum(gap) <= sum(assembly) <= counts["accepted_radio_inputs"]:
            raise ValueError("Enhanced input UART timing counts disagree")
        result["enhanced_uart_intervals"] = {
            "upper_bounds_us": [*LIMITS_US, None],
            "first_h4_byte_to_parse_counts": assembly,
            "previous_parse_to_first_h4_byte_counts": gap,
        }
    first, last = before[4], after[4]
    if (first is None) != (last is None):
        raise ValueError("Link diagnostics availability changed during capture")
    if first is not None:
        elapsed = [(b - a) & 0xFFFFFFFF for a, b in zip(first[4], last[4], strict=True)]
        if sum(elapsed) != milliseconds:
            raise ValueError(
                "Bluetooth mode residence times disagree with device clock"
            )

        def state(sample):
            mode, slots = sample[:2]
            return {
                "mode": MODES[mode],
                "sniff_interval_ms": slots * 0.625 if mode == 2 else None,
            }

        result["bluetooth_link_mode"] = {
            "at_start": state(first),
            "at_end": state(last),
            "successful_mode_events": (last[2] - first[2]) & 0xFFFFFFFF,
            "rejected_events_for_link": (last[3] - first[3]) & 0xFFFFFFFF,
            "residence_ms": dict(zip(MODES, elapsed, strict=True)),
        }
    first, last = before[5], after[5]
    if (first is None) != (last is None):
        raise ValueError("Output diagnostics availability changed during capture")
    if first is not None:
        counts = {k: (last[0][k] - first[0][k]) & 0xFFFFFFFF for k in OUTPUT_COUNTERS}
        times = {k: (last[1][k] - first[1][k]) & 0xFFFFFFFF for k in PRESSURE_TIMES}
        bins = [(b - a) & 0xFFFFFFFF for a, b in zip(first[2], last[2], strict=True)]
        start, end = first[3], last[3]
        queued = counts["host_queued"] + counts["internal_queued"] - counts["handed_to_acl"]
        in_flight = counts["acl_packets_issued"] - counts["credits_returned"]
        if (end["game_queue_depth"] - start["game_queue_depth"] != queued
                or end["acl_in_flight"] - start["acl_in_flight"] != in_flight
                or sum(bins) != counts["handed_to_acl"]):
            raise ValueError("Output queue or ACL accounting changed unexpectedly")
        if (max(times.values()) > milliseconds or times["fewer_than_two_slots_free"] > times["game_queue_nonempty"]
                or times["game_queue_without_credit"] > times["game_queue_nonempty"]):
            raise ValueError("Invalid output queue residence times")
        result["output_pressure"] = {
            "counts": counts, "residence_ms": times, "at_start": start, "at_end": end,
            "queued_to_acl_handoff": {"upper_bounds_us": [*LIMITS_US, None], "counts": bins},
        }
    return result


@contextmanager
def nano_companion():
    import usb.util
    from poll_mode import bridges, interfaces

    devices = list(bridges())
    try:
        if len(devices) != 1:
            raise ValueError("Expected exactly one NanoOS USB gamepad")
        dev = devices[0]
        iface, _ = interfaces(dev)

        yield dev, iface
    finally:
        for dev in devices:
            usb.util.dispose_resources(dev)


def stage_reader(dev, iface):
    import usb.core
    from poll_mode import READ

    def read():
        try:
            data = dev.ctrl_transfer(READ, 0x53, 1, iface, SNAPSHOT_SIZE, timeout=800)
        except usb.core.USBError as exc:
            if exc.backend_error_code == -9:  # LIBUSB_ERROR_PIPE (STALL)
                raise ValueError(
                    "This firmware does not expose NanoOS input counters"
                ) from exc
            raise ValueError(f"Cannot read NanoOS input counters: {exc}") from exc
        return decode(data)

    read()  # Check support before starting any workload or creating output.
    return read
