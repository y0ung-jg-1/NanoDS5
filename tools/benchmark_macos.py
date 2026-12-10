"""Capture the same USB input and timestamp-echo workloads on Nano and DS5Dongle."""

import argparse
import hashlib
import json
import platform
import re
import subprocess
import sys
import tempfile
import time
from contextlib import ExitStack, contextmanager
from datetime import UTC, datetime
from pathlib import Path

from afh import selected
from input_stages import interval, nano_companion, stage_reader
from timing_summary import summarize

HERE = Path(__file__).resolve().parent
MAKERS = {"nano": "NanoApps", "pico": "Sony Interactive Entertainment"}
LOADS = ("idle", "silence")
PROGRAMS = {
    "input": ("capture_timing_macos.c", "IOKit"),
    "echo": ("echo_timing_macos.c", "IOKit"),
    "audio": ("test_haptics_macos.c", "CoreAudio"),
}


def build(directory):
    result = {}
    for name, (source, framework) in PROGRAMS.items():
        result[name] = directory / name
        subprocess.run(
            [
                "clang",
                "-O2",
                "-Wall",
                "-Wextra",
                HERE / source,
                "-framework",
                framework,
                "-framework",
                "CoreFoundation",
                "-o",
                result[name],
            ],
            check=True,
        )
    return result


def config_v5_body(kind, version, body):
    # The upstream release and development build use the same schema number.
    # IOHID may include padding up to the descriptor's maximum report length.
    size = 24 if (kind, version) == ("pico", "v0.8.0") else 31
    if len(body) < size or body[0] != 5 or body[10] > 3:
        return None
    return body[:size]


def settings_digest(body, size):
    # Pico's mapping and shortcut reports may be padded to the HID report length.
    return hashlib.sha256(body[:size]).hexdigest() if len(body) >= size else None


def audio_interfaces(cfg):
    streams = {"playback": set(), "capture": set()}
    for iface in cfg:
        if (iface.bInterfaceClass, iface.bInterfaceSubClass) != (1, 2):
            continue
        for ep in iface:
            # Isochronous data endpoints only, excluding explicit feedback.
            endpoint_type = ep.bmAttributes & 3
            usage = (ep.bmAttributes >> 4) & 3
            if endpoint_type == 1 and usage in (0, 2):
                direction = "capture" if ep.bEndpointAddress & 128 else "playback"
                streams[direction].add(iface.bInterfaceNumber)
    if any(len(numbers) > 1 for numbers in streams.values()):
        raise ValueError("Cannot uniquely identify USB audio streaming interfaces")
    return {direction: next(iter(numbers), None) for direction, numbers in streams.items()}


def audio_state(reader, dev):
    numbers = dev["audio_interfaces"]
    indices = [str(numbers[k] if numbers[k] is not None else -1) for k in ("playback", "capture")]
    raw = subprocess.check_output(
        [reader, dev["registry_id"], "--audio-state", *indices], text=True
    )
    playback, capture, flags = map(int, raw.split())
    return {
        "playback_alt": playback if playback >= 0 else None,
        "capture_alt": capture if capture >= 0 else None,
        "firmware_speaker": bool(flags & 2) if flags >= 0 else None,
        "firmware_mic": bool(flags & 1) if flags >= 0 else None,
    }


def device_info(kind, reader):
    import usb.util
    from poll_mode import find

    maker = MAKERS[kind]
    match = {
        "Transport": "USB",
        "VendorID": 0x054C,
        "PrimaryUsagePage": 1,
        "PrimaryUsage": 5,
    }
    lines = subprocess.check_output(
        ["hidutil", "list", "--ndjson", "--matching", json.dumps(match)], text=True
    )
    pads = [
        d
        for line in lines.splitlines()
        if (d := json.loads(line)).get("type") == "device"
        and d.get("Manufacturer") == maker
        and d["ProductID"] in (0x0CE6, 0x0DF2)
    ]
    if len(pads) != 1:
        raise ValueError(f"Expected one {maker} USB gamepad, found {len(pads)}")
    pad = pads[0]
    devices = [
        d
        for d in find(find_all=True, idVendor=0x054C, idProduct=pad["ProductID"])
        if d.manufacturer == maker
    ]
    if len(devices) != 1:
        raise ValueError("Cannot uniquely match the HID gamepad to its USB descriptors")
    dev = devices[0]
    try:
        cfg = dev.get_active_configuration()
        speed = {2: "full", 3: "high"}.get(dev.speed)
        if speed is None:
            raise ValueError(f"Unexpected USB speed {dev.speed}")
        # Nano's pad is interface 0; the Pico has USB audio before its gamepad.
        pairs = []
        for iface in cfg:
            if iface.bInterfaceClass != 3 or iface.bAlternateSetting:
                continue
            intervals = {}
            for ep in iface:
                if (
                    usb.util.endpoint_type(ep.bmAttributes)
                    == usb.util.ENDPOINT_TYPE_INTR
                    and ep.wMaxPacketSize == 64
                ):
                    direction = "in" if ep.bEndpointAddress & 128 else "out"
                    intervals[direction] = (
                        125 * 2 ** (ep.bInterval - 1)
                        if speed == "high"
                        else 1000 * ep.bInterval
                    )
            if set(intervals) == {"in", "out"}:
                pairs.append(intervals)
        if len(pairs) != 1:
            raise ValueError(
                "Could not identify the 64-byte bidirectional gamepad interface"
            )

        registry = str(pad["IORegistryEntryID"])
        fields = {}
        for line in subprocess.check_output(
            [reader, registry, "--features"], text=True
        ).splitlines():
            rid, _, payload = line.partition(" ")
            fields[int(rid, 16)] = bytes.fromhex(payload)
        version = fields.get(0xF8, b"").split(b"\0", 1)[0].decode("ascii").strip()
        config = config_v5_body(kind, version, fields.get(0xF7, b""))
        if not version or (kind == "pico" and config is None):
            raise ValueError(
                "No supported bridge firmware response on the selected gamepad"
            )
        serial_hash = fields.get(9, b"")
        firmware = fields.get(0x20, b"")
        if len(serial_hash) != 32 or len(firmware) != 63:
            raise ValueError(
                "Gamepad identity or controller firmware report unavailable"
            )
        return {
            "bridge": kind,
            "version": version,
            "product": pad["Product"],
            "pid": pad["ProductID"],
            "manufacturer": maker,
            "registry_id": registry,
            "location": pad["LocationID"],
            "usb_speed": speed,
            "interval_us": pairs[0],
            "audio_interfaces": audio_interfaces(cfg),
            "config_v5": config.hex() if config is not None else None,
            "remap_sha256": settings_digest(fields.get(0xfa, b""), 28),
            "shortcuts_sha256": settings_digest(fields.get(0xfb, b""), 63),
            "controller_hash": serial_hash.hex(),
            "controller_firmware": firmware[23:31].hex(),
        }
    finally:
        usb.util.dispose_resources(dev)


@contextmanager
def audio_meter(binary, dev, load):
    command = [binary, f"--meter-{load}", dev["manufacturer"], dev["product"]]
    with subprocess.Popen(
        command, stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True
    ) as proc:
        try:
            if proc.stdout.readline().strip() != "ready":
                raise ValueError(
                    f"Could not monitor {load} audio on the selected device"
                )

            def snapshot():
                proc.stdin.write("frames\n")
                proc.stdin.flush()
                line = proc.stdout.readline()
                if not line:
                    raise ValueError("Audio monitor stopped during capture")
                return [int(x) for x in line.split()], time.monotonic()

            yield snapshot
        finally:
            proc.stdin.close()
            proc.wait(timeout=6)
        if proc.returncode:
            raise ValueError("Audio monitor stopped unexpectedly")


def capture(binary, args, output, meter, load, timeout):
    before = meter()
    with output.open("x") as raw:
        run = subprocess.run(
            [binary, *args],
            check=False,
            stdout=raw,
            stderr=subprocess.PIPE,
            text=True,
            timeout=timeout,
        )
    after = meter()
    if run.returncode not in (0, 4):
        raise ValueError(
            f"{binary.name} failed ({run.returncode}): {run.stderr.strip()}"
        )
    phase = {"exit_code": run.returncode, "diagnostic": run.stderr.strip()}
    if load == "idle":
        phase["audio_idle_observed"] = (
            before[0][0] == after[0][0] == 0 and before[0][1] == after[0][1]
        )
    else:
        frames = after[0][0] - before[0][0]
        seconds = after[1] - before[1]
        if frames <= 0 or seconds <= 0:
            raise ValueError("No audio frames were delivered during this capture")
        phase.update(
            audio_frames=frames,
            audio_window_seconds=round(seconds, 6),
            audio_frames_per_s=round(frames / seconds, 2),
        )
    return phase


def record(args):
    if args.directory.exists():
        raise ValueError(f"Recording directory already exists: {args.directory}")
    radio = stages = None
    with ExitStack() as stack:
        if args.input_stages or args.afh is not None:
            if args.bridge != "nano":
                raise ValueError(
                    "--input-stages and --afh require NanoOS diagnostic interfaces"
                )
            dev, iface = stack.enter_context(nano_companion())
            if args.input_stages:
                stages = stage_reader(dev, iface)
            if args.afh is not None:
                radio = stack.enter_context(selected(dev, iface, int(args.afh == "on")))
        run = collect(args, stages)
    if radio is not None:
        run["afh_assessment"] = radio
    # A partial capture or failed radio restoration must not leave a final manifest.
    (args.directory / "run.json").write_text(json.dumps(run, indent=2) + "\n")
    return report(args.directory)


def echo_coverage(metrics, planned, exit_code):
    attempts = metrics["attempts"]
    remaining = planned - attempts
    # Both echo modes stop sending after the first USB submission error.
    stopped_on_error = (exit_code == 4 and metrics.get("failed_submissions") == 1
                        and bool(metrics.get("last_usb_status")))
    if attempts < 1 or remaining < 0 or (remaining and not stopped_on_error):
        raise ValueError(f"Unexplained echo count: {attempts} of {planned} attempts")
    return {"planned_echoes": planned, "unattempted_echoes": remaining}


def collect(args, stages):
    with tempfile.TemporaryDirectory() as directory:
        programs = build(Path(directory))
        dev = device_info(args.bridge, programs["input"])
        host_boot = subprocess.check_output(
            ["sysctl", "-n", "kern.bootsessionuuid"]
        ).strip()
        run = {
            "format": 1,
            "started": datetime.now(UTC).isoformat(),
            "device": dev,
            "host_boot_hash": hashlib.sha256(host_boot).hexdigest(),
            "macos": platform.mac_ver()[0],
            "seconds": args.seconds,
            "echoes": args.echoes,
            "echo_period_ms": args.echo_period_ms,
            "echo_transport": args.echo_transport,
            "phases": {},
        }
        out = args.directory
        out.mkdir(parents=True, exist_ok=False)
        for load in LOADS:
            with audio_meter(programs["audio"], dev, load) as meter:
                time.sleep(2)
                for name, count, timeout in (
                    ("input", args.seconds, args.seconds + 10),
                    ("echo", args.echoes, args.echoes * 3 + 10),
                ):
                    key = f"{load}-{name}"
                    path = out / f"{key}.csv"
                    before_audio = audio_state(programs["echo"], dev)
                    # Reading F9 can trigger an asynchronous RSSI query. Keep
                    # that diagnostic work outside the timed workload.
                    time.sleep(2)
                    start_stages = stages() if stages else None
                    flags = []
                    if name == "input":
                        flags = ["--buttons", "--report-counter", "--device-clock"]
                    elif args.echo_period_ms:
                        flags = ["--period-ms", str(args.echo_period_ms)]
                    if name == "echo" and args.echo_transport == "ep0":
                        flags.append("--ep0")
                    phase = capture(
                        programs[name],
                        [dev["registry_id"], str(count), *flags],
                        path,
                        meter,
                        load,
                        timeout,
                    )
                    if stages:
                        phase["input_stages"] = interval(start_stages, stages())
                    phase["audio_state"] = {
                        "before": before_audio,
                        "after": audio_state(programs["echo"], dev),
                    }
                    metrics = summarize(path)
                    if name == "input":
                        window = re.search(
                            r"window_ns=(\d+) leading_ns=(\d+) trailing_ns=(\d+)",
                            phase["diagnostic"],
                        )
                        if not window:
                            raise ValueError(f"No capture window recorded for {key}")
                        total, leading, trailing = map(int, window.groups())
                        phase.update(
                            window_s=total / 1e9,
                            leading_ms=leading / 1e6,
                            trailing_ms=trailing / 1e6,
                            reports_per_window_s=metrics["reports"] * 1e9 / total,
                            changes_per_window_s=(
                                metrics["reports"]
                                - 1
                                - metrics["repeated_sensor_ticks"]
                            )
                            * 1e9
                            / total,
                        )
                    if name == "input" and phase["exit_code"]:
                        raise ValueError(f"Incomplete input capture: {key}")
                    if name == "echo":
                        phase.update(echo_coverage(metrics, count, phase["exit_code"]))
                    run["phases"][key] = phase
        if device_info(args.bridge, programs["input"]) != dev:
            raise ValueError(
                "Device, firmware, peer or configuration changed during capture"
            )
        return run


def report(directory):
    run = json.loads((directory / "run.json").read_text())
    if run["format"] != 1:
        raise ValueError("Unknown recording format")
    metrics = {}
    for load in LOADS:
        for name in ("input", "echo"):
            key = f"{load}-{name}"
            metrics[key] = {**summarize(directory / f"{key}.csv"), **run["phases"][key]}
            if name == "echo":
                phase = metrics[key]
                phase.update(echo_coverage(phase, run["echoes"], phase["exit_code"]))
    return {**run, "phases": metrics}


def compare(left_path, right_path):
    left, right = report(left_path), report(right_path)
    a, b = left["device"], right["device"]
    # Normalize existing recordings too: a padded release capture made with
    # the older reader could have 31 bytes saved in its manifest.
    lhs, rhs = (
        config_v5_body(d["bridge"], d["version"], bytes.fromhex(d["config_v5"] or ""))
        for d in (a, b)
    )
    have_configs = lhs is not None and rhs is not None
    conditions = {
        "same_mac_boot": left["host_boot_hash"] == right["host_boot_hash"],
        "same_usb_port": a["location"] == b["location"],
        "same_controller": a["controller_hash"] == b["controller_hash"],
        "same_controller_firmware": a["controller_firmware"]
        == b["controller_firmware"],
        "same_usb_product_id": a["pid"] == b["pid"],
        "same_interrupt_intervals": a["interval_us"] == b["interval_us"],
        "same_v5_settings": lhs == rhs if have_configs and len(lhs) == len(rhs) else None,
        "same_v5_shared_prefix": lhs[:24] == rhs[:24] if have_configs else None,
        "same_configured_poll_mode": lhs[10] == rhs[10] if have_configs else None,
        "same_afh_assessment": (
            left["afh_assessment"]["during"] == right["afh_assessment"]["during"]
            if "afh_assessment" in left and "afh_assessment" in right
            else None
        ),
        "same_input_duration": left["seconds"] == right["seconds"],
        "same_echo_period": left.get("echo_period_ms") == right.get("echo_period_ms"),
        "same_echo_transport": left.get("echo_transport", "hid") == right.get("echo_transport", "hid"),
        "same_echo_count": left["echoes"] == right["echoes"],
    }
    for label, field in (
        ("same_usb_speed", "usb_speed"),
        ("same_button_remap", "remap_sha256"),
        ("same_shortcuts", "shortcuts_sha256"),
    ):
        lhs, rhs = a.get(field), b.get(field)
        conditions[label] = lhs == rhs if lhs and rhs else None
    rows = {}
    for key in left["phases"]:
        l, r = left["phases"][key], right["phases"][key]
        values = (
            [
                "report_hz",
                "sensor_changes_hz",
                "repeated_sensor_ticks",
                "leading_ms",
                "trailing_ms",
                "changes_per_window_s",
                "frame_windows_without_fresh_input_pct",
                "unusable_clock_intervals",
                "counter_low16_steps",
                "paired_gaps_at_least_32ms",
                "device_time",
                "controls",
                "controls_fresh_intervals",
            ]
            if key.endswith("-input")
            else [
                "planned_echoes",
                "attempts",
                "unattempted_echoes",
                "missing_echoes",
                "failed_submissions",
                "last_usb_status",
                "submitted_without_echo",
                "actual_submit_hz",
                "concurrent_fresh_hz",
                "writes_at_least_25ms",
            ]
        )
        rows[key] = {v: [l.get(v), r.get(v)] for v in values}
        if "audio_state" in l or "audio_state" in r:
            rows[key]["audio_state"] = [l.get("audio_state"), r.get("audio_state")]
        if "input_stages" in l or "input_stages" in r:
            rows[key]["input_stages"] = [l.get("input_stages"), r.get("input_stages")]
        for name in (
            "interval_ms",
            "fresh_interval_ms",
            "sensor_interval_ms",
            "arrival_minus_sensor_ms",
            "delivery_variation_1s",
            "usb_call_ms",
            "roundtrip_ms",
            "submit_interval_ms",
        ):
            if name in l or name in r:
                rows[key][name] = [l.get(name), r.get(name)]
        if key.startswith("silence"):
            rows[key]["audio_frames_per_s"] = [
                l["audio_frames_per_s"],
                r["audio_frames_per_s"],
            ]
        if key.startswith("idle"):
            rows[key]["audio_idle_observed"] = [
                l.get("audio_idle_observed"),
                r.get("audio_idle_observed"),
            ]
        rows[key]["capture_exit_code"] = [l["exit_code"], r["exit_code"]]
    result = {
        "left": a,
        "right": b,
        "conditions": conditions,
        "phases_left_right": rows,
    }
    if "afh_assessment" in left or "afh_assessment" in right:
        result["afh_assessment_left_right"] = [
            left.get("afh_assessment"),
            right.get("afh_assessment"),
        ]
    return result


def bounded(value, high):
    n = int(value)
    if not 1 <= n <= high:
        raise argparse.ArgumentTypeError(f"expected 1..{high}")
    return n


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest="command", required=True)
    rec = sub.add_parser("record")
    rec.add_argument("bridge", choices=MAKERS)
    rec.add_argument("directory", type=Path)
    rec.add_argument(
        "--input-stages",
        action="store_true",
        help="read diagnostic NanoOS radio and USB input counters around each phase",
    )
    rec.add_argument(
        "--afh",
        choices=("on", "off"),
        help="temporarily set Nano radio channel assessment and verify restoration",
    )
    rec.add_argument("--seconds", type=lambda v: bounded(v, 600), default=30)
    rec.add_argument("--echoes", type=lambda v: bounded(v, 1000), default=32)
    rec.add_argument("--echo-transport", choices=("hid", "ep0"), default="hid",
                     help="send game output through macOS HID or directly through USB SET_REPORT")
    rec.add_argument("--echo-period-ms", type=lambda v: bounded(v, 1000),
                     help="send markers at this interval while independently collecting input")
    cmp = sub.add_parser("compare")
    cmp.add_argument("left", type=Path)
    cmp.add_argument("right", type=Path)
    args = parser.parse_args()
    try:
        result = (
            record(args) if args.command == "record" else compare(args.left, args.right)
        )
        print(json.dumps(result, indent=2))
    except (OSError, ValueError, subprocess.SubprocessError) as exc:
        sys.exit(str(exc))
