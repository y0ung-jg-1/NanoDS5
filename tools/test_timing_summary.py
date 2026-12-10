"""Regression checks for sparse HID changes, wraparound and unreturned output."""

import tempfile
import unittest
from itertools import combinations
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

from benchmark_macos import audio_interfaces, audio_state, echo_coverage
from timing_summary import summarize


class TimingTests(unittest.TestCase):
    def test_audio_workload_observations(self):
        class StreamingInterface(list):
            bInterfaceClass, bInterfaceSubClass = 1, 2

            def __init__(self, number, endpoints):
                super().__init__(SimpleNamespace(bEndpointAddress=address, bmAttributes=attributes)
                                 for address, attributes in endpoints)
                self.bInterfaceNumber = number

        # Playback's explicit IN feedback endpoint is not a microphone.
        playback = StreamingInterface(1, [(4, 9), (0x85, 0x11)])
        capture = StreamingInterface(2, [(0x86, 5)])
        self.assertEqual(audio_interfaces([playback]), {"playback": 1, "capture": None})
        numbers = audio_interfaces([playback, playback, capture])
        self.assertEqual(numbers, {"playback": 1, "capture": 2})
        dev = {"registry_id": "100", "audio_interfaces": numbers}
        for answer, expected in [
            ("1 0 130", (1, 0, True, False)),
            ("0 1 129", (0, 1, False, True)),
            ("1 -1 -1", (1, None, None, None)),
        ]:
            with patch("benchmark_macos.subprocess.check_output", return_value=answer) as read:
                state = audio_state("probe", dev)
                self.assertEqual(tuple(state[k] for k in ("playback_alt", "capture_alt", "firmware_speaker", "firmware_mic")), expected)
                read.assert_called_once_with(["probe", "100", "--audio-state", "1", "2"], text=True)

    def measure(self, text):
        with tempfile.TemporaryDirectory() as work:
            path = Path(work) / "sample.csv"
            path.write_text(text)
            return summarize(path)

    def test_repeated_reports_and_wrap(self):
        result = self.measure(
            "host_ns,sensor_ticks,lx,triangle\n"
            "0,4294960000,128,0\n"
            "1000000,4294960000,128,0\n"
            "2000000,4294964296,0,1\n"
            "3000000,4294964296,0,1\n"
            "5000000,9000,128,0\n"
        )
        self.assertEqual(result["repeated_sensor_ticks"], 2)
        self.assertEqual(result["fresh_interval_ms"]["max"], 3)
        self.assertEqual(result["sensor_interval_ms"]["max"], 4)
        self.assertEqual(result["arrival_minus_sensor_ms"]["max"], -1)
        self.assertEqual(result["delivery_variation_1s"]["recovery"],
                         {"ms": 1, "host_span_ns": [2000000, 5000000]})
        self.assertEqual(result["delivery_variation_1s"]["growth"],
                         {"ms": 0, "host_span_ns": None})
        self.assertEqual(result["unusable_clock_intervals"], 0)
        self.assertEqual(
            result["controls"],
            {
                "lx_min": 0,
                "lx_max": 128,
                "triangle_presses": 1,
                "triangle_releases": 1,
                "triangle_down_reports": 2,
            },
        )

    def test_frame_windows_count_time_without_new_sensor_data(self):
        header = "host_ns,sensor_ticks\n"
        # Fresh at 25 and 75 ms. The baseline and last duplicate bound the
        # capture. At 60 Hz the two disjoint fresh windows cover 2/5 of
        # the eligible starting time. Extra polls cannot change that share.
        data = "0,10\n10000000,10\n25000000,11\n75000000,12\n100000000,12\n"
        metric = "frame_windows_without_fresh_input_pct"
        self.assertEqual(self.measure(header + data)[metric],
                         {"60": 60.0, "120": 81.818, "240": 91.304})
        short = self.measure(header + "0,8\n10000000,8\n")[metric]
        self.assertEqual(short, {"60": None, "120": 100.0, "240": 100.0})
        dense = "".join(f"{i * 2000000},{i}\n" for i in range(16))
        self.assertEqual(self.measure(header + dense)[metric], dict.fromkeys(short, 0.0))
        even = (0, 10, 20, 30, 40)
        burst = (0, 1, 2, 3, 40)
        summaries = [
            self.measure(header + "".join(f"{ms * 1000000},{i}\n" for i, ms in enumerate(times)))
            for times in (even, burst)
        ]
        self.assertEqual(summaries[0]["report_hz"], summaries[1]["report_hz"])
        self.assertEqual(summaries[0][metric]["60"], 0.0)
        self.assertEqual(summaries[1][metric]["60"], 87.143)

    def test_control_cadence_uses_fresh_reports_and_separates_edges(self):
        frames = [
            (0, 9, 128, 0),
            (1, 10, 49, 0),
            (3, 11, 207, 0),
            (5, 11, 207, 0),
            (10, 12, 48, 0),
            (14, 13, 208, 0),
            (15, 13, 208, 0),
            (20, 14, 128, 1),
            (28, 15, 128, 0),
        ]
        data = "host_ns,sensor_ticks,lx,triangle\n" + "".join(
            f"{ms * 1000000},{tick},{lx},{tri}\n" for ms, tick, lx, tri in frames
        )
        groups = self.measure(data)["controls_fresh_intervals"]
        for kind, count, median, maximum in (
            ("held", 2, 4, 6),
            ("below_threshold", 1, 2, 2),
            ("transition", 2, 7, 8),
        ):
            self.assertEqual(groups[kind]["count"], count)
            self.assertEqual(groups[kind]["interval_ms"]["p50"], median)
            self.assertEqual(groups[kind]["interval_ms"]["max"], maximum)

    def test_ambiguous_or_stalled_clock(self):
        header = "host_ns,sensor_ticks\n"
        for case in (
            "0,11000\n1000000,12000\n2000000,100\n",
            "0,1\n1000000,2\n800000000000,3\n",
        ):
            with self.subTest(case=case):
                result = self.measure(header + case)
                self.assertEqual(result["unusable_clock_intervals"], 1)
                self.assertIsNone(result["sensor_interval_ms"])
                self.assertIsNone(result["delivery_variation_1s"])
        result = self.measure(header + "0,1\n1000000,1\n2000000,1\n")
        self.assertIsNone(result["fresh_interval_ms"])
        self.assertEqual(result["sensor_changes_hz"], 0)

    def test_windowed_clock_extrema_match_all_eligible_pairs(self):
        frames = [(0, 0)]
        for i in range(1, 61):
            # Consecutive increases followed by consecutive decreases.
            host, tick = frames[-1]
            frames.append((host + 100_000_000, tick + (250_000 if i % 27 < 15 else 380_000)))
        data = "host_ns,sensor_ticks\n" + "".join(f"{h},{t}\n" for h, t in frames)
        result = self.measure(data)["delivery_variation_1s"]
        spans = {(a, b): (b - a) * 3 - (tb - ta) * 1000
                 for (a, ta), (b, tb) in combinations(frames[1:], 2)
                 if b - a <= 1_000_000_000}
        for name, expected in (("growth", max(spans.values())), ("recovery", min(spans.values()))):
            self.assertEqual(result[name]["ms"], round(abs(expected) / 3_000_000, 3))
            self.assertEqual(spans[tuple(result[name]["host_span_ns"])], expected)

    def test_controller_low_word_and_sensor_are_independent(self):
        self.assertNotIn("device_time", self.measure("host_ns,sensor_ticks\n0,0\n1,1\n"))
        data = "host_ns,sensor_ticks,counter_low16\n"
        result = self.measure(
            data + "0,11,65535\n10,12,0\n20,12,0\n30,13,3\n40,14,3\n50,14,4\n"
        )
        self.assertEqual(
            result["counter_low16_steps"],
            {
                "new_sensor": {"same": 1, "plus_one": 1, "other": 1},
                "same_sensor": {"same": 1, "plus_one": 1, "other": 0},
            },
        )
        with self.assertRaisesRegex(ValueError, "16-bit"):
            self.measure(data + "0,0,65536\n1,1,0\n")

    def test_paired_clock_gaps_and_raw_device_clock(self):
        header = "host_ns,sensor_ticks,device_time_raw\n"
        rows = [
            (0, 0, 100), (1, 1, 2**32 - 1), (16, 1, 2**32 - 1),
            (33, 96001, 0), (65, 96002, 2), (66, 192002, 5),
            (67, 192003, 4), (68, 1, 8),
        ]
        result = self.measure(header + "".join(f"{ms*1000000},{s},{d}\n" for ms,s,d in rows))
        self.assertEqual(result["paired_gaps_at_least_32ms"],
                         {"both": 1, "host_only": 1, "sensor_only": 1, "neither": 1})
        self.assertEqual(result["device_time"]["unusable_pairs"], 2)
        self.assertEqual(result["device_time"]["step_ticks"]["max"], 3)
        self.assertEqual(result["device_time"]["ticks_per_host_second"], round(6 / .065, 1))
        with self.assertRaisesRegex(ValueError, "32-bit"):
            self.measure(header + "0,0,-1\n1,1,0\n")

    def test_paced_echoes(self):
        header = "sample,usb_call_us,roundtrip_us,usb_status,submit_offset_us\n"
        rows = "1,4000,20000,0,0\n2,1000,,0,50000\n3,3000,40000,0,125000\n"
        summary = self.measure(header + rows)
        self.assertEqual(summary["actual_submit_hz"], 16)
        self.assertEqual(summary["submit_interval_ms"]["max"], 75)
        self.assertEqual(summary["submitted_without_echo"], 1)
        self.assertIsNone(self.measure(header + rows.splitlines()[0])["actual_submit_hz"])
        counts = self.measure(header.rstrip() + ",input_reports,fresh_inputs\n" +
                              "1,4000,20000,0,0,2,1\n2,900,,0,50000,3,2\n3,500,40000,0,125000,,\n")
        self.assertEqual(counts["concurrent_input_reports"], 5)
        self.assertEqual(counts["concurrent_fresh_hz"], 24)
        with self.assertRaises(ValueError):
            self.measure(header + rows.replace("125000", "40000"))

    def test_input_while_usb_write_is_pending(self):
        header = ("sample,usb_call_us,roundtrip_us,usb_status,fresh_in_call,"
                  "first_fresh_in_call_us,last_fresh_in_call_us\n")
        data = "1,24999,,0,1,10,10\n2,25000,,0,2,0,25000\n3,33000,,0,0,,\n"
        stats = self.measure(header + data)["writes_at_least_25ms"]
        self.assertEqual(stats, {"calls": 2, "with_fresh_input": 1, "fresh_inputs": 2})
        for invalid in ("2,0,25001", "1,,25000", "0,1,1", "1,5000,1000"):
            with self.subTest(invalid=invalid), self.assertRaises(ValueError):
                self.measure(header + data.replace("2,0,25000", invalid))

    def test_echo_timeout_and_usb_rejection(self):
        result = self.measure(
            "sample,usb_call_us,roundtrip_us,usb_status\n"
            "1,1000,5000,0\n2,1000,,0\n3,100,,0xe00002cd\n"
        )
        self.assertEqual(result["missing_echoes"], 2)
        self.assertEqual(result["failed_submissions"], 1)
        self.assertEqual(result["submitted_without_echo"], 1)
        self.assertEqual(result["roundtrip_ms"]["max"], 5)
        self.assertEqual(echo_coverage(result, 8, 4), {"planned_echoes": 8, "unattempted_echoes": 5})
        self.assertEqual(echo_coverage(result, 3, 4)["unattempted_echoes"], 0)
        for planned, code, status in ((2, 4, 1), (8, 0, 1), (8, 4, 0)):
            with self.subTest(planned=planned, code=code, status=status), self.assertRaises(ValueError):
                echo_coverage({**result, "last_usb_status": status}, planned, code)
