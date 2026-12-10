import unittest

from compare_input_paths import compare, first_observations


class InputPathsTests(unittest.TestCase):
    def test_matches_only_witnessed_changes_and_adjacent_gaps(self):
        keys = [(2**32 - 3000, 65534), (0, 65535), (3000, 0), (6000, 1), (9000, 2)]
        irq = dict(zip(keys, (0, 2000000, 3000000, 4000000, 9000000)))
        ep0 = dict(zip([keys[i] for i in [0, 1, 3, 4]], (1000000, 3000000, 8000000, 9000000)))
        result = compare(irq, ep0)
        self.assertEqual(result["matched_changes"], 3)
        self.assertEqual(result["interrupt_only_in_overlap"], 1)
        self.assertEqual(result["paired_intervals"], 1)
        self.assertEqual(result["longest_paired_interrupt_gap"],
                         {"interrupt_ms": 5, "control_ms": 1, "sensor_ms": 1})
        self.assertEqual(result["control_minus_interrupt_ms"]["max"], 4)

    def test_repeated_snapshot_uses_first_time(self):
        rows = [dict(host_monotonic_ns=t, sensor_ticks=k, counter_low16=k)
                for t, k in [(1, 5), (2, 5), (3, 6)]]
        self.assertEqual(first_observations(rows), {(5, 5): 1, (6, 6): 3})
        with self.assertRaises(ValueError):
            first_observations(rows + [dict(rows[0], host_monotonic_ns=4)])

    def test_sensor_wrap_and_capture_from_separate_window(self):
        keys = [(2**32 - 6000, 65534), (2**32 - 3000, 65535), (0, 0)]
        irq = dict(zip(keys, (1000000, 2000000, 3000000)))
        ep0 = {key: stamp - 100 for key, stamp in irq.items()}
        result = compare(irq, ep0)
        self.assertEqual(result["longest_paired_interrupt_gap"]["sensor_ms"], 1)
        self.assertEqual(result["control_first"], 2)
        with self.assertRaises(ValueError):
            compare(irq, {key: stamp + 5000000 for key, stamp in irq.items()})
