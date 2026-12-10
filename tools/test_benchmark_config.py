import unittest
from unittest.mock import patch

from benchmark_macos import compare, config_v5_body


class PicoConfigTest(unittest.TestCase):
    short = bytes([5] + [0] * 9 + [3] + [0] * 13)
    long = short + bytes([0, 0, 10, 10, 0, 0, 3])

    def test_release_size_and_padding(self):
        for length in (24, 31, 63):
            wire = self.short.ljust(length, b"\xa5")
            self.assertEqual(config_v5_body("pico", "v0.8.0", wire), self.short)
        self.assertEqual(config_v5_body("pico", "5ecd384", self.long), self.long)

    def test_incomplete_and_invalid_responses(self):
        self.assertIsNone(config_v5_body("pico", "v0.8.0", self.short[:-1]))
        self.assertIsNone(config_v5_body("pico", "5ecd384", self.short))
        self.assertIsNone(config_v5_body("nano", "v0.8.0", self.short))
        self.assertIsNone(config_v5_body("pico", "v0.8.0", bytes(24)))
        self.assertIsNone(config_v5_body("pico", "v0.8.0", self.short[:10] + b"\x04" + self.short[11:]))

    def compare_recordings(self, right_version, right_body):
        def recording(version, data):
            device = dict(bridge="pico", version=version, config_v5=data.hex(), location=1,
                          controller_hash="pad", controller_firmware="fw", pid=0x0ce6, interval_us={})
            return dict(device=device, host_boot_hash="host", seconds=30, echoes=32, phases={})
        # Older manifests may contain trailing HID padding.
        old = recording("v0.8.0", self.short.ljust(31, b"\x00"))
        with patch("benchmark_macos.report", side_effect=[old, recording(right_version, right_body)]):
            return compare("left", "right")["conditions"]

    def test_common_settings_across_releases(self):
        comparison = self.compare_recordings("5ecd384", self.long)
        self.assertIsNone(comparison["same_v5_settings"])
        self.assertTrue(comparison["same_v5_shared_prefix"])
        self.assertTrue(comparison["same_configured_poll_mode"])
        changed = bytearray(self.long)
        changed[10] = 0
        comparison = self.compare_recordings("5ecd384", changed)
        self.assertFalse(comparison["same_v5_shared_prefix"])
        self.assertFalse(comparison["same_configured_poll_mode"])

    def test_two_release_recordings(self):
        self.assertTrue(self.compare_recordings("v0.8.0", self.short)["same_v5_settings"])
