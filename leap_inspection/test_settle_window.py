import unittest

from settle_window import SettleWindow


class SettleWindowTests(unittest.TestCase):
    def test_angular_motion_delays_inspection_until_fresh_still_samples(self):
        window = SettleWindow(100, dwell_ns=20, max_gap_ns=15)
        self.assertFalse(window.observe(95, 0.0, 0.0))
        self.assertFalse(window.observe(110, 0.0, 0.0))
        self.assertFalse(window.observe(120, 0.0, 0.6))
        self.assertFalse(window.observe(130, 0.0, 0.0))
        self.assertFalse(window.observe(140, 0.0, 0.0))
        self.assertTrue(window.observe(150, 0.0, 0.0))

    def test_duplicate_and_missing_samples_do_not_count_toward_dwell(self):
        window = SettleWindow(100, dwell_ns=20, max_gap_ns=15)
        self.assertFalse(window.observe(110, 0.0, 0.0))
        self.assertFalse(window.observe(110, 0.0, 0.0))
        self.assertFalse(window.observe(200, 0.0, 0.0))
        self.assertFalse(window.observe(210, 0.0, 0.0))
        self.assertTrue(window.observe(220, 0.0, 0.0))


if __name__ == '__main__':
    unittest.main()
