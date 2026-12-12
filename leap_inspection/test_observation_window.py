import unittest

from observation_window import ObservationWindow


class ObservationWindowTests(unittest.TestCase):
    def test_only_unique_frames_strictly_after_arrival_can_confirm(self):
        window = ObservationWindow(after_stamp_ns=100)
        self.assertFalse(window.accept_stamp(99))
        self.assertFalse(window.accept_stamp(100))
        self.assertTrue(window.accept_stamp(101))
        self.assertFalse(window.record_ids((9,)))
        self.assertFalse(window.accept_stamp(101))
        self.assertTrue(window.accept_stamp(102))
        self.assertFalse(window.record_ids((9,)))
        self.assertTrue(window.accept_stamp(103))
        self.assertTrue(window.record_ids((9,)))
        self.assertEqual(window.skipped_frames, 3)

    def test_changed_ids_restart_confirmation(self):
        window = ObservationWindow(after_stamp_ns=100)
        for stamp, ids in enumerate(((7,), (7,), (), (9,), (9,)), start=101):
            self.assertTrue(window.accept_stamp(stamp))
            self.assertFalse(window.record_ids(ids))
        self.assertTrue(window.accept_stamp(106))
        self.assertTrue(window.record_ids((9,)))

    def test_empty_frames_and_no_frames_remain_distinct(self):
        window = ObservationWindow(after_stamp_ns=100)
        self.assertIsNone(window.last_ids)
        self.assertTrue(window.accept_stamp(101))
        window.record_ids(())
        self.assertEqual(window.last_ids, ())
        self.assertFalse(window.saw_marker)


if __name__ == '__main__':
    unittest.main()
