import unittest

from multirate import MultiRateSchedule


class MultiRateTests(unittest.TestCase):
    def test_batches_to_next_event(self):
        schedule = MultiRateSchedule(0.001, {"control": 0.01, "carla": 0.05})
        self.assertTrue(schedule.due("control"))
        self.assertTrue(schedule.due("carla"))
        self.assertEqual(schedule.next_batch_size(100), 10)
        schedule.advance(10)
        self.assertTrue(schedule.due("control"))
        self.assertFalse(schedule.due("carla"))
        self.assertEqual(schedule.next_batch_size(100), 10)

    def test_rejects_fractional_period(self):
        with self.assertRaisesRegex(ValueError, "integer multiple"):
            MultiRateSchedule(0.003, {"carla": 0.05})


if __name__ == "__main__":
    unittest.main()
