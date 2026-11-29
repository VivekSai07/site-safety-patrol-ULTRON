import unittest

from ultron.protocol.frames import Frame
from ultron.protocol.sources import open_source, paced


class PacedTest(unittest.TestCase):
    def run_paced(self, stamps, work, speed=1.0):
        now, slept, out = [100.0], [], []

        def sleep(seconds):
            slept.append(round(seconds, 3))
            now[0] += seconds

        for frame in paced(iter(Frame(None, stamp=s) for s in stamps), speed, clock=lambda: now[0], sleep=sleep):
            out.append(frame.stamp)
            now[0] += work
        return out, slept

    def test_frames_are_released_at_their_recorded_offsets(self):
        out, slept = self.run_paced([50.0, 50.5, 52.0], work=0.2)
        self.assertEqual(out, [50.0, 50.5, 52.0])
        self.assertEqual(slept, [0.3, 1.3])

    def test_a_slow_consumer_is_not_delayed_further_and_speed_scales_the_wait(self):
        self.assertEqual(self.run_paced([0.0, 0.1, 0.2], work=0.5)[1], [])
        self.assertEqual(self.run_paced([0.0, 4.0], work=0.0, speed=2.0)[1], [2.0])

    def test_unknown_pace_is_rejected_before_the_bag_is_opened(self):
        with self.assertRaisesRegex(ValueError, "pace"):
            open_source("bag:/nonexistent,pace=fast")


if __name__ == "__main__":
    unittest.main()
