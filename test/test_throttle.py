#!/usr/bin/env python3
"""Unit tests of the per-topic FPS throttle (recorder_base.throttle_allows) and of the recorder profiles.

Run: vitulus-dev python3 test/test_throttle.py   (no ROS master needed)
"""
import os
import random
import sys
import unittest

import yaml
import rospy

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'src'))

from vitulus_rosbag.recorder_base import throttle_allows  # noqa: E402

T = rospy.Time.from_sec


def old_allows(last, now, fps):
    """The throttle before 2026-11-08 (fps > 0 only)."""
    return last is None or (now - last).to_sec() >= 1.0 / fps


def run(stamps, fps, allows=throttle_allows):
    """Feed receive times through the throttle like BagRecorder._msg_cb; returns the written times."""
    last, out = None, []
    for s in stamps:
        now = T(s)
        if not allows(last, now, fps):
            continue
        last = now
        out.append(s)
    return out


class ThrottleTest(unittest.TestCase):
    def test_zero_or_negative_fps_writes_everything(self):
        # /tf from several publishers: messages 0.1-0.9 ms apart (they were lost with default_fps 1000)
        stamps = [100.0 + 0.0004 * k for k in range(50)] + [100.5, 100.5, 100.5001]
        for fps in (0.0, -1.0):
            self.assertEqual(run(stamps, fps), stamps)

    def test_1000_fps_still_drops_submillisecond_gaps(self):
        stamps = [100.0, 100.0002, 100.0011, 100.0012, 100.003]
        self.assertEqual(run(stamps, 1000.0), [100.0, 100.0011, 100.003])

    def test_positive_fps_unchanged(self):
        rng = random.Random(4)
        for fps in (0.1, 1.0, 5.0, 10.0, 30.0):
            t, stamps = 1000.0, []
            for _ in range(2000):
                t += rng.choice((0.0, 0.0005, rng.uniform(0.0, 0.5)))
                stamps.append(t)
            self.assertEqual(run(stamps, fps), run(stamps, fps, old_allows), 'fps %g' % fps)

    def test_5hz(self):
        stamps = [10.0 + 0.0625 * k for k in range(17)]   # 16 Hz for 1 s
        self.assertEqual(run(stamps, 5.0), [10.0, 10.25, 10.5, 10.75, 11.0])

    def test_time_going_back_does_not_block(self):
        # sim time reset (bag loop): the old code dropped every message until the clock caught up again
        self.assertTrue(throttle_allows(T(500.0), T(10.0), 5.0))
        self.assertEqual(run([500.0, 10.0, 10.1, 10.25], 5.0), [500.0, 10.0, 10.25])


class ProfilesTest(unittest.TestCase):
    def setUp(self):
        with open(os.path.join(HERE, '..', 'config', 'recorders.yaml')) as fh:
            self.recorders = {r['name']: r for r in yaml.safe_load(fh)['recorders']}

    def test_terrain_records_unthrottled(self):
        self.assertLessEqual(float(self.recorders['terrain']['default_fps']), 0.0)
        self.assertIn('/tf', self.recorders['terrain']['topics'])

    def test_other_profiles_keep_their_limit(self):
        expected = {'d435': 5.0, 'gnss': 5.0}
        for name, rec in self.recorders.items():
            if name == 'terrain':
                continue
            fps = float(rec.get('default_fps', 1.0))
            self.assertGreater(fps, 0.0, name)
            if name in expected:
                self.assertEqual(fps, expected[name], name)


if __name__ == '__main__':
    unittest.main()
