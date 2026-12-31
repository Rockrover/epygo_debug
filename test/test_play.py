#!/usr/bin/env python3
"""No master required. Exercise the real rosbag reader and observation filter."""
import os
from pathlib import Path
import runpy
import tempfile
import unittest
from unittest.mock import patch

import rosbag
import rospy
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState
from std_msgs.msg import String


play = runpy.run_path(str(Path(__file__).resolve().parents[1] / "scripts" / "epygo_play"))


class PlayerTest(unittest.TestCase):
    def test_master_is_matching_loopback_and_not_the_default(self):
        valid = play["private_master"]
        private = "http://127.0.0.1:35431/"
        with patch.dict(os.environ, ROS_MASTER_URI=private):
            self.assertTrue(valid(private))
            self.assertFalse(valid("http://127.0.0.1:35432/"))
        for uri in ("http://127.0.0.1:11311/", "http://localhost:35431/", "http://127.0.0.1:0/",
                    "http://127.0.0.1:35431/extra", "http://127.0.0.1:x/"):
            with patch.dict(os.environ, ROS_MASTER_URI=uri):
                self.assertFalse(valid(uri))

    def test_seek_returns_latest_per_topic_and_resumes_strictly_after(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = str(Path(tmp) / "test.bag")
            with rosbag.Bag(path, "w", compression="bz2") as bag:
                bag.write("/odom", Odometry(), rospy.Time(3))
                for stamp in (4, 6, 8):
                    bag.write("/joint_states", JointState(), rospy.Time(stamp))
                bag.write("/odom", Odometry(), rospy.Time(6))
                bag.write("/controllers/epygo_stand_controller/remote_command", String("blocked"), rospy.Time(10))
                bag.write("/epygo_debug/control", String("wrong type"), rospy.Time(11))
            with rosbag.Bag(path) as bag:
                line = play["Timeline"](bag)
                self.assertEqual((line.start, line.end), (4_000_000_000, 8_000_000_000))
                self.assertEqual([entry.time.secs for entry in line.seek(line.start)], [3, 4])
                at_six = line.seek(6_000_000_000)
                self.assertEqual({line.read(entry).topic for entry in at_six}, {"/odom", "/joint_states"})
                self.assertEqual([entry.time.secs for entry in line.until(line.end)], [8])
                line.seek(line.start)
                self.assertEqual([entry.time.secs for entry in line.until(line.end)], [6, 6, 8])

    def test_reject_command_only_bag(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = str(Path(tmp) / "commands.bag")
            with rosbag.Bag(path, "w") as bag:
                bag.write("/cmd_vel", JointState(), rospy.Time(1))
            with rosbag.Bag(path) as bag, self.assertRaises(ValueError):
                play["Timeline"](bag)


if __name__ == "__main__":
    unittest.main()
