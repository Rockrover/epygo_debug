#!/usr/bin/env python3
"""Test the observer with the installed EPYGO model and no ROS master."""
from pathlib import Path
import runpy
import unittest
from unittest.mock import patch

from legged_controllers.msg import EpygoControlDebug
from nav_msgs.msg import Odometry
import rospy
from visualization_msgs.msg import Marker


viz = runpy.run_path(str(Path(__file__).resolve().parents[1] / "scripts/epygo_viz"))


class VizTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        with patch.object(rospy, "get_param", return_value=""):
            cls.model = viz["Model"](viz["description"]())
        cls.q = dict(zip(viz["NAMES"], [-.2, .72, -1.44] * 2 + [.2, .72, -1.44] * 2))
        cls.frames = cls.model.frames(cls.q)

    def test_standing_model_and_private_frames(self):
        self.assertEqual(len(self.frames), 18)
        for foot in viz["TRAILS"][1:]:
            p = self.frames[foot].p
            self.assertAlmostEqual(self.model.radius - p.z(), .47916, places=5)
            self.assertEqual(p.y() > 0., foot[0] == "L")
            self.assertEqual(p.x() > 0., foot[1] == "F")
            tf = viz["transform"](rospy.Time(1), "base", foot, self.frames[foot])
            self.assertEqual(tf.header.frame_id, "epygo_debug/base")
            self.assertEqual(tf.child_frame_id, "epygo_debug/" + foot)

    def test_late_odom_and_rewind(self):
        odom = Odometry()
        odom.header.stamp = rospy.Time(12)
        odom.pose.pose.position.x = 1.2
        odom.pose.pose.position.z = .47
        odom.pose.pose.orientation.w = 1.
        for t, xy, z in ((12, 1.2, .47), (15, 1.2, .47916), (2, 0., .47916)):
            pose, source = viz["base_pose"](rospy.Time(t), odom, None, self.frames, self.model.radius)
            self.assertEqual(source == "/odom", t == 12)
            self.assertAlmostEqual(pose.p.x(), xy)
            self.assertAlmostEqual(pose.p.z(), z, places=5)

    def test_imu_fallback_and_stale_policy(self):
        control = EpygoControlDebug()
        control.header.stamp = stamp = rospy.Time(10)
        control.imu.orientation.x, control.imu.orientation.w = .1, .995
        pose, source = viz["base_pose"](stamp, None, control, self.frames, self.model.radius)
        self.assertEqual(source, "IMU + FK")
        self.assertGreater(pose.M.GetRPY()[0], .19)
        control.imu.orientation_covariance[0] = -1.
        pose, source = viz["base_pose"](stamp, None, control, self.frames, self.model.radius)
        self.assertEqual(pose.M.GetRPY()[0], 0.)
        self.assertIs(control, viz["matching_control"](stamp, control, stamp))
        self.assertIsNone(viz["matching_control"](rospy.Time(11), control, rospy.Time(11)))
        self.assertIsNone(viz["matching_control"](stamp, control, rospy.Time.from_sec(9.99)))

    def test_reference_and_wbc_are_cleared_without_policy(self):
        base = self.frames["base"]
        control = EpygoControlDebug(policy_valid=True, planned_mode=6, mpc_q=list(self.q.values()))
        control.wbc_force[5] = 50.
        control.wbc_force[8] = 100.
        ref = self.model.reference(base, control, self.q)
        self.assertEqual(len(ref.markers), 16)
        lf = next(m for m in ref.markers if m.ns == "LF_FOOT")
        self.assertAlmostEqual(lf.pose.position.z, self.frames["LF_FOOT"].p.z())
        support, force = viz["support_and_force"](self.frames, base, control)
        self.assertEqual([m.ns for m in support.markers if m.action == Marker.ADD], ["LH", "RF"])
        for arrow, height in zip(force.markers[1:3], (.1, .2)):
            self.assertAlmostEqual(arrow.points[1].z - arrow.points[0].z, height)
        control.planned_mode = 2
        self.assertEqual([m.ns for m in viz["support_and_force"](self.frames, base, control)[0].markers
                          if m.action == Marker.ADD], ["LH"])
        control.policy_valid = False
        for msg in viz["support_and_force"](self.frames, base, control):
            self.assertEqual(msg.markers[0].action, Marker.DELETEALL)
        self.assertEqual(self.model.reference(base, None, self.q).markers[0].action, Marker.DELETEALL)
        control.kp = [10.] * 12
        control.q_des = [0.] * 12
        ref = self.model.reference(base, control, self.q)
        self.assertAlmostEqual(next(m for m in ref.markers if m.ns == "LF_FOOT").pose.position.z, -.58452, places=5)

    def test_pause_and_jump_break_trails(self):
        trails = viz["Trails"]()
        for t, count in ((10., 1), (10.1, 2), (10.1, 2), (2., 1), (2.1, 2), (15., 1)):
            paths = trails.update(rospy.Time.from_sec(t), self.frames, self.frames["base"])
            self.assertEqual(len(paths.markers), 6)
            self.assertEqual(paths.markers[-1].ns, "heading")
            self.assertGreater(paths.markers[-1].points[1].x, paths.markers[-1].points[0].x)
            self.assertTrue(all(len(path) == count for path in trails.points))


if __name__ == "__main__":
    unittest.main()
