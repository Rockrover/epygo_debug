import csv
import math
from pathlib import Path
import runpy
import tempfile
import unittest

import rosbag


SCRIPT = runpy.run_path(str(Path(__file__).resolve().parents[1] / "scripts" / "epygo_csv_bag"))
convert = SCRIPT["convert"]


def write_csv(path, rows):
    with path.open("w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


class TestCsvBag(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.path = Path(tmp.name)
        self.stand = self.path / "stand.csv"
        self.ticks = self.path / "trot_ticks.csv"
        self.bag = self.path / "replay.bag"
        self.row = dict(stamp="1798617926.7986462", wbc_weight=.9)
        self.tick = dict(stamp="1798617926.798646130", valid=1, policy_ready=1, planned_mode=6,
                         imu_qx=0, imu_qy=0, imu_qz=0, imu_qw=1, wx=1, wy=2, wz=3,
                         ax=.1, ay=0, az=9.8, estimated_x=.2, estimated_y=-.1, estimated_height=.45)
        for i, leg in enumerate(("LF", "LH", "RF", "RH")):
            for j, axis in enumerate(("HAA", "HFE", "KFE")):
                k = 3 * i + j
                for n, field in enumerate(("q", "dq", "effort", "q_des", "dq_des", "feedforward", "kp", "kd", "scale")):
                    self.row[f"{leg}_{axis}_{field}"] = 100 * n + k
                for n, field in enumerate(("mpc_q", "mpc_dq", "wbc_dq", "wbc_tau")):
                    self.tick[f"{leg}_{axis}_{field}"] = 10 * n + k
                self.tick[f"{leg}_mpc_f{'xyz'[j]}"] = 50 + k
                self.tick[f"{leg}_wbc_f{'xyz'[j]}"] = 80 + k

    def read(self):
        with rosbag.Bag(str(self.bag)) as bag:
            return list(bag.read_messages())

    def controls(self):
        return [record for record in self.read() if record.topic == SCRIPT["CONTROL"]]

    def test_tick_alignment_and_joint_and_force_order(self):
        write_csv(self.stand, [self.row, dict(self.row, stamp="1798617926.8100000"),
                               dict(self.row, stamp="1798617926.8220000")])
        write_csv(self.ticks, [self.tick, dict(self.tick, stamp="1798617926.808", valid=0),
                               dict(self.tick, stamp="1798617926.822", policy_ready=0)])
        self.assertEqual(convert(self.ticks, self.bag), (3, 1))
        odom, joints, first, _, second, _, third = self.read()
        self.assertEqual([odom.topic, joints.topic, first.topic], ["/odom", "/joint_states", SCRIPT["CONTROL"]])
        self.assertEqual(joints.message.header.stamp, first.message.header.stamp)
        self.assertEqual(joints.message.header.frame_id, first.message.header.frame_id)
        self.assertEqual(joints.timestamp, first.timestamp)
        self.assertEqual(joints.message.name[::3], ["LF_HAA", "LH_HAA", "RF_HAA", "RH_HAA"])
        self.assertEqual(list(joints.message.position), list(range(12)))
        self.assertEqual(list(joints.message.velocity), list(range(100, 112)))
        self.assertEqual(list(joints.message.effort), list(range(200, 212)))
        self.assertEqual(odom.timestamp.to_nsec(), 1798617926798646130)
        self.assertEqual(first.timestamp, odom.timestamp)
        self.assertEqual(first.message.header.stamp, first.timestamp)
        self.assertEqual(first.message.imu.header.stamp, first.timestamp)
        self.assertEqual(first.message.wbc_weight, .9)
        self.assertTrue(first.message.policy_valid)
        self.assertEqual(first.message.planned_mode, 6)
        for field, base in (("q_des", 300), ("dq_des", 400), ("feedforward", 500),
                            ("kp", 600), ("kd", 700), ("scale", 800), ("mpc_q", 0),
                            ("mpc_dq", 10), ("wbc_dq", 20), ("wbc_tau", 30),
                            ("mpc_force", 50), ("wbc_force", 80)):
            self.assertEqual(list(getattr(first.message, field)), list(range(base, base + 12)))
        for record in (second, third):
            self.assertFalse(record.message.policy_valid)
            self.assertEqual(record.message.planned_mode, 0)
            for field in ("mpc_q", "mpc_dq", "wbc_dq", "wbc_tau", "mpc_force", "wbc_force"):
                self.assertTrue(all(map(math.isnan, getattr(record.message, field))))
        self.assertEqual(odom.message.pose.pose.position.y, -.1)
        self.assertTrue(math.isnan(odom.message.twist.twist.linear.x))
        self.assertEqual(second.message.imu.orientation_covariance[0], -1.)
        self.assertEqual(third.message.imu.linear_acceleration.z, 9.8)

    def test_no_ticks_and_no_overwrite(self):
        del self.row["wbc_weight"]
        write_csv(self.stand, [self.row])
        self.assertEqual(convert(self.path, self.bag), (1, 0))
        state = self.controls()[0].message
        self.assertEqual(state.imu.orientation_covariance[0], -1.)
        self.assertEqual(state.wbc_weight, 0.)
        self.assertFalse(state.policy_valid)
        original = self.stand.read_bytes()
        with self.assertRaises(FileExistsError):
            convert(self.stand, self.stand)
        self.assertEqual(self.stand.read_bytes(), original)

    def test_no_xy_or_invalid_tick_has_no_pose(self):
        del self.tick["estimated_x"]
        for joint in SCRIPT["JOINTS"]:
            del self.tick[f"{joint}_wbc_dq"]
        write_csv(self.stand, [self.row, dict(self.row, stamp="1798617926.81")])
        write_csv(self.ticks, [self.tick, dict(self.tick, stamp="1798617926.81", valid=0)])
        self.assertEqual(convert(self.stand, self.bag), (2, 0))
        valid, invalid = self.controls()
        self.assertTrue(valid.message.policy_valid)
        self.assertTrue(all(map(math.isnan, valid.message.wbc_dq)))
        self.assertFalse(invalid.message.policy_valid)
        self.assertEqual(valid.message.imu.angular_velocity.z, 3.)
        self.assertEqual(invalid.message.imu.angular_velocity_covariance[0], -1.)

    def test_truncated_csv_does_not_leave_partial_bag(self):
        write_csv(self.stand, [self.row])
        with self.stand.open("a") as f:
            f.write("1798617926.8100000,4\n")
        with self.assertRaises(ValueError):
            convert(self.stand, self.bag)
        self.assertFalse(self.bag.exists())


if __name__ == "__main__":
    unittest.main()
