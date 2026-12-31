#!/usr/bin/env python3
"""Exercise actual UI controls and native rosbag with a private mock ROS graph."""
import os
import sys
import tempfile
import time
from pathlib import Path
from unittest.mock import patch

from PyQt5.QtCore import Qt
from PyQt5.QtTest import QTest
from PyQt5.QtWidgets import QApplication

from epygo_debug.window import Window, ros


def until(window, test, message, timeout=7.):
    deadline = time.monotonic() + timeout
    while not test():
        QTest.qWait(30)
        if time.monotonic() > deadline:
            raise AssertionError((message, window.info.text(), {k: v.last_line for k, v in window.jobs.items()}))
    print(message, flush=True)


def exercise(w, output):
    import rosbag
    import rospy
    from nav_msgs.msg import Odometry
    from legged_controllers.msg import EpygoStandState, EpygoControlDebug
    from sensor_msgs.msg import JointState
    rospy.init_node("debug_stream_mock", disable_signals=True)
    source = rospy.Publisher(ros.STAND, EpygoStandState, queue_size=10)
    control = rospy.Publisher(ros.CONTROL, EpygoControlDebug, queue_size=10)
    odom = rospy.Publisher(ros.ODOM, Odometry, queue_size=10)
    w.storage = output
    w.folder_info()
    w.show()
    until(w, lambda: w.record.isEnabled() and "monitor" in w.jobs, "发现状态并适配关节流")
    w.record.click()
    assert w.recording and not w.replay.isEnabled()
    path = w.recording
    # The rate monitor is also a subscriber. Wait for the recorder as well.
    until(w, lambda: odom.get_num_connections() >= 2 and control.get_num_connections() >= 2
          and source.get_num_connections() > 0, "开始录制")
    for i in range(105):
        msg = EpygoStandState()
        msg.header.stamp = rospy.Time.now()
        msg.q = [.02, .7, -1.44] * 4
        msg.q[0] = i * .0001
        source.publish(msg)
        control.publish(EpygoControlDebug(header=msg.header))
        pose = Odometry()
        pose.header.stamp = msg.header.stamp
        pose.pose.pose.position.z = .47
        pose.pose.pose.orientation.w = 1.
        odom.publish(pose)
        QTest.qWait(15)
    w.record.click()
    until(w, lambda: not w.recording, "停止录制")
    with rosbag.Bag(str(path)) as bag:
        topics = bag.get_type_and_topic_info().topics
        assert set(topics) == set(ros.CHANNELS), topics
        for topic, name in ros.CHANNELS.items():
            assert topics[topic].msg_type == name and topics[topic].message_count > 50, topics
        sample = next(bag.read_messages(topics=[ros.JOINTS])).message
        assert sample.name[3] == "LH_HAA" and sample.name[6] == "RF_HAA"
        assert abs(sample.position[2] + 1.44) < 1e-9
    source.unregister()
    w.replay.click()
    w.recent.click()
    until(w, lambda: w.play.isEnabled(), "在隔离 master 打开新录制的 bag")
    assert w.uri.rstrip("/") != os.environ["ROS_MASTER_URI"].rstrip("/")
    assert not w.playing
    QTest.mouseClick(w.timeline, Qt.LeftButton, pos=w.timeline.rect().center())
    until(w, lambda: 0.45 < w.timeline.value() / max(1, w.timeline.maximum()) < .55
          and w.position.text() != "00:00.0", "点击时间轴跳转到中点")
    w.seek(0)
    until(w, lambda: w.position.text() == "00:00.0", "跳转到开始")
    w.forward.click()
    until(w, lambda: w.timeline.value() == 1000, "前进一秒")
    w.back.click()
    until(w, lambda: w.timeline.value() == 0, "后退一秒")
    w.rate.setCurrentIndex(5)
    w.play.click()
    until(w, lambda: w.playing, "两倍速播放")
    QTest.qWait(240)
    w.play.click()
    until(w, lambda: not w.playing and 200 < w.timeline.value() < w.timeline.maximum(), "中途暂停")
    w.seek(100)
    until(w, lambda: w.timeline.value() == 100 and w.position.text() == "00:00.1", "反向定位")
    w.play.click()
    until(w, lambda: w.play.text() == "重新播放", "完整播放")
    w.play.click()
    until(w, lambda: w.playing, "末尾重新播放")
    (output / "broken.bag").write_text("invalid")
    w.open_path(output / "broken.bag")
    until(w, lambda: not w.jobs and "失败" in w.info.text(), "坏包报错且退出私有 master")
    w.open_path(path)
    until(w, lambda: w.play.isEnabled(), "坏包后继续打开正常文件")
    assert (path.parent / "metadata.yaml").is_file()
    direct = rospy.Publisher(ros.JOINTS, JointState, queue_size=1)
    w.live.click()
    until(w, lambda: w.record.isEnabled() and "monitor" in w.jobs, "返回实时，复用已有标准话题")
    assert set(w.jobs) == {"monitor"}
    w.record.click()
    empty = w.recording
    w.record.click()
    until(w, lambda: not w.recording, "无消息时快速开始并停止")
    assert w.rec_status.text() != "已保存"
    assert ros.latest_record(output) == path
    w.record.click()
    last = w.recording
    until(w, lambda: direct.get_num_connections() >= 2 and w.rec_status.text() == "正在录制", "再次开始录制")
    for _ in range(20):
        direct.publish(sample)
        QTest.qWait(10)
    w.close()
    until(w, lambda: not w.isVisible() and not w.jobs, "关闭窗口，录包正常结束")
    with rosbag.Bag(str(last)) as bag:
        assert bag.get_message_count() > 0


def main():
    with tempfile.TemporaryDirectory(prefix="epygo-debug-test-") as folder:
        os.environ.update(ROS_HOME=folder, ROS_IP="127.0.0.1", ROS_MASTER_URI="http://127.0.0.1:0/")
        os.environ.pop("ROS_HOSTNAME", None)
        from rosmaster.master import Master
        m = Master(port=0)
        m.start()
        os.environ["ROS_MASTER_URI"] = m.uri
        app = QApplication([sys.argv[0]])
        app.setQuitOnLastWindowClosed(False)
        with patch.object(ros, "live_uris", lambda: [m.uri.rstrip("/")]):
            w = Window()
            try:
                exercise(w, Path(folder))
            finally:
                w.close()
                QTest.qWait(500)
                m.stop()


if __name__ == "__main__":
    main()
