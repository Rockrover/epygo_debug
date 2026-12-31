#!/usr/bin/env python3
"""Run the existing PTY and socket mock and observe its private ROS master from Qt."""
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import time
from unittest.mock import patch

from PyQt5.QtTest import QTest
from PyQt5.QtWidgets import QApplication
import rosbag

from epygo_debug.window import Window, ros
from ui_integration import until

MOCK = ros.ROOT.parent / "legged_control/tools/rs03_init/test/stand_integration.py"


def verify(w, folder):
    w.storage = folder
    w.folder_info()
    w.show()
    until(w, lambda: w.record.isEnabled(), "自动发现独立 ROS master 并补齐 /joint_states", 13.)
    w.record.click()
    path = w.recording
    until(w, lambda: all(rate > 30 for rate in w.rates.values()) and len(w.rates) == 3,
          "关节、里程计、控制数据齐备", 24.)
    print("接收频率", w.rates, flush=True)
    if os.environ.get("EPYGO_TEST_CAPTURE"):
        w.grab().save(str(Path(os.environ["EPYGO_TEST_CAPTURE"]) / "live.png"))
    until(w, lambda: not w.recording, "控制程序退出后录制自动结束", 36.)
    assert not Path(str(path) + ".active").exists()
    assert path.with_name("robot.urdf").stat().st_size > 1000
    with rosbag.Bag(str(path)) as bag:
        topics = bag.get_type_and_topic_info().topics
        print("帧数", {key: val.message_count for key, val in topics.items()})
        assert set(topics) == set(ros.CHANNELS)
        assert topics[ros.JOINTS].message_count > 2000
        solver_modes = set()
        for _, msg, _ in bag.read_messages(topics=[ros.CONTROL]):
            if msg.policy_valid:
                solver_modes.add(msg.planned_mode)
                assert len(msg.mpc_q) == len(msg.wbc_force) == 12
            else:
                assert msg.planned_mode == 0
        assert {6, 9, 15} <= solver_modes, solver_modes
    w.replay.click()
    w.recent.click()
    until(w, lambda: w.ready, "录制文件可回放")
    w.seek(16200)
    until(w, lambda: w.timeline.value() == 16200 and w.position.text() == "00:16.2", "从历史位置读取")
    if os.environ.get("EPYGO_TEST_CAPTURE"):
        w.grab().save(str(Path(os.environ["EPYGO_TEST_CAPTURE"]) / "replay.png"))


def main():
    app = QApplication([sys.argv[0]])
    app.setQuitOnLastWindowClosed(False)
    old = set(ros.live_uris())
    discover = ros.live_uris
    with tempfile.TemporaryDirectory() as tmp, patch.object(ros, "live_uris", lambda: set(discover()) - old):
        tester = subprocess.Popen([sys.executable, "-B", str(MOCK), "remote"])
        w = Window()
        try:
            verify(w, Path(tmp))
        finally:
            w.close()
            QTest.qWait(600)
            if tester.wait(timeout=50):
                raise RuntimeError("模拟驱动测试失败")


if __name__ == "__main__":
    main()
