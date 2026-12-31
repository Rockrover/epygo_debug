"""Operator UI. Each ROS process gets its own explicit master and lifetime."""
import os
from pathlib import Path
import shutil
import signal
import sys
import tempfile
import time

from PyQt5.QtCore import QProcess, QProcessEnvironment, QThread, QTimer, Qt, pyqtSignal
from PyQt5.QtWidgets import QApplication, QFileDialog

from . import runtime as ros
from .panel import Panel


def fmt_time(seconds, decimal=False):
    mins, secs = divmod(int(seconds * 10), 600)
    return f"{mins:02d}:{secs//10:02d}" + (f".{secs%10}" if decimal else "")


def shortened(widget, value, width):
    widget.setToolTip(str(value))
    widget.setText(widget.fontMetrics().elidedText(str(value), Qt.ElideMiddle, width))


class Discovery(QThread):
    found = pyqtSignal(dict)

    def run(self):
        self.found.emit(ros.sessions())


class Window(Panel):
    def __init__(self):
        super().__init__()
        self.tmp = tempfile.TemporaryDirectory(prefix="epygo-debug-")
        self.jobs = {}
        self.rates = {}
        self.sessions = {}
        self.uri = None
        self.storage = ros.measurements()
        self.bag = self.urdf = None
        self.ready = self.playing = self.closing = self.stopping = False
        self.recording = None
        self.discovery = Discovery(self)
        self.discovery.found.connect(self.update_sources)
        self.scan = QTimer(self)
        self.scan.timeout.connect(self.find_sources)
        self.clock = QTimer(self)
        self.clock.timeout.connect(self.record_stats)
        self.master.currentIndexChanged.connect(self.select_master)
        self.live.clicked.connect(lambda: self.switch(False))
        self.replay.clicked.connect(lambda: self.switch(True))
        self.folder.clicked.connect(self.choose_folder)
        self.record.clicked.connect(self.toggle_record)
        self.browse.clicked.connect(self.choose_file)
        self.recent.clicked.connect(self.open_latest)
        self.play.clicked.connect(lambda: self.send("pause" if self.playing else "play"))
        self.back.clicked.connect(lambda: self.seek(self.timeline.value() - 1000))
        self.forward.clicked.connect(lambda: self.seek(self.timeline.value() + 1000))
        self.timeline.sliderMoved.connect(lambda n: self.position.setText(fmt_time(n / 1000., True)))
        self.timeline.sliderReleased.connect(lambda: self.seek(self.timeline.value()))
        self.timeline.actionTriggered.connect(self.step)
        self.rate.currentIndexChanged.connect(lambda: self.send("rate " + str(self.rate.currentData())))
        self.rviz.clicked.connect(lambda: self.toggle_view("rviz", self.open_rviz))
        self.plot.clicked.connect(lambda: self.toggle_view("plot", self.open_plot))
        self.folder_info()
        self.switch(False)
        self.scan.start(1200)

    def note(self, text, error=False):
        self.info.setStyleSheet("color: #b02936;" if error else "")
        shortened(self.info, text, self.width() - 60)

    def enable(self):
        recording = bool(self.recording)
        online = self.ready and not self.closing
        self.replay.setEnabled(not recording)
        self.master.setEnabled(not recording and self.master.count() > 1)
        self.folder.setEnabled(not recording)
        self.record.setEnabled((online or recording) and not self.stopping)
        for control in (self.timeline, self.play, self.rate, self.back, self.forward):
            control.setEnabled(self.replay.isChecked() and online)
        self.rviz.setEnabled(online)
        self.plot.setEnabled(online)
        self.layout_choice.setEnabled("plot" not in self.jobs)
        self.rviz.setText("关闭 RViz" if "viz" in self.jobs else "三维视图   RViz")
        self.plot.setText("关闭曲线" if "plot" in self.jobs else "打开曲线")

    def switch(self, replay):
        if self.recording or (self.pages.currentIndex() == int(replay) and (self.uri or self.master.count())):
            return
        self.clear_session()
        self.pages.setCurrentIndex(int(replay))
        if replay:
            self.reset_timeline()
            self.note("回放使用独立 ROS 会话，不连接控制程序。")
        else:
            self.sessions = {}
            self.update_sources({})
            self.find_sources()
        self.enable()

    def clear_session(self):
        self.ready = False
        self.rates.clear()
        for key in ("rviz", "plot", "viz", "monitor", "convert", "player", "master"):
            self.stop(key)
        self.uri = self.urdf = None

    def find_sources(self):
        if self.live.isChecked() and not self.discovery.isRunning() and not self.closing:
            self.discovery.start()

    def update_sources(self, sessions):
        if self.closing or not self.live.isChecked():
            return
        self.sessions = sessions
        if self.uri and self.uri not in sessions and self.recording:
            self.stop_record()
            return
        options = sorted(sessions) or ["等待 ROS 话题"]
        if options != [self.master.itemText(i) for i in range(self.master.count())]:
            self.master.blockSignals(True)
            self.master.clear()
            self.master.addItems(options)
            if self.uri in sessions:
                self.master.setCurrentText(self.uri)
            self.master.blockSignals(False)
        self.select_master()

    def select_master(self):
        uri = self.master.currentText()
        uri = uri if uri in self.sessions else None
        if uri != self.uri:
            self.clear_session()
            self.uri = uri
            if uri:
                self.note("已连接。可独立打开三维视图和数据曲线。")
        if not uri:
            if self.rec_status.text() == "待录制":
                self.note("等待关节数据。控制程序启动后会自动连接。")
        streams = self.sessions.get(uri, {})
        self.ready = streams.get(ros.JOINTS) == ros.CHANNELS[ros.JOINTS]
        if uri and "monitor" not in self.jobs:
            self.start("monitor", [ros.locate("epygo_debug", "epygo_joint_states")])
        self.show_rates()
        self.enable()

    def show_rates(self):
        streams = self.sessions.get(self.uri, {})
        for topic, label in ((ros.JOINTS, self.joints), (ros.ODOM, self.odom), (ros.CONTROL, self.control)):
            ok = streams.get(topic) == ros.CHANNELS[topic]
            hz = self.rates.get(topic, 0.) if ok else 0.
            status = "等待数据" if ok else "类型不符" if topic in streams else "等待发布"
            label.setText(f"●   {hz:.1f} Hz" if hz else status)
            label.setStyleSheet("color: #007e75;" if hz else "color: #617889;")

    def start(self, key, command, env=None):
        if key in self.jobs:
            return
        env = dict(os.environ) if env is None else env
        env.pop("ROS_NAMESPACE", None)
        if self.replay.isChecked() or (self.uri and self.uri.startswith("http://127.0.0.1:")):
            env.pop("ROS_HOSTNAME", None)
            env["ROS_IP"] = "127.0.0.1"
        if self.replay.isChecked():
            env["ROS_HOME"] = self.tmp.name
        env["ROS_MASTER_URI"] = self.uri or "http://127.0.0.1:0/"
        proc = QProcess(self)
        self.jobs[key] = proc
        proc.last_line = ""
        qenv = QProcessEnvironment()
        for k, v in env.items():
            qenv.insert(k, v)
        proc.setProcessEnvironment(qenv)
        proc.setProcessChannelMode(QProcess.MergedChannels)
        proc.readyReadStandardOutput.connect(lambda: self.on_output(key, proc))
        proc.finished.connect(lambda code, status: self.finished(key, proc, code))
        proc.errorOccurred.connect(lambda error: self.failed(key, proc, error))
        proc.start(command[0], command[1:])
        self.enable()

    def failed(self, key, proc, error):
        if error == QProcess.FailedToStart:
            proc.last_line = proc.errorString()
            self.finished(key, proc, -1)

    def on_output(self, key, proc):
        while proc.canReadLine():
            line = bytes(proc.readLine()).decode(errors="replace").strip()
            if not line or self.jobs.get(key) is not proc:
                continue
            proc.last_line = line
            if key == "master" and line.startswith("URI "):
                self.uri = line[4:]
                self.start("player", [ros.locate("epygo_debug", "epygo_play"), str(self.bag), "--master-uri", self.uri])
            elif key == "player" and line.startswith("STATUS "):
                _, now, duration, playing = line.split()
                self.status(float(now), float(duration), playing == "1")
            elif key == "monitor" and line.startswith("RATES "):
                self.rates = dict(zip(ros.CHANNELS, map(float, line.split()[1:])))
                self.show_rates()
            elif key == "viz" and line == "VIZ_READY":
                self.start("rviz", [ros.locate("rviz", "rviz"), "-d", str(ros.ROOT / "rviz/epygo.rviz"),
                                    "/tf:=/epygo_debug/tf", "/tf_static:=/epygo_debug/tf_static"],
                           dict(os.environ, DISABLE_ROS1_EOL_WARNINGS="1"))

    def finished(self, key, proc, code):
        if self.jobs.get(key) is not proc:
            return
        self.on_output(key, proc)
        self.jobs.pop(key)
        proc.deleteLater()
        if key == "record":
            self.finalize_record(code, proc.last_line)
        elif key == "convert" and code == 0:
            self.open_master()
        elif key in ("master", "player"):
            self.clear_session()
            self.reset_timeline()
        elif key == "rviz":
            self.stop("viz")
        elif key == "viz":
            self.stop("rviz")
        if code and key != "record":
            self.note(proc.last_line or f"{key} 退出，错误码 {code}", True)
        self.enable()

    def stop(self, key):
        proc = self.jobs.pop(key, None)
        if not proc:
            return
        if proc.state() == QProcess.Starting:
            proc.waitForStarted(500)
        if proc.state() == QProcess.Running:
            if key in ("master", "player"):
                proc.write(b"quit\n")
                proc.closeWriteChannel()
            else:
                proc.terminate()
            if not proc.waitForFinished(1000):
                proc.kill()
                proc.waitForFinished(500)
        proc.deleteLater()

    def folder_info(self):
        shortened(self.path, self.storage, self.width() - 275)
        target = next(p for p in (self.storage, *self.storage.parents) if p.exists())
        free = shutil.disk_usage(target).free / (1024 ** 3)
        self.size.setText(f"可用 {free:.1f} GB")

    def choose_folder(self):
        directory = QFileDialog.getExistingDirectory(self, "录制目录", str(self.storage))
        if directory:
            self.storage = Path(directory)
            self.folder_info()

    def toggle_record(self):
        if self.recording:
            self.stop_record()
            return
        try:
            folder = ros.create_folder(self.storage)
            exe = ros.locate("rosbag", "record")
        except OSError as exc:
            self.record.setChecked(False)
            self.note(str(exc), True)
            return
        self.recording = folder / "data.bag"
        self.rec_start = time.monotonic()
        self.rec_status.setText("正在连接…")
        self.record.setText("■   停止录制")
        self.start("record", [exe, "--quiet", "-O", str(self.recording), *ros.CHANNELS])
        self.clock.start(250)
        self.record_stats()
        self.note(f"录制目录  {folder}")
        try:
            if not ros.snapshot_model(self.uri, folder):
                self.note("未找到本轮机器人模型。回放将使用当前模型。")
        except (OSError, ros.rpc.Error):
            self.note("模型快照未保存。回放将使用当前模型。", True)

    def record_stats(self):
        self.elapsed.setText(fmt_time(time.monotonic() - self.rec_start))
        try:
            size = Path(str(self.recording) + ".active").stat().st_size
            if not self.stopping:
                self.rec_status.setText("正在录制")
            self.size.setText(f"{size / 1048576:.1f} MB")
        except OSError:
            self.size.setText("等待数据")

    def stop_record(self):
        if self.stopping:
            return
        self.stopping = True
        self.record.setText("正在保存…")
        self.rec_status.setText("结束录制")
        self.enable()
        self.interrupt_recorder(self.jobs.get("record"))

    def interrupt_recorder(self, proc):
        if not proc or self.jobs.get("record") is not proc:
            return
        # An immediate second click may precede ROS installing its SIGINT handler.
        if time.monotonic() - self.rec_start < 1. and not Path(str(self.recording) + ".active").exists():
            QTimer.singleShot(50, lambda: self.interrupt_recorder(proc))
            return
        if proc.processId():
            try:
                os.kill(proc.processId(), signal.SIGINT)
            except ProcessLookupError:
                pass

    def finalize_record(self, code, last_line):
        self.clock.stop()
        path = self.recording
        self.recording = None
        self.stopping = False
        self.record.setChecked(False)
        self.record.setText("●   开始录制")
        count = ros.message_count(path) if path.is_file() and not code else 0
        if count:
            self.rec_status.setText("已保存")
            self.size.setText(f"{path.stat().st_size / 1048576:.1f} MB")
            self.note(f"已保存 {count} 条消息  {path}")
        elif path.is_file() and not code:
            self.rec_status.setText("无数据")
            self.note(f"录制期间没有收到可读消息  {path}", True)
        else:
            self.rec_status.setText("未完成")
            self.note(f"未确认录包完成  {path.parent}  {last_line}", True)
        if self.closing:
            QTimer.singleShot(0, self.close)

    def choose_file(self):
        path, _ = QFileDialog.getOpenFileName(self, "选择数据", str(self.storage),
                                               "实验记录 (*.bag stand.csv trot_ticks.csv)")
        if path:
            self.open_path(Path(path))

    def open_latest(self):
        path = ros.latest_record(self.storage)
        if path:
            self.open_path(path)
        else:
            self.note(f"目录中没有可回放的记录  {self.storage}", True)

    def reset_timeline(self):
        self.ready = self.playing = False
        self.timeline.setRange(0, 0)
        self.position.setText("00:00.0")
        self.duration.setText(" /  00:00.0")
        self.play.setText("播放")
        self.file.setText("选择 ROS Bag 或历史实验的 stand.csv、trot_ticks.csv")
        self.enable()

    def open_path(self, path):
        self.clear_session()
        self.reset_timeline()
        shortened(self.file, path, self.width() - 110)
        self.urdf = path.with_name("robot.urdf")
        if path.suffix == ".bag":
            self.bag = path
            self.open_master()
        else:
            self.note("正在转换历史日志，不修改原始记录…")
            self.bag = Path(self.tmp.name) / f"history-{time.monotonic_ns()}.bag"
            self.start("convert", [ros.locate("epygo_debug", "epygo_csv_bag"), str(path), str(self.bag)])

    def open_master(self):
        self.note("正在打开独立回放会话…")
        self.start("master", [ros.locate("epygo_debug", "epygo_debug"), "--private-master"])

    def status(self, position, duration, playing):
        if not self.ready:
            self.ready = True
            self.send("rate " + str(self.rate.currentData()))
            self.note("回放已就绪。可打开三维视图和数据曲线，拖动进度条定位。")
            self.enable()
        self.playing = playing
        self.play.setText("暂停" if playing else "重新播放" if position >= duration else "播放")
        self.duration.setText(" /  " + fmt_time(duration, True))
        if not self.timeline.isSliderDown():
            self.timeline.setRange(0, round(1000 * duration))
            self.timeline.setValue(round(1000 * position))
            self.position.setText(fmt_time(position, True))

    def send(self, command):
        if "player" in self.jobs:
            self.jobs["player"].write((command + "\n").encode())

    def seek(self, value):
        self.timeline.setValue(value)
        self.send(f"seek {self.timeline.value()/1000.}")

    def step(self, action):
        if action != self.timeline.SliderMove:
            self.seek(self.timeline.sliderPosition())

    def toggle_view(self, key, start):
        if key in self.jobs or (key == "rviz" and "viz" in self.jobs):
            self.stop(key)
            if key == "rviz":
                self.stop("viz")
            self.enable()
            self.note("已关闭观察窗口。")
        else:
            try:
                start()
            except OSError as exc:
                self.note(str(exc), True)

    def open_rviz(self):
        cmd = [ros.locate("epygo_debug", "epygo_viz")]
        if self.urdf and self.urdf.is_file():
            cmd.append("_urdf_file:=" + str(self.urdf))
        self.start("viz", cmd)

    def open_plot(self):
        env = dict(os.environ)
        self.start("plot", ros.plot_command(env, self.layout_choice.currentData()), env)
        self.note("PlotJuggler 中选择 Yes 启动数据流，再按 OK 确认话题。")

    def closeEvent(self, event):
        self.scan.stop()
        self.closing = True
        if self.recording:
            event.ignore()
            self.stop_record()
            return
        self.clear_session()
        self.discovery.wait()
        self.tmp.cleanup()
        event.accept()


def main():
    app = QApplication([sys.argv[0]])
    app.setStyle("Fusion")
    window = Window()
    window.show()
    timer = QTimer()
    timer.timeout.connect(lambda: None)
    timer.start(200)
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: window.close())
    sys.exit(app.exec_())
