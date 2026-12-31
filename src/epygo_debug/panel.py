"""The operator panel only owns observation and recording controls."""
from PyQt5.QtCore import QPoint, Qt
from PyQt5.QtGui import QColor, QIcon, QPainter, QPen, QPixmap
from PyQt5.QtWidgets import (QButtonGroup, QComboBox, QFrame, QHBoxLayout, QLabel, QPushButton,
                             QSlider, QStackedWidget, QStyle, QStyleOptionSlider, QVBoxLayout, QWidget)

STYLE = """
QWidget { font: 15px "Noto Sans CJK SC", "WenQuanYi Micro Hei", sans-serif;
          color: #1d3042; background: transparent; }
QWidget#window {background: #f0f4f8;}
QFrame#card {background: white; border: 1px solid #dae3eb; border-radius: 12px;}
QLabel#brand {font: bold 23px "DejaVu Sans"; color: #102c42;}
QLabel#sub {font-size: 16px; color: #597186;}
QLabel#title {font-size: 18px; font-weight: 600;}
QLabel#note {color: #5c7184; font-size: 14px;}
QLabel#time {font: bold 27px "DejaVu Sans Mono"; color: #13354d;}
QLabel#mono {font: 14px "DejaVu Sans Mono"; color: #31546c;}
QPushButton, QComboBox {background: white; border: 1px solid #cedbe6; border-radius: 7px;
                       padding: 8px 16px; font-weight: 500; min-height: 23px;}
QPushButton:hover, QComboBox:hover {background: #edf6fa; border-color: #8baabd;}
QPushButton:pressed {background: #ddeaf3;}
QPushButton#tab {padding: 6px 23px; background: #e1eaf1; border: none; color: #4c677f;}
QPushButton#tab:checked {background: #193c56; color: white;}
QPushButton#primary {background: #007e75; color: white; border-color: #007e75;}
QPushButton#primary:hover {background: #006b65;}
QPushButton#record {background: #fff2f1; color: #bd3139; border-color: #f2c5c7;}
QPushButton#record:hover, QPushButton#record:checked {background: #bf3942; color: white;}
QPushButton:disabled, QPushButton#primary:disabled, QPushButton#record:disabled {
        background: #f1f4f6; color: #8499a9; border-color: #e1e8ef; }
QComboBox {padding: 6px 10px;}
QComboBox QAbstractItemView {background: white; selection-background-color: #167b73;}
QSlider::groove:horizontal {height: 6px; background: #e5edf2; border-radius: 3px;}
QSlider::sub-page:horizontal {background: #008778; border-radius: 3px;}
QSlider::handle:horizontal {background: #007e75; width: 16px; margin: -5px 0; border-radius: 8px;}
QToolTip {color: #ffffff; background: #1d3042; padding: 5px;}
"""


def badge():
    pix = QPixmap(76, 76)
    pix.fill(Qt.transparent)
    p = QPainter(pix)
    p.setRenderHint(QPainter.Antialiasing)
    p.setBrush(QColor("#007e75"))
    p.setPen(Qt.NoPen)
    p.drawRoundedRect(0, 0, 76, 76, 18, 18)
    p.setPen(QPen(Qt.white, 5, Qt.SolidLine, Qt.RoundCap, Qt.RoundJoin))
    p.drawPolyline(*[QPoint(x, y) for x, y in [(12, 40), (24, 40), (32, 19), (44, 57), (52, 36), (64, 36)]])
    p.end()
    return pix


def label(text, kind="note"):
    item = QLabel(text)
    item.setObjectName(kind)
    item.setTextFormat(Qt.PlainText)
    return item


def button(text, kind=""):
    item = QPushButton(text)
    item.setObjectName(kind)
    item.setCursor(Qt.PointingHandCursor)
    return item


def row(parent, *widgets):
    line = QHBoxLayout()
    line.setSpacing(10)
    for obj in widgets:
        if obj is None:
            line.addStretch(1)
        else:
            line.addWidget(obj)
    parent.addLayout(line)


def card(parent):
    frame = QFrame()
    frame.setObjectName("card")
    parent.addWidget(frame)
    group = QVBoxLayout(frame)
    group.setContentsMargins(22, 18, 22, 18)
    group.setSpacing(12)
    return group


class TimelineSlider(QSlider):
    def __init__(self):
        super().__init__(Qt.Horizontal)
        self.setSingleStep(100)
        self.setPageStep(1000)

    def mousePressEvent(self, event):
        opt = QStyleOptionSlider()
        self.initStyleOption(opt)
        handle = self.style().subControlRect(QStyle.CC_Slider, opt, QStyle.SC_SliderHandle, self)
        if event.button() == Qt.LeftButton and not handle.contains(event.pos()):
            width = handle.width()
            self.setValue(QStyle.sliderValueFromPosition(self.minimum(), self.maximum(),
                                                        event.x() - width // 2, self.width() - width))
        super().mousePressEvent(event)


class Panel(QWidget):
    def __init__(self):
        super().__init__()
        self.setObjectName("window")
        self.setWindowTitle("EPYGO 运动调试")
        self.setStyleSheet(STYLE)
        self.resize(806, 564)
        self.setMinimumWidth(720)
        layout = QVBoxLayout(self)
        layout.setContentsMargins(24, 22, 24, 18)
        layout.setSpacing(14)
        logo = QLabel()
        pix = badge()
        self.setWindowIcon(QIcon(pix))
        logo.setPixmap(pix.scaled(38, 38, Qt.KeepAspectRatio, Qt.SmoothTransformation))
        self.live, self.replay = button("实时", "tab"), button("回放", "tab")
        tabs = QButtonGroup(self)
        for tab in (self.live, self.replay):
            tab.setCheckable(True)
            tabs.addButton(tab)
        self.live.setChecked(True)
        row(layout, logo, label("EPYGO", "brand"), label("运动调试", "sub"), None, self.live, self.replay)
        layout.addSpacing(1)
        self.pages = QStackedWidget()
        layout.addWidget(self.pages, 1)
        self.live_page(self.page())
        self.replay_page(self.page())
        self.rviz = button("三维视图   RViz")
        self.layout_choice = QComboBox()
        self.layout_choice.addItem("关节与机身", "epygo.xml")
        self.layout_choice.addItem("控制与受力", "control.xml")
        self.plot = button("打开曲线")
        self.plot.setToolTip("在 PlotJuggler 中载入所选曲线布局")
        row(card(layout), label("观察工具", "title"), None, self.rviz, self.layout_choice, self.plot)
        self.info = label("")
        self.info.setMinimumWidth(0)
        self.info.setWordWrap(True)
        self.info.setTextInteractionFlags(Qt.TextSelectableByMouse)
        layout.addWidget(self.info)

    def page(self):
        widget = QWidget()
        self.pages.addWidget(widget)
        page = QVBoxLayout(widget)
        page.setContentsMargins(0, 0, 0, 0)
        page.setSpacing(14)
        return page

    def live_page(self, page):
        source = card(page)
        self.master = QComboBox()
        self.master.setMinimumWidth(278)
        self.master.setToolTip("自动发现本机 ROS 会话，多个连接时可手动切换")
        row(source, label("实时话题", "title"), None, self.master)
        self.joints = label("等待发布")
        self.odom = label("等待发布")
        self.control = label("等待发布")
        for title, name, status in (("关节状态", "/joint_states", self.joints), ("机身里程计", "/odom", self.odom),
                                    ("控制与 IMU", "/epygo_debug/control", self.control)):
            text = label(title, "sub")
            text.setMinimumWidth(98)
            row(source, text, label(name, "mono"), None, status)
        rec = card(page)
        self.rec_status = label("待录制", "title")
        self.elapsed = label("00:00", "time")
        self.size = label("")
        self.record = button("●   开始录制", "record")
        self.record.setMinimumWidth(150)
        self.record.setCheckable(True)
        row(rec, self.rec_status, None, self.size, self.elapsed, self.record)
        self.folder = button("更换目录")
        self.path = label("")
        row(rec, self.path, None, self.folder)

    def replay_page(self, page):
        files = card(page)
        self.browse = button("打开文件…")
        self.recent = button("最近一次", "primary")
        row(files, label("实验记录", "title"), None, self.browse, self.recent)
        self.file = label("选择 ROS Bag 或历史实验的 stand.csv、trot_ticks.csv", "note")
        files.addWidget(self.file)
        playback = card(page)
        self.position, self.duration = label("00:00.0", "time"), label(" /  00:00.0", "mono")
        self.rate = QComboBox()
        for value in (.1, .25, .5, 1., 1.5, 2.):
            self.rate.addItem(f"{value:g} ×", value)
        self.rate.setCurrentIndex(3)
        row(playback, self.position, self.duration, None, label("播放速度"), self.rate)
        self.timeline = TimelineSlider()
        self.timeline.setRange(0, 0)
        self.timeline.setMinimumHeight(23)
        playback.addWidget(self.timeline)
        self.back, self.play, self.forward = button("后退 1 秒"), button("播放", "primary"), button("前进 1 秒")
        self.play.setMinimumWidth(132)
        row(playback, None, self.back, self.play, self.forward, None)
