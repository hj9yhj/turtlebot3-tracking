"""Route presets and live, controller-independent path setup for the Qt demo."""

import math
import subprocess
from copy import copy
from pathlib import Path

from PyQt5.QtCore import QPointF, QRectF, QSize, Qt, QTimer, QSignalBlocker
from PyQt5.QtGui import QColor, QIcon, QPainter, QPainterPath, QPen, QPixmap, QPolygonF
from PyQt5.QtWidgets import (
    QButtonGroup, QDialog, QDoubleSpinBox, QHBoxLayout, QLabel, QPushButton,
    QSlider, QVBoxLayout, QWidget,
)

ROUTES = {"line": "直线", "turn": "90° 左弯", "uturn": "U 形弯", "sine": "S 形路线"}
# Controls use centimetres for the offset, while ROS uses metres.
FIELDS = {
    "span": ("直线长度", 1, 8, .1, 4, " m"),
    "entry": ("入弯直线", .3, 3, .1, 1, " m"),
    "exit_length": ("出弯直线", .3, 3, .1, 1, " m"),
    "radius": ("弯道半径", .4, 2, .05, 1, " m"),
    "amplitude": ("振幅", .05, .5, .01, .3, " m"),
    "wavelength": ("波长", 2, 8, .1, 4, " m"),
    "offset": ("起始偏移", -50, 50, .1, 15, " cm"),
    "yaw_deg": ("起始航向", -30, 30, 1, 0, "°"),
    "speed": ("行驶速度", .05, .22, .01, .15, " m/s"),
    "frequency": ("控制频率", 10, 30, 1, 20, " Hz"),
}

def preset(route, key):
    if route == "uturn" and key == "radius":
        return .75
    if route in ("turn", "uturn") and key == "offset":
        return 0
    return FIELDS[key][4]


SIM = Path("install/course_tracking/lib/course_tracking/sim")


def describe(a):
    if a.route == "line":
        return f"直线  {a.span:g} m"
    if a.route == "sine":
        return f"S 形  跨度 {a.span:g} m  振幅 {a.amplitude:g} m  波长 {a.wavelength:g} m"
    return (f"{ROUTES[a.route]}  半径 {a.radius:g} m  "
            f"入弯 {a.entry:g} m  出弯 {a.exit_length:g} m")


def reference(a):
    param = {"line": a.span, "sine": a.wavelength}.get(a.route, a.radius)
    values = [param, a.amplitude, a.offset, math.radians(a.yaw_deg),
              a.span, a.entry, a.exit_length]
    lines = subprocess.check_output(
        [str(SIM), "preview", a.route, *map(str, values)], text=True, timeout=2
    ).splitlines()
    return float(lines[0]), [tuple(map(float, row.split())) for row in lines[1:]]


def route_icon(route):
    pix = QPixmap(76, 56)
    pix.fill(Qt.transparent)
    p = QPainter(pix)
    p.setRenderHint(QPainter.Antialiasing)
    p.scale(2, 2)
    p.setPen(QPen(QColor("#ffb35c"), 2.5, Qt.SolidLine, Qt.RoundCap))
    line = QPainterPath()
    if route == "turn":
        y, end = 23, 5
        line.moveTo(3, y)
        line.lineTo(17, y)
        line.quadTo(31, y, 31, 14)
        line.lineTo(31, end)
    elif route == "uturn":
        line.moveTo(3, 23)
        line.lineTo(23, 23)
        line.cubicTo(37, 23, 37, 5, 23, 5)
        line.lineTo(3, 5)
    else:
        cycles = int(route == "sine")
        line.moveTo(3, 14)
        for i in range(1, 65):
            line.lineTo(3 + i / 2, 14 - 7 * math.sin(math.tau * cycles * i / 64))
    p.drawPath(line)
    p.end()
    return QIcon(pix)


class Preview(QWidget):
    points = ()

    def paintEvent(self, event):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        w, h = self.width(), self.height()
        p.setPen(Qt.NoPen)
        p.setBrush(QColor("#091320"))
        p.drawRoundedRect(self.rect(), 12, 12)
        if not self.points:
            return
        xs, ys = zip((0., 0.), *self.points)
        # Keep straight routes on one scale so length edits move the endpoint.
        width = 8 if self.straight else max(xs) - min(xs)
        k = min((w - 64) / (width + .001), (h - 54) / (max(ys) - min(ys) + .001))
        ox = (w - (max(xs) + min(xs)) * k) / 2
        oy = (h + (max(ys) + min(ys)) * k) / 2
        p.setPen(QColor("#1d3348"))
        grid = .5 * k
        for i in range(math.ceil(w / grid)):
            x = round(ox % grid + i * grid)
            if 6 <= x < w-6:
                p.drawLine(x, 6, x, h - 6)
        for i in range(math.ceil(h / grid)):
            y = round(oy % grid + i * grid)
            if 6 <= y < h-6:
                p.drawLine(6, y, w - 6, y)
        pts = [QPointF(ox + x*k, oy - y*k) for x, y in self.points]
        p.setPen(QPen(QColor("#ffad4a"), 4, Qt.SolidLine, Qt.RoundCap, Qt.RoundJoin))
        p.drawPolyline(QPolygonF(pts))
        p.setBrush(QColor("#091320"))
        p.drawEllipse(pts[-1], 6, 6)
        p.translate(ox, oy)
        p.setPen(Qt.NoPen)
        p.setBrush(QColor("#44e1bc"))
        p.drawPolygon(QPolygonF([QPointF(12, 0), QPointF(-9, -9),
                                 QPointF(-5, 0), QPointF(-9, 9)]))


STYLE = """
QDialog {background:#0b1726;}
QWidget {font:15px "Noto Sans CJK SC"; color:#eaf3ff;}
QLabel#title {font-size:24px; font-weight:bold;}
QLabel#muted {font-size:13px; color:#a5bbd0;}
QLabel#reading {color:#56e2c1; font-size:14px;}
QPushButton {background:#14283d; border:1px solid #29435a;
             border-radius:8px; padding:7px 14px;}
QPushButton:hover {background:#203c55; border-color:#5b829f;}
QPushButton:focus {border-color:#70bfff;}
QPushButton#route {text-align:left; padding:8px 12px; font-size:16px;}
QPushButton#route:checked {background:#10383c; color:#63edcd; border-color:#44d9bb;}
QPushButton#go {background:#45e0bb; color:#082b2b; font-weight:bold; padding:9px 22px;}
QPushButton#go:hover {background:#81efd3;}
QPushButton#go:disabled {background:#455866;}
QDoubleSpinBox {background:#12263b; border:1px solid #2b465e; border-radius:6px;
                padding:4px 5px; selection-background-color:#226d79;}
QDoubleSpinBox:focus {border-color:#44d9bb;}
QSlider::groove:horizontal {height:5px; border-radius:2px; background:#2b435c;}
QSlider::sub-page:horizontal {background:#38b99e; border-radius:2px;}
QSlider::handle:horizontal {width:15px; margin:-5px 0; background:#58e4c4; border-radius:7px;}
"""


class RouteDialog(QDialog):
    def __init__(self, args, parent=None):
        super().__init__(parent)
        self.args = copy(args)
        self.saved = dict(getattr(args, "saved", {}))
        self.args.saved = self.saved
        self.setWindowTitle("TurtleBot3  ·  路径选择")
        self.setStyleSheet(STYLE)
        self.resize(850, 672)
        root = QVBoxLayout(self)
        root.setContentsMargins(24, 18, 24, 20)
        root.setSpacing(14)
        top = QHBoxLayout()
        root.addLayout(top)
        top.addWidget(self.label("路径与控制设置", "title"))
        top.addStretch()
        top.addWidget(self.label("TurtleBot3 Burger    /    PID  ·  MPC  ·  BC", "muted"))
        body = QHBoxLayout()
        root.addLayout(body, 1)
        body.setSpacing(24)
        rail, form = QVBoxLayout(), QVBoxLayout()
        body.addLayout(rail)
        body.addLayout(form, 1)
        rail.setSpacing(10)
        rail.addWidget(self.label("选择路线", "muted"))
        form.setSpacing(5)
        self.group = QButtonGroup(self)
        self.buttons = {}
        for route, name in ROUTES.items():
            b = QPushButton(route_icon(route), "  " + name)
            b.setObjectName("route")
            b.setIconSize(QSize(38, 28))
            b.setCheckable(True)
            b.setFixedWidth(176)
            b.setMinimumHeight(57)
            b.setAutoDefault(False)
            b.clicked.connect(lambda _, r=route: self.select(r))
            self.group.addButton(b)
            rail.addWidget(b)
            self.buttons[route] = b
        rail.addStretch()
        rail.addWidget(self.label("控制参数", "muted"))
        self.period = self.label("", "reading")
        self.distance = self.label("", "reading")
        rail.addWidget(self.period)
        rail.addWidget(self.distance)
        rail.addStretch()
        rail.addWidget(self.label("拖动滑块或输入数值", "muted"))
        rail.addWidget(self.label("预览会随参数更新", "muted"))
        reset = QPushButton("恢复默认参数")
        reset.setAutoDefault(False)
        reset.clicked.connect(self.reset)
        rail.addWidget(reset)

        self.info = self.label("", "reading")
        head = QHBoxLayout()
        head.addWidget(self.label("路径预览"))
        head.addStretch()
        head.addWidget(self.info)
        form.addLayout(head)
        self.preview = Preview()
        self.preview.setMinimumHeight(140)
        form.addWidget(self.preview, 1)
        form.addWidget(self.label("绿箭头为起点和朝向，橙圈为终点。每格 0.5 m，横向偏差超过 60 cm 时停车。", "muted"))
        self.controls = {}
        self.delay = QTimer(self)
        self.delay.setSingleShot(True)
        self.delay.timeout.connect(self.refresh)
        for key, (name, lo, hi, step, default, unit) in FIELDS.items():
            row = QWidget()
            layout = QHBoxLayout(row)
            layout.setContentsMargins(0, 0, 0, 0)
            label = self.label(name)
            label.setFixedWidth(78)
            layout.addWidget(label)
            slider = QSlider(Qt.Horizontal)
            slider.setRange(round(lo / step), round(hi / step))
            slider.setAccessibleName(name)
            layout.addWidget(slider, 1)
            field = QDoubleSpinBox()
            field.setAccessibleName(name)
            field.setDecimals(0 if step == 1 else 1 if step == .1 else 2)
            field.setRange(lo, hi)
            field.setSingleStep(step)
            field.setSuffix(unit)
            field.setFixedWidth(115)
            field.setButtonSymbols(QDoubleSpinBox.NoButtons)
            field.setAlignment(Qt.AlignCenter)
            layout.addWidget(field)
            form.addWidget(row)
            self.controls[key] = row, field, label
            slider.valueChanged.connect(lambda n, f=field, s=step: f.setValue(n*s))
            # Do not let the slider write a formatted value back while the
            # user is still typing (e.g. "2" followed by ".6").
            def sync_slider(value, bar=slider, increment=step):
                with QSignalBlocker(bar):
                    bar.setValue(round(value / increment))

            field.valueChanged.connect(sync_slider)
            initial = getattr(args, key)
            field.setValue(initial * 100 if key == "offset" else initial)
            slider.setValue(round(field.value() / step))
            field.valueChanged.connect(self.changed)
        form.addWidget(self.label("偏移、航向均为左正右负。三种算法共用同一条路径与初态。", "muted"))
        actions = QHBoxLayout()
        root.addLayout(actions)
        self.note = self.label("", "muted")
        actions.addWidget(self.note)
        actions.addStretch()
        cancel = QPushButton("返回" if parent else "退出")
        cancel.clicked.connect(self.reject)
        cancel.setAutoDefault(False)
        actions.addWidget(cancel)
        self.go = QPushButton()
        self.go.setObjectName("go")
        self.go.setDefault(True)
        self.go.clicked.connect(self.accept)
        actions.addWidget(self.go)
        self.buttons[args.route].setChecked(True)
        self.select(args.route, initial=True)
        self.go.setFocus()

    @staticmethod
    def label(text, role=""):
        label = QLabel(text)
        label.setObjectName(role)
        return label

    def reset(self):
        for key, (_, field, _) in self.controls.items():
            field.setValue(preset(self.args.route, key))
        self.changed()

    def select(self, route, initial=False):
        if not initial:
            self.saved[self.args.route] = {
                key: field.value() for key, (_, field, _) in self.controls.items()
            }
            values = self.saved.get(route, {})
            for key, (_, field, _) in self.controls.items():
                if key not in ("speed", "frequency"):
                    field.setValue(values.get(key, preset(route, key)))
        self.args.route = route
        sine = route == "sine"
        for key in ("span", "entry", "exit_length", "radius", "amplitude", "wavelength"):
            self.controls[key][0].hide()
        self.controls["span"][2].setText("水平跨度" if sine else "直线长度")
        self.controls["span"][0].setVisible(sine or route == "line")
        for key in ("radius", "entry", "exit_length"):
            self.controls[key][0].setVisible(route in ("turn", "uturn"))
        for key in ("amplitude", "wavelength"):
            self.controls[key][0].setVisible(sine)
        self.refresh()

    def changed(self):
        self.delay.start(45)

    def accept(self):
        if self.delay.isActive():
            self.refresh()
        if self.go.isEnabled():
            super().accept()

    def refresh(self):
        self.delay.stop()
        for key, (_, field, _) in self.controls.items():
            value = field.value()
            setattr(self.args, key, value / 100 if key == "offset" else value)
        running = self.parent() is not None and not self.parent().finished
        self.go.setText("停止本轮并开始" if running else "开始仿真")
        a = self.args
        self.period.setText(f"每步 {1000 / a.frequency:.1f} ms")
        self.distance.setText(f"每步行驶 {1000 * a.speed / a.frequency:.2f} mm")
        if running:
            self.note.setText("确认后按新参数重新开始本轮仿真。")
        elif a.speed != .15 or a.frequency != 20:
            self.note.setText("BC 的训练条件为 0.15 m/s、20 Hz，当前设置用于扩展测试。")
        else:
            self.note.setText("与正式实验的速度和控制频率一致。")
        self.preview.straight = self.args.route == "line"
        try:
            length, self.preview.points = reference(self.args)
        except (OSError, ValueError, subprocess.SubprocessError):
            self.preview.points = ()
            self.info.setText("无法预览，请重新构建项目")
            self.go.setEnabled(False)
        else:
            self.info.setText(f"全长 {length:.2f} m    ·    约 {max(length-.1, 0)/a.speed:.0f} 秒")
            self.go.setEnabled(True)
        self.preview.update()
