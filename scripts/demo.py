"""One window, three isolated Gazebo runs. Only complete live CSV rows are drawn."""

import argparse
import csv
import datetime
import math
import os
import signal
import socket
import statistics
import subprocess
import sys
import time
from dataclasses import dataclass
from pathlib import Path

from PyQt5.QtCore import QPointF, QRectF, Qt, QTimer
from PyQt5.QtGui import QColor, QFont, QPainter, QPen, QPolygonF
from PyQt5.QtWidgets import QApplication, QPushButton, QWidget

from demo_routes import FIELDS, ROUTES, RouteDialog, describe, preset

MODES = [
    ("pid", "前瞻点反馈", "#73abff"),
    ("mpc", "模型预测控制", "#bc9bff"),
    ("bc", "行为克隆＋闭环微调", "#44e1bc"),
]
FG, MUTED, REF = "#eef4fa", "#a2b7cc", "#ffad4a"
BG, PANEL, GRID = "#091320", "#112235", "#273c50"
ERRORS = {
    "stale_odom": "反馈过期",
    "odom_watchdog": "里程计超时",
    "invalid_model": "模型无效",
    "off_track": "偏离路径",
    "timeout": "任务超时",
    "solver_error": "求解错误",
    "solver_status": "求解失败",
    "multiple_publishers": "多重指令源",
    "launch_error": "启动失败",
    "interrupted": "已中止",
    "invalid_log": "日志异常",
}


@dataclass
class Sample:
    t: float
    x: float
    y: float
    yaw: float
    ey: float
    w: float
    us: float
    s: float
    length: float
    reason: str

    @classmethod
    def from_row(cls, row):
        values = [
            float(row[k])
            for k in ("t", "x", "y", "yaw", "ey", "w", "us", "s", "length")
        ]
        if not all(map(math.isfinite, values)) or values[-1] <= 0:
            raise ValueError("invalid sample")
        if row["reason"] == "goal" and (
            float(row["v"]) != 0
            or float(row["w"]) != 0
            or float(row["goal_dist"]) > 0.1
            or values[-1] - values[-2] > 0.1
        ):
            raise ValueError("invalid goal")
        return cls(*values, row["reason"])


def statistics_for(rows):
    if not rows:
        return {}
    us = sorted(r.us for r in rows if r.reason == "running")
    stats = {
        "seconds": rows[-1].t,
        "rmse_mm": 1000 * math.sqrt(statistics.fmean(r.ey**2 for r in rows)),
        "peak_mm": 1000 * max(abs(r.ey) for r in rows),
        "steps": len(us),
    }
    if us:
        pos = (len(us) - 1) * 0.95
        lo = int(pos)
        stats.update(
            mean_us=statistics.fmean(us),
            p95_us=us[lo] + (pos - lo) * (us[math.ceil(pos)] - us[lo]),
        )
    return stats


class Trial:
    def __init__(self, mode, directory, args, domain):
        self.mode, self.name, self.color = mode
        self.domain = domain
        self.speed = args.speed
        self.csv = directory / (self.mode + ".csv")
        self.reference = []
        self.rows = []
        self.reason = ""
        self.handle = None
        self.process = None
        self.stop_time = None
        self.started = time.monotonic()
        with self.csv.with_suffix(".log").open("w") as log:
            cmd = [
                "ros2",
                "launch",
                "course_tracking",
                "tracking.launch.py",
                "live:=true",
                "controller:=" + self.mode,
                "route:=" + args.route,
                f"speed:={args.speed}",
                f"frequency:={args.frequency}",
                f"entry:={args.entry}",
                f"exit_length:={args.exit_length}",
                f"span:={args.span}",
                f"amplitude:={args.amplitude}",
                f"wavelength:={args.wavelength}",
                f"radius:={args.radius}",
                f"yaw_deg:={args.yaw_deg}",
                f"offset:={args.offset}",
                "case_id:=demo_" + self.mode,
                "output:=" + str(self.csv),
            ]
            env = dict(
                os.environ,
                ROS_DOMAIN_ID=str(domain),
                ROS_LOCALHOST_ONLY="1",
                GAZEBO_MASTER_URI=f"http://127.0.0.1:{14000 + domain}",
            )
            env.pop("DISPLAY", None)
            self.process = subprocess.Popen(
                cmd,
                env=env,
                start_new_session=True,
                stdout=log,
                stderr=subprocess.STDOUT,
            )

    def alive(self):
        self.process.poll()  # Reap the launcher even when a child outlives it.
        try:
            os.killpg(self.process.pid, 0)
            return True
        except ProcessLookupError:
            return False

    def stop(self):
        # Let ros2 launch send SIGINT once to each child. If a Gazebo plugin
        # hangs on shutdown, clean up only this run's dedicated process group.
        if self.stop_time is None:
            self.stop_time = time.monotonic()
            if self.process.poll() is None:
                self.process.send_signal(signal.SIGINT)
                return
        age = time.monotonic() - self.stop_time
        if age >= 5:
            try:
                os.killpg(
                    self.process.pid, signal.SIGKILL if age >= 8 else signal.SIGTERM
                )
            except ProcessLookupError:
                pass

    def read(self):
        if not self.handle and self.csv.exists():
            self.handle = self.csv.open()
            self.fields = None
        if self.handle:
            while True:
                pos = self.handle.tell()
                line = self.handle.readline()
                if not line.endswith("\n"):
                    self.handle.seek(pos)
                    break
                items = next(csv.reader([line]))
                if self.fields is None:
                    self.fields = items
                    continue
                sample = Sample.from_row(dict(zip(self.fields, items, strict=True)))
                self.rows.append(sample)
                if sample.reason != "running":
                    self.reason = sample.reason
                    break
        if self.rows and not self.reference:
            with Path(str(self.csv) + ".path").open() as f:
                self.reference = [(float(x), float(y)) for x, y in csv.reader(f)]
            if len(self.reference) < 2:
                raise ValueError("missing path")

    def poll(self):
        if not self.reason:
            exited = self.process.poll() is not None
            try:
                self.read()
            except (OSError, ValueError, KeyError, csv.Error) as exc:
                print(self.mode, exc, flush=True)
                self.reason = "invalid_log"
            if not self.reason and exited:
                self.reason = "launch_error"
            limit = max(85, 35 + 2.25 * self.rows[-1].length / self.speed) if self.rows else 85
            if not self.reason and time.monotonic() - self.started > limit:
                self.reason = "timeout"
            if self.reason:
                if self.handle:
                    self.handle.close()
                if self.reason != "goal":
                    self.stop()
                print(
                    f"{self.mode.upper()}  {self.reason}  {len(self.rows)} 行",
                    flush=True,
                )
        if self.stop_time and self.alive() and time.monotonic() - self.stop_time > 5:
            self.stop()

    def visible(self, t):
        end = len(self.rows)
        while end and self.rows[end - 1].t > t + 1e-6:
            end -= 1
        return self.rows[:end]


def domains():
    # Reserve a triplet not already serving Gazebo on this host.
    for base in range(97, 64, -3):
        for d in range(base, base + 3):
            with socket.socket() as sock:
                try:
                    sock.bind(("127.0.0.1", 14000 + d))
                except OSError:
                    break
        else:
            return range(base, base + 3)
    raise RuntimeError("没有可用的 Gazebo 端口")


class Demo(QWidget):
    def __init__(self, args):
        super().__init__()
        self.args = args
        self.setWindowTitle("TurtleBot3 轨迹跟踪  ·  PID / MPC / BC")
        self.setMinimumSize(800, 480)
        self.resize(1440, 860)
        self.pending = None
        self.dialog = None
        self.viewer = None
        self.view_trial = None
        self.viewer_error = ""
        self.setMouseTracking(True)
        self.choose = QPushButton("路径设置   P", self)
        self.choose.clicked.connect(self.select_route)
        self.choose.setFocusPolicy(Qt.NoFocus)
        self.trials = []
        self.timer = QTimer(self)
        self.timer.timeout.connect(self.tick)
        self.timer.start(40)
        self.start()

    def resizeEvent(self, event):
        scale = min(self.width() / 1440, self.height() / 860)
        x = (self.width() - 1440 * scale) / 2 + 480 * scale
        y = (self.height() - 860 * scale) / 2 + 24 * scale
        self.choose.setGeometry(round(x), round(y), round(166*scale), round(46*scale))
        self.choose.setStyleSheet(
            'QPushButton {background:#10383c; border:1px solid #44d9bb;'
            'border-radius:6px; color:#63edcd; font:bold '
            + str(round(19*scale)) + 'px "Noto Sans CJK SC";}'
            'QPushButton:hover {background:#20575b;}'
        )

    def plot_at(self, pos):
        scale = min(self.width() / 1440, self.height() / 860)
        x = (pos.x() - self.width() / 2) / scale + 720
        y = (pos.y() - self.height() / 2) / scale + 430
        for i, trial in enumerate(self.trials):
            if QRectF(51 + 462 * i, 192, 414, 207).contains(x, y):
                return trial

    def mouseMoveEvent(self, event):
        trial = self.plot_at(event.pos())
        enabled = trial and not trial.reason and not self.pending
        self.setCursor(Qt.PointingHandCursor if enabled else Qt.ArrowCursor)

    def mouseDoubleClickEvent(self, event):
        if event.button() != Qt.LeftButton or self.pending or self.dialog:
            return
        trial = self.plot_at(event.pos())
        if not trial or self.viewer:
            return
        if trial.reason:
            self.viewer_error = trial.mode.upper() + " 已结束，整轮结束后按 R 重跑"
            self.update()
            return
        # Attach to this exact trial, even when multiple demos are running.
        env = dict(os.environ, ROS_DOMAIN_ID=str(trial.domain),
                   GAZEBO_MASTER_URI=f"http://127.0.0.1:{14000 + trial.domain}",
                   ROS_LOCALHOST_ONLY="1", TRACKING_DEMO_VIEW=trial.mode.upper(),
                   LIBGL_ALWAYS_SOFTWARE="1", __GLX_VENDOR_LIBRARY_NAME="mesa")
        plugin = Path("install/course_tracking/lib/libpath_overlay.so").absolute()
        self.viewer_error = ""
        try:
            with trial.csv.with_suffix(".gui.log").open("a") as log:
                self.viewer = subprocess.Popen(
                    ["gzclient", "--gui-client-plugin=" + str(plugin)],
                    env=env, start_new_session=True, stdout=log, stderr=subprocess.STDOUT,
                )
        except OSError as exc:
            self.viewer_error = f"无法打开 Gazebo · {exc.strerror}"
        else:
            self.view_trial = trial
            self.lower()
        self.update()

    def close_viewer(self, restore=True):
        if not self.viewer:
            return
        # Only the gzclient we launched is ours to close. Never signal gzserver.
        proc = self.viewer
        self.viewer = self.view_trial = None
        if proc.poll() is None:
            proc.terminate()
            try:
                proc.wait(timeout=.5)
            except subprocess.TimeoutExpired:
                proc.kill()
                proc.wait()
        elif proc.returncode:
            self.viewer_error = "Gazebo 窗口异常退出，请检查本轮 .gui.log"
        if restore:
            self.raise_()
            self.activateWindow()
            self.update()

    def select_route(self):
        if self.pending or self.dialog:
            return
        self.dialog = RouteDialog(self.args, self)
        accepted = self.dialog.exec_()
        args = self.dialog.args
        self.dialog.deleteLater()
        self.dialog = None
        if accepted:
            self.close_viewer()
            # Do not reuse ROS domains until the old launcher groups have exited.
            self.pending = args
            self.choose.setEnabled(False)
            self.timer.setInterval(40)
            for trial in self.trials:
                if trial.alive():
                    trial.stop()
            self.update()

    def start(self):
        self.viewer_error = ""
        self.finished = False
        self.elapsed = 0.0
        self.directory = Path("results/demo") / datetime.datetime.now().strftime(
            "%Y%m%d-%H%M%S-%f"
        )
        self.directory.mkdir(parents=True)
        print("本轮演示目录", self.directory.resolve(), flush=True)
        self.trials = []
        try:
            for mode, d in zip(MODES, domains()):
                self.trials.append(Trial(mode, self.directory, self.args, d))
        except Exception:
            self.cleanup()
            raise

    def tick(self):
        if self.pending:
            for t in self.trials:
                if t.alive():
                    t.stop()
            if all(not t.alive() for t in self.trials):
                self.cleanup()
                self.args, self.pending = self.pending, None
                self.choose.setEnabled(True)
                self.start()
            return
        for trial in self.trials:
            trial.poll()
        if self.viewer and (self.viewer.poll() is not None or self.view_trial.reason):
            self.close_viewer()
        if self.finished:
            if all(not t.alive() for t in self.trials):
                self.timer.setInterval(200)
                if self.args.auto_close and not self.dialog:
                    self.close()
            return
        active = [t for t in self.trials if not t.reason]
        if active:
            self.elapsed = min(t.rows[-1].t if t.rows else 0 for t in active)
        else:
            self.finished = True
            if self.dialog:
                self.dialog.refresh()
            self.elapsed = max(
                (t.rows[-1].t for t in self.trials if t.rows), default=0.0
            )
        self.update()
        if self.finished:
            with (self.directory / "summary.csv").open("w") as f:
                writer = csv.DictWriter(
                    f,
                    fieldnames=[
                        "mode",
                        "route",
                        "speed_m_s",
                        "frequency_hz",
                        "offset_m",
                        "yaw_deg",
                        "span_m",
                        "radius_m",
                        "entry_m",
                        "exit_m",
                        "amplitude_m",
                        "wavelength_m",
                        "reason",
                        "seconds",
                        "rmse_mm",
                        "peak_mm",
                        "mean_us",
                        "p95_us",
                        "steps",
                    ],
                )
                writer.writeheader()
                for t in self.trials:
                    writer.writerow(
                        dict(
                            mode=t.mode,
                            route=self.args.route,
                            speed_m_s=self.args.speed,
                            frequency_hz=self.args.frequency,
                            offset_m=self.args.offset,
                            yaw_deg=self.args.yaw_deg,
                            span_m=self.args.span,
                            radius_m=self.args.radius,
                            entry_m=self.args.entry,
                            exit_m=self.args.exit_length,
                            amplitude_m=self.args.amplitude,
                            wavelength_m=self.args.wavelength,
                            reason=t.reason,
                            **statistics_for(t.rows),
                        )
                    )
            self.grab().save(str(self.directory / "comparison.png"))
            print((self.directory / "summary.csv").read_text(), flush=True)

    def cleanup(self):
        self.close_viewer(restore=False)
        for t in self.trials:
            if t.alive():
                t.stop()
        deadline = time.monotonic() + 9
        while any(t.alive() for t in self.trials) and time.monotonic() < deadline:
            for t in self.trials:
                if t.alive() and time.monotonic() - t.stop_time > 5:
                    t.stop()
            time.sleep(0.1)
        for t in self.trials:
            if t.handle:
                t.handle.close()

    def closeEvent(self, event):
        self.timer.stop()
        self.cleanup()
        event.accept()

    def keyPressEvent(self, event):
        if event.key() == Qt.Key_Q:
            if not event.isAutoRepeat():
                self.close_viewer()
        elif event.key() == Qt.Key_Escape:
            self.close()
        elif event.key() == Qt.Key_P:
            self.select_route()
        elif event.key() == Qt.Key_F11:
            self.showMaximized() if self.isFullScreen() else self.showFullScreen()
        elif (
            event.key() == Qt.Key_R
            and self.finished and not self.pending
            and all(not t.alive() for t in self.trials)
        ):
            self.timer.setInterval(40)
            self.start()

    def box(self, x, y, w, h, color, r=0):
        self.p.setPen(Qt.NoPen)
        self.p.setBrush(QColor(color))
        self.p.drawRoundedRect(QRectF(x, y, w, h), r, r)

    def text(self, x, y, value, size=19, color=FG, bold=False, align="left"):
        font = QFont("Noto Sans CJK SC")
        font.setPixelSize(size)
        font.setBold(bold)
        self.p.setFont(font)
        self.p.setPen(QColor(color))
        w = self.p.fontMetrics().horizontalAdvance(value)
        x -= w * {"left": 0, "right": 1, "center": 0.5}[align]
        self.p.drawText(
            QRectF(x, y - 30, w + 6, 60), Qt.AlignLeft | Qt.AlignVCenter, value
        )

    def line(self, points, c, width=1, dash=False):
        pen = QPen(
            QColor(c),
            width,
            Qt.DashLine if dash else Qt.SolidLine,
            Qt.RoundCap,
            Qt.RoundJoin,
        )
        self.p.setPen(pen)
        self.p.setBrush(Qt.NoBrush)
        self.p.drawPolyline(QPolygonF([QPointF(x, y) for x, y in points]))

    def card(self, i, t, rows):
        self.p.save()
        self.p.translate(36 + i * 462, 126)
        self.box(0, 0, 444, 356, PANEL, 16)
        self.text(20, 34, t.mode.upper(), 30, t.color, True)
        self.text(102, 36, t.name, 19)
        last = rows[-1] if rows else None
        reason = t.reason if len(rows) == len(t.rows) else ""
        state = "已到达" if reason == "goal" else ERRORS.get(reason, reason)
        if not state:
            state = f"{last.t:.2f} s" if last else "启动中"
        self.text(
            422,
            35,
            state,
            17,
            "#ff8475" if reason and reason != "goal" else MUTED,
            align="right",
        )
        self.box(15, 66, 414, 207, BG, 10)
        self.p.save()
        self.p.setClipRect(QRectF(16, 67, 412, 205))
        for k in range(1, 10):
            self.line([(16 + k * 41, 66), (16 + k * 41, 273)], "#192b3d")
        for k in range(1, 5):
            self.line([(15, 67 + k * 41), (429, 67 + k * 41)], "#192b3d")
        if t.reference:
            xs, ys = zip((0.0, 0.0), *t.reference)
            k = min(
                366 / (max(xs) - min(xs) + 0.001), 156 / (max(ys) - min(ys) + 0.001)
            )
            ox = 222 - 0.5 * (max(xs) + min(xs)) * k
            oy = 169 + 0.5 * (max(ys) + min(ys)) * k

            def xy(x, y):
                return ox + x * k, oy - y * k

            ref = [xy(x, y) for x, y in t.reference]
            self.line(ref, REF, 7)
            end = ref[-1]
            self.box(end[0] - 6, end[1] - 6, 12, 12, REF, 6)
            if last:
                self.line([xy(a.x, a.y) for a in rows], t.color, 3.5)
                self.p.save()
                self.p.translate(*xy(last.x, last.y))
                self.p.rotate(-math.degrees(last.yaw))
                self.box(-12, -12, 24, 24, FG, 12)
                self.box(-10, -10, 20, 20, "#13283c", 10)
                for dy in (-12, 8):
                    self.box(-6, dy, 12, 4, t.color, 1)
                self.p.setBrush(QColor(t.color))
                self.p.drawPolygon(
                    QPolygonF(
                        [QPointF(9, 0), QPointF(-6, -6), QPointF(-3, 0), QPointF(-6, 6)]
                    )
                )
                self.p.restore()
        else:
            self.text(
                222,
                168,
                "正在加载 Gazebo…" if not reason else "请查看本轮日志",
                18,
                MUTED,
                align="center",
            )
        self.p.restore()
        self.box(17, 282, 410, 4, GRID, 2)
        if last:
            self.box(
                17,
                282,
                410 * (1 if reason == "goal" else max(0, min(1, last.s / last.length))),
                4,
                t.color,
                2,
            )
        self.text(20, 317, "横向偏差", 16, MUTED)
        self.text(
            218, 317, f"{last.ey * 1000:+.4f} mm" if last else "—", 18, align="right"
        )
        self.text(233, 317, "角速度", 16, MUTED)
        self.text(423, 317, f"{last.w:+.3f} rad/s" if last else "—", 18, align="right")
        self.p.restore()

    def chart(self, data):
        self.box(36, 502, 687, 298, PANEL, 16)
        self.text(57, 536, "横向误差随时间变化", 22, FG, True)
        self.text(701, 536, "单位  mm", 16, MUTED, align="right")
        bound = max(
            20,
            math.ceil(
                max(
                    [abs(r.ey) * 1000 for rows in data for r in rows]
                    + [abs(self.args.offset) * 1000]
                )
                / 20
            )
            * 20,
        )
        duration = max(30, math.ceil(self.elapsed / 6) * 6)

        def xy(t, e):
            return 110 + 580 * t / duration, 667 - 90 * e / bound

        for e in [bound, bound / 2, 0, -bound / 2, -bound]:
            y = xy(0, e)[1]
            self.line([(110, y), (690, y)], "#56708b" if e == 0 else GRID)
            self.text(96, y, f"{e:.0f}", 16, MUTED, align="right")
        for j in range(7):
            x = 110 + j * 580 / 6
            self.text(x, 779, f"{j * duration / 6:g} s", 15, MUTED, align="center")
        for i, rows in enumerate(data):
            if len(rows) > 1:
                self.line(
                    [xy(r.t, r.ey * 1000) for r in rows],
                    MODES[i][2],
                    3.5 if i == 1 else 2.5,
                    i == 2,
                )

    def table(self, data):
        self.box(741, 502, 663, 298, PANEL, 16)
        self.text(
            765, 536, "本轮对比结果" if self.finished else "实时统计", 22, FG, True
        )
        self.text(1380, 536, "单次工况", 16, MUTED, align="right")
        cols = [966, 1108, 1251, 1379]
        for x, title in zip(
            cols, ["RMSE (mm)", "平均计算 (μs)", "P95 (μs)", "用时 (s)"]
        ):
            self.text(x, 578, title, 16, MUTED, align="right")
        stats = []
        for i, (trial, rows) in enumerate(zip(self.trials, data)):
            y = 619 + 43 * i
            self.line([(765, y - 21), (1380, y - 21)], GRID)
            self.text(765, y, trial.mode.upper(), 19, trial.color, True)
            values = statistics_for(rows)
            stats.append(values)
            for x, key in zip(cols, ["rmse_mm", "mean_us", "p95_us", "seconds"]):
                self.text(
                    x,
                    y,
                    f"{values[key]:.2f}" if key in values else "—",
                    20,
                    align="right",
                )
        if not self.finished:
            note = "到达后自动汇总，计算耗时不含通信、绘图与写盘。"
        elif (
            all(t.reason == "goal" for t in self.trials)
            and stats[2].get("mean_us", 0) > 0
        ):
            ratio = stats[1]["mean_us"] / stats[2]["mean_us"]
            diff = stats[2]["rmse_mm"] - stats[1]["rmse_mm"]
            note = f"MPC / BC 耗时比  {ratio:.2f} 倍      BC − MPC 误差  {diff:+.2f} mm"
        else:
            note = "有任务未完成。表中保留已采集的部分数据。"
        self.text(765, 762, note, 18, FG if self.finished else MUTED)

    def paintEvent(self, event):
        self.p = QPainter(self)
        self.p.setRenderHint(QPainter.Antialiasing)
        self.p.fillRect(self.rect(), QColor(BG))
        scale = min(self.width() / 1440, self.height() / 860)
        self.p.translate(
            (self.width() - 1440 * scale) / 2, (self.height() - 860 * scale) / 2
        )
        self.p.scale(scale, scale)
        self.text(36, 47, "差速机器人轨迹跟踪对比", 34, FG, True)
        self.text(683, 47, f"{self.args.speed:.2f} m/s    ·    {self.args.frequency:g} Hz",
                  20, MUTED, True)
        a = self.args
        offset = (
            "居中起步"
            if a.offset == 0
            else ("左偏" if a.offset > 0 else "右偏") + f" {abs(a.offset) * 100:.1f} cm"
        )
        self.text(
            37,
            93,
            f"Gazebo  /  TurtleBot3 Burger    ·    {describe(a)}    ·    {offset}    ·    航向 {a.yaw_deg:+g}°",
            17,
            MUTED,
        )
        self.line([(902, 91), (941, 91)], REF, 6)
        self.text(951, 92, "目标路径", 17, MUTED)
        self.text(1073, 92, "各算法同色细线为实际轨迹", 17, MUTED)
        count = sum(t.reason == "goal" for t in self.trials)
        status = (
            f"本轮结束    {count} / 3 到达"
            if self.finished
            else (
                f"同步演示    {self.elapsed:.2f} s"
                if self.elapsed
                else "正在启动三组仿真"
            )
        )
        self.text(
            1402,
            47,
            "正在切换路径…" if self.pending else status,
            23,
            "#ff8475" if self.finished and count < 3 else "#44e1bc",
            True,
            "right",
        )
        data = [t.visible(self.elapsed) for t in self.trials]
        for i, (t, rows) in enumerate(zip(self.trials, data)):
            self.card(i, t, rows)
        self.chart(data)
        self.table(data)
        footer = (
            "结果保存在 " + str(self.directory)
            if self.finished
            else "双击轨迹图打开 Gazebo    ·    按 Q 返回演示"
        )
        if self.viewer:
            footer = f"{self.view_trial.mode.upper()}  ·  Gazebo 三维视图    /    按 Q 返回演示"
        self.text(37, 830, self.viewer_error or footer, 16,
                  "#ffad4a" if self.viewer_error else MUTED)
        self.text(
            1402,
            830,
            "F11  全屏      R  结束后重跑      Esc  退出",
            16,
            MUTED,
            align="right",
        )
        self.p.end()


def main():
    parser = argparse.ArgumentParser(description="PID、MPC 与 BC 同屏演示")
    parser.add_argument("--route", choices=ROUTES, default="sine")
    for key, (name, lo, hi, _, _, unit) in FIELDS.items():
        scale = 100 if key == "offset" else 1
        parser.add_argument("--" + key.replace("_", "-"), type=float,
                            help=f"{name} ({lo/scale:g} ~ {hi/scale:g} {'m' if scale == 100 else unit})")
    parser.add_argument(
        "--auto-close", action="store_true", help="结果保存后自动关闭窗口"
    )
    args = parser.parse_args()
    for key, (name, lo, hi, *_) in FIELDS.items():
        scale = 100 if key == "offset" else 1
        if getattr(args, key) is None:
            setattr(args, key, preset(args.route, key) / scale)
        if key == "frequency" and not float(args.frequency).is_integer():
            parser.error("控制频率请使用整数 Hz")
        if not lo / scale <= getattr(args, key) <= hi / scale:
            parser.error(f"{name}超出范围 [{lo/scale:g}, {hi/scale:g}]")
    app = QApplication([sys.argv[0]])
    if len(sys.argv) == 1:
        picker = RouteDialog(args)
        if not picker.exec_():
            return 0
        args = picker.args
    demo = Demo(args)
    for sig in (signal.SIGTERM, signal.SIGINT):
        signal.signal(sig, lambda *_: QTimer.singleShot(0, demo.close))
    demo.showMaximized()
    try:
        app.exec_()
    finally:
        demo.cleanup()
    return 0 if all(t.reason == "goal" for t in demo.trials) else 1


if __name__ == "__main__":
    sys.exit(main())
