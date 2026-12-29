"""Local PySide6 console for the FR5 ROS 2 simulation. No hardware commands."""

import argparse
import csv
from datetime import datetime
import json
import os
from pathlib import Path
import signal
import time

import numpy as np
from PySide6.QtCore import QPointF, QProcess, Qt, QTimer
from PySide6.QtGui import QColor, QImage, QPainter, QPen, QPixmap, QPolygonF
from PySide6.QtWidgets import (
    QApplication, QCheckBox, QComboBox, QFrame, QHBoxLayout, QLabel,
    QPushButton, QSizePolicy, QVBoxLayout, QWidget,
)

from .fr5_ros import Image, PointCloud2, String, rclpy
from .fr5_sim import ROOT

STAGES = dict(idle="等待目标", approach="接近目标", descend="下降", close="闭爪",
              lift="抬升", transfer="搬运", lower="下放", release="松爪", retreat="撤离",
              handoff="衔接下一目标", recover="恢复", grip_failed="抓取失败")
STAGES["return"] = "返回初始位"
COLORS = ["#43e1c2", "#f6b959", "#7cb8ff", "#fa8298", "#bf9aff", "#a2ce6d"]
STYLE = """
QWidget { background: #0a121f; color: #e5eef7; font: 14px 'Noto Sans CJK SC', sans-serif; }
QFrame#card { background: #111f31; border: 1px solid #24384d; border-radius: 10px; }
QLabel, QCheckBox { background: transparent; }
QLabel#title { font-size: 23px; font-weight: 700; }
QLabel#muted { color: #9fb5cc; font-size: 13px; }
QLabel#section { font-size: 15px; font-weight: 600; }
QLabel#state { color: #55e3c3; background: #133631; padding: 7px 16px; border-radius: 7px; }
QLabel#frame { background: #0c1726; color: #819bb5; border-radius: 6px; }
QPushButton, QComboBox { background: #1a3048; border-radius: 6px; border: 1px solid #34506c;
                        padding: 8px 16px; font-weight: 500; }
QComboBox { padding: 4px 10px; }
QPushButton:hover { background: #294461; }
QPushButton#start { background: #4cdec1; color: #062823; border: 1px solid #6ef1d4; font-weight: 700; }
QPushButton#stop { background: #62253a; color: #ffccd5; border: 1px solid #b64d64; }
QPushButton:disabled, QPushButton#start:disabled, QPushButton#stop:disabled {
    color: #73859a; border: 1px solid #2b3d52; background: #142337; }
QCheckBox { spacing: 7px; color: #c2d3e5; }
QCheckBox:disabled { color: #8496ab; }
QCheckBox::indicator { width: 10px; height: 10px; border: 2px solid #57718e; border-radius: 4px; }
QCheckBox::indicator:checked { background: #52d7bf; border: 2px solid #246860; }
"""


def label(text, role="muted"):
    widget = QLabel(text)
    widget.setObjectName(role)
    return widget


def card():
    frame = QFrame()
    frame.setObjectName("card")
    layout = QVBoxLayout(frame)
    layout.setContentsMargins(15, 11, 15, 12)
    layout.setSpacing(6)
    return frame, layout


class Chart(QWidget):
    """Draw time-aligned traces from the last ten seconds of simulation."""

    def __init__(self, joints):
        super().__init__()
        self.joints = joints
        self.samples = []
        self.setMinimumHeight(94)

    def paintEvent(self, event):
        painter = QPainter(self)
        painter.setRenderHint(QPainter.Antialiasing)
        w, h = self.width()-45, self.height()-24
        lo, hi = (-180, 180) if self.joints else (0, 800)
        recent = self.samples[-260:]
        end = max(10., recent[-1][0]) if recent else 10.
        recent = [row for row in recent if row[0] >= end-10]
        if recent and not self.joints:
            hi = max(hi, 200*int(1+max(row[-1] for row in recent)/200))
        for i in range(5):
            y = 8+i*h/4
            painter.setPen(QColor("#273b50"))
            painter.drawLine(QPointF(39, y), QPointF(w+39, y))
            painter.setPen(QColor("#91a8bf"))
            if i % 2 == 0:
                painter.drawText(0, int(y+5), str(int(hi-i*(hi-lo)/4)))
        for i in (0, 5, 10):
            painter.drawText(int(32+(w-20)*i/10), h+24, f"{end-10+i:.0f}s")
        for col in (range(1, 7) if self.joints else [7]):
            points = QPolygonF([QPointF(39+w*(row[0]+10-end)/10, 8+h*(hi-row[col])/(hi-lo))
                                for row in recent])
            painter.setPen(QPen(QColor(COLORS[(col-1) % 6]), 1.8))
            painter.drawPolyline(points)
        painter.end()


class Panel(QWidget):
    def __init__(self, node, device, domain):
        super().__init__()
        self.node, self.device, self.domain = node, device, domain
        self.setWindowTitle("FR5  ·  视觉分拣仿真")
        self.setStyleSheet(STYLE)
        self.resize(1300, 824)
        self.setMinimumSize(1060, 690)
        self.last, self.images, self.samples = {}, {}, []
        self.last_seen = 0.
        self.point_count = 0
        self.log_path = ROOT/".runtime"/f"panel-{domain}.log"
        self.log_path.parent.mkdir(exist_ok=True)
        self.proc = QProcess(self)
        self.proc.setWorkingDirectory(str(ROOT))
        self.proc.setProcessChannelMode(QProcess.MergedChannels)
        self.proc.readyReadStandardOutput.connect(self.read_log)
        self.proc.finished.connect(self.stopped)
        self.proc.errorOccurred.connect(self.process_error)
        self.setup()
        self.command = node.create_publisher(String, "command", 10)
        node.create_subscription(String, "status", self.status, 2)
        for name in ("image_detected", "depth", "overview"):
            node.create_subscription(Image, name, lambda msg, key=name: self.image(key, msg), 1)
        node.create_subscription(PointCloud2, "points", self.cloud, 1)
        self.timer = QTimer(self)
        self.timer.timeout.connect(self.poll)
        self.timer.start(30)
        self.buttons()

    def setup(self):
        page = QVBoxLayout(self)
        page.setContentsMargins(22, 16, 22, 14)
        page.setSpacing(12)
        top = QHBoxLayout()
        top.addWidget(label("FR5    视觉分拣工作台", "title"))
        top.addSpacing(12)
        top.addWidget(label(f"离线仿真    /    ROS 2 域 {self.domain}    /    {'CPU' if self.device=='cpu' else 'GPU '+self.device}"))
        top.addStretch()
        self.state = label("●   待启动", "state")
        top.addWidget(self.state)
        page.addLayout(top)
        controls = QHBoxLayout()
        controls.setSpacing(9)
        for key, title, callback in (
            ("start", "启动仿真", self.launch), ("pause", "暂停", self.pause_resume),
            ("reset", "重置", lambda: self.send("reset")), ("reverse", "传送带换向", lambda: self.send("reverse")),
            ("stop", "仿真急停", lambda: self.send("estop")), ("export", "导出记录", self.export_run)
        ):
            button = QPushButton(title)
            button.setObjectName(key)
            button.clicked.connect(callback)
            setattr(self, key, button)
            controls.addWidget(button)
        controls.addStretch()
        self.dynamic = QCheckBox("动态挡板")
        self.dynamic.setChecked(True)
        self.varied = QCheckBox("增强模型")
        self.has_model = (ROOT/"models/fr5-varied.pt").is_file()
        self.varied.setChecked(self.has_model)
        self.rviz = QCheckBox("RViz2")
        for check in (self.dynamic, self.varied, self.rviz):
            controls.addWidget(check)
        page.addLayout(controls)

        metrics = QHBoxLayout()
        self.values = []
        for title, color in zip(("仿真时间 / s", "正确入箱", "苹果", "橙子", "错分 / 滑落", "重新规划"),
                                ("#f1f6fc", COLORS[0], "#ff8392", "#f9b554", "#f1f6fc", "#84bdff")):
            frame, box = card()
            box.addWidget(label(title))
            value = label("—", "value")
            value.setStyleSheet(f"color: {color}; font: 600 24px 'DejaVu Sans';")
            box.addWidget(value)
            self.values.append(value)
            metrics.addWidget(frame, 1)
        page.addLayout(metrics)
        views = QHBoxLayout()
        self.source = QComboBox()
        self.source.addItems(["YOLO 检测", "深度图"])
        for left in (True, False):
            frame, box = card()
            header = QHBoxLayout()
            header.addWidget(label("MuJoCo  三维工作区" if left else "RGB-D  传送带相机", "section"))
            header.addStretch()
            if left:
                self.belt = label("传送带  —")
                header.addWidget(self.belt)
            else:
                header.addWidget(self.source)
            box.addLayout(header)
            view = label("等待仿真画面" if left else "等待相机数据", "frame")
            view.setAlignment(Qt.AlignCenter)
            view.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Ignored)
            box.addWidget(view, 1)
            if left:
                self.scene = view
            else:
                self.sensor = view
            views.addWidget(frame, 11 if left else 10)
        page.addLayout(views, 20)

        graphs = QHBoxLayout()
        self.joints, self.speed = Chart(True), Chart(False)
        for chart in (self.joints, self.speed):
            frame, box = card()
            header = QHBoxLayout()
            header.addWidget(label("关节角度 / °" if chart.joints else "末端速度 / mm/s", "section"))
            header.addStretch()
            if chart.joints:
                for i, color in enumerate(COLORS):
                    key = label(f"J{i+1}", "key")
                    key.setStyleSheet("color: "+color)
                    header.addWidget(key)
            else:
                self.velocity = label("—")
                header.addWidget(self.velocity)
            box.addLayout(header)
            box.addWidget(chart)
            graphs.addWidget(frame, 5 if chart.joints else 4)
        frame, box = card()
        box.addWidget(label("最近事件", "section"))
        self.events = [label("—") for _ in range(4)]
        for line in self.events:
            line.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Preferred)
            box.addWidget(line)
        graphs.addWidget(frame, 4)
        page.addLayout(graphs, 9)
        self.footer = label("点击「启动仿真」加载 MoveIt 2、MuJoCo 与 YOLO。仿真急停后需要重置。")
        self.footer.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Preferred)
        page.addWidget(self.footer)

    def read_log(self):
        with self.log_path.open("ab") as file:
            file.write(bytes(self.proc.readAllStandardOutput()))

    def running(self):
        return self.proc.state() != QProcess.NotRunning

    def buttons(self):
        active = self.running()
        ready = active and bool(self.last) and time.monotonic()-self.last_seen < 6
        moving = ready and not (self.last["estopped"] or self.last["finished"])
        self.start.setEnabled(not active)
        self.pause.setEnabled(moving)
        self.pause.setText("继续" if self.last.get("paused") else "暂停")
        self.reset.setEnabled(ready)
        self.stop.setEnabled(ready and not self.last["estopped"])
        self.reverse.setEnabled(moving and not self.last["paused"])
        self.export.setEnabled(bool(self.last))
        self.dynamic.setEnabled(not active)
        self.varied.setEnabled(not active and self.has_model)
        self.rviz.setEnabled(not active)

    def launch(self):
        if self.running():
            return
        self.last, self.images, self.samples = {}, {}, []
        self.point_count = 0
        self.log_path.write_bytes(b"")
        for widget in self.values+self.events:
            widget.setText("—")
        for chart in (self.joints, self.speed):
            chart.samples = self.samples
            chart.update()
        for view in (self.scene, self.sensor):
            view.setText("正在加载画面")
        self.velocity.setText("—")
        self.belt.setText("传送带  —")
        self.state.setText("●   正在加载")
        self.footer.setText(f"等待 ROS 2 节点就绪    ·    日志 {self.log_path.relative_to(ROOT)}")
        model = "fr5-varied" if self.varied.isChecked() else "fr5-yolo11n"
        self.proc.start("ros2", ["launch", "ros2/moveit.launch.py", f"device:={self.device}",
                        f"domain:={self.domain}", "headless:=true", "panel:=true", "continuous:=true",
                        "depth:=true", "kalman:=true", f"weights:=models/{model}.pt",
                        f"rviz:={str(self.rviz.isChecked()).lower()}",
                        f"dynamic:={str(self.dynamic.isChecked()).lower()}",
                        f"report:=.runtime/fr5/panel-{self.domain}.json"])
        self.buttons()

    def process_error(self, error):
        if error == QProcess.FailedToStart:
            self.state.setText("●   启动失败")
            self.footer.setText("找不到 ros2。先在终端运行 source /opt/ros/lyrical/setup.bash")
            self.buttons()

    def stopped(self, code, status):
        self.read_log()
        self.state.setText("●   进程已退出")
        self.footer.setText(f"仿真进程已退出。查看 {self.log_path.relative_to(ROOT)} 确认运行情况。")
        self.buttons()

    def send(self, command):
        self.command.publish(String(data=command))

    def pause_resume(self):
        self.send("resume" if self.last.get("paused") else "pause")

    def cloud(self, msg):
        if msg.header.frame_id == "base_link" and msg.point_step == 12:
            self.point_count = msg.height*msg.width

    def image(self, key, msg):
        if key == "depth":
            depth = np.frombuffer(msg.data, dtype="<f4").reshape(msg.height, msg.width)
            value = np.clip((1.15-depth)/.50, 0, 1)
            data = np.stack([255*value**3, 220*value, 180*np.sqrt(value)+30], axis=-1).astype("u1")
            data = data.tobytes()
        else:
            data = bytes(msg.data)
        self.images[key] = QImage(data, msg.width, msg.height, msg.width*3, QImage.Format_RGB888).copy()

    def status(self, msg):
        if not self.running():
            return
        self.last_seen = time.monotonic()
        result = json.loads(msg.data)
        if self.last.get("run_no") != result["run_no"]:
            self.samples = []
        self.last = result
        t, state = result["simulation_seconds"], STAGES.get(result["stage"], result["stage"])
        if result["estopped"]:
            state = "急停锁定 · 请重置"
        elif result["finished"]:
            state = "已完成" if result["complete"] else "已结束 · 有异常"
        elif result["paused"]:
            state = "已暂停"
        self.state.setText("●   "+state)
        score = result["metrics"]["sorting"]
        values = [f"{t:.2f}", f'{score["correct"]} / {score["requested"]}', result["sorted"]["apple"],
                  result["sorted"]["orange"], f'{score["wrong_bin"]} / {result["grip_losses"]}',
                  result["moveit"]["replans"]]
        for widget, value in zip(self.values, values):
            widget.setText(str(value))
        belt = result["belt"]
        direction = {1: "正向", -1: "反向", 0: "停止"}[belt["direction"]]
        self.belt.setText(f'传送带  {direction}    ·    换向 {belt["reversals"]} 次')
        self.velocity.setText(f'{result["tcp_mm_s"]:.1f} mm/s')
        if not self.samples or self.samples[-1][0] != t:
            self.samples.append([t, *result["joints_deg"], result["tcp_mm_s"]])
            for chart in (self.joints, self.speed):
                chart.samples = self.samples
                chart.update()
        for i, widget in enumerate(self.events):
            if i >= len(result["events"]):
                widget.setText("—")
                continue
            e = result["events"][-1-i]
            text = event_text(e["message"])
            widget.setToolTip(e["message"])
            widget.setText(f'{e["time"]:05.2f} s    {text}')
        if time.monotonic()-getattr(self, "exported_at", 0) > 6:
            model = Path(result["camera_metrics"]["weights"]).stem
            error = result["metrics"]["perception"]["rmse_mm"]
            self.footer.setText(f'第 {result["run_no"]} 轮    ·    {model}    ·    XYZ 点云 {self.point_count:,} 点'
                                f'    ·    定位 RMSE {error if error is not None else "—"} mm'
                                f'    ·    挡板接触 {result["moveit"]["gate_contacts"]} 次    ·    仅仿真')
        self.buttons()

    def poll(self):
        for _ in range(8):
            rclpy.spin_once(self.node, timeout_sec=0.)
        if self.running() and self.last and time.monotonic()-self.last_seen > 6:
            self.state.setText("●   等待节点响应")
            self.buttons()
        for widget, key in ((self.scene, "overview"), (self.sensor, ("image_detected", "depth")[self.source.currentIndex()])):
            if key in self.images:
                pixmap = QPixmap.fromImage(self.images[key])
                widget.setPixmap(pixmap.scaled(widget.size(), Qt.KeepAspectRatio, Qt.SmoothTransformation))

    def export_run(self):
        root = ROOT/"reports"/datetime.now().strftime("fr5-%Y%m%d-%H%M%S-%f")
        self.exported_at = time.monotonic()
        try:
            root.mkdir(parents=True)
            (root/"report.json").write_text(json.dumps(self.last, ensure_ascii=False, indent=2)+"\n", encoding="utf-8")
            with (root/"motion.csv").open("w", newline="", encoding="utf-8") as file:
                writer = csv.writer(file)
                writer.writerow(["time_s", *[f"j{i}_deg" for i in range(1, 7)], "tcp_mm_s"])
                writer.writerows(self.samples)
            if not self.grab().save(str(root/"panel.png")):
                raise OSError("PNG")
            self.footer.setText(f"已导出报告、曲线数据和截图    ·    {root.relative_to(ROOT)}")
            return root
        except OSError as exc:
            self.footer.setText(f"导出失败  {exc}")

    def closeEvent(self, event):
        self.timer.stop()
        if self.running():
            self.send("quit")
            if not self.proc.waitForFinished(3500) and self.proc.processId():
                try:
                    os.kill(self.proc.processId(), signal.SIGINT)
                except ProcessLookupError:
                    pass
                self.proc.waitForFinished(8000)
        event.accept()


def event_text(text):
    if text in STAGES:
        return STAGES[text]
    if text.startswith("Belt:"):
        return "传送带切换方向"
    if text.startswith("sorted:"):
        return "苹果入箱" if "apple" in text else "橙子入箱"
    if text.startswith("mis_sorted:"):
        return "错分，请复核"
    if text.startswith("Gate forecast"):
        return "预测到挡板碰撞，正在重规划"
    if text.startswith("New collision"):
        return "绕行轨迹已通过检查"
    if text.startswith("ESTOP"):
        return "仿真急停已锁定"
    if text.startswith("ROS 2"):
        return "各节点已连接"
    return {"Gate clear": "挡板已收回", "pause": "暂停", "resume": "继续",
            "reverse requested": "请求换向"}.get(text, text)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--device", default="cpu")
    parser.add_argument("--domain", type=int, default=61)
    parser.add_argument("--start", action="store_true")
    args = parser.parse_args()
    os.environ.update(ROS_DOMAIN_ID=str(args.domain), ROS_AUTOMATIC_DISCOVERY_RANGE="LOCALHOST")
    app = QApplication([])
    rclpy.init(args=[])
    node = rclpy.create_node("panel", namespace="/fr5")
    try:
        panel = Panel(node, args.device, args.domain)
        panel.show()
        if args.start:
            panel.launch()
        return app.exec()
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
