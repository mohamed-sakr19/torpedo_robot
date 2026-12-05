import json
import signal
import sys
import time

import numpy as np
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Image
from std_msgs.msg import Float32, String

from PyQt5.QtCore import QEvent, Qt, QThread, QTimer, pyqtSignal
from PyQt5.QtGui import QImage, QPixmap
from PyQt5.QtWidgets import (QApplication, QGroupBox, QHBoxLayout, QLabel,
                             QSizePolicy, QVBoxLayout, QWidget)


class RosWorker(QThread):
    """One thread + one ROS node + one executor. Each GUI panel gets its own."""

    def __init__(self, node_name):
        super().__init__()
        self.node = Node(node_name)
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(self.node)
        self._running = True

    def run(self):
        while self._running and rclpy.ok():
            self.executor.spin_once(timeout_sec=0.1)

    def stop(self):
        self._running = False
        self.wait(2000)
        self.executor.remove_node(self.node)
        self.node.destroy_node()


class CameraWorker(RosWorker):
    frame_ready = pyqtSignal(QImage)

    def __init__(self):
        super().__init__('gui_camera_thread')
        self.last_annotated = 0.0
        self.node.create_subscription(Image, '/fpv/image_raw', self.on_raw, 1)
        self.node.create_subscription(Image, '/cube/image_annotated',
                                      self.on_annotated, 1)

    def on_raw(self, msg):
        if time.monotonic() - self.last_annotated < 0.5:
            return                      # annotated frames are arriving, show those
        self.on_image(msg)

    def on_annotated(self, msg):
        self.last_annotated = time.monotonic()
        self.on_image(msg)

    def on_image(self, msg):
        if msg.encoding != 'bgr8':
            return
        bgr = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.width, 3)
        rgb = np.ascontiguousarray(bgr[:, :, ::-1])
        img = QImage(rgb.data, msg.width, msg.height, msg.width * 3,
                     QImage.Format_RGB888)
        self.frame_ready.emit(img.copy())


class SensorWorker(RosWorker):
    distance_ready = pyqtSignal(float)

    def __init__(self):
        super().__init__('gui_sensor_thread')
        self.node.create_subscription(Float32, '/sensors/distance', self.on_distance, 10)

    def on_distance(self, msg):
        self.distance_ready.emit(float(msg.data))


class DirectionWorker(RosWorker):
    direction_ready = pyqtSignal(str)

    def __init__(self):
        super().__init__('gui_direction_thread')
        self.node.create_subscription(String, '/motion_direction', self.on_direction, 10)

    def on_direction(self, msg):
        self.direction_ready.emit(msg.data)


class DetectionWorker(RosWorker):
    detection_ready = pyqtSignal(str)

    def __init__(self):
        super().__init__('gui_detection_thread')
        self.node.create_subscription(String, '/cube/detection', self.on_detection, 10)

    def on_detection(self, msg):
        self.detection_ready.emit(msg.data)


class CommandWorker(RosWorker):
    """Publishes /cmd_vel and /motion_direction at 20 Hz from keys pressed in the GUI."""

    def __init__(self):
        super().__init__('gui_command_thread')
        self.lin_speed = 0.6
        self.ang_speed = 0.5
        self.command = (0.0, 0.0)          # (forward, turn)
        self.cmd_pub = self.node.create_publisher(Twist, '/cmd_vel', 10)
        self.dir_pub = self.node.create_publisher(String, '/motion_direction', 10)
        self.node.create_timer(0.05, self.publish_command)

    def set_command(self, forward, turn):
        self.command = (forward * self.lin_speed, turn * self.ang_speed)

    def label(self):
        lin, ang = self.command
        parts = []
        if lin > 0.01:
            parts.append('FORWARD')
        elif lin < -0.01:
            parts.append('BACKWARD')
        if ang > 0.01:
            parts.append('LEFT')
        elif ang < -0.01:
            parts.append('RIGHT')
        return '-'.join(parts) if parts else 'STOPPED'

    def publish_command(self):
        lin, ang = self.command
        msg = Twist()
        msg.linear.x = lin
        msg.angular.z = ang
        self.cmd_pub.publish(msg)
        text = String()
        text.data = self.label()
        self.dir_pub.publish(text)

    def stop(self):
        self.command = (0.0, 0.0)
        if rclpy.ok():
            self.publish_command()
        super().stop()


class MainWindow(QWidget):
    def __init__(self):
        super().__init__()
        self.setWindowTitle('Torpedo - Mission 1')
        self.last_sensor_time = 0.0
        self.setFocusPolicy(Qt.StrongFocus)

        self.video = QLabel('Waiting for FPV stream...')
        self.video.setAlignment(Qt.AlignCenter)
        self.video.setMinimumSize(640, 480)
        self.video.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Ignored)
        self.video.setStyleSheet('background-color: #202020; color: #aaaaaa;')

        self.distance_label = QLabel('-- cm')
        self.direction_label = QLabel('STOPPED')
        self.status_label = QLabel('NO DATA')
        self.cube_label = QLabel('No cube detected\n(detection not enabled yet)')
        for lbl in (self.distance_label, self.direction_label):
            lbl.setStyleSheet('font-size: 28px; font-weight: bold;')
        self.status_label.setStyleSheet('font-size: 20px; font-weight: bold; color: red;')

        side = QVBoxLayout()
        side.addWidget(self.make_box('Distance sensor', self.distance_label))
        side.addWidget(self.make_box('Motion direction', self.direction_label))
        side.addWidget(self.make_box('Robot status', self.status_label))
        side.addWidget(self.make_box('Detected cube', self.cube_label))
        side.addWidget(self.make_box('Keyboard control', QLabel(
            'W / S : forward / backward\nA / D : turn left / right\nSpace : stop\n(click this window first)')))
        side.addStretch()

        layout = QHBoxLayout(self)
        layout.addWidget(self.video, 3)
        layout.addLayout(side, 1)

        self.cam_worker = CameraWorker()
        self.sensor_worker = SensorWorker()
        self.dir_worker = DirectionWorker()
        self.cmd_worker = CommandWorker()
        self.det_worker = DetectionWorker()
        self.det_worker.detection_ready.connect(self.update_cube)
        self.cam_worker.frame_ready.connect(self.update_frame)
        self.sensor_worker.distance_ready.connect(self.update_distance)
        self.dir_worker.direction_ready.connect(self.update_direction)
        for worker in (self.cam_worker, self.sensor_worker, self.dir_worker,
                       self.cmd_worker, self.det_worker):
            worker.start()

        self.watchdog = QTimer(self)
        self.watchdog.timeout.connect(self.check_status)
        self.watchdog.start(500)

    def make_box(self, title, widget):
        box = QGroupBox(title)
        inner = QVBoxLayout(box)
        inner.addWidget(widget)
        return box

    def update_frame(self, img):
        pix = QPixmap.fromImage(img).scaled(
            self.video.size(), Qt.KeepAspectRatio, Qt.SmoothTransformation)
        self.video.setPixmap(pix)

    def update_distance(self, value):
        self.last_sensor_time = time.monotonic()
        self.distance_label.setText('-- cm' if value < 0 else f'{value:.1f} cm')

    def update_cube(self, text):
        try:
            cubes = json.loads(text)
        except ValueError:
            return
        if not cubes:
            self.cube_label.setText('No cube detected')
            return
        best = max(cubes, key=lambda c: c['area'])
        self.cube_label.setText(
            f"Color: {best['color'].upper()}\n"
            f"Position: {best['position']}\n"
            f"Size: {best['area']} px\n"
            f"Cubes in view: {len(cubes)}")

    def update_direction(self, text):
        self.direction_label.setText(text)

    def check_status(self):
        alive = (time.monotonic() - self.last_sensor_time) < 1.0
        self.status_label.setText('CONNECTED' if alive else 'NO DATA')
        color = 'green' if alive else 'red'
        self.status_label.setStyleSheet(
            f'font-size: 20px; font-weight: bold; color: {color};')

    KEYS = {
        Qt.Key_W: (1.0, 0.0), Qt.Key_Up: (1.0, 0.0),
        Qt.Key_S: (-1.0, 0.0), Qt.Key_Down: (-1.0, 0.0),
        Qt.Key_A: (0.0, 1.0), Qt.Key_Left: (0.0, 1.0),
        Qt.Key_D: (0.0, -1.0), Qt.Key_Right: (0.0, -1.0),
        Qt.Key_Space: (0.0, 0.0),
    }

    def keyPressEvent(self, event):
        move = self.KEYS.get(event.key())
        if move is not None:
            self.cmd_worker.set_command(*move)
        else:
            super().keyPressEvent(event)

    def changeEvent(self, event):
        worker = getattr(self, 'cmd_worker', None)
        if (worker is not None and event.type() == QEvent.ActivationChange
                and not self.isActiveWindow()):
            worker.set_command(0.0, 0.0)          # safety: stop if window loses focus
        super().changeEvent(event)

    def closeEvent(self, event):
        for worker in (self.cam_worker, self.sensor_worker, self.dir_worker,
                       self.cmd_worker, self.det_worker):
            worker.stop()
        event.accept()


def main(args=None):
    rclpy.init(args=args)
    signal.signal(signal.SIGINT, signal.SIG_DFL)
    app = QApplication(sys.argv)
    window = MainWindow()
    window.resize(1000, 560)
    window.show()
    code = app.exec_()
    if rclpy.ok():
        rclpy.shutdown()
    sys.exit(code)


if __name__ == '__main__':
    main()
