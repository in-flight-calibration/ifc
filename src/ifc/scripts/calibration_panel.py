#!/usr/bin/env python3
import math
import signal
import sys
from collections import deque
from datetime import datetime, timezone

import rclpy
from ifc_msgs.msg import CalibrationResults, CameraInfo, Status, StreamInfo
from PyQt5.QtCore import Qt, QTimer
from PyQt5.QtGui import QFont
from PyQt5.QtWidgets import QApplication, QFormLayout, QGroupBox, QLabel, QVBoxLayout, QWidget
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions

STAGES = {
    CameraInfo.STAGE_INITIAL_INVALID: 'INITIAL (INVALID)',
    CameraInfo.STAGE_INITIAL_GUESS: 'INITIAL GUESS',
    CameraInfo.STAGE_ROUGH_ESTIMATION: 'ROUGH ESTIMATION',
    CameraInfo.STAGE_FINE_ESTIMATION: 'FINE ESTIMATION',
    CameraInfo.STAGE_GROUNDTRUTH: 'GROUND TRUTH',
}

DEG = 180.0 / math.pi


def roll_pitch_yaw(x, y, z, w):
    roll = math.atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y))
    pitch = math.asin(max(-1.0, min(1.0, 2.0 * (w * y - z * x))))
    yaw = math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
    return roll, pitch, yaw


def with_sd(value, sd, fmt, unit=''):
    if math.isnan(value):
        return '—'

    return f'{value:{fmt}} ± {sd:{fmt.lstrip("+")}}{unit}'


def status(message):
    return 'VALID' if message.status.value == Status.VALID else 'INVALID'


def nanoseconds(stamp):
    return stamp.sec * 1_000_000_000 + stamp.nanosec


def clock(stamp):
    ns = nanoseconds(stamp)

    if ns == 0:
        return '—'

    return datetime.fromtimestamp(ns * 1e-9, timezone.utc).strftime('%Y-%m-%d %H:%M:%S.%f')[:-3]


def last_update(stamp, now):
    if nanoseconds(stamp) == 0:
        return '—'

    return f'{clock(stamp)[11:]} ({(nanoseconds(now) - nanoseconds(stamp)) * 1e-9:.1f} s ago)'


def groups(results):
    delay = results.delay
    camera = results.camera_info
    now = results.header.stamp
    fx = camera.focal_length[0]
    fov = 2.0 * math.atan(1.0 / fx) if fx > 0 else math.nan
    fov_sd = 2.0 * camera.focal_length_sd[0] / (1.0 + fx * fx)
    roll, pitch, yaw = roll_pitch_yaw(*camera.rotation)
    quaternion = '—' if math.isnan(camera.rotation[3]) else ', '.join(f'{q:+.4f}' for q in camera.rotation)
    return {
        'Time': {
            'Simulation': clock(now),
        },
        'Delay': {
            'Status': status(delay),
            'Delay': with_sd(delay.delay * 1e-6, delay.delay_sd * 1e-6, '+.2f', ' ms'),
            'Last update': last_update(delay.header.stamp, now),
        },
        'Camera': {
            'Status': status(camera),
            'Stage': STAGES.get(camera.stage, str(camera.stage)),
            'Last update': last_update(camera.header.stamp, now),
        },
        'Rotation': {
            'Roll': with_sd(roll * DEG, camera.rotation_sd[0] * DEG, '+.2f', '°'),
            'Pitch': with_sd(pitch * DEG, camera.rotation_sd[1] * DEG, '+.2f', '°'),
            'Yaw': with_sd(yaw * DEG, camera.rotation_sd[2] * DEG, '+.2f', '°'),
            'Quaternion (x, y, z, w)': quaternion,
        },
        'Focal length': {
            'FOV': with_sd(fov * DEG, fov_sd * DEG, '.2f', '°'),
            'fx': with_sd(fx, camera.focal_length_sd[0], '.4f'),
            'fy': with_sd(camera.focal_length[1], camera.focal_length_sd[1], '.4f'),
        },
        'Principal point': {
            'cx': with_sd(camera.principal_point[0], camera.principal_point_sd[0], '+.4f'),
            'cy': with_sd(camera.principal_point[1], camera.principal_point_sd[1], '+.4f'),
        },
        'Distortion': {
            'λ': with_sd(camera.distortion, camera.distortion_sd, '+.4f'),
        },
    }


class Stream:
    FRAMES = 30

    def __init__(self):
        self._stamps = deque(maxlen=self.FRAMES)

    def values(self, info):
        if info.reset:
            self._stamps.clear()

        self._stamps.append(nanoseconds(info.regularized_timestamp))
        span = (self._stamps[-1] - self._stamps[0]) * 1e-9
        fps = f'{(len(self._stamps) - 1) / span:.2f}' if span > 0 else '—'
        return {
            'FPS': fps,
            'Size': f'{info.size[0]} × {info.size[1]} px',
        }


class Group(QGroupBox):
    def __init__(self, title, labels):
        super().__init__(title)
        layout = QFormLayout(self)
        layout.setVerticalSpacing(12)
        layout.setFieldGrowthPolicy(QFormLayout.AllNonFixedFieldsGrow)
        font = QFont('monospace')
        font.setStyleHint(QFont.Monospace)
        self._values = {}

        for label in labels:
            value = QLabel('—')
            value.setFont(font)
            value.setAlignment(Qt.AlignRight | Qt.AlignVCenter)
            layout.addRow(label, value)
            self._values[label] = value

    def show_values(self, values):
        for label, text in values.items():
            self._values[label].setText(text)


class Panel(QWidget):
    GROUPS = ['Time', 'Stream', 'Delay', 'Camera', 'Rotation', 'Focal length', 'Principal point', 'Distortion']

    def __init__(self):
        super().__init__()
        self.setWindowTitle('Calibration')
        empty = groups(CalibrationResults()) | {'Stream': ['FPS', 'Size']}
        self._stream = Stream()
        self._groups = {}
        layout = QVBoxLayout(self)

        for title in self.GROUPS:
            self._groups[title] = Group(title, empty[title])
            layout.addWidget(self._groups[title])

    def show_stream(self, info):
        self._groups['Stream'].show_values(self._stream.values(info))

    def show_results(self, results):
        for title, values in groups(results).items():
            self._groups[title].show_values(values)


def main():
    rclpy.init(args=sys.argv, signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGINT, signal.SIG_DFL)
    signal.signal(signal.SIGTERM, signal.SIG_DFL)
    node = Node('calibration_panel')
    topic = node.declare_parameter('calibration_manager.topic', '/calibration_manager/calibration_results').value
    stream_topic = node.declare_parameter('stream_telemetry.stream_info_topic', '/stream_telemetry/stream_info').value

    app = QApplication(sys.argv)
    panel = Panel()
    node.create_subscription(CalibrationResults, topic, panel.show_results, 10)
    node.create_subscription(StreamInfo, stream_topic, panel.show_stream, 10)
    panel.show()

    spin = QTimer()
    spin.timeout.connect(lambda: rclpy.spin_once(node, timeout_sec=0.0))
    spin.start(50)

    code = app.exec_()
    node.destroy_node()
    rclpy.try_shutdown()
    sys.exit(code)


if __name__ == '__main__':
    main()
