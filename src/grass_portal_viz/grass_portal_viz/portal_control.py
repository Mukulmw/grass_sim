"""Small control window for portal_demo: play / pause, step to the next plant or station, restart, speed.

It only publishes commands on /portal_demo/command (std_msgs/String) and shows /portal_demo/status, so the
same commands also work without it, e.g.
    ros2 topic pub --once /portal_demo/command std_msgs/msg/String "{data: next_station}"
"""

import json
import signal
import sys

import rclpy
from python_qt_binding.QtCore import Qt, QTimer
from python_qt_binding.QtWidgets import (QApplication, QHBoxLayout, QLabel, QPushButton, QSlider,
                                         QVBoxLayout, QWidget)
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import String

SPEED_STEPS = 4     # slider positions per doubling of the speed; range 0.25x ... 4x


class ControlNode(Node):

    def __init__(self):
        super().__init__('portal_control')
        self.pub = self.create_publisher(String, 'portal_demo/command', 10)
        self.status = None
        self.create_subscription(String, 'portal_demo/status', self._on_status, 10)

    def send(self, cmd):
        self.pub.publish(String(data=cmd))

    def _on_status(self, msg):
        self.status = json.loads(msg.data)


class ControlWindow(QWidget):

    def __init__(self, node):
        super().__init__()
        self.node = node
        self.setWindowTitle('GRASS portal demo')
        self.setWindowFlags(self.windowFlags() | Qt.WindowStaysOnTopHint)
        layout = QVBoxLayout(self)

        self.state = QLabel('waiting for portal_demo ...')
        self.text = QLabel('')
        self.text.setWordWrap(True)
        layout.addWidget(self.state)
        layout.addWidget(self.text)

        buttons = QHBoxLayout()
        self.play = QPushButton('Play')
        self.play.clicked.connect(lambda: node.send('toggle'))
        buttons.addWidget(self.play)
        for label, cmd in (('Next plant', 'next_plant'), ('Next station', 'next_station'),
                           ('Restart', 'restart')):
            button = QPushButton(label)
            button.clicked.connect(lambda _=False, c=cmd: node.send(c))
            buttons.addWidget(button)
        layout.addLayout(buttons)

        speed = QHBoxLayout()
        self.slider = QSlider(Qt.Horizontal)
        self.slider.setRange(-2 * SPEED_STEPS, 2 * SPEED_STEPS)
        self.slider.setValue(0)
        self.slider.valueChanged.connect(self._on_speed)
        self.speed_label = QLabel('1.00x')
        speed.addWidget(QLabel('Speed'))
        speed.addWidget(self.slider)
        speed.addWidget(self.speed_label)
        layout.addLayout(speed)

        hint = QLabel('Click to go: choose "Publish Point" in the RViz toolbar, then click a plant. '
                      'Play continues the demo from there.')
        hint.setWordWrap(True)
        layout.addWidget(hint)
        self.resize(460, 170)
        screen = QApplication.primaryScreen().availableGeometry()    # bottom right, over the 3D view
        self.move(screen.right() - 480, screen.bottom() - 220)

        self.timer = QTimer()
        self.timer.timeout.connect(self._refresh)
        self.timer.start(100)

    def _on_speed(self, value):
        factor = 2.0 ** (value / SPEED_STEPS)
        self.speed_label.setText(f'{factor:.2f}x')
        self.node.send(f'speed {factor:.4f}')

    def _refresh(self):
        st = self.node.status
        if not st:
            return
        self.play.setText('Pause' if st['playing'] else 'Play')
        mode = 'clicked plant' if st['mode'] == 'click' else f"demo, loop {st['loop']}"
        self.state.setText(f"{'Playing' if st['playing'] else 'Paused'} ({mode}), speed {st['speed']:.2f}x")
        self.text.setText(st['text'])


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = ControlNode()
    app = QApplication(sys.argv)
    window = ControlWindow(node)
    window.show()
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    spin = QTimer()
    spin.timeout.connect(lambda: executor.spin_once(timeout_sec=0))
    spin.start(20)
    signal.signal(signal.SIGINT, lambda *_: app.quit())       # Ctrl-C (also sent twice by launch)
    app.exec_()
    executor.shutdown()
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
