"""Control tab: finger sliders, grasp presets, demo sequence, servo power.

Every finger has two degrees of freedom (two servos):
    base    base joint (MCP)                  0 = stretched, 1 = fully bent
    distal  middle + tip joint (thumb: IP)    0 = stretched, 1 = fully bent
"""

import math

from python_qt_binding.QtCore import Qt, QTimer
from python_qt_binding.QtWidgets import (
    QCheckBox, QDoubleSpinBox, QGridLayout, QGroupBox, QHBoxLayout, QLabel, QProgressBar,
    QPushButton, QSlider, QVBoxLayout, QWidget)

from .ros_node import BASE_JOINTS, DISTAL_JOINTS, FINGERS

THUMB_ROTATION_JOINT = 'thumb_rotation_joint'
THUMB_ROTATION_RANGE_DEG = (-30.0, 105.0)
THUMB_ROTATION_CAD_DEG = 16.4

# name: (base closure, distal closure (thumb, index, middle, ring, little),
#        thumb rotation [deg])
# Thumb rotation: passive joint (set by hand on the real hand), 0 = thumb in
# the palm plane, positive = towards the palm side. The values were fitted to
# the URDF model and may need tuning on the real hand.
PRESETS = {
    'Open hand': ([0.0] * 5, [0.0] * 5, THUMB_ROTATION_CAD_DEG),
    'Fist': ([0.1, 1.0, 1.0, 1.0, 1.0], [0.1, 1.0, 1.0, 1.0, 1.0], 90.0),
    'Pinch': ([0.0, 0.65, 0.0, 0.0, 0.0], [0.0, 0.65, 0.0, 0.0, 0.0], 87.5),
    'Tripod': ([0.0, 0.65, 0.65, 0.0, 0.0], [0.0, 0.65, 0.65, 0.0, 0.0], 97.5),
    'Cylinder grasp': ([0.2, 0.6, 0.6, 0.6, 0.6], [0.2, 0.6, 0.6, 0.6, 0.6], 45.0),
    'Hook': ([0.0] * 5, [0.0, 1.0, 1.0, 1.0, 1.0], THUMB_ROTATION_CAD_DEG),
    'Table top': ([0.0, 1.0, 1.0, 1.0, 1.0], [0.0] * 5, THUMB_ROTATION_CAD_DEG),
    'Point': ([0.1, 0.0, 1.0, 1.0, 1.0], [0.1, 0.0, 1.0, 1.0, 1.0], 90.0),
    'Peace': ([0.4, 0.0, 0.0, 1.0, 1.0], [0.4, 0.0, 0.0, 1.0, 1.0], 90.0),
    'Thumbs up': ([0.0, 1.0, 1.0, 1.0, 1.0], [0.0, 1.0, 1.0, 1.0, 1.0], THUMB_ROTATION_CAD_DEG),
}
DEMO_SEQUENCE = ['Open hand', 'Fist', 'Open hand', 'Table top', 'Hook', 'Open hand', 'Pinch',
                 'Tripod', 'Cylinder grasp', 'Open hand', 'Point', 'Peace', 'Thumbs up',
                 'Open hand']


def _slider_spin(lo, hi, suffix):
    slider = QSlider(Qt.Horizontal)
    slider.setRange(int(lo * 10), int(hi * 10))
    spin = QDoubleSpinBox()
    spin.setRange(lo, hi)
    spin.setDecimals(1)
    spin.setSuffix(suffix)
    return slider, spin


class ControlTab(QWidget):

    def __init__(self, node, parent=None):
        super().__init__(parent)
        self.node = node
        self.dirty = False
        self.sequence = None
        self.synced = False  # sliders take over the actual pose once at startup

        layout = QHBoxLayout(self)
        layout.addWidget(self._build_finger_box(), 3)
        right = QVBoxLayout()
        right.addWidget(self._build_preset_box())
        right.addWidget(self._build_sequence_box())
        right.addWidget(self._build_hardware_box())
        right.addStretch(1)
        layout.addLayout(right, 2)

        self.send_timer = QTimer(self)
        self.send_timer.timeout.connect(self._send_if_dirty)
        self.send_timer.start(40)  # max. 25 commands/s
        self.seq_timer = QTimer(self)
        self.seq_timer.timeout.connect(self._sequence_step)

    # ------------------------------------------------------------- layout
    def _build_finger_box(self):
        box = QGroupBox('Finger closure (0 % = stretched, 100 % = fully bent)')
        grid = QGridLayout(box)
        titles = ['Finger', 'Base joint', '', 'Middle + tip joint', '', 'Actual base / distal',
                  'Joint angles']
        for col, title in enumerate(titles):
            grid.addWidget(QLabel(f'<b>{title}</b>'), 0, col)
        # self.widgets[kind][finger] = (slider, spin), kind 0 = base, 1 = distal
        self.widgets = [[], []]
        self.bars = [[], []]
        self.angle_labels = []
        for row, finger in enumerate(FINGERS, start=1):
            grid.addWidget(QLabel(finger.capitalize()), row, 0)
            for kind in (0, 1):
                slider, spin = _slider_spin(0.0, 100.0, ' %')
                slider.valueChanged.connect(
                    lambda v, f=row - 1, k=kind: self._finger_slider(f, k, v / 10.0))
                spin.valueChanged.connect(
                    lambda v, f=row - 1, k=kind: self._finger_slider(f, k, v))
                grid.addWidget(slider, row, 1 + 2 * kind)
                grid.addWidget(spin, row, 2 + 2 * kind)
                self.widgets[kind].append((slider, spin))
            bars = QVBoxLayout()
            bars.setSpacing(1)
            for kind in (0, 1):
                bar = QProgressBar()
                bar.setRange(0, 1000)
                bar.setFormat(('base' if kind == 0 else 'distal') + ' %p %')
                bar.setMaximumHeight(14)
                bars.addWidget(bar)
                self.bars[kind].append(bar)
            grid.addLayout(bars, row, 5)
            angle = QLabel('-')
            angle.setMinimumWidth(110)
            grid.addWidget(angle, row, 6)
            self.angle_labels.append(angle)

        row = len(FINGERS) + 1
        grid.addWidget(QLabel('Thumb rotation\n(passive joint)'), row, 0)
        self.thumb_slider, self.thumb_spin = _slider_spin(*THUMB_ROTATION_RANGE_DEG, ' deg')
        self.thumb_slider.valueChanged.connect(lambda v: self._thumb_changed(v / 10.0))
        self.thumb_spin.valueChanged.connect(self._thumb_changed)
        self.thumb_actual = QLabel('-')
        grid.addWidget(self.thumb_slider, row, 1, 1, 3)
        grid.addWidget(self.thumb_spin, row, 4)
        grid.addWidget(self.thumb_actual, row, 6)
        self._set_thumb_rotation(THUMB_ROTATION_CAD_DEG)

        row += 1
        self.together_check = QCheckBox('Move base and middle + tip joint together')
        self.together_check.setChecked(False)
        grid.addWidget(self.together_check, row, 0, 1, 4)
        row += 1
        self.live_check = QCheckBox('Send continuously while moving the sliders')
        self.live_check.setChecked(True)
        send_btn = QPushButton('Send command')
        send_btn.clicked.connect(self._send_now)
        grid.addWidget(self.live_check, row, 0, 1, 4)
        grid.addWidget(send_btn, row, 4, 1, 2)
        grid.setColumnStretch(1, 3)
        grid.setColumnStretch(3, 3)
        grid.setColumnStretch(5, 2)
        grid.setRowStretch(row + 1, 1)  # keep the rows together at the top
        return box

    def _build_preset_box(self):
        box = QGroupBox('Grasp presets')
        grid = QGridLayout(box)
        for i, name in enumerate(PRESETS):
            btn = QPushButton(name)
            btn.clicked.connect(lambda _, n=name: self.apply_preset(n))
            grid.addWidget(btn, i // 2, i % 2)
        return box

    def _build_sequence_box(self):
        box = QGroupBox('Motion sequence')
        lay = QGridLayout(box)
        self.play_btn = QPushButton('Play demo sequence')
        self.play_btn.setCheckable(True)
        self.play_btn.toggled.connect(self._toggle_sequence)
        self.step_spin = QDoubleSpinBox()
        self.step_spin.setRange(0.3, 10.0)
        self.step_spin.setValue(1.5)
        self.step_spin.setSuffix(' s / step')
        self.seq_label = QLabel(' -> '.join(DEMO_SEQUENCE))
        self.seq_label.setWordWrap(True)
        lay.addWidget(self.play_btn, 0, 0)
        lay.addWidget(self.step_spin, 0, 1)
        lay.addWidget(self.seq_label, 1, 0, 1, 2)
        return box

    def _build_hardware_box(self):
        box = QGroupBox('Hardware')
        lay = QGridLayout(box)
        enable = QPushButton('Enable servos')
        disable = QPushButton('Disable servos (limp)')
        home = QPushButton('Open all fingers')
        enable.clicked.connect(lambda: self._call(self.node.call_enable(True)))
        disable.clicked.connect(lambda: self._call(self.node.call_enable(False)))
        home.clicked.connect(self._home)
        self.status_label = QLabel('waiting for robothand_interface ...')
        self.status_label.setWordWrap(True)
        lay.addWidget(enable, 0, 0)
        lay.addWidget(disable, 0, 1)
        lay.addWidget(home, 1, 0, 1, 2)
        lay.addWidget(self.status_label, 2, 0, 1, 2)
        return box

    # ------------------------------------------------------------- slots
    def _finger_slider(self, finger, kind, percent):
        self._set_value(kind, finger, percent / 100.0)
        if self.together_check.isChecked():
            self._set_value(1 - kind, finger, percent / 100.0)
        self._mark_dirty()

    def _thumb_changed(self, deg):
        self._set_thumb_rotation(deg)
        self._mark_dirty()

    def _mark_dirty(self):
        if self.live_check.isChecked():
            self.dirty = True

    def _send_if_dirty(self):
        if self.dirty:
            self._send_now()

    def _send_now(self):
        self.dirty = False
        base, distal = self.closures()
        self.node.send_closures(base, distal)
        self.node.send_joints([THUMB_ROTATION_JOINT], [math.radians(self.thumb_spin.value())])

    def _call(self, ok):
        if not ok:
            self.status_label.setText('<font color="red">robothand_interface service not '
                                      'available</font>')

    def _home(self):
        self._set_closures([0.0] * len(FINGERS), [0.0] * len(FINGERS))
        self._call(self.node.call_trigger(self.node.home_cli))

    # ------------------------------------------------------------- values
    def closures(self):
        return ([spin.value() / 100.0 for _, spin in self.widgets[0]],
                [spin.value() / 100.0 for _, spin in self.widgets[1]])

    def _set_value(self, kind, finger, closure):
        slider, spin = self.widgets[kind][finger]
        for w in (slider, spin):
            w.blockSignals(True)
        spin.setValue(100.0 * closure)
        slider.setValue(int(round(1000 * closure)))
        for w in (slider, spin):
            w.blockSignals(False)

    def _set_closures(self, base, distal):
        for f, (b, d) in enumerate(zip(base, distal)):
            self._set_value(0, f, b)
            self._set_value(1, f, d)

    def _set_thumb_rotation(self, deg):
        for w in (self.thumb_slider, self.thumb_spin):
            w.blockSignals(True)
        self.thumb_spin.setValue(deg)
        self.thumb_slider.setValue(int(round(deg * 10)))
        for w in (self.thumb_slider, self.thumb_spin):
            w.blockSignals(False)

    def apply_preset(self, name):
        base, distal, rotation = PRESETS[name]
        self._set_closures(base, distal)
        self._set_thumb_rotation(rotation)
        self._send_now()

    # ------------------------------------------------------------- sequence
    def _toggle_sequence(self, running):
        if running:
            self.play_btn.setText('Stop sequence')
            base, distal = self.closures()
            self.sequence = {'from': (base, distal, self.thumb_spin.value()), 'index': 0, 't': 0.0}
            self.seq_timer.start(40)
        else:
            self.play_btn.setText('Play demo sequence')
            self.seq_timer.stop()
            self.sequence = None
            self.seq_label.setText(' -> '.join(DEMO_SEQUENCE))

    def _sequence_step(self):
        seq = self.sequence
        if seq is None:
            return
        duration = self.step_spin.value()
        seq['t'] += 0.04
        target_name = DEMO_SEQUENCE[seq['index']]
        target = PRESETS[target_name]
        s = min(seq['t'] / duration, 1.0)
        w = 0.5 - 0.5 * math.cos(math.pi * s)  # smooth start / stop
        b0, d0, r0 = seq['from']
        base = [a + w * (b - a) for a, b in zip(b0, target[0])]
        distal = [a + w * (b - a) for a, b in zip(d0, target[1])]
        rotation = r0 + w * (target[2] - r0)
        self._set_closures(base, distal)
        self._set_thumb_rotation(rotation)
        self._send_now()
        self.seq_label.setText(f'step {seq["index"] + 1}/{len(DEMO_SEQUENCE)}: <b>{target_name}</b>')
        if s >= 1.0:
            seq['from'] = target
            seq['t'] = 0.0
            seq['index'] = (seq['index'] + 1) % len(DEMO_SEQUENCE)

    # ------------------------------------------------------------- feedback
    def update_view(self):
        state, age = self.node.latest_state()
        joints = self.node.snapshot_joints()
        for i in range(len(FINGERS)):
            qb, qd = joints.get(BASE_JOINTS[i]), joints.get(DISTAL_JOINTS[i])
            self.angle_labels[i].setText(
                '-' if qb is None or qd is None
                else f'{math.degrees(qb):5.1f} / {math.degrees(qd):5.1f} deg')
        q = joints.get(THUMB_ROTATION_JOINT)
        self.thumb_actual.setText('-' if q is None else f'{math.degrees(q):6.1f} deg')

        if state is None or age > 1.0:
            self.status_label.setText('<font color="#c07000">robothand_interface not running '
                                      '(no robothand/state)</font>')
            for bar in self.bars[0] + self.bars[1]:
                bar.setValue(0)
            return
        for kind, values in enumerate((state.base_closure, state.distal_closure)):
            for bar, c in zip(self.bars[kind], values):
                bar.setValue(int(round(1000 * c)))
        n = len(FINGERS)
        if (not self.synced and state.connected and len(state.base_closure) == n
                and len(state.distal_closure) == n):
            # start from the current pose, so moving one slider does not move
            # the other fingers
            self._set_closures(state.base_closure, state.distal_closure)
            if q is not None:
                self._set_thumb_rotation(math.degrees(q))
            self.synced = True
        conn = '<font color="green">connected</font>' if state.connected \
            else '<font color="red">not connected</font>'
        power = 'enabled' if state.servos_enabled else 'disabled (limp)'
        fw = state.firmware or '-'
        servos = ', '.join(f'{a:.0f}' for a in state.servo_angles_deg)
        self.status_label.setText(f'Board: {conn}<br>Firmware: {fw}<br>Servos: {power}<br>'
                                  f'Servo angles: {servos}')
