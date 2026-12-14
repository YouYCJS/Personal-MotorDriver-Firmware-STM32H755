"""PyQt real-time monitor + controller for DAPP — STM32 판 (포트 하나).

원본(ESP32)은 스트림 포트(TinyUSB 4Mbps)와 콘솔 포트(115200) 두 개를 썼다.
STM32(NUCLEO-H755ZI-Q)는 ST-LINK 가상 COM 하나뿐이라, 콘솔 명령 · 응답도
MSG_CONSOLE_CMD(0x50) · MSG_CONSOLE_TEXT(0x51) 프레임으로 같은 포트에 싣는다.
포트 목록의 "SIM (가짜 보드)" 를 고르면 보드 없이 시험할 수 있다(fake_board.py).
"""

from __future__ import annotations

import argparse
import queue
import sys
import time
import pickle
from datetime import datetime
from collections import deque
from dataclasses import dataclass
from typing import Callable, Optional

try:
    import numpy as np
    import pyqtgraph as pg
    import serial
    from serial.tools import list_ports
    from PyQt6 import QtCore, QtWidgets
except ImportError as exc:  # pragma: no cover - runtime dependency guard
    raise SystemExit(
        "Missing Python dependency. Install with: "
        "pip install -r UI_python/requirements.txt"
    ) from exc

from Viewer_sub_para_UI import Ui_SubWindow
from protocol import FrameParser, MessageType, build_frame, parse_ack_payload, parse_nak_payload
from fake_board import SIM_PORT_NAME, FakeBoardSerial

# Python-side resolver calculation is disabled.
# ESP firmware now publishes resolver estimates directly for comparison plotting.
# from Resolver import Resolver, ResolverParam

SAMPLE_PERIOD_S = 200e-6
DAPP_STREAM_BATCH = 16
RESOLVER_STREAM_DECIM = 4
STREAM_FIELD_COUNT = 6
STREAM_DTYPE = np.dtype("<f4")
SAMPLE_SIZE = STREAM_DTYPE.itemsize * STREAM_FIELD_COUNT
EXPECTED_STREAM_PAYLOAD_LEN = DAPP_STREAM_BATCH * SAMPLE_SIZE
ADC_FIELD_COUNT = 4
ADC_DTYPE = np.dtype("<f4")
ADC_SAMPLE_SIZE = ADC_DTYPE.itemsize * ADC_FIELD_COUNT
ADC_BATCH_SIZE = DAPP_STREAM_BATCH * ADC_SAMPLE_SIZE
RESOLVER_FIELD_COUNT = 2
RESOLVER_DTYPE = np.dtype("<f4")
RESOLVER_SAMPLE_SIZE = RESOLVER_DTYPE.itemsize * RESOLVER_FIELD_COUNT
ADC_SAMPLE_PERIOD_S = SAMPLE_PERIOD_S
RESOLVER_SAMPLE_PERIOD_S = SAMPLE_PERIOD_S * RESOLVER_STREAM_DECIM
DEFAULT_BAUD = 4000000  # 스트림 약 230kB/s → 115200 으로는 부족. 가상 COM 실제 최고 속도는 보드에서 확인 필요
DEFAULT_WINDOW_S = 1.0
DEFAULT_REFRESH_MS = 33
SERIAL_TIMEOUT_S = 0.02
CONSOLE_TIMEOUT_S = 0.05
CONSOLE_MAX_LINE_LEN = 220
STREAM_POS_IDX = 0
STREAM_VEL_IDX = 1
STREAM_IM0_IDX = 2
STREAM_IM1_IDX = 3
STREAM_IS0_IDX = 4
STREAM_IS1_IDX = 5
RESOLVER_SOURCE_OPTIONS = [
    ("ADC", 1),
    ("Model", 0),
]


@dataclass(frozen=True)
class ParamBinding:
    widget_name: str
    param_name: str
    transform: Callable[[float], float] | None = None
    decimals: int = 6


PARAM_BINDINGS = [
    ParamBinding("Cmd_pos_doubleSpinBox", "cmd_pos"),
    ParamBinding("Cmd_vel_doubleSpinBox", "cmd_vel"),
    ParamBinding("P_pos_doubleSpinBox", "P_pos"),
    ParamBinding("P_vel_doubleSpinBox", "P_vel"),
    ParamBinding("I_pos_doubleSpinBox", "I_pos"),
    ParamBinding("I_vel_doubleSpinBox", "I_vel"),
    ParamBinding("F_ext_doubleSpinBox", "f_ext"),
    ParamBinding("V_bat_doubleSpinBox", "V_Bat"),
    ParamBinding("dt_doubleSpinBox", "dt", transform=lambda value: value * 1e-6, decimals=9),
    ParamBinding("Mass_doubleSpinBox", "mass"),
    ParamBinding("Fric_doubleSpinBox", "fric"),
    ParamBinding("Sprn_doubleSpinBox", "sprn"),
    ParamBinding("L_stator_doubleSpinBox", "l_stator"),
    ParamBinding("L_mover_doubleSpinBox", "l_mover"),
    ParamBinding("R_stator_doubleSpinBox", "r_stator"),
    ParamBinding("R_mover_doubleSpinBox", "r_mover"),
    ParamBinding("i_amp_s_doubleSpinBox", "i_amp_s"),
    ParamBinding("i_amp_m_doubleSpinBox", "i_amp_m"),
    ParamBinding("frequency_s_doubleSpinBox", "freq_s"),
    ParamBinding("frequency_m_doubleSpinBox", "freq_m"),
    ParamBinding("gamma_doubleSpinBox", "gamma_"),
    ParamBinding("th_s_doubleSpinBox", "HB_th_s", decimals=9),
    ParamBinding("th_m_doubleSpinBox", "HB_th_m", decimals=9),
]


def format_param_value(value: float, decimals: int) -> str:
    return f"{value:.{decimals}g}"


def build_dap_set_commands(pairs: list[tuple[str, str]]) -> list[str]:
    commands: list[str] = []
    current = "dap_set"

    for key, value in pairs:
        token = f" {key} {value}"
        if len(current) + len(token) > CONSOLE_MAX_LINE_LEN:
            commands.append(current)
            current = f"dap_set {key} {value}"
        else:
            current += token

    if current != "dap_set":
        commands.append(current)

    return commands


class StreamRingBuffer:
    """Fixed-size latest-samples buffer for display only."""

    def __init__(self, capacity: int) -> None:
        self.capacity = max(32, capacity)
        self._data = np.zeros((self.capacity, STREAM_FIELD_COUNT), dtype=np.float32)
        self._write_idx = 0
        self._count = 0

    def clear(self) -> None:
        self._write_idx = 0
        self._count = 0

    @property
    def count(self) -> int:
        return self._count

    def append(self, batch: np.ndarray) -> None:
        if batch.size == 0:
            return

        if batch.ndim != 2 or batch.shape[1] != STREAM_FIELD_COUNT:
            raise ValueError("batch must have shape (N, 6)")

        if batch.shape[0] >= self.capacity:
            batch = batch[-self.capacity :]

        total = batch.shape[0]
        first = min(total, self.capacity - self._write_idx)
        self._data[self._write_idx : self._write_idx + first] = batch[:first]

        remaining = total - first
        if remaining > 0:
            self._data[:remaining] = batch[first:]

        self._write_idx = (self._write_idx + total) % self.capacity
        self._count = min(self._count + total, self.capacity)

    def snapshot(self) -> np.ndarray:
        if self._count == 0:
            return self._data[:0].copy()

        start = (self._write_idx - self._count) % self.capacity
        if start < self._write_idx:
            return self._data[start : self._write_idx].copy()
        if self._write_idx == 0:
            return self._data[start:].copy()
        return np.concatenate((self._data[start:], self._data[: self._write_idx]), axis=0)


class AdcRingBuffer:
    """Fixed-size latest ADC sample buffer for display only."""

    def __init__(self, capacity: int) -> None:
        self.capacity = max(32, capacity)
        self._data = np.zeros((self.capacity, ADC_FIELD_COUNT), dtype=np.float32)
        self._write_idx = 0
        self._count = 0

    def clear(self) -> None:
        self._write_idx = 0
        self._count = 0

    def append(self, batch: np.ndarray) -> None:
        if batch.ndim == 1:
            if batch.shape != (ADC_FIELD_COUNT,):
                raise ValueError("sample must have shape (4,)")
            batch = batch.reshape(1, ADC_FIELD_COUNT)
        elif batch.ndim != 2 or batch.shape[1] != ADC_FIELD_COUNT:
            raise ValueError("batch must have shape (N, 4)")

        if batch.shape[0] >= self.capacity:
            batch = batch[-self.capacity :]

        total = batch.shape[0]
        first = min(total, self.capacity - self._write_idx)
        self._data[self._write_idx : self._write_idx + first] = batch[:first]

        remaining = total - first
        if remaining > 0:
            self._data[:remaining] = batch[first:]

        self._write_idx = (self._write_idx + total) % self.capacity
        self._count = min(self._count + total, self.capacity)

    def snapshot(self) -> np.ndarray:
        if self._count == 0:
            return self._data[:0].copy()
        start = (self._write_idx - self._count) % self.capacity
        if start < self._write_idx:
            return self._data[start : self._write_idx].copy()
        if self._write_idx == 0:
            return self._data[start:].copy()
        return np.concatenate((self._data[start:], self._data[: self._write_idx]), axis=0)


class ResolverRingBuffer:
    """Fixed-size latest resolver estimate buffer for display only."""

    def __init__(self, capacity: int) -> None:
        self.capacity = max(32, capacity)
        self._data = np.zeros((self.capacity, 2), dtype=np.float32)
        self._write_idx = 0
        self._count = 0

    def clear(self) -> None:
        self._write_idx = 0
        self._count = 0

    def append(self, batch: np.ndarray) -> None:
        if batch.ndim == 1:
            if batch.shape != (2,):
                raise ValueError("sample must have shape (2,)")
            batch = batch.reshape(1, 2)
        elif batch.ndim != 2 or batch.shape[1] != 2:
            raise ValueError("batch must have shape (N, 2)")

        if batch.shape[0] >= self.capacity:
            batch = batch[-self.capacity :]

        total = batch.shape[0]
        first = min(total, self.capacity - self._write_idx)
        self._data[self._write_idx : self._write_idx + first] = batch[:first]

        remaining = total - first
        if remaining > 0:
            self._data[:remaining] = batch[first:]

        self._write_idx = (self._write_idx + total) % self.capacity
        self._count = min(self._count + total, self.capacity)

    def snapshot(self) -> np.ndarray:
        if self._count == 0:
            return self._data[:0].copy()
        start = (self._write_idx - self._count) % self.capacity
        if start < self._write_idx:
            return self._data[start : self._write_idx].copy()
        if self._write_idx == 0:
            return self._data[start:].copy()
        return np.concatenate((self._data[start:], self._data[: self._write_idx]), axis=0)


class ControlWindow(QtWidgets.QMainWindow):
    """파라미터 · 운전 명령 창 (STM32 판: 따로 포트를 열지 않고 본창의 한 포트로 명령을 보냄)."""

    parameters_changed = QtCore.pyqtSignal(object)

    def __init__(self, send_command: Callable[[str], bool]) -> None:
        super().__init__()
        self.ui = Ui_SubWindow()
        self.ui.setupUi(self)
        self.setMinimumWidth(605)  # 파라미터 3열(591)이 들어가는 폭
        self.centralWidget().setMinimumHeight(445)  # 파라미터 판 전체(Apply 버튼까지)가 잘리지 않게
        self._update_parameter_panel_geometry()
        self.setWindowTitle("Motor Parameter / Run (STM32, one port)")
        self._send_command = send_command
        self.last_applied: Optional[dict[str, str]] = None
        self._install_toolbar()
        self._install_log_dock()
        self._install_run_dock()
        self.ui.apply_pushButton.clicked.connect(self.apply_parameters)
        self.statusBar().showMessage("본창에서 포트(또는 SIM)를 연결하면 명령을 보낼 수 있습니다.")

    # ---- 화면 ----
    def _install_toolbar(self) -> None:
        toolbar = QtWidgets.QToolBar("Control")
        toolbar.setMovable(False)
        self.addToolBar(QtCore.Qt.ToolBarArea.TopToolBarArea, toolbar)

        toolbar.addWidget(QtWidgets.QLabel("Resolver I"))
        self.resolver_source_combo = QtWidgets.QComboBox()
        for label, value in RESOLVER_SOURCE_OPTIONS:
            self.resolver_source_combo.addItem(label, value)
        self.resolver_source_combo.setCurrentIndex(0)
        self.resolver_source_combo.setMinimumWidth(90)
        toolbar.addWidget(self.resolver_source_combo)
        toolbar.addSeparator()

        for text, command in (
            ("Save NVS", "dap_save *"),
            ("Show NVS", "dap_saved *"),
            ("Measure Resistance", "cal_resistance"),
            ("Restart", "restart"),
        ):
            button = QtWidgets.QPushButton(text)
            button.clicked.connect(lambda _=False, c=command: self.send(c))
            toolbar.addWidget(button)

        # 출력 허가 줄은 둘째 줄에 (첫 줄이 길어 상태 표시가 밀려나지 않게)
        self.addToolBarBreak(QtCore.Qt.ToolBarArea.TopToolBarArea)
        toolbar = QtWidgets.QToolBar("Output")
        toolbar.setMovable(False)
        self.addToolBar(QtCore.Qt.ToolBarArea.TopToolBarArea, toolbar)
        self.arm_button = QtWidgets.QPushButton("시작 (ARM)")
        self.arm_button.setToolTip("출력 허가. 이걸 눌러야 운전 명령이 PWM 을 낼 수 있음")
        self.arm_button.setStyleSheet("font-weight: 700; color: white; background: #2e7d32;")
        self.arm_button.clicked.connect(lambda: self.send("arm"))
        toolbar.addWidget(self.arm_button)
        self.disarm_button = QtWidgets.QPushButton("정지 (DISARM)")
        self.disarm_button.setToolTip("출력 16개 모두 끄기 (돌던 운전도 멈춤)")
        self.disarm_button.setStyleSheet("font-weight: 700; color: white; background: #c62828;")
        self.disarm_button.clicked.connect(lambda: self.send("disarm"))
        toolbar.addWidget(self.disarm_button)
        self.arm_label = QtWidgets.QLabel()
        self._set_arm_label(None)
        toolbar.addWidget(self.arm_label)

        self.link_label = QtWidgets.QLabel("  연결 안 됨")
        toolbar.addWidget(self.link_label)

    def _set_arm_label(self, armed: Optional[bool], reason: str = "") -> None:
        if armed is None:
            text, style = " 상태 모름 ", "background: #9e9e9e; color: white;"
        elif armed:
            text, style = " 출력 켜짐 (ARMED) ", "background: #2e7d32; color: white;"
        else:
            text, style = " 출력 꺼짐 (DISARMED) ", "background: #616161; color: white;"
        if reason:
            text += f"{reason} "
            if "fault" in reason:
                style = "background: #e65100; color: white;"
        self.arm_label.setText(text)
        self.arm_label.setStyleSheet("font-weight: 700; padding: 2px 6px; " + style)
        self.arm_state = armed

    def _install_log_dock(self) -> None:
        panel = QtWidgets.QWidget()
        layout = QtWidgets.QVBoxLayout(panel)
        layout.setContentsMargins(4, 4, 4, 4)
        self.log_edit = QtWidgets.QPlainTextEdit()
        self.log_edit.setReadOnly(True)
        self.log_edit.setMaximumBlockCount(500)
        layout.addWidget(self.log_edit)

        row = QtWidgets.QHBoxLayout()
        self.command_edit = QtWidgets.QLineEdit()
        self.command_edit.setPlaceholderText("콘솔 명령 직접 입력 (예: dap_get *, help)")
        self.command_edit.returnPressed.connect(self._send_raw_command)
        row.addWidget(self.command_edit, 1)
        send_button = QtWidgets.QPushButton("Send")
        send_button.clicked.connect(self._send_raw_command)
        row.addWidget(send_button)
        layout.addLayout(row)

        dock = QtWidgets.QDockWidget("Console Log", self)
        dock.setWidget(panel)
        dock.setFeatures(QtWidgets.QDockWidget.DockWidgetFeature.DockWidgetMovable)
        self.addDockWidget(QtCore.Qt.DockWidgetArea.BottomDockWidgetArea, dock)
        self.log_dock = dock

    @staticmethod
    def _spin(lo: float, hi: float, value: float, decimals: int = 3, step: float = 0.1) -> QtWidgets.QDoubleSpinBox:
        box = QtWidgets.QDoubleSpinBox()
        box.setDecimals(decimals)
        box.setRange(lo, hi)
        box.setSingleStep(step)
        box.setValue(value)
        return box

    @staticmethod
    def _check(checked: bool = True) -> QtWidgets.QCheckBox:
        box = QtWidgets.QCheckBox("Enable")
        box.setChecked(checked)
        return box

    def _start_stop_row(self, start_text: str, start_fn, stop_text: str, stop_command: str) -> QtWidgets.QHBoxLayout:
        row = QtWidgets.QHBoxLayout()
        start = QtWidgets.QPushButton(start_text)
        start.clicked.connect(start_fn)
        stop = QtWidgets.QPushButton(stop_text)
        stop.setStyleSheet("font-weight: 600; color: #c62828;")
        stop.clicked.connect(lambda _=False: self.send(stop_command))
        row.addWidget(start)
        row.addWidget(stop)
        return row

    def _install_run_dock(self) -> None:
        panel = QtWidgets.QWidget()
        layout = QtWidgets.QVBoxLayout(panel)

        # 원본 C++ 뷰어(UI_cpp MainWindow)와 같은 명령 · 같은 인자 순서
        recip = QtWidgets.QGroupBox("Reciprocating Motion")
        form = QtWidgets.QFormLayout(recip)
        self.recip_amp = self._spin(0.0, 1000.0, 0.01, 6, 0.001)
        self.recip_center = self._spin(-1000.0, 1000.0, 0.0, 6, 0.001)
        self.recip_freq = self._spin(0.0, 1000.0, 0.2, 4, 0.1)
        self.recip_wave = QtWidgets.QComboBox()
        self.recip_wave.addItem("Sine", 0)
        self.recip_wave.addItem("Triangle", 1)
        form.addRow("Amplitude [m]", self.recip_amp)
        form.addRow("Center [m]", self.recip_center)
        form.addRow("Frequency [Hz]", self.recip_freq)
        form.addRow("Waveform", self.recip_wave)
        form.addRow(self._start_stop_row("Start Reciprocating", self.start_recip, "Stop Reciprocating", "recip_stop"))
        layout.addWidget(recip)

        charge = QtWidgets.QGroupBox("Charge Mode")
        form = QtWidgets.QFormLayout(charge)
        self.charge_en_a = self._check()
        self.charge_amp_a = self._spin(0.0, 80.0, 5.0)
        self.charge_freq_a = self._spin(0.0, 1000.0, 50.0, 3, 1.0)
        self.charge_en_b = self._check()
        self.charge_amp_b = self._spin(0.0, 80.0, 5.0)
        self.charge_freq_b = self._spin(0.0, 1000.0, 50.0, 3, 1.0)
        self.charge_rect = self._check(False)
        self.charge_ma = self._check(False)
        self.charge_mb = self._check(False)
        form.addRow("Stator A", self.charge_en_a)
        form.addRow("Stator A current [A]", self.charge_amp_a)
        form.addRow("Stator A freq [Hz]", self.charge_freq_a)
        form.addRow("Stator B", self.charge_en_b)
        form.addRow("Stator B current [A]", self.charge_amp_b)
        form.addRow("Stator B freq [Hz]", self.charge_freq_b)
        form.addRow("Mover rectify", self.charge_rect)
        form.addRow("Mover A", self.charge_ma)
        form.addRow("Mover B", self.charge_mb)
        form.addRow(self._start_stop_row("Start Charge", self.start_charge, "Stop Charge", "charge_stop"))
        layout.addWidget(charge)

        dab = QtWidgets.QGroupBox("DAB")
        form = QtWidgets.QFormLayout(dab)
        self.dab_sa = self._check()
        self.dab_sb = self._check()
        self.dab_ma = self._check()
        self.dab_mb = self._check()
        self.dab_amp_s = self._spin(0.0, 80.0, 5.0)
        self.dab_amp_m = self._spin(0.0, 80.0, 5.0)
        self.dab_freq = self._spin(0.0, 1000.0, 50.0, 3, 1.0)
        self.dab_phase = self._spin(-180.0, 180.0, 0.0, 3, 1.0)
        form.addRow("Stator A", self.dab_sa)
        form.addRow("Stator B", self.dab_sb)
        form.addRow("Mover A", self.dab_ma)
        form.addRow("Mover B", self.dab_mb)
        form.addRow("Stator amp [A]", self.dab_amp_s)
        form.addRow("Mover amp [A]", self.dab_amp_m)
        form.addRow("Freq [Hz]", self.dab_freq)
        form.addRow("Phase [deg]", self.dab_phase)
        form.addRow(self._start_stop_row("Start DAB", self.start_dab, "Stop DAB", "dab_stop"))
        layout.addWidget(dab)

        stop_all = QtWidgets.QPushButton("STOP ALL (모든 출력 끄기)")
        stop_all.setMinimumHeight(36)
        stop_all.setStyleSheet("font-weight: 700; color: white; background: #c62828;")
        stop_all.clicked.connect(self.stop_all)
        layout.addWidget(stop_all)
        layout.addStretch(1)

        scroll = QtWidgets.QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setWidget(panel)
        scroll.setHorizontalScrollBarPolicy(QtCore.Qt.ScrollBarPolicy.ScrollBarAlwaysOff)
        scroll.setMinimumWidth(panel.sizeHint().width() + 24)
        dock = QtWidgets.QDockWidget("Run", self)
        dock.setWidget(scroll)
        dock.setFeatures(QtWidgets.QDockWidget.DockWidgetFeature.DockWidgetMovable)
        # 한 창 판: 운전(Run)과 로그를 아래에 탭으로 겹쳐 둠 (위는 파라미터)
        self.addDockWidget(QtCore.Qt.DockWidgetArea.BottomDockWidgetArea, dock)
        self.tabifyDockWidget(self.log_dock, dock)
        dock.raise_()
        self.run_dock = dock

    def _update_parameter_panel_geometry(self) -> None:
        width = max(591, self.centralWidget().width() - 8)
        self.ui.groupBox.setGeometry(QtCore.QRect(0, 10, width, 431))

    def resizeEvent(self, event) -> None:  # pragma: no cover - GUI resize
        super().resizeEvent(event)
        self._update_parameter_panel_geometry()

    # ---- 보내기 ----
    def send(self, command: str) -> bool:
        ok = self._send_command(command)
        if ok:
            self._append_log(f"TX: {command}")
        else:
            self.statusBar().showMessage("먼저 본창에서 포트(또는 SIM)를 연결하세요.")
        return ok

    def _send_raw_command(self) -> None:
        text = self.command_edit.text().strip()
        if text and self.send(text):
            self.command_edit.clear()

    @staticmethod
    def _f(box: QtWidgets.QDoubleSpinBox) -> str:
        return f"{box.value():.3f}"

    @staticmethod
    def _b(box: QtWidgets.QCheckBox) -> str:
        return "1" if box.isChecked() else "0"

    def start_recip(self) -> None:
        amp, freq = self.recip_amp.value(), self.recip_freq.value()
        if amp <= 0.0 or freq <= 0.0:
            self._append_log("Reciprocating motion requires amplitude > 0 and frequency > 0.")
            return
        self.send(f"recip_start {amp:.8g} {freq:.8g} {self.recip_center.value():.8g} {int(self.recip_wave.currentData())}")

    def start_charge(self) -> None:
        self.send(
            "charge_start "
            f"{self._b(self.charge_en_a)} {self._f(self.charge_amp_a)} {self._f(self.charge_freq_a)} "
            f"{self._b(self.charge_en_b)} {self._f(self.charge_amp_b)} {self._f(self.charge_freq_b)} "
            f"{self._b(self.charge_rect)} {self._b(self.charge_ma)} {self._b(self.charge_mb)}"
        )

    def start_dab(self) -> None:
        self.send(
            "dab_start "
            f"{self._b(self.dab_sa)} {self._b(self.dab_sb)} {self._b(self.dab_ma)} {self._b(self.dab_mb)} "
            f"{self._f(self.dab_amp_s)} {self._f(self.dab_amp_m)} {self._f(self.dab_freq)} {self._f(self.dab_phase)}"
        )

    def stop_all(self) -> None:
        # 출력 허가를 거둬 16개 모두 끔 (돌던 운전도 보드가 멈춤)
        self.send("disarm")

    # ---- 본창에서 부름 ----
    def set_link_state(self, connected: bool, port: str) -> None:
        self.link_label.setText(f"  연결됨: {port}" if connected else "  연결 안 됨")
        self._set_arm_label(None)
        if connected:
            self.last_applied = None  # 새로 연결하면 Apply 때 전부 다시 보냄
            QtCore.QTimer.singleShot(300, lambda: self.send("state"))  # 지금 arm 상태 물어봄

    def append_board_text(self, text: str) -> None:
        for line in text.splitlines():
            if line.strip():
                self._append_log(line)
                if line.startswith("STATE "):
                    word, _, reason = line[6:].partition(" ")
                    if word in ("ARMED", "DISARMED"):
                        self._set_arm_label(word == "ARMED", reason.strip())

    def _append_log(self, line: str) -> None:
        self.log_edit.appendPlainText(line)

    def apply_parameters(self) -> None:
        current_values = self._collect_parameter_values()
        changed_pairs: list[tuple[str, str]] = []

        if self.last_applied is None:
            changed_pairs = list(current_values.items())
        else:
            for key, value in current_values.items():
                if self.last_applied.get(key) != value:
                    changed_pairs.append((key, value))

        if not changed_pairs:
            self.statusBar().showMessage("No parameter changes to apply.")
            return

        commands = build_dap_set_commands(changed_pairs)
        for command in commands:
            if not self.send(command):
                return

        self.last_applied = current_values
        self.parameters_changed.emit(self._collect_parameter_floats())
        self.statusBar().showMessage(
            f"Sent {len(changed_pairs)} parameters in {len(commands)} command(s)."
        )

    def _collect_parameter_floats(self) -> dict[str, float]:
        values: dict[str, float] = {}
        for binding in PARAM_BINDINGS:
            widget = getattr(self.ui, binding.widget_name)
            value = float(widget.value())
            if binding.transform is not None:
                value = binding.transform(value)
            values[binding.param_name] = value
        values["resolver_i_src"] = float(self.resolver_source_combo.currentData())
        return values

    def _collect_parameter_values(self) -> dict[str, str]:
        values: dict[str, str] = {}
        numeric_values = self._collect_parameter_floats()
        for binding in PARAM_BINDINGS:
            values[binding.param_name] = format_param_value(
                numeric_values[binding.param_name],
                binding.decimals,
            )
        values["resolver_i_src"] = str(int(numeric_values["resolver_i_src"]))
        return values


class DappSerialWorker(QtCore.QThread):
    """Background serial receiver that parses and decodes DAPP stream frames."""

    status_changed = QtCore.pyqtSignal(str)
    connection_changed = QtCore.pyqtSignal(bool, str)
    stream_batch_ready = QtCore.pyqtSignal(object)
    adc_batch_ready = QtCore.pyqtSignal(object)
    resolver_batch_ready = QtCore.pyqtSignal(object)
    console_text_received = QtCore.pyqtSignal(str)
    temperature_ready = QtCore.pyqtSignal(float)

    def __init__(self, port: str, baud: int, timeout_s: float = SERIAL_TIMEOUT_S) -> None:
        super().__init__()
        self.port = port
        self.baud = baud
        self.timeout_s = timeout_s
        self._stop_requested = False
        self._tx_queue: queue.Queue[str] = queue.Queue()
        self._tx_seq = 0

    def queue_command(self, command: str) -> None:
        """콘솔 명령 한 줄을 MSG_CONSOLE_CMD 프레임으로 보낼 줄에 넣음 (수신 스레드가 보냄)."""
        self._tx_queue.put(command)

    def _flush_tx_queue(self, ser) -> None:
        while True:
            try:
                command = self._tx_queue.get_nowait()
            except queue.Empty:
                return
            frame = build_frame(int(MessageType.MSG_CONSOLE_CMD), self._tx_seq, command.encode("utf-8"))
            self._tx_seq = (self._tx_seq + 1) & 0xFF
            ser.write(frame)
            ser.flush()

    def stop(self) -> None:
        self._stop_requested = True
        self.requestInterruption()

    def run(self) -> None:
        parser = FrameParser()
        ser: Optional[serial.Serial] = None

        try:
            ser = self._open_stream_serial()
            self.status_changed.emit(f"Connected: {self.port} @ {self.baud}")
            self.connection_changed.emit(True, self.port)

            while not self._stop_requested and not self.isInterruptionRequested():
                self._flush_tx_queue(ser)
                chunk = ser.read(8192)
                if not chunk:
                    continue

                for byte in chunk:
                    frame = parser.feed(byte)
                    if frame is None:
                        continue
                    self._handle_frame(frame.msg_type, frame.payload)

        except Exception as exc:  # pragma: no cover - depends on runtime serial I/O
            self.status_changed.emit(f"Serial error: {exc}")
        finally:
            if ser is not None:
                try:
                    ser.close()
                except Exception:
                    pass
            self.connection_changed.emit(False, self.port)
            self.status_changed.emit("Disconnected")

    def _open_stream_serial(self):
        if self.port == SIM_PORT_NAME:
            return FakeBoardSerial(timeout=self.timeout_s)
        ser = serial.Serial(self.port, self.baud, timeout=self.timeout_s)
        time.sleep(0.05)
        ser.reset_input_buffer()
        return ser

    def _handle_frame(self, msg_type: int, payload: bytes) -> None:
        if msg_type == int(MessageType.MSG_DAPP_STREAM):
            batch = self._decode_stream_payload(payload)
            if batch is not None:
                self.stream_batch_ready.emit(batch)
            return

        if msg_type == int(MessageType.MSG_ADC_DATA):
            batch = self._decode_adc_payload(payload)
            if batch is not None:
                self.adc_batch_ready.emit(batch)
            return

        # Python-side resolver reconstruction is intentionally disabled.
        # ESP publishes resolver estimates directly as MSG_RESOLVER_DATA.
        if msg_type == int(MessageType.MSG_RESOLVER_DATA):
            batch = self._decode_resolver_payload(payload)
            if batch is not None:
                self.resolver_batch_ready.emit(batch)
            return

        if msg_type == int(MessageType.MSG_CONSOLE_TEXT):
            self.console_text_received.emit(payload.decode("utf-8", errors="replace"))
            return

        if msg_type == int(MessageType.MSG_TEMP_DATA):
            if len(payload) == 4:
                self.temperature_ready.emit(float(np.frombuffer(payload, dtype="<f4")[0]))
            return

        if msg_type == int(MessageType.MSG_ACK):
            ack = parse_ack_payload(payload)
            self.status_changed.emit(
                f"ACK ref={ack.ref_seq} success={ack.success} data_len={ack.data_len}"
            )
            return

        if msg_type == int(MessageType.MSG_NAK):
            nak = parse_nak_payload(payload)
            self.status_changed.emit(
                f"NAK ref={nak.ref_seq} err=0x{nak.error_code:02X} {nak.message}"
            )
            return

        self.status_changed.emit(f"RX type=0x{msg_type:02X} len={len(payload)}")

    @staticmethod
    def _decode_stream_payload(payload: bytes) -> Optional[np.ndarray]:
        if len(payload) == EXPECTED_STREAM_PAYLOAD_LEN:
            raw = np.frombuffer(payload, dtype=STREAM_DTYPE)
            return raw.reshape(-1, STREAM_FIELD_COUNT).copy()
        return None

    @staticmethod
    def _decode_adc_payload(payload: bytes) -> Optional[np.ndarray]:
        if len(payload) == ADC_SAMPLE_SIZE:
            return np.frombuffer(payload, dtype=ADC_DTYPE).astype(np.float32).reshape(1, ADC_FIELD_COUNT).copy()
        if len(payload) == ADC_BATCH_SIZE:
            raw = np.frombuffer(payload, dtype=ADC_DTYPE)
            return raw.reshape(-1, ADC_FIELD_COUNT).copy()
        return None

    @staticmethod
    def _decode_resolver_payload(payload: bytes) -> Optional[np.ndarray]:
        if (len(payload) == 0) or (len(payload) % RESOLVER_SAMPLE_SIZE != 0):
            return None
        raw = np.frombuffer(payload, dtype=RESOLVER_DTYPE)
        return raw.reshape(-1, RESOLVER_FIELD_COUNT).copy()


class PlotWindow(QtWidgets.QMainWindow):
    """Main monitoring window."""

    def __init__(
        self,
        initial_port: str,
        initial_baud: int,
        window_s: float,
        refresh_ms: int,
        show_control: bool,
    ) -> None:
        super().__init__()
        self.setWindowTitle("DAPP Monitor (STM32, one port)")
        self.resize(1200, 1020)

        pg.setConfigOptions(antialias=False)

        capacity = int(max(0.1, window_s) / SAMPLE_PERIOD_S)
        adc_capacity = int(max(0.1, window_s) / ADC_SAMPLE_PERIOD_S)
        self.window_s = max(0.1, window_s)
        self.refresh_ms = max(10, refresh_ms)
        self.buffer = StreamRingBuffer(capacity)
        self.adc_buffer = AdcRingBuffer(adc_capacity)
        self.resolver_buffer = ResolverRingBuffer(capacity)
        self.worker: Optional[DappSerialWorker] = None
        self.control_window = ControlWindow(self.send_command)
        self.temperature_c = float("nan")

        self.total_frames = 0
        self.total_samples = 0
        self.total_adc_samples = 0
        self.total_resolver_samples = 0
        self._last_resolver_sample = np.zeros((2,), dtype=np.float32)

        self._build_ui(initial_port, initial_baud)
        self._wire_plot_refresh()
        self.refresh_ports()

        if initial_port:
            self.port_combo.setEditText(initial_port)
            QtCore.QTimer.singleShot(0, self.connect_serial)

        self.control_button.setChecked(show_control)
        screen = QtWidgets.QApplication.primaryScreen().availableGeometry()
        self.resize(min(2000, screen.width() - 16), min(1020, screen.height() - 45))
        self.move(screen.left() + 4, screen.top())
        self.splitter.setSizes([max(500, self.width() - 640), 640])

    def _build_ui(self, initial_port: str, initial_baud: int) -> None:
        # 한 창: 왼쪽 그래프 | 오른쪽 제어판(파라미터 · 운전 · 로그). 가운데 경계는 끌어서 조절
        central = QtWidgets.QWidget()
        self.splitter = QtWidgets.QSplitter(QtCore.Qt.Orientation.Horizontal)
        self.splitter.addWidget(central)
        self.control_window.setWindowFlags(QtCore.Qt.WindowType.Widget)
        self.splitter.addWidget(self.control_window)
        self.splitter.setStretchFactor(0, 1)
        self.splitter.setStretchFactor(1, 0)
        self.splitter.setChildrenCollapsible(False)
        self.setCentralWidget(self.splitter)

        layout = QtWidgets.QVBoxLayout(central)
        layout.setContentsMargins(8, 8, 8, 8)
        layout.setSpacing(8)

        controls = QtWidgets.QHBoxLayout()
        layout.addLayout(controls)

        controls.addWidget(QtWidgets.QLabel("Port"))
        self.port_combo = QtWidgets.QComboBox()
        self.port_combo.setEditable(True)
        self.port_combo.setMinimumWidth(120)
        self.port_combo.setEditText(initial_port)
        controls.addWidget(self.port_combo)

        self.refresh_ports_button = QtWidgets.QPushButton("Refresh")
        self.refresh_ports_button.clicked.connect(self.refresh_ports)
        controls.addWidget(self.refresh_ports_button)

        controls.addWidget(QtWidgets.QLabel("Baud"))
        self.baud_combo = QtWidgets.QComboBox()
        self.baud_combo.setEditable(True)
        self.baud_combo.addItems(["115200", "921600", "2000000", "3000000", "4000000", "6000000"])
        self.baud_combo.setCurrentText(str(initial_baud))
        controls.addWidget(self.baud_combo)

        self.connect_button = QtWidgets.QPushButton("Connect")
        self.connect_button.clicked.connect(self.connect_serial)
        controls.addWidget(self.connect_button)

        self.disconnect_button = QtWidgets.QPushButton("Disconnect")
        self.disconnect_button.clicked.connect(self.disconnect_serial)
        self.disconnect_button.setEnabled(False)
        controls.addWidget(self.disconnect_button)

        self.save_pkl_button = QtWidgets.QPushButton("Save PKL")
        self.save_pkl_button.clicked.connect(self.save_to_pkl)
        controls.addWidget(self.save_pkl_button)

        self.control_button = QtWidgets.QPushButton("제어판")
        self.control_button.setCheckable(True)
        self.control_button.setChecked(True)
        self.control_button.setToolTip("오른쪽 제어판 보이기 / 숨기기")
        self.control_button.toggled.connect(self.control_window.setVisible)
        controls.addWidget(self.control_button)

        self.show_resolver_checkbox = QtWidgets.QCheckBox("Resolver")
        self.show_resolver_checkbox.setChecked(True)
        self.show_resolver_checkbox.toggled.connect(self._handle_resolver_visibility_changed)
        controls.addWidget(self.show_resolver_checkbox)

        controls.addStretch(1)

        # 통계 글자는 길어서 창 폭을 밀어내므로 아래 상태줄 오른쪽에 둠
        self.stats_label = QtWidgets.QLabel("frames=0 samples=0 adc=0 resolver=0 visible=0")
        self.statusBar().addPermanentWidget(self.stats_label)

        self.position_plot = pg.PlotWidget()
        self.velocity_plot = pg.PlotWidget()
        self.currents_plot = pg.PlotWidget()
        self.adc_plot = pg.PlotWidget()
        SIDE_W = 130  # 그래프 오른쪽 글자칸 폭 (4개 모두 같게 해서 그래프 폭을 맞춤)
        layout.addWidget(self._plot_row(self.position_plot, QtWidgets.QLabel(""), SIDE_W), 1)

        velocity_row = QtWidgets.QWidget()
        velocity_layout = QtWidgets.QHBoxLayout(velocity_row)
        velocity_layout.setContentsMargins(0, 0, 0, 0)
        velocity_layout.setSpacing(8)
        velocity_layout.addWidget(self.velocity_plot, 1)
        self.resolver_velocity_avg_label = QtWidgets.QLabel("v_res avg\n--")
        self.resolver_velocity_avg_label.setFixedWidth(SIDE_W)
        self.resolver_velocity_avg_label.setAlignment(QtCore.Qt.AlignmentFlag.AlignTop | QtCore.Qt.AlignmentFlag.AlignLeft)
        self.resolver_velocity_avg_label.setStyleSheet("font-family: Consolas, monospace;")
        velocity_layout.addWidget(self.resolver_velocity_avg_label)
        layout.addWidget(velocity_row, 1)

        layout.addWidget(self._plot_row(self.currents_plot, QtWidgets.QLabel(""), SIDE_W), 1)

        adc_row = QtWidgets.QWidget()
        adc_layout = QtWidgets.QHBoxLayout(adc_row)
        adc_layout.setContentsMargins(0, 0, 0, 0)
        adc_layout.setSpacing(8)
        adc_layout.addWidget(self.adc_plot, 1)
        self.adc_rms_label = QtWidgets.QLabel("ADC RMS\n--")
        self.adc_rms_label.setFixedWidth(SIDE_W)
        self.adc_rms_label.setAlignment(QtCore.Qt.AlignmentFlag.AlignTop | QtCore.Qt.AlignmentFlag.AlignLeft)
        self.adc_rms_label.setStyleSheet("font-family: Consolas, monospace;")
        adc_layout.addWidget(self.adc_rms_label)
        layout.addWidget(adc_row, 1)

        self._configure_plots()
        self.statusBar().showMessage("Select a port and connect.")

    @staticmethod
    def _plot_row(plot: QtWidgets.QWidget, side: QtWidgets.QLabel, side_w: int) -> QtWidgets.QWidget:
        row = QtWidgets.QWidget()
        lay = QtWidgets.QHBoxLayout(row)
        lay.setContentsMargins(0, 0, 0, 0)
        lay.setSpacing(8)
        lay.addWidget(plot, 1)
        side.setFixedWidth(side_w)
        lay.addWidget(side)
        return row

    def _configure_plots(self) -> None:
        self.position_plot.setLabel("left", "x")
        self.position_plot.setLabel("bottom", "Time", units="s")
        self.position_plot.showGrid(x=True, y=True, alpha=0.25)
        self.position_plot.setXRange(-self.window_s, 0.0, padding=0.0)
        self.position_plot.addLegend(offset=(8, 8))
        self.position_curve = self.position_plot.plot(name="x_stream", pen=pg.mkPen("#00BCD4", width=2))
        self.position_resolver_curve = self.position_plot.plot(
            name="x_resolver",
            pen=pg.mkPen("#D81B60", width=3),
        )

        self.velocity_plot.setLabel("left", "v")
        self.velocity_plot.setLabel("bottom", "Time", units="s")
        self.velocity_plot.showGrid(x=True, y=True, alpha=0.25)
        self.velocity_plot.setXRange(-self.window_s, 0.0, padding=0.0)
        self.velocity_plot.addLegend(offset=(8, 8))
        self.velocity_curve = self.velocity_plot.plot(name="v_stream", pen=pg.mkPen("#FF7043", width=2))
        self.velocity_resolver_curve = self.velocity_plot.plot(
            name="v_resolver",
            pen=pg.mkPen("#3949AB", width=3),
        )

        self.currents_plot.setLabel("left", "Current")
        self.currents_plot.setLabel("bottom", "Time", units="s")
        self.currents_plot.showGrid(x=True, y=True, alpha=0.25)
        self.currents_plot.setXRange(-self.window_s, 0.0, padding=0.0)
        self.currents_plot.addLegend(offset=(8, 8))
        self.current_curves = [
            self.currents_plot.plot(name="I_M0", pen=pg.mkPen("#42A5F5", width=2)),
            self.currents_plot.plot(name="I_M1", pen=pg.mkPen("#AB47BC", width=2)),
            self.currents_plot.plot(name="I_S0", pen=pg.mkPen("#66BB6A", width=2)),
            self.currents_plot.plot(name="I_S1", pen=pg.mkPen("#FFA726", width=2)),
        ]

        self.adc_plot.setLabel("left", "Measured Current", units="A")
        self.adc_plot.setLabel("bottom", "Time", units="s")
        self.adc_plot.showGrid(x=True, y=True, alpha=0.25)
        self.adc_plot.setXRange(-self.window_s, 0.0, padding=0.0)
        self.adc_plot.addLegend(offset=(8, 8))
        self.adc_curves = [
            self.adc_plot.plot(name="I_ADC_M0", pen=pg.mkPen("#26C6DA", width=2)),
            self.adc_plot.plot(name="I_ADC_M1", pen=pg.mkPen("#7E57C2", width=2)),
            self.adc_plot.plot(name="I_ADC_S0", pen=pg.mkPen("#9CCC65", width=2)),
            self.adc_plot.plot(name="I_ADC_S1", pen=pg.mkPen("#FFCA28", width=2)),
        ]
        self._handle_resolver_visibility_changed(self.show_resolver_checkbox.isChecked())
        # 가로(시간)축은 항상 -창길이 ~ 0 으로 고정 (자동 맞춤 · 마우스로 밀려나지 않게). 세로는 자동
        for plot in (self.position_plot, self.velocity_plot, self.currents_plot, self.adc_plot):
            plot.setMouseEnabled(x=False, y=True)
            plot.getPlotItem().getViewBox().disableAutoRange(axis=pg.ViewBox.XAxis)
            plot.setXRange(-self.window_s, 0.0, padding=0.0)

    def _wire_plot_refresh(self) -> None:
        self.refresh_timer = QtCore.QTimer(self)
        self.refresh_timer.setInterval(self.refresh_ms)
        self.refresh_timer.timeout.connect(self.refresh_plots)
        self.refresh_timer.start()

    def refresh_ports(self) -> None:
        current = self.port_combo.currentText().strip()
        ports = [info.device for info in list_ports.comports()] + [SIM_PORT_NAME]
        self.port_combo.blockSignals(True)
        self.port_combo.clear()
        self.port_combo.addItems(ports)
        self.port_combo.blockSignals(False)

        if current:
            if current in ports:
                self.port_combo.setCurrentText(current)
            else:
                self.port_combo.setEditText(current)
        elif ports:
            self.port_combo.setCurrentIndex(0)

    def show_control_window(self) -> None:
        self.control_button.setChecked(True)

    def connect_serial(self) -> None:
        if self.worker is not None:
            return

        port = self.port_combo.currentText().strip()
        if not port:
            self.statusBar().showMessage("Select a serial port first.")
            return

        try:
            baud = int(self.baud_combo.currentText())
        except ValueError:
            self.statusBar().showMessage("Invalid baud rate.")
            return

        self.buffer.clear()
        self.adc_buffer.clear()
        self.resolver_buffer.clear()
        self.total_frames = 0
        self.total_samples = 0
        self.total_adc_samples = 0
        self.total_resolver_samples = 0
        self.refresh_plots(clear_only=True)

        worker = DappSerialWorker(port, baud)
        worker.status_changed.connect(self._set_status)
        worker.connection_changed.connect(self._handle_connection_changed)
        worker.stream_batch_ready.connect(self._handle_stream_batch)
        worker.adc_batch_ready.connect(self._handle_adc_batch)
        worker.resolver_batch_ready.connect(self._handle_resolver_batch)
        worker.console_text_received.connect(self.control_window.append_board_text)
        worker.temperature_ready.connect(self._handle_temperature)
        worker.finished.connect(self._handle_worker_finished)
        self.worker = worker
        self.connect_button.setEnabled(False)
        self.disconnect_button.setEnabled(True)
        self.statusBar().showMessage(f"Connecting to {port}...")
        worker.start()

    def disconnect_serial(self) -> None:
        if self.worker is None:
            return

        worker = self.worker
        self.worker = None
        self.connect_button.setEnabled(True)
        self.disconnect_button.setEnabled(False)
        self.statusBar().showMessage("Disconnecting...")
        worker.stop()
        worker.wait(1000)

    def send_command(self, command: str) -> bool:
        """명령 창이 부름. 연결돼 있으면 같은 포트로 보냄."""
        if self.worker is None:
            return False
        self.worker.queue_command(command)
        return True

    def _handle_temperature(self, value: float) -> None:
        self.temperature_c = value

    def _handle_connection_changed(self, connected: bool, port: str) -> None:
        self.control_window.set_link_state(connected, port)
        if connected:
            self.connect_button.setEnabled(False)
            self.disconnect_button.setEnabled(True)
            self.statusBar().showMessage(f"Streaming from {port}")
            return

        self.connect_button.setEnabled(True)
        self.disconnect_button.setEnabled(False)
        self.statusBar().showMessage(f"Disconnected from {port}")

    def _handle_worker_finished(self) -> None:
        sender = self.sender()
        if sender is self.worker:
            self.worker = None
        self.connect_button.setEnabled(True)
        self.disconnect_button.setEnabled(False)

    def _handle_stream_batch(self, batch: np.ndarray) -> None:
        self.buffer.append(batch[:, :STREAM_FIELD_COUNT])
        self.total_frames += 1
        self.total_samples += batch.shape[0]

    def _handle_adc_batch(self, batch: np.ndarray) -> None:
        self.adc_buffer.append(batch)
        self.total_adc_samples += batch.shape[0]

    def _handle_resolver_batch(self, batch: np.ndarray) -> None:
        if batch.ndim != 2 or batch.shape[1] != 2:
            return

        cleaned = np.empty_like(batch, dtype=np.float32)
        for idx, row in enumerate(batch):
            sample = np.asarray(row, dtype=np.float32)
            if not np.all(np.isfinite(sample)):
                sample = self._last_resolver_sample.copy()
            else:
                self._last_resolver_sample = sample.copy()
            cleaned[idx] = sample

        if cleaned.size == 0:
            return

        self.resolver_buffer.append(cleaned)
        self.total_resolver_samples += cleaned.shape[0]

    def _set_status(self, message: str) -> None:
        self.statusBar().showMessage(message)

    def _resolver_sample_period_s(self) -> float:
        source = int(self.control_window.resolver_source_combo.currentData())
        if source == 0:
            return SAMPLE_PERIOD_S
        return RESOLVER_SAMPLE_PERIOD_S

    def _handle_resolver_visibility_changed(self, visible: bool) -> None:
        self.position_resolver_curve.setVisible(visible)
        self.velocity_resolver_curve.setVisible(visible)
        if hasattr(self, "current_curves") and hasattr(self, "adc_curves"):
            self.refresh_plots()

    @staticmethod
    def _format_number(value: float) -> str:
        if not np.isfinite(value):
            return "--"
        return f"{value:.5g}"

    def _update_summary_labels(self, adc_data: np.ndarray, resolver_data: np.ndarray) -> None:
        if adc_data.size == 0:
            self.adc_rms_label.setText("ADC RMS\n--")
        else:
            adc_rms = np.sqrt(np.mean(np.square(adc_data.astype(np.float64)), axis=0))
            self.adc_rms_label.setText(
                "ADC RMS\n"
                f"M0 {self._format_number(adc_rms[0])}\n"
                f"M1 {self._format_number(adc_rms[1])}\n"
                f"S0 {self._format_number(adc_rms[2])}\n"
                f"S1 {self._format_number(adc_rms[3])}"
            )

        if resolver_data.size == 0 or not self.show_resolver_checkbox.isChecked():
            self.resolver_velocity_avg_label.setText("v_res avg\n--")
        else:
            vel_avg = float(np.mean(resolver_data[:, 1], dtype=np.float64))
            self.resolver_velocity_avg_label.setText(f"v_res avg\n{self._format_number(vel_avg)}")

    def refresh_plots(self, clear_only: bool = False) -> None:
        data = self.buffer.snapshot()
        adc_data = self.adc_buffer.snapshot()
        resolver_data = self.resolver_buffer.snapshot()
        visible = data.shape[0]
        self.stats_label.setText(
            "frames="
            f"{self.total_frames} samples={self.total_samples} adc={self.total_adc_samples} "
            f"resolver={self.total_resolver_samples} visible={visible} "
            f"temp={self._format_number(self.temperature_c)} C"
        )
        self._update_summary_labels(adc_data, resolver_data)

        if clear_only or data.size == 0:
            self.position_curve.setData([], [])
            self.velocity_curve.setData([], [])
            self.position_resolver_curve.setData([], [])
            self.velocity_resolver_curve.setData([], [])
            for curve in self.current_curves:
                curve.setData([], [])
        if clear_only or resolver_data.size == 0 or not self.show_resolver_checkbox.isChecked():
            self.position_resolver_curve.setData([], [])
            self.velocity_resolver_curve.setData([], [])
        if clear_only or adc_data.size == 0:
            for curve in self.adc_curves:
                curve.setData([], [])
        if clear_only:
            return

        if data.size != 0:
            time_axis = (np.arange(visible, dtype=np.float32) - (visible - 1)) * SAMPLE_PERIOD_S
            self.position_curve.setData(time_axis, data[:, 0])
            self.velocity_curve.setData(time_axis, data[:, 1])
            self.current_curves[0].setData(time_axis, data[:, 2])
            self.current_curves[1].setData(time_axis, data[:, 3])
            self.current_curves[2].setData(time_axis, data[:, 4])
            self.current_curves[3].setData(time_axis, data[:, 5])

        if resolver_data.size != 0 and self.show_resolver_checkbox.isChecked():
            resolver_visible = resolver_data.shape[0]
            resolver_time_axis = (
                np.arange(resolver_visible, dtype=np.float32) - (resolver_visible - 1)
            ) * self._resolver_sample_period_s()
            self.position_resolver_curve.setData(resolver_time_axis, resolver_data[:, 0])
            self.velocity_resolver_curve.setData(resolver_time_axis, resolver_data[:, 1])

        if adc_data.size != 0:
            adc_visible = adc_data.shape[0]
            adc_time_axis = (np.arange(adc_visible, dtype=np.float32) - (adc_visible - 1)) * ADC_SAMPLE_PERIOD_S
            self.adc_curves[0].setData(adc_time_axis, adc_data[:, 0])
            self.adc_curves[1].setData(adc_time_axis, adc_data[:, 1])
            self.adc_curves[2].setData(adc_time_axis, adc_data[:, 2])
            self.adc_curves[3].setData(adc_time_axis, adc_data[:, 3])

    def save_to_pkl(self) -> None:
        stream_data = self.buffer.snapshot()
        adc_data = self.adc_buffer.snapshot()
        resolver_data = self.resolver_buffer.snapshot()

        if stream_data.size == 0 and adc_data.size == 0 and resolver_data.size == 0:
            QtWidgets.QMessageBox.information(self, "Save to PKL", "No data to save.")
            return

        default_name = f"dappem_snapshot_{datetime.now().strftime('%Y%m%d_%H%M%S')}.pkl"
        file_name, _ = QtWidgets.QFileDialog.getSaveFileName(
            self, "Save PKL Snapshot", default_name, "Pickle Files (*.pkl);;All Files (*)"
        )

        if not file_name:
            return

        try:
            with open(file_name, "wb") as f:
                pickle.dump({
                    "stream": stream_data,
                    "adc": adc_data,
                    "resolver": resolver_data
                }, f)
            self.statusBar().showMessage(f"Saved snapshot to {file_name}")
        except Exception as e:
            QtWidgets.QMessageBox.warning(self, "Save to PKL", f"Failed to save file:\n{e}")

    def closeEvent(self, event) -> None:  # pragma: no cover - GUI lifecycle
        self.disconnect_serial()
        super().closeEvent(event)


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="PyQt DAPP stream monitor")
    parser.add_argument("--port", default="", help="Serial port, e.g. COM3")
    parser.add_argument("--baud", type=int, default=DEFAULT_BAUD, help="Serial baud rate")
    parser.add_argument("--sim", action="store_true", help="보드 없이 가짜 보드로 시작")
    parser.add_argument(
        "--window-s",
        type=float,
        default=DEFAULT_WINDOW_S,
        help="Visible history window in seconds",
    )
    parser.add_argument(
        "--refresh-ms",
        type=int,
        default=DEFAULT_REFRESH_MS,
        help="Plot refresh period in milliseconds",
    )
    parser.add_argument(
        "--hide-control",
        action="store_true",
        help="Do not show the separate control window on startup",
    )
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    app = QtWidgets.QApplication(sys.argv)

    plot_window = PlotWindow(
        initial_port=SIM_PORT_NAME if args.sim else args.port,
        initial_baud=args.baud,
        window_s=args.window_s,
        refresh_ms=args.refresh_ms,
        show_control=not args.hide_control,
    )
    plot_window.show()

    return app.exec()


if __name__ == "__main__":
    sys.exit(main())
