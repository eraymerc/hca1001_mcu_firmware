"""HCA1001 3-Phase Drive Monitor - dark-mode PyQt5 GUI.

Connects to the STM32G474RE over the ST-LINK's virtual COM port (LPUART1,
8,000,000 baud, see Core/Src/main.c) -- a single USB cable, no external
UART adapter needed. Streams the three phase currents (Ia, Ib, Ic) at the
full 40 kHz sample rate, plots them live, shows the drive's STATUS frame,
and sends motor commands (start / stop / E-STOP / speed / ramp / recal /
clear fault). Captured data can be saved as CSV and the plots as PNG. Each
signal has its own button to open a live FFT window.

Run:
    pip install -r requirements.txt
    python main.py [--port /dev/ttyACM0]
"""

import argparse
import sys
import time

import numpy as np
import pyqtgraph as pg
import pyqtgraph.exporters
from PyQt5.QtCore import Qt, QTimer
from PyQt5.QtGui import QKeySequence
from PyQt5.QtWidgets import (
    QApplication,
    QCheckBox,
    QComboBox,
    QDoubleSpinBox,
    QFileDialog,
    QGridLayout,
    QGroupBox,
    QHBoxLayout,
    QLabel,
    QMainWindow,
    QMessageBox,
    QPlainTextEdit,
    QPushButton,
    QShortcut,
    QVBoxLayout,
    QWidget,
)
from serial.tools import list_ports

from dark_theme import apply_dark_theme
from export_worker import CsvExportWorker
from fft_window import MAX_FFT_SAMPLES, FFTWindow
from protocol import (
    CMD_CLEAR_FAULT,
    CMD_MOTOR_START,
    CMD_RECAL,
    CMD_SET_RAMP,
    CMD_SET_SPEED,
    CURRENT_LSB_A,
    FAULT_CLOCK,
    FAULT_LINK_LOST,
    IDENT_STRING,
    MOTOR_ALIGN,
    MOTOR_FAULT,
    MOTOR_RAMP,
    MOTOR_RUN,
    MOTOR_STOPPED,
    MOTOR_STOPPING,
    SAMPLE_RATE_HZ,
    SIGNAL_LABELS,
    SIGNAL_NAMES,
    IdentFrame,
    StatusFrame,
    cmd_name,
    decode_fault_flags,
    ident_version,
    motor_state_name,
)
from sample_store import (
    SESSION_CAP_SECONDS,
    LiveRing,
    SessionStore,
    minmax_decimate,
)
from serial_worker import CommandResult, SerialWorker

DEFAULT_LIVE_WINDOW_SECONDS = 0.1    # ~6.7 cycles of a 66.7 Hz fundamental
MIN_LIVE_WINDOW_SECONDS = 0.005
MAX_LIVE_WINDOW_SECONDS = 2.0
# Live ring is sized for the longest plot window (+ trigger search room) and
# the largest FFT window; each row's spinbox just controls how much of that
# trailing history it displays.
LIVE_RING_SAMPLES = max(MAX_FFT_SAMPLES, int(2.5 * MAX_LIVE_WINDOW_SECONDS * SAMPLE_RATE_HZ)) + 8192
MAX_PLOT_POINTS = 4000   # per curve; longer windows are min/max-decimated for display only

DEFAULT_SPEED_RPM = 1000.0
DEFAULT_RAMP_RPM_PER_S = 20.0
# No "safe range" clamp on purpose (spec: SET_SPEED is applied as-is) -- these
# are only QDoubleSpinBox's mandatory limits, set far outside any real value.
SPEED_LIMIT_RPM = 1_000_000.0
RAMP_LIMIT_RPM_PER_S = 1_000_000.0

STATUS_STALE_S = 1.0
HEARTBEAT_STALE_S = 1.0         # no heartbeat ACK for this long -> red (device watchdog is 1 s)
PING_TIMEOUT_MS = 1000
STREAM_BUTTON_HOLDOFF_S = 1.0   # don't let STATUS.stream_on fight a fresh click

# GUI redraw cadence. Deliberately decoupled from the 5000 frames/s data
# rate: the worker thread just buffers parsed frames (see
# serial_worker.drain_stream), and this timer pulls+redraws on its own
# schedule. If a redraw ever takes longer than this interval, the next pull
# just picks up a bigger batch - there is no per-frame signal backlog that
# can pile up.
GUI_UPDATE_INTERVAL_MS = 50  # 20 Hz

STATE_STYLE = {
    MOTOR_STOPPED: "statusLabel",
    MOTOR_ALIGN: "statusLabelWarn",
    MOTOR_RAMP: "statusLabelWarn",
    MOTOR_RUN: "statusLabelOk",
    MOTOR_STOPPING: "statusLabelWarn",
    MOTOR_FAULT: "statusLabelError",
}


def _set_style_name(label: QLabel, name: str):
    if label.objectName() != name:
        label.setObjectName(name)
        label.setStyle(label.style())


class SignalRow(QWidget):
    """One monitored signal: checkbox, live plot, FFT button."""

    def __init__(self, name: str, label: str, open_fft_cb, parent=None):
        super().__init__(parent)
        self._name = name

        outer = QHBoxLayout(self)
        outer.setContentsMargins(0, 0, 0, 0)

        side = QVBoxLayout()
        self.checkbox = QCheckBox(label)
        self.checkbox.setChecked(True)
        self.checkbox.setToolTip("Include in CSV / PNG export")
        side.addWidget(self.checkbox)

        fft_btn = QPushButton("FFT")
        fft_btn.setFixedWidth(90)
        fft_btn.clicked.connect(lambda: open_fft_cb(self._name, label))
        side.addWidget(fft_btn)

        self.window_spin = QDoubleSpinBox()
        self.window_spin.setDecimals(3)
        self.window_spin.setSingleStep(0.01)
        self.window_spin.setRange(MIN_LIVE_WINDOW_SECONDS, MAX_LIVE_WINDOW_SECONDS)
        self.window_spin.setValue(DEFAULT_LIVE_WINDOW_SECONDS)
        self.window_spin.setSuffix(" s")
        self.window_spin.setFixedWidth(90)
        self.window_spin.setToolTip("Plotted time window")
        side.addWidget(self.window_spin)
        side.addStretch(1)

        side_widget = QWidget()
        side_widget.setLayout(side)
        side_widget.setFixedWidth(110)
        outer.addWidget(side_widget)

        plot_col = QVBoxLayout()
        plot_col.setContentsMargins(0, 0, 0, 0)

        self.stats_label = QLabel("Mean: -   RMS: -   Pk-Pk: -")
        self.stats_label.setObjectName("statsLabel")
        plot_col.addWidget(self.stats_label)

        self.plot = pg.PlotWidget()
        self.plot.showGrid(x=True, y=True, alpha=0.3)
        self.plot.setLabel("left", label)
        self.plot.setLabel("bottom", "Time", units="s")
        self.curve = self.plot.plot(pen=pg.mkPen("#00d0ff", width=1.2))

        self.trigger_line = pg.InfiniteLine(angle=90, pen=pg.mkPen("#ffd400", width=1.5))
        self.trigger_line.setVisible(False)
        self.plot.addItem(self.trigger_line)

        plot_col.addWidget(self.plot, stretch=1)

        plot_widget = QWidget()
        plot_widget.setLayout(plot_col)
        outer.addWidget(plot_widget, stretch=1)

    def window_samples(self):
        return max(2, int(round(self.window_spin.value() * SAMPLE_RATE_HZ)))

    def set_stats(self, mean: float, rms: float, peak_to_peak: float):
        self.stats_label.setText(f"Mean: {mean:.4g} A   RMS: {rms:.4g} A   Pk-Pk: {peak_to_peak:.4g} A")

    def set_trigger_marker(self, x: float | None):
        if x is None:
            self.trigger_line.setVisible(False)
        else:
            self.trigger_line.setPos(x)
            self.trigger_line.setVisible(True)


class MainWindow(QMainWindow):
    def __init__(self, initial_port: str | None = None):
        super().__init__()
        self.setWindowTitle("HCA1001 3-Phase Drive Monitor (STM32G474RE, ST-LINK VCP)")
        self.resize(1400, 1000)

        self.worker: SerialWorker | None = None
        self._csv_worker: CsvExportWorker | None = None
        self._fft_windows = []
        self._session_cap_reported = False

        self.live = LiveRing(LIVE_RING_SAMPLES)
        # Full-session record for CSV export (raw int16 mA + per-frame seq)
        self.session = SessionStore()

        self._last_status: StatusFrame | None = None
        self._last_status_time: float | None = None
        self._last_fault_flags = 0
        self._connect_time = 0.0
        self._stream_click_time = 0.0
        self._dropped_baseline = 0

        self._build_ui()
        self._refresh_ports()
        if initial_port:
            self.port_combo.setEditText(initial_port)

        self._ping_timer = QTimer(self)
        self._ping_timer.setSingleShot(True)
        self._ping_timer.timeout.connect(self._on_ping_timeout)
        self._ping_pending = False

        self._gui_update_timer = QTimer(self)
        self._gui_update_timer.timeout.connect(self._pull_and_update)

    # ------------------------------------------------------------------ UI
    def _build_ui(self):
        central = QWidget()
        root = QVBoxLayout(central)
        self.setCentralWidget(central)

        # --- connection bar ---
        conn_box = QGroupBox("Connection")
        conn_layout = QHBoxLayout(conn_box)

        conn_layout.addWidget(QLabel("COM Port:"))
        self.port_combo = QComboBox()
        self.port_combo.setEditable(True)  # allows typing e.g. /dev/pts/N for sim_device.py
        self.port_combo.setMinimumWidth(260)
        conn_layout.addWidget(self.port_combo)

        refresh_btn = QPushButton("Refresh")
        refresh_btn.clicked.connect(self._refresh_ports)
        conn_layout.addWidget(refresh_btn)

        self.connect_btn = QPushButton("Connect")
        self.connect_btn.clicked.connect(self._on_connect_clicked)
        conn_layout.addWidget(self.connect_btn)

        self.ping_btn = QPushButton("Test Connection")
        self.ping_btn.setEnabled(False)
        self.ping_btn.clicked.connect(self._on_ping_clicked)
        conn_layout.addWidget(self.ping_btn)

        self.stream_btn = QPushButton("Start Streaming")
        self.stream_btn.setEnabled(False)
        self.stream_btn.setCheckable(True)
        self.stream_btn.clicked.connect(self._on_stream_toggled)
        conn_layout.addWidget(self.stream_btn)

        conn_layout.addStretch(1)
        self.status_label = QLabel("Disconnected")
        self.status_label.setObjectName("statusLabel")
        conn_layout.addWidget(self.status_label)

        root.addWidget(conn_box)

        # --- motor control | device status | command log ---
        middle = QHBoxLayout()
        middle.addWidget(self._build_control_box())
        middle.addWidget(self._build_status_box(), stretch=1)
        middle.addWidget(self._build_log_box(), stretch=1)
        root.addLayout(middle)

        # --- trigger bar ---
        trig_box = QGroupBox("Trigger")
        trig_layout = QHBoxLayout(trig_box)

        self.trigger_enable = QCheckBox("Enable")
        trig_layout.addWidget(self.trigger_enable)

        trig_layout.addWidget(QLabel("Source:"))
        self.trigger_source = QComboBox()
        for name in SIGNAL_NAMES:
            self.trigger_source.addItem(SIGNAL_LABELS[name], name)
        trig_layout.addWidget(self.trigger_source)

        trig_layout.addWidget(QLabel("Edge:"))
        self.trigger_edge = QComboBox()
        self.trigger_edge.addItems(["Rising", "Falling"])
        trig_layout.addWidget(self.trigger_edge)

        trig_layout.addWidget(QLabel("Level:"))
        self.trigger_level = QDoubleSpinBox()
        self.trigger_level.setDecimals(3)
        self.trigger_level.setRange(-32.768, 32.767)
        self.trigger_level.setSingleStep(0.1)
        self.trigger_level.setSuffix(" A")
        self.trigger_level.setValue(0.0)
        trig_layout.addWidget(self.trigger_level)

        trig_layout.addStretch(1)
        self.trigger_status_label = QLabel("")
        self.trigger_status_label.setObjectName("statsLabel")
        trig_layout.addWidget(self.trigger_status_label)

        root.addWidget(trig_box)

        # --- signal rows ---
        self.rows = {}
        signals_box = QGroupBox("Phase Currents (40 kHz)")
        signals_layout = QVBoxLayout(signals_box)
        for name in SIGNAL_NAMES:
            row = SignalRow(name, SIGNAL_LABELS[name], self._open_fft_window)
            self.rows[name] = row
            signals_layout.addWidget(row, stretch=1)
        root.addWidget(signals_box, stretch=1)

        # --- export bar ---
        export_box = QGroupBox("Export")
        export_layout = QHBoxLayout(export_box)
        self.save_csv_btn = QPushButton("Save Selected as CSV")
        self.save_csv_btn.clicked.connect(self._save_csv)
        export_layout.addWidget(self.save_csv_btn)

        save_png_btn = QPushButton("Save Selected as PNG")
        save_png_btn.clicked.connect(self._save_png)
        export_layout.addWidget(save_png_btn)

        self.clear_btn = QPushButton("Clear Capture")
        self.clear_btn.setToolTip("Discard the captured session buffer and live history")
        self.clear_btn.clicked.connect(self._clear_capture)
        export_layout.addWidget(self.clear_btn)
        export_layout.addStretch(1)

        self.samples_label = QLabel("0 samples captured")
        export_layout.addWidget(self.samples_label)

        root.addWidget(export_box)

        # E-STOP from the keyboard, wherever focus is in the main window
        estop_shortcut = QShortcut(QKeySequence(Qt.Key_Escape), self)
        estop_shortcut.setContext(Qt.WindowShortcut)
        estop_shortcut.activated.connect(self._on_estop)

        self._set_controls_enabled(False)
        self.statusBar().showMessage("Select a COM port and click Connect.")

    def _build_control_box(self):
        box = QGroupBox("Motor Control")
        grid = QGridLayout(box)

        grid.addWidget(QLabel("Speed ref:"), 0, 0)
        self.speed_spin = QDoubleSpinBox()
        self.speed_spin.setDecimals(1)
        self.speed_spin.setRange(-SPEED_LIMIT_RPM, SPEED_LIMIT_RPM)
        self.speed_spin.setSingleStep(10.0)
        self.speed_spin.setValue(DEFAULT_SPEED_RPM)
        self.speed_spin.setSuffix(" rpm")
        self.speed_spin.setKeyboardTracking(False)
        grid.addWidget(self.speed_spin, 0, 1)

        grid.addWidget(QLabel("Ramp:"), 1, 0)
        self.ramp_spin = QDoubleSpinBox()
        self.ramp_spin.setDecimals(1)
        self.ramp_spin.setRange(0.0, RAMP_LIMIT_RPM_PER_S)
        self.ramp_spin.setSingleStep(5.0)
        self.ramp_spin.setValue(DEFAULT_RAMP_RPM_PER_S)
        self.ramp_spin.setSuffix(" rpm/s")
        self.ramp_spin.setKeyboardTracking(False)
        grid.addWidget(self.ramp_spin, 1, 1)

        self.apply_btn = QPushButton("Apply")
        self.apply_btn.setToolTip("Send SET_SPEED and SET_RAMP")
        self.apply_btn.clicked.connect(self._on_apply)
        grid.addWidget(self.apply_btn, 0, 2, 2, 1)

        self.start_btn = QPushButton("Start Motor")
        self.start_btn.setToolTip("Sends SET_SPEED, SET_RAMP, then MOTOR_START (aborts if either set-point is not ACKed OK)")
        self.start_btn.clicked.connect(self._on_start_motor)
        grid.addWidget(self.start_btn, 2, 0)

        self.stop_btn = QPushButton("Stop Motor")
        self.stop_btn.setObjectName("dangerButton")
        self.stop_btn.setToolTip("Ramped stop at the current ramp rate, then outputs off")
        self.stop_btn.clicked.connect(self._on_stop_motor)
        grid.addWidget(self.stop_btn, 2, 1)

        self.recal_btn = QPushButton("Recalibrate Offsets")
        self.recal_btn.setToolTip("Re-measure ADC offsets (firmware accepts only when stopped)")
        self.recal_btn.clicked.connect(lambda: self._send(CMD_RECAL))
        grid.addWidget(self.recal_btn, 3, 0)

        self.clear_fault_btn = QPushButton("Clear Fault")
        self.clear_fault_btn.clicked.connect(lambda: self._send(CMD_CLEAR_FAULT))
        grid.addWidget(self.clear_fault_btn, 3, 1)

        self.estop_btn = QPushButton("E-STOP")
        self.estop_btn.setObjectName("estopButton")
        self.estop_btn.setToolTip("Outputs off immediately (shortcut: Esc). Jumps ahead of any queued command.")
        self.estop_btn.setMinimumHeight(70)
        self.estop_btn.clicked.connect(self._on_estop)
        grid.addWidget(self.estop_btn, 2, 2, 2, 1)

        return box

    def _build_status_box(self):
        box = QGroupBox("Device Status")
        grid = QGridLayout(box)
        self._status_values = {}
        fields = [
            ("link", "Link"), ("state", "Motor state"),
            ("faults", "Faults"), ("stream", "Stream"),
            ("speed", "Speed ref / applied"), ("ramp", "Ramp"),
            ("vamp", "V amp"), ("isr", "ISR time / max"),
            ("offsets", "Offsets Ia/Ib/Ic/Vref"), ("dropped", "Dropped frames"),
            ("timestamp", "Device time"), ("heartbeat", "Heartbeat"),
            ("ident", "Device"),
        ]
        for i, (key, title) in enumerate(fields):
            r, c = divmod(i, 2)
            grid.addWidget(QLabel(title + ":"), r, 2 * c)
            val = QLabel("-")
            val.setObjectName("statsLabel")
            val.setTextInteractionFlags(Qt.TextSelectableByMouse)
            grid.addWidget(val, r, 2 * c + 1)
            self._status_values[key] = val
        grid.setColumnStretch(1, 1)
        grid.setColumnStretch(3, 1)
        return box

    def _build_log_box(self):
        box = QGroupBox("Command Log")
        lay = QVBoxLayout(box)
        self.cmd_log = QPlainTextEdit()
        self.cmd_log.setReadOnly(True)
        self.cmd_log.setMaximumBlockCount(1000)
        self.cmd_log.setObjectName("cmdLog")
        lay.addWidget(self.cmd_log)
        return box

    def _set_controls_enabled(self, on: bool):
        for w in (self.ping_btn, self.stream_btn, self.apply_btn, self.start_btn,
                  self.stop_btn, self.recal_btn, self.clear_fault_btn, self.estop_btn):
            w.setEnabled(on)

    def _log(self, text: str):
        stamp = time.strftime("%H:%M:%S") + f".{int(time.time() * 1000) % 1000:03d}"
        self.cmd_log.appendPlainText(f"{stamp}  {text}")

    # ---------------------------------------------------------- Connection
    def _refresh_ports(self):
        current = self.port_combo.currentText()
        self.port_combo.clear()
        for p in list_ports.comports():
            self.port_combo.addItem(f"{p.device}  ({p.description})", p.device)
        if current and self.port_combo.findText(current) < 0:
            self.port_combo.setEditText(current)

    def _selected_port(self) -> str:
        text = self.port_combo.currentText().strip()
        idx = self.port_combo.findText(text)
        if idx >= 0 and self.port_combo.itemData(idx):
            return self.port_combo.itemData(idx)
        return text

    def _motor_active(self) -> bool:
        s = self._last_status
        return s is not None and s.motor_state not in (MOTOR_STOPPED, MOTOR_FAULT)

    def _close_link(self):
        """User-initiated disconnect (button or window close).

        If the motor is active, E_STOP it first: once the link closes the
        heartbeats stop, and the device's 1 s link watchdog would cut the
        outputs anyway -- a ramped MOTOR_STOP could not complete. The worker
        writes queued priority commands (E_STOP) and then STREAM_STOP on its
        way out, in that order."""
        if self.worker is None:
            return
        stopped_state = None
        if self._motor_active():
            stopped_state = motor_state_name(self._last_status.motor_state)
            self._log("-> E_STOP (link closing while motor active)")
            self.worker.e_stop()
        self._disconnect()
        if stopped_state is not None:
            self.statusBar().showMessage("Motor E-STOPPED because the link was closed.")
            QMessageBox.information(
                self, "Motor stopped",
                f"The motor was {stopped_state}. It has been stopped (E_STOP) because the "
                "link is closing: without heartbeats the device's link watchdog would "
                "stop it within 1 s, so a ramped stop could not complete.",
            )

    def _on_connect_clicked(self):
        if self.worker is not None:
            self._close_link()
            return

        port_name = self._selected_port()
        if not port_name:
            QMessageBox.warning(self, "No port selected", "No COM ports found. Click Refresh, or type a port path.")
            return

        self.worker = SerialWorker(port_name)
        self.worker.connected.connect(self._on_connected)
        self.worker.disconnected.connect(self._on_disconnected)
        self.worker.error.connect(self._on_error)
        self._dropped_baseline = 0
        self._last_status = None
        self._last_status_time = None
        self._last_fault_flags = 0
        self._status_values["ident"].setText("-")
        _set_style_name(self._status_values["ident"], "statsLabel")
        self.worker.start()
        self.connect_btn.setEnabled(False)

    def _disconnect(self):
        if self.worker is not None:
            self.worker.stop()
            self.worker.wait(2000)
            self._pull_and_update()  # pick up the last ACKs / frames
            self.worker = None
        self._on_disconnected()

    def _on_connected(self, port_name):
        self.status_label.setText(f"Connected: {port_name}")
        _set_style_name(self.status_label, "statusLabelOk")
        self.connect_btn.setText("Disconnect")
        self.connect_btn.setEnabled(True)
        self._set_controls_enabled(True)
        self.statusBar().showMessage(f"Connected to {port_name}.")
        self._log(f"connected to {port_name}")
        self._connect_time = time.monotonic()
        # Identify the firmware version right away (shown under Device).
        self._ping_pending = True
        self._send_logged("PING (auto, on connect)", self.worker.ping)
        self._ping_timer.start(PING_TIMEOUT_MS)
        self._gui_update_timer.start(GUI_UPDATE_INTERVAL_MS)

    def _on_disconnected(self):
        self._gui_update_timer.stop()
        self.status_label.setText("Disconnected")
        _set_style_name(self.status_label, "statusLabel")
        self.connect_btn.setText("Connect")
        self.connect_btn.setEnabled(True)
        self._set_controls_enabled(False)
        self.stream_btn.setChecked(False)
        self.stream_btn.setText("Start Streaming")
        for key in ("link", "heartbeat"):
            self._status_values[key].setText("disconnected")
            _set_style_name(self._status_values[key], "statsLabel")
        self.worker = None

    def _on_error(self, message):
        self.status_label.setText("Error")
        _set_style_name(self.status_label, "statusLabelError")
        self.statusBar().showMessage(message)
        self._log(f"ERROR: {message}")
        QMessageBox.critical(self, "Connection error", message)
        self._disconnect()

    def _on_ping_clicked(self):
        if self.worker is None:
            return
        self._ping_pending = True
        self._send_logged("PING", self.worker.ping)
        self._ping_timer.start(PING_TIMEOUT_MS)
        self.statusBar().showMessage("Pinging device...")

    def _on_ident(self, ident: str):
        self._log(f"<- IDENT '{ident}'")
        version = ident_version(ident)
        label = self._status_values["ident"]
        if version is not None:
            msg = f"Device identified: {ident} (protocol {version})"
            if version == "V1":
                msg += " - V1 firmware has no heartbeat / link watchdog"
            label.setText(f"{ident} ({version})")
            _set_style_name(label, "statusLabelOk" if ident == IDENT_STRING else "statusLabelWarn")
        else:
            msg = f"Unexpected device ident '{ident}' (expected {IDENT_STRING}) - wrong firmware?"
            label.setText(f"'{ident}' (unsupported)")
            _set_style_name(label, "statusLabelError")
        if self._ping_pending:
            self._ping_pending = False
            self._ping_timer.stop()
        self.statusBar().showMessage(msg)

    def _on_ping_timeout(self):
        if self._ping_pending:
            self._ping_pending = False
            self.statusBar().showMessage(
                "No reply from device. Wrong COM port, or firmware not flashed."
            )

    def _on_stream_toggled(self, checked):
        if self.worker is None:
            return
        self._stream_click_time = time.monotonic()
        if checked:
            self._send_logged("STREAM_START", self.worker.start_streaming)
            self.stream_btn.setText("Stop Streaming")
        else:
            self._send_logged("STREAM_STOP", self.worker.stop_streaming)
            self.stream_btn.setText("Start Streaming")

    # ------------------------------------------------------------ Commands
    def _send_logged(self, text, fn, *args):
        self._log(f"-> {text}")
        fn(*args)

    def _send(self, cmd, param=0.0):
        if self.worker is None:
            return
        self._send_logged(cmd_name(cmd), self.worker.send_command, cmd, param)

    def _on_apply(self):
        if self.worker is None:
            return
        speed, ramp = self.speed_spin.value(), self.ramp_spin.value()
        self._send_logged(f"SET_SPEED {speed:g} rpm", self.worker.send_command, CMD_SET_SPEED, speed)
        self._send_logged(f"SET_RAMP {ramp:g} rpm/s", self.worker.send_command, CMD_SET_RAMP, ramp)

    def _on_start_motor(self):
        if self.worker is None:
            return
        # Always (re)send the on-screen set-points first, so the motor starts
        # with exactly what's displayed.
        speed, ramp = self.speed_spin.value(), self.ramp_spin.value()
        self._send_logged(f"SET_SPEED {speed:g} rpm, SET_RAMP {ramp:g} rpm/s, MOTOR_START",
                          self.worker.start_motor, speed, ramp)

    def _on_stop_motor(self):
        if self.worker is None:
            return
        self._send_logged("MOTOR_STOP", self.worker.motor_stop)

    def _on_estop(self):
        if self.worker is None:
            return
        self._send_logged("E_STOP", self.worker.e_stop)
        self.statusBar().showMessage("E-STOP sent.")

    def _on_command_result(self, r: CommandResult):
        name = cmd_name(r.cmd)
        if r.cmd in (CMD_SET_SPEED, CMD_SET_RAMP) and r.param == r.param:  # not NaN
            name += f" {r.param:g}"
        if r.unsolicited:
            text = f"<- unsolicited ACK {name}: {r.outcome}"
        else:
            text = f"<- {name}: {r.outcome}"
        self._log(text)
        self.statusBar().showMessage(text.replace("<- ", "ACK ", 1))
        if r.cmd == CMD_MOTOR_START and r.outcome == "CANCELLED":
            self.statusBar().showMessage("MOTOR_START cancelled: a set-point was not accepted, or stop was pressed.")

    # -------------------------------------------------------------- Status
    def _on_status(self, s: StatusFrame):
        self._last_status = s
        self._last_status_time = time.monotonic()
        v = self._status_values

        v["state"].setText(motor_state_name(s.motor_state))
        _set_style_name(v["state"], STATE_STYLE.get(s.motor_state, "statusLabelError"))
        v["faults"].setText(decode_fault_flags(s.fault_flags) + (f" (0x{s.fault_flags:02X})" if s.fault_flags else ""))
        new_bits = s.fault_flags & ~self._last_fault_flags
        if new_bits:
            self._log(f"!! FAULT: {decode_fault_flags(new_bits)}")
            if new_bits & FAULT_CLOCK:
                self.statusBar().showMessage(
                    "Clock failure (CSS): the board reset itself and booted into FAULT. "
                    "Check the HSE clock, then Clear Fault."
                )
            elif new_bits & FAULT_LINK_LOST:
                self.statusBar().showMessage(
                    "Link lost: the device stopped the motor because no heartbeat arrived for 1 s."
                )
        self._last_fault_flags = s.fault_flags
        _set_style_name(v["faults"], "statusLabelError" if s.fault_flags else "statsLabel")
        v["speed"].setText(f"{s.speed_ref_rpm:.1f} / {s.speed_applied_rpm:.1f} rpm")
        v["ramp"].setText(f"{s.ramp_rpm_per_s:.1f} rpm/s")
        v["vamp"].setText(f"{s.v_amp:.2f} V")
        v["isr"].setText(f"{s.isr_time_us:.2f} / {s.isr_time_max_us:.2f} us")
        v["offsets"].setText(" / ".join(f"{o:.1f}" for o in s.offsets))
        v["stream"].setText("ON" if s.stream_on else "off")
        v["timestamp"].setText(f"{s.timestamp_ms / 1000:.1f} s")

        # Keep the stream button in step with the device (e.g. after a
        # firmware reset), but don't override a click that's still in flight.
        if time.monotonic() - self._stream_click_time > STREAM_BUTTON_HOLDOFF_S:
            on = bool(s.stream_on)
            if self.stream_btn.isChecked() != on:
                self.stream_btn.setChecked(on)
                self.stream_btn.setText("Stop Streaming" if on else "Start Streaming")

    def _update_link_indicator(self):
        link = self._status_values["link"]
        if self._last_status_time is None:
            age = time.monotonic() - self._connect_time
            if age > STATUS_STALE_S:
                link.setText(f"STALE - no STATUS received in {age:.1f} s")
                _set_style_name(link, "statusLabelError")
            else:
                link.setText("waiting for STATUS...")
                _set_style_name(link, "statusLabelWarn")
            return
        age = time.monotonic() - self._last_status_time
        if age > STATUS_STALE_S:
            link.setText(f"STALE - no STATUS for {age:.1f} s")
            _set_style_name(link, "statusLabelError")
        else:
            link.setText("OK")
            _set_style_name(link, "statusLabelOk")

    def _update_heartbeat_indicator(self):
        w, label = self.worker, self._status_values["heartbeat"]
        if w.hb_last_ack_time is None:
            age = time.monotonic() - self._connect_time
            text, style = f"no ACK yet ({w.hb_sent} sent)", "statusLabelWarn"
        else:
            age = time.monotonic() - w.hb_last_ack_time
            if w.hb_last_result != "OK":
                text, style = f"{w.hb_last_result} ({age:.1f} s ago)", "statusLabelWarn"
            else:
                text, style = f"OK, last ACK {age:.2f} s ago ({w.hb_acked_ok:,} acked)", "statusLabelOk"
        if age > HEARTBEAT_STALE_S:
            text = f"NO ACK for {age:.1f} s ({w.hb_sent:,} sent)"
            style = "statusLabelError"
        label.setText(text)
        _set_style_name(label, style)

    # -------------------------------------------------------------- Data
    def _pull_and_update(self):
        if self.worker is None:
            return
        for ev in self.worker.drain_events():
            if isinstance(ev, StatusFrame):
                self._on_status(ev)
            elif isinstance(ev, CommandResult):
                self._on_command_result(ev)
            elif isinstance(ev, IdentFrame):
                self._on_ident(ev.ident)
        batch = self.worker.drain_stream()
        if batch is not None:
            self._on_stream(batch)
        self._update_link_indicator()
        self._update_heartbeat_indicator()
        parser = self.worker.parser
        dropped = parser.dropped_frames - self._dropped_baseline
        text = f"{dropped:,}"
        if parser.bad_checksum:
            text += f"   (bad checksums: {parser.bad_checksum:,})"
        self._status_values["dropped"].setText(text)
        _set_style_name(self._status_values["dropped"], "statusLabelWarn" if dropped else "statsLabel")

    def _on_stream(self, batch):
        self.live.append(batch.samples)
        if not self.session.full:
            self.session.append(batch.seq, batch.samples)
            if self.session.full and not self._session_cap_reported:
                self._session_cap_reported = True
                self.statusBar().showMessage(
                    f"Session buffer full ({SESSION_CAP_SECONDS // 60} min at 40 kHz) - "
                    "save, then Clear Capture to continue capturing."
                )
        self._redraw()

    def _redraw(self):
        if len(self.live) < 2:
            return
        max_window = max(row.window_samples() for row in self.rows.values())
        trig_on = self.trigger_enable.isChecked()
        # One snapshot for all rows so they stay time-aligned with each other.
        snap = self.live.last(len(self.live) if trig_on else max_window)
        n_snap = len(snap)
        t0_index = self.live.total - n_snap   # absolute sample index of snap[0]

        # Trigger: find the most recent edge crossing that still leaves a
        # full window's worth of samples after it, so every row -- each of
        # which may have a different window length -- can be sliced from
        # the exact same point in time and stay aligned with one another.
        trig_idx = None
        if trig_on:
            col = SIGNAL_NAMES.index(self.trigger_source.currentData())
            level_raw = self.trigger_level.value() / CURRENT_LSB_A
            trig_idx = self._find_trigger_index(
                snap[:, col], self.trigger_edge.currentText(), level_raw, max_window
            )
            self.trigger_status_label.setText("Triggered" if trig_idx is not None else "Waiting for trigger...")
        else:
            self.trigger_status_label.setText("")

        for col, (name, row) in enumerate(self.rows.items()):
            n = min(n_snap, row.window_samples())
            if trig_idx is not None:
                start = trig_idx
                end = min(trig_idx + n, n_snap)
            else:
                start, end = n_snap - n, n_snap
            y = snap[start:end, col].astype(np.float64) * CURRENT_LSB_A
            idx = np.arange(start, end, dtype=np.float64)
            if trig_idx is not None:
                t = (idx - trig_idx) / SAMPLE_RATE_HZ
            else:
                t = (idx + t0_index) / SAMPLE_RATE_HZ

            t_plot, y_plot = minmax_decimate(t, y, MAX_PLOT_POINTS)
            row.curve.setData(t_plot, y_plot)
            row.set_trigger_marker(0.0 if trig_idx is not None else None)

            if y.size:
                row.set_stats(float(y.mean()), float(np.sqrt(np.mean(y * y))), float(y.max() - y.min()))

        self.samples_label.setText(
            f"{self.session.n_samples:,} samples captured "
            f"({self.session.n_samples / SAMPLE_RATE_HZ:.1f} s of {SESSION_CAP_SECONDS} s max)"
        )

    @staticmethod
    def _find_trigger_index(y: np.ndarray, edge: str, level: float, min_post: int):
        """Most recent edge crossing that still leaves at least `min_post`
        samples after it (vectorised). Returns None if no qualifying crossing
        exists yet (e.g. just connected, or the signal never crosses `level`)."""
        n = len(y)
        search_end = n - min_post
        if search_end < 2:
            return None
        prev = y[:search_end - 1]
        cur = y[1:search_end]
        if edge == "Rising":
            hits = np.flatnonzero((prev < level) & (cur >= level))
        else:
            hits = np.flatnonzero((prev > level) & (cur <= level))
        if hits.size == 0:
            return None
        return int(hits[-1]) + 1

    def _get_live_buffer(self, name: str, n: int):
        if len(self.live) == 0:
            return None
        col = SIGNAL_NAMES.index(name)
        return self.live.last(n)[:, col].astype(np.float64) * CURRENT_LSB_A

    # ---------------------------------------------------------------- FFT
    def _open_fft_window(self, name, label):
        win = FFTWindow(name, label, self._get_live_buffer, parent=self)
        win.destroyed.connect(lambda: self._fft_windows.remove(win) if win in self._fft_windows else None)
        self._fft_windows.append(win)
        win.show()

    # ------------------------------------------------------------- Export
    def _selected_signals(self):
        return [name for name, row in self.rows.items() if row.checkbox.isChecked()]

    def _clear_capture(self):
        if self._csv_worker is not None:
            return
        self.session.clear()
        self.live.clear()
        self._session_cap_reported = False
        if self.worker is not None:
            self._dropped_baseline = self.worker.parser.dropped_frames
        for row in self.rows.values():
            row.curve.setData([], [])
        self.samples_label.setText("0 samples captured")
        self.statusBar().showMessage("Capture cleared.")

    def _save_csv(self):
        if self._csv_worker is not None:
            QMessageBox.information(self, "Export in progress", "A CSV export is already running.")
            return

        selected = self._selected_signals()
        if not selected:
            QMessageBox.information(self, "Nothing selected", "Check at least one signal to export.")
            return
        if self.session.n_frames == 0:
            QMessageBox.information(self, "No data", "No samples captured yet.")
            return

        path, _ = QFileDialog.getSaveFileName(self, "Save CSV", "hca1001_3ph_currents.csv", "CSV Files (*.csv)")
        if not path:
            return
        self._start_csv_export(path, selected)

    def _start_csv_export(self, path, selected):
        # Views of rows already written; the session store is append-only and
        # Clear Capture is disabled until the export finishes, so the export
        # thread can read them without a copy.
        seq, samples = self.session.snapshot()
        columns = [SIGNAL_NAMES.index(n) for n in selected]
        header = [f"{n.capitalize()}_A" for n in selected]

        self.save_csv_btn.setEnabled(False)
        self.clear_btn.setEnabled(False)
        self.statusBar().showMessage(f"Saving {len(samples):,} rows to {path} ...")

        self._csv_worker = CsvExportWorker(path, seq, samples, columns, header)
        self._csv_worker.finished_ok.connect(self._on_csv_saved)
        self._csv_worker.failed.connect(self._on_csv_failed)
        self._csv_worker.progress.connect(
            lambda pct: self.statusBar().showMessage(f"Saving CSV to {path} ... {pct}%")
        )
        self._csv_worker.start()

    def _on_csv_saved(self, path, row_count):
        self.save_csv_btn.setEnabled(True)
        self.clear_btn.setEnabled(True)
        self._csv_worker = None
        self.statusBar().showMessage(f"Saved {row_count:,} rows to {path}")

    def _on_csv_failed(self, message):
        self.save_csv_btn.setEnabled(True)
        self.clear_btn.setEnabled(True)
        self._csv_worker = None
        QMessageBox.critical(self, "Save failed", message)

    def _save_png(self):
        selected = self._selected_signals()
        if not selected:
            QMessageBox.information(self, "Nothing selected", "Check at least one signal to export.")
            return

        directory = QFileDialog.getExistingDirectory(self, "Choose folder for PNG export")
        if not directory:
            return
        saved = self._export_pngs(directory, selected)
        self.statusBar().showMessage(f"Saved {len(saved)} PNG file(s) to {directory}")

    def _export_pngs(self, directory, selected):
        stamp = time.strftime("%Y%m%d_%H%M%S")
        saved = []
        for name in selected:
            row = self.rows[name]
            exporter = pg.exporters.ImageExporter(row.plot.plotItem)
            out_path = f"{directory}/{name}_{stamp}.png"
            exporter.export(out_path)
            saved.append(out_path)
        return saved

    def closeEvent(self, event):
        self._close_link()
        if self._csv_worker is not None:
            self._csv_worker.wait(60000)
        super().closeEvent(event)


def main():
    ap = argparse.ArgumentParser(description="HCA1001 3-phase drive monitor")
    ap.add_argument("--port", help="pre-fill the COM port box (e.g. /dev/ttyACM0 or a sim_device.py /dev/pts/N)")
    args, qt_args = ap.parse_known_args()

    app = QApplication(sys.argv[:1] + qt_args)
    apply_dark_theme(app)
    window = MainWindow(initial_port=args.port)
    window.show()
    sys.exit(app.exec_())


if __name__ == "__main__":
    main()
