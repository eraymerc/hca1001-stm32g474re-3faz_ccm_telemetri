"""HCA1001 3-Phase Drive Monitor - dark-mode PyQt5 GUI.

Connects to the STM32G474RE over the ST-LINK's virtual COM port (LPUART1,
8,000,000 baud, see Core/Src/main.c) -- a single USB cable, no external
UART adapter needed. Streams the selected signals out of Ia, Ib, Ic, id, iq,
id_ref, iq_ref, theta and speed at the full ~30 kHz sample rate, all the time
or in gap-free windows ("Telemetri" tab), plots them live, shows the drive's
STATUS frame and the 50 Hz DIAG frame in the "Tanılama / HCA" tab, measures
the PWM timing of the control ISR, and sends motor commands (start / stop / E-STOP /
speed / ramp / recal / clear fault / software overcurrent trip on-off)
plus the FOC settings (angle source, HCA on/off). Captured data can be
saved as CSV and the plots as PNG; "Kayıt" records a given time straight to
CSV. Each signal has its own button to open a live FFT window.

Needs protocol V6 firmware. With any other version the connection stays, a
red line says so, and streaming / telemetry settings are disabled.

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
    QTabWidget,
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
    QSizePolicy,
    QVBoxLayout,
    QWidget,
)
from serial.tools import list_ports

from dark_theme import apply_dark_theme
from diag_panel import DiagPanel
from export_worker import CsvExportWorker
from fft_window import MAX_FFT_SAMPLES, FFTWindow
from protocol import (
    CMD_CLEAR_FAULT,
    CMD_MOTOR_START,
    CMD_RECAL,
    ANGLE_ENCODER,
    ANGLE_ENCODERLESS,
    ANGLE_SOURCE_NAMES,
    CMD_SET_ANGLE_SOURCE,
    CMD_SET_HCA,
    CMD_SET_OC_TRIP,
    CMD_SET_RAMP,
    CMD_SET_SPEED,
    CONTROL_FOC,
    CONTROL_TYPE_NAMES,
    FAULT_CLOCK,
    FAULT_LINK_LOST,
    FAULT_OBSERVER_LOST,
    CMD_STREAM_GET,
    CMD_TIMING_GET,
    CMD_TIMING_RESTART,
    GUI_VERSION,
    SIGNAL_BIT,
    SIG_ALL,
    SIG_BOOT,
    STREAM_REASON_APPLIED,
    STREAM_REASON_FINISHED,
    DiagFrame,
    HCA_OFF,
    SIGNAL_SCALE,
    SIGNAL_UNITS,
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
    StreamCfgFrame,
    StreamConfig,
    TimingFrame,
    angle_source_name,
    cmd_name,
    foc_phase_name,
    hca_state_name,
    control_type_name,
    decode_fault_flags,
    ident_version,
    mask_of,
    motor_state_name,
)
from sample_store import (
    SESSION_CAP_SECONDS,
    LiveRing,
    SessionStore,
    minmax_indices,
    pieces,
)
from recorder import Recorder
from serial_worker import CommandResult, ConfigResult, SerialWorker
from telemetry_panel import SHORT_NAMES, TelemetryPanel, config_text, mask_text
from timing_panel import TimingPanel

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
TIMING_POLL_S = 1.0             # while the Telemetri tab is visible
CONFIG_READ_RETRY_S = 1.0       # STREAM_GET again until the first STREAM_CFG has arrived
STREAM_BUTTON_HOLDOFF_S = 1.0   # don't let STATUS.stream_on fight a fresh click
FOC_SYNC_HOLDOFF_S = 0.5        # after a FOC command's ACK, before STATUS may re-sync the widgets
MSG_ENCODER_NOT_IMPLEMENTED = "Enkoderli mod henüz firmware'de yok"
OC_TRIP_LIMIT_A = 25.0          # firmware software trip on |ia|, |ib|, |ic| (documentation only)
OC_BTN_TEXT = {True: "OC koruma: AÇIK", False: "OC koruma: KAPALI", None: "OC koruma: ?"}
OC_WARNING_TEXT = f"AŞIRI AKIM KORUMASI KAPALI (yazılım {OC_TRIP_LIMIT_A:g} A trip devre dışı)"
OC_BTN_TOOLTIP = (f"SET_OC_TRIP: yazılım aşırı akım korumasını ({OC_TRIP_LIMIT_A:g} A, |ia| |ib| |ic|) "
                  "aç / kapat. Firmware her açılışta korumayı AÇIK başlatır. "
                  "İnverterin kendi donanım akım kesmesi ve sigortası etkilenmez.")

# GUI redraw cadence. Deliberately decoupled from the ~3750 frames/s data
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
    """One monitored signal: export checkbox, live plot, FFT button."""

    def __init__(self, name: str, label: str, open_fft_cb, unit: str = "A", parent=None):
        super().__init__(parent)
        self._name = name
        self.unit = unit
        self.ref_curve = None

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

        self.stats_label = QLabel("Mean -  RMS -  Pk-Pk -")
        self.stats_label.setObjectName("statsLabel")
        # cut off rather than widen the window when three columns are shown
        self.stats_label.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Preferred)
        plot_col.addWidget(self.stats_label)

        self.plot = pg.PlotWidget()
        self.plot.showGrid(x=True, y=True, alpha=0.3)
        self.plot.setLabel("left", label)
        self.plot.getAxis("left").enableAutoSIPrefix(False)   # no "(x0.001)" on small id/iq
        self.plot.setLabel("bottom", "Time", units="s")
        self.curve = self.plot.plot(pen=pg.mkPen("#00d0ff", width=1.2))

        self.trigger_line = pg.InfiniteLine(angle=90, pen=pg.mkPen("#ffd400", width=1.5))
        self.trigger_line.setVisible(False)
        self.plot.addItem(self.trigger_line)

        plot_col.addWidget(self.plot, stretch=1)

        plot_widget = QWidget()
        plot_widget.setLayout(plot_col)
        outer.addWidget(plot_widget, stretch=1)

    def add_ref_overlay(self, ref_label: str):
        """Dashed second trace (e.g. id_ref over id). Hidden until set."""
        self.ref_curve = self.plot.plot(pen=pg.mkPen("#ffd400", width=1.0, style=Qt.DashLine))
        self.ref_curve.setToolTip(ref_label)
        return self.ref_curve

    def window_samples(self):
        return max(2, int(round(self.window_spin.value() * SAMPLE_RATE_HZ)))

    def set_stats(self, mean: float, rms: float, peak_to_peak: float, note: str = ""):
        u = self.unit
        text = f"Mean {mean:.4g}  RMS {rms:.4g}  Pk-Pk {peak_to_peak:.4g} {u}{note}"
        self.stats_label.setText(text)
        self.stats_label.setToolTip(text)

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
        # Full-session record for CSV export
        self.session = SessionStore()
        self.recorder = Recorder(self.session, self._log, self._on_record_done)
        # The device's telemetry settings: only what a STREAM_CFG frame said
        self._config: StreamConfig | None = None
        self._config_stream_on = False
        self._config_token: int | None = None      # settings change of the Telemetri tab under way
        self._next_config_read = 0.0
        self._next_timing_poll = 0.0
        self._timing_pending = False

        self._last_status: StatusFrame | None = None
        self._last_status_time: float | None = None
        self._last_fault_flags = 0
        self._connect_time = 0.0
        self._stream_click_time = 0.0
        self._dropped_baseline = 0
        self._device_version: str | None = None    # "V1".."V6" once identified
        self._last_ident: str | None = None
        # FOC widgets: cmd -> requested param while a SET_* is awaiting its ACK
        self._foc_pending: dict = {}
        self._foc_result_time = 0.0
        # Software OC trip button: requested state (True = trip enabled) while
        # SET_OC_TRIP awaits its ACK, else None. The shown state always comes
        # from STATUS.prot_flags (the firmware re-enables the trip at boot).
        self._oc_pending: bool | None = None
        self._oc_result_time = 0.0
        self._last_oc_disabled: bool | None = None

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

        self.mismatch_label = QLabel("")
        self.mismatch_label.setObjectName("indicatorOn")   # white on red (dark_theme.py)
        self.mismatch_label.setWordWrap(True)
        self.mismatch_label.setVisible(False)
        root.addWidget(self.mismatch_label)

        # --- motor control | device status | command log ---
        middle = QHBoxLayout()
        left = QVBoxLayout()
        left.addWidget(self._build_control_box())
        left.addWidget(self._build_foc_box())
        middle.addLayout(left)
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
        self.trigger_source.currentIndexChanged.connect(self._on_trigger_source_changed)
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
        signals_box = QGroupBox(f"Signals ({SAMPLE_RATE_HZ / 1000:.0f} kHz)  -  the ones selected in the "
                                "Telemetri tab  (dashed: id_ref / iq_ref)")
        signals_layout = QGridLayout(signals_box)
        self._signals_layout = signals_layout
        for name in SIGNAL_NAMES:
            self.rows[name] = SignalRow(name, SIGNAL_LABELS[name], self._open_fft_window, unit=SIGNAL_UNITS[name])
        # reference overlays: id_ref on id, iq_ref on iq (full rows exist too)
        self._overlays = {"id": "id_ref", "iq": "iq_ref"}
        for name, ref in self._overlays.items():
            self.rows[name].add_ref_overlay(SIGNAL_LABELS[ref])
        self._visible_signals = set()
        self._set_visible_signals(SIG_BOOT)

        self.telemetry_panel = TelemetryPanel()
        self.telemetry_panel.applyRequested.connect(self._on_apply_config)
        self.telemetry_panel.readRequested.connect(lambda: self._send(CMD_STREAM_GET))
        self.timing_panel = TimingPanel()
        self.timing_panel.restartRequested.connect(lambda: self._send(CMD_TIMING_RESTART))
        self.telemetry_tab = QWidget()
        tele_layout = QHBoxLayout(self.telemetry_tab)
        tele_layout.addWidget(self.telemetry_panel, stretch=1)
        tele_layout.addWidget(self.timing_panel, stretch=1)

        self.diag_panel = DiagPanel()
        self.tabs = QTabWidget()
        self.tabs.addTab(signals_box, "Sinyaller")
        self.tabs.addTab(self.telemetry_tab, "Telemetri")
        self.tabs.addTab(self.diag_panel, "Tanılama / HCA")
        root.addWidget(self.tabs, stretch=1)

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

        export_layout.addSpacing(20)
        export_layout.addWidget(QLabel("Kayıt:"))
        self.record_signals = QComboBox()
        self.record_signals.addItem("cihazda seçili sinyaller", 0)
        self.record_signals.addItem("+ referanslar (id_ref iq_ref)", mask_of(("id", "iq", "id_ref", "iq_ref")))
        self.record_signals.addItem("+ harmonik analizi (Ia Ib Ic θ hız)",
                                    mask_of(("ia", "ib", "ic", "theta", "speed")))
        self.record_signals.addItem("tüm sinyaller", SIG_ALL)
        self.record_signals.setToolTip("Eksik sinyaller yalnızca kayıt süresince eklenir; "
                                       "sonra kendi telemetri ayarınız geri yüklenir")
        export_layout.addWidget(self.record_signals)
        self.record_seconds = QDoubleSpinBox()
        self.record_seconds.setDecimals(1)
        self.record_seconds.setRange(0.1, float(SESSION_CAP_SECONDS))
        self.record_seconds.setValue(10.0)
        self.record_seconds.setSuffix(" s")
        export_layout.addWidget(self.record_seconds)
        self.record_btn = QPushButton("CSV'ye kaydet...")
        self.record_btn.clicked.connect(self._on_record_clicked)
        export_layout.addWidget(self.record_btn)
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

        # Software overcurrent trip (25 A on |ia|, |ib|, |ic|). Checked = trip
        # enabled. Not gated on control_type: the firmware accepts it in
        # open loop and FOC, in every motor state.
        self.oc_btn = QPushButton(OC_BTN_TEXT[None])
        self.oc_btn.setCheckable(True)
        self.oc_btn.setToolTip(OC_BTN_TOOLTIP)
        self.oc_btn.clicked.connect(self._on_oc_clicked)
        self.oc_btn.setEnabled(False)
        grid.addWidget(self.oc_btn, 4, 0, 1, 2)

        self.oc_warn_label = QLabel(OC_WARNING_TEXT)
        self.oc_warn_label.setObjectName("indicatorOn")   # white on red (dark_theme.py)
        self.oc_warn_label.setAlignment(Qt.AlignCenter)
        self.oc_warn_label.setWordWrap(True)
        self.oc_warn_label.setVisible(False)
        grid.addWidget(self.oc_warn_label, 5, 0, 1, 3)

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
            ("ident", "Device"), ("control", "Control mode"),
            ("angle", "Angle source"), ("hca", "HCA"),
            ("focphase", "FOC phase"), ("speedest", "Speed est"),
            ("idq", "id / iq"),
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
        for w in (self.ping_btn, self.stop_btn, self.estop_btn):
            w.setEnabled(on)          # whatever the firmware version
        self._update_version_enabled()
        self._update_foc_enabled()
        self._update_oc_enabled()

    # ----------------------------------------------------------------- FOC
    def _build_foc_box(self):
        self.foc_box = QGroupBox("FOC")
        grid = QGridLayout(self.foc_box)

        grid.addWidget(QLabel("Angle:"), 0, 0)
        self.angle_combo = QComboBox()
        for value in (ANGLE_ENCODERLESS, ANGLE_ENCODER):
            self.angle_combo.addItem(ANGLE_SOURCE_NAMES[value], value)
        self.angle_combo.setToolTip("SET_ANGLE_SOURCE - firmware accepts it only while the motor is "
                                    "STOPPED or FAULT. Encoder mode is not implemented in firmware yet.")
        # `activated` fires only on user interaction, so syncing the combo
        # from STATUS (setCurrentIndex) never re-sends the command.
        self.angle_combo.activated.connect(self._on_angle_source_selected)
        grid.addWidget(self.angle_combo, 0, 1)

        self.hca_btn = QPushButton("HCA: OFF")
        self.hca_btn.setCheckable(True)
        self.hca_btn.setToolTip("SET_HCA on/off")
        self.hca_btn.clicked.connect(self._on_hca_clicked)
        grid.addWidget(self.hca_btn, 0, 2)

        self.foc_msg = QLabel("")
        self.foc_msg.setObjectName("statusLabelError")
        self.foc_msg.setWordWrap(True)
        grid.addWidget(self.foc_msg, 1, 0, 1, 3)
        grid.setColumnStretch(1, 1)
        self.foc_box.setEnabled(False)
        return self.foc_box

    def _foc_available(self) -> bool:
        s = self._last_status
        return (self.worker is not None and self._device_version is not None
                and self._device_version not in ("V1", "V2", "V3")
                and s is not None and s.is_v4 and s.control_type == CONTROL_FOC)

    def _update_foc_enabled(self):
        if not hasattr(self, "foc_box"):
            return
        on = self._foc_available()
        self.foc_box.setEnabled(on)
        if self.worker is None:
            tip = "Not connected"
        elif self._device_version in (None, "V1", "V2", "V3"):
            tip = "Needs V4+ firmware"
        elif self._last_status is not None and self._last_status.control_type != CONTROL_FOC:
            tip = "Open-loop (V/f) firmware: FOC controls disabled"
        else:
            tip = ""
        self.foc_box.setToolTip(tip)

    @property
    def _v6(self) -> bool:
        return self.worker is not None and self._device_version == GUI_VERSION

    def _update_version_enabled(self):
        """Streaming and telemetry need V6; motor commands need firmware whose
        STATUS can be read. E-STOP, Stop Motor and the heartbeat need neither."""
        connected = self.worker is not None
        known = connected and self._device_version is not None
        for w in (self.apply_btn, self.start_btn, self.recal_btn, self.clear_fault_btn):
            w.setEnabled(known)
        self.stream_btn.setEnabled(self._v6)
        self.telemetry_panel.set_available(self._v6 and self._config is not None)
        self.timing_panel.set_available(self._v6)
        self._update_record_enabled()
        # shown once an IDENT has been received that is not ours
        wrong = connected and self._last_ident is not None and not self._v6
        self.mismatch_label.setVisible(wrong)
        if wrong:
            detail = (f"sürüm {self._device_version}: STATUS okunuyor, motor komutları çalışır"
                      if known else "bilinmeyen sürüm: STATUS okunamıyor, motor başlatma da kapalı")
            self.mismatch_label.setText(
                f"FIRMWARE VE GUI UYUŞMUYOR: cihaz '{self._last_ident}', bu GUI {IDENT_STRING} ister ({detail}). "
                "Akış, kayıt ve telemetri ayarları kapalı. E-STOP, Stop Motor ve heartbeat çalışır.")
        if known and self._device_version not in ("V5", "V6"):
            self.diag_panel.set_available(False, "DIAG needs V5+ firmware - connected firmware is "
                                          f"{self._device_version}.")
        else:
            self.diag_panel.set_available(not wrong or known, "DIAG cannot be decoded: unknown firmware version.")

    def _set_visible_signals(self, mask: int):
        """Show the rows of the signals the device sends, filling the columns
        from the top left; hidden columns give their width to the others."""
        visible = [n for n in SIGNAL_NAMES if mask & SIGNAL_BIT[n]]
        if set(visible) == self._visible_signals:
            return
        self._visible_signals = set(visible)
        for row in self.rows.values():
            self._signals_layout.removeWidget(row)
        for i, name in enumerate(visible):
            self._signals_layout.addWidget(self.rows[name], i % 3, i // 3)
        for name, row in self.rows.items():
            row.setVisible(name in self._visible_signals)
        for k in range(3):
            self._signals_layout.setColumnStretch(k, 1 if len(visible) > 3 * k else 0)
            self._signals_layout.setRowStretch(k, 1 if len(visible) > k else 0)
        for name, ref in self._overlays.items():
            self.rows[name].ref_curve.setVisible(ref in self._visible_signals)

    # ----------------------------------------------------- telemetry (V6)
    def _on_apply_config(self, cfg: StreamConfig, then_start=False):
        if not self._v6 or self._config_token is not None or self.recorder.active:
            return
        self._log(f"-> telemetri: {config_text(cfg)}")
        self._config_token = self.worker.request_stream_config(cfg, then_start)
        self.telemetry_panel.set_busy(True)

    def _on_config_result(self, r: ConfigResult):
        self.recorder.on_config_result(r)
        if r.token != self._config_token:
            return
        self._config_token = None
        self.telemetry_panel.set_busy(False)
        if r.outcome == "APPLIED":
            text = "telemetri ayarı cihazda onaylandı"
        else:
            why = {"REJECTED": "cihaz reddetti", "CANCELLED": "durdurma komutu iptal etti",
                   "TIMEOUT": "cihaz onaylamadı"}.get(r.outcome, r.outcome)
            text = f"!! telemetri ayarı uygulanmadı: {why}"
            self.worker.send_command(CMD_STREAM_GET, quiet=True)
        self._log("<- " + text if r.outcome == "APPLIED" else text)
        self.statusBar().showMessage(text)

    def _on_stream_cfg(self, f: StreamCfgFrame):
        changed = f.config != self._config
        self._config, self._config_stream_on = f.config, bool(f.stream_on)
        self.recorder.on_config(f)
        # the settings of a running recording are not the user's: keep the editor
        mine = f.reason == STREAM_REASON_APPLIED and not self.recorder.active
        self.telemetry_panel.set_confirmed(f.config, bool(f.stream_on), take_over=mine)
        if changed:
            self._set_visible_signals(f.config.mask)
        if f.reason == STREAM_REASON_FINISHED:
            self._log("<- aralıklı ölçüm bitti (süre doldu)")
            self.statusBar().showMessage("Aralıklı ölçüm bitti.")
            self._stream_click_time = 0.0
            self._show_streaming(False)
        self._update_version_enabled()

    def _on_device_reset(self):
        self._log("!! cihaz yeniden başladı: telemetri ayarı cihazdan okunuyor")
        self.recorder.on_device_reset()
        self._config = None
        self._next_config_read = 0.0
        self.timing_panel.clear()

    def _poll_device(self):
        """Things the GUI asks for by itself; never in the log."""
        now = time.monotonic()
        if not self._v6:
            return
        if self._config is None and now >= self._next_config_read:
            self._next_config_read = now + CONFIG_READ_RETRY_S
            self.worker.send_command(CMD_STREAM_GET, quiet=True)
        if self.telemetry_tab.isVisible():
            if now >= self._next_timing_poll and not self._timing_pending:
                self._next_timing_poll = now + TIMING_POLL_S
                self._timing_pending = True
                self.worker.send_command(CMD_TIMING_GET, quiet=True)
            self.timing_panel.check_age()

    # ----------------------------------------------------------- recording
    def _update_record_enabled(self):
        r = self.recorder
        running = r.state != "idle"
        self.record_btn.setText("Kaydı bitir" if running else "CSV'ye kaydet...")
        self.record_btn.setEnabled(running or (self._v6 and self._config is not None and not r.active
                                               and self._config_token is None and self._csv_worker is None))
        for w in (self.record_signals, self.record_seconds):
            w.setEnabled(not running)
        self.telemetry_panel.set_locked(r.active)
        idle = self._csv_worker is None and not running
        self.save_csv_btn.setEnabled(idle)
        self.clear_btn.setEnabled(idle)

    def _on_record_clicked(self):
        if self.recorder.state != "idle":
            self.recorder.stop()
            return
        if not self._v6 or self._config is None:
            return
        path, _ = QFileDialog.getSaveFileName(self, "Kaydı CSV olarak sakla", "hca1001_3ph_kayit.csv",
                                              "CSV Files (*.csv)")
        if path:
            self._start_recording(path)

    def _start_recording(self, path):
        # the file dialog has its own event loop: check again
        if not self._v6 or self._config is None or self.recorder.active or self._config_token is not None \
                or self._csv_worker is not None:
            self.statusBar().showMessage("Kayıt başlatılamadı: bağlantı ya da telemetri ayarı hazır değil.")
            return
        seconds = self.record_seconds.value()
        need = seconds * self._config.mean_samples_per_s
        if need > self.session.cap_samples - self.session.n_samples:
            QMessageBox.information(self, "Bellek yetmiyor", "Oturum belleğinde bu kayıt için yer yok. "
                                    "Önce verileri kaydedin, sonra Clear Capture'a basın.")
            return
        mask = self.record_signals.currentData() or self._config.mask
        self._log(f"kayıt başlıyor: {seconds:g} s, {mask_text(mask)}")
        # the button follows STATUS, but knows about a click STATUS doesn't show yet
        self.recorder.start(self.worker, path, mask, seconds, self._config, self.stream_btn.isChecked())
        self._update_record_enabled()

    def _on_record_done(self, path, capture, mask, why):
        if capture is None or capture.n_samples == 0:
            text = f"Kayıt yapılamadı: {why or 'veri yok'}. Dosya yazılmadı."
            self._log("!! " + text)
        else:
            text = f"Kayıt bitti{': ' + why if why else ''} ({capture.n_samples:,} örnek)"
            self._log(text)
            self._start_csv_export(path, [n for n in SIGNAL_NAMES if mask & SIGNAL_BIT[n]], capture)
        self.statusBar().showMessage(text)
        self._update_record_enabled()

    def _reset_foc_widgets(self):
        self.angle_combo.setCurrentIndex(self.angle_combo.findData(ANGLE_ENCODERLESS))
        self._set_hca_button(False)
        self.foc_msg.setText("")

    def _set_hca_button(self, on: bool):
        self.hca_btn.setChecked(on)
        self.hca_btn.setText("HCA: ON" if on else "HCA: OFF")

    def _on_angle_source_selected(self, index: int):
        if self.worker is None:
            return
        value = self.angle_combo.itemData(index)
        self.foc_msg.setText("")
        self._foc_pending[CMD_SET_ANGLE_SOURCE] = value
        self._send_logged(f"SET_ANGLE_SOURCE {value} ({angle_source_name(value)})",
                          self.worker.send_command, CMD_SET_ANGLE_SOURCE, float(value))

    def _on_hca_clicked(self, checked: bool):
        if self.worker is None:
            return
        self._set_hca_button(checked)
        self.foc_msg.setText("")
        self._foc_pending[CMD_SET_HCA] = int(checked)
        self._send_logged(f"SET_HCA {int(checked)}", self.worker.send_command, CMD_SET_HCA,
                          1.0 if checked else 0.0)

    def _revert_foc_widget(self, cmd):
        s = self._last_status
        if cmd == CMD_SET_ANGLE_SOURCE:
            value = s.angle_source if (s is not None and s.is_v4) else ANGLE_ENCODERLESS
            idx = self.angle_combo.findData(value)
            if idx >= 0:
                self.angle_combo.setCurrentIndex(idx)
        elif cmd == CMD_SET_HCA:
            self._set_hca_button(bool(s is not None and s.is_v4 and s.hca_state != HCA_OFF))

    def _on_foc_result(self, r: CommandResult):
        self._foc_pending.pop(r.cmd, None)
        self._foc_result_time = time.monotonic()
        if r.outcome == "OK":
            return
        # Any non-OK outcome (REJECTED / BAD_FRAME / TIMEOUT / CANCELLED):
        # show the device's actual setting again.
        self._revert_foc_widget(r.cmd)
        s = self._last_status
        stopped = s is not None and s.motor_state in (MOTOR_STOPPED, MOTOR_FAULT)
        if r.cmd == CMD_SET_ANGLE_SOURCE:
            if r.outcome == "REJECTED" and r.param == float(ANGLE_ENCODER) and stopped:
                msg = MSG_ENCODER_NOT_IMPLEMENTED
            elif r.outcome == "REJECTED" and not stopped:
                msg = "Açı kaynağı yalnızca motor dururken (STOPPED / FAULT) değiştirilebilir"
            else:
                msg = f"SET_ANGLE_SOURCE {r.outcome}"
        else:
            msg = f"SET_HCA {r.outcome}"
        self.foc_msg.setText(msg)
        self.statusBar().showMessage(f"{msg} - selector reverted to the device's setting.")
        self._log(f"!! {msg} (reverted to device setting)")

    def _update_foc_status(self, s: StatusFrame):
        v = self._status_values
        if not s.is_v4:
            na = f"n/a ({self._device_version or 'legacy'} firmware)"
            for key in ("angle", "hca", "focphase", "speedest", "idq"):
                v[key].setText(na)
        else:
            v["angle"].setText(angle_source_name(s.angle_source))
            v["hca"].setText(hca_state_name(s.hca_state))
            v["focphase"].setText(foc_phase_name(s.foc_phase))
            v["speedest"].setText(f"{s.speed_est_rpm:.1f} rpm")
            v["idq"].setText(f"{s.id_A:+.3f} / {s.iq_A:+.3f} A")
            # Keep the widgets in step with the device, except while one of
            # our own SET_* commands is in flight (or just answered).
            if time.monotonic() - self._foc_result_time > FOC_SYNC_HOLDOFF_S:
                if CMD_SET_ANGLE_SOURCE not in self._foc_pending:
                    idx = self.angle_combo.findData(s.angle_source)
                    if idx >= 0 and idx != self.angle_combo.currentIndex():
                        self.angle_combo.setCurrentIndex(idx)
                if CMD_SET_HCA not in self._foc_pending:
                    on = s.hca_state != HCA_OFF
                    if on != self.hca_btn.isChecked():
                        self._set_hca_button(on)
        self._update_foc_enabled()

    # ------------------------------------------------- software OC trip
    def _oc_available(self) -> bool:
        s = self._last_status
        return self.worker is not None and s is not None and s.prot_flags is not None

    def _update_oc_enabled(self):
        if not hasattr(self, "oc_btn"):
            return
        self.oc_btn.setEnabled(self._oc_available())
        if self.worker is None:
            tip = "Not connected"
        elif self._last_status is None:
            tip = "Waiting for STATUS"
        elif self._last_status.prot_flags is None:
            tip = "Needs V4+ firmware (legacy STATUS has no prot_flags byte)"
        else:
            tip = None
        self.oc_btn.setToolTip(tip if tip is not None else OC_BTN_TOOLTIP)

    def _set_oc_button(self, enabled):
        """enabled: True = trip on, False = trip off, None = unknown."""
        self.oc_btn.setChecked(bool(enabled))
        self.oc_btn.setText(OC_BTN_TEXT[enabled])
        _set_style_name(self.oc_btn, "dangerButton" if enabled is False else "")

    def _reset_oc_widgets(self):
        self._oc_pending = None
        self._last_oc_disabled = None
        self._set_oc_button(None)
        self.oc_warn_label.setVisible(False)

    def _on_oc_clicked(self, checked: bool):
        # Qt has already toggled the button: checked = the user wants the trip ON.
        if self.worker is None:
            return
        if not checked:
            reply = QMessageBox.warning(
                self, "Aşırı akım korumasını kapat",
                f"Yazılım aşırı akım koruması ({OC_TRIP_LIMIT_A:g} A, |ia| / |ib| / |ic|) "
                "devre dışı bırakılacak.\n\n"
                "Bundan sonra yalnızca inverterin kendi donanım akım kesmesi ve sigortası "
                "koruma sağlar. Firmware bir sonraki açılışta korumayı yeniden açar.\n\n"
                "Devam edilsin mi?",
                QMessageBox.Ok | QMessageBox.Cancel, QMessageBox.Cancel)
            if reply != QMessageBox.Ok:
                s = self._last_status
                self._set_oc_button(None if s is None or s.prot_flags is None
                                    else not s.oc_trip_disabled)
                self.statusBar().showMessage("Aşırı akım koruması: iptal edildi, değişiklik yok.")
                return
            if self.worker is None:   # link dropped while the dialog was open
                return
        self._set_oc_button(checked)
        self._oc_pending = checked
        self._send_logged(f"SET_OC_TRIP {int(checked)} (OC koruma {'AÇIK' if checked else 'KAPALI'})",
                          self.worker.send_command, CMD_SET_OC_TRIP, 1.0 if checked else 0.0)

    def _on_oc_result(self, r: CommandResult):
        self._oc_pending = None
        self._oc_result_time = time.monotonic()
        if r.outcome == "OK":
            return
        # REJECTED / BAD_FRAME / TIMEOUT / CANCELLED / WRITE_ERROR: show the
        # device's actual setting again.
        s = self._last_status
        self._set_oc_button(None if s is None or s.prot_flags is None else not s.oc_trip_disabled)
        msg = f"SET_OC_TRIP {r.outcome}"
        self.statusBar().showMessage(f"{msg} - OC koruma butonu cihazın durumuna döndü.")
        self._log(f"!! {msg} (reverted to device setting)")

    def _update_oc_status(self, s: StatusFrame):
        disabled = s.oc_trip_disabled
        if disabled is None:     # legacy STATUS: no prot_flags byte
            self.oc_warn_label.setVisible(False)
            self._set_oc_button(None)
            self._last_oc_disabled = None
            self._update_oc_enabled()
            return
        # The warning follows STATUS on every frame, whatever is in flight.
        self.oc_warn_label.setVisible(disabled)
        if disabled != self._last_oc_disabled:
            if self._last_oc_disabled is not None or disabled:
                self._log("!! device: software OC trip DISABLED" if disabled
                          else "device: software OC trip enabled")
            self._last_oc_disabled = disabled
        if self._oc_pending is None and time.monotonic() - self._oc_result_time > FOC_SYNC_HOLDOFF_S:
            want = not disabled
            if self.oc_btn.isChecked() != want or self.oc_btn.text() != OC_BTN_TEXT[want]:
                self._set_oc_button(want)
        self._update_oc_enabled()

    def _on_trigger_source_changed(self):
        name = self.trigger_source.currentData()
        lo, hi = -32768 * SIGNAL_SCALE[name], 32767 * SIGNAL_SCALE[name]
        self.trigger_level.setRange(lo, hi)
        self.trigger_level.setSuffix(" " + SIGNAL_UNITS[name])
        self.trigger_level.setSingleStep({"deg": 10.0, "rpm": 50.0}.get(SIGNAL_UNITS[name], 0.1))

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
        if s is None:
            # unknown firmware: its STATUS cannot be read, so assume the worst
            return self._last_ident is not None and self._device_version is None
        return s.motor_state not in (MOTOR_STOPPED, MOTOR_FAULT)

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
            if self._last_status is not None:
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
        self._device_version = None
        self._last_ident = None
        self._config = None
        self._config_token = None
        self._next_config_read = 0.0
        self._timing_pending = False
        self._status_values["ident"].setText("identifying...")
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
        # The worker identifies the firmware by itself (internal PING on
        # connect, retried while no STATUS decodes); see _on_ident.
        self._gui_update_timer.start(GUI_UPDATE_INTERVAL_MS)

    def _on_disconnected(self):
        self._gui_update_timer.stop()
        self.status_label.setText("Disconnected")
        _set_style_name(self.status_label, "statusLabel")
        self.connect_btn.setText("Connect")
        self.connect_btn.setEnabled(True)
        self._set_controls_enabled(False)
        self._show_streaming(False)
        for key in ("link", "heartbeat"):
            self._status_values[key].setText("disconnected")
            _set_style_name(self._status_values[key], "statsLabel")
        self.worker = None
        self.recorder.link_closed()
        self._config = None
        self._config_token = None
        self.telemetry_panel.set_busy(False)
        self.telemetry_panel.set_confirmed(None)
        self._update_version_enabled()
        self._foc_pending.clear()
        self._reset_foc_widgets()
        self._update_foc_enabled()
        self._reset_oc_widgets()
        self._update_oc_enabled()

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
        # The worker's automatic identification PINGs are not logged; only
        # log an IDENT the user asked for, or one that changed.
        if self._ping_pending or ident != self._last_ident:
            self._log(f"<- IDENT '{ident}'")
        self._last_ident = ident
        version = ident_version(ident)
        new = version != self._device_version
        self._device_version = version
        label = self._status_values["ident"]
        if version == GUI_VERSION:
            msg = f"Device identified: {ident} (protocol {version})"
            label.setText(f"{ident} ({version})")
            _set_style_name(label, "statusLabelOk")
            if new:
                self.recorder.resume(self.worker)
                self._config = None
                self._next_config_read = 0.0       # _poll_device asks for the telemetry settings
        elif version is not None:
            msg = f"Firmware {version} does not match this GUI ({GUI_VERSION}): no streaming, no telemetry settings"
            label.setText(f"{ident} ({version}, uyuşmuyor)")
            _set_style_name(label, "statusLabelError")
        else:
            msg = f"Unsupported firmware version: device ident '{ident}', this GUI needs {IDENT_STRING}"
            label.setText(f"'{ident}' (desteklenmiyor)")
            _set_style_name(label, "statusLabelError")
        if new and version != GUI_VERSION:
            self._log(f"ERROR: {msg}")
        if version in (None, "V1", "V2", "V3"):
            self._reset_foc_widgets()
        self._update_version_enabled()
        self._update_foc_enabled()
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
        if not self._v6:
            self._show_streaming(False)
            return
        self._stream_click_time = time.monotonic()
        self._show_streaming(checked)
        if not checked:
            self._send_logged("STREAM_STOP", self.worker.stop_streaming)
            self.recorder.stop(stream_stopped=True)
            return
        panel = self.telemetry_panel
        if panel.dirty and panel.config().problem() is None and not self.recorder.active \
                and self._config_token is None:
            # what is on screen is what the user wants to see
            self._on_apply_config(panel.config(), then_start=True)
        else:
            self._send_logged("STREAM_START", self.worker.start_streaming)

    def _show_streaming(self, on: bool):
        self.stream_btn.setChecked(on)
        self.stream_btn.setText("Stop Streaming" if on else "Start Streaming")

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
        self.recorder.on_command_result(r)
        if r.cmd == CMD_TIMING_GET:
            self._timing_pending = False
        if r.quiet:          # polling, or a step of a settings change (see _on_config_result)
            return
        name = cmd_name(r.cmd)
        if r.cmd in (CMD_SET_SPEED, CMD_SET_RAMP, CMD_SET_OC_TRIP) and r.param == r.param:  # not NaN
            name += f" {r.param:g}"
        if r.unsolicited:
            text = f"<- unsolicited ACK {name}: {r.outcome}"
        else:
            text = f"<- {name}: {r.outcome}"
        self._log(text)
        self.statusBar().showMessage(text.replace("<- ", "ACK ", 1))
        if r.cmd == CMD_MOTOR_START and r.outcome == "CANCELLED":
            self.statusBar().showMessage("MOTOR_START cancelled: a set-point was not accepted, or stop was pressed.")
        if r.cmd in (CMD_SET_ANGLE_SOURCE, CMD_SET_HCA) and not r.unsolicited:
            self._on_foc_result(r)
        if r.cmd == CMD_SET_OC_TRIP and not r.unsolicited:
            self._on_oc_result(r)

    # -------------------------------------------------------------- Status
    def _on_status(self, s: StatusFrame):
        if self._last_status is not None and self._last_status.timestamp_ms - s.timestamp_ms > 0 \
                and self._last_status.timestamp_ms - s.timestamp_ms < 0x80000000 and self._v6:
            self._on_device_reset()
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
            elif new_bits & FAULT_OBSERVER_LOST:
                self.statusBar().showMessage(
                    "Observer lost: the sensorless angle estimate became invalid and the motor was stopped."
                )
        self._last_fault_flags = s.fault_flags
        _set_style_name(v["faults"], "statusLabelError" if s.fault_flags else "statsLabel")
        v["speed"].setText(f"{s.speed_ref_rpm:.1f} / {s.speed_applied_rpm:.1f} rpm")
        v["ramp"].setText(f"{s.ramp_rpm_per_s:.1f} rpm/s")
        v["vamp"].setText(f"{s.v_amp:.2f} V")
        v["isr"].setText(f"{s.isr_time_us:.2f} / {s.isr_time_max_us:.2f} us")
        v["offsets"].setText(" / ".join(f"{o:.1f}" for o in s.offsets))
        v["stream"].setText("ON" if s.stream_on else "off")
        v["control"].setText(control_type_name(s.control_type))
        _set_style_name(v["control"], "statsLabel" if s.control_type in CONTROL_TYPE_NAMES else "statusLabelWarn")
        v["timestamp"].setText(f"{s.timestamp_ms / 1000:.1f} s")
        self._update_foc_status(s)
        self._update_oc_status(s)
        if self._config is not None and self._config_stream_on != bool(s.stream_on):
            self._config_stream_on = bool(s.stream_on)
            self.telemetry_panel.set_confirmed(self._config, self._config_stream_on)

        # Keep the stream button in step with the device (e.g. after a
        # firmware reset), but don't override a click that's still in flight.
        if time.monotonic() - self._stream_click_time > STREAM_BUTTON_HOLDOFF_S:
            on = bool(s.stream_on)
            if self.stream_btn.isChecked() != on:
                self._show_streaming(on)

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
        diags = []
        for ev in self.worker.drain_events():
            if isinstance(ev, StatusFrame):
                self._on_status(ev)
            elif isinstance(ev, CommandResult):
                self._on_command_result(ev)
            elif isinstance(ev, IdentFrame):
                self._on_ident(ev.ident)
            elif isinstance(ev, DiagFrame):
                diags.append(ev)
            elif isinstance(ev, StreamCfgFrame):
                self._on_stream_cfg(ev)
            elif isinstance(ev, ConfigResult):
                self._on_config_result(ev)
            elif isinstance(ev, TimingFrame):
                self.timing_panel.show_frame(ev)
        if diags:
            self.diag_panel.add_frames(diags)   # one redraw per GUI tick, not per frame
        batch = self.worker.drain_stream()
        if batch is not None:
            self._on_stream(batch)
        self.recorder.poll()
        self._poll_device()
        self._update_record_enabled()
        self._update_link_indicator()
        self._update_heartbeat_indicator()
        parser = self.worker.parser
        dropped = parser.dropped_frames - self._dropped_baseline
        text = f"{dropped:,}"
        if parser.bad_checksum or parser.bad_header:
            text += f"   (bad frames: {parser.bad_checksum + parser.bad_header:,})"
        self._status_values["dropped"].setText(text)
        _set_style_name(self._status_values["dropped"], "statusLabelWarn" if dropped else "statsLabel")

    def _on_stream(self, batch):
        self.live.append(batch)
        if not self.session.full:
            self.session.append(batch)
            if self.session.full and not self._session_cap_reported:
                self._session_cap_reported = True
                self.statusBar().showMessage(
                    f"Session buffer full ({SESSION_CAP_SECONDS // 60} min at {SAMPLE_RATE_HZ / 1000:.0f} kHz) - "
                    "save, then Clear Capture to continue capturing."
                )
        self._redraw()

    def _redraw(self):
        if len(self.live) < 2:
            return
        shown = [(name, row) for name, row in self.rows.items() if name in self._visible_signals]
        if not shown:
            return
        max_window = max(row.window_samples() for _, row in shown)
        trig_on = self.trigger_enable.isChecked()
        # One snapshot for all rows so they stay time-aligned with each other.
        # Windows are lengths of time (control ticks), not numbers of samples:
        # lost frames and the pauses of the interval mode show as gaps.
        snap = self.live.last(len(self.live) if trig_on else max_window)
        now = int(snap.tick[-1]) + 1

        # Trigger: the most recent edge crossing that still leaves a full
        # window's worth of time after it, so every row -- each of which may
        # have a different window length -- can be sliced from the exact same
        # point in time and stay aligned with one another.
        trig_tick = None
        if trig_on:
            source = self.trigger_source.currentData()
            col = SIGNAL_NAMES.index(source)
            level_raw = self.trigger_level.value() / SIGNAL_SCALE[source]
            trig_tick = self._find_trigger(snap, col, self.trigger_edge.currentText(), level_raw, max_window)
            self.trigger_status_label.setText(
                "Triggered" if trig_tick is not None else
                "Waiting for trigger..." if source in self._visible_signals else
                f"{SHORT_NAMES[source]} akışta yok (Telemetri sekmesi)")
        else:
            self.trigger_status_label.setText("")

        for name, row in shown:
            start = now - row.window_samples() if trig_tick is None else trig_tick
            view = type(snap)(*(a[slice(*np.searchsorted(snap.tick, (start, start + row.window_samples())))]
                                for a in snap))
            # t = 0 is the trigger, or tick 0 of the device's counter
            self._draw(row.curve, view, name, trig_tick or 0)
            ref = self._overlays.get(name)
            if ref in self._visible_signals:
                self._draw(row.ref_curve, view, ref, trig_tick or 0)
            row.set_trigger_marker(0.0 if trig_tick is not None else None)
            self._update_stats(row, view, name)

        self.samples_label.setText(
            f"{self.session.n_samples:,} samples captured "
            f"({self.session.n_samples / SAMPLE_RATE_HZ:.1f} s of {SESSION_CAP_SECONDS} s max)"
        )

    @staticmethod
    def _signal(view, name):
        """(tick, value in engineering units, piece) of the samples that carry the signal."""
        k = SIGNAL_NAMES.index(name)
        ok = (view.mask >> k) & 1 != 0
        return view.tick[ok], view.samples[ok, k].astype(np.float64) * SIGNAL_SCALE[name], view.piece[ok]

    def _draw(self, curve, view, name, tick0):
        tick, y, piece = self._signal(view, name)
        i = minmax_indices(y, MAX_PLOT_POINTS)
        joined = np.ones(len(i), dtype=np.int32)
        joined[:-1] = piece[i[1:]] == piece[i[:-1]]      # no line across a gap
        curve.setData((tick[i] - tick0) / SAMPLE_RATE_HZ, y[i], connect="all" if joined.all() else joined)

    def _update_stats(self, row, view, name):
        """Mean etc. over the longest gap-free piece on screen."""
        _, y, piece = self._signal(view, name)
        if not y.size:
            row.stats_label.setText("Mean -  RMS -  Pk-Pk -")
            return
        start, end = pieces(piece)
        k = len(start) - 1 - int(np.argmax((end - start)[::-1]))
        part = y[start[k]:end[k]]
        note = f"   ({len(part)} örneklik kesintisiz parça)" if len(start) > 1 else ""
        row.set_stats(float(part.mean()), float(np.sqrt(np.mean(part * part))), float(part.max() - part.min()), note)

    @staticmethod
    def _find_trigger(view, col: int, edge: str, level: float, window: int):
        """Tick of the most recent edge crossing that still leaves `window`
        ticks after it, or None. If the pieces are shorter than that (interval
        mode), the first crossing of the newest finished piece."""
        ok = (view.mask >> col) & 1 != 0
        y, piece, tick = view.samples[ok, col], view.piece[ok], view.tick[ok]
        if len(y) < 2:
            return None
        prev, cur = y[:-1], y[1:]
        if edge == "Rising":
            hit = (prev < level) & (cur >= level)
        else:
            hit = (prev > level) & (cur <= level)
        hits = np.flatnonzero(hit & (piece[1:] == piece[:-1])) + 1
        if hits.size == 0:
            return None
        start, end = pieces(piece)
        full = hits[end[np.searchsorted(end, hits, side="right")] - hits >= window]
        if full.size:
            return int(tick[full[-1]])
        finished = hits[hits < start[-1]]
        if finished.size == 0:
            return None
        return int(tick[finished[piece[finished] == piece[finished[-1]]][0]])

    def _get_live_buffer(self, name: str, n: int):
        """Newest gap-free samples of one signal (up to n), for the FFT."""
        if len(self.live) == 0:
            return None
        return self.live.gap_free(SIGNAL_NAMES.index(name), n).astype(np.float64) * SIGNAL_SCALE[name]

    # ---------------------------------------------------------------- FFT
    def _open_fft_window(self, name, label):
        win = FFTWindow(name, label, self._get_live_buffer, parent=self, unit=SIGNAL_UNITS[name])
        win.destroyed.connect(lambda: self._fft_windows.remove(win) if win in self._fft_windows else None)
        self._fft_windows.append(win)
        win.show()

    # ------------------------------------------------------------- Export
    def _selected_signals(self):
        """Checked and on screen."""
        return [name for name, row in self.rows.items()
                if row.checkbox.isChecked() and name in self._visible_signals]

    def _clear_capture(self):
        if self._csv_worker is not None or self.recorder.state != "idle":
            return
        self.session.clear()
        self.live.clear()
        self._session_cap_reported = False
        if self.worker is not None:
            self._dropped_baseline = self.worker.parser.dropped_frames
        for row in self.rows.values():
            row.curve.setData([], [])
            if row.ref_curve is not None:
                row.ref_curve.setData([], [])
        self.diag_panel.clear()
        self.samples_label.setText("0 samples captured")
        self.statusBar().showMessage("Capture cleared.")

    def _save_csv(self):
        if self._csv_worker is not None:
            QMessageBox.information(self, "Export in progress", "A CSV export is already running.")
            return

        if self.session.n_frames == 0:
            QMessageBox.information(self, "No data", "No samples captured yet.")
            return
        # every checked signal that has been captured, also one that is not streamed any more
        selected = [n for n, row in self.rows.items() if row.checkbox.isChecked()]
        present = [n for n in selected if self.session.mask & SIGNAL_BIT[n]]
        if not present:
            QMessageBox.information(self, "Nothing selected", "Check at least one captured signal to export.")
            return
        missing = [n for n in self._visible_signals if n in selected and n not in present]
        if missing:
            self._log("CSV: yakalanan veride yok: " + ", ".join(SHORT_NAMES[n] for n in missing))
        selected = present

        path, _ = QFileDialog.getSaveFileName(self, "Save CSV", "hca1001_3ph_currents.csv", "CSV Files (*.csv)")
        if not path:
            return
        self._start_csv_export(path, selected)

    def _start_csv_export(self, path, selected, capture=None):
        # Views of rows already written; the session store is append-only and
        # Clear Capture is disabled until the export finishes, so the export
        # thread can read them without a copy.
        if capture is None:
            capture = self.session.snapshot()
        self.statusBar().showMessage(f"Saving {capture.n_samples:,} rows to {path} ...")

        self._csv_worker = CsvExportWorker(path, capture, selected)
        self._update_record_enabled()
        self._csv_worker.finished_ok.connect(self._on_csv_saved)
        self._csv_worker.failed.connect(self._on_csv_failed)
        self._csv_worker.progress.connect(
            lambda pct: self.statusBar().showMessage(f"Saving CSV to {path} ... {pct}%")
        )
        self._csv_worker.start()

    def _on_csv_saved(self, path, row_count):
        self._csv_worker.wait()
        self._csv_worker = None
        self._update_record_enabled()
        self.statusBar().showMessage(f"Saved {row_count:,} rows to {path}")

    def _on_csv_failed(self, message):
        self._csv_worker.wait()
        self._csv_worker = None
        self._update_record_enabled()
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
