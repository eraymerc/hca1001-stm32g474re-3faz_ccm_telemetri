""""Telemetri" settings (protocol V6): which signals the device sends, in real
time or as one gap-free window every period.

The widgets only edit a request. What counts is the line "Cihazdaki ayar",
which shows the device's own STREAM_CFG frame; MainWindow passes it in with
set_confirmed(). Times are entered in ms / s and rounded to whole control
ticks (samples).
"""

from PyQt5.QtCore import pyqtSignal
from PyQt5.QtWidgets import (
    QCheckBox, QComboBox, QDoubleSpinBox, QGridLayout, QGroupBox, QHBoxLayout, QLabel, QPushButton, QVBoxLayout,
)

from export_worker import csv_row_bytes
from protocol import (
    LINK_BYTES_PER_S, SAMPLE_RATE_HZ, SIG_ALL, SIG_BOOT, SIGNAL_BIT, SIGNAL_LABELS, SIGNAL_NAMES,
    STATUS_DIAG_BYTES_PER_S, STREAM_MODE_INTERVAL, STREAM_MODE_REALTIME, STREAM_PERIOD_MAX, StreamConfig,
    mask_of, names_of,
)

PRESETS = (
    ("Varsayılan (Ia Ib Ic id iq hız)", SIG_BOOT),
    ("Faz akımları (Ia Ib Ic)", mask_of(("ia", "ib", "ic"))),
    ("dq + referanslar", mask_of(("id", "iq", "id_ref", "iq_ref"))),
    ("Harmonik analizi (Ia Ib Ic θ hız)", mask_of(("ia", "ib", "ic", "theta", "speed"))),
    ("Tümü", SIG_ALL),
)
CUSTOM_PRESET = "Özel"
SHORT_NAMES = {n: SIGNAL_LABELS[n].split(" (")[0] for n in SIGNAL_NAMES}


class _Spin(QDoubleSpinBox):
    """Fine enough for single samples, without a tail of zeros."""

    def textFromValue(self, v):
        text, point = super().textFromValue(v), self.locale().decimalPoint()
        return text.rstrip("0").rstrip(point) if point in text else text


def to_samples(seconds: float) -> int:
    return int(round(seconds * SAMPLE_RATE_HZ))


def _time(samples: int) -> str:
    t = samples / SAMPLE_RATE_HZ
    return f"{t * 1000:.4g} ms" if t < 1 else f"{t:.6g} s"


def mask_text(mask: int) -> str:
    return " ".join(SHORT_NAMES[n] for n in names_of(mask))


def config_text(c: StreamConfig) -> str:
    if c.mode == STREAM_MODE_INTERVAL:
        run = f"{_time(c.duration)} ({c.windows} pencere)" if c.duration else "durdurulana kadar"
        how = f"aralıklı: {_time(c.period)} arayla {_time(c.window)} ({c.window} örnek), {run}"
    else:
        how = "gerçek zamanlı"
    return f"{mask_text(c.mask)}  |  {how}"


def load_text(c: StreamConfig) -> str:
    """Link load and file size of a valid setting."""
    peak = (c.peak_bytes_per_s + STATUS_DIAG_BYTES_PER_S) / LINK_BYTES_PER_S
    text = f"Hat (8 Mbaud): {c.peak_bytes_per_s / 1000:.0f} kB/s, %{100 * peak:.0f} dolu"
    if c.mode == STREAM_MODE_INTERVAL:
        text = (f"Hat (8 Mbaud): pencerede {c.peak_bytes_per_s / 1000:.0f} kB/s (%{100 * peak:.0f} dolu), "
                f"ortalama {c.mean_bytes_per_s / 1000:.3g} kB/s")
    csv = c.mean_samples_per_s * csv_row_bytes(len(names_of(c.mask)))
    return f"{text}\nCSV: yaklaşık {csv * 60 / 1e6:.3g} MB/dakika"


class TelemetryPanel(QGroupBox):
    applyRequested = pyqtSignal(object)     # StreamConfig
    readRequested = pyqtSignal()

    def __init__(self, parent=None):
        super().__init__("Telemetri ayarları", parent)
        self.confirmed: StreamConfig | None = None
        self._available = False
        self._locked = False
        self._busy = False
        root = QVBoxLayout(self)

        row = QHBoxLayout()
        row.addWidget(QLabel("Hazır seçim:"))
        self.preset = QComboBox()
        for name, mask in PRESETS:
            self.preset.addItem(name, mask)
        self.preset.addItem(CUSTOM_PRESET, None)
        self.preset.activated.connect(self._on_preset)
        row.addWidget(self.preset, stretch=1)
        root.addLayout(row)

        grid = QGridLayout()
        self.boxes = {}
        for i, n in enumerate(SIGNAL_NAMES):
            box = QCheckBox(SIGNAL_LABELS[n])
            box.toggled.connect(self._changed)
            grid.addWidget(box, i // 3, i % 3)
            self.boxes[n] = box
        root.addLayout(grid)

        form = QGridLayout()
        form.addWidget(QLabel("Mod:"), 0, 0)
        self.mode = QComboBox()
        self.mode.addItem("Gerçek zamanlı (her örnek)", STREAM_MODE_REALTIME)
        self.mode.addItem("Aralıklı (pencere pencere)", STREAM_MODE_INTERVAL)
        self.mode.currentIndexChanged.connect(self._changed)
        form.addWidget(self.mode, 0, 1, 1, 3)
        self.window = self._spin(form, 1, 0, "Pencere:", " ms", 0.034, 60_000.0, 100.0, 3,
                                 "Kesintisiz ölçülen süre")
        self.period = self._spin(form, 1, 2, "Aralık:", " s", 0.001, STREAM_PERIOD_MAX / SAMPLE_RATE_HZ, 1.0, 5,
                                 "Bir pencerenin başından sonrakinin başına kadar geçen süre")
        self.duration = self._spin(form, 2, 0, "Toplam süre:", " s", 0.0, 100_000.0, 0.0, 5,
                                   "Bu süre dolunca cihaz akışı kendisi durdurur; 0 = durdurulana kadar")
        self.duration.setSpecialValueText("durdurulana kadar")
        form.setColumnStretch(1, 1)
        form.setColumnStretch(3, 1)
        root.addLayout(form)

        self.load_label = QLabel("")
        self.load_label.setObjectName("statsLabel")
        self.load_label.setWordWrap(True)
        root.addWidget(self.load_label)
        self.problem_label = QLabel("")
        self.problem_label.setObjectName("statusLabelError")
        self.problem_label.setWordWrap(True)
        root.addWidget(self.problem_label)

        row = QHBoxLayout()
        self.apply_btn = QPushButton("Uygula")
        self.apply_btn.setToolTip("Ayarı cihaza gönder; cihaz onaylayınca aşağıda görünür")
        self.apply_btn.clicked.connect(lambda: self.applyRequested.emit(self.config()))
        row.addWidget(self.apply_btn)
        self.read_btn = QPushButton("Cihazdan oku")
        self.read_btn.setToolTip("Gönderilmemiş değişiklikleri bırak, cihazdaki ayarı göster")
        self.read_btn.clicked.connect(self._on_read)
        row.addWidget(self.read_btn)
        row.addStretch(1)
        root.addLayout(row)

        root.addWidget(QLabel("Cihazdaki ayar:"))
        self.confirmed_label = QLabel("-")
        self.confirmed_label.setObjectName("statusLabelOk")
        self.confirmed_label.setWordWrap(True)
        root.addWidget(self.confirmed_label)
        root.addStretch(1)
        self._load(StreamConfig())
        self._changed()

    def _spin(self, form, r, c, title, suffix, lo, hi, value, decimals, tip):
        form.addWidget(QLabel(title), r, c)
        s = _Spin()
        s.setDecimals(decimals)
        s.setRange(lo, hi)
        s.setValue(value)
        s.setSuffix(suffix)
        s.setToolTip(tip)
        s.valueChanged.connect(self._changed)
        form.addWidget(s, r, c + 1)
        return s

    # ---------------------------------------------------------- editing
    def config(self) -> StreamConfig:
        """What the widgets ask for."""
        mask = mask_of(n for n, b in self.boxes.items() if b.isChecked())
        if self.mode.currentData() == STREAM_MODE_REALTIME:
            return StreamConfig(mask)
        return StreamConfig(mask, STREAM_MODE_INTERVAL, to_samples(self.window.value() / 1000.0),
                            min(to_samples(self.period.value()), STREAM_PERIOD_MAX),
                            to_samples(self.duration.value()))

    @property
    def dirty(self) -> bool:
        """The widgets differ from what the device has confirmed."""
        return self.confirmed is not None and self.config() != self._shown

    def _load(self, c: StreamConfig):
        widgets = (*self.boxes.values(), self.mode, self.window, self.period, self.duration)
        for w in widgets:
            w.blockSignals(True)
        for n, b in self.boxes.items():
            b.setChecked(bool(c.mask & SIGNAL_BIT[n]))
        self.mode.setCurrentIndex(self.mode.findData(c.mode))
        # don't turn a typed "20 ms" into the "19,998 ms" it was rounded to
        if c.mode == STREAM_MODE_INTERVAL and self.config()[2:] != c[2:]:
            self.window.setValue(c.window / SAMPLE_RATE_HZ * 1000.0)
            self.period.setValue(c.period / SAMPLE_RATE_HZ)
            self.duration.setValue(c.duration / SAMPLE_RATE_HZ)
        for w in widgets:
            w.blockSignals(False)
        # rounded by the spin boxes: compare edits with this, not with c
        self._shown = self.config()

    def _on_preset(self, index):
        mask = self.preset.itemData(index)
        if mask is not None:
            for n, b in self.boxes.items():
                b.setChecked(bool(mask & SIGNAL_BIT[n]))
        self._changed()

    def _on_read(self):
        if self.confirmed is not None:
            self._load(self.confirmed)
            self._changed()
        self.readRequested.emit()

    def _changed(self, *_):
        c = self.config()
        interval = c.mode == STREAM_MODE_INTERVAL
        for w in (self.window, self.period, self.duration):
            w.setEnabled(interval)
        i = self.preset.findData(c.mask)
        self.preset.setCurrentIndex(i if i >= 0 else self.preset.count() - 1)
        problem = c.problem()
        self.problem_label.setText(f"Geçersiz: {problem}" if problem else
                                   "Değişiklikler henüz gönderilmedi (Uygula)" if self.dirty else "")
        self.problem_label.setVisible(bool(self.problem_label.text()))
        self.load_label.setText("" if problem else load_text(c))
        self._update_enabled()

    # ----------------------------------------------------------- device
    def set_confirmed(self, c: StreamConfig | None, stream_on: bool = False, take_over: bool = False):
        """The device's settings (None = unknown). Unsent edits are kept
        unless take_over."""
        dirty = self.dirty
        self.confirmed = c
        if c is None:
            self.confirmed_label.setText("-")
        else:
            self.confirmed_label.setText(config_text(c) + ("  |  akış açık" if stream_on else "  |  akış kapalı"))
            if take_over or not dirty:
                self._load(c)
        self._changed()

    def set_available(self, on: bool):
        self._available = on
        self._update_enabled()

    def set_locked(self, on: bool):
        """While a recording has changed the settings."""
        self._locked = on
        self._update_enabled()

    def set_busy(self, on: bool):
        """A settings change is on its way to the device."""
        self._busy = on
        self._update_enabled()

    def _update_enabled(self):
        if not hasattr(self, "read_btn"):
            return
        self.setEnabled(self._available)
        edit = self._available and not self._locked
        for w in (self.preset, self.mode, *self.boxes.values()):
            w.setEnabled(edit)
        for w in (self.window, self.period, self.duration):
            w.setEnabled(edit and self.mode.currentData() == STREAM_MODE_INTERVAL)
        ready = edit and not self._busy
        self.read_btn.setEnabled(ready)
        self.apply_btn.setEnabled(ready and self.config().problem() is None)
        self.apply_btn.setText("Gönderiliyor..." if self._busy else "Uygula")
