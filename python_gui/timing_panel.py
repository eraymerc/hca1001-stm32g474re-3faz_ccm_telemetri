""""PWM zamanlaması" (protocol V6 TIMING): is the control ISR done in time?

Each control tick belongs to one TIM8 update (peak or valley of the centre-
aligned count). The ISR writes the PWM compare values, which the timer takes
over at the NEXT update, `arr` timer ticks later. Written after that, the
voltage reaches the motor one half PWM period late and the observer pairs
voltage and current wrongly. The firmware records the position of the write
for up to 65536 energised ticks after a restart.
"""

import time

from PyQt5.QtCore import pyqtSignal
from PyQt5.QtWidgets import QGridLayout, QGroupBox, QHBoxLayout, QLabel, QPushButton, QVBoxLayout

from protocol import TIMING_MEAS_N, TimingFrame, foc_phase_name, hca_state_name

TIMER_MHZ = 170.0
MIN_TICKS = 30_000            # ~1 s; fewer say little about the worst case
MIN_MARGIN = 0.10             # of the budget
STALE_S = 3.0


def timing_verdict(t: TimingFrame):
    """(text, label style)"""
    if not t.built:
        return "ÖLÇÜM YOK: firmware LOOP_TIMING_MEAS = 0 ile derlenmiş", "statusLabelWarn"
    if t.n_late > 0:
        return (f"GEÇ: {t.n_late:,} adımda PWM değeri bir sonraki güncellemeden sonra yazıldı",
                "statusLabelError")
    if t.n < MIN_TICKS:
        return f"YETERSİZ ÖRNEK: motor çalışırken en az {MIN_TICKS:,} adım gerekli", "statusLabelWarn"
    if t.n_hca == 0:
        return "HCA ÖLÇÜLMEDİ: en uzun durum HCA açıkken; açıp yeniden ölçün", "statusLabelWarn"
    if t.margin < MIN_MARGIN * t.arr:
        return f"UYARI: pay, bütçenin yalnızca %{100 * t.margin / t.arr:.1f} kadarı (en az %{100 * MIN_MARGIN:.0f} olmalı)", \
            "statusLabelWarn"
    return f"UYGUN: pay, bütçenin %{100 * t.margin / t.arr:.0f} kadarı", "statusLabelOk"


def _ticks(v) -> str:
    return "-" if v is None else f"{v:,.0f} ({v / TIMER_MHZ:.2f} µs)"


class TimingPanel(QGroupBox):
    restartRequested = pyqtSignal()

    FIELDS = (("budget", "Bütçe (iki güncelleme arası)"), ("write", "PWM yazma anı: en erken / ort. / en geç"),
              ("margin", "En kötü pay"), ("entry", "ISR girişi, en geç"),
              ("cyc", "Giriş → yazma: en az / en çok [çevrim]"), ("isr", "Tüm ISR, en uzun [çevrim]"),
              ("n", "Ölçülen adım"), ("n_hca", "  HCA hesaplı"), ("n_late", "  geç kalan"), ("state", "Şu an"))

    def __init__(self, parent=None):
        super().__init__("PWM zamanlaması", parent)
        self.last: TimingFrame | None = None
        self._t_last = 0.0
        root = QVBoxLayout(self)
        self.verdict = QLabel("-")
        self.verdict.setWordWrap(True)
        self.verdict.setObjectName("statusLabelWarn")
        root.addWidget(self.verdict)
        grid = QGridLayout()
        self.values = {}
        for r, (key, title) in enumerate(self.FIELDS):
            grid.addWidget(QLabel(title + ":"), r, 0)
            v = QLabel("-")
            v.setObjectName("statsLabel")
            grid.addWidget(v, r, 1)
            self.values[key] = v
        grid.setColumnStretch(1, 1)
        root.addLayout(grid)
        row = QHBoxLayout()
        self.restart_btn = QPushButton("Yeniden ölç")
        self.restart_btn.setToolTip("Akış, HCA, telemetri ayarı ve motor başlatma da ölçümü baştan başlatır")
        self.restart_btn.clicked.connect(self.restartRequested)
        row.addWidget(self.restart_btn)
        row.addStretch(1)
        root.addLayout(row)
        root.addStretch(1)
        self.clear()

    def _set_verdict(self, text, style):
        self.verdict.setText(text)
        if self.verdict.objectName() != style:
            self.verdict.setObjectName(style)
            self.verdict.setStyle(self.verdict.style())

    def clear(self):
        self.last = None
        for v in self.values.values():
            v.setText("-")
        self._set_verdict("Ölçüm bekleniyor", "statusLabelWarn")

    def set_available(self, on: bool):
        self.setEnabled(on)
        if not on:
            self.clear()
            self._set_verdict("-", "statusLabelWarn")
        elif self.last is None:
            self._set_verdict("Ölçüm bekleniyor", "statusLabelWarn")

    def show_frame(self, t: TimingFrame):
        self.last = t
        self._t_last = time.monotonic()
        v, some, timely = self.values, t.n > 0, t.n > t.n_late
        v["budget"].setText(_ticks(t.arr))
        v["write"].setText(f"{t.pos_min:,} / {t.pos_mean:,.0f} / {_ticks(t.pos_max)}" if timely else "-")
        v["margin"].setText(_ticks(t.margin) if timely and not t.n_late else "yok" if t.n_late else "-")
        v["entry"].setText(_ticks(t.entry_max) if some else "-")
        v["cyc"].setText(f"{t.cyc_min:,} / {t.cyc_max:,}" if some else "-")
        v["isr"].setText(f"{t.isr_max:,}" if some else "-")
        v["n"].setText(f"{t.n:,}" + (" (tamamlandı)" if t.n >= TIMING_MEAS_N else ""))
        v["n_hca"].setText(f"{t.n_hca:,}")
        v["n_late"].setText(f"{t.n_late:,}")
        v["state"].setText(f"köprü {'açık' if t.flags & 2 else 'kapalı'}, faz {foc_phase_name(t.foc_phase)}, "
                           f"HCA {hca_state_name(t.hca_state)}, akış {'açık' if t.flags & 4 else 'kapalı'}")
        self._set_verdict(*timing_verdict(t))

    def check_age(self):
        """Call regularly while frames are being polled."""
        if self.last is not None and time.monotonic() - self._t_last > STALE_S:
            self._set_verdict(f"ESKİ: {time.monotonic() - self._t_last:.0f} s'dir yeni ölçüm gelmiyor",
                              "statusLabelError")
