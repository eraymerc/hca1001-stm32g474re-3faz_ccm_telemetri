""""Tanılama / HCA" panel: live view of the DIAG frame (V5+) (50 Hz).

Shows the observer PLL error (raw sin value and asin in degrees), the flux
ratio, vd / vq and |v| before the limit against V_LIM, the voltage-limit
and clamp indicators (sticky in firmware between DIAG frames), a live table
of the six HCA harmonics and a rolling log-scale plot of E_k so HCA
convergence is visible.

Firmware semantics: E_k is the PEAK amplitude of harmonic k in i_alpha
(2 x |sliding-DFT phasor|, A, shown in mA); U_k is the PEAK injected
amplitude in v_alpha (2 x |U| x hca_ctl, i.e. including the 0 -> 1 output
ramp, V). Both are 0 unless the HCA is active and primed. Every DIAG frame is also kept (capped) for CSV export.

Owned by the GUI thread; MainWindow feeds it with add_frames() from its
pull timer, so a 50 Hz frame rate never means 50 Hz of redraws.
"""

import csv
import math
from collections import deque

import numpy as np
import pyqtgraph as pg
from PyQt5.QtCore import Qt
from PyQt5.QtWidgets import (
    QFileDialog,
    QGridLayout,
    QGroupBox,
    QHBoxLayout,
    QHeaderView,
    QLabel,
    QMessageBox,
    QPushButton,
    QTableWidget,
    QTableWidgetItem,
    QVBoxLayout,
    QWidget,
)

from protocol import (
    DIAG_RATE_HZ,
    HARMONIC_ORDERS,
    V_LIM_V,
    VLIM_ACTIVE,
    VLIM_CLAMP,
    DiagFrame,
    hca_state_name,
)

PLOT_WINDOW_S = 10.0
PLOT_POINTS = int(PLOT_WINDOW_S * DIAG_RATE_HZ) + 50
HISTORY_MAX = int(3600 * DIAG_RATE_HZ)      # 1 h of DIAG kept for CSV export
E_FLOOR_MA = 1e-3                           # log plot: clamp |E_k| below this
HARMONIC_COLORS = ("#00d0ff", "#ffd400", "#ff6060", "#60ff80", "#c080ff", "#ff9a3c")

DIAG_CSV_HEADER = (
    ["timestamp_ms", "pll_err", "pll_err_deg", "flux_ratio", "vd_V", "vq_V", "v_mag_unlim_V",
     "vlim_active", "clamp_active", "hca_state"]
    + [f"E{k}_A" for k in HARMONIC_ORDERS] + [f"U{k}_V" for k in HARMONIC_ORDERS]
)


def pll_err_deg(pll_err: float) -> float:
    """pll_err is sin(angle error): asin, clamped to the valid domain."""
    return math.degrees(math.asin(max(-1.0, min(1.0, pll_err))))


def _style(label: QLabel, name: str):
    if label.objectName() != name:
        label.setObjectName(name)
        label.setStyle(label.style())


class DiagPanel(QWidget):
    def __init__(self, parent=None):
        super().__init__(parent)
        self.history: deque = deque(maxlen=HISTORY_MAX)   # DiagFrame, for CSV
        self._t = deque(maxlen=PLOT_POINTS)
        self._e = [deque(maxlen=PLOT_POINTS) for _ in HARMONIC_ORDERS]
        self._t0_ms = None
        self.last: DiagFrame | None = None
        self.frames_received = 0

        outer = QVBoxLayout(self)
        self.avail_label = QLabel("DIAG needs V5+ firmware.")
        self.avail_label.setObjectName("statusLabelWarn")
        outer.addWidget(self.avail_label)

        # left: values + harmonic table, right: rolling |E_k| plot (full height)
        body = QHBoxLayout()
        outer.addLayout(body, stretch=1)
        top = QVBoxLayout()
        body.addLayout(top, stretch=2)

        # --- observer / voltage values ---
        vbox = QGroupBox("Gözlemci / Gerilim")
        grid = QGridLayout(vbox)
        self.values = {}
        # (row, col) pairs keep the group short: two value columns
        fields = [
            ("pll", "pll_err (sin)", 0, 0), ("pll_deg", "pll_err (deg)", 0, 2),
            ("flux", "flux_ratio |η|/ψa_ref", 1, 0), ("hca", "HCA state", 1, 2),
            ("vdq", "vd / vq", 2, 0), ("age", "DIAG", 2, 2),
            ("vmag", f"|v| unlim / V_LIM {V_LIM_V:.2f} V", 3, 0),
        ]
        for key, title, r, c in fields:
            grid.addWidget(QLabel(title + ":"), r, c)
            val = QLabel("-")
            val.setObjectName("statsLabel")
            val.setTextInteractionFlags(Qt.TextSelectableByMouse)
            grid.addWidget(val, r, c + 1, 1, 3 if key == "vmag" else 1)
            self.values[key] = val
        ind = QHBoxLayout()
        self.vlim_ind = QLabel("VOLTAGE LIMIT")
        self.clamp_ind = QLabel("CLAMP")
        for w in (self.vlim_ind, self.clamp_ind):
            w.setAlignment(Qt.AlignCenter)
            w.setMinimumWidth(130)
            w.setObjectName("indicatorOff")
            ind.addWidget(w)
        ind.addStretch(1)
        self.save_btn = QPushButton("Save DIAG as CSV")
        self.save_btn.clicked.connect(self._on_save_clicked)
        ind.addWidget(self.save_btn)
        grid.addLayout(ind, 4, 0, 1, 4)
        grid.setVerticalSpacing(2)
        grid.setColumnStretch(1, 1)
        grid.setColumnStretch(3, 1)
        top.addWidget(vbox)

        # --- harmonic table ---
        tbox = QGroupBox("HCA harmonikleri (α ekseni)")
        tlay = QVBoxLayout(tbox)
        self.table = QTableWidget(len(HARMONIC_ORDERS), 3)
        self.table.setHorizontalHeaderLabels(["k", "E_k peak i_α (mA)", "U_k peak v_α (V)"])
        self.table.verticalHeader().setVisible(False)
        self.table.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
        self.table.setEditTriggers(QTableWidget.NoEditTriggers)
        self.table.setSelectionMode(QTableWidget.NoSelection)
        for r, k in enumerate(HARMONIC_ORDERS):
            for c, text in enumerate((str(k), "-", "-")):
                item = QTableWidgetItem(text)
                item.setTextAlignment(Qt.AlignRight | Qt.AlignVCenter)
                self.table.setItem(r, c, item)
        self.table.verticalHeader().setDefaultSectionSize(20)
        tlay.addWidget(self.table)
        top.addWidget(tbox, stretch=1)
        self.table.setMinimumHeight(self.table.horizontalHeader().sizeHint().height() + 6 * 20 + 4)

        # --- rolling |E_k| plot, log y ---
        self.plot = pg.PlotWidget()
        self.plot.showGrid(x=True, y=True, alpha=0.3)
        self.plot.setLogMode(x=False, y=True)
        self.plot.setLabel("left", "E_k peak (mA)")
        self.plot.setLabel("bottom", "Device time", units="s")
        self.plot.setTitle(f"E_k peak in i_α, last {PLOT_WINDOW_S:.0f} s (0 = HCA off, drawn at {E_FLOOR_MA:g} mA)")
        self.plot.addLegend(offset=(10, 10))
        self.curves = [
            self.plot.plot(pen=pg.mkPen(HARMONIC_COLORS[i], width=1.5), name=f"k={k}")
            for i, k in enumerate(HARMONIC_ORDERS)
        ]
        body.addWidget(self.plot, stretch=3)

    # ------------------------------------------------------------- state
    def set_available(self, on: bool, reason: str = ""):
        self.avail_label.setVisible(not on)
        if reason:
            self.avail_label.setText(reason)
        self.plot.setEnabled(on)
        self.table.setEnabled(on)

    def clear(self):
        self.history.clear()
        self._t.clear()
        for e in self._e:
            e.clear()
        self._t0_ms = None
        for c in self.curves:
            c.setData([], [])

    # -------------------------------------------------------------- data
    def add_frames(self, frames):
        if not frames:
            return
        for d in frames:
            self.history.append(d)
            if self._t0_ms is None or d.timestamp_ms < (self._t[-1] * 1000 + self._t0_ms if self._t else 0):
                # first frame, or device time went backwards (reboot): restart the plot
                self._t.clear()
                for e in self._e:
                    e.clear()
                self._t0_ms = d.timestamp_ms
            self._t.append((d.timestamp_ms - self._t0_ms) / 1000.0)
            for i, e in enumerate(self._e):
                e.append(max(d.e_mag[i] * 1000.0, E_FLOOR_MA) if i < len(d.e_mag) else E_FLOOR_MA)
        self.frames_received += len(frames)
        self.last = frames[-1]
        self._show(self.last)

    def _show(self, d: DiagFrame):
        v = self.values
        v["pll"].setText(f"{d.pll_err:+.4f}")
        v["pll_deg"].setText(f"{pll_err_deg(d.pll_err):+.2f}°")
        v["flux"].setText(f"{d.flux_ratio:.4f}")
        v["vdq"].setText(f"{d.vd:+.2f} / {d.vq:+.2f} V")
        pct = 100.0 * d.v_mag_unlim / V_LIM_V
        v["vmag"].setText(f"{d.v_mag_unlim:.2f} V  ({pct:.1f} % of {V_LIM_V:.2f} V)")
        _style(v["vmag"], "statusLabelError" if d.v_mag_unlim > V_LIM_V else "statsLabel")
        v["hca"].setText(hca_state_name(d.hca_state))
        v["age"].setText(f"t={d.timestamp_ms / 1000:.1f} s, {self.frames_received:,} fr, n={d.n_harm}")
        _style(self.vlim_ind, "indicatorOn" if d.vlim_flags & VLIM_ACTIVE else "indicatorOff")
        _style(self.clamp_ind, "indicatorOn" if d.vlim_flags & VLIM_CLAMP else "indicatorOff")
        for r in range(len(HARMONIC_ORDERS)):
            e = d.e_mag[r] * 1000.0 if r < len(d.e_mag) else float("nan")
            u = d.u_mag[r] if r < len(d.u_mag) else float("nan")
            self.table.item(r, 1).setText(f"{e:.3f}")
            self.table.item(r, 2).setText(f"{u:.3f}")
        t = np.fromiter(self._t, dtype=float)
        for curve, e in zip(self.curves, self._e):
            curve.setData(t, np.fromiter(e, dtype=float))

    def table_values(self):
        """[(k, |E_k| mA text, 2|U_k| V text)] -- for tests."""
        return [tuple(self.table.item(r, c).text() for c in range(3)) for r in range(self.table.rowCount())]

    # ------------------------------------------------------------ export
    def _on_save_clicked(self):
        if not self.history:
            QMessageBox.information(self, "No data", "No DIAG frames received yet.")
            return
        path, _ = QFileDialog.getSaveFileName(self, "Save DIAG CSV", "hca1001_diag.csv", "CSV Files (*.csv)")
        if not path:
            return
        try:
            n = self.export_csv(path)
        except OSError as exc:
            QMessageBox.critical(self, "Save failed", str(exc))
            return
        self.window().statusBar().showMessage(f"Saved {n:,} DIAG rows to {path}")

    def export_csv(self, path) -> int:
        rows = list(self.history)   # small (<= 1 h at 50 Hz), written synchronously
        with open(path, "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(DIAG_CSV_HEADER)
            for d in rows:
                w.writerow(
                    [d.timestamp_ms, f"{d.pll_err:.6f}", f"{pll_err_deg(d.pll_err):.4f}",
                     f"{d.flux_ratio:.6f}", f"{d.vd:.4f}", f"{d.vq:.4f}", f"{d.v_mag_unlim:.4f}",
                     int(bool(d.vlim_flags & VLIM_ACTIVE)), int(bool(d.vlim_flags & VLIM_CLAMP)),
                     d.hca_state]
                    + [f"{x:.7f}" for x in d.e_mag] + [f"{x:.5f}" for x in d.u_mag]
                )
        return len(rows)
