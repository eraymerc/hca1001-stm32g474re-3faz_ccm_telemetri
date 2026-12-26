"""Background CSV export. A full 10-minute session is 18,000,000 rows, which
takes tens of seconds to format, so this runs on its own QThread and reports
progress. Only touches numpy arrays (no GUI objects), so it's safe to run
off the GUI thread.

The capture passed in is a SessionStore.snapshot(): views of an append-only
buffer that the GUI thread never rewrites while an export is running (Clear
Capture is disabled meanwhile), so no copy is needed.
"""

import numpy as np
from PyQt5.QtCore import QThread, pyqtSignal

from protocol import (
    SAMPLE_RATE_HZ, SIGNAL_BIT, SIGNAL_CSV_NAMES, SIGNAL_DECIMALS, SIGNAL_NAMES, SIGNAL_SCALE,
)
from sample_store import Capture, expand_ticks, pieces

CHUNK_FRAMES = 25_000          # up to 200,000 rows per formatting/write chunk
FIXED_COLUMNS = ["seq", "window", "piece", "tick", "t_s"]
CSV_ROW_BYTES = 34             # typical length of the fixed columns, for the size estimate
CSV_VALUE_BYTES = 7


def csv_row_bytes(n_signals: int) -> int:
    """Typical CSV row length, for the disk estimate in the GUI."""
    return CSV_ROW_BYTES + CSV_VALUE_BYTES * n_signals


def write_csv(path, cap: Capture, names, progress_cb=None, cancelled=None) -> int:
    """Write the capture to `path`, one row per received sample.

    names: signals to write (protocol.SIGNAL_NAMES). One that no frame of the
    capture carries is left out altogether; one that only some frames carry
    is an empty field in the others.

    Columns: seq, window (as sent by the device), piece (1, 2, ...: samples
    are gap-free only within one piece), tick (control tick, the device's own
    32-bit number), t_s = (tick - first tick) / SAMPLE_RATE_HZ, then the
    signals. Lost frames and the pauses of the interval mode are therefore
    jumps in tick / t_s and a new piece; no row is made up for them.
    Returns the number of data rows written.
    """
    names = [n for n in SIGNAL_NAMES if n in names and cap.any_mask & SIGNAL_BIT[n]]
    cols = [SIGNAL_NAMES.index(n) for n in names]
    n_frames = len(cap.seq)
    rows_written = 0
    t0 = int(cap.tick[0]) if n_frames else 0
    p0 = int(cap.piece[0]) - 1 if n_frames else 0
    with open(path, "w", newline="") as f:
        f.write(",".join(FIXED_COLUMNS + [SIGNAL_CSV_NAMES[n] for n in names]) + "\n")
        run_start, run_end = pieces(cap.mask)      # frames with the same signals
        for r0, r1 in zip(run_start.tolist(), run_end.tolist()):
            mask = int(cap.mask[r0])
            here = [mask & SIGNAL_BIT[n] != 0 for n in names]
            fmt = "%d,%d,%d,%d,%.6f" + "".join(
                f",%.{SIGNAL_DECIMALS[n]}f" if ok else "," for n, ok in zip(names, here)) + "\n"
            for f0 in range(r0, r1, CHUNK_FRAMES):
                if cancelled is not None and cancelled():
                    return rows_written
                f1 = min(f0 + CHUNK_FRAMES, r1)
                c = cap.part(f0, f1)
                s0 = int(c.first[0])
                s1 = s0 + c.n_samples
                tick = expand_ticks(c.tick, c.count)
                out = [np.repeat(c.seq, c.count), np.repeat(c.window, c.count), np.repeat(c.piece - p0, c.count),
                       tick & 0xFFFFFFFF, (tick - t0) / SAMPLE_RATE_HZ]
                out += [cap.samples[s0:s1, k] * SIGNAL_SCALE[n] for n, k, ok in zip(names, cols, here) if ok]
                # zip(*tolist()) + %-format is ~3x faster than csv.writer per row
                f.write("".join([fmt % r for r in zip(*(a.tolist() for a in out))]))
                rows_written += s1 - s0
                if progress_cb is not None:
                    progress_cb(int(100 * f1 / n_frames))
    return rows_written


class CsvExportWorker(QThread):
    finished_ok = pyqtSignal(str, int)  # path, row count
    failed = pyqtSignal(str)
    progress = pyqtSignal(int)          # percent

    def __init__(self, path, capture: Capture, names, parent=None):
        super().__init__(parent)
        self._path = path
        self._capture = capture
        self._names = list(names)
        self._last_pct = -1

    def _on_progress(self, pct):
        if pct != self._last_pct:
            self._last_pct = pct
            self.progress.emit(pct)

    def run(self):
        try:
            rows = write_csv(self._path, self._capture, self._names, progress_cb=self._on_progress)
        except OSError as exc:
            self.failed.emit(str(exc))
            return

        self.finished_ok.emit(self._path, rows)
