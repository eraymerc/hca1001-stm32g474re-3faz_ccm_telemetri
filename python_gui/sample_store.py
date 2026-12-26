"""numpy-backed sample storage for the stream (protocol.SIGNAL_NAMES columns).

Two independent buffers, both owned and written by the GUI thread only:

* LiveRing     -- short rolling history (a few seconds) for the live plots,
                  the trigger and the FFT windows. Never stops updating.
* SessionStore -- full-rate, append-only capture for CSV export, capped at
                  SESSION_CAP_SECONDS worth of samples. Stops appending once
                  full (the live ring keeps running).

Samples are stored as raw int16 wire values. A signal that was not selected
is missing, not zero: its bit in the frame's / sample's mask is 0 and the
number in its column means nothing.

Time comes from the device's control tick, never from counting received
samples, so lost frames and the pauses of the interval mode keep their
length. Ticks are extended to 64 bit; if the device restarts (tick jumps
back) the upper half is raised by one, so time stays monotonic and the low 32
bits are always the device's own number.

A *piece* is a run of samples without a hole: same window number, no missing
seq, consecutive ticks. Anything that needs neighbouring samples (FFT, mean,
trigger edges, the plotted line) stays inside one piece.
"""

from typing import NamedTuple

import numpy as np

from protocol import NUM_SIGNALS, SAMPLE_RATE_HZ, StreamBatch

SESSION_CAP_SECONDS = 600                     # 10 minutes of real-time stream
SESSION_CAP_SAMPLES = int(SESSION_CAP_SECONDS * SAMPLE_RATE_HZ)   # ~18,000,000


class PieceTracker:
    """64-bit ticks and piece boundaries across successive batches."""

    def __init__(self):
        self.reset()

    def reset(self):
        self._last = None      # (seq, window, tick, tick after the end) of the previous frame
        self._epoch = 0        # upper half of the extended tick
        self.piece = 0         # number of the current piece, 1, 2, 3, ...

    def feed(self, b: StreamBatch):
        """(tick64, piece) per frame, both int64."""
        seq, window, tick = (a.astype(np.int64) for a in (b.seq, b.window, b.tick))
        cur = np.stack((seq, window, tick, tick + b.count))
        prev = np.empty_like(cur)
        prev[:, 1:] = cur[:, :-1]
        prev[:, 0] = self._last if self._last is not None else (-1, -1, 0, 0)   # window -1: new piece
        self._last = cur[:, -1].copy()
        new = ((((seq - prev[0]) & 0xFFFFFFFF) != 1) | (window != prev[1])
               | (((tick - prev[3]) & 0xFFFFFFFF) != 0))
        piece = self.piece + np.cumsum(new)
        self.piece = int(piece[-1])
        epoch = self._epoch + np.cumsum(tick < prev[2])     # counter wrapped, or device reset
        self._epoch = int(epoch[-1])
        return (epoch << 32) + tick, piece


def expand_ticks(tick64: np.ndarray, count: np.ndarray) -> np.ndarray:
    """Tick of every sample from the tick of every frame's first sample."""
    count = count.astype(np.int64)
    first = np.cumsum(count) - count
    return np.repeat(tick64 - first, count) + np.arange(int(count.sum()))


class LiveView(NamedTuple):
    """Consecutive rows of the live ring, oldest first (copies)."""
    samples: np.ndarray    # int16 (n, 9)
    tick: np.ndarray       # int64
    mask: np.ndarray       # uint16
    piece: np.ndarray      # int64

    def since(self, tick: int) -> "LiveView":
        i = int(np.searchsorted(self.tick, tick))
        return LiveView(*(a[i:] for a in self))


class LiveRing:
    """Fixed-size circular buffer of samples with tick, mask and piece."""

    def __init__(self, capacity: int, ncols: int = NUM_SIGNALS):
        self.capacity = int(capacity)
        self._cols = (np.zeros((self.capacity, ncols), dtype=np.int16),
                      np.zeros(self.capacity, dtype=np.int64),
                      np.zeros(self.capacity, dtype=np.uint16),
                      np.zeros(self.capacity, dtype=np.int64))
        self._tracker = PieceTracker()
        self._head = 0          # next write index
        self.total = 0          # samples ever written (monotonic)

    def clear(self):
        self._head = 0
        self.total = 0
        self._tracker.reset()

    def __len__(self):
        return min(self.total, self.capacity)

    def append(self, b: StreamBatch):
        if len(b.seq) == 0:
            return
        tick64, piece = self._tracker.feed(b)
        new = (b.samples, expand_ticks(tick64, b.count), np.repeat(b.mask, b.count), np.repeat(piece, b.count))
        n = len(b.samples)
        self.total += n
        if n > self.capacity:
            new = tuple(a[-self.capacity:] for a in new)
            n = self.capacity
        first = min(n, self.capacity - self._head)
        for dst, src in zip(self._cols, new):
            dst[self._head:self._head + first] = src[:first]
            dst[:n - first] = src[first:]
        self._head = (self._head + n) % self.capacity

    def last(self, n: int) -> LiveView:
        """Most recent min(n, len) samples as new arrays."""
        n = max(0, min(int(n), len(self)))
        start = (self._head - n) % self.capacity if n else 0
        if start + n <= self.capacity:
            return LiveView(*(a[start:start + n].copy() for a in self._cols))
        return LiveView(*(np.concatenate((a[start:], a[:self._head])) for a in self._cols))

    def gap_free(self, column: int, n: int) -> np.ndarray:
        """Raw values of one signal without a hole, for the FFT: the last n
        samples of the newest piece that has n of them, else the longest
        piece in the ring. Empty if the signal has not been received."""
        v = self.last(len(self))
        ok = (v.mask >> column) & 1 != 0
        if not ok.any():
            return v.samples[:0, column]
        start, end = pieces(np.where(ok, v.piece, -1))
        good = ok[start]
        start, end = start[good], end[good]
        size = np.minimum(end - start, n)
        k = len(size) - 1 - int(np.argmax(size[::-1]))
        return v.samples[end[k] - size[k]:end[k], column]


def pieces(piece: np.ndarray):
    """(start, end) index arrays of the runs of equal piece numbers."""
    if len(piece) == 0:
        return np.zeros(0, np.intp), np.zeros(0, np.intp)
    cut = np.flatnonzero(piece[1:] != piece[:-1]) + 1
    return np.concatenate(([0], cut)), np.concatenate((cut, [len(piece)]))


class Capture(NamedTuple):
    """Frames of a SessionStore, for export. Views, not copies -- valid until
    the store is cleared. samples[first[i]:first[i] + count[i]] is frame i."""
    seq: np.ndarray
    window: np.ndarray
    tick: np.ndarray       # int64, extended
    piece: np.ndarray
    mask: np.ndarray
    count: np.ndarray
    first: np.ndarray      # int64
    samples: np.ndarray    # the whole store, index with first

    @property
    def n_samples(self) -> int:
        return int(self.first[-1] + self.count[-1] - self.first[0]) if len(self.seq) else 0

    @property
    def any_mask(self) -> int:
        """Signals that at least one frame carries."""
        return int(np.bitwise_or.reduce(self.mask)) if len(self.mask) else 0

    def part(self, f0: int, f1: int | None = None) -> "Capture":
        return Capture(*(a[f0:f1] for a in self[:-1]), self.samples)


class SessionStore:
    """Append-only full-rate capture, preallocated once.

    np.empty() only reserves address space; pages become resident as they
    are written, so an idle 10-minute buffer costs ~nothing. Rows never
    change once written (until clear()), so an export thread may read
    snapshot() views while the GUI thread keeps appending past them.
    """

    def __init__(self, cap_samples: int = SESSION_CAP_SAMPLES, ncols: int = NUM_SIGNALS):
        self.cap_samples = int(cap_samples)
        self._samples = np.empty((self.cap_samples, ncols), dtype=np.int16)
        # One row per frame. Frames have 8 samples except the last one of a
        # window, so this runs out first only with windows of 1..3 samples.
        self.cap_frames = max(1, self.cap_samples // 4)
        self._frames = tuple(np.empty(self.cap_frames, dtype=t) for t in
                             (np.uint32, np.uint16, np.int64, np.int64, np.uint16, np.uint8, np.int64))
        self._tracker = PieceTracker()
        self.n_frames = 0
        self.n_samples = 0
        self.full = False
        self.mask = 0            # signals captured so far

    def clear(self):
        self.n_frames = 0
        self.n_samples = 0
        self.full = False
        self.mask = 0
        self._tracker.reset()

    def append(self, b: StreamBatch) -> int:
        """Append whole frames. Returns the number of frames actually stored."""
        if self.full or len(b.seq) == 0:
            return 0
        tick64, piece = self._tracker.feed(b)
        end = np.cumsum(b.count, dtype=np.int64)
        k = int(np.searchsorted(end, self.cap_samples - self.n_samples, side="right"))
        k = min(k, self.cap_frames - self.n_frames)
        self.full = (k < len(end) or self.n_samples + int(end[-1]) == self.cap_samples
                     or self.n_frames + k == self.cap_frames)
        if k == 0:
            return 0
        f0, s0, ns = self.n_frames, self.n_samples, int(end[k - 1])
        first = s0 + end - b.count
        for dst, src in zip(self._frames, (b.seq, b.window, tick64, piece, b.mask, b.count, first)):
            dst[f0:f0 + k] = src[:k]
        self._samples[s0:s0 + ns] = b.samples[:ns]
        self.n_frames += k
        self.n_samples += ns
        self.mask |= int(np.bitwise_or.reduce(b.mask[:k]))
        return k

    def snapshot(self) -> Capture:
        return Capture(*(a[:self.n_frames] for a in self._frames), self._samples)


def minmax_indices(y: np.ndarray, max_points: int) -> np.ndarray:
    """Which samples to draw: all, or each bucket's min and max in time order,
    so the envelope and spikes survive instead of aliasing like a plain
    stride would. Display only."""
    n = len(y)
    if n <= max_points or max_points < 4:
        return np.arange(n)
    buckets = max_points // 2
    per = n // buckets
    first = n - per * buckets
    yb = y[first:].reshape(buckets, per)
    base = first + per * np.arange(buckets)
    imin, imax = base + yb.argmin(axis=1), base + yb.argmax(axis=1)
    out = np.empty(buckets * 2, dtype=np.intp)
    out[0::2] = np.minimum(imin, imax)
    out[1::2] = np.maximum(imin, imax)
    return out
