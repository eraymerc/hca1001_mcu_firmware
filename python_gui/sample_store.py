"""numpy-backed sample storage for the ~30 kHz stream (Ia, Ib, Ic, id, iq, theta).

Two independent buffers, both owned and written by the GUI thread only:

* LiveRing     -- short rolling history (a few seconds) for the live plots,
                  the trigger and the FFT windows. Never stops updating.
* SessionStore -- full-rate, append-only capture for CSV export, capped at
                  SESSION_CAP_SECONDS. Stops appending once full (the live
                  ring keeps running), exactly like the old 1-phase GUI.

Samples are stored as raw int16 wire values, columns protocol.SIGNAL_NAMES
(Ia, Ib, Ic, id, iq in mA; theta in 1/65536 turn). Conversion to
engineering units happens only when something is displayed or exported.
Session cap memory: ~18,000,000 samples x 6 columns x 2 bytes = ~216 MB
(reserved up front, committed only as data arrives).
"""

import numpy as np

from protocol import NUM_SIGNALS, SAMPLE_RATE_HZ, SAMPLES_PER_FRAME

SESSION_CAP_SECONDS = 600                     # 10 minutes
SESSION_CAP_SAMPLES = int(SESSION_CAP_SECONDS * SAMPLE_RATE_HZ)   # ~18,000,000
SESSION_CAP_FRAMES = SESSION_CAP_SAMPLES // SAMPLES_PER_FRAME     # 3,000,000


class LiveRing:
    """Fixed-size circular buffer of int16 samples, shape (capacity, ncols)."""

    def __init__(self, capacity: int, ncols: int = NUM_SIGNALS):
        self.capacity = int(capacity)
        self._data = np.zeros((self.capacity, ncols), dtype=np.int16)
        self._head = 0          # next write index
        self.total = 0          # samples ever written (monotonic)

    def clear(self):
        self._head = 0
        self.total = 0

    def __len__(self):
        return min(self.total, self.capacity)

    def append(self, samples: np.ndarray):
        n = len(samples)
        if n == 0:
            return
        if n >= self.capacity:
            self._data[:] = samples[-self.capacity:]
            self._head = 0
        else:
            first = min(n, self.capacity - self._head)
            self._data[self._head:self._head + first] = samples[:first]
            rest = n - first
            if rest:
                self._data[:rest] = samples[first:]
            self._head = (self._head + n) % self.capacity
        self.total += n

    def last(self, n: int) -> np.ndarray:
        """Most recent min(n, len) samples, oldest first, as a new array."""
        n = min(int(n), len(self))
        if n <= 0:
            return self._data[:0].copy()
        start = (self._head - n) % self.capacity
        if start + n <= self.capacity:
            return self._data[start:start + n].copy()
        return np.concatenate((self._data[start:], self._data[:self._head]))


class SessionStore:
    """Append-only full-rate capture, preallocated once.

    np.empty() only reserves address space; pages become resident as they
    are written, so an idle 10-minute buffer costs ~nothing. Rows [:n] never
    change once written (until clear()), so an export thread may read
    snapshot() views while the GUI thread keeps appending past them.
    """

    def __init__(self, cap_samples: int = SESSION_CAP_SAMPLES, ncols: int = NUM_SIGNALS):
        self.cap_frames = cap_samples // SAMPLES_PER_FRAME
        self.cap_samples = self.cap_frames * SAMPLES_PER_FRAME
        self._samples = np.empty((self.cap_samples, ncols), dtype=np.int16)
        self._seq = np.empty(self.cap_frames, dtype=np.uint32)
        self.n_frames = 0

    @property
    def n_samples(self) -> int:
        return self.n_frames * SAMPLES_PER_FRAME

    @property
    def full(self) -> bool:
        return self.n_frames >= self.cap_frames

    def clear(self):
        self.n_frames = 0

    def append(self, seq: np.ndarray, samples: np.ndarray) -> int:
        """Append whole frames. Returns the number of frames actually stored."""
        room = self.cap_frames - self.n_frames
        k = min(room, len(seq))
        if k <= 0:
            return 0
        f0 = self.n_frames
        self._seq[f0:f0 + k] = seq[:k]
        s0 = f0 * SAMPLES_PER_FRAME
        self._samples[s0:s0 + k * SAMPLES_PER_FRAME] = samples[:k * SAMPLES_PER_FRAME]
        self.n_frames += k
        return k

    def snapshot(self):
        """(seq_view, samples_view) of everything captured so far. Views, not
        copies -- valid until clear() is called."""
        nf = self.n_frames
        return self._seq[:nf], self._samples[:nf * SAMPLES_PER_FRAME]


def minmax_decimate(t: np.ndarray, y: np.ndarray, max_points: int):
    """Peak-preserving decimation for display only: split into buckets and
    keep each bucket's min and max (in time order), so the envelope and
    spikes survive instead of aliasing like a plain stride would."""
    n = len(y)
    if n <= max_points or max_points < 4:
        return t, y
    buckets = max_points // 2
    per = n // buckets
    usable = per * buckets
    yb = y[n - usable:].reshape(buckets, per)
    tb = t[n - usable:].reshape(buckets, per)
    imin = yb.argmin(axis=1)
    imax = yb.argmax(axis=1)
    first = np.minimum(imin, imax)
    second = np.maximum(imin, imax)
    rows = np.arange(buckets)
    t_out = np.empty(buckets * 2, dtype=t.dtype)
    y_out = np.empty(buckets * 2, dtype=y.dtype)
    t_out[0::2] = tb[rows, first]
    t_out[1::2] = tb[rows, second]
    y_out[0::2] = yb[rows, first]
    y_out[1::2] = yb[rows, second]
    return t_out, y_out
