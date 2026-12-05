"""Background CSV export. A full 10-minute session is 24,000,000 rows, which
takes tens of seconds to format, so this runs on its own QThread and reports
progress. Only touches numpy arrays (no GUI objects), so it's safe to run
off the GUI thread.

The arrays passed in are SessionStore.snapshot() views: rows [:n] of an
append-only buffer that the GUI thread never rewrites while an export is
running (Clear Capture is disabled meanwhile), so no copy is needed.
"""

import numpy as np
from PyQt5.QtCore import QThread, pyqtSignal

from protocol import CURRENT_LSB_A, SAMPLE_RATE_HZ, SAMPLES_PER_FRAME, THETA_LSB_DEG

CHUNK_FRAMES = 25_000          # 200,000 rows per formatting/write chunk


def write_csv(path, seq, samples, columns, header_labels, progress_cb=None, cancelled=None,
              scales=None):
    """Write the capture to `path`.

    seq:      uint32 array, one entry per frame
    samples:  int16 array (len(seq) * 8, ncols), raw wire units
    columns:  which sample columns to write (index into protocol.SIGNAL_NAMES:
              0=Ia, 1=Ib, 2=Ic, 3=id, 4=iq, 5=theta)
    scales:   raw -> engineering unit factor per entry of `columns`
              (default CURRENT_LSB_A, i.e. mA -> A). Currents are written
              with 3 decimals (1 mA LSB), theta (THETA_LSB_DEG) with 4.
    Columns written: seq, sample, t_s, then one column per entry in
    `columns`. `sample` is the running index of received samples since the
    capture started and t_s = sample / SAMPLE_RATE_HZ (~30 kHz); dropped frames are therefore
    NOT represented as time gaps -- look for jumps in `seq` for that.
    Returns the number of data rows written.
    """
    n_frames = len(seq)
    if scales is None:
        scales = [CURRENT_LSB_A] * len(columns)
    fmt = "%d,%d,%.6f" + "".join(",%.4f" if sc == THETA_LSB_DEG else ",%.3f" for sc in scales) + "\n"
    rows_written = 0
    with open(path, "w", newline="") as f:
        f.write(",".join(["seq", "sample", "t_s"] + list(header_labels)) + "\n")
        for f0 in range(0, n_frames, CHUNK_FRAMES):
            if cancelled is not None and cancelled():
                break
            f1 = min(f0 + CHUNK_FRAMES, n_frames)
            s0, s1 = f0 * SAMPLES_PER_FRAME, f1 * SAMPLES_PER_FRAME
            idx = np.arange(s0, s1, dtype=np.int64)
            cols = [
                np.repeat(seq[f0:f1].astype(np.int64), SAMPLES_PER_FRAME),
                idx,
                idx / SAMPLE_RATE_HZ,
            ]
            for c, sc in zip(columns, scales):
                cols.append(samples[s0:s1, c] * sc)
            # zip(*tolist()) + %-format is ~3x faster than csv.writer per row
            rows = zip(*(c.tolist() for c in cols))
            f.write("".join(fmt % r for r in rows))
            rows_written += s1 - s0
            if progress_cb is not None:
                progress_cb(int(100 * f1 / max(1, n_frames)))
    return rows_written


class CsvExportWorker(QThread):
    finished_ok = pyqtSignal(str, int)  # path, row count
    failed = pyqtSignal(str)
    progress = pyqtSignal(int)          # percent

    def __init__(self, path, seq, samples, columns, header_labels, scales=None, parent=None):
        super().__init__(parent)
        self._scales = scales
        self._path = path
        self._seq = seq
        self._samples = samples
        self._columns = list(columns)
        self._header_labels = list(header_labels)
        self._last_pct = -1

    def _on_progress(self, pct):
        if pct != self._last_pct:
            self._last_pct = pct
            self.progress.emit(pct)

    def run(self):
        try:
            rows = write_csv(
                self._path, self._seq, self._samples, self._columns,
                self._header_labels, progress_cb=self._on_progress, scales=self._scales,
            )
        except OSError as exc:
            self.failed.emit(str(exc))
            return

        self.finished_ok.emit(self._path, rows)
