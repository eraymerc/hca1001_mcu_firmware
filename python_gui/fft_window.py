"""Standalone FFT viewer window for a single monitored signal."""

import numpy as np
import pyqtgraph as pg
from PyQt5.QtCore import QTimer
from PyQt5.QtWidgets import QCheckBox, QComboBox, QHBoxLayout, QLabel, QMainWindow, QVBoxLayout, QWidget

from protocol import SAMPLE_RATE_HZ

# Selectable FFT lengths at fs ~= 30 kHz. 30000 points = 1.0 s of data = ~1 Hz
# bins, enough to separate a ~67 Hz fundamental from its 5th/7th/11th/13th
# harmonics with plenty of margin.
FFT_SIZES = (4096, 8192, 16384, 30000, 60000, 120000)
DEFAULT_FFT_SIZE = 30000
MAX_FFT_SAMPLES = max(FFT_SIZES)   # MainWindow sizes its live ring to at least this
VIEW_MAX_FREQS_HZ = (500, 1000, 2000, 5000, 15000)
DEFAULT_VIEW_MAX_HZ = 2000
UPDATE_INTERVAL_MS = 250
DB_FLOOR = 1e-12              # clamp before log10 so a true-zero bin doesn't give -inf

# Harmonic readout
FUNDAMENTAL_SEARCH_HZ = (5.0, 500.0)
HARMONICS = (5, 7, 11, 13)
THD_MAX_ORDER = 40
HANN_ENBW_BINS = 1.5          # equivalent noise bandwidth of the Hann window
LOBE_HALF_WIDTH_HZ = 3.0      # power summed over +-this around each harmonic


class FFTWindow(QMainWindow):
    """Live amplitude spectrum of `signal_name`, recomputed from the shared
    ring buffer owned by the main window. Closing this window just stops its
    own refresh timer; it does not affect data acquisition.

    Uses full-rate (~30 kHz) data (no display decimation is applied before the
    FFT). The mean is NOT removed and bin 0 is plotted (marked with a dot),
    so the DC component is visible.

    Amplitude is calibrated peak amplitude by default: the Hann window's
    coherent gain (mean 0.5) and the one-sided-spectrum factor of 2 (every
    AC bin's energy is split between the discarded negative-frequency bin
    and this one) are both corrected for, unlike a naive |FFT|/N. The RMS
    checkbox divides by sqrt(2) (skipping the DC bin, which has no such
    factor); the dB checkbox applies 20*log10 on top of whichever of those
    is selected.

    The harmonic readout sums power over each harmonic's main lobe and
    divides by the Hann ENBW, so it does not suffer from the up-to-15 %
    scalloping loss of simply reading the tallest bin when a harmonic falls
    between bins (66.7 Hz does, at 1 Hz resolution).
    """

    def __init__(self, signal_name: str, label: str, get_buffer_fn, parent=None, unit: str = "A"):
        super().__init__(parent)
        self._unit = unit
        self._signal_name = signal_name
        self._get_buffer_fn = get_buffer_fn  # callable(name, n) -> numpy array (amps) of recent samples

        self.setWindowTitle(f"FFT - {label}")
        self.resize(900, 520)

        central = QWidget()
        layout = QVBoxLayout(central)
        self.setCentralWidget(central)

        controls = QHBoxLayout()
        controls.addWidget(QLabel("Window:"))
        self.size_combo = QComboBox()
        for n in FFT_SIZES:
            self.size_combo.addItem(f"{n} pts ({n / SAMPLE_RATE_HZ:.3g} s, {SAMPLE_RATE_HZ / n:.3g} Hz bins)", n)
        self.size_combo.setCurrentIndex(FFT_SIZES.index(DEFAULT_FFT_SIZE))
        self.size_combo.currentIndexChanged.connect(self._refresh)
        controls.addWidget(self.size_combo)

        controls.addWidget(QLabel("View to:"))
        self.view_combo = QComboBox()
        for f in VIEW_MAX_FREQS_HZ:
            self.view_combo.addItem(f"{f:g} Hz" if f < 1000 else f"{f / 1000:g} kHz", f)
        self.view_combo.setCurrentIndex(VIEW_MAX_FREQS_HZ.index(DEFAULT_VIEW_MAX_HZ))
        self.view_combo.currentIndexChanged.connect(self._apply_view_range)
        controls.addWidget(self.view_combo)

        self.db_checkbox = QCheckBox("dB")
        self.db_checkbox.toggled.connect(self._refresh)
        controls.addWidget(self.db_checkbox)

        self.rms_checkbox = QCheckBox("RMS")
        self.rms_checkbox.toggled.connect(self._refresh)
        controls.addWidget(self.rms_checkbox)

        controls.addStretch(1)
        self.info_label = QLabel("")
        self.info_label.setObjectName("statsLabel")
        controls.addWidget(self.info_label)
        layout.addLayout(controls)

        self.harmonics_label = QLabel("Waiting for data...")
        self.harmonics_label.setObjectName("statsLabel")
        layout.addWidget(self.harmonics_label)

        self.plot = pg.PlotWidget(background="#1e1e1e")
        self.plot.showGrid(x=True, y=True, alpha=0.3)
        self.plot.setLabel("bottom", "Frequency", units="Hz")
        self.plot.setTitle(f"{label} - Spectrum (fs = {SAMPLE_RATE_HZ / 1000:g} kHz)")
        self.curve = self.plot.plot(pen=pg.mkPen("#00d0ff", width=1.5))
        self.curve.setClipToView(True)
        self.curve.setDownsampling(auto=True, method="peak")
        self.dc_marker = self.plot.plot(
            pen=None, symbol="o", symbolSize=7, symbolBrush="#ffd400", symbolPen=None
        )
        layout.addWidget(self.plot)

        self._apply_view_range()

        self._timer = QTimer(self)
        self._timer.timeout.connect(self._refresh)
        self._timer.start(UPDATE_INTERVAL_MS)
        self._refresh()

    def _apply_view_range(self):
        fmax = self.view_combo.currentData()
        # small negative margin so the DC bin at 0 Hz isn't hidden under the axis
        self.plot.setXRange(-0.01 * fmax, fmax, padding=0)
        self.plot.enableAutoRange(axis="y")

    @staticmethod
    def amplitude_spectrum(data: np.ndarray, fs: float = SAMPLE_RATE_HZ):
        """(freqs, calibrated peak amplitude) of a Hann-windowed rfft."""
        n = len(data)
        window = np.hanning(n)
        spectrum = np.fft.rfft(data * window)
        freqs = np.fft.rfftfreq(n, d=1.0 / fs)

        # Calibrated peak amplitude: undo the window's coherent gain (its
        # mean, not n) and restore the factor of 2 that a one-sided
        # spectrum drops for every bin except DC (and Nyquist, for even n).
        scale = np.full(spectrum.shape, 2.0)
        scale[0] = 1.0
        if n % 2 == 0:
            scale[-1] = 1.0
        return freqs, np.abs(spectrum) * scale / np.sum(window)

    @staticmethod
    def harmonic_summary(freqs: np.ndarray, amplitude: np.ndarray):
        """DC, fundamental (freq, peak amplitude), {h: % of fundamental}, THD %."""
        if len(freqs) < 8:
            return None
        df = freqs[1] - freqs[0]
        lo, hi = np.searchsorted(freqs, FUNDAMENTAL_SEARCH_HZ)
        lo = max(lo, 3)  # skip DC leakage into bins 1-2
        if hi <= lo:
            return None
        k1 = lo + int(np.argmax(amplitude[lo:hi]))
        half = max(2, int(round(LOBE_HALF_WIDTH_HZ / df)))  # Hann main lobe is +-2 bins
        power = amplitude ** 2

        def lobe_amp(k):
            a, b = max(1, k - half), min(len(power), k + half + 1)
            if a >= b:
                return 0.0, 0.0
            kk = a + int(np.argmax(power[a:b]))
            a, b = max(1, kk - half), min(len(power), kk + half + 1)
            return float(np.sqrt(power[a:b].sum() / HANN_ENBW_BINS)), float(freqs[kk])

        a1, _ = lobe_amp(k1)
        if a1 <= 0.0:
            return None
        # Sub-bin fundamental frequency (exact for a single tone under a Hann
        # window): harmonics are then searched at h * f1, which stays on
        # target even for high orders when f1 falls between bins
        # (66.67 Hz -> 13th = 866.7 Hz, not 13 * 67 = 871 Hz).
        k1 = max(1, min(len(amplitude) - 2, k1))
        left, mid, right = amplitude[k1 - 1], amplitude[k1], amplitude[k1 + 1]
        delta = 0.0
        if mid > 0.0:
            if right >= left:
                r = right / mid
                delta = (2.0 * r - 1.0) / (r + 1.0)
            else:
                r = left / mid
                delta = -(2.0 * r - 1.0) / (r + 1.0)
        f1 = float(freqs[k1] + max(-0.5, min(0.5, delta)) * df)
        harmonics = {}
        thd_power = 0.0
        for h in range(2, THD_MAX_ORDER + 1):
            kh = int(round(h * f1 / df))
            if kh + half >= len(power):
                break
            ah, _ = lobe_amp(kh)
            thd_power += ah ** 2
            if h in HARMONICS:
                harmonics[h] = 100.0 * ah / a1
        return float(amplitude[0]), f1, a1, harmonics, 100.0 * np.sqrt(thd_power) / a1

    def _refresh(self):
        n_req = self.size_combo.currentData()
        data = self._get_buffer_fn(self._signal_name, n_req)
        if data is None or len(data) < 16:
            return

        n = len(data)
        freqs, amplitude = self.amplitude_spectrum(data)

        summary = self.harmonic_summary(freqs, amplitude)
        if summary is not None:
            dc, f1, a1, harm, thd = summary
            u = self._unit
            parts = [f"DC: {dc:+.4f} {u}", f"f1: {f1:.2f} Hz  {a1:.3f} {u} pk"]
            parts += [f"H{h}: {pct:.2f}%" for h, pct in harm.items()]
            parts.append(f"THD(2-{THD_MAX_ORDER}): {thd:.2f}%")
            self.harmonics_label.setText("   ".join(parts))

        fill = "" if n >= n_req else f"  (filling {n}/{n_req})"
        self.info_label.setText(f"N = {n}, df = {SAMPLE_RATE_HZ / n:.4g} Hz{fill}")

        use_rms = self.rms_checkbox.isChecked()
        use_db = self.db_checkbox.isChecked()

        if use_rms:
            amplitude = amplitude.copy()
            amplitude[1:] /= np.sqrt(2.0)  # DC has no sqrt(2) factor -- it doesn't oscillate

        if use_db:
            values = 20.0 * np.log10(np.maximum(amplitude, DB_FLOOR))
            label = "Magnitude (dB" + (", RMS ref" if use_rms else ", peak ref") + ")"
        else:
            values = amplitude
            label = f"Amplitude ({self._unit} RMS)" if use_rms else f"Amplitude ({self._unit} peak)"

        self.plot.setLabel("left", label)
        self.curve.setData(freqs, values)
        self.dc_marker.setData([0.0], [values[0]])

    def closeEvent(self, event):
        self._timer.stop()
        super().closeEvent(event)
