"""Headless self-test for the protocol, storage, FFT maths, serial worker and
device simulator. Linux only (uses a pty via sim_device.py). No hardware.

    python -B selftest.py          # -B: don't write __pycache__
    python -B selftest.py -v       # verbose

Unit tests run in well under a second; the end-to-end tests drive
serial_worker.SerialWorker against sim_device.py over a pty for ~15 s.
"""

import math
import os
import random
import struct
import subprocess
import sys
import tempfile
import time
import unittest

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import protocol as p  # noqa: E402
from export_worker import write_csv  # noqa: E402
from fft_window import FFTWindow  # noqa: E402
from sample_store import LiveRing, SessionStore, minmax_decimate  # noqa: E402


def _stream_frame(seq, base=0):
    data = [(base + 100 * k + ph) for k in range(p.SAMPLES_PER_FRAME) for ph in range(p.NUM_PHASES)]
    return p.pack_stream(seq, data)


def _status(**kw):
    d = dict(timestamp_ms=123456, motor_state=p.MOTOR_RUN, fault_flags=0b101, stream_on=1,
             reserved=0, speed_ref_rpm=1000.0, speed_applied_rpm=512.5, ramp_rpm_per_s=20.0,
             v_amp=13.25, isr_time_us=6.5, isr_time_max_us=8.25,
             offsets=(2048.0, 2047.5, 2049.25, 1498.0))
    d.update(kw)
    return p.StatusFrame(**d)


class ProtocolTests(unittest.TestCase):
    def test_frame_sizes(self):
        self.assertEqual(p.STREAM_SIZE, 55)
        self.assertEqual(p.STATUS_SIZE, 51)
        self.assertEqual(p.ACK_SIZE, 5)
        self.assertEqual(p.IDENT_SIZE, 19)
        self.assertEqual(p.CMD_SIZE, 8)

    def test_golden_command_bytes(self):
        # Hand-checked vectors, useful for the C side too.
        self.assertEqual(p.pack_command(p.CMD_SET_SPEED, 1000.0).hex(" "), "a5 c3 13 00 00 7a 44 d1")
        self.assertEqual(p.pack_command(p.CMD_PING).hex(" "), "a5 c3 01 00 00 00 00 01")
        self.assertEqual(p.pack_command(p.CMD_SET_RAMP, 20.0).hex(" "), "a5 c3 14 00 00 a0 41 f5")
        self.assertEqual(p.pack_command(p.CMD_E_STOP).hex(" "), "a5 c3 12 00 00 00 00 12")
        self.assertEqual(p.pack_ack(p.CMD_MOTOR_START, p.ACK_REJECTED).hex(" "), "a5 5c 10 01 11")

    def test_heartbeat_fault_bits_and_idents(self):
        self.assertEqual(p.pack_command(p.CMD_HEARTBEAT).hex(" "), "a5 c3 04 00 00 00 00 04")
        self.assertEqual(p.pack_ack(p.CMD_HEARTBEAT, p.ACK_OK).hex(" "), "a5 5c 04 00 04")
        _, ev = p.FrameParser().feed(p.pack_ack(p.CMD_HEARTBEAT, p.ACK_OK))
        self.assertEqual(ev, [p.AckFrame(p.CMD_HEARTBEAT, p.ACK_OK)])
        self.assertEqual(p.decode_fault_flags(p.FAULT_LINK_LOST), "LINK LOST (no heartbeat)")
        self.assertIn("board was reset", p.decode_fault_flags(p.FAULT_CLOCK))
        self.assertEqual(p.decode_fault_flags(0x18), "LINK LOST (no heartbeat), unknown bits 0x10")
        # V1 and V2 are both accepted; anything else is not
        self.assertEqual(p.IDENT_STRING, "HCA1001_3PH_V2")
        for ident, ver in (("HCA1001_3PH_V1", "V1"), ("HCA1001_3PH_V2", "V2")):
            _, ev = p.FrameParser().feed(p.pack_ident(ident))
            self.assertEqual(ev, [p.IdentFrame(ident)])
            self.assertEqual(p.ident_version(ev[0].ident), ver)
        self.assertIsNone(p.ident_version("HCA1001_ADC_STREAM_V1"))
        self.assertIsNone(p.ident_version("HCA1001_3PH_V3"))

    def test_golden_stream_bytes_and_sample_order(self):
        # Build a frame by hand (not via pack_stream) to pin layout + order.
        vals = [(-1) ** k * (1000 * k + ph) for k in range(8) for ph in range(3)]  # s0.Ia, s0.Ib, s0.Ic, s1.Ia...
        body = bytes([0xA5, 0x5A]) + (0x01020304).to_bytes(4, "little")
        body += b"".join(v.to_bytes(2, "little", signed=True) for v in vals)
        frame = body + bytes([sum(body[2:]) & 0xFF])
        self.assertEqual(frame, p.pack_stream(0x01020304, vals))
        batch, events = p.FrameParser().feed(frame)
        self.assertEqual(events, [])
        self.assertEqual(batch.seq.tolist(), [0x01020304])
        self.assertEqual(batch.samples.shape, (8, 3))
        for k in range(8):
            for ph in range(3):
                self.assertEqual(int(batch.samples[k, ph]), (-1) ** k * (1000 * k + ph))

    def test_roundtrip_all_types(self):
        st = _status()
        stream = _stream_frame(7)
        data = (stream + p.pack_status(st) + p.pack_ack(p.CMD_SET_SPEED, p.ACK_OK)
                + p.pack_ident() + _stream_frame(8))
        batch, events = p.FrameParser().feed(data)
        self.assertEqual(batch.seq.tolist(), [7, 8])
        self.assertEqual(len(events), 3)
        self.assertEqual(events[0], st)  # all status floats are exactly representable
        self.assertEqual(events[1], p.AckFrame(p.CMD_SET_SPEED, p.ACK_OK))
        self.assertEqual(events[2], p.IdentFrame("HCA1001_3PH_V2"))
        for code in p.CMD_NAMES:
            for param in (0.0, 1000.0, -12.5, 20.0):
                c = p.parse_command(p.pack_command(code, param))
                self.assertEqual(c, p.CommandFrame(code, param))

    def test_resync_after_garbage(self):
        rng = random.Random(42)
        frames = [_stream_frame(i) for i in range(50)]
        pieces = []
        for i, f in enumerate(frames):
            # garbage including lone sync bytes and fake headers of each type
            g = bytes(rng.randrange(256) for _ in range(rng.randrange(0, 20)))
            g += rng.choice([b"", b"\xa5", b"\xa5\x5a", b"\xa5\x5b\x00", b"\xa5\x5c", b"\xa5\xff"])
            pieces.append(g + f)
            if i % 10 == 0:
                pieces.append(p.pack_status(_status(timestamp_ms=i)))
        blob = b"".join(pieces)
        for chunking in ("bytewise", "random", "whole"):
            parser = p.FrameParser()
            seqs, statuses = [], []
            pos = 0
            while pos < len(blob):
                step = {"bytewise": 1, "whole": len(blob), "random": rng.randrange(1, 300)}[chunking]
                b, ev = parser.feed(blob[pos:pos + step])
                pos += step
                if b is not None:
                    seqs += b.seq.tolist()
                statuses += [e for e in ev if isinstance(e, p.StatusFrame)]
            self.assertEqual(seqs, list(range(50)), chunking)
            self.assertEqual([s.timestamp_ms for s in statuses], [0, 10, 20, 30, 40], chunking)
            self.assertEqual(parser.dropped_frames, 0, chunking)

    def test_truncated_frame_then_resync(self):
        # bytes lost mid-frame: frame 1 is cut short, frame 2 must still parse
        data = _stream_frame(0) + _stream_frame(1)[:30] + _stream_frame(2) + _stream_frame(3)
        parser = p.FrameParser()
        b, _ = parser.feed(data)
        self.assertEqual(b.seq.tolist(), [0, 2, 3])
        self.assertEqual(parser.dropped_frames, 1)

    def test_checksum_rejection(self):
        good0, bad, good2 = _stream_frame(0), bytearray(_stream_frame(1)), _stream_frame(2)
        bad[20] ^= 0x10
        st_bad = bytearray(p.pack_status(_status()))
        st_bad[-1] ^= 0xFF
        ack_bad = bytearray(p.pack_ack(1, 0))
        ack_bad[3] = 7
        parser = p.FrameParser()
        b, ev = parser.feed(good0 + bytes(bad) + bytes(st_bad) + bytes(ack_bad) + good2)
        self.assertEqual(b.seq.tolist(), [0, 2])
        self.assertEqual(ev, [])
        self.assertGreaterEqual(parser.bad_checksum, 3)
        self.assertEqual(parser.dropped_frames, 1)  # seq 1 lost

    def test_unknown_sync1_ignored(self):
        cmd_echo = p.pack_command(p.CMD_PING)  # 0xC3 is host->device only
        b, ev = p.FrameParser().feed(cmd_echo + b"\xa5\x00\x01\x02" + _stream_frame(5))
        self.assertEqual(b.seq.tolist(), [5])
        self.assertEqual(ev, [])

    def test_seq_gap_counting(self):
        parser = p.FrameParser()
        parser.feed(b"".join(_stream_frame(s) for s in (0, 1, 2, 5, 6, 10)))
        self.assertEqual(parser.dropped_frames, 2 + 3)
        # uint32 wrap is not a gap
        parser = p.FrameParser()
        parser.feed(b"".join(_stream_frame(s) for s in (0xFFFFFFFE, 0xFFFFFFFF, 0, 1)))
        self.assertEqual(parser.dropped_frames, 0)
        # gap across the wrap
        parser.feed(_stream_frame(4))
        self.assertEqual(parser.dropped_frames, 2)
        # backwards jump (firmware reboot / seq reset) is a reset, not a drop
        parser.feed(_stream_frame(0) + _stream_frame(1))
        self.assertEqual(parser.dropped_frames, 2)
        self.assertEqual(parser.seq_resets, 1)
        # reset_seq(): stream restart with a forward jump is not counted
        parser.reset_seq()
        parser.feed(_stream_frame(1000) + _stream_frame(1001))
        self.assertEqual(parser.dropped_frames, 2)

    def test_parser_throughput(self):
        seconds = 10
        blob = b"".join(_stream_frame(i) for i in range(int(seconds * p.STREAM_FRAME_RATE_HZ)))
        parser = p.FrameParser()
        t = time.perf_counter()
        for i in range(0, len(blob), 4096):
            parser.feed(blob[i:i + 4096])
        dt = time.perf_counter() - t
        self.assertEqual(parser.stream_frames, seconds * 5000)
        print(f"\n    parser: {seconds} s of stream in {dt * 1000:.0f} ms ({seconds / dt:.0f}x real time)", end=" ")
        self.assertLess(dt, seconds / 10, "parser must be >10x faster than real time")


class StorageTests(unittest.TestCase):
    def test_live_ring_wrap(self):
        ring = LiveRing(10)
        data = np.arange(3 * 25, dtype=np.int16).reshape(25, 3)
        ring.append(data[:4])
        np.testing.assert_array_equal(ring.last(10), data[:4])
        ring.append(data[4:13])     # wraps
        np.testing.assert_array_equal(ring.last(10), data[3:13])
        np.testing.assert_array_equal(ring.last(3), data[10:13])
        ring.append(data[13:25])    # bigger than capacity
        np.testing.assert_array_equal(ring.last(100), data[15:25])
        self.assertEqual(ring.total, 25)

    def test_session_cap(self):
        st = SessionStore(cap_samples=8 * 5)
        seq = np.arange(3, dtype=np.uint32)
        smp = np.ones((24, 3), dtype=np.int16)
        self.assertEqual(st.append(seq, smp), 3)
        self.assertEqual(st.append(seq + 3, smp * 2), 2)   # only 2 frames of room
        self.assertTrue(st.full)
        self.assertEqual(st.append(seq, smp), 0)
        s, x = st.snapshot()
        self.assertEqual(s.tolist(), [0, 1, 2, 3, 4])
        self.assertEqual(x.shape, (40, 3))
        self.assertEqual(int(x[-1, 0]), 2)

    def test_minmax_decimate_keeps_peaks(self):
        t = np.arange(100_000, dtype=float)
        y = np.zeros_like(t)
        y[12345] = 5.0
        y[77777] = -3.0
        td, yd = minmax_decimate(t, y, 1000)
        self.assertLessEqual(len(yd), 1000)
        self.assertEqual(yd.max(), 5.0)
        self.assertEqual(yd.min(), -3.0)
        self.assertTrue(np.all(np.diff(td) >= 0))

    def test_csv_export(self):
        seq = np.array([10, 11, 13], dtype=np.uint32)
        smp = np.arange(24 * 3, dtype=np.int16).reshape(24, 3) * 100 - 1500
        with tempfile.TemporaryDirectory() as d:
            path = os.path.join(d, "x.csv")
            n = write_csv(path, seq, smp, [0, 2], ["Ia_A", "Ic_A"])
            with open(path) as f:
                lines = f.read().splitlines()
        self.assertEqual(n, 24)
        self.assertEqual(lines[0], "seq,sample,t_s,Ia_A,Ic_A")
        self.assertEqual(len(lines), 25)
        self.assertEqual(lines[1], "10,0,0.000000,-1.500,-1.300")
        self.assertEqual(lines[9], "11,8,0.000200,0.900,1.100")
        self.assertEqual(lines[24].split(",")[0], "13")


class FftTests(unittest.TestCase):
    def test_harmonic_summary(self):
        fs, n = p.SAMPLE_RATE_HZ, 40000
        t = np.arange(n) / fs
        f1 = 1000 * 4 / 60  # 66.67 Hz, deliberately between bins
        rng = np.random.default_rng(0)
        # (order, % of fundamental); 23rd checks a high order still lands in its search window
        harmonics = {5: 6.0, 7: 3.0, 11: 1.0, 13: 1.0, 23: 1.0}
        x = 0.2 + 10 * np.sin(2 * np.pi * f1 * t) + rng.normal(0, 0.02, n)
        for h, pct in harmonics.items():
            x += pct / 10 * np.sin(2 * np.pi * h * f1 * t + h)
        freqs, amp = FFTWindow.amplitude_spectrum(x)
        self.assertAlmostEqual(freqs[1], 1.0)
        self.assertAlmostEqual(amp[0], 0.2, places=2)           # DC bin visible and calibrated
        dc, f1_est, a1, harm, thd = FFTWindow.harmonic_summary(freqs, amp)
        self.assertAlmostEqual(f1_est, f1, delta=0.1)           # sub-bin estimate, not 67.00
        self.assertAlmostEqual(a1, 10.0, delta=0.1)
        for h in (5, 7, 11, 13):
            self.assertAlmostEqual(harm[h], harmonics[h], delta=0.1, msg=f"H{h}")
        self.assertAlmostEqual(thd, math.sqrt(sum(v * v for v in harmonics.values())), delta=0.15)


# ------------------------------------------------------------------ e2e
class _Sim:
    def __init__(self, *args):
        self.proc = subprocess.Popen(
            [sys.executable, "-B", os.path.join(HERE, "sim_device.py"), "--quiet", *args],
            stdout=subprocess.PIPE, text=True,
        )
        self.path = self.proc.stdout.readline().strip()
        if not self.path.startswith("/dev/"):
            raise RuntimeError(f"sim did not print a pty path: {self.path!r}")

    def close(self):
        self.proc.terminate()
        self.proc.wait(5)
        self.proc.stdout.close()


class _RawLink:
    """Direct pyserial link to a sim, no SerialWorker (so no automatic heartbeat)."""

    def __init__(self, *sim_args):
        import serial
        self.sim = _Sim(*sim_args)
        self.ser = serial.Serial(self.sim.path, 8_000_000, timeout=0.01)
        self.ser.reset_input_buffer()
        self.parser = p.FrameParser()
        self.statuses, self.acks = [], []

    def send(self, cmd, param=0.0):
        self.ser.write(p.pack_command(cmd, param))
        return time.monotonic()

    def pump(self, seconds, until=None):
        t_end = time.monotonic() + seconds
        while time.monotonic() < t_end:
            _, ev = self.parser.feed(self.ser.read(self.ser.in_waiting or 1))
            for e in ev:
                (self.statuses if isinstance(e, p.StatusFrame) else self.acks).append(e)
            if until is not None and until():
                return True
        return False

    def state(self):
        return self.statuses[-1].motor_state if self.statuses else None

    def close(self):
        self.ser.close()
        self.sim.close()


class SimRawTests(unittest.TestCase):
    """sim_device.py on its own: BAD_FRAME / unknown command handling,
    HEARTBEAT, the 1 s link watchdog and the CSS-boot flag."""

    def test_heartbeat_ack(self):
        link = _RawLink()
        try:
            link.send(p.CMD_HEARTBEAT)
            self.assertTrue(link.pump(1.0, until=lambda: link.acks))
            self.assertEqual(link.acks, [p.AckFrame(p.CMD_HEARTBEAT, p.ACK_OK)])
        finally:
            link.close()

    def test_watchdog_trips_when_heartbeats_stop(self):
        link = _RawLink()
        try:
            for cmd, param in ((p.CMD_SET_SPEED, 60.0), (p.CMD_SET_RAMP, 200.0), (p.CMD_MOTOR_START, 0.0)):
                link.send(cmd, param)
            self.assertTrue(link.pump(1.0, until=lambda: link.state() == p.MOTOR_ALIGN))
            # heartbeats keep it alive for 1.5 s (> watchdog period)
            t_end = time.monotonic() + 1.5
            while time.monotonic() < t_end:
                last_cmd = link.send(p.CMD_HEARTBEAT)
                link.pump(0.2)
            self.assertNotIn(p.MOTOR_FAULT, [s.motor_state for s in link.statuses])
            # stop heartbeating: must trip ~1 s after the last valid command
            self.assertTrue(link.pump(2.0, until=lambda: link.state() == p.MOTOR_FAULT))
            trip = time.monotonic() - last_cmd
            print(f"\n    watchdog: FAULT seen {trip * 1000:.0f} ms after the last heartbeat", end=" ")
            self.assertGreater(trip, 0.95)
            self.assertLess(trip, 1.5)
            st = link.statuses[-1]
            self.assertEqual(st.fault_flags, p.FAULT_LINK_LOST)
            self.assertEqual(st.speed_applied_rpm, 0.0)
            self.assertEqual(st.v_amp, 0.0)
            # recovery
            link.acks.clear()
            link.send(p.CMD_CLEAR_FAULT)
            self.assertTrue(link.pump(1.0, until=lambda: link.state() == p.MOTOR_STOPPED))
            self.assertEqual(link.statuses[-1].fault_flags, 0)
            self.assertIn(p.AckFrame(p.CMD_CLEAR_FAULT, p.ACK_OK), link.acks)
        finally:
            link.close()

    def test_no_watchdog_trip_while_stopped(self):
        link = _RawLink()
        try:
            link.pump(2.0)   # no commands at all
            self.assertGreaterEqual(len(link.statuses), 15)
            self.assertTrue(all(s.motor_state == p.MOTOR_STOPPED and s.fault_flags == 0
                                for s in link.statuses))
        finally:
            link.close()

    def test_css_boot_flag(self):
        link = _RawLink("--css-boot")
        try:
            self.assertTrue(link.pump(1.0, until=lambda: link.statuses))
            st = link.statuses[-1]
            self.assertEqual(st.motor_state, p.MOTOR_FAULT)
            self.assertEqual(st.fault_flags, p.FAULT_CLOCK)
            self.assertEqual(p.decode_fault_flags(st.fault_flags), "CLOCK FAILURE (CSS) - board was reset")
            link.send(p.CMD_MOTOR_START)
            link.send(p.CMD_CLEAR_FAULT)
            self.assertTrue(link.pump(1.0, until=lambda: link.state() == p.MOTOR_STOPPED))
            self.assertEqual(link.acks, [p.AckFrame(p.CMD_MOTOR_START, p.ACK_REJECTED),
                                         p.AckFrame(p.CMD_CLEAR_FAULT, p.ACK_OK)])
            self.assertEqual(link.statuses[-1].fault_flags, 0)
        finally:
            link.close()

    def test_bad_frame_and_unknown_cmd(self):
        import serial
        sim = _Sim()
        try:
            ser = serial.Serial(sim.path, 8_000_000, timeout=0.01)
            ser.reset_input_buffer()
            bad = bytearray(p.pack_command(p.CMD_PING))
            bad[-1] ^= 0x55
            ser.write(bytes(bad) + p.pack_command(0x7F) + p.pack_command(p.CMD_PING))
            parser, events, t0 = p.FrameParser(), [], time.time()
            while time.time() - t0 < 1.0 and len([e for e in events if not isinstance(e, p.StatusFrame)]) < 4:
                _, ev = parser.feed(ser.read(ser.in_waiting or 1))
                events += ev
            ser.close()
        finally:
            sim.close()
        replies = [e for e in events if not isinstance(e, p.StatusFrame)]
        self.assertEqual(replies, [
            p.AckFrame(p.CMD_PING, p.ACK_BAD_FRAME),
            p.AckFrame(0x7F, p.ACK_BAD_FRAME),
            p.AckFrame(p.CMD_PING, p.ACK_OK),
            p.IdentFrame(p.IDENT_STRING),
        ])


class WorkerEndToEndTests(unittest.TestCase):
    """serial_worker.SerialWorker <-> sim_device.py over a pty."""

    @classmethod
    def setUpClass(cls):
        from PyQt5.QtCore import QCoreApplication
        cls.app = QCoreApplication.instance() or QCoreApplication([])

    def setUp(self):
        from serial_worker import SerialWorker
        self.sim = _Sim("--free-run")
        self.worker = SerialWorker(self.sim.path)
        self.errors = []
        self.worker.error.connect(self.errors.append)
        self.worker.start()
        self.results, self.statuses, self.idents = [], [], []
        self.n_samples = 0
        self.chunks = []
        self._pump(0.3)

    def tearDown(self):
        self.worker.stop()
        self.worker.wait(3000)
        self.sim.close()
        self.assertEqual(self.errors, [])

    def _pump(self, seconds, until=None):
        from serial_worker import CommandResult
        t_end = time.monotonic() + seconds
        while time.monotonic() < t_end:
            self.app.processEvents()
            for ev in self.worker.drain_events():
                if isinstance(ev, p.StatusFrame):
                    self.statuses.append(ev)
                elif isinstance(ev, CommandResult):
                    self.results.append(ev)
                elif isinstance(ev, p.IdentFrame):
                    self.idents.append(ev.ident)
            b = self.worker.drain_stream()
            if b is not None:
                self.chunks.append(b.samples)
                self.n_samples += len(b.samples)
            if until is not None and until():
                return True
            time.sleep(0.05)   # same cadence as the GUI timer
        return False

    def _outcomes(self):
        return [(p.cmd_name(r.cmd), r.outcome) for r in self.results]

    def _wait_state(self, state, timeout):
        return self._pump(timeout, until=lambda: self.statuses and self.statuses[-1].motor_state == state)

    def test_stream_status_ping(self):
        w = self.worker
        w.ping()
        w.start_streaming()
        self._pump(0.2)
        self.chunks.clear()
        self.n_samples = 0
        t0 = time.monotonic()
        n_status0 = len(self.statuses)
        self._pump(3.0)
        dt = time.monotonic() - t0
        w.stop_streaming()
        self._pump(0.3)

        frames_per_s = self.n_samples / 8 / dt
        print(f"\n    e2e: {self.n_samples / 8:.0f} frames in {dt:.2f} s = {frames_per_s:.0f} frames/s, "
              f"dropped={w.parser.dropped_frames}, bad_checksum={w.parser.bad_checksum}, "
              f"status={len(self.statuses) - n_status0}", end=" ")
        self.assertIn(("PING", "OK"), self._outcomes())
        self.assertIn(("STREAM_START", "OK"), self._outcomes())
        self.assertIn(("STREAM_STOP", "OK"), self._outcomes())
        self.assertEqual(self.idents, [p.IDENT_STRING])
        self.assertAlmostEqual(frames_per_s, 5000, delta=500)
        self.assertEqual(w.parser.dropped_frames, 0)
        self.assertEqual(w.parser.bad_checksum, 0)
        self.assertGreaterEqual(len(self.statuses) - n_status0, 25)
        self.assertEqual(self.statuses[-1].stream_on, 0)

        # channel order + mA->A scaling, end to end through the sim
        x = np.concatenate(self.chunks)[:40000].astype(float) * p.CURRENT_LSB_A
        self.assertEqual(len(x), 40000)
        res = {}
        for ph in range(3):
            freqs, amp = FFTWindow.amplitude_spectrum(x[:, ph])
            res[ph] = FFTWindow.harmonic_summary(freqs, amp)
        for ph in range(3):
            dc, f1, a1, harm, _ = res[ph]
            self.assertAlmostEqual(f1, 66.7, delta=1.0)
            self.assertAlmostEqual(a1, 10.0, delta=0.2)
            self.assertAlmostEqual(harm[5], 6.0, delta=0.3)
        self.assertAlmostEqual(res[1][0], 0.15, delta=0.03)    # DC only on Ib
        self.assertLess(abs(res[0][0]), 0.03)
        self.assertLess(abs(res[2][0]), 0.03)
        t = np.arange(40000) / p.SAMPLE_RATE_HZ
        ph_angle = [np.angle(np.sum(x[:, k] * np.exp(-2j * np.pi * (1000 * 4 / 60) * t))) for k in range(3)]
        lag_b = math.degrees(ph_angle[0] - ph_angle[1]) % 360
        lag_c = math.degrees(ph_angle[0] - ph_angle[2]) % 360
        self.assertAlmostEqual(lag_b, 120, delta=3)    # Ib lags Ia by 120 deg
        self.assertAlmostEqual(lag_c, 240, delta=3)

    def test_heartbeat_keeps_watchdog_alive(self):
        from serial_worker import CommandResult
        w = self.worker
        hb0 = w.hb_acked_ok
        w.start_motor(60.0, 200.0)
        self.assertTrue(self._wait_state(p.MOTOR_ALIGN, 1.0))
        t0 = time.monotonic()
        self._pump(3.5)     # ALIGN 2 s -> RAMP -> RUN; no other commands sent meanwhile
        dt = time.monotonic() - t0
        hb = w.hb_acked_ok - hb0
        print(f"\n    heartbeat: {hb} OK ACKs in {dt:.1f} s, motor states seen: "
              f"{sorted({p.motor_state_name(s.motor_state) for s in self.statuses})}", end=" ")
        self.assertNotIn(p.MOTOR_FAULT, [s.motor_state for s in self.statuses])
        self.assertEqual(self.statuses[-1].motor_state, p.MOTOR_RUN)
        self.assertEqual(self.statuses[-1].fault_flags, 0)
        self.assertGreaterEqual(hb, int(dt / p.HEARTBEAT_PERIOD_S) - 2)
        self.assertEqual(w.hb_acked_bad, 0)
        self.assertLess(time.monotonic() - w.hb_last_ack_time, 0.5)
        # heartbeat ACKs are counted, never reported as command results
        self.assertFalse([r for r in self.results
                          if isinstance(r, CommandResult) and r.cmd == p.CMD_HEARTBEAT])
        w.e_stop()
        self.assertTrue(self._wait_state(p.MOTOR_STOPPED, 0.5))

    def test_motor_state_machine_and_acks(self):
        w = self.worker
        w.start_motor(60.0, 200.0)   # ALIGN 2 s, then 0.3 s ramp
        self.assertTrue(self._wait_state(p.MOTOR_ALIGN, 1.0))
        self.assertEqual(self._outcomes()[-3:],
                         [("SET_SPEED", "OK"), ("SET_RAMP", "OK"), ("MOTOR_START", "OK")])
        self.assertEqual(self.statuses[-1].speed_ref_rpm, 60.0)
        self.assertEqual(self.statuses[-1].ramp_rpm_per_s, 200.0)

        # rejected while running
        self.results.clear()
        w.start_motor(60.0, 200.0)
        w.send_command(p.CMD_RECAL)
        self._pump(1.0, until=lambda: len(self.results) >= 4)
        self.assertEqual(self._outcomes(), [("SET_SPEED", "OK"), ("SET_RAMP", "OK"),
                                            ("MOTOR_START", "REJECTED"), ("RECAL", "REJECTED")])

        self.assertTrue(self._wait_state(p.MOTOR_RUN, 3.5), "ALIGN -> RAMP -> RUN")
        self.assertIn(p.MOTOR_RAMP, [s.motor_state for s in self.statuses])
        self.assertAlmostEqual(self.statuses[-1].speed_applied_rpm, 60.0)
        self.assertGreater(self.statuses[-1].v_amp, 0.0)

        # a failed step cancels the rest of its sequence
        self.results.clear()
        w.send_sequence([(p.CMD_RECAL, 0.0), (p.CMD_CLEAR_FAULT, 0.0)])
        self._pump(1.0, until=lambda: len(self.results) >= 2)
        self.assertEqual(self._outcomes(), [("RECAL", "REJECTED"), ("CLEAR_FAULT", "CANCELLED")])

        # ramped stop
        self.results.clear()
        w.motor_stop()
        self.assertTrue(self._wait_state(p.MOTOR_STOPPING, 0.5))
        self.assertTrue(self._wait_state(p.MOTOR_STOPPED, 1.5))
        self.assertIn(("MOTOR_STOP", "OK"), self._outcomes())

        # recal accepted when stopped
        self.results.clear()
        w.send_command(p.CMD_RECAL)
        self._pump(1.0, until=lambda: self.results)
        self.assertEqual(self._outcomes(), [("RECAL", "OK")])

        # E-STOP jumps the queue and cancels a pending start sequence
        self.results.clear()
        w.start_motor(60.0, 200.0)
        w.e_stop()
        self._pump(1.0, until=lambda: any(r.cmd == p.CMD_MOTOR_START for r in self.results)
                   and any(r.cmd == p.CMD_E_STOP for r in self.results))
        outcomes = dict(self._outcomes())
        self.assertEqual(outcomes["E_STOP"], "OK")
        self.assertEqual(outcomes["MOTOR_START"], "CANCELLED")
        self._pump(0.3)
        self.assertEqual(self.statuses[-1].motor_state, p.MOTOR_STOPPED)

        # E-STOP while running is immediate
        w.start_motor(60.0, 200.0)
        self.assertTrue(self._wait_state(p.MOTOR_ALIGN, 1.0))
        t0 = time.monotonic()
        w.e_stop()
        self.assertTrue(self._wait_state(p.MOTOR_STOPPED, 0.5))
        print(f"\n    e2e: E_STOP -> STOPPED status seen after {(time.monotonic() - t0) * 1000:.0f} ms "
              "(bounded by the 10 Hz STATUS rate)", end=" ")
        self.assertEqual(self.statuses[-1].speed_applied_rpm, 0.0)
        self.assertEqual(self.statuses[-1].v_amp, 0.0)


class FaultTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        from PyQt5.QtCore import QCoreApplication
        cls.app = QCoreApplication.instance() or QCoreApplication([])

    def test_fault_and_clear(self):
        from serial_worker import CommandResult, SerialWorker
        sim = _Sim("--fault-after", "0.2")
        w = SerialWorker(sim.path)
        w.start()
        statuses, results = [], []

        def pump(sec, until):
            t_end = time.monotonic() + sec
            while time.monotonic() < t_end:
                self.app.processEvents()
                for ev in w.drain_events():
                    (statuses if isinstance(ev, p.StatusFrame) else results).append(ev)
                if until():
                    return True
                time.sleep(0.05)
            return False
        try:
            pump(0.3, lambda: False)
            w.start_motor(30.0, 1000.0)
            self.assertTrue(pump(4.0, lambda: statuses and statuses[-1].motor_state == p.MOTOR_FAULT))
            self.assertEqual(p.decode_fault_flags(statuses[-1].fault_flags), "OVERCURRENT")
            results.clear()
            w.start_motor(30.0, 1000.0)
            w.send_command(p.CMD_CLEAR_FAULT)
            self.assertTrue(pump(1.0, lambda: len(results) >= 4))
            self.assertEqual([(p.cmd_name(r.cmd), r.outcome) for r in results if isinstance(r, CommandResult)],
                             [("SET_SPEED", "OK"), ("SET_RAMP", "OK"), ("MOTOR_START", "REJECTED"),
                              ("CLEAR_FAULT", "OK")])
            self.assertTrue(pump(0.5, lambda: statuses[-1].motor_state == p.MOTOR_STOPPED))
            self.assertEqual(statuses[-1].fault_flags, 0)
        finally:
            w.stop()
            w.wait(3000)
            sim.close()


if __name__ == "__main__":
    unittest.main()
