"""Linux device simulator for the HCA1001 3-phase firmware protocol.

Opens a pseudo-terminal, prints the slave device path (e.g. /dev/pts/5) on
the first line of stdout, and behaves like the firmware on the other end:

* answers every command frame with an ACK (PING additionally with IDENT
  "HCA1001_3PH_V2"; HEARTBEAT is ACKed OK),
* 1 s link watchdog: armed only while ALIGN/RAMP/RUN/STOPPING; any valid
  command (normally the host's 200 ms HEARTBEAT) refreshes it; on expiry
  outputs off -> FAULT with FAULT_LINK_LOST (bit3),
* sends STATUS at 10 Hz, always,
* sends STREAM frames at the real rate (5000 frames/s, 8 samples x Ia/Ib/Ic
  each, mA int16) while streaming is on,
* runs the motor state machine:
    STOPPED --MOTOR_START--> ALIGN (2 s) --> RAMP (at ramp rate) --> RUN
    MOTOR_STOP -> STOPPING (ramp down at ramp rate) -> STOPPED
    E_STOP     -> STOPPED immediately
    (optional) --fault-after S: overcurrent FAULT S seconds after entering RUN
    (optional) --css-boot: boot in FAULT with FAULT_CLOCK (bit1) set, as the
               firmware does after a clock-failure (CSS) self-reset
    CLEAR_FAULT: FAULT -> STOPPED

Synthetic currents: fundamental f = speed_applied_rpm * POLE_PAIRS / 60
(1000 rpm -> 66.7 Hz), 10 A peak while energized, plus a 6 % 5th harmonic,
a +0.15 A DC offset on Ib only, and ~20 mA noise. --free-run ignores the
motor state and always streams 10 A at 66.7 Hz (used by selftest.py).

Usage:
    python sim_device.py [--free-run] [--fault-after 5] [--css-boot]
then point the GUI's COM Port box at the printed /dev/pts/N path
(the port combo is editable), or run `python main.py --port /dev/pts/N`.
"""

import argparse
import errno
import fcntl
import math
import os
import random
import sys
import time
import tty

import numpy as np

import protocol as p

POLE_PAIRS = 4                 # 1000 rpm -> 66.67 Hz electrical
ALIGN_TIME_S = 2.0
I_PEAK_A = 10.0
H5_RATIO = 0.06
DC_OFFSET_IB_A = 0.15
NOISE_A = 0.02
ALIGN_CURRENT_A = 5.0
V_BOOST = 2.0                  # V/f: v_amp = V_BOOST + VF_GAIN * rpm
VF_GAIN = 0.022
FREE_RUN_FREQ_HZ = 1000.0 * POLE_PAIRS / 60.0

TX_BUFFER_LIMIT = 32 * 1024    # bytes queued for the pty before whole frames get dropped
MAX_FRAMES_PER_TICK = 1000
TICK_S = 0.002

STREAM_DTYPE = np.dtype([
    ("sync0", "u1"), ("sync1", "u1"), ("seq", "<u4"),
    ("data", "<i2", (p.SAMPLES_PER_FRAME * p.NUM_PHASES,)), ("chk", "u1"),
])
assert STREAM_DTYPE.itemsize == p.STREAM_SIZE


class SimDevice:
    def __init__(self, free_run=False, fault_after=None, css_boot=False, verbose=True):
        self.free_run = free_run
        self.fault_after = fault_after
        self.verbose = verbose

        self.master, self.slave = os.openpty()
        tty.setraw(self.slave)   # no echo / CRLF mangling before a client opens it
        tty.setraw(self.master)
        fl = fcntl.fcntl(self.master, fcntl.F_GETFL)
        fcntl.fcntl(self.master, fcntl.F_SETFL, fl | os.O_NONBLOCK)
        self.slave_path = os.ttyname(self.slave)

        self.t0 = time.monotonic()
        self.rx = bytearray()
        self.tx = bytearray()
        self.tx_dropped_frames = 0

        # motor model
        self.state = p.MOTOR_STOPPED
        self.fault_flags = 0
        self.speed_ref = 1000.0
        self.speed_applied = 0.0
        self.ramp = 20.0
        self.state_t = 0.0
        self.run_t = 0.0
        self.offsets = [2048.3, 2047.1, 2049.6, 1498.2]
        self.isr_max = 0.0
        self.last_valid_cmd = self.t0      # link watchdog reference
        if css_boot:
            self.state = p.MOTOR_FAULT
            self.fault_flags = p.FAULT_CLOCK

        # stream
        self.streaming = False
        self.seq = 0
        self.stream_t0 = 0.0
        self.frames_due_sent = 0
        self.theta = 0.0
        self.align_i = 0.0
        self.rng = np.random.default_rng(1)

        self.next_status = self.t0

    # ------------------------------------------------------------- tx
    def _send(self, data: bytes, is_stream=False):
        # Like a real UART, nothing piles up for a reader that isn't there:
        # whole frames are dropped once the small TX backlog is full (a
        # dropped STREAM frame shows up as a seq gap in the GUI).
        if len(self.tx) + len(data) > TX_BUFFER_LIMIT:
            if is_stream:
                self.tx_dropped_frames += len(data) // p.STREAM_SIZE
            return False
        self.tx += data
        return True

    def _flush_tx(self):
        while self.tx:
            try:
                n = os.write(self.master, self.tx)
            except BlockingIOError:
                return
            except OSError as exc:
                if exc.errno in (errno.EAGAIN, errno.EIO):
                    return
                raise
            if n <= 0:
                return
            del self.tx[:n]

    def log(self, msg):
        if self.verbose:
            print(f"[sim {time.monotonic() - self.t0:8.3f}] {msg}", flush=True)

    # ------------------------------------------------------- commands
    def _read_commands(self):
        try:
            data = os.read(self.master, 4096)
        except BlockingIOError:
            return
        except OSError as exc:
            if exc.errno in (errno.EAGAIN, errno.EIO):
                return
            raise
        self.rx += data
        while True:
            idx = self.rx.find(bytes([p.SYNC0, p.SYNC1_CMD]))
            if idx == -1:
                if self.rx and self.rx[-1] == p.SYNC0:
                    del self.rx[:-1]
                else:
                    self.rx.clear()
                return
            del self.rx[:idx]
            if len(self.rx) < p.CMD_SIZE:
                return
            frame = bytes(self.rx[:p.CMD_SIZE])
            cmd = p.parse_command(frame)
            if cmd is None:
                self.log(f"bad command frame {frame.hex(' ')}")
                self._send(p.pack_ack(frame[2], p.ACK_BAD_FRAME))
                del self.rx[:1]
                continue
            del self.rx[:p.CMD_SIZE]
            if cmd.cmd in p.CMD_NAMES:
                self.last_valid_cmd = time.monotonic()  # refreshes the link watchdog
            self._handle(cmd.cmd, cmd.param)

    def _handle(self, cmd, param):
        r = self._execute(cmd, param)
        if cmd == p.CMD_HEARTBEAT:
            self._send(p.pack_ack(cmd, r))   # 5/s: don't flood the log
            return
        self.log(f"{p.cmd_name(cmd)}({param:g}) -> {p.ack_result_name(r)}  state={p.motor_state_name(self.state)}")
        self._send(p.pack_ack(cmd, r))
        if cmd == p.CMD_PING and r == p.ACK_OK:
            self._send(p.pack_ident())

    def _execute(self, cmd, param):
        st = self.state
        running = st in (p.MOTOR_ALIGN, p.MOTOR_RAMP, p.MOTOR_RUN, p.MOTOR_STOPPING)
        if cmd in (p.CMD_PING, p.CMD_HEARTBEAT):
            return p.ACK_OK
        if cmd == p.CMD_STREAM_START:
            if not self.streaming:
                self.streaming = True
                self.stream_t0 = time.monotonic()
                self.frames_due_sent = 0
            return p.ACK_OK
        if cmd == p.CMD_STREAM_STOP:
            self.streaming = False
            return p.ACK_OK
        if cmd == p.CMD_MOTOR_START:
            if st != p.MOTOR_STOPPED:
                return p.ACK_REJECTED
            self._enter(p.MOTOR_ALIGN)
            self.speed_applied = 0.0
            return p.ACK_OK
        if cmd == p.CMD_MOTOR_STOP:
            if st in (p.MOTOR_ALIGN,):
                self._enter(p.MOTOR_STOPPED)
                self.speed_applied = 0.0
            elif st in (p.MOTOR_RAMP, p.MOTOR_RUN):
                self._enter(p.MOTOR_STOPPING)
            return p.ACK_OK
        if cmd == p.CMD_E_STOP:
            if st != p.MOTOR_FAULT:
                self._enter(p.MOTOR_STOPPED)
            self.speed_applied = 0.0
            return p.ACK_OK
        if cmd == p.CMD_SET_SPEED:
            if not math.isfinite(param):
                return p.ACK_REJECTED
            self.speed_ref = param
            return p.ACK_OK
        if cmd == p.CMD_SET_RAMP:
            if not math.isfinite(param) or param <= 0.0:
                return p.ACK_REJECTED
            self.ramp = param
            return p.ACK_OK
        if cmd == p.CMD_RECAL:
            if running or st == p.MOTOR_FAULT:
                return p.ACK_REJECTED
            self.offsets = [2048 + random.uniform(-3, 3) for _ in range(3)] + [1498 + random.uniform(-2, 2)]
            return p.ACK_OK
        if cmd == p.CMD_CLEAR_FAULT:
            if st == p.MOTOR_FAULT:
                self.fault_flags = 0
                self._enter(p.MOTOR_STOPPED)
            return p.ACK_OK
        return p.ACK_BAD_FRAME  # unknown command code

    def _enter(self, state):
        self.state = state
        self.state_t = 0.0
        if state == p.MOTOR_ALIGN:
            self.align_i = 0.0

    # ---------------------------------------------------------- motor
    def _step_motor(self, dt):
        self.state_t += dt
        st = self.state
        if (st in (p.MOTOR_ALIGN, p.MOTOR_RAMP, p.MOTOR_RUN, p.MOTOR_STOPPING)
                and time.monotonic() - self.last_valid_cmd > p.LINK_WATCHDOG_S):
            self.fault_flags |= p.FAULT_LINK_LOST
            self._enter(p.MOTOR_FAULT)
            self.speed_applied = 0.0
            self.log("link watchdog: no valid command for 1 s -> FAULT (LINK LOST)")
            return
        if st == p.MOTOR_ALIGN:
            if self.state_t >= ALIGN_TIME_S:
                self._enter(p.MOTOR_RAMP)
        elif st in (p.MOTOR_RAMP, p.MOTOR_RUN):
            err = self.speed_ref - self.speed_applied
            step = self.ramp * dt
            if abs(err) <= step:
                self.speed_applied = self.speed_ref
                if st != p.MOTOR_RUN:
                    self._enter(p.MOTOR_RUN)
                    self.run_t = 0.0
            else:
                self.speed_applied += math.copysign(step, err)
                if st != p.MOTOR_RAMP:
                    self._enter(p.MOTOR_RAMP)
            if self.state == p.MOTOR_RUN:
                self.run_t += dt
                if self.fault_after is not None and self.run_t >= self.fault_after:
                    self.fault_flags |= p.FAULT_OVERCURRENT
                    self._enter(p.MOTOR_FAULT)
                    self.speed_applied = 0.0
                    self.log("injected OVERCURRENT fault")
        elif st == p.MOTOR_STOPPING:
            step = self.ramp * dt
            if abs(self.speed_applied) <= step:
                self.speed_applied = 0.0
                self._enter(p.MOTOR_STOPPED)
            else:
                self.speed_applied -= math.copysign(step, self.speed_applied)

    def _v_amp(self):
        if self.state == p.MOTOR_ALIGN:
            return V_BOOST
        if self.state in (p.MOTOR_RAMP, p.MOTOR_RUN, p.MOTOR_STOPPING):
            return V_BOOST + VF_GAIN * abs(self.speed_applied)
        return 0.0

    def _send_status(self, now):
        isr = 6.4 + random.uniform(-0.3, 0.3)
        self.isr_max = max(self.isr_max, isr + random.choice((0.0, 0.0, 0.0, 0.8)))
        s = p.StatusFrame(
            timestamp_ms=int((now - self.t0) * 1000),
            motor_state=self.state, fault_flags=self.fault_flags,
            stream_on=int(self.streaming), reserved=0,
            speed_ref_rpm=self.speed_ref, speed_applied_rpm=self.speed_applied,
            ramp_rpm_per_s=self.ramp, v_amp=self._v_amp(),
            isr_time_us=isr, isr_time_max_us=self.isr_max,
            offsets=tuple(self.offsets),
        )
        self._send(p.pack_status(s))

    # --------------------------------------------------------- stream
    def _currents_ma(self, n_samples):
        """(n_samples, 3) int16 mA, continuing the phase accumulator."""
        fs = p.SAMPLE_RATE_HZ
        if self.free_run:
            freq, amp, energized = FREE_RUN_FREQ_HZ, I_PEAK_A, True
        else:
            freq = self.speed_applied * POLE_PAIRS / 60.0
            energized = self.state in (p.MOTOR_RAMP, p.MOTOR_RUN, p.MOTOR_STOPPING)
            amp = I_PEAK_A if energized else 0.0
        k = np.arange(1, n_samples + 1)
        theta = self.theta + 2 * np.pi * freq / fs * k
        self.theta = float(theta[-1] % (2 * np.pi))
        out = np.empty((n_samples, 3))
        for ph in range(3):
            th = theta - ph * 2 * np.pi / 3
            out[:, ph] = amp * (np.sin(th) + H5_RATIO * np.sin(5 * th))
        if not self.free_run and self.state == p.MOTOR_ALIGN:
            # DC alignment current along phase A, ramped in
            self.align_i = min(ALIGN_CURRENT_A, self.align_i + ALIGN_CURRENT_A * n_samples / fs)
            out[:, 0] += self.align_i
            out[:, 1] -= self.align_i / 2
            out[:, 2] -= self.align_i / 2
        if energized or self.state == p.MOTOR_ALIGN:
            out[:, 1] += DC_OFFSET_IB_A
        out += self.rng.normal(0.0, NOISE_A, out.shape)
        return np.clip(np.round(out * 1000.0), -32768, 32767).astype("<i2")

    def _send_stream(self, now):
        due = int((now - self.stream_t0) * p.STREAM_FRAME_RATE_HZ) - self.frames_due_sent
        if due <= 0:
            return
        if due > MAX_FRAMES_PER_TICK:
            # fell far behind (process stalled): skip ahead like a real overrun
            skipped = due - MAX_FRAMES_PER_TICK
            self.seq = (self.seq + skipped) & 0xFFFFFFFF
            self.frames_due_sent += skipped
            due = MAX_FRAMES_PER_TICK
        frames = np.zeros(due, dtype=STREAM_DTYPE)
        frames["sync0"] = p.SYNC0
        frames["sync1"] = p.SYNC1_STREAM
        frames["seq"] = (self.seq + np.arange(due, dtype=np.uint64)) & 0xFFFFFFFF
        frames["data"] = self._currents_ma(due * p.SAMPLES_PER_FRAME).reshape(due, -1)
        raw = frames.view(np.uint8).reshape(due, p.STREAM_SIZE)
        frames["chk"] = (raw[:, 2:-1].sum(axis=1, dtype=np.uint32) & 0xFF).astype(np.uint8)
        self.seq = (self.seq + due) & 0xFFFFFFFF
        self.frames_due_sent += due
        self._send(frames.tobytes(), is_stream=True)

    # ----------------------------------------------------------- loop
    def run(self, duration=None):
        last = time.monotonic()
        while True:
            now = time.monotonic()
            if duration is not None and now - self.t0 > duration:
                return
            self._read_commands()
            self._step_motor(now - last)
            last = now
            if self.streaming:
                self._send_stream(now)
            if now >= self.next_status:
                self._send_status(now)
                self.next_status += 0.1
                if self.next_status < now:
                    self.next_status = now + 0.1
            self._flush_tx()
            time.sleep(TICK_S)


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--free-run", action="store_true",
                    help="always stream 10 A / 66.7 Hz regardless of motor state")
    ap.add_argument("--fault-after", type=float, default=None, metavar="S",
                    help="inject an OVERCURRENT fault S seconds after reaching RUN")
    ap.add_argument("--css-boot", action="store_true",
                    help="boot in FAULT with the CSS clock-failure bit set (simulates a CSS self-reset)")
    ap.add_argument("--duration", type=float, default=None, metavar="S",
                    help="exit after S seconds (default: run until Ctrl+C)")
    ap.add_argument("--quiet", action="store_true", help="don't log commands")
    args = ap.parse_args()

    sim = SimDevice(free_run=args.free_run, fault_after=args.fault_after,
                    css_boot=args.css_boot, verbose=not args.quiet)
    print(sim.slave_path, flush=True)
    try:
        sim.run(args.duration)
    except KeyboardInterrupt:
        pass
    if sim.tx_dropped_frames:
        print(f"[sim] dropped {sim.tx_dropped_frames} stream frames (reader too slow)", file=sys.stderr)


if __name__ == "__main__":
    main()
