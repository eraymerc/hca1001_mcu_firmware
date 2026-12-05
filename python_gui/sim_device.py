"""Linux device simulator for the HCA1001 3-phase firmware protocol (V4).

Opens a pseudo-terminal, prints the slave device path (e.g. /dev/pts/5) on
the first line of stdout, and behaves like the firmware on the other end:

* answers every command frame with an ACK (PING additionally with IDENT
  "HCA1001_3PH_V4"; HEARTBEAT is ACKed OK),
* 1 s link watchdog: armed only while ALIGN/RAMP/RUN/STOPPING; any valid
  command (normally the host's 200 ms HEARTBEAT) refreshes it; on expiry
  outputs off -> FAULT with FAULT_LINK_LOST (bit3),
* sends STATUS at 10 Hz, always (V4: 67 bytes),
* sends STREAM frames at the real rate (~3750 frames/s, 8 samples x
  Ia, Ib, Ic, id, iq, theta) while streaming is on,
* runs the motor state machine. --control-type 0 (default, open loop V/f):
    STOPPED --MOTOR_START--> ALIGN (2 s) --> RAMP (at ramp rate) --> RUN
  --control-type 1 (FOC), with STATUS.foc_phase:
    ALIGN/align (0.5 s) --> RAMP/I-f (to 300 rpm) --> RAMP/handover (0.2 s)
    --> RAMP/closed loop (to speed ref) --> RUN/closed loop
  both:
    MOTOR_STOP -> STOPPING (ramp down at ramp rate) -> STOPPED
    E_STOP     -> STOPPED immediately
    CLEAR_FAULT: FAULT -> STOPPED
* FOC commands (only with --control-type 1; open-loop firmware REJECTs them):
    SET_ANGLE_SOURCE 0 -> OK when STOPPED/FAULT, else REJECTED
    SET_ANGLE_SOURCE 1 -> REJECTED (encoder not implemented) unless
                          --encoder-supported
    SET_HCA 0/1        -> OK. HCA state: requested -> 1 (waiting) until
                          RUN + closed loop, then 2 (ramping, 0.5 s), then
                          3 (active; the simulated 5th harmonic drops to 10 %)

Synthetic signals: theta is the angle the "modulator" uses (V/f angle,
I/f angle, or observer angle), electrical f = speed_applied_rpm *
POLE_PAIRS / 60 (1000 rpm -> 66.7 Hz). The current vector (id_ref,
iq_ref) is placed in that frame (inverse Park, amplitude-invariant), plus a
6 % 5th harmonic, a +0.15 A DC offset on Ib only and ~20 mA noise. The
streamed id/iq are the Park transform of those *measured* currents with
the streamed theta, so they carry the harmonics too (5th -> 6th in dq).
--free-run ignores the motor state and always streams 10 A at 66.7 Hz.

Park convention (amplitude-invariant):
    i_alpha = ia, i_beta = (ia + 2 ib) / sqrt(3)
    id =  i_alpha cos(theta) + i_beta sin(theta)
    iq = -i_alpha sin(theta) + i_beta cos(theta)

Usage:
    python sim_device.py [--free-run] [--fault-after 5] [--css-boot]
                         [--control-type N] [--ident V1|V2|V3|V4]
                         [--observer-lost-after S] [--encoder-supported]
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
ALIGN_TIME_S = 2.0             # open-loop V/f align
FOC_ALIGN_TIME_S = 0.5
FOC_IF_HANDOVER_RPM = 300.0
FOC_HANDOVER_TIME_S = 0.2
HCA_RAMP_TIME_S = 0.5
HCA_H5_REDUCTION = 0.9         # active HCA removes 90 % of the 5th harmonic
I_PEAK_A = 10.0
VF_CURRENT_ANGLE_DEG = 60.0    # open loop: current vector angle in the V/f frame
H5_RATIO = 0.06
DC_OFFSET_IB_A = 0.15
NOISE_A = 0.02
ALIGN_CURRENT_A = 5.0
V_BOOST = 2.0                  # V/f: v_amp = V_BOOST + VF_GAIN * rpm
VF_GAIN = 0.022
FREE_RUN_FREQ_HZ = 1000.0 * POLE_PAIRS / 60.0

TX_BUFFER_LIMIT = 64 * 1024    # bytes queued for the pty before whole frames get dropped
MAX_FRAMES_PER_TICK = 300      # 300 x 103 B = 31 KB, fits TX_BUFFER_LIMIT
TICK_S = 0.002

ACTIVE_STATES = (p.MOTOR_ALIGN, p.MOTOR_RAMP, p.MOTOR_RUN, p.MOTOR_STOPPING)


def _stream_dtype(layout):
    n = p.SAMPLES_PER_FRAME * p.STREAM_VALUES_PER_SAMPLE[layout]
    return np.dtype([
        ("sync0", "u1"), ("sync1", "u1"), ("seq", "<u4"),
        ("data", "<i2", (n,)), ("chk", "u1"),
    ])


STREAM_DTYPES = {lay: _stream_dtype(lay) for lay in (p.LAYOUT_V4, p.LAYOUT_LEGACY)}
assert STREAM_DTYPES[p.LAYOUT_V4].itemsize == p.STREAM_SIZE == 103
assert STREAM_DTYPES[p.LAYOUT_LEGACY].itemsize == p.LEGACY_STREAM_SIZE == 55


def theta_to_raw(theta_rad):
    """rad -> int16 (theta / 2pi * 65536, wrapped -- never clipped)."""
    raw = np.round(np.asarray(theta_rad) / (2 * np.pi) * 65536.0).astype(np.int64)
    return (((raw + 32768) & 0xFFFF) - 32768).astype("<i2")


def park(ia, ib, theta):
    i_alpha = ia
    i_beta = (ia + 2.0 * ib) / math.sqrt(3.0)
    c, s = np.cos(theta), np.sin(theta)
    return i_alpha * c + i_beta * s, -i_alpha * s + i_beta * c


class SimDevice:
    def __init__(self, free_run=False, fault_after=None, css_boot=False, control_type=0,
                 ident_version="V4", ident_string=None, observer_lost_after=None,
                 encoder_supported=False, verbose=True):
        self.free_run = free_run
        self.control_type = control_type & 0xFF
        self.fault_after = fault_after
        self.observer_lost_after = observer_lost_after
        self.encoder_supported = encoder_supported
        self.verbose = verbose
        self.version = ident_version
        self.ident = ident_string or f"HCA1001_3PH_{ident_version}"
        self.layout = p.VERSION_LAYOUT.get(ident_version, p.LAYOUT_V4)
        self.foc = self.control_type == p.CONTROL_FOC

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
        self.foc_phase = p.FOC_NA
        self.fault_flags = 0
        self.speed_ref = 1000.0
        self.speed_applied = 0.0
        self.ramp = 20.0
        self.state_t = 0.0
        self.phase_t = 0.0
        self.run_t = 0.0
        self.closed_loop_t = 0.0
        self.offsets = [2048.3, 2047.1, 2049.6, 1498.2]
        self.isr_max = 0.0
        self.last_valid_cmd = self.t0      # link watchdog reference
        self.angle_source = p.ANGLE_ENCODERLESS
        self.hca_requested = False
        self.hca_state = p.HCA_OFF
        self.hca_t = 0.0
        if css_boot:
            self.state = p.MOTOR_FAULT
            self.fault_flags = p.FAULT_CLOCK

        # stream
        self.streaming = False
        self.seq = 0
        self.stream_t0 = 0.0
        self.frames_due_sent = 0
        self.theta = 0.0               # modulator angle, rad
        self.align_i = 0.0
        self.last_idq = (0.0, 0.0)
        self.rng = np.random.default_rng(1)

        self.next_status = self.t0

    # ------------------------------------------------------------- tx
    def _send(self, data: bytes, is_stream=False):
        # Like a real UART, nothing piles up for a reader that isn't there:
        # whole frames are dropped once the small TX backlog is full (a
        # dropped STREAM frame shows up as a seq gap in the GUI).
        if len(self.tx) + len(data) > TX_BUFFER_LIMIT:
            if is_stream:
                self.tx_dropped_frames += len(data) // STREAM_DTYPES[self.layout].itemsize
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
    def _known_cmds(self):
        known = set(p.CMD_NAMES)
        if self.version != "V4":
            known -= {p.CMD_SET_ANGLE_SOURCE, p.CMD_SET_HCA}
        if self.version == "V1":
            known.discard(p.CMD_HEARTBEAT)
        return known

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
            if cmd.cmd in self._known_cmds():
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
            self._send(p.pack_ident(self.ident))

    def _execute(self, cmd, param):
        if cmd not in self._known_cmds():
            return p.ACK_BAD_FRAME  # unknown command code
        st = self.state
        running = st in ACTIVE_STATES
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
            if st == p.MOTOR_ALIGN:
                self._stop_now()
            elif st in (p.MOTOR_RAMP, p.MOTOR_RUN):
                self._enter(p.MOTOR_STOPPING)
            return p.ACK_OK
        if cmd == p.CMD_E_STOP:
            if st != p.MOTOR_FAULT:
                self._stop_now()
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
        if cmd == p.CMD_SET_ANGLE_SOURCE:
            if not self.foc or param not in (0.0, 1.0):
                return p.ACK_REJECTED
            if param == 1.0 and not self.encoder_supported:
                return p.ACK_REJECTED          # encoder mode not implemented yet
            if st not in (p.MOTOR_STOPPED, p.MOTOR_FAULT):
                return p.ACK_REJECTED
            self.angle_source = int(param)
            return p.ACK_OK
        if cmd == p.CMD_SET_HCA:
            if not self.foc or param not in (0.0, 1.0):
                return p.ACK_REJECTED
            self.hca_requested = param == 1.0
            return p.ACK_OK
        return p.ACK_BAD_FRAME

    def _enter(self, state):
        self.state = state
        self.state_t = 0.0
        if state == p.MOTOR_ALIGN:
            self.align_i = 0.0
            self._set_foc_phase(p.FOC_ALIGN if self.foc else p.FOC_NA)
        elif state in (p.MOTOR_STOPPED, p.MOTOR_FAULT):
            self._set_foc_phase(p.FOC_NA)

    def _set_foc_phase(self, phase):
        if phase != self.foc_phase:
            self.foc_phase = phase
            self.phase_t = 0.0
            if phase == p.FOC_CLOSED_LOOP:
                self.closed_loop_t = 0.0

    def _stop_now(self):
        self._enter(p.MOTOR_STOPPED)
        self.speed_applied = 0.0

    def _fault(self, bit, why):
        self.fault_flags |= bit
        self._enter(p.MOTOR_FAULT)
        self.speed_applied = 0.0
        self.log(why)

    # ---------------------------------------------------------- motor
    def _ramp_toward(self, target, dt):
        err = target - self.speed_applied
        step = self.ramp * dt
        if abs(err) <= step:
            self.speed_applied = target
            return True
        self.speed_applied += math.copysign(step, err)
        return False

    def _step_motor(self, dt):
        self.state_t += dt
        self.phase_t += dt
        st = self.state
        if st in ACTIVE_STATES and time.monotonic() - self.last_valid_cmd > p.LINK_WATCHDOG_S \
                and self.version != "V1":
            self._fault(p.FAULT_LINK_LOST, "link watchdog: no valid command for 1 s -> FAULT (LINK LOST)")
        elif st == p.MOTOR_ALIGN:
            if self.state_t >= (FOC_ALIGN_TIME_S if self.foc else ALIGN_TIME_S):
                self._enter(p.MOTOR_RAMP)
                self._set_foc_phase(p.FOC_IF if self.foc else p.FOC_NA)
        elif st in (p.MOTOR_RAMP, p.MOTOR_RUN):
            if self.foc and self.foc_phase == p.FOC_IF:
                target = math.copysign(min(abs(self.speed_ref), FOC_IF_HANDOVER_RPM), self.speed_ref)
                if self._ramp_toward(target, dt):
                    self._set_foc_phase(p.FOC_HANDOVER)
            elif self.foc and self.foc_phase == p.FOC_HANDOVER:
                if self.phase_t >= FOC_HANDOVER_TIME_S:
                    self._set_foc_phase(p.FOC_CLOSED_LOOP)
            else:
                reached = self._ramp_toward(self.speed_ref, dt)
                new = p.MOTOR_RUN if reached else p.MOTOR_RAMP
                if new != st:
                    self._enter(new)
                    if new == p.MOTOR_RUN:
                        self.run_t = 0.0
            if self.foc_phase == p.FOC_CLOSED_LOOP:
                self.closed_loop_t += dt
                if self.observer_lost_after is not None and self.closed_loop_t >= self.observer_lost_after:
                    self._fault(p.FAULT_OBSERVER_LOST, "injected OBSERVER LOST fault")
            if self.state == p.MOTOR_RUN:
                self.run_t += dt
                if self.fault_after is not None and self.run_t >= self.fault_after:
                    self._fault(p.FAULT_OVERCURRENT, "injected OVERCURRENT fault")
        elif st == p.MOTOR_STOPPING:
            if self._ramp_toward(0.0, dt):
                self._stop_now()
        self._step_hca(dt)

    def _step_hca(self, dt):
        if not self.hca_requested:
            self.hca_state = p.HCA_OFF
            return
        ready = self.state == p.MOTOR_RUN and self.foc_phase == p.FOC_CLOSED_LOOP
        if not ready:
            self.hca_state = p.HCA_WAITING
            return
        if self.hca_state in (p.HCA_OFF, p.HCA_WAITING):
            self.hca_state = p.HCA_RAMPING
            self.hca_t = 0.0
        elif self.hca_state == p.HCA_RAMPING:
            self.hca_t += dt
            if self.hca_t >= HCA_RAMP_TIME_S:
                self.hca_state = p.HCA_ACTIVE

    def _hca_gain(self):
        if self.hca_state == p.HCA_ACTIVE:
            return 1.0
        if self.hca_state == p.HCA_RAMPING:
            return min(1.0, self.hca_t / HCA_RAMP_TIME_S)
        return 0.0

    def _v_amp(self):
        if self.state == p.MOTOR_ALIGN:
            return V_BOOST
        if self.state in (p.MOTOR_RAMP, p.MOTOR_RUN, p.MOTOR_STOPPING):
            return V_BOOST + VF_GAIN * abs(self.speed_applied)
        return 0.0

    def _idq_ref(self):
        """Current vector (id, iq) in the modulator frame, amps."""
        if self.free_run:
            return 0.0, I_PEAK_A
        if self.state == p.MOTOR_ALIGN:
            return self.align_i, 0.0
        if self.state in (p.MOTOR_RAMP, p.MOTOR_RUN, p.MOTOR_STOPPING):
            if self.foc:
                return 0.0, math.copysign(I_PEAK_A, self.speed_applied or 1.0)
            g = math.radians(VF_CURRENT_ANGLE_DEG)
            return I_PEAK_A * math.cos(g), I_PEAK_A * math.sin(g)
        return 0.0, 0.0

    def _speed_est(self):
        if not self.foc or self.state not in (p.MOTOR_RAMP, p.MOTOR_RUN, p.MOTOR_STOPPING):
            return 0.0
        noise = 0.05 if self.foc_phase in (p.FOC_IF, p.FOC_HANDOVER) else 0.005
        return self.speed_applied * (1.0 + random.uniform(-noise, noise))

    def _send_status(self, now):
        isr = 6.4 + random.uniform(-0.3, 0.3) + (2.0 if self.foc else 0.0)
        self.isr_max = max(self.isr_max, isr + random.choice((0.0, 0.0, 0.0, 0.8)))
        if self.streaming:
            id_a, iq_a = self.last_idq
        else:
            id_a, iq_a = self._idq_ref()
        s = p.StatusFrame(
            timestamp_ms=int((now - self.t0) * 1000),
            motor_state=self.state, fault_flags=self.fault_flags,
            stream_on=int(self.streaming), control_type=self.control_type,
            speed_ref_rpm=self.speed_ref, speed_applied_rpm=self.speed_applied,
            ramp_rpm_per_s=self.ramp, v_amp=self._v_amp(),
            isr_time_us=isr, isr_time_max_us=self.isr_max,
            offsets=tuple(self.offsets),
            angle_source=self.angle_source if self.foc else p.ANGLE_ENCODERLESS,
            hca_state=self.hca_state, foc_phase=self.foc_phase, reserved=0,
            speed_est_rpm=self._speed_est(), id_A=id_a, iq_A=iq_a,
        )
        self._send(p.pack_status(s, self.layout))

    # --------------------------------------------------------- stream
    def _samples_raw(self, n_samples):
        """(n_samples, 6) int16: Ia, Ib, Ic, id, iq [mA], theta [1/65536 turn]."""
        fs = p.SAMPLE_RATE_HZ
        if self.free_run:
            freq = FREE_RUN_FREQ_HZ
        elif self.state == p.MOTOR_ALIGN:
            freq = 0.0
        else:
            freq = self.speed_applied * POLE_PAIRS / 60.0
        if not self.free_run and self.state == p.MOTOR_ALIGN:
            # DC alignment current along phase A (theta = 0), ramped in
            self.theta = 0.0
            self.align_i = min(ALIGN_CURRENT_A, self.align_i + ALIGN_CURRENT_A * n_samples / fs)
        k = np.arange(1, n_samples + 1)
        theta = self.theta + 2 * np.pi * freq / fs * k
        self.theta = float(theta[-1] % (2 * np.pi))

        id_ref, iq_ref = self._idq_ref()
        mag = math.hypot(id_ref, iq_ref)
        alpha = theta + math.atan2(iq_ref, id_ref)
        h5 = H5_RATIO * (1.0 - HCA_H5_REDUCTION * self._hca_gain())
        cur = np.empty((n_samples, 3))
        for ph in range(3):
            a = alpha - ph * 2 * np.pi / 3
            cur[:, ph] = mag * (np.cos(a) + h5 * np.cos(5 * a))
        energized = self.free_run or self.state in ACTIVE_STATES
        if energized:
            cur[:, 1] += DC_OFFSET_IB_A
        cur += self.rng.normal(0.0, NOISE_A, cur.shape)
        cur_ma = np.clip(np.round(cur * 1000.0), -32768, 32767)

        theta_raw = theta_to_raw(theta)
        theta_used = theta_raw.astype(float) * (2 * np.pi / 65536.0)
        i_d, i_q = park(cur_ma[:, 0] / 1000.0, cur_ma[:, 1] / 1000.0, theta_used)
        self.last_idq = (float(i_d.mean()), float(i_q.mean()))

        out = np.empty((n_samples, p.NUM_SIGNALS), dtype="<i2")
        out[:, :3] = cur_ma.astype("<i2")
        out[:, 3] = np.clip(np.round(i_d * 1000.0), -32768, 32767).astype("<i2")
        out[:, 4] = np.clip(np.round(i_q * 1000.0), -32768, 32767).astype("<i2")
        out[:, 5] = theta_raw
        return out

    def _send_stream(self, now):
        due = int((now - self.stream_t0) * p.STREAM_FRAME_RATE_HZ) - self.frames_due_sent
        if due <= 0:
            return
        if due > p.STREAM_FRAME_RATE_HZ:
            # more than 1 s behind (process stalled): skip ahead like a real overrun
            skipped = due - MAX_FRAMES_PER_TICK
            self.seq = (self.seq + skipped) & 0xFFFFFFFF
            self.frames_due_sent += skipped
        due = min(due, MAX_FRAMES_PER_TICK)   # catch up over the next ticks
        dtype = STREAM_DTYPES[self.layout]
        vps = p.STREAM_VALUES_PER_SAMPLE[self.layout]
        frames = np.zeros(due, dtype=dtype)
        frames["sync0"] = p.SYNC0
        frames["sync1"] = p.SYNC1_STREAM
        frames["seq"] = (self.seq + np.arange(due, dtype=np.uint64)) & 0xFFFFFFFF
        frames["data"] = self._samples_raw(due * p.SAMPLES_PER_FRAME)[:, :vps].reshape(due, -1)
        raw = frames.view(np.uint8).reshape(due, dtype.itemsize)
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
    ap.add_argument("--control-type", type=int, default=p.CONTROL_OPEN_LOOP_VF, metavar="N",
                    help="STATUS.control_type to report: 0 = open loop V/f (default), 1 = FOC, "
                         "other values show as unknown in the GUI")
    ap.add_argument("--ident", default="V4", choices=("V1", "V2", "V3", "V4"),
                    help="firmware version to emulate: V1-V3 use the legacy 55/51-byte "
                         "STREAM/STATUS layouts (Ia/Ib/Ic only, no FOC commands)")
    ap.add_argument("--ident-string", default=None, metavar="STR",
                    help="send this IDENT string instead (e.g. to test an unsupported ident)")
    ap.add_argument("--observer-lost-after", type=float, default=None, metavar="S",
                    help="FOC: inject an OBSERVER LOST fault S seconds after reaching closed loop")
    ap.add_argument("--encoder-supported", action="store_true",
                    help="accept SET_ANGLE_SOURCE 1 (default: REJECTED like the current firmware)")
    ap.add_argument("--duration", type=float, default=None, metavar="S",
                    help="exit after S seconds (default: run until Ctrl+C)")
    ap.add_argument("--quiet", action="store_true", help="don't log commands")
    args = ap.parse_args()

    sim = SimDevice(free_run=args.free_run, fault_after=args.fault_after,
                    css_boot=args.css_boot, control_type=args.control_type,
                    ident_version=args.ident, ident_string=args.ident_string,
                    observer_lost_after=args.observer_lost_after,
                    encoder_supported=args.encoder_supported,
                    verbose=not args.quiet)
    print(sim.slave_path, flush=True)
    try:
        sim.run(args.duration)
    except KeyboardInterrupt:
        pass
    if sim.tx_dropped_frames:
        print(f"[sim] dropped {sim.tx_dropped_frames} stream frames (reader too slow)", file=sys.stderr)


if __name__ == "__main__":
    main()
