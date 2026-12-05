"""Background thread that owns the serial port exclusively: it is the only
thread that ever calls read()/write() on it. Connects, feeds bytes into
protocol.FrameParser (resync on 0xA5 + known sync1, checksum, seq-gap
counting), and buffers parsed data for the GUI thread to pull.

Commands from the GUI thread are handed over through thread-safe queues
instead of calling _ser.write() directly - a plain method call from the GUI
thread would run write() on the GUI thread's own stack (Python threading
doesn't move it onto this QThread), and a write() that ever blocks (e.g.
USB hiccup, full OS buffer) would freeze the whole UI. Draining the queues
here keeps all serial I/O off the GUI thread.

Command flow control: every command is answered by exactly one ACK, so
normal commands are sent one at a time -- the next one only goes out after
the previous one's ACK (or ACK_TIMEOUT_S). That lets a multi-command sequence (Start Motor = SET_SPEED,
SET_RAMP, MOTOR_START) abort before MOTOR_START if an earlier step was not
acknowledged OK. E_STOP and MOTOR_STOP are *priority* commands: they are
written immediately, ahead of anything queued, and they cancel every queued
(not yet sent) command, so a pending MOTOR_START can never go out after
the user pressed stop.

Identification: STREAM / STATUS lengths depend on the firmware version
(V1-V3 legacy vs V4), so the worker PINGs on connect and whenever no STATUS
has been decoded for IDENTIFY_RETRY_S; protocol.FrameParser switches layout
itself on an accepted IDENT. self.parser.version tells the GUI which one.

Heartbeat: while connected, CMD_HEARTBEAT is written every
HEARTBEAT_PERIOD_S (200 ms) directly to the port, bypassing both queues and
the ACK gating, so it is never stuck behind a Start Motor sequence. The
device's 1 s link watchdog stops the motor (FAULT, FAULT_LINK_LOST) if
heartbeats stop while it is running. Heartbeat ACKs are only counted
(hb_* attributes), never put in the command log. The firmware RX side must
therefore parse a byte stream: heartbeats, priority commands and a normal
command can arrive back to back.

Parsed data goes into plain thread-safe queue.Queue objects, *not* a Qt
signal emitted per frame. Emitting a signal for every frame (5000/s) lets
Qt's cross-thread event queue grow without bound the moment rendering falls
behind arrival rate. Instead, MainWindow pulls with drain_stream() /
drain_events() on its own GUI timer, so redraw cost is decoupled from how
fast data arrives: a slow render just means fewer, larger pulls, never a
growing backlog.
"""

import queue
import time
from collections import deque
from typing import NamedTuple

import numpy as np
from PyQt5.QtCore import QThread, pyqtSignal
import serial

from protocol import (
    CMD_E_STOP,
    CMD_HEARTBEAT,
    HEARTBEAT_PERIOD_S,
    CMD_MOTOR_START,
    CMD_MOTOR_STOP,
    CMD_PING,
    CMD_SET_RAMP,
    CMD_SET_SPEED,
    CMD_STREAM_START,
    CMD_STREAM_STOP,
    AckFrame,
    FrameParser,
    IdentFrame,
    StatusFrame,
    StreamBatch,
    ack_result_name,
    pack_command,
)

BAUDRATE = 8_000_000  # must match hlpuart1.Init.BaudRate in Core/Src/main.c
READ_TIMEOUT_S = 0.005  # bounds command latency (incl. E-STOP) when the line is idle
MAX_READ = 65536
WRITE_TIMEOUT_S = 1.0  # bound worst-case write() blocking time, belt-and-braces
ACK_TIMEOUT_S = 0.5
IDENTIFY_RETRY_S = 1.0  # auto-PING again if no STATUS has been decoded for this long

PRIORITY_CMDS = (CMD_E_STOP, CMD_MOTOR_STOP)


class CommandResult(NamedTuple):
    """Outcome of one command, for the GUI's command log.

    outcome: "OK" / "REJECTED" / "BAD_FRAME" / "UNKNOWN(n)" (from the ACK),
             "TIMEOUT" (no ACK within ACK_TIMEOUT_S),
             "CANCELLED" (never sent: an earlier step of its sequence failed,
             or E_STOP / MOTOR_STOP flushed the queue),
             "WRITE_ERROR".
    unsolicited: an ACK arrived that matches no command we sent.
    """
    cmd: int
    param: float
    outcome: str
    unsolicited: bool = False


class _Cmd:
    __slots__ = ("cmd", "param", "chain", "t_sent")

    def __init__(self, cmd, param=0.0, chain=None):
        self.cmd = cmd
        self.param = float(param)
        self.chain = chain      # object shared by all steps of one sequence, or None
        self.t_sent = 0.0


class _Chain:
    __slots__ = ("aborted",)

    def __init__(self):
        self.aborted = False


class SerialWorker(QThread):
    connected = pyqtSignal(str)          # port name
    disconnected = pyqtSignal()
    error = pyqtSignal(str)

    def __init__(self, port_name: str, parent=None):
        super().__init__(parent)
        self._port_name = port_name
        self._ser: serial.Serial | None = None
        self._running = False
        self._cmd_queue: "queue.Queue[_Cmd]" = queue.Queue()
        self._prio_queue: "queue.Queue[_Cmd]" = queue.Queue()
        self._stream_queue: "queue.Queue[StreamBatch]" = queue.Queue()
        self._event_queue: queue.Queue = queue.Queue()  # StatusFrame/IdentFrame/CommandResult
        self.parser = FrameParser()  # counters are read (not written) by the GUI thread
        # worker-thread-only state
        self._inflight: _Cmd | None = None
        self._prio_pending: deque = deque()
        self._next_heartbeat = 0.0
        # Heartbeat statistics: written only by this thread, read (not
        # written) by the GUI thread -- plain attribute reads are atomic.
        self.hb_sent = 0
        self.hb_acked_ok = 0
        self.hb_acked_bad = 0           # REJECTED / BAD_FRAME (e.g. V1 firmware)
        self.hb_last_ack_time: float | None = None   # time.monotonic()
        self.hb_last_result = ""
        # Identification: STREAM/STATUS lengths depend on the firmware
        # version, so the parser decodes nothing but ACK/IDENT until a PING
        # is answered. The worker PINGs on connect and again whenever no
        # STATUS has been decoded for IDENTIFY_RETRY_S (lost PING, or the
        # board was reflashed/reset while the port stayed open). These
        # internal PINGs and their ACKs never reach the command log.
        self._last_status_rx: float | None = None
        self._next_auto_ping = 0.0
        self._auto_ping_outstanding = 0
        self.auto_pings_sent = 0

    # --- public control API, safe to call from the GUI thread ---
    # These only enqueue; the actual serial.write() happens inside run(),
    # on this worker thread.
    def send_command(self, cmd: int, param: float = 0.0):
        if cmd in PRIORITY_CMDS:
            self._prio_queue.put(_Cmd(cmd, param))
        else:
            self._cmd_queue.put(_Cmd(cmd, param))

    def send_sequence(self, steps):
        """steps: iterable of (cmd, param). Sent in order, each after the
        previous one's ACK; if any step is not ACKed OK the rest are
        cancelled."""
        chain = _Chain()
        for cmd, param in steps:
            self._cmd_queue.put(_Cmd(cmd, param, chain))

    def start_motor(self, speed_rpm: float, ramp_rpm_per_s: float):
        self.send_sequence([
            (CMD_SET_SPEED, speed_rpm),
            (CMD_SET_RAMP, ramp_rpm_per_s),
            (CMD_MOTOR_START, 0.0),
        ])

    def motor_stop(self):
        self.send_command(CMD_MOTOR_STOP)

    def e_stop(self):
        self.send_command(CMD_E_STOP)

    def start_streaming(self):
        self.send_command(CMD_STREAM_START)

    def stop_streaming(self):
        self.send_command(CMD_STREAM_STOP)

    def ping(self):
        self.send_command(CMD_PING)

    def stop(self):
        self._running = False

    def drain_stream(self):
        """Non-blocking pull of every STREAM frame parsed since the last call,
        merged into one StreamBatch (or None). Call from a GUI-thread timer."""
        batches = []
        while True:
            try:
                batches.append(self._stream_queue.get_nowait())
            except queue.Empty:
                break
        if not batches:
            return None
        if len(batches) == 1:
            return batches[0]
        return StreamBatch(
            np.concatenate([b.seq for b in batches]),
            np.concatenate([b.samples for b in batches]),
            batches[-1].layout,
        )

    def drain_events(self):
        """Non-blocking pull of StatusFrame / IdentFrame / CommandResult items."""
        events = []
        while True:
            try:
                events.append(self._event_queue.get_nowait())
            except queue.Empty:
                break
        return events

    # --- internal, only ever runs on this thread ---
    def _write(self, c: _Cmd) -> bool:
        try:
            self._ser.write(pack_command(c.cmd, c.param))
        except OSError as exc:  # SerialException / SerialTimeoutException are OSErrors
            self._event_queue.put(CommandResult(c.cmd, c.param, "WRITE_ERROR"))
            self.error.emit(f"Serial write error: {exc}")
            return False
        c.t_sent = time.monotonic()
        if c.cmd == CMD_STREAM_START:
            self.parser.reset_seq()  # a stream restart is never a dropped-frame gap
        return True

    def _cancel(self, c: _Cmd):
        self._event_queue.put(CommandResult(c.cmd, c.param, "CANCELLED"))

    def _fail_chain(self, chain):
        if chain is not None:
            chain.aborted = True

    def _send_heartbeat(self, now: float):
        """Written straight to the port, outside both command queues and the
        one-in-flight ACK gating, so a pending Start Motor sequence (or a
        slow ACK) can never delay it. Its ACK is counted, not logged."""
        if now < self._next_heartbeat:
            return
        self._next_heartbeat = now + HEARTBEAT_PERIOD_S
        try:
            self._ser.write(pack_command(CMD_HEARTBEAT))
        except OSError as exc:
            self.error.emit(f"Serial write error (heartbeat): {exc}")
            self._running = False
            return
        self.hb_sent += 1

    def _auto_identify(self, now: float):
        if now < self._next_auto_ping:
            return
        if (self.parser.layout is not None and self._last_status_rx is not None
                and now - self._last_status_rx < IDENTIFY_RETRY_S):
            return
        self._next_auto_ping = now + IDENTIFY_RETRY_S
        try:
            self._ser.write(pack_command(CMD_PING))
        except OSError as exc:
            self.error.emit(f"Serial write error (identify): {exc}")
            self._running = False
            return
        self._auto_ping_outstanding = min(self._auto_ping_outstanding + 1, 3)
        self.auto_pings_sent += 1

    def _service_commands(self):
        # 1) priority commands: written immediately, flush the normal queue
        while True:
            try:
                c = self._prio_queue.get_nowait()
            except queue.Empty:
                break
            while True:
                try:
                    self._cancel(self._cmd_queue.get_nowait())
                except queue.Empty:
                    break
            if self._inflight is not None:
                self._fail_chain(self._inflight.chain)
            if self._write(c):
                self._prio_pending.append(c)

        now = time.monotonic()

        # 2) ACK timeouts
        if self._inflight is not None and now - self._inflight.t_sent > ACK_TIMEOUT_S:
            c = self._inflight
            self._inflight = None
            self._event_queue.put(CommandResult(c.cmd, c.param, "TIMEOUT"))
            self._fail_chain(c.chain)
        while self._prio_pending and now - self._prio_pending[0].t_sent > ACK_TIMEOUT_S:
            c = self._prio_pending.popleft()
            self._event_queue.put(CommandResult(c.cmd, c.param, "TIMEOUT"))

        # 3) next normal command, one in flight at a time
        while self._inflight is None:
            try:
                c = self._cmd_queue.get_nowait()
            except queue.Empty:
                break
            if c.chain is not None and c.chain.aborted:
                self._cancel(c)
                continue
            if self._write(c):
                self._inflight = c
            else:
                self._fail_chain(c.chain)

    def _on_ack(self, ack: AckFrame):
        outcome = ack_result_name(ack.result)
        if ack.cmd == CMD_HEARTBEAT:
            self.hb_last_ack_time = time.monotonic()
            self.hb_last_result = outcome
            if outcome == "OK":
                self.hb_acked_ok += 1
            else:
                self.hb_acked_bad += 1
            return
        for c in self._prio_pending:
            if c.cmd == ack.cmd:
                self._prio_pending.remove(c)
                self._event_queue.put(CommandResult(c.cmd, c.param, outcome))
                return
        c = self._inflight
        if c is not None and c.cmd == ack.cmd:
            self._inflight = None
            if outcome != "OK":
                self._fail_chain(c.chain)
            self._event_queue.put(CommandResult(c.cmd, c.param, outcome))
            return
        if ack.cmd == CMD_PING and self._auto_ping_outstanding > 0:
            self._auto_ping_outstanding -= 1   # internal identification PING
            return
        # A PING's IDENT may arrive before its ACK and already released it.
        self._event_queue.put(
            CommandResult(ack.cmd, float("nan"), outcome, unsolicited=ack.cmd != CMD_PING)
        )

    def _on_ident(self, ident: IdentFrame):
        # Firmware might send IDENT without (or before) an ACK for PING; don't
        # make the command queue wait ACK_TIMEOUT_S in that case.
        if self._inflight is not None and self._inflight.cmd == CMD_PING:
            self._inflight = None
        self._event_queue.put(ident)

    def run(self):
        try:
            self._ser = serial.Serial(
                self._port_name, BAUDRATE, timeout=READ_TIMEOUT_S, write_timeout=WRITE_TIMEOUT_S
            )
        except (serial.SerialException, ValueError) as exc:
            self.error.emit(f"Could not open {self._port_name}: {exc}")
            return

        try:
            self._ser.reset_input_buffer()
        except serial.SerialException:
            pass
        self.parser.reset_counters()
        self.connected.emit(self._port_name)
        self._running = True

        while self._running:
            now = time.monotonic()
            self._send_heartbeat(now)
            self._auto_identify(now)
            if not self._running:
                break
            self._service_commands()

            try:
                chunk = self._ser.read(min(MAX_READ, self._ser.in_waiting or 1))
            except OSError as exc:  # SerialException, or a bare OSError from in_waiting on a dead port
                self.error.emit(f"Serial read error: {exc}")
                break

            if chunk:
                batch, events = self.parser.feed(chunk)
                if batch is not None:
                    self._stream_queue.put(batch)
                for ev in events:
                    if isinstance(ev, AckFrame):
                        self._on_ack(ev)
                    elif isinstance(ev, IdentFrame):
                        self._on_ident(ev)
                    else:
                        if isinstance(ev, StatusFrame):
                            self._last_status_rx = time.monotonic()
                        self._event_queue.put(ev)

        try:
            # Priority commands requested right before disconnect (e.g.
            # "stop motor, then disconnect") still go out; then stop the
            # stream so the next connect isn't greeted by a flood. On a dead
            # port (cable pulled) these fail -- ignore that and still close.
            while True:
                try:
                    c = self._prio_queue.get_nowait()
                except queue.Empty:
                    break
                self._ser.write(pack_command(c.cmd, c.param))
            self._ser.write(pack_command(CMD_STREAM_STOP))
            self._ser.flush()
        except Exception:
            pass
        finally:
            try:
                self._ser.close()
            except Exception:
                pass
            self.disconnected.emit()
