"""Wire protocol shared with the 3-phase firmware (LPUART1 / ST-LINK VCP).

Keep this file in sync with the C structs by hand -- there is no code
generation step. Every frame is little-endian and packed (no padding), so
the C side must use __attribute__((packed)) structs (or memcpy into a byte
buffer) to get exactly these sizes.

Frame layout, all frames:
    [0] sync0 = 0xA5
    [1] sync1 = frame type (see below)
    [2 .. -2] payload
    [-1] checksum = sum(frame[2:-1]) & 0xFF   (sync bytes NOT included)

Device -> host, protocol V4 (IDENT "HCA1001_3PH_V4"):
    STREAM  sync1=0x5A  "<BBI48hB"                  103 bytes, ~3750 frames/s (30 kHz / 8)
            uint32 seq, then 8 samples x (Ia, Ib, Ic, id, iq, theta), sample-major.
            Ia..iq in mA; theta = angle used by the modulator,
            int16 = theta / (2 pi) * 65536 wrapped (so -32768..32767 = -180..180 deg).
    STATUS  sync1=0x5B  "<BBIBBBBffffff4fBBBBfffB"  67 bytes, 10 Hz, always sent
            uint32 timestamp_ms, uint8 motor_state, fault_flags, stream_on,
            control_type (0 = open loop V/f, 1 = FOC), float speed_ref_rpm,
            speed_applied_rpm, ramp_rpm_per_s, v_amp, isr_time_us,
            isr_time_max_us, offsets[4], then (V4 only) uint8 angle_source,
            hca_state, foc_phase, reserved, float speed_est_rpm, id_A, iq_A.
    ACK     sync1=0x5C  "<BBBBB"                      5 bytes, one per command
    IDENT   sync1=0x5D  "<BB16sB"                    19 bytes, reply to PING

    V1-V3 ("legacy" layout) use the same sync1 values but STREAM
    "<BBI24hB" (55 bytes, Ia/Ib/Ic only) and STATUS "<BBIBBBBffffff4fB"
    (51 bytes, ends after offsets[4]). Because the lengths differ, the
    parser needs the version before it can decode STREAM / STATUS: a
    FrameParser created without a layout decodes only ACK and IDENT and
    switches layout itself when it sees an accepted IDENT. The host PINGs
    on connect (serial_worker does this automatically).

Host -> device:
    CMD     sync1=0xC3  "<BBBfB"             8 bytes

Link supervision (protocol V2 and later):
    The host sends CMD_HEARTBEAT (0x04, param 0.0) every 200 ms while
    connected; the device ACKs it (OK) like any other command. Any valid
    command refreshes the device's 1 s link watchdog. The watchdog is armed
    only while the motor is active (ALIGN/RAMP/RUN/STOPPING); on expiry the
    device turns the outputs off and enters FAULT with FAULT_LINK_LOST
    (bit3). CLEAR_FAULT clears it.

Clock failure (CSS): the board resets itself and boots into FAULT with
FAULT_CLOCK (bit1) set; CLEAR_FAULT clears it. No wire change.

FOC (V4, control_type == 1): SET_ANGLE_SOURCE (0x17: 0 = encoderless /
observer, 1 = encoder -- not implemented in firmware yet, answered
REJECTED; accepted only while STOPPED or FAULT) and SET_HCA (0x18: 0 off,
1 on). New fault bit4 OBSERVER_LOST.

This module is pure Python + numpy (no Qt, no pyserial) so the parser can
be unit-tested and reused by sim_device.py.
"""

import struct
from typing import NamedTuple, Optional

import numpy as np

SYNC0 = 0xA5

# --- device -> host frame types (sync1) ---
SYNC1_STREAM = 0x5A
SYNC1_STATUS = 0x5B
SYNC1_ACK = 0x5C
SYNC1_IDENT = 0x5D
# --- host -> device ---
SYNC1_CMD = 0xC3

# --- layouts ---
LAYOUT_LEGACY = "legacy"   # V1..V3
LAYOUT_V4 = "v4"

# '<' little-endian (Cortex-M4 and x86/x64 both are), packed.
STREAM_FORMAT = "<BBI48hB"                  # V4
STATUS_FORMAT = "<BBIBBBBffffff4fBBBBfffB"  # V4
LEGACY_STREAM_FORMAT = "<BBI24hB"           # V1..V3
LEGACY_STATUS_FORMAT = "<BBIBBBBffffff4fB"  # V1..V3
ACK_FORMAT = "<BBBBB"
IDENT_FORMAT = "<BB16sB"
CMD_FORMAT = "<BBBfB"

STREAM_SIZE = struct.calcsize(STREAM_FORMAT)                 # 103
STATUS_SIZE = struct.calcsize(STATUS_FORMAT)                 # 67
LEGACY_STREAM_SIZE = struct.calcsize(LEGACY_STREAM_FORMAT)   # 55
LEGACY_STATUS_SIZE = struct.calcsize(LEGACY_STATUS_FORMAT)   # 51
ACK_SIZE = struct.calcsize(ACK_FORMAT)                       # 5
IDENT_SIZE = struct.calcsize(IDENT_FORMAT)                   # 19
CMD_SIZE = struct.calcsize(CMD_FORMAT)                       # 8

# --- stream data ---
# Firmware ADC / control ISR rate: TIM8 ~15 kHz center-aligned PWM, sampled
# at peak and valley. Center-aligned period = 2 * ARR timer clocks, so
# f_PWM = 170 MHz / (2 * ARR) = 15001.76 Hz with ARR = 5666, and the stream
# rate is 2 * f_PWM. Each current sample is the hardware average of 16 ADC
# conversions over the trailing half PWM period (wire format unchanged).
PWM_ARR = 5666
SAMPLE_RATE_HZ = 2.0 * 170e6 / (2.0 * PWM_ARR)   # 30003.53 Hz
SAMPLES_PER_FRAME = 8
STREAM_FRAME_RATE_HZ = SAMPLE_RATE_HZ / SAMPLES_PER_FRAME   # ~3750 frames/s
NUM_PHASES = 3
CURRENT_LSB_A = 1e-3                # int16 unit on the wire is mA
THETA_LSB_DEG = 360.0 / 65536.0     # int16 theta: full turn = 65536 counts
STREAM_DATA_OFFSET = 6              # byte offset of the int16 block

# Values per sample on the wire, per layout
STREAM_VALUES_PER_SAMPLE = {LAYOUT_LEGACY: 3, LAYOUT_V4: 6}

# Every stored / plotted sample has these columns (legacy streams fill the
# last three with 0 and the GUI hides them).
SIGNAL_NAMES = ("ia", "ib", "ic", "id", "iq", "theta")
NUM_SIGNALS = len(SIGNAL_NAMES)
PHASE_SIGNALS = ("ia", "ib", "ic")
FOC_SIGNALS = ("id", "iq", "theta")
SIGNAL_LABELS = {
    "ia": "Ia (A)",
    "ib": "Ib (A)",
    "ic": "Ic (A)",
    "id": "id (A)",
    "iq": "iq (A)",
    "theta": "θ (deg)",
}
SIGNAL_UNITS = {"ia": "A", "ib": "A", "ic": "A", "id": "A", "iq": "A", "theta": "deg"}
SIGNAL_SCALE = {  # raw int16 -> engineering unit
    "ia": CURRENT_LSB_A, "ib": CURRENT_LSB_A, "ic": CURRENT_LSB_A,
    "id": CURRENT_LSB_A, "iq": CURRENT_LSB_A, "theta": THETA_LSB_DEG,
}
SIGNAL_CSV_NAMES = {
    "ia": "Ia_A", "ib": "Ib_A", "ic": "Ic_A", "id": "Id_A", "iq": "Iq_A", "theta": "Theta_deg",
}

# --- commands (host -> device) ---
CMD_PING = 0x01
CMD_STREAM_START = 0x02
CMD_STREAM_STOP = 0x03
CMD_HEARTBEAT = 0x04          # V2: link keep-alive, sent every HEARTBEAT_PERIOD_S
CMD_MOTOR_START = 0x10
CMD_MOTOR_STOP = 0x11
CMD_E_STOP = 0x12
CMD_SET_SPEED = 0x13
CMD_SET_RAMP = 0x14
CMD_RECAL = 0x15
CMD_CLEAR_FAULT = 0x16
CMD_SET_ANGLE_SOURCE = 0x17   # V4: param 0 = encoderless, 1 = encoder (only STOPPED/FAULT)
CMD_SET_HCA = 0x18            # V4: param 0 = off, 1 = on

CMD_NAMES = {
    CMD_PING: "PING",
    CMD_STREAM_START: "STREAM_START",
    CMD_STREAM_STOP: "STREAM_STOP",
    CMD_HEARTBEAT: "HEARTBEAT",
    CMD_MOTOR_START: "MOTOR_START",
    CMD_MOTOR_STOP: "MOTOR_STOP",
    CMD_E_STOP: "E_STOP",
    CMD_SET_SPEED: "SET_SPEED",
    CMD_SET_RAMP: "SET_RAMP",
    CMD_RECAL: "RECAL",
    CMD_CLEAR_FAULT: "CLEAR_FAULT",
    CMD_SET_ANGLE_SOURCE: "SET_ANGLE_SOURCE",
    CMD_SET_HCA: "SET_HCA",
}

# --- ACK result codes ---
ACK_OK = 0
ACK_REJECTED = 1
ACK_BAD_FRAME = 2
ACK_RESULT_NAMES = {
    ACK_OK: "OK",
    ACK_REJECTED: "REJECTED",
    ACK_BAD_FRAME: "BAD_FRAME",
}

# --- STATUS fields ---
MOTOR_STOPPED = 0
MOTOR_ALIGN = 1
MOTOR_RAMP = 2
MOTOR_RUN = 3
MOTOR_STOPPING = 4
MOTOR_FAULT = 5
MOTOR_STATE_NAMES = {
    MOTOR_STOPPED: "STOPPED",
    MOTOR_ALIGN: "ALIGN",
    MOTOR_RAMP: "RAMP",
    MOTOR_RUN: "RUN",
    MOTOR_STOPPING: "STOPPING",
    MOTOR_FAULT: "FAULT",
}

FAULT_OVERCURRENT = 1 << 0
FAULT_CLOCK = 1 << 1        # HSE clock security system
FAULT_OVERRUN = 1 << 2      # ADC / ISR overrun
FAULT_LINK_LOST = 1 << 3    # V2: no valid command (heartbeat) for LINK_WATCHDOG_S while active
FAULT_OBSERVER_LOST = 1 << 4  # V4: sensorless angle estimate invalid
FAULT_KNOWN_MASK = (FAULT_OVERCURRENT | FAULT_CLOCK | FAULT_OVERRUN | FAULT_LINK_LOST
                    | FAULT_OBSERVER_LOST)
FAULT_BIT_NAMES = (
    (FAULT_OVERCURRENT, "OVERCURRENT"),
    (FAULT_CLOCK, "CLOCK FAILURE (CSS) - board was reset"),
    (FAULT_OVERRUN, "ADC/ISR OVERRUN"),
    (FAULT_LINK_LOST, "LINK LOST (no heartbeat)"),
    (FAULT_OBSERVER_LOST, "OBSERVER LOST (sensorless angle invalid)"),
)

# STATUS.control_type (byte 9, right after stream_on)
CONTROL_OPEN_LOOP_VF = 0
CONTROL_FOC = 1
CONTROL_TYPE_NAMES = {
    CONTROL_OPEN_LOOP_VF: "Open loop (V/f)",
    CONTROL_FOC: "FOC",
}

# V4 STATUS.angle_source / SET_ANGLE_SOURCE param
ANGLE_ENCODERLESS = 0
ANGLE_ENCODER = 1
ANGLE_SOURCE_NAMES = {
    ANGLE_ENCODERLESS: "Enkodersiz (observer)",
    ANGLE_ENCODER: "Enkoderli",
}

# V4 STATUS.hca_state
HCA_OFF = 0
HCA_WAITING = 1      # requested, waiting for closed loop / steady state
HCA_RAMPING = 2
HCA_ACTIVE = 3
HCA_STATE_NAMES = {
    HCA_OFF: "off",
    HCA_WAITING: "requested / waiting",
    HCA_RAMPING: "ramping",
    HCA_ACTIVE: "active",
}

# V4 STATUS.foc_phase
FOC_NA = 0           # n/a or open loop
FOC_ALIGN = 1
FOC_IF = 2           # I/f start-up
FOC_HANDOVER = 3
FOC_CLOSED_LOOP = 4
FOC_PHASE_NAMES = {
    FOC_NA: "n/a",
    FOC_ALIGN: "align",
    FOC_IF: "I/f",
    FOC_HANDOVER: "handover",
    FOC_CLOSED_LOOP: "closed loop",
}

IDENT_STRING = "HCA1001_3PH_V4"          # what current firmware (and sim_device.py) sends
ACCEPTED_IDENTS = {                       # ident -> protocol version shown in the UI
    "HCA1001_3PH_V1": "V1",               # no HEARTBEAT / link watchdog
    "HCA1001_3PH_V2": "V2",               # 40 kHz stream (20 kHz PWM)
    "HCA1001_3PH_V3": "V3",               # 30 kHz stream (15 kHz PWM)
    "HCA1001_3PH_V4": "V4",               # FOC: id/iq/theta stream, longer STATUS
}
VERSION_LAYOUT = {"V1": LAYOUT_LEGACY, "V2": LAYOUT_LEGACY, "V3": LAYOUT_LEGACY, "V4": LAYOUT_V4}
# Versions whose stream rate differs from SAMPLE_RATE_HZ (time axis / FFT would be wrong).
LEGACY_RATE_VERSIONS = {"V1": 40_000.0, "V2": 40_000.0}

HEARTBEAT_PERIOD_S = 0.2
LINK_WATCHDOG_S = 1.0                     # device side; documented here for reference


def _name(table, value):
    return table.get(value, f"unknown ({value})")


def motor_state_name(state: int) -> str:
    return MOTOR_STATE_NAMES.get(state, f"UNKNOWN({state})")


def ack_result_name(result: int) -> str:
    return ACK_RESULT_NAMES.get(result, f"UNKNOWN({result})")


def cmd_name(cmd: int) -> str:
    return CMD_NAMES.get(cmd, f"0x{cmd:02X}")


def decode_fault_flags(flags: int) -> str:
    if flags == 0:
        return "none"
    parts = [name for bit, name in FAULT_BIT_NAMES if flags & bit]
    unknown = flags & ~FAULT_KNOWN_MASK
    if unknown:
        parts.append(f"unknown bits 0x{unknown:02X}")
    return ", ".join(parts)


def control_type_name(control_type: int) -> str:
    return _name(CONTROL_TYPE_NAMES, control_type)


def angle_source_name(v: int) -> str:
    return _name(ANGLE_SOURCE_NAMES, v)


def hca_state_name(v: int) -> str:
    return _name(HCA_STATE_NAMES, v)


def foc_phase_name(v: int) -> str:
    return _name(FOC_PHASE_NAMES, v)


def ident_version(ident: str) -> Optional[str]:
    """"V1" .. "V4" for a supported device, None for anything else."""
    return ACCEPTED_IDENTS.get(ident)


def layout_for_ident(ident: str) -> Optional[str]:
    v = ident_version(ident)
    return VERSION_LAYOUT[v] if v is not None else None


def frame_sizes(layout: Optional[str]) -> dict:
    """sync1 -> total frame length for every device frame type decodable
    with `layout` (None = not identified yet: ACK and IDENT only)."""
    sizes = {SYNC1_ACK: ACK_SIZE, SYNC1_IDENT: IDENT_SIZE}
    if layout == LAYOUT_V4:
        sizes.update({SYNC1_STREAM: STREAM_SIZE, SYNC1_STATUS: STATUS_SIZE})
    elif layout == LAYOUT_LEGACY:
        sizes.update({SYNC1_STREAM: LEGACY_STREAM_SIZE, SYNC1_STATUS: LEGACY_STATUS_SIZE})
    return sizes


def checksum8(payload) -> int:
    return sum(payload) & 0xFF


# --------------------------------------------------------------- frames
class StatusFrame(NamedTuple):
    timestamp_ms: int
    motor_state: int
    fault_flags: int
    stream_on: int
    control_type: int  # CONTROL_* (byte was "reserved" before the rename; same offset)
    speed_ref_rpm: float
    speed_applied_rpm: float
    ramp_rpm_per_s: float
    v_amp: float
    isr_time_us: float
    isr_time_max_us: float
    offsets: tuple     # (Ia, Ib, Ic, Vref) ADC offset codes
    # --- V4 only; None when decoded from a legacy (V1..V3) STATUS ---
    angle_source: Optional[int] = None
    hca_state: Optional[int] = None
    foc_phase: Optional[int] = None
    reserved: Optional[int] = None
    speed_est_rpm: Optional[float] = None
    id_A: Optional[float] = None
    iq_A: Optional[float] = None

    @property
    def is_v4(self) -> bool:
        return self.angle_source is not None


class AckFrame(NamedTuple):
    cmd: int
    result: int


class IdentFrame(NamedTuple):
    ident: str


class CommandFrame(NamedTuple):
    cmd: int
    param: float


def _finish(body: bytes) -> bytes:
    """Append the checksum byte to a frame that ends just before it."""
    return body + bytes([checksum8(body[2:])])


def pack_stream(seq: int, samples, layout: str = LAYOUT_V4) -> bytes:
    """samples: raw int16 values, sample-major -- V4: 8 x (Ia, Ib, Ic, id,
    iq, theta) = 48 values; legacy: 8 x (Ia, Ib, Ic) = 24 values (or anything
    numpy can reshape to that)."""
    n = SAMPLES_PER_FRAME * STREAM_VALUES_PER_SAMPLE[layout]
    arr = np.asarray(samples, dtype="<i2").reshape(n)
    body = struct.pack("<BBI", SYNC0, SYNC1_STREAM, seq & 0xFFFFFFFF) + arr.tobytes()
    return _finish(body)


def pack_status(s: StatusFrame, layout: str = LAYOUT_V4) -> bytes:
    fields = [
        SYNC0, SYNC1_STATUS, s.timestamp_ms & 0xFFFFFFFF,
        s.motor_state, s.fault_flags, s.stream_on, s.control_type,
        s.speed_ref_rpm, s.speed_applied_rpm, s.ramp_rpm_per_s, s.v_amp,
        s.isr_time_us, s.isr_time_max_us, *s.offsets,
    ]
    if layout == LAYOUT_V4:
        fields += [
            s.angle_source or 0, s.hca_state or 0, s.foc_phase or 0, s.reserved or 0,
            s.speed_est_rpm or 0.0, s.id_A or 0.0, s.iq_A or 0.0,
        ]
        fmt = STATUS_FORMAT
    else:
        fmt = LEGACY_STATUS_FORMAT
    return _finish(struct.pack(fmt[:-1], *fields))


def pack_ack(cmd: int, result: int) -> bytes:
    return _finish(struct.pack("<BBBB", SYNC0, SYNC1_ACK, cmd & 0xFF, result & 0xFF))


def pack_ident(ident: str = IDENT_STRING) -> bytes:
    return _finish(struct.pack("<BB16s", SYNC0, SYNC1_IDENT, ident.encode("ascii")[:16]))


def pack_command(cmd: int, param: float = 0.0) -> bytes:
    return _finish(struct.pack("<BBBf", SYNC0, SYNC1_CMD, cmd & 0xFF, float(param)))


def parse_command(buf: bytes) -> Optional[CommandFrame]:
    """Validate one CMD_SIZE-byte host->device frame (used by sim_device.py)."""
    if len(buf) != CMD_SIZE or buf[0] != SYNC0 or buf[1] != SYNC1_CMD:
        return None
    if checksum8(buf[2:-1]) != buf[-1]:
        return None
    _, _, cmd, param, _ = struct.unpack(CMD_FORMAT, buf)
    return CommandFrame(cmd, param)


def _unpack_status(frame: bytes) -> StatusFrame:
    v4 = len(frame) == STATUS_SIZE
    v = struct.unpack(STATUS_FORMAT if v4 else LEGACY_STATUS_FORMAT, frame)
    s = StatusFrame(
        timestamp_ms=v[2], motor_state=v[3], fault_flags=v[4], stream_on=v[5],
        control_type=v[6], speed_ref_rpm=v[7], speed_applied_rpm=v[8],
        ramp_rpm_per_s=v[9], v_amp=v[10], isr_time_us=v[11],
        isr_time_max_us=v[12], offsets=tuple(v[13:17]),
    )
    if v4:
        s = s._replace(angle_source=v[17], hca_state=v[18], foc_phase=v[19], reserved=v[20],
                       speed_est_rpm=v[21], id_A=v[22], iq_A=v[23])
    return s


# --------------------------------------------------------------- parser
class StreamBatch(NamedTuple):
    """All STREAM frames parsed from one feed() call.

    seq:     uint32 array, one entry per frame
    samples: int16 array of shape (n_frames * 8, NUM_SIGNALS), raw wire
             units, columns SIGNAL_NAMES (Ia, Ib, Ic, id, iq, theta). For
             legacy (V1..V3) frames the id/iq/theta columns are 0.
    layout:  LAYOUT_V4 or LAYOUT_LEGACY
    """
    seq: np.ndarray
    samples: np.ndarray
    layout: str = LAYOUT_V4


class FrameParser:
    """Incremental byte-stream parser for device -> host frames.

    feed() bytes in whatever chunks the port delivers; it returns
    (stream_batch_or_None, [other frames in arrival order]).

    Layout / version: STREAM and STATUS lengths depend on the firmware
    version (see module docstring). `layout=None` (the default) decodes
    only ACK and IDENT until an *accepted* IDENT arrives; the parser then
    switches to that version's layout immediately, for the rest of the same
    buffer too. An unknown ident does not change the layout. Pass
    layout=LAYOUT_V4 / LAYOUT_LEGACY to skip identification (tests, sim).

    Resync: scan for 0xA5, look sync1 up in the layout's size table, wait
    for the full length, verify the checksum. Unknown sync1 or a bad
    checksum slides forward one byte only, so a real frame starting inside
    the rejected region is still found.

    Sequence-gap accounting: dropped_frames += (seq - expected) for every
    forward jump. A jump of >= 2**31 is treated as a sequence reset (e.g.
    firmware reboot), not as a drop. Call reset_seq() whenever the stream is
    (re)started so a restart never counts as a gap.
    """

    def __init__(self, layout: Optional[str] = None):
        self._buf = bytearray()
        self.layout: Optional[str] = None
        self.version: Optional[str] = None   # "V1".."V4" once identified
        self.ident: Optional[str] = None     # last IDENT string seen (accepted or not)
        self._sizes = frame_sizes(None)
        self.set_layout(layout)
        self.expected_seq: Optional[int] = None
        self.dropped_frames = 0
        self.seq_resets = 0
        self.stream_frames = 0
        self.bad_checksum = 0
        self.bytes_skipped = 0

    def set_layout(self, layout: Optional[str]):
        if layout not in (None, LAYOUT_LEGACY, LAYOUT_V4):
            raise ValueError(layout)
        if layout != self.layout:
            self.expected_seq = None
        self.layout = layout
        self._sizes = frame_sizes(layout)

    def reset_seq(self):
        self.expected_seq = None

    def reset_counters(self):
        self.reset_seq()
        self.dropped_frames = 0
        self.seq_resets = 0
        self.stream_frames = 0
        self.bad_checksum = 0
        self.bytes_skipped = 0

    def _account_seq(self, seq: int):
        if self.expected_seq is not None:
            gap = (seq - self.expected_seq) & 0xFFFFFFFF
            if gap:
                if gap < 0x80000000:
                    self.dropped_frames += gap
                else:
                    self.seq_resets += 1
        self.expected_seq = (seq + 1) & 0xFFFFFFFF

    def _flush_stream(self, seqs, payload, layout, batches):
        if seqs:
            vps = STREAM_VALUES_PER_SAMPLE[layout]
            raw = np.frombuffer(bytes(payload), dtype="<i2").reshape(-1, vps)
            if vps != NUM_SIGNALS:
                full = np.zeros((len(raw), NUM_SIGNALS), dtype=np.int16)
                full[:, :vps] = raw
                raw = full
            batches.append(StreamBatch(np.array(seqs, dtype=np.uint32), raw, layout))

    def feed(self, data: bytes):
        buf = self._buf
        buf.extend(data)
        events = []
        batches = []
        seqs = []
        payload = bytearray()
        pos = 0
        n = len(buf)

        while True:
            idx = buf.find(SYNC0, pos)
            if idx == -1:
                self.bytes_skipped += n - pos
                pos = n
                break
            if idx > pos:
                self.bytes_skipped += idx - pos
                pos = idx
            if pos + 1 >= n:
                break  # lone 0xA5 at the end: keep it, sync1 not here yet
            size = self._sizes.get(buf[pos + 1])
            if size is None:
                pos += 1
                self.bytes_skipped += 1
                continue
            end = pos + size
            if end > n:
                break  # incomplete frame, wait for more bytes
            if (sum(buf[pos + 2:end - 1]) & 0xFF) != buf[end - 1]:
                self.bad_checksum += 1
                self.bytes_skipped += 1
                pos += 1
                continue

            kind = buf[pos + 1]
            if kind == SYNC1_STREAM:
                seq = int.from_bytes(buf[pos + 2:pos + 6], "little")
                self._account_seq(seq)
                self.stream_frames += 1
                seqs.append(seq)
                payload += buf[pos + STREAM_DATA_OFFSET:end - 1]
            elif kind == SYNC1_STATUS:
                events.append(_unpack_status(bytes(buf[pos:end])))
            elif kind == SYNC1_ACK:
                events.append(AckFrame(buf[pos + 2], buf[pos + 3]))
            elif kind == SYNC1_IDENT:
                raw = bytes(buf[pos + 2:pos + 18])
                ident = raw.split(b"\0", 1)[0].decode("ascii", "replace")
                self.ident = ident
                layout = layout_for_ident(ident)
                if layout is not None:
                    self.version = ident_version(ident)
                    if layout != self.layout:
                        self._flush_stream(seqs, payload, self.layout, batches)
                        seqs, payload = [], bytearray()
                        self.set_layout(layout)
                events.append(IdentFrame(ident))
            pos = end

        del buf[:pos]
        self._flush_stream(seqs, payload, self.layout, batches)
        if not batches:
            return None, events
        if len(batches) == 1:
            return batches[0], events
        # layout changed mid-buffer (rare): keep only the newest layout's data
        return batches[-1], events
