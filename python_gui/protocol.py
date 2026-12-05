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

Device -> host:
    STREAM  sync1=0x5A  "<BBI24hB"          55 bytes, 5000 frames/s
    STATUS  sync1=0x5B  "<BBIBBBBffffff4fB" 51 bytes, 10 Hz, always sent
    ACK     sync1=0x5C  "<BBBBB"             5 bytes, one per command
    IDENT   sync1=0x5D  "<BB16sB"           19 bytes, reply to PING

Host -> device:
    CMD     sync1=0xC3  "<BBBfB"             8 bytes

Link supervision (protocol V2, IDENT "HCA1001_3PH_V2"):
    The host sends CMD_HEARTBEAT (0x04, param 0.0) every 200 ms while
    connected; the device ACKs it (OK) like any other command. Any valid
    command refreshes the device's 1 s link watchdog. The watchdog is armed
    only while the motor is active (ALIGN/RAMP/RUN/STOPPING); on expiry the
    device turns the outputs off and enters FAULT with FAULT_LINK_LOST
    (bit3). CLEAR_FAULT clears it.

Clock failure (CSS): the board resets itself and boots into FAULT with
FAULT_CLOCK (bit1) set; CLEAR_FAULT clears it. No wire change.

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

# '<' little-endian (Cortex-M4 and x86/x64 both are), packed.
STREAM_FORMAT = "<BBI24hB"
STATUS_FORMAT = "<BBIBBBBffffff4fB"
ACK_FORMAT = "<BBBBB"
IDENT_FORMAT = "<BB16sB"
CMD_FORMAT = "<BBBfB"

STREAM_SIZE = struct.calcsize(STREAM_FORMAT)   # 55
STATUS_SIZE = struct.calcsize(STATUS_FORMAT)   # 51
ACK_SIZE = struct.calcsize(ACK_FORMAT)         # 5
IDENT_SIZE = struct.calcsize(IDENT_FORMAT)     # 19
CMD_SIZE = struct.calcsize(CMD_FORMAT)         # 8

# sync1 -> total frame length, for every frame type the device may send.
DEVICE_FRAME_SIZES = {
    SYNC1_STREAM: STREAM_SIZE,
    SYNC1_STATUS: STATUS_SIZE,
    SYNC1_ACK: ACK_SIZE,
    SYNC1_IDENT: IDENT_SIZE,
}
MAX_DEVICE_FRAME_SIZE = max(DEVICE_FRAME_SIZES.values())

# --- stream data ---
SAMPLE_RATE_HZ = 40_000.0           # ADC / control ISR rate
SAMPLES_PER_FRAME = 8
STREAM_FRAME_RATE_HZ = SAMPLE_RATE_HZ / SAMPLES_PER_FRAME   # 5000 frames/s
NUM_PHASES = 3
CURRENT_LSB_A = 1e-3                # int16 unit on the wire is mA
STREAM_DATA_OFFSET = 6              # byte offset of the int16[24] block
STREAM_DATA_BYTES = SAMPLES_PER_FRAME * NUM_PHASES * 2   # 48

SIGNAL_NAMES = ("ia", "ib", "ic")   # column order in every sample array
SIGNAL_LABELS = {
    "ia": "Ia (A)",
    "ib": "Ib (A)",
    "ic": "Ic (A)",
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
FAULT_KNOWN_MASK = FAULT_OVERCURRENT | FAULT_CLOCK | FAULT_OVERRUN | FAULT_LINK_LOST
FAULT_BIT_NAMES = (
    (FAULT_OVERCURRENT, "OVERCURRENT"),
    (FAULT_CLOCK, "CLOCK FAILURE (CSS) - board was reset"),
    (FAULT_OVERRUN, "ADC/ISR OVERRUN"),
    (FAULT_LINK_LOST, "LINK LOST (no heartbeat)"),
)

IDENT_STRING = "HCA1001_3PH_V2"          # what current firmware (and sim_device.py) sends
ACCEPTED_IDENTS = {                       # ident -> protocol version shown in the UI
    "HCA1001_3PH_V1": "V1",               # no HEARTBEAT / link watchdog
    "HCA1001_3PH_V2": "V2",
}

HEARTBEAT_PERIOD_S = 0.2
LINK_WATCHDOG_S = 1.0                     # device side; documented here for reference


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


def ident_version(ident: str) -> Optional[str]:
    """"V1" / "V2" for a supported device, None for anything else."""
    return ACCEPTED_IDENTS.get(ident)


def checksum8(payload) -> int:
    return sum(payload) & 0xFF


# --------------------------------------------------------------- frames
class StatusFrame(NamedTuple):
    timestamp_ms: int
    motor_state: int
    fault_flags: int
    stream_on: int
    reserved: int
    speed_ref_rpm: float
    speed_applied_rpm: float
    ramp_rpm_per_s: float
    v_amp: float
    isr_time_us: float
    isr_time_max_us: float
    offsets: tuple     # (Ia, Ib, Ic, Vref) ADC offset codes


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


def pack_stream(seq: int, samples) -> bytes:
    """samples: 24 int16 values in mA, sample-major (s0.Ia, s0.Ib, s0.Ic, s1.Ia, ...),
    or anything numpy can reshape to (8, 3)."""
    arr = np.asarray(samples, dtype="<i2").reshape(SAMPLES_PER_FRAME * NUM_PHASES)
    body = struct.pack("<BBI", SYNC0, SYNC1_STREAM, seq & 0xFFFFFFFF) + arr.tobytes()
    return _finish(body)


def pack_status(s: StatusFrame) -> bytes:
    body = struct.pack(
        STATUS_FORMAT[:-1],
        SYNC0, SYNC1_STATUS, s.timestamp_ms & 0xFFFFFFFF,
        s.motor_state, s.fault_flags, s.stream_on, s.reserved,
        s.speed_ref_rpm, s.speed_applied_rpm, s.ramp_rpm_per_s, s.v_amp,
        s.isr_time_us, s.isr_time_max_us, *s.offsets,
    )
    return _finish(body)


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
    v = struct.unpack(STATUS_FORMAT, frame)
    return StatusFrame(
        timestamp_ms=v[2], motor_state=v[3], fault_flags=v[4], stream_on=v[5],
        reserved=v[6], speed_ref_rpm=v[7], speed_applied_rpm=v[8],
        ramp_rpm_per_s=v[9], v_amp=v[10], isr_time_us=v[11],
        isr_time_max_us=v[12], offsets=tuple(v[13:17]),
    )


# --------------------------------------------------------------- parser
class StreamBatch(NamedTuple):
    """All STREAM frames parsed from one feed() call.

    seq:     uint32 array, one entry per frame
    samples: int16 array of shape (n_frames * 8, 3), raw mA, columns Ia/Ib/Ic
    """
    seq: np.ndarray
    samples: np.ndarray


class FrameParser:
    """Incremental byte-stream parser for device -> host frames.

    feed() bytes in whatever chunks the port delivers; it returns
    (stream_batch_or_None, [other frames in arrival order]).

    Resync: scan for 0xA5, look sync1 up in DEVICE_FRAME_SIZES, wait for the
    full length, verify the checksum. Unknown sync1 or a bad checksum slides
    forward one byte only, so a real frame starting inside the rejected
    region is still found.

    Sequence-gap accounting: dropped_frames += (seq - expected) for every
    forward jump. A jump of >= 2**31 is treated as a sequence reset (e.g.
    firmware reboot), not as a drop. Call reset_seq() whenever the stream is
    (re)started so a restart never counts as a gap.
    """

    def __init__(self):
        self._buf = bytearray()
        self.expected_seq: Optional[int] = None
        self.dropped_frames = 0
        self.seq_resets = 0
        self.stream_frames = 0
        self.bad_checksum = 0
        self.bytes_skipped = 0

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

    def feed(self, data: bytes):
        buf = self._buf
        buf.extend(data)
        events = []
        seqs = []
        payload = bytearray()
        pos = 0
        n = len(buf)
        sizes = DEVICE_FRAME_SIZES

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
            size = sizes.get(buf[pos + 1])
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
                events.append(IdentFrame(raw.split(b"\0", 1)[0].decode("ascii", "replace")))
            pos = end

        del buf[:pos]
        batch = None
        if seqs:
            batch = StreamBatch(
                np.array(seqs, dtype=np.uint32),
                np.frombuffer(bytes(payload), dtype="<i2").reshape(-1, NUM_PHASES),
            )
        return batch, events
