# HCA1001 3-Phase Drive Monitor (Python GUI)

Dark-mode desktop app that connects to the STM32G474RE over the **ST-LINK's
virtual COM port** (LPUART1, **8,000,000 baud**, 8N1, no flow control — see
`Core/Src/main.c`). It streams the three phase currents Ia, Ib, Ic at the
full **40 kHz** sample rate, plots them live, shows the drive's STATUS
frame, and sends motor commands (start / stop / E-STOP / speed / ramp /
recalibrate / clear fault). You only need the one USB cable into the
Nucleo's ST-LINK connector, with no external UART adapter.

## Wire protocol

Everything is little-endian and **packed** (no padding; use
`__attribute__((packed))` structs on the C side and never dereference a
`float*` into one, as Cortex-M4 VLDR/VSTR fault on unaligned addresses).
Every frame starts with `sync0 = 0xA5`; `sync1` selects the type. The
checksum is `sum(frame[2:-1]) & 0xFF`, which covers everything between the
two sync bytes and the checksum byte. The source of truth is `protocol.py`.

### Device → host

| sync1 | frame  | `struct` format        | bytes | rate |
|-------|--------|------------------------|-------|------|
| 0x5A  | STREAM | `<BBI24hB`             | 55    | 5000/s while streaming |
| 0x5B  | STATUS | `<BBIBBBBffffff4fB`    | 51    | 10 Hz, always |
| 0x5C  | ACK    | `<BBBBB`               | 5     | one per received command |
| 0x5D  | IDENT  | `<BB16sB`              | 19    | reply to PING |

- **STREAM**: `uint32 seq` (+1 per frame), then `int16[24]` = 8 samples ×
  (Ia, Ib, Ic), sample-major (`s0.Ia, s0.Ib, s0.Ic, s1.Ia, …`), in **mA**,
  already offset- and VREF-corrected by the firmware.
- **STATUS**: `uint32 timestamp_ms`, `uint8 motor_state` (0 STOPPED,
  1 ALIGN, 2 RAMP, 3 RUN, 4 STOPPING, 5 FAULT), `uint8 fault_flags` (bit0
  overcurrent, bit1 clock failure/CSS, bit2 ADC/ISR overrun, bit3 link
  lost / no heartbeat), `uint8
  stream_on`, `uint8 reserved`, then floats `speed_ref_rpm`,
  `speed_applied_rpm`, `ramp_rpm_per_s`, `v_amp`, `isr_time_us`,
  `isr_time_max_us`, `offsets[4]` (ADC offset codes Ia, Ib, Ic, Vref).
- **ACK**: `uint8 cmd` (echo), `uint8 result` (0 OK, 1 REJECTED,
  2 BAD_FRAME/unknown).
- **IDENT**: `char[16]` null-padded `"HCA1001_3PH_V2"`. The GUI also
  accepts `"HCA1001_3PH_V1"` (older firmware without heartbeat / link
  watchdog) and shows which version it found under **Device Status →
  Device**.

### Link supervision and clock failure (protocol V2)

- **Heartbeat.** While connected the GUI sends `HEARTBEAT` (0x04) every
  200 ms. The device ACKs it with OK.
- **Link watchdog (device side).** Any valid command refreshes a 1 s
  watchdog. It is armed only while the motor is active (ALIGN / RAMP /
  RUN / STOPPING). If it expires, the device turns the outputs off and
  enters FAULT with bit3 (`LINK LOST`). `CLEAR_FAULT` clears it.
- **Clock failure (CSS).** After a clock failure the board resets itself
  and boots into FAULT with bit1 set. The GUI shows
  `CLOCK FAILURE (CSS) - board was reset`. `CLEAR_FAULT` clears it.

The parser resyncs on `0xA5` followed by a *known* sync1, waits for that
type's full length, and verifies the checksum. If sync1 is unknown or the
checksum is bad, it slides forward one byte, so it recovers right after
garbage, dropped bytes or a truncated frame. Gaps in STREAM `seq` are
counted as dropped frames and shown under **Device Status → Dropped
frames**. The count is cumulative since connect (or since **Clear
Capture**). The gap tracker re-arms each time STREAM_START is sent, so a
stop/start never counts as drops, whether the firmware restarts `seq` on
STREAM_START or keeps counting. A uint32 wrap is not a gap, and a backwards jump
(firmware reboot) counts as a sequence reset, not as drops.

### Host → device

`<BBBfB`, 8 bytes: `0xA5, 0xC3, uint8 cmd, float param (0.0 if unused), checksum`.

| code | command | param |
|------|---------|-------|
| 0x01 | PING | – |
| 0x02 | STREAM_START | – |
| 0x03 | STREAM_STOP | – |
| 0x04 | HEARTBEAT (V2; every 200 ms while connected) | – |
| 0x10 | MOTOR_START | – |
| 0x11 | MOTOR_STOP (ramped stop, then outputs off) | – |
| 0x12 | E_STOP (outputs off immediately) | – |
| 0x13 | SET_SPEED | rpm |
| 0x14 | SET_RAMP | rpm/s |
| 0x15 | RECAL (re-measure ADC offsets, only when stopped) | – |
| 0x16 | CLEAR_FAULT | – |

Test vectors (from `selftest.py`):

```
PING              a5 c3 01 00 00 00 00 01
SET_SPEED 1000.0  a5 c3 13 00 00 7a 44 d1
SET_RAMP  20.0    a5 c3 14 00 00 a0 41 f5
E_STOP            a5 c3 12 00 00 00 00 12
HEARTBEAT         a5 c3 04 00 00 00 00 04
ACK HEARTBEAT OK  a5 5c 04 00 04
ACK MOTOR_START REJECTED   a5 5c 10 01 11
```

#### How the GUI sends commands

- **One normal command in flight at a time.** Normal commands wait for
  the previous command's ACK, or a 0.5 s timeout, before the next one is
  written. This does **not** guarantee the firmware never sees
  back-to-back frames: E_STOP / MOTOR_STOP can be written right behind an
  un-ACKed command, and disconnect writes MOTOR_STOP (if confirmed) and
  STREAM_STOP together. The firmware RX side must parse a byte stream
  (e.g. ring buffer + sync search), not assume one 8-byte frame per
  receive.
- **Start Motor** sends `SET_SPEED`, `SET_RAMP`, `MOTOR_START` in that
  order, using the values shown on screen. If `SET_SPEED` or `SET_RAMP` is
  not ACKed `OK`, `MOTOR_START` is **not sent** (logged as `CANCELLED`).
- **E-STOP and Stop Motor are priority commands.** They are written
  immediately, ahead of anything queued, and they cancel every queued but
  not yet sent command, so a pending `MOTOR_START` can't follow a stop.
- **PING** works whether the firmware replies with ACK + IDENT or IDENT
  only.
- **HEARTBEAT bypasses all of the above.** It is written straight to the
  port every 200 ms, so it never waits behind a Start Motor sequence or a
  slow ACK. Its ACKs are counted, not logged, and shown under **Device
  Status → Heartbeat**. A port error while sending it disconnects, like
  any other port error.
- **On disconnect or window close** the GUI sends `STREAM_STOP`. If the
  last STATUS showed the motor active (ALIGN / RAMP / RUN / STOPPING), it
  first sends `E_STOP` and afterwards shows a message saying the motor
  was stopped because the link is closing. A ramped `MOTOR_STOP` can't
  complete once heartbeats stop, because the device watchdog would cut
  the outputs within 1 s anyway.
- **On connect** the GUI sends one `PING` automatically, to show the
  firmware version.

## Install

```
pip install -r requirements.txt
```

## Run

```
python main.py                      # pick the port in the dropdown
python main.py --port /dev/ttyACM0  # pre-fill the port box
```

## Usage

1. Flash the firmware, plug the Nucleo into USB (ST-LINK cable).
2. Click **Refresh** if your port isn't listed, select it in the **COM
   Port** dropdown (you can also type a path), click **Connect**.
3. On connect the GUI pings automatically. **Test Connection** repeats
   it. The firmware replies with IDENT and the status bar shows
   `Device identified: HCA1001_3PH_V2 (protocol V2)`. If nothing happens
   within a second, you've likely got the wrong port or the firmware
   isn't flashed yet.
4. **Device Status** updates at 10 Hz:
   - motor state and decoded fault flags
   - speed ref / applied, ramp, V/f amplitude
   - ISR time / max, ADC offsets, stream on/off
   - dropped-frame count, device time
   - **Heartbeat**: `OK, last ACK 0.05 s ago`, or red `NO ACK for …` after
     1 s without a heartbeat ACK
   - **Device**: the IDENT string and protocol version

   New fault bits are also written to the Command Log. For CSS and
   link-lost faults the status bar explains what happened.

   **Link** turns red (`STALE`) if no STATUS has arrived for more than
   1 s, including right after connecting.
5. **Motor Control**:
   - **Speed ref** (default 1000 rpm) and **Ramp** (default 20 rpm/s).
     **Apply** sends SET_SPEED and SET_RAMP as two independent commands.
     The speed is not clamped by the GUI.
   - **Start Motor** sends SET_SPEED, SET_RAMP, MOTOR_START.
   - **Stop Motor** is a ramped stop at the current ramp rate.
   - **E-STOP** (red, or the **Esc** key) turns the outputs off
     immediately. It is enabled whenever you are connected.
   - **Recalibrate Offsets** (firmware accepts it only when stopped) and
     **Clear Fault**.

   Every command and its ACK result (`OK` / `REJECTED` / `BAD_FRAME`, or
   `TIMEOUT` / `CANCELLED`) appears in the **Command Log** and the status
   bar.
6. Click **Start Streaming**. Each row (Ia, Ib, Ic, in amps) plots a
   rolling window of the newest data: 0.1 s by default, adjustable per row
   from 5 ms to 2 s. Long windows are min/max-decimated **for display
   only**, so peaks are kept. The optional **Trigger** freezes the view on
   a rising or falling crossing of a level in amps.
7. Click **FFT** next to any signal to open a live spectrum window:
   - It uses full-rate data: fs = 40 kHz, Nyquist 20 kHz, Hann window,
     and updates 4×/s.
   - The window length is selectable from 4096 to 160000 points. The
     default is **40000 points = 1 s = 1 Hz bins**.
   - The mean is not removed, and the **DC bin is plotted** (yellow dot).
   - The readout shows DC, the fundamental (frequency and amplitude), H5,
     H7, H11, H13 as % of the fundamental, and THD up to the 40th
     harmonic. The fundamental frequency is interpolated between bins
     (66.67 Hz, not 67), and harmonics are searched at h × f1. Harmonic
     amplitudes are summed over the window's main lobe, so they are not
     affected by bin scalloping.
   - The default view is 0–2 kHz. Zoom out to 20 kHz from the "View to"
     box or with the mouse.
8. Use the checkboxes on each row to choose which signals are included
   when exporting.
9. **Save Selected as CSV** writes every captured full-rate sample since
   you connected (or since the last **Clear Capture**) in a background
   thread with progress in the status bar. The columns are:

   ```
   seq, sample, t_s, Ia_A, Ib_A, Ic_A   (only the checked signals)
   ```

   - `seq` is the STREAM frame the sample came from.
   - `sample` is the running index of *received* samples.
   - `t_s = sample / 40000`.

   Dropped frames therefore do **not** show as time gaps in `t_s`; use
   jumps in `seq` to find them.
10. **Save Selected as PNG** exports one PNG per checked signal's plot into
    a folder you choose.

## Notes

- **Session buffer cap: 10 minutes at 40 kHz = 24,000,000 samples**
  (int16 mA × 3 phases ≈ 144 MB, plus 12 MB of per-frame `seq`). It is
  reserved up front, but memory is only committed as data arrives. When
  it is full, capture for export stops, while the live plots and FFT keep
  running. Save, then click **Clear Capture** to start a new capture.
  Exporting a full 10-minute capture to CSV takes about 45 s and produces
  a file of about 1 GB.
- The live plots and FFT use a separate ~5 s ring buffer at full rate.
- Wire protocol lives in `protocol.py` and must match the firmware
  byte-for-byte.
- This GUI intentionally does **not** include any HCA gain-tuning controls.

## Testing without hardware (Linux)

`sim_device.py` emulates the firmware on a pseudo-terminal:

- It ACKs every command (including HEARTBEAT), answers PING with IDENT
  `HCA1001_3PH_V2`, and sends STATUS at 10 Hz.
- It runs the 1 s link watchdog: armed while the motor is active,
  refreshed by any valid command, and on trip it goes to FAULT with
  bit3.
- While streaming, it sends STREAM frames at the real 5000 frames/s.
- It runs the motor state machine: ALIGN 2 s → RAMP → RUN, STOPPING,
  E_STOP, and FAULT via `--fault-after`.
- The synthetic currents are 10 A peak at speed·4/60 Hz (1000 rpm →
  66.7 Hz), plus a 6 % 5th harmonic, +0.15 A DC on Ib only, and ~20 mA
  noise.

```
python sim_device.py                 # prints e.g. /dev/pts/5
python main.py --port /dev/pts/5     # or type the path into the port box
python sim_device.py --free-run      # always stream 10 A @ 66.7 Hz, regardless of motor state
python sim_device.py --fault-after 5 # OVERCURRENT fault 5 s after reaching RUN
python sim_device.py --css-boot      # boot in FAULT with the CSS bit set (clock-failure reset)
```

Headless self-test (~25 s) covers:

- protocol round-trips, golden bytes, resync, checksum rejection and
  seq-gap counting
- storage, CSV and FFT maths
- HEARTBEAT ACK, V1/V2 ident acceptance and the CSS-boot flag
- the link watchdog tripping when heartbeats stop, and not tripping while
  stopped
- end-to-end SerialWorker ↔ sim over a pty, including the GUI worker's
  heartbeat keeping a 3.5 s run alive

```
python -B selftest.py -v
```

(`-B` avoids rewriting the `__pycache__/` files that are checked into git.)
