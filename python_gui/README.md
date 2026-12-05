# HCA1001 3-Phase Drive Monitor (Python GUI)

Dark-mode desktop app that connects to the STM32G474RE over the **ST-LINK's
virtual COM port** (LPUART1, **8,000,000 baud**, 8N1, no flow control — see
`Core/Src/main.c`).

- **Stream:** Ia, Ib, Ic and, with protocol V4 firmware, the FOC signals
  id, iq and θ, all at the full **~30 kHz** sample rate (15 kHz PWM,
  sampled at peak and valley; exactly 2 × 170 MHz / (2 × ARR) =
  30 003.53 Hz with ARR = 5666). Everything is plotted live.
- **Samples:** each current sample is the firmware's hardware average of
  16 evenly spaced ADC conversions over the trailing half PWM period
  (480 kHz TROVS). The wire format is unchanged.
- **Status:** shows the drive's STATUS frame.
- **Commands:** start / stop / E-STOP / speed / ramp / recalibrate /
  clear fault, plus the FOC angle source and HCA on/off.

You only need the one USB cable into the Nucleo's ST-LINK connector, with
no external UART adapter.

## Wire protocol (V4)

Everything is little-endian and **packed** (no padding; use
`__attribute__((packed))` structs on the C side and never dereference a
`float*` into one, as Cortex-M4 VLDR/VSTR fault on unaligned addresses).
Every frame starts with `sync0 = 0xA5`; `sync1` selects the type. The
checksum is `sum(frame[2:-1]) & 0xFF`, which covers everything between the
two sync bytes and the checksum byte. The source of truth is `protocol.py`.

### Device → host

| sync1 | frame  | `struct` format             | bytes | rate |
|-------|--------|-----------------------------|-------|------|
| 0x5A  | STREAM | `<BBI48hB`                  | 103   | ~3750/s while streaming |
| 0x5B  | STATUS | `<BBIBBBBffffff4fBBBBfffB`  | 67    | 10 Hz, always |
| 0x5C  | ACK    | `<BBBBB`                    | 5     | one per received command |
| 0x5D  | IDENT  | `<BB16sB`                   | 19    | reply to PING |

- **STREAM**:
  - `uint32 seq` (+1 per frame), then `int16[48]` = 8 samples ×
    (Ia, Ib, Ic, id, iq, θ), sample-major
    (`s0.Ia, s0.Ib, s0.Ic, s0.id, s0.iq, s0.θ, s1.Ia, …`).
  - Ia, Ib, Ic, id and iq are in **mA**; the phase currents are already
    offset- and VREF-corrected by the firmware.
  - θ is the angle the modulator used, `int16 = θ/(2π)·65536` wrapped. The
    GUI shows it in **degrees, −180…+180** (one count = 360/65536 °).
- **STATUS**:

  | offset | type | field |
  |---|---|---|
  | 2 | uint32 | `timestamp_ms` |
  | 6 | uint8 | `motor_state` (0 STOPPED, 1 ALIGN, 2 RAMP, 3 RUN, 4 STOPPING, 5 FAULT) |
  | 7 | uint8 | `fault_flags` (see below) |
  | 8 | uint8 | `stream_on` |
  | 9 | uint8 | `control_type` (0 open loop V/f, 1 FOC; other values shown as `unknown (n)`) |
  | 10 | float ×6 | `speed_ref_rpm`, `speed_applied_rpm`, `ramp_rpm_per_s`, `v_amp`, `isr_time_us`, `isr_time_max_us` |
  | 34 | float ×4 | `offsets[4]` (ADC offset codes Ia, Ib, Ic, Vref) |
  | 50 | uint8 | `angle_source` (0 encoderless, 1 encoder) |
  | 51 | uint8 | `hca_state` (0 off, 1 requested/waiting, 2 ramping, 3 active) |
  | 52 | uint8 | `foc_phase` (0 n/a/open loop, 1 align, 2 I/f, 3 handover, 4 closed loop) |
  | 53 | uint8 | reserved |
  | 54 | float | `speed_est_rpm` |
  | 58 | float | `id_A` |
  | 62 | float | `iq_A` |
  | 66 | uint8 | checksum |

- **Fault flags:**

  | bit | value | meaning |
  |---|---|---|
  | 0 | 0x01 | overcurrent |
  | 1 | 0x02 | clock failure (CSS) |
  | 2 | 0x04 | ADC/ISR overrun |
  | 3 | 0x08 | link lost (no heartbeat) |
  | 4 | 0x10 | observer lost (sensorless angle invalid) |

- **ACK**: `uint8 cmd` (echo), `uint8 result` (0 OK, 1 REJECTED,
  2 BAD_FRAME/unknown).
- **IDENT**: `char[16]` null-padded `"HCA1001_3PH_V4"`.

### Older firmware (V1–V3): layout chosen by IDENT

V1–V3 use the same sync1 values but shorter frames:

- **STREAM** `<BBI24hB` (55 bytes): Ia, Ib, Ic only.
- **STATUS** `<BBIBBBBffffff4fB` (51 bytes): ends after `offsets[4]`.

The lengths differ, so the parser must know the version before it can
decode STREAM/STATUS:

- **Before identification** the parser decodes only ACK and IDENT.
- **Identification is automatic.** The serial worker sends a PING right
  after connecting, and again every second while no STATUS has decoded
  (lost PING, board reset/reflashed while the port stayed open). These
  internal PINGs are not shown in the Command Log.
- **On an accepted IDENT** the parser switches to that version's layout
  immediately.
  - **V4:** everything.
  - **V1–V3:** Ia/Ib/Ic and the old STATUS. The id/iq/θ rows are hidden
    and left out of CSV/PNG export, the FOC group is disabled, and the
    FOC status fields read `n/a (V3 firmware)`.
  - **V1/V2** additionally get a warning: they stream at 40 kHz but the
    GUI assumes 30 kHz.
- **Any other ident** shows
  `Unsupported firmware version … flash V4` and nothing but ACK/IDENT is
  decoded.

### Link supervision and clock failure (V2+)

- **Heartbeat.** While connected the GUI sends `HEARTBEAT` (0x04) every
  200 ms. The device ACKs it with OK.
- **Link watchdog (device side).** Any valid command refreshes a 1 s
  watchdog. It is armed only while the motor is active (ALIGN / RAMP /
  RUN / STOPPING). If it expires, the device turns the outputs off and
  enters FAULT with bit3 (`LINK LOST`). `CLEAR_FAULT` clears it.
- **Clock failure (CSS).** After a clock failure the board resets itself
  and boots into FAULT with bit1 set. The GUI shows
  `CLOCK FAILURE (CSS) - board was reset`. `CLEAR_FAULT` clears it.

### Parser robustness

The parser resyncs on `0xA5` followed by a *known* sync1, waits for that
type's full length, and verifies the checksum. If sync1 is unknown or the
checksum is bad, it slides forward one byte, so it recovers right after
garbage, dropped bytes or a truncated frame.

Gaps in STREAM `seq` are counted as dropped frames and shown under
**Device Status → Dropped frames**:
- The count is cumulative since connect (or since **Clear Capture**).
- The gap tracker re-arms each time STREAM_START is sent, so a stop/start
  never counts as drops, whether the firmware restarts `seq` on
  STREAM_START or keeps counting.
- A uint32 wrap is not a gap, and a backwards jump (firmware reboot)
  counts as a sequence reset, not as drops.

### Host → device

`<BBBfB`, 8 bytes: `0xA5, 0xC3, uint8 cmd, float param (0.0 if unused), checksum`.

| code | command | param |
|------|---------|-------|
| 0x01 | PING | – |
| 0x02 | STREAM_START | – |
| 0x03 | STREAM_STOP | – |
| 0x04 | HEARTBEAT (V2+; every 200 ms while connected) | – |
| 0x10 | MOTOR_START | – |
| 0x11 | MOTOR_STOP (ramped stop, then outputs off) | – |
| 0x12 | E_STOP (outputs off immediately) | – |
| 0x13 | SET_SPEED | rpm |
| 0x14 | SET_RAMP | rpm/s |
| 0x15 | RECAL (re-measure ADC offsets, only when stopped) | – |
| 0x16 | CLEAR_FAULT | – |
| 0x17 | SET_ANGLE_SOURCE (V4; accepted only when STOPPED or FAULT; current firmware REJECTs 1) | 0.0 encoderless, 1.0 encoder |
| 0x18 | SET_HCA (V4) | 0.0 off, 1.0 on |

The GUI always sends exactly 0.0 or 1.0 for the two V4 commands.

Test vectors (from `selftest.py`):

```
PING                    a5 c3 01 00 00 00 00 01
SET_SPEED 1000.0        a5 c3 13 00 00 7a 44 d1
SET_RAMP  20.0          a5 c3 14 00 00 a0 41 f5
E_STOP                  a5 c3 12 00 00 00 00 12
HEARTBEAT               a5 c3 04 00 00 00 00 04
SET_ANGLE_SOURCE 1.0    a5 c3 17 00 00 80 3f d6
SET_ANGLE_SOURCE 0.0    a5 c3 17 00 00 00 00 17
SET_HCA 1.0             a5 c3 18 00 00 80 3f d7
SET_HCA 0.0             a5 c3 18 00 00 00 00 18
ACK HEARTBEAT OK        a5 5c 04 00 04
ACK MOTOR_START REJECTED   a5 5c 10 01 11
```

`selftest.py` also builds a V4 STATUS byte-by-byte at the offsets above,
and a V4 STREAM frame value-by-value, and checks the parser against them
(independently of the pack functions).

#### How the GUI sends commands

- **One normal command in flight at a time.** Normal commands wait for
  the previous command's ACK, or a 0.5 s timeout, before the next one is
  written. This does **not** guarantee the firmware never sees
  back-to-back frames:
  - E_STOP / MOTOR_STOP can be written right behind an un-ACKed command.
  - Heartbeats and identification PINGs go straight to the port.
  - Disconnect writes E_STOP (if the motor is running) and STREAM_STOP
    together.

  The firmware RX side must parse a byte stream (e.g. ring buffer + sync
  search), not assume one 8-byte frame per receive.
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
3. The GUI identifies the firmware automatically. **Device Status →
   Device** shows e.g. `HCA1001_3PH_V4 (V4)`. **Test Connection** sends a
   logged PING and the status bar shows
   `Device identified: HCA1001_3PH_V4 (protocol V4)`. If nothing happens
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
   - **Control mode**: `Open loop (V/f)` / `FOC` from STATUS
     `control_type`, or `unknown (n)`
   - V4: **Angle source**, **HCA** state, **FOC phase**, **Speed est**,
     **id / iq**

   New fault bits are also written to the Command Log. For CSS,
   link-lost and observer-lost faults the status bar explains what
   happened.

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
6. **FOC** group:
   - It is enabled only for V4 firmware reporting `control_type` = FOC.
     It is greyed out for open-loop firmware, and the tooltip says why.
   - **Angle source**: *Enkodersiz (observer)* / *Enkoderli*. Picking one
     sends `SET_ANGLE_SOURCE`.
     - If the ACK is not OK, the selector reverts to the device's actual
       `angle_source` from STATUS.
     - A REJECTED encoder request while stopped shows
       **"Enkoderli mod henüz firmware'de yok"** in the group, the status
       bar and the log.
     - A rejection while the motor runs says that the angle source can
       only change when stopped.
   - **HCA: ON / OFF** sends `SET_HCA`. It also reverts to the STATUS
     `hca_state` on a non-OK ACK.
   - Both widgets follow STATUS, except while their own command is waiting
     for its ACK.
7. Click **Start Streaming**. The left column plots Ia, Ib, Ic and the
   right column plots id, iq (A) and θ (deg).
   - Each row shows a rolling window of the newest data: 0.1 s by
     default, adjustable per row from 5 ms to 2 s.
   - Long windows are min/max-decimated **for display only**, so peaks
     are kept.
   - The optional **Trigger** freezes the view on a rising or falling
     crossing of a level, in A, or in deg for θ.
8. Click **FFT** next to any signal to open a live spectrum window:
   - It uses full-rate data: fs ≈ 30 kHz, Nyquist ≈ 15 kHz, Hann window,
     and updates 4×/s.
   - The window length is selectable from 4096 to 120000 points. The
     default is **30000 points ≈ 1 s ≈ 1 Hz bins**.
   - The mean is not removed, and the **DC bin is plotted** (yellow dot).
   - The readout shows DC, the fundamental (frequency and amplitude), H5,
     H7, H11, H13 as % of the fundamental, and THD up to the 40th
     harmonic. The fundamental frequency is interpolated between bins
     (66.67 Hz, not 67), and harmonics are searched at h × f1. Harmonic
     amplitudes are summed over the window's main lobe, so they are not
     affected by bin scalloping.
   - The default view is 0–2 kHz. Zoom out to 15 kHz from the "View to"
     box or with the mouse.
9. Use the checkboxes on each row to choose which signals are included
   when exporting.
10. **Save Selected as CSV** writes every captured full-rate sample since
    you connected (or since the last **Clear Capture**) in a background
    thread with progress in the status bar. The columns are:

    ```
    seq, sample, t_s, Ia_A, Ib_A, Ic_A, Id_A, Iq_A, Theta_deg   (only the checked signals)
    ```

    - `seq` is the STREAM frame the sample came from.
    - `sample` is the running index of *received* samples.
    - `t_s = sample / 30003.53` (the stream rate).
    - Currents have 3 decimals (1 mA LSB); θ has 4 decimals.

    Dropped frames therefore do **not** show as time gaps in `t_s`; use
    jumps in `seq` to find them.
11. **Save Selected as PNG** exports one PNG per checked signal's plot into
    a folder you choose.

## Notes

- **Session buffer cap: 10 minutes at ~30 kHz ≈ 18,000,000 samples.**
  - **Memory:** 6 int16 columns ≈ 216 MB, plus ~9 MB of per-frame `seq`.
    It is reserved up front, but memory is only committed as data
    arrives.
  - **When full:** capture for export stops, while the live plots and FFT
    keep running. Save, then click **Clear Capture** to start a new
    capture.
  - **Export:** a full 10-minute capture with all six columns takes about
    a minute to write to CSV and produces a file of about 1.5 GB.
- The live plots and FFT use a separate ~5 s ring buffer at full rate.
- Wire protocol lives in `protocol.py` and must match the firmware
  byte-for-byte.
- HCA can be switched on/off, but this GUI intentionally does **not**
  include any HCA gain-tuning controls.

## Testing without hardware (Linux)

`sim_device.py` emulates the V4 firmware on a pseudo-terminal:

- **Protocol:** it ACKs every command (including HEARTBEAT), answers PING
  with IDENT `HCA1001_3PH_V4`, and sends STATUS at 10 Hz.
- **Link watchdog:** 1 s, armed while the motor is active, refreshed by
  any valid command. On trip it goes to FAULT with bit3.
- **Stream:** while streaming, it sends 103-byte STREAM frames at the real
  ~3750 frames/s.
- **Motor states, open loop (`--control-type 0`, default):** ALIGN 2 s →
  RAMP → RUN, STOPPING, E_STOP, and FAULT via `--fault-after`.
- **Motor states, FOC (`--control-type 1`):**
  - Phases: ALIGN/align 0.5 s → RAMP/I-f up to 300 rpm →
    RAMP/handover 0.2 s → RAMP/closed loop → RUN/closed loop.
  - HCA: requested → waiting → ramping (0.5 s) → active. Active HCA cuts
    the simulated 5th harmonic to 10 %.
  - Angle source: encoder is REJECTED, encoderless is OK only when
    STOPPED/FAULT.
  - Open-loop mode REJECTs both FOC commands, but still streams
    id/iq/θ.
- **Signals:**
  - θ is the modulator angle at speed·4/60 Hz (1000 rpm → 66.7 Hz).
  - The current vector (FOC: pure iq = 10 A; V/f: 10 A at 60°) is placed
    in that frame by inverse Park.
  - It adds a 6 % 5th harmonic, +0.15 A DC on Ib only, and ~20 mA noise.
  - The streamed id/iq are the Park transform of those measured currents
    with the streamed θ (amplitude-invariant: `iα = ia`,
    `iβ = (ia + 2 ib)/√3`, `id = iα cos θ + iβ sin θ`,
    `iq = −iα sin θ + iβ cos θ`).

```
python sim_device.py                       # prints e.g. /dev/pts/5
python main.py --port /dev/pts/5           # or type the path into the port box
python sim_device.py --control-type 1      # FOC firmware (default 0 = open loop V/f)
python sim_device.py --free-run            # always stream 10 A @ 66.7 Hz, regardless of motor state
python sim_device.py --fault-after 5       # OVERCURRENT fault 5 s after reaching RUN
python sim_device.py --css-boot            # boot in FAULT with the CSS bit set (clock-failure reset)
python sim_device.py --control-type 1 --observer-lost-after 3   # OBSERVER LOST 3 s into closed loop
python sim_device.py --control-type 1 --encoder-supported       # accept SET_ANGLE_SOURCE 1
python sim_device.py --ident V3            # legacy V3 firmware (55/51-byte frames, no FOC)
python sim_device.py --ident-string HCA1001_3PH_V9   # unsupported ident
```

Headless self-test (~35 s, offscreen Qt) covers:

- **Protocol:**
  - V4 and legacy frame sizes, golden bytes (incl. SET_ANGLE_SOURCE /
    SET_HCA), the V4 STATUS checked at byte offsets, and the V4 STREAM
    sample order
  - id/iq/θ scaling
  - round-trips, resync, checksum rejection, seq-gap counting
- **Version handling:**
  - no decode before IDENT
  - V4 / V1–V3 layout switching
  - an unsupported ident keeps decoding nothing (end to end too)
  - V3 end to end
- **Storage and maths:** CSV (incl. Id/Iq/Theta columns) and FFT.
- **Simulator:** HEARTBEAT, link watchdog, CSS-boot and observer-lost
  flags, FOC command ACKs (encoder REJECTED, open-loop REJECTs both).
- **End to end, SerialWorker ↔ sim over a pty:**
  - stream decode: channel order, 120° phase lag, θ advancing at
    66.67 Hz, streamed id/iq = Park(Ia, Ib, θ) within rounding
  - the FOC phase sequence and HCA waiting → ramping → active
  - angle source REJECTED while running
  - the heartbeat keeping a run alive
- **GUI (offscreen MainWindow ↔ sim):**
  - selecting *Enkoderli* is REJECTED; the selector reverts and the
    message is shown
  - the HCA toggle
  - the FOC group is greyed for open-loop firmware
  - V3 hides the FOC rows
  - an unsupported ident shows "flash V4"

```
python -B selftest.py -v
```

(`-B` keeps Python from writing `__pycache__/`.)
