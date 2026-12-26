# HCA1001 3-Phase Drive Monitor (Python GUI)

Dark-mode desktop app that connects to the STM32G474RE over the **ST-LINK's
virtual COM port** (LPUART1, **8,000,000 baud**, 8N1, no flow control — see
`Core/Src/main.c`).

- **Firmware:** needs protocol **V6** (`HCA1001_3PH_V6`). See *Firmware
  that does not match* below for what still works with other versions.
- **Stream:** any selection of Ia, Ib, Ic, id, iq, id_ref, iq_ref, θ and
  speed, at the full **~30 kHz** sample rate (15 kHz PWM, sampled at peak
  and valley; exactly 2 × 170 MHz / (2 × ARR) = 30 003.53 Hz with
  ARR = 5666), either all the time or as one gap-free window every period.
- **Samples:** each current sample is the firmware's hardware average of
  16 evenly spaced ADC conversions over the trailing half PWM period
  (480 kHz TROVS).
- **Status:** shows the drive's STATUS frame, the 50 Hz DIAG frame in the
  **Tanılama / HCA** tab, and the PWM timing of the control ISR in the
  **Telemetri** tab.
- **Commands:** start / stop / E-STOP / speed / ramp / recalibrate /
  clear fault, plus the FOC angle source and HCA on/off.

You only need the one USB cable into the Nucleo's ST-LINK connector, with
no external UART adapter.

## Wire protocol (V6)

Everything is little-endian and **packed** (no padding; use
`__attribute__((packed))` structs on the C side and never dereference a
`float*` into one, as Cortex-M4 VLDR/VSTR fault on unaligned addresses).
Every frame starts with `sync0 = 0xA5`; `sync1` selects the type. The
checksum is `sum(frame[2:-1]) & 0xFF`, which covers everything between the
two sync bytes and the checksum byte. The source of truth is `protocol.py`.

### Device → host

| sync1 | frame  | `struct` format             | bytes | rate |
|-------|--------|-----------------------------|-------|------|
| 0x5F  | STREAM | `<BBHBBHII` + int16[] + `B` | 17 + 2·signals·count (19…161) | ~3750/s in real time |
| 0x5B  | STATUS | `<BBIBBBBffffff4fBBBBfffB`  | 67    | 10 Hz, always |
| 0x5E  | DIAG   | `<BBIfffffBBBB6f6fB`        | 79    | 50 Hz, always |
| 0x60  | STREAM_CFG | `<BBBBBBHIIIIB`         | 25    | reply to STREAM_APPLY / STREAM_GET; when an interval run ends |
| 0x61  | TIMING | `<BBBBBBHIIIIIHHHHHHB`      | 41    | reply to TIMING_GET / TIMING_RESTART |
| 0x5C  | ACK    | `<BBBBB`                    | 5     | one per received command |
| 0x5D  | IDENT  | `<BB16sB`                   | 19    | reply to PING |

- **STREAM**:
  - Header, 16 bytes:

    | offset | type | field |
    |---|---|---|
    | 2 | uint16 | `mask`: signals carried. Bit 0 Ia, 1 Ib, 2 Ic, 3 id, 4 iq, 5 id_ref, 6 iq_ref, 7 θ, 8 speed |
    | 4 | uint8 | `count`: samples, 1…8 (< 8 only at the end of a window) |
    | 5 | uint8 | `mode`: 0 real time, 1 interval |
    | 6 | uint16 | `window`: +1 at every start, settings change and interval window |
    | 8 | uint32 | `seq`: +1 per frame, dropped frames included; stands still in the pauses |
    | 12 | uint32 | `tick`: control tick (30 003.53 Hz) of the first sample |

  - Then `count` samples, each with the selected signals only, in the bit
    order above, and the checksum.
  - A hole in `seq` always means lost data. Samples are consecutive only
    while `window` stays the same and `seq` has no hole. A signal that is
    not in `mask` is **missing, not zero**.
  - Ia, Ib, Ic, id, iq, id_ref and iq_ref are in **mA**; the phase
    currents are already offset- and VREF-corrected by the firmware. In
    open-loop firmware id_ref = iq_ref = 0.
  - θ is the angle the modulator used, `int16 = θ/(2π)·65536` wrapped. The
    GUI shows it in **degrees, −180…+180** (one count = 360/65536 °).
  - speed is in **0.25 rpm** units (`int16 = rpm·4`, range ±8191.75 rpm):
    the PLL estimate ω̂ from handover on (FOC), the commanded ramp speed
    in align / I-f, and `speed_applied` in open-loop firmware. The GUI
    row is **Hız (rpm)**.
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
  | 53 | uint8 | `prot_flags` (was reserved = 0). bit0 = 1: software overcurrent trip **disabled** (`SET_OC_TRIP 0`); other bits reserved |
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
- **STREAM_CFG**: `reason` (0 REPORT, 1 APPLIED, 2 REJECTED, 3 FINISHED),
  `version` (6), `stream_on`, `mode`, `uint16 mask`, `uint32 window`,
  `period`, `duration` (samples), `timestamp_ms`. These are the settings in
  force on the device.
- **TIMING**: `flags` (1 measurement compiled in, 2 bridge on, 4 streaming),
  `foc_phase`, `hca_state`, reserved, `uint16 arr`, `uint32 n`, `n_hca`,
  `n_late`, `pos_sum`, `cyc_sum`, `uint16 pos_min`, `pos_max`, `entry_max`,
  `cyc_min`, `cyc_max`, `isr_max`. Positions are 170 MHz timer ticks after
  the PWM update. `pos_*` cover only the ticks that were not late, so the
  mean position is `pos_sum / (n - n_late)`; `cyc_sum` covers all `n`.
- **DIAG** (V5+):

  | offset | type | field |
  |---|---|---|
  | 2 | uint32 | `timestamp_ms` |
  | 6 | float | `pll_err` (sin of the observer angle error; GUI also shows asin in degrees) |
  | 10 | float | `flux_ratio` (\|η\|/ψa_ref) |
  | 14 | float | `vd` [V], after the limit |
  | 18 | float | `vq` [V], after the limit |
  | 22 | float | `v_mag_unlim` [V], before the limit (GUI compares with V_LIM = 152.13 V) |
  | 26 | uint8 | `vlim_flags`: bit0 voltage limit, bit1 min-pulse / leg clamp; sticky, i.e. "since the last DIAG" |
  | 27 | uint8 | `n_harm` (6) |
  | 28 | uint8 | `hca_state` |
  | 29 | uint8 | reserved |
  | 30 | float ×6 | `E_mag[k]`, k = 5, 7, 11, 13, 17, 19: **peak** amplitude of harmonic k in i_α [A] (2·\|sliding-DFT phasor\|) |
  | 54 | float ×6 | `U_mag[k]`: **peak** injected amplitude in v_α [V] (2·\|U\|·hca_ctl, including the 0→1 output ramp) |
  | 78 | uint8 | checksum |

  E_mag and U_mag are 0 unless the HCA is active and primed.
  `pll_err` / `flux_ratio` are valid on every energised tick (align, I/f,
  closed loop) and 0 when the bridge is off.
- **IDENT**: `char[16]` null-padded `"HCA1001_3PH_V6"`.

### Firmware that does not match

The GUI and the firmware must have the same protocol version. **Before
identification** the parser decodes only ACK and IDENT. The serial worker
sends a PING right after connecting, and again every second while no STATUS
has decoded (lost PING, board reset/reflashed while the port stayed open).
These internal PINGs are not shown in the Command Log.

With any other ident the connection stays, a red line
**FIRMWARE VE GUI UYUŞMUYOR** names both versions, and streaming, recording,
the telemetry settings and the timing measurement are disabled.

| firmware | what works |
|---|---|
| V4, V5 | STATUS, all motor / FOC / OC commands, DIAG (V5 only) |
| V1–V3 | the old 51-byte STATUS, motor commands; no FOC group, no OC button |
| anything else | nothing is decoded but ACK and IDENT; Start Motor is disabled too |

**E-STOP, Stop Motor, the heartbeat and Test Connection work with every
version.** If STATUS cannot be read, the GUI assumes the motor may be
running and sends E_STOP when you disconnect. STREAM frames of V1–V5
(`sync1 = 0x5A`) are recognised by their length and skipped.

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
type's full length, and verifies the checksum. A STREAM header must have
only known signals, 1…8 samples and a known mode; mask and count give the
length. If anything is wrong, it slides forward one byte, so it recovers right after
garbage, dropped bytes or a truncated frame.

Gaps in STREAM `seq` are counted as dropped frames and shown under
**Device Status → Dropped frames**:
- The count is cumulative since connect (or since **Clear Capture**).
- The gap tracker re-arms at the ACK of STREAM_START: the firmware throws
  queued frames away on STREAM_STOP, which is no loss.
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
| 0x17 | SET_ANGLE_SOURCE (V4+; accepted only when STOPPED or FAULT; current firmware REJECTs 1) | 0.0 encoderless, 1.0 encoder |
| 0x18 | SET_HCA (V4+) | 0.0 off, 1.0 on |
| 0x19 | SET_OC_TRIP (accepted in every motor state, open loop and FOC) | 0.0 software OC trip disabled, 1.0 enabled |

The GUI always sends exactly 0.0 or 1.0 for the last three commands.

V6 commands; `param` is a **uint32** in the same four bytes, times are in
samples:

| code | command | param |
|------|---------|-------|
| 0x20 | STREAM_SIGNALS | signal mask |
| 0x21 | STREAM_WINDOW | samples per window |
| 0x22 | STREAM_PERIOD | samples from one window start to the next, ≤ 108 000 000 (~1 h) |
| 0x23 | STREAM_DURATION | samples until the run ends, 0 = until stopped |
| 0x24 | STREAM_APPLY | mode: 0 real time, 1 interval |
| 0x25 | STREAM_GET | – |
| 0x26 | TIMING_GET | – |
| 0x27 | TIMING_RESTART | – |

0x20–0x23 only store a value. STREAM_APPLY checks all of them together and
puts them into force at once, or changes nothing (REJECTED): at least one
known signal, and in interval mode 0 < window ≤ period, with the window
rounded up to whole frames of 8. It neither starts nor stops the stream. An
interval run has ceil(duration / period) full windows.

SET_OC_TRIP switches the firmware's **software** overcurrent trip (25 A on
\|ia\|, \|ib\|, \|ic\| → FAULT bit0) off or on. The firmware enables it
again at every boot and reports the live state in STATUS `prot_flags`
bit0. The inverter's own hardware current cut and fuse are not affected.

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
SET_OC_TRIP 1.0         a5 c3 19 00 00 80 3f d8
SET_OC_TRIP 0.0         a5 c3 19 00 00 00 00 19
STREAM_SIGNALS 0x1FF    a5 c3 20 ff 01 00 00 20
STREAM_PERIOD 108000000 a5 c3 22 00 f3 6f 06 8a
STREAM_APPLY 1          a5 c3 24 01 00 00 00 25
ACK HEARTBEAT OK        a5 5c 04 00 04
ACK MOTOR_START REJECTED   a5 5c 10 01 11
```

A DIAG frame hand-packed by the firmware side from the `main.h` struct
(`selftest.py` decodes it and re-packs it byte-for-byte):

```
DIAG (79 B): t 123456 ms, pll_err 0.0123, flux 1.0042, vd -12.5, vq 95.25, |v| 96.0717,
flags 3, n_harm 6, hca_state 3, E = [0.0182 0.0137 0.0070 0.0057 0.0036 0.0031] A,
U = [2.38 1.68 1.08 0.91 0.70 0.62] V
a5 5e 40 e2 01 00 f0 85 49 3c a0 89 80 3f 00 00 48 c1 00 80 be 42 b6 24 c0 42 03 06 03 00
2b 18 95 3c f7 75 60 3c 42 60 e5 3b 11 c7 ba 3b fa ed 6b 3b 5f 29 4b 3b ec 51 18 40 3d 0a
d7 3f 71 3d 8a 3f c3 f5 68 3f 33 33 33 3f 52 b8 1e 3f c3
```

`selftest.py` also builds STATUS, DIAG, STREAM, STREAM_CFG and TIMING frames
byte-by-byte and checks the parser against them (independently of the pack
functions), and round-trips all 511 signal selections with 1…8 samples.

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
- **Telemetry settings** go through the same queue as SIGNALS, WINDOW,
  PERIOD, DURATION, APPLY. They count as applied only when the device's
  STREAM_CFG frame shows them; if that frame is lost, STREAM_GET asks again.
  E-STOP / Stop Motor and the heartbeat do not wait for any of this. A stop
  cancels the steps not sent yet, and the device then keeps its old settings.
- **PING** works whether the firmware replies with ACK + IDENT or IDENT
  only.
- **HEARTBEAT bypasses all of the above.** It is written straight to the
  port every 200 ms, so it never waits behind a Start Motor sequence or a
  slow ACK. Its ACKs are counted, not logged, and shown under **Device
  Status → Heartbeat**. A port error while sending it disconnects, like
  any other port error.
- **On disconnect or window close** the GUI sends `STREAM_STOP` and, if a
  recording had changed the telemetry settings, the old settings. If the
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
   Device** shows e.g. `HCA1001_3PH_V6 (V6)`. **Test Connection** sends a
   logged PING and the status bar shows
   `Device identified: HCA1001_3PH_V6 (protocol V6)`. If nothing happens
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
   - V4+: **Angle source**, **HCA** state, **FOC phase**, **Speed est**,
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
   - **OC koruma: AÇIK / KAPALI** switches the firmware's software
     overcurrent trip (25 A on \|ia\|, \|ib\|, \|ic\|) with
     `SET_OC_TRIP`. It is meant for debugging the current sensors; the
     inverter's hardware current cut and fuse stay active either way.
     - Turning it **off** asks for confirmation first; turning it on does
       not.
     - It works in open loop and FOC and in every motor state. It is
       enabled only while connected to firmware with the V4+ STATUS
       layout (greyed for V1–V3, which have no `prot_flags` byte).
     - The button shows the device's state from STATUS `prot_flags` bit0,
       not what was last sent (the firmware re-enables the trip at every
       boot). A non-OK ACK or a timeout puts it back to the STATUS state.
     - While the trip is off, a red **AŞIRI AKIM KORUMASI KAPALI** banner
       is shown under the motor controls, and the change is logged.

   Every command and its ACK result (`OK` / `REJECTED` / `BAD_FRAME`, or
   `TIMEOUT` / `CANCELLED`) appears in the **Command Log** and the status
   bar.
6. **FOC** group:
   - It is enabled only for V4+ firmware reporting `control_type` = FOC.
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
7. **Telemetri** tab, *Telemetri ayarları*:
   - Tick the signals, or take a preset. At the start the boxes show what
     the device reports (after a reset: Ia, Ib, Ic, id, iq, speed).
   - **Mod**: *Gerçek zamanlı* sends every sample. *Aralıklı* sends one
     gap-free **Pencere** (ms) every **Aralık** (s), until **Toplam süre**
     (s) is over or, with 0, until stopped. Times are rounded to whole
     samples.
   - The link load at 8 Mbaud and the CSV size per minute are shown for the
     setting on screen: 54 % for the default signals, 76 % for all nine.
   - **Uygula** sends it. *Cihazdaki ayar* is what the device has confirmed.
     **Start Streaming** sends pending changes first. **Cihazdan oku** drops
     them.
   - *PWM zamanlaması* shows when the control ISR writes the PWM compare
     values, polled once a second while the tab is open. They must be
     written before the next PWM update (budget 5666 ticks = 33.3 µs).

     | verdict | meaning |
     |---|---|
     | GEÇ | at least one value was written after the next update |
     | YETERSİZ ÖRNEK | fewer than 30 000 energised ticks (~1 s) measured |
     | HCA ÖLÇÜLMEDİ | HCA was off, so the longest case is not covered |
     | UYARI | smallest margin below 10 % of the budget |
     | UYGUN | none of these |

     The measurement stops after 65 536 ticks. **Yeniden ölç** restarts it;
     so do stream start / stop, a settings change, HCA on / off and motor
     start.
8. Click **Start Streaming**. The **Sinyaller** tab shows a row for each
   signal the device sends, in up to three columns.
   - id_ref and iq_ref, if selected, are also drawn as a dashed yellow
     trace over the id and iq plots.
   - The time axis is the device's control tick. Lost frames and the pauses
     of the interval mode are gaps: no line is drawn across them, and
     Mean / RMS / Pk-Pk use the longest gap-free piece in the window.
   - Each row shows a rolling window of the newest data: 0.1 s by
     default, adjustable per row from 5 ms to 2 s.
   - Long windows are min/max-decimated **for display only**, so peaks
     are kept.
   - The optional **Trigger** freezes the view on a rising or falling
     crossing of a level, in A, in deg for θ, or in rpm for the speed.
9. Click **FFT** next to any signal to open a live spectrum window:
   - It uses full-rate data: fs ≈ 30 kHz, Nyquist ≈ 15 kHz, Hann window,
     and updates 4×/s.
   - It uses one gap-free piece, never samples from both sides of a lost
     frame or a pause. If the window on the device is shorter than the FFT
     length, the FFT is shorter too, and the readout says so.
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
10. **Tanılama / HCA** tab (DIAG, 50 Hz):
   - `pll_err` (sin) and its asin in degrees, `flux_ratio`, vd / vq, and
     \|v\| before the limit compared with V_LIM = 152.13 V (turns red
     above it).
   - **VOLTAGE LIMIT** and **CLAMP** indicators, lit red when the
     corresponding `vlim_flags` bit is set in the latest DIAG.
   - A table of the six harmonics k = 5, 7, 11, 13, 17, 19: E_k (peak
     i_α, mA) and U_k (peak injected v_α, V), live.
   - A rolling 10 s plot of E_k on a **log** y-axis (mA), one trace per
     harmonic, so HCA convergence is visible. E_k = 0 (HCA not active) is
     drawn at 0.001 mA.
   - **Save DIAG as CSV** writes every DIAG frame received since connect /
     Clear Capture (up to 1 h): `timestamp_ms, pll_err, pll_err_deg,
     flux_ratio, vd_V, vq_V, v_mag_unlim_V, vlim_active, clamp_active,
     hca_state, E5_A … E19_A, U5_V … U19_V`.
11. Use the checkboxes on each row to choose which signals are included
    when exporting.
12. **Save Selected as CSV** writes every captured full-rate sample since
    you connected (or since the last **Clear Capture**) in a background
    thread with progress in the status bar. The columns are:

    ```
    seq, window, piece, tick, t_s, then of Ia_A, Ib_A, Ic_A, Id_A, Iq_A, Id_ref_A, Iq_ref_A,
    Theta_deg, Speed_rpm the checked signals that were captured
    ```

    - `seq`, `window` and `tick` are the device's own numbers.
    - `piece` counts 1, 2, 3, …: samples are gap-free only within a piece.
    - `t_s = (tick − first tick) / 30003.53`, so lost frames and pauses are
      jumps in `t_s`. No rows are made up for them.
    - A signal that was selected only part of the time is an empty field in
      the other rows.
    - Currents have 3 decimals (1 mA LSB); θ has 4 decimals; speed has 2
      (0.25 rpm LSB).
13. **Kayıt** (export bar) records a given time straight to CSV in the same
    format. If the choice needs signals the device is not sending, they are
    added for the recording only. Afterwards your own telemetry settings
    and stream on / off state are put back, also after *Kaydı bitir*, an
    E-STOP, the end of an interval run or a lost connection (then at the
    next connect at the latest, as long as the GUI stays open). What was
    received until then is saved.
14. **Save Selected as PNG** exports one PNG per checked signal's plot into
    a folder you choose.

## Notes

- **Session buffer cap: 10 minutes at ~30 kHz ≈ 18,000,000 samples.**
  - **Memory:** 9 int16 columns ≈ 324 MB, plus ~75 MB of per-frame data in
    real time. It is reserved up front, but memory is only committed as data
    arrives.
  - **When full:** capture for export stops, while the live plots and FFT
    keep running. Save, then click **Clear Capture** to start a new
    capture.
  - **Export:** a full 10-minute capture with all nine columns produces
    a CSV file of about 1.8 GB and takes minutes to write.
- The live plots and FFT use a separate ~5 s ring buffer at full rate.
- Wire protocol lives in `protocol.py` and must match the firmware
  byte-for-byte.
- HCA can be switched on/off, but this GUI intentionally does **not**
  include any HCA gain-tuning controls.

## Testing without hardware (Linux)

`sim_device.py` emulates the V6 firmware on a pseudo-terminal:

- **Protocol:** it ACKs every command (including HEARTBEAT), answers PING
  with IDENT `HCA1001_3PH_V6`, and sends STATUS at 10 Hz and DIAG at
  50 Hz.
- **Link watchdog:** 1 s, armed while the motor is active, refreshed by
  any valid command. On trip it goes to FAULT with bit3.
- **Stream:** V6 frames at the real rate, with signal selection, interval
  mode, the checks of STREAM_APPLY and STREAM_CFG FINISHED. TIMING frames
  count energised ticks, but the positions in them are made up.
- `--ident V1` … `V5` emulate firmware that does not match: old STATUS /
  DIAG, old STREAM frames filled with zeros, V6 commands ACKed BAD_FRAME.
- **Motor states, open loop (`--control-type 0`, default):** ALIGN 2 s →
  RAMP → RUN, STOPPING, E_STOP, and FAULT via `--fault-after`.
- **Motor states, FOC (`--control-type 1`):**
  - Phases: ALIGN/align 0.5 s → RAMP/I-f up to 300 rpm →
    RAMP/handover 0.2 s → RAMP/closed loop → RUN/closed loop.
  - HCA: requested → waiting → ramping (0.5 s) → active. DIAG E_k / U_k
    are 0 until the HCA ramps in; from then on E_k decays as
    exp(−t/40 ms) to a ~0.1 mA noise floor and U_k converges to
    (4/π)·9.3/k V with the same time constant. The streamed 5th harmonic
    follows E_5.
  - Speed channel: commanded ramp speed in align / I-f, PLL estimate from
    handover on. id_ref = align current in align, iq_ref = 10 A after.
  - DIAG: pll_err / flux_ratio on every energised tick, vd / vq from the
    V/f amplitude, \|v\| > V_LIM sets the limit bit (> 97 % the clamp bit);
    `--force-vlim-flags 3` forces both indicator bits.
  - Angle source: encoder is REJECTED, encoderless is OK only when
    STOPPED/FAULT.
  - Open-loop mode REJECTs both FOC commands, but still streams
    id/iq/θ.
- **Software OC trip:** `SET_OC_TRIP 0/1` is ACKed OK in any state and
  control type (V4+; V1–V3 answer BAD_FRAME). It is reported in STATUS
  `prot_flags` bit0. While it is off, `--fault-after` injects no
  OVERCURRENT fault; turning it back on while RUN trips at once.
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
python sim_device.py --ident V5            # firmware that does not match
python sim_device.py --lose-every 50 --corrupt-every 70   # lost and damaged STREAM frames
python sim_device.py --lose-cfg 1          # first STREAM_CFG answer lost
python sim_device.py --cfg-ack-delay 0.15  # slow answers to the settings commands
python sim_device.py --control-type 1 --timing-late 3     # verdict GEÇ (also --timing-pos-max, --timing-not-built)
python sim_device.py --control-type 1 --force-vlim-flags 3      # light both DIAG indicators
python sim_device.py --ident-string HCA1001_3PH_V9   # unsupported ident
```

Headless self-test (~85 s, offscreen Qt) covers:

- **Protocol:** golden bytes of every frame type, all 511 signal selections
  with 1…8 samples, wrong mask / count / mode, resync after garbage,
  checksum rejection, seq gaps and wrap, uint32 commands, the STREAM_APPLY
  rules, what is decoded for each firmware version.
- **Storage and maths:** pieces (lost frame, new window, tick wrap, device
  reset), live ring, gap-free FFT input, session cap, CSV with gaps and
  missing signals, FFT.
- **Simulator:** heartbeat, link watchdog, fault injection, FOC and OC trip
  commands, settings checks.
- **End to end, SerialWorker ↔ sim over a pty:** signal scaling and phase
  order, FOC phases and HCA, DIAG, change of signals while streaming,
  interval run up to FINISHED, injected losses, a lost STREAM_CFG, E_STOP
  and heartbeat during a slow settings change, V5 and unknown firmware.
- **GUI (offscreen MainWindow ↔ sim):** FOC and OC trip widgets, DIAG panel,
  telemetry panel, recording with added signals and the restoring of the
  settings (normal end, stopped, interval end, E-STOP, disconnect), timing
  verdicts, mismatch messages.

```
python -B selftest.py -v
```

(`-B` keeps Python from writing `__pycache__/`.)
