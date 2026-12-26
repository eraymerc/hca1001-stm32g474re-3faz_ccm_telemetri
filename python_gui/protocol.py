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

Device -> host, protocol V6 (IDENT "HCA1001_3PH_V6"):
    STREAM  sync1=0x5F  "<BBHBBHII" + int16[] + B    17 + 2 * signals * count
            bytes (19..161), ~3750 frames/s in real time (30 kHz / 8)
            uint16 mask (SIG_*: which signals the frame carries), uint8
            count (samples, 1..8; < 8 only at the end of a window), uint8
            mode (STREAM_MODE_*), uint16 window (+1 at every start, settings
            change and interval window), uint32 seq (+1 per frame, dropped
            ones included), uint32 tick (control tick of the first sample),
            then count samples of the selected signals, sample-major, in
            SIGNAL_NAMES order. Ia..iq_ref in mA; theta = angle used by the
            modulator, int16 = theta / (2 pi) * 65536 wrapped (-32768..32767
            = -180..180 deg); speed in 0.25 rpm (rpm * 4): PLL estimate in
            FOC closed loop, commanded ramp speed in align / I-f,
            speed_applied in open-loop firmware (id_ref = iq_ref = 0 there).
            A hole in seq always means lost data; samples are consecutive
            only while window stays the same and seq has no hole.
    STREAM_CFG sync1=0x60 "<BBBBBBHIIIIB"            25 bytes
            uint8 reason (STREAM_REASON_*), version (6), stream_on, mode,
            uint16 mask, uint32 window, period, duration [samples],
            timestamp_ms. The settings in force: answer to STREAM_APPLY /
            STREAM_GET, unsolicited when an interval run has ended.
    TIMING  sync1=0x61  "<BBBBBBHIIIIIHHHHHHB"       41 bytes
            when the PWM compare values are written, answer to TIMING_GET /
            TIMING_RESTART; see TimingFrame.
    STATUS  sync1=0x5B  "<BBIBBBBffffff4fBBBBfffB"  67 bytes, 10 Hz, always sent (V4+)
            uint32 timestamp_ms, uint8 motor_state, fault_flags, stream_on,
            control_type (0 = open loop V/f, 1 = FOC), float speed_ref_rpm,
            speed_applied_rpm, ramp_rpm_per_s, v_amp, isr_time_us,
            isr_time_max_us, offsets[4], then (V4+) uint8 angle_source,
            hca_state, foc_phase, prot_flags, float speed_est_rpm, id_A, iq_A.
            prot_flags (offset 53, was "reserved" = 0): bit0 = 1 -> the
            software overcurrent trip is DISABLED (SET_OC_TRIP 0); the
            firmware boots with it enabled.
    DIAG    sync1=0x5E  "<BBIfffffBBBB6f6fB"         79 bytes, 50 Hz, always sent (V5+)
            uint32 timestamp_ms, float pll_err, flux_ratio, vd, vq,
            v_mag_unlim, uint8 vlim_flags, n_harm, hca_state, reserved,
            float E_mag[6], U_mag[6] (k = 5, 7, 11, 13, 17, 19).
    ACK     sync1=0x5C  "<BBBBB"                      5 bytes, one per command
    IDENT   sync1=0x5D  "<BB16sB"                    19 bytes, reply to PING

    Older firmware (V1-V5) streams fixed-size frames (sync1 = 0x5A) without
    signal selection. This version of the GUI does not use them: their STATUS
    (51 bytes up to V3, 67 from V4), DIAG, ACK and IDENT are decoded, STREAM
    frames are recognised by length and thrown away. Because the lengths
    differ, the parser needs the version first: a FrameParser created without
    a layout decodes only ACK and IDENT and switches layout itself when it
    sees an accepted IDENT. The host PINGs on connect (serial_worker does
    this automatically).

Host -> device:
    CMD     sync1=0xC3  "<BBBfB"             8 bytes
            STREAM_SIGNALS / WINDOW / PERIOD / DURATION / APPLY (0x20..0x24)
            carry a uint32 in the same four bytes ("<BBBIB").

Telemetry settings (V6): 0x20..0x23 only store a value; STREAM_APPLY checks
all of them together and puts them into force at once (or changes nothing and
answers REJECTED). It is answered by ACK + STREAM_CFG.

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

Software overcurrent trip: SET_OC_TRIP (0x19: 0 = trip disabled, 1 =
enabled) switches the firmware's 25 A |ia|/|ib|/|ic| trip (FAULT_OVERCURRENT)
off / on. Accepted (ACK OK) in every motor state and in both control types;
enabled again at every boot. STATUS.prot_flags bit0 reports it (V4/V5
STATUS layout; the inverter's own hardware current cut / fuse is unaffected).

This module is pure Python + numpy (no Qt, no pyserial) so the parser can
be unit-tested and reused by sim_device.py.
"""

import struct
from typing import NamedTuple, Optional

import numpy as np

SYNC0 = 0xA5

# --- device -> host frame types (sync1) ---
SYNC1_STREAM = 0x5F   # V6
SYNC1_STREAM_OLD = 0x5A   # V1..V5, fixed size, ignored
SYNC1_STATUS = 0x5B
SYNC1_ACK = 0x5C
SYNC1_IDENT = 0x5D
SYNC1_DIAG = 0x5E     # V5+
SYNC1_STREAM_CFG = 0x60   # V6
SYNC1_TIMING = 0x61       # V6
# --- host -> device ---
SYNC1_CMD = 0xC3

# --- layouts ---
LAYOUT_LEGACY = "legacy"   # V1..V3
LAYOUT_V4 = "v4"
LAYOUT_V5 = "v5"
LAYOUT_V6 = "v6"
LAYOUTS = (LAYOUT_LEGACY, LAYOUT_V4, LAYOUT_V5, LAYOUT_V6)

# '<' little-endian (Cortex-M4 and x86/x64 both are), packed.
STREAM_HEADER_FORMAT = "<BBHBBHII"          # V6; then int16[signals * count] and the checksum
STREAM_CFG_FORMAT = "<BBBBBBHIIIIB"         # V6
TIMING_FORMAT = "<BBBBBBHIIIIIHHHHHHB"      # V6
STATUS_FORMAT = "<BBIBBBBffffff4fBBBBfffB"  # V4+
DIAG_FORMAT = "<BBIfffffBBBB6f6fB"          # V5+
LEGACY_STATUS_FORMAT = "<BBIBBBBffffff4fB"  # V1..V3
ACK_FORMAT = "<BBBBB"
IDENT_FORMAT = "<BB16sB"
CMD_FORMAT = "<BBBfB"
CMD_U32_FORMAT = "<BBBIB"

STREAM_HEADER_SIZE = struct.calcsize(STREAM_HEADER_FORMAT)   # 16
STREAM_CFG_SIZE = struct.calcsize(STREAM_CFG_FORMAT)         # 25
TIMING_SIZE = struct.calcsize(TIMING_FORMAT)                 # 41
STATUS_SIZE = struct.calcsize(STATUS_FORMAT)                 # 67
DIAG_SIZE = struct.calcsize(DIAG_FORMAT)                     # 79
LEGACY_STATUS_SIZE = struct.calcsize(LEGACY_STATUS_FORMAT)   # 51
ACK_SIZE = struct.calcsize(ACK_FORMAT)                       # 5
IDENT_SIZE = struct.calcsize(IDENT_FORMAT)                   # 19
CMD_SIZE = struct.calcsize(CMD_FORMAT)                       # 8
# V1..V5 STREAM: known only so that whole frames can be skipped
OLD_STREAM_SIZE = {LAYOUT_LEGACY: 55, LAYOUT_V4: 103, LAYOUT_V5: 151}

# --- stream data ---
# Firmware ADC / control ISR rate: TIM8 ~15 kHz center-aligned PWM, sampled
# at peak and valley. Center-aligned period = 2 * ARR timer clocks, so
# f_PWM = 170 MHz / (2 * ARR) = 15001.76 Hz with ARR = 5666, and the stream
# rate is 2 * f_PWM. Each current sample is the hardware average of 16 ADC
# conversions over the trailing half PWM period (wire format unchanged).
PWM_ARR = 5666
SAMPLE_RATE_HZ = 2.0 * 170e6 / (2.0 * PWM_ARR)   # 30003.53 Hz
SAMPLES_PER_FRAME = 8
STREAM_FRAME_RATE_HZ = SAMPLE_RATE_HZ / SAMPLES_PER_FRAME   # ~3750 frames/s in real time
NUM_PHASES = 3
CURRENT_LSB_A = 1e-3                # int16 unit on the wire is mA
THETA_LSB_DEG = 360.0 / 65536.0     # int16 theta: full turn = 65536 counts
SPEED_LSB_RPM = 0.25                # int16 speed: rpm * 4

# Every stored sample has these columns, in wire order: bit n of the frame's
# mask (SIG_* in main.h) is SIGNAL_NAMES[n]. A signal whose bit is not set is
# missing, not zero.
SIGNAL_NAMES = ("ia", "ib", "ic", "id", "iq", "id_ref", "iq_ref", "theta", "speed")
NUM_SIGNALS = len(SIGNAL_NAMES)
SIGNAL_BIT = {n: 1 << i for i, n in enumerate(SIGNAL_NAMES)}
SIG_ALL = (1 << NUM_SIGNALS) - 1


def mask_of(names) -> int:
    m = 0
    for n in names:
        m |= SIGNAL_BIT[n]
    return m


def names_of(mask: int) -> tuple:
    return tuple(n for n in SIGNAL_NAMES if mask & SIGNAL_BIT[n])


SIG_BOOT = mask_of(("ia", "ib", "ic", "id", "iq", "speed"))   # firmware default after a reset
_MASK_COLUMNS = [np.array([i for i in range(NUM_SIGNALS) if m >> i & 1], dtype=np.intp)
                 for m in range(SIG_ALL + 1)]
_MASK_COUNT = [len(c) for c in _MASK_COLUMNS]

SIGNAL_LABELS = {
    "ia": "Ia (A)",
    "ib": "Ib (A)",
    "ic": "Ic (A)",
    "id": "id (A)",
    "iq": "iq (A)",
    "id_ref": "id_ref (A)",
    "iq_ref": "iq_ref (A)",
    "theta": "θ (deg)",
    "speed": "Hız (rpm)",
}
SIGNAL_UNITS = {"ia": "A", "ib": "A", "ic": "A", "id": "A", "iq": "A",
                "id_ref": "A", "iq_ref": "A", "theta": "deg", "speed": "rpm"}
SIGNAL_SCALE = {  # raw int16 -> engineering unit
    "ia": CURRENT_LSB_A, "ib": CURRENT_LSB_A, "ic": CURRENT_LSB_A,
    "id": CURRENT_LSB_A, "iq": CURRENT_LSB_A,
    "id_ref": CURRENT_LSB_A, "iq_ref": CURRENT_LSB_A,
    "theta": THETA_LSB_DEG, "speed": SPEED_LSB_RPM,
}
SIGNAL_DECIMALS = {  # CSV decimals: exactly one LSB
    "ia": 3, "ib": 3, "ic": 3, "id": 3, "iq": 3, "id_ref": 3, "iq_ref": 3,
    "theta": 4, "speed": 2,
}
SIGNAL_CSV_NAMES = {
    "ia": "Ia_A", "ib": "Ib_A", "ic": "Ic_A", "id": "Id_A", "iq": "Iq_A",
    "id_ref": "Id_ref_A", "iq_ref": "Iq_ref_A", "theta": "Theta_deg", "speed": "Speed_rpm",
}

# --- V5 DIAG ---
V_LIM_V = 152.13                       # firmware voltage limit, shown with |v|
HARMONIC_ORDERS = (5, 7, 11, 13, 17, 19)   # DIAG E_mag / U_mag order
VLIM_ACTIVE = 1 << 0                   # voltage limit active since last DIAG
VLIM_CLAMP = 1 << 1                    # min-pulse / leg clamp active since last DIAG
DIAG_RATE_HZ = 50.0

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
CMD_SET_OC_TRIP = 0x19        # param 0 = software OC trip disabled, 1 = enabled (any state / control type)

CMD_STREAM_SIGNALS = 0x20     # V6, uint32 param: SIG_* mask
CMD_STREAM_WINDOW = 0x21      # V6, uint32 param: samples per window
CMD_STREAM_PERIOD = 0x22      # V6, uint32 param: samples from one window start to the next
CMD_STREAM_DURATION = 0x23    # V6, uint32 param: samples until the run ends, 0 = until stopped
CMD_STREAM_APPLY = 0x24       # V6, uint32 param: STREAM_MODE_*
CMD_STREAM_GET = 0x25         # V6: ACK + STREAM_CFG
CMD_TIMING_GET = 0x26         # V6: ACK + TIMING
CMD_TIMING_RESTART = 0x27     # V6: ACK + TIMING
U32_PARAM_CMDS = frozenset((CMD_STREAM_SIGNALS, CMD_STREAM_WINDOW, CMD_STREAM_PERIOD,
                            CMD_STREAM_DURATION, CMD_STREAM_APPLY))
V6_CMDS = U32_PARAM_CMDS | {CMD_STREAM_GET, CMD_TIMING_GET, CMD_TIMING_RESTART}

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
    CMD_SET_OC_TRIP: "SET_OC_TRIP",
    CMD_STREAM_SIGNALS: "STREAM_SIGNALS",
    CMD_STREAM_WINDOW: "STREAM_WINDOW",
    CMD_STREAM_PERIOD: "STREAM_PERIOD",
    CMD_STREAM_DURATION: "STREAM_DURATION",
    CMD_STREAM_APPLY: "STREAM_APPLY",
    CMD_STREAM_GET: "STREAM_GET",
    CMD_TIMING_GET: "TIMING_GET",
    CMD_TIMING_RESTART: "TIMING_RESTART",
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

# V4 STATUS.prot_flags (offset 53, right after foc_phase)
PROT_OC_TRIP_DISABLED = 1 << 0   # software 25 A overcurrent trip is off (SET_OC_TRIP 0)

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

# --- V6 telemetry ---
PROTO_VERSION = 6
STREAM_MODE_REALTIME = 0
STREAM_MODE_INTERVAL = 1
STREAM_PERIOD_MAX = 108_000_000          # samples, ~1 h
STREAM_REASON_REPORT = 0
STREAM_REASON_APPLIED = 1
STREAM_REASON_REJECTED = 2
STREAM_REASON_FINISHED = 3
STREAM_REASON_NAMES = {
    STREAM_REASON_REPORT: "REPORT", STREAM_REASON_APPLIED: "APPLIED",
    STREAM_REASON_REJECTED: "REJECTED", STREAM_REASON_FINISHED: "FINISHED",
}
TIMING_BUILT = 0x01
TIMING_ENERGISED = 0x02
TIMING_STREAMING = 0x04
TIMING_MEAS_N = 65536                    # the firmware stops measuring after this many ticks

LINK_BYTES_PER_S = 8_000_000 / 10        # 8 Mbaud 8N1
STATUS_DIAG_BYTES_PER_S = 10 * 67 + 50 * 79


class StreamConfig(NamedTuple):
    """Telemetry settings; times in samples (control ticks)."""
    mask: int = SIG_BOOT
    mode: int = STREAM_MODE_REALTIME
    window: int = 0
    period: int = 0
    duration: int = 0

    def normalized(self) -> "StreamConfig":
        """As the firmware reports it: no times in real-time mode."""
        return self if self.mode == STREAM_MODE_INTERVAL else StreamConfig(self.mask, self.mode)

    def problem(self) -> Optional[str]:
        """Why the firmware would answer REJECTED, or None. Same rules as stream_apply() in main.c."""
        if self.mask == 0 or self.mask & ~SIG_ALL:
            return "en az bir sinyal seçilmeli"
        if self.mode not in (STREAM_MODE_REALTIME, STREAM_MODE_INTERVAL):
            return f"bilinmeyen mod {self.mode}"
        if self.mode == STREAM_MODE_INTERVAL:
            if any(not 0 <= v <= 0xFFFFFFFF for v in self[2:]):
                return "süre 32 bit sınırının dışında (en çok ~39 saat)"
            if self.window == 0:
                return "pencere en az 1 örnek olmalı"
            if self.period > STREAM_PERIOD_MAX:
                return "aralık en çok 1 saat olabilir"
            if -(-self.window // SAMPLES_PER_FRAME) * SAMPLES_PER_FRAME > self.period:
                return "aralık pencereden kısa (pencere 8 örneğin katına yuvarlanır)"
        return None

    @property
    def windows(self) -> int:
        """Windows of a limited interval run, 0 = no end."""
        if self.mode != STREAM_MODE_INTERVAL or not self.duration or not self.period:
            return 0
        return -(-self.duration // self.period)

    @property
    def peak_bytes_per_s(self) -> float:
        """STREAM bytes/s while a window is running."""
        return stream_size(self.mask, SAMPLES_PER_FRAME) * STREAM_FRAME_RATE_HZ

    @property
    def mean_bytes_per_s(self) -> float:
        if self.mode != STREAM_MODE_INTERVAL or not self.period:
            return self.peak_bytes_per_s
        full, rest = divmod(self.window, SAMPLES_PER_FRAME)
        n = full * stream_size(self.mask, SAMPLES_PER_FRAME) + (stream_size(self.mask, rest) if rest else 0)
        return n * SAMPLE_RATE_HZ / self.period

    @property
    def mean_samples_per_s(self) -> float:
        if self.mode != STREAM_MODE_INTERVAL or not self.period:
            return SAMPLE_RATE_HZ
        return self.window * SAMPLE_RATE_HZ / self.period


def stream_size(mask: int, count: int) -> int:
    """Length of a STREAM frame on the wire."""
    return STREAM_HEADER_SIZE + 2 * _MASK_COUNT[mask] * count + 1


IDENT_STRING = "HCA1001_3PH_V6"          # what current firmware (and sim_device.py) sends
GUI_VERSION = "V6"                        # the only version whose stream / telemetry this GUI speaks
ACCEPTED_IDENTS = {                       # ident -> protocol version shown in the UI
    "HCA1001_3PH_V1": "V1",               # no HEARTBEAT / link watchdog
    "HCA1001_3PH_V2": "V2",               # 40 kHz stream (20 kHz PWM)
    "HCA1001_3PH_V3": "V3",               # 30 kHz stream (15 kHz PWM)
    "HCA1001_3PH_V4": "V4",               # FOC: longer STATUS
    "HCA1001_3PH_V5": "V5",               # + DIAG frame
    "HCA1001_3PH_V6": "V6",               # selectable signals, interval mode, TIMING
}
VERSION_LAYOUT = {"V1": LAYOUT_LEGACY, "V2": LAYOUT_LEGACY, "V3": LAYOUT_LEGACY,
                  "V4": LAYOUT_V4, "V5": LAYOUT_V5, "V6": LAYOUT_V6}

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
    """"V1" .. "V6" for a known device, None for anything else."""
    return ACCEPTED_IDENTS.get(ident)


def layout_for_ident(ident: str) -> Optional[str]:
    v = ident_version(ident)
    return VERSION_LAYOUT[v] if v is not None else None


def frame_sizes(layout: Optional[str]) -> dict:
    """sync1 -> total frame length for every fixed-size device frame type
    decodable with `layout` (None = not identified yet: ACK and IDENT only).
    The V6 STREAM frame carries its length in the header (stream_size)."""
    sizes = {SYNC1_ACK: ACK_SIZE, SYNC1_IDENT: IDENT_SIZE}
    if layout is None:
        return sizes
    sizes[SYNC1_STATUS] = LEGACY_STATUS_SIZE if layout == LAYOUT_LEGACY else STATUS_SIZE
    if layout in (LAYOUT_V5, LAYOUT_V6):
        sizes[SYNC1_DIAG] = DIAG_SIZE
    if layout == LAYOUT_V6:
        sizes[SYNC1_STREAM_CFG] = STREAM_CFG_SIZE
        sizes[SYNC1_TIMING] = TIMING_SIZE
    else:
        sizes[SYNC1_STREAM_OLD] = OLD_STREAM_SIZE[layout]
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
    prot_flags: Optional[int] = None   # PROT_* bits (byte was "reserved" before; same offset 53)
    speed_est_rpm: Optional[float] = None
    id_A: Optional[float] = None
    iq_A: Optional[float] = None

    @property
    def is_v4(self) -> bool:
        return self.angle_source is not None

    @property
    def oc_trip_disabled(self) -> Optional[bool]:
        """True if the software OC trip is off, None for a legacy STATUS."""
        return None if self.prot_flags is None else bool(self.prot_flags & PROT_OC_TRIP_DISABLED)


class DiagFrame(NamedTuple):
    """V5 DIAG, 50 Hz."""
    timestamp_ms: int
    pll_err: float          # sin of the observer angle error
    flux_ratio: float       # |eta| / psi_a_ref
    vd: float               # V, after the limit
    vq: float               # V, after the limit
    v_mag_unlim: float      # V, before the limit
    vlim_flags: int         # VLIM_ACTIVE | VLIM_CLAMP, sticky: set if it happened since the last DIAG
    n_harm: int             # 6
    hca_state: int
    reserved: int
    e_mag: tuple            # 6 x PEAK amplitude of harmonic k in i_alpha [A] (2|DFT phasor|), k = HARMONIC_ORDERS
    u_mag: tuple            # 6 x PEAK injected amplitude in v_alpha [V] (2|U| * hca_ctl);
                            # both 0 unless the HCA is active and primed


class AckFrame(NamedTuple):
    cmd: int
    result: int


class IdentFrame(NamedTuple):
    ident: str


class CommandFrame(NamedTuple):
    cmd: int
    param: float       # int for U32_PARAM_CMDS


class StreamCfgFrame(NamedTuple):
    """V6 STREAM_CFG: the telemetry settings in force on the device."""
    reason: int        # STREAM_REASON_*
    version: int
    stream_on: int     # 1 also in the pause between two windows
    config: StreamConfig
    timestamp_ms: int


class TimingFrame(NamedTuple):
    """V6 TIMING. Positions: timer ticks (170 MHz) after the PWM update the
    control tick belongs to, 0..arr. Energised ticks since the last restart."""
    flags: int         # TIMING_*
    foc_phase: int
    hca_state: int
    reserved: int
    arr: int           # ticks between two updates = the budget
    n: int             # ticks measured (stops at TIMING_MEAS_N)
    n_hca: int         # of which with both HCA axes computed
    n_late: int        # compare values written after the next update
    pos_sum: int       # over the n - n_late ticks that were not late
    cyc_sum: int       # over all n ticks
    pos_min: int
    pos_max: int
    entry_max: int     # latest ISR entry
    cyc_min: int       # CPU cycles from ISR entry to the last compare write
    cyc_max: int
    isr_max: int       # longest whole ISR [CPU cycles]

    @property
    def built(self) -> bool:
        return bool(self.flags & TIMING_BUILT)

    @property
    def pos_mean(self) -> Optional[float]:
        k = self.n - self.n_late
        return self.pos_sum / k if k > 0 else None

    @property
    def margin(self) -> int:
        """Ticks between the latest compare write in time and the next update."""
        return self.arr - self.pos_max


def _finish(body: bytes) -> bytes:
    """Append the checksum byte to a frame that ends just before it."""
    return body + bytes([checksum8(body[2:])])


def pack_stream(seq: int, samples, mask: int = SIG_ALL, tick: int = 0, window: int = 1,
                mode: int = STREAM_MODE_REALTIME) -> bytes:
    """samples: raw int16 values, sample-major, only the signals in `mask`
    (1..8 samples)."""
    arr = np.asarray(samples, dtype="<i2").reshape(-1, _MASK_COUNT[mask])
    if not 1 <= len(arr) <= SAMPLES_PER_FRAME:
        raise ValueError(f"{len(arr)} samples")
    body = struct.pack(STREAM_HEADER_FORMAT, SYNC0, SYNC1_STREAM, mask, len(arr), mode, window & 0xFFFF,
                       seq & 0xFFFFFFFF, tick & 0xFFFFFFFF) + arr.tobytes()
    return _finish(body)


def pack_stream_cfg(f: StreamCfgFrame) -> bytes:
    c = f.config
    return _finish(struct.pack(STREAM_CFG_FORMAT[:-1], SYNC0, SYNC1_STREAM_CFG, f.reason, f.version, f.stream_on,
                               c.mode, c.mask, c.window, c.period, c.duration, f.timestamp_ms & 0xFFFFFFFF))


def _unpack_stream_cfg(frame: bytes) -> StreamCfgFrame:
    v = struct.unpack(STREAM_CFG_FORMAT, frame)
    return StreamCfgFrame(v[2], v[3], v[4], StreamConfig(v[6], v[5], v[7], v[8], v[9]), v[10])


def pack_timing(t: TimingFrame) -> bytes:
    return _finish(struct.pack(TIMING_FORMAT[:-1], SYNC0, SYNC1_TIMING, *t))


def _unpack_timing(frame: bytes) -> TimingFrame:
    return TimingFrame(*struct.unpack(TIMING_FORMAT, frame)[2:-1])


def pack_status(s: StatusFrame, layout: str = LAYOUT_V6) -> bytes:
    fields = [
        SYNC0, SYNC1_STATUS, s.timestamp_ms & 0xFFFFFFFF,
        s.motor_state, s.fault_flags, s.stream_on, s.control_type,
        s.speed_ref_rpm, s.speed_applied_rpm, s.ramp_rpm_per_s, s.v_amp,
        s.isr_time_us, s.isr_time_max_us, *s.offsets,
    ]
    if layout != LAYOUT_LEGACY:
        fields += [
            s.angle_source or 0, s.hca_state or 0, s.foc_phase or 0, s.prot_flags or 0,
            s.speed_est_rpm or 0.0, s.id_A or 0.0, s.iq_A or 0.0,
        ]
        fmt = STATUS_FORMAT
    else:
        fmt = LEGACY_STATUS_FORMAT
    return _finish(struct.pack(fmt[:-1], *fields))


def pack_diag(d: DiagFrame) -> bytes:
    body = struct.pack(
        DIAG_FORMAT[:-1], SYNC0, SYNC1_DIAG, d.timestamp_ms & 0xFFFFFFFF,
        d.pll_err, d.flux_ratio, d.vd, d.vq, d.v_mag_unlim,
        d.vlim_flags, d.n_harm, d.hca_state, d.reserved, *d.e_mag, *d.u_mag,
    )
    return _finish(body)


def _unpack_diag(frame: bytes) -> DiagFrame:
    v = struct.unpack(DIAG_FORMAT, frame)
    return DiagFrame(
        timestamp_ms=v[2], pll_err=v[3], flux_ratio=v[4], vd=v[5], vq=v[6], v_mag_unlim=v[7],
        vlim_flags=v[8], n_harm=v[9], hca_state=v[10], reserved=v[11],
        e_mag=tuple(v[12:18]), u_mag=tuple(v[18:24]),
    )


def pack_ack(cmd: int, result: int) -> bytes:
    return _finish(struct.pack("<BBBB", SYNC0, SYNC1_ACK, cmd & 0xFF, result & 0xFF))


def pack_ident(ident: str = IDENT_STRING) -> bytes:
    return _finish(struct.pack("<BB16s", SYNC0, SYNC1_IDENT, ident.encode("ascii")[:16]))


def pack_command(cmd: int, param: float = 0.0) -> bytes:
    """param is an int (uint32 on the wire) for U32_PARAM_CMDS, else a float."""
    if cmd in U32_PARAM_CMDS:
        return _finish(struct.pack("<BBBI", SYNC0, SYNC1_CMD, cmd, int(param)))
    return _finish(struct.pack("<BBBf", SYNC0, SYNC1_CMD, cmd & 0xFF, float(param)))


def parse_command(buf: bytes) -> Optional[CommandFrame]:
    """Validate one CMD_SIZE-byte host->device frame (used by sim_device.py)."""
    if len(buf) != CMD_SIZE or buf[0] != SYNC0 or buf[1] != SYNC1_CMD:
        return None
    if checksum8(buf[2:-1]) != buf[-1]:
        return None
    _, _, cmd, param, _ = struct.unpack(CMD_U32_FORMAT if buf[2] in U32_PARAM_CMDS else CMD_FORMAT, buf)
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
        s = s._replace(angle_source=v[17], hca_state=v[18], foc_phase=v[19], prot_flags=v[20],
                       speed_est_rpm=v[21], id_A=v[22], iq_A=v[23])
    return s


# --------------------------------------------------------------- parser
class StreamBatch(NamedTuple):
    """STREAM frames in arrival order. One entry per frame in seq .. count;
    the samples of all frames follow one another in `samples`.

    samples: int16 (sum(count), NUM_SIGNALS), raw wire units, columns
             SIGNAL_NAMES. Columns whose bit is not in the frame's mask are
             0 here but MISSING: always look at the mask.
    """
    seq: np.ndarray      # uint32
    window: np.ndarray   # uint16
    tick: np.ndarray     # uint32, control tick of the frame's first sample
    mask: np.ndarray     # uint16
    count: np.ndarray    # uint8
    mode: np.ndarray     # uint8
    samples: np.ndarray

    @classmethod
    def concat(cls, batches) -> "StreamBatch":
        return batches[0] if len(batches) == 1 else cls(*(np.concatenate(c) for c in zip(*batches)))


class FrameParser:
    """Incremental byte-stream parser for device -> host frames.

    feed() bytes in whatever chunks the port delivers; it returns
    (stream_batch_or_None, [other frames in arrival order]).

    Layout / version: STATUS and STREAM differ between firmware versions (see
    module docstring). `layout=None` (the default) decodes only ACK and IDENT
    until an *accepted* IDENT arrives; the parser then switches to that
    version's layout immediately, for the rest of the same buffer too. An
    unknown ident sets the layout back to None: nothing but ACK and IDENT is
    decoded. Only V6 delivers STREAM batches; STREAM frames of older firmware
    are skipped (old_stream_frames counts them).

    Resync: scan for 0xA5, look sync1 up, check the header of a STREAM frame
    (known signals only, 1..8 samples, known mode; that gives its length),
    wait for the full length, verify the checksum. Anything wrong slides
    forward one byte only, so a real frame starting inside the rejected
    region is still found.

    Sequence-gap accounting: dropped_frames += (seq - expected) for every
    forward jump. A jump of >= 2**31 is treated as a sequence reset (e.g.
    firmware reboot), not as a drop. The firmware throws away queued frames on
    STREAM_STOP, so the ACK of a STREAM_START starts the accounting anew.
    """

    def __init__(self, layout: Optional[str] = None):
        self._buf = bytearray()
        self.layout: Optional[str] = None
        self.version: Optional[str] = None   # "V1".."V6" once identified
        self.ident: Optional[str] = None     # last IDENT string seen (accepted or not)
        self._sizes = frame_sizes(None)
        self.set_layout(layout)
        self.expected_seq: Optional[int] = None
        self.reset_counters()

    def set_layout(self, layout: Optional[str]):
        if layout is not None and layout not in LAYOUTS:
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
        self.old_stream_frames = 0
        self.bad_checksum = 0
        self.bad_header = 0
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

    @staticmethod
    def _batch(heads, groups) -> Optional[StreamBatch]:
        """heads: (mask, count, mode, window, seq, tick) per frame; groups:
        [mask, payload bytes] for each run of frames with the same mask."""
        if not heads:
            return None
        mask, count, mode, window, seq, tick = zip(*heads)
        parts = []
        for m, payload in groups:
            raw = np.frombuffer(bytes(payload), dtype="<i2").reshape(-1, _MASK_COUNT[m])
            if m == SIG_ALL:
                parts.append(raw)
            else:
                full = np.zeros((len(raw), NUM_SIGNALS), dtype=np.int16)
                full[:, _MASK_COLUMNS[m]] = raw
                parts.append(full)
        return StreamBatch(np.array(seq, dtype=np.uint32), np.array(window, dtype=np.uint16),
                           np.array(tick, dtype=np.uint32), np.array(mask, dtype=np.uint16),
                           np.array(count, dtype=np.uint8), np.array(mode, dtype=np.uint8),
                           parts[0] if len(parts) == 1 else np.concatenate(parts))

    def feed(self, data: bytes):
        buf = self._buf
        buf.extend(data)
        events = []
        heads = []
        groups = []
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
            kind = buf[pos + 1]
            if kind == SYNC1_STREAM and self.layout == LAYOUT_V6:
                if pos + STREAM_HEADER_SIZE > n:
                    break
                head = _STREAM_HEAD.unpack_from(buf, pos + 2)
                mask, count, mode = head[:3]
                if not (0 < mask <= SIG_ALL and 1 <= count <= SAMPLES_PER_FRAME
                        and mode <= STREAM_MODE_INTERVAL):
                    self.bad_header += 1
                    self.bytes_skipped += 1
                    pos += 1
                    continue
                size = STREAM_HEADER_SIZE + 2 * _MASK_COUNT[mask] * count + 1
            else:
                size = self._sizes.get(kind)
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

            if kind == SYNC1_STREAM:
                self._account_seq(head[4])
                self.stream_frames += 1
                heads.append(head)
                if not groups or groups[-1][0] != mask:
                    groups.append((mask, bytearray()))
                groups[-1][1].extend(buf[pos + STREAM_HEADER_SIZE:end - 1])
            elif kind == SYNC1_STATUS:
                events.append(_unpack_status(bytes(buf[pos:end])))
            elif kind == SYNC1_DIAG:
                events.append(_unpack_diag(bytes(buf[pos:end])))
            elif kind == SYNC1_STREAM_CFG:
                events.append(_unpack_stream_cfg(bytes(buf[pos:end])))
            elif kind == SYNC1_TIMING:
                events.append(_unpack_timing(bytes(buf[pos:end])))
            elif kind == SYNC1_STREAM_OLD:
                self.old_stream_frames += 1
            elif kind == SYNC1_ACK:
                ack = AckFrame(buf[pos + 2], buf[pos + 3])
                if ack.cmd == CMD_STREAM_START:
                    self.reset_seq()
                events.append(ack)
            elif kind == SYNC1_IDENT:
                raw = bytes(buf[pos + 2:pos + 18])
                ident = raw.split(b"\0", 1)[0].decode("ascii", "replace")
                self.ident = ident
                self.version = ident_version(ident)
                self.set_layout(layout_for_ident(ident))
                events.append(IdentFrame(ident))
            pos = end

        del buf[:pos]
        return self._batch(heads, groups), events


_STREAM_HEAD = struct.Struct("<HBBHII")   # STREAM header without the sync bytes
