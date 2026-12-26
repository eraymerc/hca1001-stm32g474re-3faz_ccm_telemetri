"""Linux device simulator for the HCA1001 3-phase firmware protocol (V6).

Opens a pseudo-terminal, prints the slave device path (e.g. /dev/pts/5) on
the first line of stdout, and behaves like the firmware on the other end:

* answers every command frame with an ACK (PING additionally with IDENT
  "HCA1001_3PH_V6"; HEARTBEAT is ACKed OK),
* 1 s link watchdog: armed only while ALIGN/RAMP/RUN/STOPPING; any valid
  command (normally the host's 200 ms HEARTBEAT) refreshes it; on expiry
  outputs off -> FAULT with FAULT_LINK_LOST (bit3),
* sends STATUS at 10 Hz, always (V4+: 67 bytes),
* sends DIAG at 50 Hz, always (V5+, 79 bytes): PLL error, flux ratio,
  vd/vq, |v| before the limit vs V_LIM, limit/clamp flags, and the HCA
  per-harmonic error |E_k| and injection 2|U_k| for k = 5, 7, 11, 13, 17, 19,
* sends V6 STREAM frames with the selected signals while streaming is on: in
  real time (~3750 frames/s, 8 samples each) or, in interval mode, one
  gap-free window every period; when a limited interval run is over it stops
  by itself and sends STREAM_CFG FINISHED,
* takes the telemetry settings (0x20..0x25) with the same checks as
  stream_apply() in main.c and answers with STREAM_CFG,
* answers TIMING_GET / TIMING_RESTART with a TIMING frame that counts
  energised ticks (values are made up: ~55 % of the budget, 62 % with HCA),
* with --ident V1..V5 it behaves like that older firmware as far as this GUI
  needs it: old IDENT / STATUS / DIAG, old fixed-size STREAM frames (zeros),
  V6 commands ACKed BAD_FRAME,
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
                          3 (active). DIAG E_k / U_k are PEAK amplitudes
                          (i_alpha in A, injected v_alpha in V) and are 0
                          unless the HCA is ramping/active, like the
                          firmware. From the moment HCA starts ramping,
                          E_k decays as exp(-t / 40 ms) (to a small noise
                          floor) and U_k converges to (4/pi) * 9.3 / k V
                          with the same time constant; the streamed 5th
                          harmonic follows E_5.
* SET_OC_TRIP 0/1 (V4+; any motor state, both control types) -> OK:
    switches the software overcurrent trip off / on (enabled at start-up),
    reported in STATUS.prot_flags bit0 (1 = trip disabled). While it is
    off, --fault-after injects no OVERCURRENT fault.

Synthetic signals: theta is the angle the "modulator" uses (V/f angle,
I/f angle, or observer angle), electrical f = speed_applied_rpm *
POLE_PAIRS / 60 (1000 rpm -> 66.7 Hz). The current vector (id_ref,
iq_ref) is placed in that frame (inverse Park, amplitude-invariant), plus a
6 % 5th harmonic, a +0.15 A DC offset on Ib only and ~20 mA noise. The
streamed id/iq are the Park transform of those *measured* currents with
the streamed theta, so they carry the harmonics too (5th -> 6th in dq).
id_ref / iq_ref are the current references (align: id_ref = align current;
I/f, handover, closed loop: iq_ref = 10 A; open-loop firmware: 0). The
speed channel (0.25 rpm units) is the PLL estimate from handover on, the
commanded ramp speed in align / I-f, and speed_applied in open-loop
firmware.
--free-run ignores the motor state and always streams 10 A at 66.7 Hz.

Park convention (amplitude-invariant):
    i_alpha = ia, i_beta = (ia + 2 ib) / sqrt(3)
    id =  i_alpha cos(theta) + i_beta sin(theta)
    iq = -i_alpha sin(theta) + i_beta cos(theta)

Usage:
    python sim_device.py [--free-run] [--fault-after 5] [--css-boot]
                         [--control-type N] [--ident V1|..|V6]
                         [--observer-lost-after S] [--encoder-supported]
                         [--force-vlim-flags N]
                         [--lose-every N] [--corrupt-every N]
                         [--lose-cfg N] [--cfg-ack-delay S]
                         [--timing-late N] [--timing-pos-max N] [--timing-not-built]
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
HCA_TAU_S = 0.040              # |E_k| decay / |U_k| rise time constant after HCA activation
HCA_E0_A = (0.6, 0.25, 0.10, 0.07, 0.04, 0.03)   # alpha-axis |E_k| without HCA, k = 5..19
HCA_E_FLOOR_A = 1e-4           # residual |E_k| (noise floor) once converged
HCA_U_FINAL_V = tuple(4.0 / math.pi * 9.3 / k for k in p.HARMONIC_ORDERS)
SPEED_RAW_MAX = 32767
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
MAX_FRAMES_PER_TICK = 300      # 300 x 161 B = 48 KB, fits TX_BUFFER_LIMIT
TICK_S = 0.002
PWM_ARR = 5666                 # timer ticks between two updates (170 MHz, 30003.53 Hz)

ACTIVE_STATES = (p.MOTOR_ALIGN, p.MOTOR_RAMP, p.MOTOR_RUN, p.MOTOR_STOPPING)


def stream_frames_bytes(seq0, samples, mask, tick0, window, mode):
    """Consecutive full STREAM frames of 8 samples as (n, size) uint8."""
    cols = [i for i in range(p.NUM_SIGNALS) if mask >> i & 1]
    n = len(samples) // p.SAMPLES_PER_FRAME
    dtype = np.dtype([("sync0", "u1"), ("sync1", "u1"), ("mask", "<u2"), ("count", "u1"), ("mode", "u1"),
                      ("window", "<u2"), ("seq", "<u4"), ("tick", "<u4"),
                      ("data", "<i2", (p.SAMPLES_PER_FRAME * len(cols),)), ("chk", "u1")])
    f = np.zeros(n, dtype=dtype)
    f["sync0"], f["sync1"], f["mask"] = p.SYNC0, p.SYNC1_STREAM, mask
    f["count"], f["mode"], f["window"] = p.SAMPLES_PER_FRAME, mode, window & 0xFFFF
    f["seq"] = (seq0 + np.arange(n, dtype=np.uint64)) & 0xFFFFFFFF
    f["tick"] = (tick0 + p.SAMPLES_PER_FRAME * np.arange(n, dtype=np.uint64)) & 0xFFFFFFFF
    f["data"] = samples[:, cols].reshape(n, -1)
    raw = f.view(np.uint8).reshape(n, dtype.itemsize)
    raw[:, -1] = raw[:, 2:-1].sum(axis=1, dtype=np.uint32) & 0xFF
    return raw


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
                 ident_version="V6", ident_string=None, observer_lost_after=None,
                 encoder_supported=False, verbose=True):
        self.free_run = free_run
        self.control_type = control_type & 0xFF
        self.fault_after = fault_after
        self.observer_lost_after = observer_lost_after
        self.encoder_supported = encoder_supported
        self.verbose = verbose
        self.version = ident_version
        self.ident = ident_string or f"HCA1001_3PH_{ident_version}"
        self.layout = p.VERSION_LAYOUT[ident_version]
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
        self.oc_trip_enabled = True    # firmware boots with the software OC trip enabled
        self.force_vlim_flags = 0
        self.next_diag = self.t0
        # test aids, see main()
        self.lose_every = 0
        self.corrupt_every = 0
        self.lose_cfg = 0
        self.cfg_ack_delay = 0.0
        self.timing_late = 0
        self.timing_pos_max = 3510
        self.timing_built = True
        self.delayed = []              # (due time, bytes)
        if css_boot:
            self.state = p.MOTOR_FAULT
            self.fault_flags = p.FAULT_CLOCK

        # stream
        self.streaming = False
        self.seq = 0
        self.cfg = p.StreamConfig()        # in force
        self.staged = p.StreamConfig()     # 0x20..0x23
        self.window = 0
        self.pos = 0                       # control tick of the next sample
        self.next_window = 0
        self.left = 0                      # samples left in this window
        self.runs = 0                      # interval windows left, 0 = no limit
        self.finished = False
        self.old_t0 = 0.0
        self.old_sent = 0
        self.meas_n = 0.0
        self.meas_hca = 0.0
        self.theta = 0.0               # modulator angle, rad
        self.align_i = 0.0
        self.last_idq = (0.0, 0.0)
        self.rng = np.random.default_rng(1)

        self.next_status = self.t0

    # ------------------------------------------------------------- tx
    def _send(self, data: bytes, is_stream=0):
        """is_stream: number of STREAM frames in data."""
        # Like a real UART, nothing piles up for a reader that isn't there:
        # whole frames are dropped once the small TX backlog is full (a
        # dropped STREAM frame shows up as a seq gap in the GUI).
        if len(self.tx) + len(data) > TX_BUFFER_LIMIT:
            if is_stream:
                self.tx_dropped_frames += is_stream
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
        if self.version != "V6":
            known -= p.V6_CMDS
        if self.version in ("V1", "V2", "V3"):
            known -= {p.CMD_SET_ANGLE_SOURCE, p.CMD_SET_HCA, p.CMD_SET_OC_TRIP}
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
        reply = p.pack_ack(cmd, r)
        if cmd == p.CMD_PING and r == p.ACK_OK:
            reply += p.pack_ident(self.ident)
        elif self.version == "V6":
            if cmd == p.CMD_STREAM_APPLY:
                if self.lose_cfg > 0:
                    self.lose_cfg -= 1
                else:
                    reply += self._cfg_frame(p.STREAM_REASON_APPLIED if r == p.ACK_OK else p.STREAM_REASON_REJECTED)
            elif cmd == p.CMD_STREAM_GET:
                reply += self._cfg_frame(p.STREAM_REASON_REPORT)
            elif cmd in (p.CMD_TIMING_GET, p.CMD_TIMING_RESTART):
                reply += self._timing_frame()
        if self.cfg_ack_delay and cmd in p.U32_PARAM_CMDS:
            self.delayed.append((time.monotonic() + self.cfg_ack_delay, reply))
        else:
            self._send(reply)

    def _cfg_frame(self, reason):
        return p.pack_stream_cfg(p.StreamCfgFrame(reason, p.PROTO_VERSION, int(self.streaming), self.cfg,
                                                  int((time.monotonic() - self.t0) * 1000)))

    def _timing_frame(self):
        n = int(self.meas_n)
        late = min(self.timing_late, n)
        flags = ((p.TIMING_BUILT if self.timing_built else 0)
                 | (p.TIMING_ENERGISED if self.state in ACTIVE_STATES else 0)
                 | (p.TIMING_STREAMING if self.streaming else 0))
        some = n > 0 and self.timing_built
        hca = int(self.meas_hca)
        pos_max = self.timing_pos_max if hca else self.timing_pos_max - 400
        mean = pos_max - 60
        return p.pack_timing(p.TimingFrame(
            flags, self.foc_phase, self.hca_state, 0, PWM_ARR,
            n if some else 0, hca if some else 0, late if some else 0,
            mean * (n - late) if some else 0, (mean - 700) * n if some else 0,
            pos_max - 130 if some else 0, pos_max if some else 0, 742 if some else 0,
            pos_max - 830 if some else 0, pos_max - 720 if some else 0, pos_max + 260 if some else 0))

    def _meas_restart(self):
        self.meas_n = self.meas_hca = 0.0

    def _tick(self, now):
        return int((now - self.t0) * p.SAMPLE_RATE_HZ)

    def _stream_open(self):
        """stream_open() in main.c: begin with a new window on the next tick."""
        tick = self._tick(time.monotonic())
        self.pos = self.next_window = tick
        self.left = 0
        self.runs = self.cfg.windows

    def _stream_apply(self, mode):
        c = self.staged._replace(mode=mode)
        if c.problem() is not None:
            return p.ACK_REJECTED
        self.cfg = c.normalized()
        self._stream_open()
        self._meas_restart()
        return p.ACK_OK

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
                self.finished = False
                self.old_t0, self.old_sent = time.monotonic(), 0
                self._stream_open()
                self._meas_restart()
            return p.ACK_OK
        if cmd == p.CMD_STREAM_STOP:
            self.streaming = False
            self.finished = False
            self._meas_restart()
            return p.ACK_OK
        if cmd == p.CMD_STREAM_SIGNALS:
            self.staged = self.staged._replace(mask=param)
            return p.ACK_OK
        if cmd == p.CMD_STREAM_WINDOW:
            self.staged = self.staged._replace(window=param)
            return p.ACK_OK
        if cmd == p.CMD_STREAM_PERIOD:
            self.staged = self.staged._replace(period=param)
            return p.ACK_OK
        if cmd == p.CMD_STREAM_DURATION:
            self.staged = self.staged._replace(duration=param)
            return p.ACK_OK
        if cmd == p.CMD_STREAM_APPLY:
            return self._stream_apply(param)
        if cmd in (p.CMD_STREAM_GET, p.CMD_TIMING_GET):
            return p.ACK_OK
        if cmd == p.CMD_TIMING_RESTART:
            self._meas_restart()
            return p.ACK_OK
        if cmd == p.CMD_MOTOR_START:
            if st != p.MOTOR_STOPPED:
                return p.ACK_REJECTED
            self._enter(p.MOTOR_ALIGN)
            self._meas_restart()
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
            self._meas_restart()
            return p.ACK_OK
        if cmd == p.CMD_SET_OC_TRIP:
            # Accepted in every motor state and in both control types.
            if param not in (0.0, 1.0):
                return p.ACK_REJECTED
            self.oc_trip_enabled = param == 1.0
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
                if self.fault_after is not None and self.run_t >= self.fault_after \
                        and self.oc_trip_enabled:
                    self._fault(p.FAULT_OVERCURRENT, "injected OVERCURRENT fault")
        elif st == p.MOTOR_STOPPING:
            if self._ramp_toward(0.0, dt):
                self._stop_now()
        self._step_hca(dt)
        if self.state in ACTIVE_STATES and self.meas_n < p.TIMING_MEAS_N:
            n = min(dt * p.SAMPLE_RATE_HZ, p.TIMING_MEAS_N - self.meas_n)
            self.meas_n += n
            if self.hca_state in (p.HCA_RAMPING, p.HCA_ACTIVE):
                self.meas_hca += n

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
        else:
            self.hca_t += dt   # time since activation (RAMPING start)
            if self.hca_state == p.HCA_RAMPING and self.hca_t >= HCA_RAMP_TIME_S:
                self.hca_state = p.HCA_ACTIVE

    def _hca_convergence(self):
        """0 -> 1 as exp(-t/tau) after HCA activation; 0 while off/waiting."""
        if self.hca_state in (p.HCA_RAMPING, p.HCA_ACTIVE):
            return 1.0 - math.exp(-self.hca_t / HCA_TAU_S)
        return 0.0

    def _energized(self):
        return self.free_run or self.state in ACTIVE_STATES

    def _hca_e_u(self):
        """(E_k peak [A], U_k peak [V]) for k = HARMONIC_ORDERS. Like the
        firmware: both 0 unless the HCA is active (ramping or active)."""
        if not self._energized() or self.hca_state not in (p.HCA_RAMPING, p.HCA_ACTIVE):
            return [0.0] * 6, [0.0] * 6
        c = self._hca_convergence()
        e = [e0 * (1.0 - c) + HCA_E_FLOOR_A * random.uniform(0.5, 1.5) for e0 in HCA_E0_A]
        u = [uf * c for uf in HCA_U_FINAL_V]
        return e, u

    def _speed_signal_rpm(self):
        """What the stream's speed channel carries."""
        if self.free_run:
            return 1000.0
        if self.foc and self.foc_phase in (p.FOC_HANDOVER, p.FOC_CLOSED_LOOP):
            return self._speed_est()       # PLL estimate, from handover on
        return self.speed_applied          # commanded ramp speed / open-loop speed

    def _send_diag(self, now):
        if self.layout not in (p.LAYOUT_V5, p.LAYOUT_V6):
            return
        energized = self._energized()
        closed = self.foc and self.foc_phase == p.FOC_CLOSED_LOOP
        # valid on every energised tick (align, I/f, handover, closed loop), 0 when the bridge is off
        if self.foc and energized and self.foc_phase == p.FOC_ALIGN:
            pll_err = 0.25 + random.gauss(0, 0.02)
            flux = 0.5 + random.gauss(0, 0.02)
        elif self.foc and energized and self.foc_phase in (p.FOC_IF, p.FOC_HANDOVER):
            pll_err = (0.08 if self.foc_phase == p.FOC_IF else 0.03) + random.gauss(0, 0.005)
            flux = 0.97 + random.gauss(0, 0.005)
        elif closed and energized:
            pll_err = random.gauss(0, 0.003)
            flux = 1.0 + random.gauss(0, 0.005)
        else:
            pll_err, flux = 0.0, 0.0
        v = self._v_amp() if energized else 0.0
        vd_u, vq_u = (-0.15 * v, 0.99 * v) if self.foc else (0.0, v)
        v_unlim = math.hypot(vd_u, vq_u)
        flags = self.force_vlim_flags
        scale = 1.0
        if v_unlim > p.V_LIM_V:
            flags |= p.VLIM_ACTIVE
            scale = p.V_LIM_V / v_unlim
        if v_unlim > 0.97 * p.V_LIM_V:
            flags |= p.VLIM_CLAMP
        e, u = self._hca_e_u()
        d = p.DiagFrame(
            timestamp_ms=int((now - self.t0) * 1000), pll_err=pll_err, flux_ratio=flux,
            vd=vd_u * scale, vq=vq_u * scale, v_mag_unlim=v_unlim, vlim_flags=flags & 0xFF,
            n_harm=len(p.HARMONIC_ORDERS), hca_state=self.hca_state, reserved=0,
            e_mag=tuple(e), u_mag=tuple(u),
        )
        self._send(p.pack_diag(d))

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
            hca_state=self.hca_state, foc_phase=self.foc_phase,
            prot_flags=0 if self.oc_trip_enabled else p.PROT_OC_TRIP_DISABLED,
            speed_est_rpm=self._speed_est(), id_A=id_a, iq_A=iq_a,
        )
        self._send(p.pack_status(s, self.layout))

    # --------------------------------------------------------- stream
    def _samples_raw(self, n_samples):
        """(n_samples, 9) int16 in protocol.SIGNAL_NAMES order: Ia, Ib, Ic, id,
        iq, id_ref, iq_ref [mA], theta [1/65536 turn], speed [0.25 rpm]."""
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
        h5 = H5_RATIO * (1.0 - self._hca_convergence())
        cur = np.empty((n_samples, 3))
        for ph in range(3):
            a = alpha - ph * 2 * np.pi / 3
            cur[:, ph] = mag * (np.cos(a) + h5 * np.cos(5 * a))
        if self._energized():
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
        if self.foc or self.free_run:
            out[:, 5] = int(round(id_ref * 1000.0))
            out[:, 6] = int(round(iq_ref * 1000.0))
        else:
            out[:, 5:7] = 0                       # open-loop firmware: no current references
        out[:, 7] = theta_raw
        speed = self._speed_signal_rpm()
        speed_raw = np.round((speed + self.rng.normal(0.0, 0.5, n_samples) * (speed != 0)) * 4.0)
        out[:, 8] = np.clip(speed_raw, -SPEED_RAW_MAX - 1, SPEED_RAW_MAX).astype("<i2")
        return out

    def _emit(self, raw):
        """raw: (n, size) uint8, complete frames. Injected losses keep their seq."""
        n = len(raw)
        seq = self.seq + np.arange(n)
        self.seq = (self.seq + n) & 0xFFFFFFFF
        if self.corrupt_every:
            raw[seq % self.corrupt_every == self.corrupt_every - 1, -2] ^= 0x40
        if self.lose_every:
            raw = raw[seq % self.lose_every != self.lose_every - 1]
        if len(raw):
            self._send(raw.tobytes(), is_stream=len(raw))

    def _send_stream(self, now):
        """Everything up to the current control tick; same order of events as
        stream_capture() in main.c."""
        end = self._tick(now)
        interval = self.cfg.mode == p.STREAM_MODE_INTERVAL
        if not interval and end - self.pos > p.SAMPLE_RATE_HZ:
            # more than 1 s behind (process stalled): skip ahead like a real overrun
            skipped = (end - self.pos) // p.SAMPLES_PER_FRAME - MAX_FRAMES_PER_TICK
            self.seq = (self.seq + skipped) & 0xFFFFFFFF
            self.pos += skipped * p.SAMPLES_PER_FRAME
        budget = MAX_FRAMES_PER_TICK          # catch up over the next ticks
        while budget > 0:
            if self.left == 0:
                if interval:
                    if self.next_window >= end:
                        return
                    pause = self.next_window - self.pos
                    freq = FREE_RUN_FREQ_HZ if self.free_run else self.speed_applied * POLE_PAIRS / 60.0
                    self.theta = (self.theta + 2 * np.pi * freq * pause / p.SAMPLE_RATE_HZ) % (2 * np.pi)
                    self.pos = self.next_window
                    self.next_window += self.cfg.period
                    self.left = self.cfg.window
                else:
                    self.left = 0xFFFFFFFF
                self.window += 1
            n = max(0, min(end - self.pos, self.left))    # a stream opened just now begins after `end`
            frames = min(n // p.SAMPLES_PER_FRAME, budget)
            if frames:
                n = frames * p.SAMPLES_PER_FRAME
                self._emit(stream_frames_bytes(self.seq, self._samples_raw(n), self.cfg.mask, self.pos,
                                               self.window, self.cfg.mode))
            elif 0 < n == self.left:          # short frame at the end of a window
                cols = [i for i in range(p.NUM_SIGNALS) if self.cfg.mask >> i & 1]
                frame = p.pack_stream(self.seq, self._samples_raw(n)[:, cols], self.cfg.mask, self.pos,
                                      self.window, self.cfg.mode)
                self._emit(np.frombuffer(frame, dtype=np.uint8).reshape(1, -1).copy())
                frames = 1
            else:
                return
            budget -= frames
            self.pos += n
            self.left -= n
            if self.left == 0 and self.runs:
                self.runs -= 1
                if self.runs == 0:
                    self.streaming = False
                    self.finished = True
                    return

    def _send_old_stream(self, now):
        """V1..V5: fixed-size frames of the right length and rate, all zeros."""
        n = min(int((now - self.old_t0) * p.STREAM_FRAME_RATE_HZ) - self.old_sent, MAX_FRAMES_PER_TICK)
        if n <= 0:
            return
        self.old_sent += n
        raw = np.zeros((n, p.OLD_STREAM_SIZE[self.layout]), dtype=np.uint8)
        raw[:, 0], raw[:, 1] = p.SYNC0, p.SYNC1_STREAM_OLD
        raw[:, 2:6] = (self.seq + np.arange(n)).astype("<u4").view(np.uint8).reshape(n, 4)
        raw[:, -1] = raw[:, 2:-1].sum(axis=1, dtype=np.uint32) & 0xFF
        self._emit(raw)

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
                (self._send_stream if self.version == "V6" else self._send_old_stream)(now)
            if self.finished:
                self.finished = False
                self._send(self._cfg_frame(p.STREAM_REASON_FINISHED))
            while self.delayed and now >= self.delayed[0][0]:
                self._send(self.delayed.pop(0)[1])
            if now >= self.next_diag:
                self._send_diag(now)
                self.next_diag += 1.0 / p.DIAG_RATE_HZ
                if self.next_diag < now:
                    self.next_diag = now + 1.0 / p.DIAG_RATE_HZ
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
    ap.add_argument("--ident", default="V6", choices=("V1", "V2", "V3", "V4", "V5", "V6"),
                    help="firmware version to emulate; V1..V5 = firmware this GUI does not match")
    ap.add_argument("--force-vlim-flags", type=int, default=0, metavar="N",
                    help="OR these bits into DIAG.vlim_flags (1 = voltage limit, 2 = clamp)")
    ap.add_argument("--ident-string", default=None, metavar="STR",
                    help="send this IDENT string instead (e.g. to test an unsupported ident)")
    ap.add_argument("--observer-lost-after", type=float, default=None, metavar="S",
                    help="FOC: inject an OBSERVER LOST fault S seconds after reaching closed loop")
    ap.add_argument("--encoder-supported", action="store_true",
                    help="accept SET_ANGLE_SOURCE 1 (default: REJECTED like the current firmware)")
    ap.add_argument("--lose-every", type=int, default=0, metavar="N",
                    help="throw every Nth STREAM frame away after it got its seq")
    ap.add_argument("--corrupt-every", type=int, default=0, metavar="N",
                    help="flip a bit in every Nth STREAM frame")
    ap.add_argument("--lose-cfg", type=int, default=0, metavar="N",
                    help="don't send the first N STREAM_CFG answers to STREAM_APPLY")
    ap.add_argument("--cfg-ack-delay", type=float, default=0.0, metavar="S",
                    help="answer the telemetry settings commands 0x20..0x24 only after S seconds")
    ap.add_argument("--timing-late", type=int, default=0, metavar="N", help="TIMING: report up to N late ticks")
    ap.add_argument("--timing-pos-max", type=int, default=3510, metavar="N",
                    help=f"TIMING: latest compare write with HCA on (budget {PWM_ARR})")
    ap.add_argument("--timing-not-built", action="store_true", help="TIMING: firmware without the measurement")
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
    sim.force_vlim_flags = args.force_vlim_flags & 0xFF
    sim.lose_every, sim.corrupt_every, sim.lose_cfg = args.lose_every, args.corrupt_every, args.lose_cfg
    sim.cfg_ack_delay, sim.timing_late = args.cfg_ack_delay, args.timing_late
    sim.timing_pos_max, sim.timing_built = args.timing_pos_max, not args.timing_not_built
    print(sim.slave_path, flush=True)
    try:
        sim.run(args.duration)
    except KeyboardInterrupt:
        pass
    if sim.tx_dropped_frames:
        print(f"[sim] dropped {sim.tx_dropped_frames} stream frames (reader too slow)", file=sys.stderr)


if __name__ == "__main__":
    main()
