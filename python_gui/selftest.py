"""Headless self-test for the protocol, storage, FFT maths, serial worker and
device simulator. Linux only (uses a pty via sim_device.py). No hardware.

    python -B selftest.py          # -B: don't write __pycache__
    python -B selftest.py -v       # verbose

Unit tests run in about a second; the end-to-end tests drive
serial_worker.SerialWorker (and the MainWindow, offscreen) against
sim_device.py over a pty.
"""

import math
import os
import random
import struct
import subprocess
import sys
import tempfile
import time
import unittest

import numpy as np

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")   # GUI tests need a QApplication

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import protocol as p  # noqa: E402
from export_worker import write_csv  # noqa: E402
from fft_window import FFTWindow  # noqa: E402
from sample_store import LiveRing, PieceTracker, SessionStore, minmax_indices, pieces  # noqa: E402


def _stream_frame(seq, base=0, tick=None, window=1, count=8, mask=p.SIG_ALL, mode=0):
    """V6 STREAM frame; value = base + 100 * sample + column number."""
    cols = [c for c in range(p.NUM_SIGNALS) if mask >> c & 1]
    data = [(base + 100 * k + c) for k in range(count) for c in cols]
    return p.pack_stream(seq, data, mask, seq * 8 if tick is None else tick, window, mode)


def _batch(*frames):
    b, _ = p.FrameParser(p.LAYOUT_V6).feed(b"".join(frames))
    return b


def _qapp():
    from PyQt5.QtWidgets import QApplication
    return QApplication.instance() or QApplication([])


def _status(**kw):
    d = dict(timestamp_ms=123456, motor_state=p.MOTOR_RUN, fault_flags=0b101, stream_on=1,
             control_type=p.CONTROL_FOC, speed_ref_rpm=1000.0, speed_applied_rpm=512.5, ramp_rpm_per_s=20.0,
             v_amp=13.25, isr_time_us=6.5, isr_time_max_us=8.25,
             offsets=(2048.0, 2047.5, 2049.25, 1498.0),
             angle_source=p.ANGLE_ENCODERLESS, hca_state=p.HCA_RAMPING, foc_phase=p.FOC_CLOSED_LOOP,
             prot_flags=0, speed_est_rpm=995.5, id_A=-0.5, iq_A=8.25)
    d.update(kw)
    return p.StatusFrame(**d)


class ProtocolTests(unittest.TestCase):
    def test_frame_sizes(self):
        self.assertEqual(p.STREAM_HEADER_SIZE, 16)
        self.assertEqual(p.stream_size(p.SIG_ALL, 8), 161)
        self.assertEqual(p.stream_size(p.SIG_BOOT, 8), 113)
        self.assertEqual(p.stream_size(0x001, 1), 19)
        self.assertEqual(p.STREAM_CFG_SIZE, 25)
        self.assertEqual(p.TIMING_SIZE, 41)
        self.assertEqual(p.STATUS_SIZE, 67)
        self.assertEqual(p.DIAG_SIZE, 79)
        self.assertEqual(p.LEGACY_STATUS_SIZE, 51)
        self.assertEqual(p.ACK_SIZE, 5)
        self.assertEqual(p.IDENT_SIZE, 19)
        self.assertEqual(p.CMD_SIZE, 8)

    def test_golden_command_bytes(self):
        # Hand-checked vectors, useful for the C side too.
        self.assertEqual(p.pack_command(p.CMD_SET_SPEED, 1000.0).hex(" "), "a5 c3 13 00 00 7a 44 d1")
        self.assertEqual(p.pack_command(p.CMD_PING).hex(" "), "a5 c3 01 00 00 00 00 01")
        self.assertEqual(p.pack_command(p.CMD_SET_RAMP, 20.0).hex(" "), "a5 c3 14 00 00 a0 41 f5")
        self.assertEqual(p.pack_command(p.CMD_E_STOP).hex(" "), "a5 c3 12 00 00 00 00 12")
        self.assertEqual(p.pack_ack(p.CMD_MOTOR_START, p.ACK_REJECTED).hex(" "), "a5 5c 10 01 11")
        # V4 FOC commands
        self.assertEqual(p.pack_command(p.CMD_SET_ANGLE_SOURCE, 1.0).hex(" "), "a5 c3 17 00 00 80 3f d6")
        self.assertEqual(p.pack_command(p.CMD_SET_ANGLE_SOURCE, 0.0).hex(" "), "a5 c3 17 00 00 00 00 17")
        self.assertEqual(p.pack_command(p.CMD_SET_HCA, 1.0).hex(" "), "a5 c3 18 00 00 80 3f d7")
        self.assertEqual(p.pack_command(p.CMD_SET_HCA, 0.0).hex(" "), "a5 c3 18 00 00 00 00 18")

    def test_set_oc_trip_command_bytes(self):
        self.assertEqual(p.CMD_SET_OC_TRIP, 0x19)
        self.assertEqual(p.cmd_name(p.CMD_SET_OC_TRIP), "SET_OC_TRIP")
        on = p.pack_command(p.CMD_SET_OC_TRIP, 1.0)
        off = p.pack_command(p.CMD_SET_OC_TRIP, 0.0)
        self.assertEqual(on.hex(" "), "a5 c3 19 00 00 80 3f d8")     # trip enabled
        self.assertEqual(off.hex(" "), "a5 c3 19 00 00 00 00 19")    # trip disabled
        for frame, param in ((on, 1.0), (off, 0.0)):
            self.assertEqual(len(frame), p.CMD_SIZE)
            self.assertEqual(frame[-1], sum(frame[2:-1]) & 0xFF)
            self.assertEqual(frame[3:7], struct.pack("<f", param))
            self.assertEqual(p.parse_command(frame), p.CommandFrame(p.CMD_SET_OC_TRIP, param))

    def test_status_prot_flags_offset_53(self):
        # Hand-built STATUS with only prot_flags bit0 set at byte 53.
        for flags, disabled in ((0x00, False), (0x01, True), (0xFE, False), (0xFF, True)):
            frame = bytearray(p.pack_status(_status(prot_flags=0)))
            self.assertEqual(frame[53], 0)
            frame[53] = flags
            frame[-1] = sum(frame[2:-1]) & 0xFF
            _, ev = p.FrameParser(p.LAYOUT_V6).feed(bytes(frame))
            s = ev[0]
            self.assertEqual(s.prot_flags, flags)
            self.assertIs(s.oc_trip_disabled, disabled)
            self.assertEqual(s.foc_phase, p.FOC_CLOSED_LOOP)    # neighbours untouched
            self.assertEqual(s.speed_est_rpm, 995.5)
            self.assertEqual(p.pack_status(s), bytes(frame))
        self.assertEqual(p.pack_status(_status(prot_flags=p.PROT_OC_TRIP_DISABLED))[53], 1)
        # legacy STATUS has no prot_flags byte
        _, ev = p.FrameParser(p.LAYOUT_LEGACY).feed(p.pack_status(_status(), p.LAYOUT_LEGACY))
        self.assertIsNone(ev[0].prot_flags)
        self.assertIsNone(ev[0].oc_trip_disabled)

    def test_heartbeat_fault_bits_and_idents(self):
        self.assertEqual(p.pack_command(p.CMD_HEARTBEAT).hex(" "), "a5 c3 04 00 00 00 00 04")
        self.assertEqual(p.pack_ack(p.CMD_HEARTBEAT, p.ACK_OK).hex(" "), "a5 5c 04 00 04")
        _, ev = p.FrameParser(p.LAYOUT_V6).feed(p.pack_ack(p.CMD_HEARTBEAT, p.ACK_OK))
        self.assertEqual(ev, [p.AckFrame(p.CMD_HEARTBEAT, p.ACK_OK)])
        self.assertEqual(p.decode_fault_flags(p.FAULT_LINK_LOST), "LINK LOST (no heartbeat)")
        self.assertIn("board was reset", p.decode_fault_flags(p.FAULT_CLOCK))
        self.assertEqual(p.decode_fault_flags(0x28), "LINK LOST (no heartbeat), unknown bits 0x20")
        self.assertEqual(p.decode_fault_flags(p.FAULT_OBSERVER_LOST), "OBSERVER LOST (sensorless angle invalid)")
        self.assertEqual(p.FAULT_OBSERVER_LOST, 0x10)
        # V1..V6 are known; anything else is not
        self.assertEqual(p.IDENT_STRING, "HCA1001_3PH_V6")
        for ident, ver in (("HCA1001_3PH_V1", "V1"), ("HCA1001_3PH_V2", "V2"), ("HCA1001_3PH_V3", "V3"),
                           ("HCA1001_3PH_V4", "V4"), ("HCA1001_3PH_V5", "V5"),
                           ("HCA1001_3PH_V6", "V6")):
            _, ev = p.FrameParser(p.LAYOUT_V6).feed(p.pack_ident(ident))
            self.assertEqual(ev, [p.IdentFrame(ident)])
            self.assertEqual(p.ident_version(ev[0].ident), ver)
        self.assertIsNone(p.ident_version("HCA1001_ADC_STREAM_V1"))
        self.assertIsNone(p.ident_version("HCA1001_3PH_V7"))

    def test_status_control_type_decode(self):
        for value, name in ((0, "Open loop (V/f)"), (1, "FOC"), (7, "unknown (7)"), (255, "unknown (255)")):
            frame = p.pack_status(_status(control_type=value))
            self.assertEqual(len(frame), 67)
            self.assertEqual(frame[9], value)   # byte right after stream_on (offset 8)
            _, ev = p.FrameParser(p.LAYOUT_V6).feed(frame)
            self.assertEqual(ev[0].control_type, value)
            self.assertEqual(p.control_type_name(ev[0].control_type), name)

    def test_golden_stream_bytes_and_sample_order(self):
        # Built by hand (not via pack_stream) to pin layout and order:
        # Ib, iq and theta selected, 3 samples: s0.Ib, s0.iq, s0.theta, s1.Ib, ...
        mask = 0x002 | 0x010 | 0x080
        vals = [(-1) ** k * (1000 * k + c) for k in range(3) for c in (1, 4, 7)]
        body = bytes([0xA5, 0x5F]) + mask.to_bytes(2, "little") + bytes([3, 1]) + (0xBEEF).to_bytes(2, "little")
        body += (0x01020304).to_bytes(4, "little") + (0xFFFFFFFE).to_bytes(4, "little")
        body += b"".join(v.to_bytes(2, "little", signed=True) for v in vals)
        frame = body + bytes([sum(body[2:]) & 0xFF])
        self.assertEqual(len(frame), 17 + 2 * 3 * 3)
        self.assertEqual(frame, p.pack_stream(0x01020304, vals, mask, 0xFFFFFFFE, 0xBEEF, 1))
        b, events = p.FrameParser(p.LAYOUT_V6).feed(frame)
        self.assertEqual(events, [])
        self.assertEqual([a.tolist() for a in b[:-1]], [[0x01020304], [0xBEEF], [0xFFFFFFFE], [mask], [3], [1]])
        self.assertEqual(b.samples.shape, (3, 9))
        self.assertEqual(b.samples[:, [1, 4, 7]].ravel().tolist(), vals)
        self.assertFalse(b.samples[:, [0, 2, 3, 5, 6, 8]].any())

    def test_all_masks_and_counts(self):
        rng = np.random.default_rng(5)
        for mask in range(1, 512):
            cols = [c for c in range(9) if mask >> c & 1]
            parser = p.FrameParser(p.LAYOUT_V6)
            want, blob = [], b""
            for count in range(1, 9):
                x = rng.integers(-32768, 32768, (count, len(cols)))
                frame = p.pack_stream(count, x, mask, count * 8)
                self.assertEqual(len(frame), 17 + 2 * len(cols) * count)
                self.assertEqual(len(frame), p.stream_size(mask, count))
                blob += frame
                want.append(x)
            cutpos = int(rng.integers(1, len(blob)))
            got = [b for b in (parser.feed(blob[:cutpos])[0], parser.feed(blob[cutpos:])[0]) if b is not None]
            b = p.StreamBatch.concat(got)
            self.assertEqual(b.count.tolist(), list(range(1, 9)), mask)
            self.assertEqual(set(b.mask.tolist()), {mask})
            np.testing.assert_array_equal(b.samples[:, cols], np.concatenate(want))
            self.assertEqual((parser.bad_checksum, parser.bad_header, parser.bytes_skipped, parser.dropped_frames),
                             (0, 0, 0, 0), mask)

    def test_bad_stream_headers(self):
        good = _stream_frame(0)

        def patched(off, value, size=1):
            f = bytearray(good)
            f[off:off + size] = value.to_bytes(size, "little")
            f[-1] = sum(f[2:-1]) & 0xFF
            return bytes(f)
        # no signal, unknown signal, 0 / 9 samples, unknown mode; checksum correct
        for bad in (patched(2, 0, 2), patched(2, 0x3FF, 2), patched(4, 0), patched(4, 9), patched(5, 2)):
            parser = p.FrameParser(p.LAYOUT_V6)
            b, ev = parser.feed(bad + _stream_frame(1))
            self.assertEqual(b.seq.tolist(), [1])
            self.assertEqual(ev, [])
            self.assertGreaterEqual(parser.bad_header, 1)
        # a valid but wrong count changes the length: rejected by the checksum
        for count in range(1, 8):
            parser = p.FrameParser(p.LAYOUT_V6)
            f = bytearray(_stream_frame(0, base=1234))
            f[4] = count
            b, _ = parser.feed(bytes(f) + _stream_frame(1) + _stream_frame(2))
            self.assertEqual(b.seq.tolist(), [1, 2], count)
            self.assertGreaterEqual(parser.bad_checksum, 1)

    def test_mixed_masks_in_one_buffer(self):
        frames = [_stream_frame(0), _stream_frame(1, mask=0x3), _stream_frame(2, mask=0x3, count=5, base=7),
                  _stream_frame(3, mask=0x100, window=2)]
        b = _batch(*frames)
        self.assertEqual(b.mask.tolist(), [0x1FF, 3, 3, 0x100])
        self.assertEqual(b.count.tolist(), [8, 8, 5, 8])
        self.assertEqual(len(b.samples), 29)
        self.assertEqual(b.samples[16, :3].tolist(), [7, 8, 0])      # first sample of frame 2
        self.assertEqual(b.samples[21:, 8].tolist(), [100 * k + 8 for k in range(8)])

    def test_stream_cfg_and_timing_bytes(self):
        cfg = bytearray(25)
        cfg[0:2] = b"\xa5\x60"
        cfg[2:6] = bytes([p.STREAM_REASON_APPLIED, 6, 1, p.STREAM_MODE_INTERVAL])
        struct.pack_into("<HIIII", cfg, 6, 0x11F, 3000, 30004, 900106, 123456)
        cfg[24] = sum(cfg[2:24]) & 0xFF
        _, ev = p.FrameParser(p.LAYOUT_V6).feed(bytes(cfg))
        self.assertEqual(ev, [p.StreamCfgFrame(1, 6, 1, p.StreamConfig(0x11F, 1, 3000, 30004, 900106), 123456)])
        self.assertEqual(p.pack_stream_cfg(ev[0]), bytes(cfg))

        t = bytearray(41)
        t[0:2] = b"\xa5\x61"
        t[2:6] = bytes([p.TIMING_BUILT | p.TIMING_ENERGISED, p.FOC_CLOSED_LOOP, p.HCA_ACTIVE, 0])
        struct.pack_into("<H", t, 6, 5666)
        struct.pack_into("<5I", t, 8, 40000, 30000, 10, 39990 * 3400, 40000 * 2700)
        struct.pack_into("<6H", t, 28, 3300, 3510, 742, 2600, 2800, 3700)
        t[40] = sum(t[2:40]) & 0xFF
        _, ev = p.FrameParser(p.LAYOUT_V6).feed(bytes(t))
        f = ev[0]
        self.assertEqual((f.arr, f.n, f.n_hca, f.n_late, f.entry_max, f.isr_max), (5666, 40000, 30000, 10, 742, 3700))
        self.assertEqual((f.pos_min, f.pos_mean, f.pos_max, f.margin), (3300, 3400.0, 3510, 2156))
        self.assertEqual(p.pack_timing(f), bytes(t))
        # both are V6 only
        for layout in (None, p.LAYOUT_V5):
            self.assertEqual(p.FrameParser(layout).feed(bytes(cfg + t))[1], [])

    def test_uint32_commands(self):
        for cmd, value, want in ((p.CMD_STREAM_SIGNALS, 0x1FF, "a5 c3 20 ff 01 00 00 20"),
                                 (p.CMD_STREAM_PERIOD, 108000000, "a5 c3 22 00 f3 6f 06 8a"),
                                 (p.CMD_STREAM_APPLY, 1, "a5 c3 24 01 00 00 00 25")):
            frame = p.pack_command(cmd, value)
            self.assertEqual(frame.hex(" "), want)
            self.assertEqual(p.parse_command(frame), p.CommandFrame(cmd, value))
        # beyond float precision
        self.assertEqual(p.parse_command(p.pack_command(p.CMD_STREAM_DURATION, 0xFFFFFFFF)).param, 0xFFFFFFFF)

    def test_stream_config_rules(self):
        C = p.StreamConfig
        for c, ok in ((C(), True), (C(0), False), (C(0x200), False), (C(1, 2), False),
                      (C(1, 1, 0, 100), False), (C(1, 1, 8, 8), True), (C(1, 1, 9, 9), False),
                      (C(1, 1, 9, 16), True), (C(1, 1, 100, 99), False), (C(1, 1, 100, p.STREAM_PERIOD_MAX), True),
                      (C(1, 1, 100, p.STREAM_PERIOD_MAX + 1), False), (C(0x1FF, 0, 0, 0), True)):
            self.assertEqual(c.problem() is None, ok, c)
        self.assertEqual(C(3, 0, 5, 6, 7).normalized(), C(3))
        self.assertEqual([C(1, 1, 8, 100, d).windows for d in (0, 1, 100, 101)], [0, 1, 1, 2])
        # link load at 8 Mbaud (800 kB/s): 113 / 161 bytes, 3750 frames/s
        self.assertAlmostEqual(C(p.SIG_BOOT).peak_bytes_per_s, 423800, delta=1)
        self.assertAlmostEqual(C(p.SIG_ALL).peak_bytes_per_s, 603821, delta=1)
        self.assertAlmostEqual(C(1, 1, 12, 30000).mean_bytes_per_s, (33 + 25) * p.SAMPLE_RATE_HZ / 30000, places=6)

    def test_firmware_diag_vector(self):
        # Hand-packed by the firmware agent from the exact main.h structs.
        diag_hex = (
            "a5 5e 40 e2 01 00 f0 85 49 3c a0 89 80 3f 00 00 48 c1 00 80 be 42 b6 24 c0 42 03 06 03 00 "
            "2b 18 95 3c f7 75 60 3c 42 60 e5 3b 11 c7 ba 3b fa ed 6b 3b 5f 29 4b 3b ec 51 18 40 3d 0a "
            "d7 3f 71 3d 8a 3f c3 f5 68 3f 33 33 33 3f 52 b8 1e 3f c3")
        diag = bytes.fromhex(diag_hex)
        self.assertEqual((len(diag), diag[-1]), (79, 0xC3))
        _, ev = p.FrameParser(p.LAYOUT_V6).feed(diag)
        d = ev[0]
        self.assertIsInstance(d, p.DiagFrame)
        self.assertEqual((d.timestamp_ms, d.vlim_flags, d.n_harm, d.hca_state, d.reserved),
                         (123456, 3, 6, 3, 0))
        for got, want in zip((d.pll_err, d.flux_ratio, d.vd, d.vq, d.v_mag_unlim),
                             (0.0123, 1.0042, -12.5, 95.25, 96.0717)):
            self.assertAlmostEqual(got, want, places=5)
        for got, want in zip(d.e_mag, (0.0182, 0.0137, 0.0070, 0.0057, 0.0036, 0.0031)):
            self.assertAlmostEqual(got, want, places=6)
        for got, want in zip(d.u_mag, (2.38, 1.68, 1.08, 0.91, 0.70, 0.62)):
            self.assertAlmostEqual(got, want, places=5)
        # and our packer reproduces the firmware bytes exactly
        self.assertEqual(p.pack_diag(d), diag)

    def test_diag_hand_offsets(self):
        # offsets: ts 2, pll_err 6, flux 10, vd 14, vq 18, |v| 22, flags 26,
        # n_harm 27, hca_state 28, reserved 29, E[6] 30..53, U[6] 54..77, chk 78
        frame = bytearray(79)
        frame[0:2] = b"\xa5\x5e"
        struct.pack_into("<I", frame, 2, 987654)
        struct.pack_into("<5f", frame, 6, -0.5, 0.75, -10.0, 150.0, 160.5)
        frame[26:30] = bytes([p.VLIM_ACTIVE, 6, p.HCA_RAMPING, 0x55])
        struct.pack_into("<6f", frame, 30, 0.5, 0.25, 0.125, 0.0625, 0.03125, 0.015625)
        struct.pack_into("<6f", frame, 54, 1.0, 2.0, 3.0, 4.0, 5.0, 6.0)
        frame[78] = sum(frame[2:78]) & 0xFF
        _, ev = p.FrameParser(p.LAYOUT_V6).feed(bytes(frame))
        d = ev[0]
        self.assertEqual(d, p.DiagFrame(987654, -0.5, 0.75, -10.0, 150.0, 160.5, p.VLIM_ACTIVE, 6,
                                        p.HCA_RAMPING, 0x55, (0.5, 0.25, 0.125, 0.0625, 0.03125, 0.015625),
                                        (1.0, 2.0, 3.0, 4.0, 5.0, 6.0)))
        self.assertEqual(p.pack_diag(d), bytes(frame))
        # DIAG is unknown before V5
        b, ev = p.FrameParser(p.LAYOUT_V4).feed(bytes(frame))
        self.assertEqual(ev, [])
        from diag_panel import pll_err_deg
        self.assertAlmostEqual(pll_err_deg(-0.5), -30.0)
        self.assertAlmostEqual(pll_err_deg(1.5), 90.0)   # clamped asin domain

    def test_stream_scaling(self):
        # mA -> A for currents, int16 theta -> degrees (-180 .. +180, wrapped)
        self.assertEqual(p.SIGNAL_SCALE["id"], 1e-3)
        self.assertAlmostEqual(16384 * p.SIGNAL_SCALE["theta"], 90.0)
        self.assertAlmostEqual(-32768 * p.SIGNAL_SCALE["theta"], -180.0)
        self.assertEqual(p.SIGNAL_NAMES, ("ia", "ib", "ic", "id", "iq", "id_ref", "iq_ref", "theta", "speed"))
        self.assertEqual(p.SIGNAL_SCALE["speed"], 0.25)      # rpm * 4 on the wire
        self.assertEqual(6001 * p.SIGNAL_SCALE["speed"], 1500.25)
        self.assertEqual(-10 * p.SIGNAL_SCALE["speed"], -2.5)
        self.assertEqual(32767 * p.SIGNAL_SCALE["speed"], 8191.75)
        self.assertEqual(p.SIGNAL_SCALE["iq_ref"], 1e-3)

    def test_status_v4_golden_offsets(self):
        # Hand-built V4 STATUS, one distinct value per new field, checked by
        # byte offset independently of pack_status().
        frame = bytearray(67)
        frame[0:2] = b"\xa5\x5b"
        struct.pack_into("<I", frame, 2, 4242)
        frame[6:10] = bytes([p.MOTOR_RUN, p.FAULT_OBSERVER_LOST, 1, p.CONTROL_FOC])
        struct.pack_into("<6f", frame, 10, 1000.0, 990.0, 20.0, 12.5, 7.25, 9.5)
        struct.pack_into("<4f", frame, 34, 2048.0, 2047.0, 2049.0, 1498.0)
        frame[50:54] = bytes([1, 3, 4, 0x77])       # angle_source, hca_state, foc_phase, prot_flags
        struct.pack_into("<3f", frame, 54, 987.5, -0.25, 9.75)   # speed_est, id, iq
        frame[66] = sum(frame[2:66]) & 0xFF
        _, ev = p.FrameParser(p.LAYOUT_V6).feed(bytes(frame))
        s = ev[0]
        self.assertTrue(s.is_v4)
        self.assertEqual((s.timestamp_ms, s.motor_state, s.fault_flags, s.stream_on, s.control_type),
                         (4242, p.MOTOR_RUN, 0x10, 1, p.CONTROL_FOC))
        self.assertEqual(s.offsets, (2048.0, 2047.0, 2049.0, 1498.0))
        self.assertEqual((s.angle_source, s.hca_state, s.foc_phase, s.prot_flags), (1, 3, 4, 0x77))
        self.assertEqual((s.speed_est_rpm, s.id_A, s.iq_A), (987.5, -0.25, 9.75))
        self.assertEqual(p.pack_status(s), bytes(frame))
        self.assertEqual(p.angle_source_name(s.angle_source), "Enkoderli")
        self.assertEqual(p.hca_state_name(s.hca_state), "active")
        self.assertEqual(p.foc_phase_name(s.foc_phase), "closed loop")
        self.assertEqual(p.hca_state_name(9), "unknown (9)")
        # legacy STATUS decodes with the V4 fields = None
        legacy = p.pack_status(s, p.LAYOUT_LEGACY)
        self.assertEqual(len(legacy), 51)
        _, ev = p.FrameParser(p.LAYOUT_LEGACY).feed(legacy)
        self.assertFalse(ev[0].is_v4)
        self.assertEqual(ev[0].speed_est_rpm, None)
        self.assertEqual(ev[0].offsets, s.offsets)

    def test_version_selects_layout(self):
        def old_stream(layout, seq):
            body = bytes([0xA5, 0x5A]) + seq.to_bytes(4, "little") + bytes(p.OLD_STREAM_SIZE[layout] - 7)
            return body + bytes([sum(body[2:]) & 0xFF])
        self.assertEqual([len(old_stream(x, 0)) for x in (p.LAYOUT_LEGACY, p.LAYOUT_V4, p.LAYOUT_V5)], [55, 103, 151])
        diag = p.pack_diag(p.DiagFrame(5, 0.0, 1.0, 0.0, 10.0, 10.0, 0, 6, 0, 0, (0.0,) * 6, (0.0,) * 6))
        v6 = p.pack_status(_status()) + _stream_frame(5) + diag
        # not identified yet: only ACK / IDENT decode
        parser = p.FrameParser()
        b, ev = parser.feed(v6 + p.pack_ack(p.CMD_PING, p.ACK_OK))
        self.assertIsNone(b)
        self.assertEqual(ev, [p.AckFrame(p.CMD_PING, p.ACK_OK)])
        self.assertIsNone(parser.version)
        # V6 IDENT switches the layout for the rest of the same buffer
        b, ev = parser.feed(p.pack_ident() + v6)
        self.assertEqual((parser.version, parser.layout), ("V6", p.LAYOUT_V6))
        self.assertEqual(b.seq.tolist(), [5])
        self.assertEqual([type(e).__name__ for e in ev], ["IdentFrame", "StatusFrame", "DiagFrame"])
        # older firmware: STATUS (and DIAG from V5) decoded, STREAM skipped as whole frames, no V6 frames
        for ident, layout, names in (("V1", p.LAYOUT_LEGACY, ["StatusFrame"]), ("V2", p.LAYOUT_LEGACY, ["StatusFrame"]),
                                     ("V3", p.LAYOUT_LEGACY, ["StatusFrame"]), ("V4", p.LAYOUT_V4, ["StatusFrame"]),
                                     ("V5", p.LAYOUT_V5, ["StatusFrame", "DiagFrame"])):
            parser = p.FrameParser()
            b, ev = parser.feed(p.pack_ident(f"HCA1001_3PH_{ident}") + old_stream(layout, 1)
                                + p.pack_status(_status(), layout) + old_stream(layout, 2)
                                + (diag if ident == "V5" else b"") + _stream_frame(9))
            self.assertEqual((parser.version, parser.layout), (ident, layout))
            self.assertIsNone(b)
            self.assertEqual(parser.old_stream_frames, 2)
            self.assertEqual([type(e).__name__ for e in ev], ["IdentFrame"] + names, ident)
            self.assertEqual(ev[1].is_v4, layout != p.LAYOUT_LEGACY)
        # a newer, unknown ident: nothing but ACK and IDENT, also after V6
        parser = p.FrameParser(p.LAYOUT_V6)
        b, ev = parser.feed(p.pack_ident("HCA1001_3PH_V9") + v6 + p.pack_ack(p.CMD_E_STOP, p.ACK_OK))
        self.assertEqual((parser.layout, parser.version, parser.ident), (None, None, "HCA1001_3PH_V9"))
        self.assertIsNone(b)
        self.assertEqual(ev, [p.IdentFrame("HCA1001_3PH_V9"), p.AckFrame(p.CMD_E_STOP, p.ACK_OK)])

    def test_roundtrip_all_types(self):
        st = _status()
        stream = _stream_frame(7)
        data = (stream + p.pack_status(st) + p.pack_ack(p.CMD_SET_SPEED, p.ACK_OK)
                + p.pack_ident() + _stream_frame(8))
        batch, events = p.FrameParser(p.LAYOUT_V6).feed(data)
        self.assertEqual(batch.seq.tolist(), [7, 8])
        self.assertEqual(len(events), 3)
        self.assertEqual(events[0], st)  # all status floats are exactly representable
        self.assertEqual(events[1], p.AckFrame(p.CMD_SET_SPEED, p.ACK_OK))
        self.assertEqual(events[2], p.IdentFrame(p.IDENT_STRING))
        for code in p.CMD_NAMES:
            for param in (0, 1, 70000) if code in p.U32_PARAM_CMDS else (0.0, 1000.0, -12.5, 20.0):
                c = p.parse_command(p.pack_command(code, param))
                self.assertEqual(c, p.CommandFrame(code, param))

    def test_resync_after_garbage(self):
        rng = random.Random(42)
        frames = [_stream_frame(i) for i in range(50)]
        pieces = []
        for i, f in enumerate(frames):
            # garbage including lone sync bytes and fake headers of each type
            g = bytes(rng.randrange(256) for _ in range(rng.randrange(0, 20)))
            g += rng.choice([b"", b"\xa5", b"\xa5\x5f", b"\xa5\x5f\xff\x01\x08", b"\xa5\x5b\x00", b"\xa5\x5c", b"\xa5\xff"])
            pieces.append(g + f)
            if i % 10 == 0:
                pieces.append(p.pack_status(_status(timestamp_ms=i)))
        blob = b"".join(pieces)
        for chunking in ("bytewise", "random", "whole"):
            parser = p.FrameParser(p.LAYOUT_V6)
            seqs, statuses = [], []
            pos = 0
            while pos < len(blob):
                step = {"bytewise": 1, "whole": len(blob), "random": rng.randrange(1, 300)}[chunking]
                b, ev = parser.feed(blob[pos:pos + step])
                pos += step
                if b is not None:
                    seqs += b.seq.tolist()
                statuses += [e for e in ev if isinstance(e, p.StatusFrame)]
            self.assertEqual(seqs, list(range(50)), chunking)
            self.assertEqual([s.timestamp_ms for s in statuses], [0, 10, 20, 30, 40], chunking)
            self.assertEqual(parser.dropped_frames, 0, chunking)

    def test_truncated_frame_then_resync(self):
        # bytes lost mid-frame: frame 1 is cut short, frame 2 must still parse
        data = _stream_frame(0) + _stream_frame(1)[:30] + _stream_frame(2) + _stream_frame(3)
        parser = p.FrameParser(p.LAYOUT_V6)
        b, _ = parser.feed(data)
        self.assertEqual(b.seq.tolist(), [0, 2, 3])
        self.assertEqual(parser.dropped_frames, 1)

    def test_checksum_rejection(self):
        good0, bad, good2 = _stream_frame(0), bytearray(_stream_frame(1)), _stream_frame(2)
        bad[20] ^= 0x10
        st_bad = bytearray(p.pack_status(_status()))
        st_bad[-1] ^= 0xFF
        ack_bad = bytearray(p.pack_ack(1, 0))
        ack_bad[3] = 7
        parser = p.FrameParser(p.LAYOUT_V6)
        b, ev = parser.feed(good0 + bytes(bad) + bytes(st_bad) + bytes(ack_bad) + good2)
        self.assertEqual(b.seq.tolist(), [0, 2])
        self.assertEqual(ev, [])
        self.assertGreaterEqual(parser.bad_checksum, 3)
        self.assertEqual(parser.dropped_frames, 1)  # seq 1 lost

    def test_unknown_sync1_ignored(self):
        cmd_echo = p.pack_command(p.CMD_PING)  # 0xC3 is host->device only
        b, ev = p.FrameParser(p.LAYOUT_V6).feed(cmd_echo + b"\xa5\x00\x01\x02" + _stream_frame(5))
        self.assertEqual(b.seq.tolist(), [5])
        self.assertEqual(ev, [])

    def test_seq_gap_counting(self):
        parser = p.FrameParser(p.LAYOUT_V6)
        parser.feed(b"".join(_stream_frame(s) for s in (0, 1, 2, 5, 6, 10)))
        self.assertEqual(parser.dropped_frames, 2 + 3)
        # uint32 wrap is not a gap
        parser = p.FrameParser(p.LAYOUT_V6)
        parser.feed(b"".join(_stream_frame(s) for s in (0xFFFFFFFE, 0xFFFFFFFF, 0, 1)))
        self.assertEqual(parser.dropped_frames, 0)
        # gap across the wrap
        parser.feed(_stream_frame(4))
        self.assertEqual(parser.dropped_frames, 2)
        # backwards jump (firmware reboot / seq reset) is a reset, not a drop
        parser.feed(_stream_frame(0) + _stream_frame(1))
        self.assertEqual(parser.dropped_frames, 2)
        self.assertEqual(parser.seq_resets, 1)
        # a stream restart with a forward jump (frames thrown away by STREAM_STOP) is not counted
        parser.feed(p.pack_ack(p.CMD_STREAM_START, p.ACK_OK) + _stream_frame(1000) + _stream_frame(1001))
        self.assertEqual(parser.dropped_frames, 2)

    def test_parser_throughput(self):
        seconds = 10
        blob = b"".join(_stream_frame(i) for i in range(int(seconds * p.STREAM_FRAME_RATE_HZ)))
        parser = p.FrameParser(p.LAYOUT_V6)
        t = time.perf_counter()
        for i in range(0, len(blob), 4096):
            parser.feed(blob[i:i + 4096])
        dt = time.perf_counter() - t
        self.assertEqual(parser.stream_frames, int(seconds * p.STREAM_FRAME_RATE_HZ))
        print(f"\n    parser: {seconds} s of stream in {dt * 1000:.0f} ms ({seconds / dt:.0f}x real time)", end=" ")
        self.assertLess(dt, seconds / 10, "parser must be >10x faster than real time")


class StorageTests(unittest.TestCase):
    def _random_batch(self, rng, state, n):
        """n frames with random counts, masks, losses and window changes."""
        frames = []
        for _ in range(n):
            if rng.random() < 0.1:
                state["seq"] += 3                      # lost frames
                state["tick"] += 24
            if rng.random() < 0.1:
                state["window"] += 1
                state["tick"] += rng.randrange(0, 500)
            count = rng.choice((8, 8, 8, 5))
            mask = rng.choice((0x1FF, 0x00B))
            frames.append(_stream_frame(state["seq"], rng.randrange(1000), state["tick"], state["window"], count, mask))
            state["seq"] += 1
            state["tick"] += count
        return _batch(*frames)

    def test_live_ring_wrap(self):
        rng = random.Random(3)
        state = dict(seq=0, tick=100, window=1)
        ring, store = LiveRing(500), SessionStore(cap_samples=100_000)
        total = 0
        for n in (3, 40, 1, 100, 7, 25):              # 100 frames: more than the capacity at once
            b = self._random_batch(rng, state, n)
            ring.append(b)
            store.append(b)
            total += len(b.samples)
            cap = store.snapshot()
            for k in (1, 77, 500, 9999):
                v = ring.last(k)
                m = min(k, total, 500)
                self.assertEqual(len(v.tick), m)
                np.testing.assert_array_equal(v.samples, cap.samples[total - m:total])
                np.testing.assert_array_equal(v.mask, np.repeat(cap.mask, cap.count)[-m:])
                np.testing.assert_array_equal(v.piece, np.repeat(cap.piece, cap.count)[-m:])
                self.assertTrue(np.all(np.diff(v.tick) >= 1))
                inside = v.piece[1:] == v.piece[:-1]
                self.assertTrue(np.all(np.diff(v.tick)[inside] == 1))
        self.assertEqual(ring.total, total)

    def test_pieces(self):
        # split at: a lost frame, a new window without a pause, a tick jump; not at batch borders
        frames = [_stream_frame(0), _stream_frame(1), _stream_frame(3), _stream_frame(4, window=2),
                  _stream_frame(5, window=2), _stream_frame(6, window=2, tick=1000)]
        want = [1, 1, 2, 3, 3, 4]
        tr = PieceTracker()
        self.assertEqual(tr.feed(_batch(*frames))[1].tolist(), want)
        tr = PieceTracker()
        self.assertEqual([int(tr.feed(_batch(f))[1][0]) for f in frames], want)
        self.assertEqual([a.tolist() for a in pieces(np.array([1, 1, 2, 5, 5]))], [[0, 2, 3], [2, 3, 5]])
        # tick wraps (gap-free), also exactly at a frame border and inside a frame
        for start in (2 ** 32 - 16, 2 ** 32 - 12):
            tr = PieceTracker()
            tick, piece = tr.feed(_batch(*[_stream_frame(k, tick=(start + 8 * k) % 2 ** 32) for k in range(4)]))
            self.assertEqual(tick.tolist(), [start + 8 * k for k in range(4)])
            self.assertEqual(piece.tolist(), [1] * 4)
        # device reset: tick starts again, extended ticks still grow
        tr = PieceTracker()
        tr.feed(_batch(_stream_frame(500, tick=70000)))
        tick, piece = tr.feed(_batch(_stream_frame(0, tick=50)))
        self.assertEqual((int(tick[0]), int(piece[0])), (2 ** 32 + 50, 2))

    def test_gap_free(self):
        ring = LiveRing(1000)
        ring.append(_batch(*[_stream_frame(k, base=k) for k in range(10)],                       # 80 samples
                           *[_stream_frame(k, base=k, window=2, mask=0x3) for k in range(10, 14)]))  # 32
        self.assertEqual(ring.gap_free(0, 32).tolist(), [100 * i + k for k in range(10, 14) for i in range(8)])
        self.assertEqual(len(ring.gap_free(0, 50)), 50)            # newest piece too short: the one before
        self.assertEqual(ring.gap_free(0, 50)[-1], 700 + 9)
        self.assertEqual(len(ring.gap_free(0, 500)), 80)           # longest, not joined
        self.assertEqual(len(ring.gap_free(8, 20)), 20)            # speed: only in the first piece
        self.assertEqual(ring.gap_free(8, 20)[-1], 700 + 9 + 8)
        ring.clear()
        ring.append(_batch(_stream_frame(0, mask=0x3)))
        self.assertEqual(len(ring.gap_free(8, 20)), 0)             # not selected: missing, not zeros

    def test_session_cap(self):
        st = SessionStore(cap_samples=8 * 5)
        self.assertEqual(st.append(_batch(*[_stream_frame(k) for k in range(3)])), 3)
        self.assertEqual(st.append(_batch(*[_stream_frame(k, base=5) for k in range(3, 6)])), 2)   # room for 2
        self.assertTrue(st.full)
        self.assertEqual(st.append(_batch(_stream_frame(6))), 0)
        cap = st.snapshot()
        self.assertEqual(cap.seq.tolist(), [0, 1, 2, 3, 4])
        self.assertEqual((cap.n_samples, cap.part(1, 3).n_samples), (40, 16))
        self.assertEqual(int(cap.samples[39, 0]), 705)
        st.clear()
        self.assertEqual((st.n_samples, st.full, st.mask), (0, False, 0))

    def test_minmax_keeps_peaks(self):
        y = np.zeros(100_000)
        y[12345] = 5.0
        y[77777] = -3.0
        i = minmax_indices(y, 1000)
        self.assertLessEqual(len(i), 1000)
        self.assertEqual((y[i].max(), y[i].min()), (5.0, -3.0))
        self.assertTrue(np.all(np.diff(i) >= 0))

    @staticmethod
    def _csv(names, *frames):
        st = SessionStore(cap_samples=10_000)
        st.append(_batch(*frames))
        with tempfile.TemporaryDirectory() as d:
            path = os.path.join(d, "x.csv")
            n = write_csv(path, st.snapshot(), names)
            with open(path) as f:
                lines = f.read().splitlines()
        assert len(lines) == n + 1
        return lines

    def test_csv_gaps_and_columns(self):
        fs = p.SAMPLE_RATE_HZ
        lines = self._csv(p.SIGNAL_NAMES,
                          _stream_frame(10, tick=5000, window=7, mask=0x5),
                          _stream_frame(12, tick=5016, window=7, mask=0x5),              # seq 11 lost
                          _stream_frame(13, tick=9000, window=8, mask=0x5, count=3))     # next window
        self.assertEqual(lines[0], "seq,window,piece,tick,t_s,Ia_A,Ic_A")                # only what was sent
        self.assertEqual(len(lines), 1 + 19)
        self.assertEqual(lines[1], "10,7,1,5000,0.000000,0.000,0.002")
        self.assertEqual(lines[8], f"10,7,1,5007,{7 / fs:.6f},0.700,0.702")
        self.assertEqual(lines[9], f"12,7,2,5016,{16 / fs:.6f},0.000,0.002")             # time keeps the hole
        self.assertEqual(lines[17], f"13,8,3,9000,{4000 / fs:.6f},0.000,0.002")

    def test_csv_missing_signal_is_empty(self):
        lines = self._csv(("ia", "speed", "theta"), _stream_frame(0, mask=0x001), _stream_frame(1, mask=0x101))
        self.assertEqual(lines[0], "seq,window,piece,tick,t_s,Ia_A,Speed_rpm")           # theta never sent
        self.assertEqual(lines[1].split(",")[5:], ["0.000", ""])
        self.assertEqual(lines[9].split(",")[5:], ["0.000", "2.00"])

    def test_csv_scaling(self):
        x = np.zeros((8, 9), dtype=np.int16)
        x[:, 3], x[:, 4], x[:, 5], x[:, 6] = -250, 9750, -500, 3250
        x[:, 7] = [0, 16384, -16384, -32768, 32767, 182, 1, -1]
        x[:, 8] = [6001, -10, 1, 0, 4000, -4000, 32767, -32768]
        lines = self._csv(("id", "iq", "id_ref", "iq_ref", "theta", "speed"), p.pack_stream(5, x))
        self.assertEqual(lines[0], "seq,window,piece,tick,t_s,Id_A,Iq_A,Id_ref_A,Iq_ref_A,Theta_deg,Speed_rpm")
        self.assertEqual(lines[1], "5,1,1,0,0.000000,-0.250,9.750,-0.500,3.250,0.0000,1500.25")
        self.assertEqual([l.split(",")[-2] for l in lines[2:6]], ["90.0000", "-90.0000", "-180.0000", "179.9945"])
        self.assertEqual([l.split(",")[-1] for l in lines[2:9]],
                         ["-2.50", "0.25", "0.00", "1000.00", "-1000.00", "8191.75", "-8192.00"])


class FftTests(unittest.TestCase):
    def test_harmonic_summary(self):
        fs, n = p.SAMPLE_RATE_HZ, int(p.SAMPLE_RATE_HZ)
        t = np.arange(n) / fs
        f1 = 1000 * 4 / 60  # 66.67 Hz, deliberately between bins
        rng = np.random.default_rng(0)
        # (order, % of fundamental); 23rd checks a high order still lands in its search window
        harmonics = {5: 6.0, 7: 3.0, 11: 1.0, 13: 1.0, 23: 1.0}
        x = 0.2 + 10 * np.sin(2 * np.pi * f1 * t) + rng.normal(0, 0.02, n)
        for h, pct in harmonics.items():
            x += pct / 10 * np.sin(2 * np.pi * h * f1 * t + h)
        freqs, amp = FFTWindow.amplitude_spectrum(x)
        self.assertAlmostEqual(freqs[1], fs / n, places=9)   # ~1 Hz bins
        self.assertAlmostEqual(amp[0], 0.2, places=2)           # DC bin visible and calibrated
        dc, f1_est, a1, harm, thd = FFTWindow.harmonic_summary(freqs, amp)
        self.assertAlmostEqual(f1_est, f1, delta=0.1)           # sub-bin estimate, not 67.00
        self.assertAlmostEqual(a1, 10.0, delta=0.1)
        for h in (5, 7, 11, 13):
            self.assertAlmostEqual(harm[h], harmonics[h], delta=0.1, msg=f"H{h}")
        self.assertAlmostEqual(thd, math.sqrt(sum(v * v for v in harmonics.values())), delta=0.15)


# ------------------------------------------------------------------ e2e
class _Sim:
    def __init__(self, *args):
        self.proc = subprocess.Popen(
            [sys.executable, "-B", os.path.join(HERE, "sim_device.py"), "--quiet", *args],
            stdout=subprocess.PIPE, text=True,
        )
        self.path = self.proc.stdout.readline().strip()
        if not self.path.startswith("/dev/"):
            raise RuntimeError(f"sim did not print a pty path: {self.path!r}")

    def close(self):
        self.proc.terminate()
        self.proc.wait(5)
        self.proc.stdout.close()


class _RawLink:
    """Direct pyserial link to a sim, no SerialWorker (so no automatic heartbeat)."""

    def __init__(self, *sim_args):
        import serial
        self.sim = _Sim(*sim_args)
        self.ser = serial.Serial(self.sim.path, 8_000_000, timeout=0.01)
        self.ser.reset_input_buffer()
        self.parser = p.FrameParser(p.LAYOUT_V6)
        self.statuses, self.acks, self.diags = [], [], []
        self.cfgs, self.timings, self.batches = [], [], []

    def send(self, cmd, param=0.0):
        self.ser.write(p.pack_command(cmd, param))
        return time.monotonic()

    def pump(self, seconds, until=None):
        t_end = time.monotonic() + seconds
        while time.monotonic() < t_end:
            b, ev = self.parser.feed(self.ser.read(self.ser.in_waiting or 1))
            if b is not None:
                self.batches.append(b)
            for e in ev:
                if isinstance(e, p.StatusFrame):
                    self.statuses.append(e)
                elif isinstance(e, p.DiagFrame):
                    self.diags.append(e)
                elif isinstance(e, p.StreamCfgFrame):
                    self.cfgs.append(e)
                elif isinstance(e, p.TimingFrame):
                    self.timings.append(e)
                else:
                    self.acks.append(e)
            if until is not None and until():
                return True
        return False

    def state(self):
        return self.statuses[-1].motor_state if self.statuses else None

    def close(self):
        self.ser.close()
        self.sim.close()


class SimRawTests(unittest.TestCase):
    """sim_device.py on its own: BAD_FRAME / unknown command handling,
    HEARTBEAT, the 1 s link watchdog and the CSS-boot flag."""

    def test_heartbeat_ack(self):
        link = _RawLink()
        try:
            link.send(p.CMD_HEARTBEAT)
            self.assertTrue(link.pump(1.0, until=lambda: link.acks))
            self.assertEqual(link.acks, [p.AckFrame(p.CMD_HEARTBEAT, p.ACK_OK)])
        finally:
            link.close()

    def test_watchdog_trips_when_heartbeats_stop(self):
        link = _RawLink()
        try:
            for cmd, param in ((p.CMD_SET_SPEED, 60.0), (p.CMD_SET_RAMP, 200.0), (p.CMD_MOTOR_START, 0.0)):
                link.send(cmd, param)
            self.assertTrue(link.pump(1.0, until=lambda: link.state() == p.MOTOR_ALIGN))
            # heartbeats keep it alive for 1.5 s (> watchdog period)
            t_end = time.monotonic() + 1.5
            while time.monotonic() < t_end:
                last_cmd = link.send(p.CMD_HEARTBEAT)
                link.pump(0.2)
            self.assertNotIn(p.MOTOR_FAULT, [s.motor_state for s in link.statuses])
            # stop heartbeating: must trip ~1 s after the last valid command
            self.assertTrue(link.pump(2.0, until=lambda: link.state() == p.MOTOR_FAULT))
            trip = time.monotonic() - last_cmd
            print(f"\n    watchdog: FAULT seen {trip * 1000:.0f} ms after the last heartbeat", end=" ")
            self.assertGreater(trip, 0.95)
            self.assertLess(trip, 1.5)
            st = link.statuses[-1]
            self.assertEqual(st.fault_flags, p.FAULT_LINK_LOST)
            self.assertEqual(st.speed_applied_rpm, 0.0)
            self.assertEqual(st.v_amp, 0.0)
            # recovery
            link.acks.clear()
            link.send(p.CMD_CLEAR_FAULT)
            self.assertTrue(link.pump(1.0, until=lambda: link.state() == p.MOTOR_STOPPED))
            self.assertEqual(link.statuses[-1].fault_flags, 0)
            self.assertIn(p.AckFrame(p.CMD_CLEAR_FAULT, p.ACK_OK), link.acks)
        finally:
            link.close()

    def test_no_watchdog_trip_while_stopped(self):
        link = _RawLink()
        try:
            link.pump(2.0)   # no commands at all
            self.assertGreaterEqual(len(link.statuses), 15)
            self.assertTrue(all(s.motor_state == p.MOTOR_STOPPED and s.fault_flags == 0
                                for s in link.statuses))
        finally:
            link.close()

    def test_control_type_flag(self):
        for args, expected in (((), p.CONTROL_OPEN_LOOP_VF), (("--control-type", "1"), p.CONTROL_FOC)):
            link = _RawLink(*args)
            try:
                self.assertTrue(link.pump(1.0, until=lambda: link.statuses))
                self.assertEqual(link.statuses[-1].control_type, expected, args)
            finally:
                link.close()

    def test_foc_commands_raw(self):
        link = _RawLink("--control-type", "1")
        try:
            link.send(p.CMD_SET_ANGLE_SOURCE, 1.0)
            link.send(p.CMD_SET_ANGLE_SOURCE, 0.0)
            link.send(p.CMD_SET_HCA, 1.0)
            self.assertTrue(link.pump(1.0, until=lambda: len(link.acks) >= 3))
            self.assertEqual(link.acks, [p.AckFrame(p.CMD_SET_ANGLE_SOURCE, p.ACK_REJECTED),
                                         p.AckFrame(p.CMD_SET_ANGLE_SOURCE, p.ACK_OK),
                                         p.AckFrame(p.CMD_SET_HCA, p.ACK_OK)])
            self.assertTrue(link.pump(1.0, until=lambda: link.statuses
                                      and link.statuses[-1].hca_state == p.HCA_WAITING))
            st = link.statuses[-1]
            self.assertEqual(len(p.pack_status(st)), 67)
            self.assertEqual((st.control_type, st.angle_source), (p.CONTROL_FOC, p.ANGLE_ENCODERLESS))
        finally:
            link.close()
        # open-loop firmware rejects both FOC commands
        link = _RawLink()
        try:
            link.send(p.CMD_SET_ANGLE_SOURCE, 0.0)
            link.send(p.CMD_SET_HCA, 1.0)
            self.assertTrue(link.pump(1.0, until=lambda: len(link.acks) >= 2))
            self.assertEqual(link.acks, [p.AckFrame(p.CMD_SET_ANGLE_SOURCE, p.ACK_REJECTED),
                                         p.AckFrame(p.CMD_SET_HCA, p.ACK_REJECTED)])
        finally:
            link.close()

    def test_oc_trip_toggle_raw(self):
        # Accepted in both control types and while the motor runs; reported
        # in STATUS.prot_flags bit0 (1 = trip disabled).
        for args in ((), ("--control-type", "1")):
            link = _RawLink(*args)
            try:
                self.assertTrue(link.pump(1.0, until=lambda: link.statuses))
                self.assertEqual(link.statuses[-1].prot_flags, 0, args)   # enabled at boot
                for cmd, param in ((p.CMD_SET_SPEED, 300.0), (p.CMD_SET_RAMP, 3000.0), (p.CMD_MOTOR_START, 0.0)):
                    link.send(cmd, param)
                self.assertTrue(link.pump(1.0, until=lambda: link.state() == p.MOTOR_ALIGN
                                          and len(link.acks) >= 3), args)
                link.acks.clear()
                link.send(p.CMD_SET_OC_TRIP, 0.0)
                self.assertTrue(link.pump(1.0, until=lambda: link.statuses[-1].prot_flags == 1), args)
                self.assertEqual(link.acks[0], p.AckFrame(p.CMD_SET_OC_TRIP, p.ACK_OK), args)
                self.assertTrue(link.statuses[-1].oc_trip_disabled)
                self.assertIn(link.state(), (p.MOTOR_ALIGN, p.MOTOR_RAMP, p.MOTOR_RUN), args)
                link.send(p.CMD_SET_OC_TRIP, 1.0)
                self.assertTrue(link.pump(1.0, until=lambda: link.statuses[-1].prot_flags == 0), args)
                link.send(p.CMD_SET_OC_TRIP, 0.5)
                link.send(p.CMD_E_STOP)
                self.assertTrue(link.pump(1.0, until=lambda: len(link.acks) >= 4), args)
                self.assertEqual(link.acks, [p.AckFrame(p.CMD_SET_OC_TRIP, p.ACK_OK),
                                             p.AckFrame(p.CMD_SET_OC_TRIP, p.ACK_OK),
                                             p.AckFrame(p.CMD_SET_OC_TRIP, p.ACK_REJECTED),
                                             p.AckFrame(p.CMD_E_STOP, p.ACK_OK)], args)
            finally:
                link.close()
        # legacy firmware does not know the command
        link = _RawLink("--ident", "V3")
        link.parser = p.FrameParser(p.LAYOUT_LEGACY)
        try:
            link.send(p.CMD_SET_OC_TRIP, 0.0)
            self.assertTrue(link.pump(1.0, until=lambda: link.acks))
            self.assertEqual(link.acks, [p.AckFrame(p.CMD_SET_OC_TRIP, p.ACK_BAD_FRAME)])
        finally:
            link.close()

    def test_oc_trip_off_gates_injected_overcurrent(self):
        link = _RawLink("--fault-after", "0.1")
        try:
            link.send(p.CMD_SET_OC_TRIP, 0.0)
            for cmd, param in ((p.CMD_SET_SPEED, 30.0), (p.CMD_SET_RAMP, 1000.0), (p.CMD_MOTOR_START, 0.0)):
                link.send(cmd, param)
            t_end = time.monotonic() + 3.0
            while time.monotonic() < t_end:
                link.send(p.CMD_HEARTBEAT)
                link.pump(0.2)
            self.assertEqual(link.state(), p.MOTOR_RUN)
            self.assertEqual(link.statuses[-1].fault_flags, 0)
            # trip back on: the (still present) overcurrent trips at once
            link.send(p.CMD_SET_OC_TRIP, 1.0)
            self.assertTrue(link.pump(1.0, until=lambda: link.state() == p.MOTOR_FAULT))
            self.assertEqual(link.statuses[-1].fault_flags, p.FAULT_OVERCURRENT)
        finally:
            link.close()

    def test_observer_lost_flag(self):
        link = _RawLink("--control-type", "1", "--observer-lost-after", "0.2")
        try:
            for cmd, param in ((p.CMD_SET_SPEED, 300.0), (p.CMD_SET_RAMP, 3000.0), (p.CMD_MOTOR_START, 0.0)):
                link.send(cmd, param)
            t_end = time.monotonic() + 3.0
            while time.monotonic() < t_end and link.state() != p.MOTOR_FAULT:
                link.send(p.CMD_HEARTBEAT)
                link.pump(0.2)
            st = link.statuses[-1]
            self.assertEqual(st.motor_state, p.MOTOR_FAULT)
            self.assertEqual(st.fault_flags, p.FAULT_OBSERVER_LOST)
            self.assertEqual(p.decode_fault_flags(st.fault_flags), "OBSERVER LOST (sensorless angle invalid)")
        finally:
            link.close()

    def test_css_boot_flag(self):
        link = _RawLink("--css-boot")
        try:
            self.assertTrue(link.pump(1.0, until=lambda: link.statuses))
            st = link.statuses[-1]
            self.assertEqual(st.motor_state, p.MOTOR_FAULT)
            self.assertEqual(st.fault_flags, p.FAULT_CLOCK)
            self.assertEqual(p.decode_fault_flags(st.fault_flags), "CLOCK FAILURE (CSS) - board was reset")
            link.send(p.CMD_MOTOR_START)
            link.send(p.CMD_CLEAR_FAULT)
            self.assertTrue(link.pump(1.0, until=lambda: link.state() == p.MOTOR_STOPPED))
            self.assertEqual(link.acks, [p.AckFrame(p.CMD_MOTOR_START, p.ACK_REJECTED),
                                         p.AckFrame(p.CMD_CLEAR_FAULT, p.ACK_OK)])
            self.assertEqual(link.statuses[-1].fault_flags, 0)
        finally:
            link.close()

    def test_bad_frame_and_unknown_cmd(self):
        import serial
        sim = _Sim()
        try:
            ser = serial.Serial(sim.path, 8_000_000, timeout=0.01)
            ser.reset_input_buffer()
            bad = bytearray(p.pack_command(p.CMD_PING))
            bad[-1] ^= 0x55
            ser.write(bytes(bad) + p.pack_command(0x7F) + p.pack_command(p.CMD_PING))
            parser, events, t0 = p.FrameParser(p.LAYOUT_V6), [], time.time()
            while time.time() - t0 < 1.0 and len([e for e in events if isinstance(e, (p.AckFrame, p.IdentFrame))]) < 4:
                _, ev = parser.feed(ser.read(ser.in_waiting or 1))
                events += ev
            ser.close()
        finally:
            sim.close()
        replies = [e for e in events if isinstance(e, (p.AckFrame, p.IdentFrame))]
        self.assertEqual(replies, [
            p.AckFrame(p.CMD_PING, p.ACK_BAD_FRAME),
            p.AckFrame(0x7F, p.ACK_BAD_FRAME),
            p.AckFrame(p.CMD_PING, p.ACK_OK),
            p.IdentFrame(p.IDENT_STRING),
        ])


class _WorkerHarness(unittest.TestCase):
    """serial_worker.SerialWorker <-> sim_device.py over a pty (no tests here)."""
    SIM_ARGS = ("--free-run",)

    @classmethod
    def setUpClass(cls):
        cls.app = _qapp()

    def setUp(self):
        from serial_worker import SerialWorker
        self.sim = _Sim(*self.SIM_ARGS)
        self.worker = SerialWorker(self.sim.path)
        self.errors = []
        self.worker.error.connect(self.errors.append)
        self.worker.start()
        self.results, self.statuses, self.idents, self.diags = [], [], [], []
        self.cfgs, self.config_results, self.timings = [], [], []
        self.n_samples = 0
        self.chunks = []
        self.batches = []
        self._pump(0.3)

    def tearDown(self):
        self.worker.stop()
        self.worker.wait(3000)
        self.sim.close()
        self.assertEqual(self.errors, [])

    def _pump(self, seconds, until=None):
        from serial_worker import CommandResult, ConfigResult
        t_end = time.monotonic() + seconds
        while time.monotonic() < t_end:
            self.app.processEvents()
            for ev in self.worker.drain_events():
                if isinstance(ev, p.StatusFrame):
                    self.statuses.append(ev)
                elif isinstance(ev, CommandResult):
                    self.results.append(ev)
                elif isinstance(ev, p.IdentFrame):
                    self.idents.append(ev.ident)
                elif isinstance(ev, p.DiagFrame):
                    self.diags.append(ev)
                elif isinstance(ev, p.StreamCfgFrame):
                    self.cfgs.append(ev)
                elif isinstance(ev, ConfigResult):
                    self.config_results.append(ev)
                elif isinstance(ev, p.TimingFrame):
                    self.timings.append(ev)
            b = self.worker.drain_stream()
            if b is not None:
                self.batches.append(b)
                self.chunks.append(b.samples)
                self.n_samples += len(b.samples)
            if until is not None and until():
                return True
            time.sleep(0.05)   # same cadence as the GUI timer
        return False

    def _outcomes(self):
        return [(p.cmd_name(r.cmd), r.outcome) for r in self.results]

    def _wait_state(self, state, timeout):
        return self._pump(timeout, until=lambda: self.statuses and self.statuses[-1].motor_state == state)

    def _wait_status(self, pred, timeout):
        return self._pump(timeout, until=lambda: self.statuses and pred(self.statuses[-1]))

    def _configure(self, cfg, timeout=2.0, **kw):
        """Settings transaction; returns the outcome."""
        n = len(self.config_results)
        token = self.worker.request_stream_config(cfg, **kw)
        self._pump(timeout, until=lambda: len(self.config_results) > n)
        self.assertEqual([r.token for r in self.config_results[n:]], [token])
        return self.config_results[-1].outcome

    def _result(self, cmd, timeout=1.0):
        """Wait for and pop the first CommandResult for `cmd`."""
        def find():
            return next((r for r in self.results if r.cmd == cmd), None)
        self._pump(timeout, until=lambda: find() is not None)
        r = find()
        if r is not None:
            self.results.remove(r)
        return r


class WorkerEndToEndTests(_WorkerHarness):
    """Open-loop / free-running sim: stream, status, ACKs, state machine."""

    def test_stream_status_ping(self):
        w = self.worker
        self.assertEqual(self._configure(p.StreamConfig(p.SIG_ALL)), "APPLIED")
        w.ping()
        w.start_streaming()
        self._pump(0.2)
        self.chunks.clear()
        self.n_samples = 0
        t0 = time.monotonic()
        n_status0 = len(self.statuses)
        self._pump(3.0)
        dt = time.monotonic() - t0
        w.stop_streaming()
        self._pump(0.3)

        frames_per_s = self.n_samples / 8 / dt
        print(f"\n    e2e: {self.n_samples / 8:.0f} frames in {dt:.2f} s = {frames_per_s:.0f} frames/s, "
              f"dropped={w.parser.dropped_frames}, bad_checksum={w.parser.bad_checksum}, "
              f"status={len(self.statuses) - n_status0}", end=" ")
        self.assertIn(("PING", "OK"), self._outcomes())
        self.assertIn(("STREAM_START", "OK"), self._outcomes())
        self.assertIn(("STREAM_STOP", "OK"), self._outcomes())
        # auto-identification by the worker + the explicit PING above
        self.assertGreaterEqual(len(self.idents), 1)
        self.assertEqual(set(self.idents), {p.IDENT_STRING})
        self.assertEqual(w.parser.version, "V6")
        self.assertTrue(self.statuses[-1].is_v4)
        self.assertEqual(self.statuses[-1].control_type, p.CONTROL_OPEN_LOOP_VF)
        self.assertEqual(self.statuses[-1].foc_phase, p.FOC_NA)
        # internal identification PINGs never show up as command results
        self.assertEqual(self._outcomes().count(("PING", "OK")), 1)
        self.assertAlmostEqual(frames_per_s, p.STREAM_FRAME_RATE_HZ, delta=0.1 * p.STREAM_FRAME_RATE_HZ)
        self.assertEqual(w.parser.dropped_frames, 0)
        self.assertEqual(w.parser.bad_checksum, 0)
        self.assertGreaterEqual(len(self.statuses) - n_status0, 25)
        self.assertEqual(self.statuses[-1].stream_on, 0)

        # channel order + mA->A scaling, end to end through the sim
        n1s = int(p.SAMPLE_RATE_HZ)
        x = np.concatenate(self.chunks)[:n1s].astype(float) * p.CURRENT_LSB_A
        self.assertEqual(len(x), n1s)
        res = {}
        for ph in range(3):
            freqs, amp = FFTWindow.amplitude_spectrum(x[:, ph])
            res[ph] = FFTWindow.harmonic_summary(freqs, amp)
        for ph in range(3):
            dc, f1, a1, harm, _ = res[ph]
            self.assertAlmostEqual(f1, 66.7, delta=1.0)
            self.assertAlmostEqual(a1, 10.0, delta=0.2)
            self.assertAlmostEqual(harm[5], 6.0, delta=0.3)
        self.assertAlmostEqual(res[1][0], 0.15, delta=0.03)    # DC only on Ib
        self.assertLess(abs(res[0][0]), 0.03)
        self.assertLess(abs(res[2][0]), 0.03)
        t = np.arange(n1s) / p.SAMPLE_RATE_HZ
        ph_angle = [np.angle(np.sum(x[:, k] * np.exp(-2j * np.pi * (1000 * 4 / 60) * t))) for k in range(3)]
        lag_b = math.degrees(ph_angle[0] - ph_angle[1]) % 360
        lag_c = math.degrees(ph_angle[0] - ph_angle[2]) % 360
        self.assertAlmostEqual(lag_b, 120, delta=3)    # Ib lags Ia by 120 deg
        self.assertAlmostEqual(lag_c, 240, delta=3)

        # id / iq / theta decode + scaling: theta advances at the 66.7 Hz
        # electrical frequency, and the streamed id/iq equal the Park
        # transform of the streamed Ia/Ib with the streamed theta (sim
        # convention, see sim_device.py) to within int16 rounding.
        raw = np.concatenate(self.chunks)[:n1s]
        theta = raw[:, p.SIGNAL_NAMES.index("theta")].astype(float) * p.SIGNAL_SCALE["theta"]   # deg
        unwrapped = np.unwrap(np.radians(theta))
        f_theta = (unwrapped[-1] - unwrapped[0]) / (2 * np.pi) / ((n1s - 1) / p.SAMPLE_RATE_HZ)
        self.assertAlmostEqual(f_theta, 1000 * 4 / 60, delta=0.05)
        self.assertTrue(np.all((theta >= -180.0) & (theta < 180.0)))
        th = np.radians(theta)
        i_alpha = x[:, 0]
        i_beta = (x[:, 0] + 2 * x[:, 1]) / math.sqrt(3)
        id_calc = i_alpha * np.cos(th) + i_beta * np.sin(th)
        iq_calc = -i_alpha * np.sin(th) + i_beta * np.cos(th)
        id_s = raw[:, 3] * p.SIGNAL_SCALE["id"]
        iq_s = raw[:, 4] * p.SIGNAL_SCALE["iq"]
        self.assertLess(np.max(np.abs(id_calc - id_s)), 0.003)
        self.assertLess(np.max(np.abs(iq_calc - iq_s)), 0.003)
        self.assertAlmostEqual(float(iq_s.mean()), 10.0, delta=0.1)      # free-run: pure iq
        # references and the speed channel (0.25 rpm units)
        self.assertEqual(set(raw[:, p.SIGNAL_NAMES.index("id_ref")].tolist()), {0})
        self.assertEqual(set(raw[:, p.SIGNAL_NAMES.index("iq_ref")].tolist()), {10000})
        speed = raw[:, p.SIGNAL_NAMES.index("speed")] * p.SIGNAL_SCALE["speed"]
        self.assertAlmostEqual(float(speed.mean()), 1000.0, delta=0.5)
        self.assertLess(abs(float(id_s.mean())), 0.1)
        print(f"\n    e2e: theta {f_theta:.3f} Hz, iq mean {iq_s.mean():.3f} A, id mean {id_s.mean():+.3f} A, "
              f"Park mismatch {max(np.max(np.abs(id_calc - id_s)), np.max(np.abs(iq_calc - iq_s))) * 1000:.2f} mA",
              end=" ")

    def test_heartbeat_keeps_watchdog_alive(self):
        from serial_worker import CommandResult
        w = self.worker
        hb0 = w.hb_acked_ok
        w.start_motor(60.0, 200.0)
        self.assertTrue(self._wait_state(p.MOTOR_ALIGN, 1.0))
        t0 = time.monotonic()
        self._pump(3.5)     # ALIGN 2 s -> RAMP -> RUN; no other commands sent meanwhile
        dt = time.monotonic() - t0
        hb = w.hb_acked_ok - hb0
        print(f"\n    heartbeat: {hb} OK ACKs in {dt:.1f} s, motor states seen: "
              f"{sorted({p.motor_state_name(s.motor_state) for s in self.statuses})}", end=" ")
        self.assertNotIn(p.MOTOR_FAULT, [s.motor_state for s in self.statuses])
        self.assertEqual(self.statuses[-1].motor_state, p.MOTOR_RUN)
        self.assertEqual(self.statuses[-1].fault_flags, 0)
        self.assertGreaterEqual(hb, int(dt / p.HEARTBEAT_PERIOD_S) - 2)
        self.assertEqual(w.hb_acked_bad, 0)
        self.assertLess(time.monotonic() - w.hb_last_ack_time, 0.5)
        # heartbeat ACKs are counted, never reported as command results
        self.assertFalse([r for r in self.results
                          if isinstance(r, CommandResult) and r.cmd == p.CMD_HEARTBEAT])
        w.e_stop()
        self.assertTrue(self._wait_state(p.MOTOR_STOPPED, 0.5))

    def test_motor_state_machine_and_acks(self):
        w = self.worker
        w.start_motor(60.0, 200.0)   # ALIGN 2 s, then 0.3 s ramp
        self.assertTrue(self._wait_state(p.MOTOR_ALIGN, 1.0))
        self.assertEqual(self._outcomes()[-3:],
                         [("SET_SPEED", "OK"), ("SET_RAMP", "OK"), ("MOTOR_START", "OK")])
        self.assertEqual(self.statuses[-1].speed_ref_rpm, 60.0)
        self.assertEqual(self.statuses[-1].ramp_rpm_per_s, 200.0)

        # rejected while running
        self.results.clear()
        w.start_motor(60.0, 200.0)
        w.send_command(p.CMD_RECAL)
        self._pump(1.0, until=lambda: len(self.results) >= 4)
        self.assertEqual(self._outcomes(), [("SET_SPEED", "OK"), ("SET_RAMP", "OK"),
                                            ("MOTOR_START", "REJECTED"), ("RECAL", "REJECTED")])

        self.assertTrue(self._wait_state(p.MOTOR_RUN, 3.5), "ALIGN -> RAMP -> RUN")
        self.assertIn(p.MOTOR_RAMP, [s.motor_state for s in self.statuses])
        self.assertAlmostEqual(self.statuses[-1].speed_applied_rpm, 60.0)
        self.assertGreater(self.statuses[-1].v_amp, 0.0)

        # a failed step cancels the rest of its sequence
        self.results.clear()
        w.send_sequence([(p.CMD_RECAL, 0.0), (p.CMD_CLEAR_FAULT, 0.0)])
        self._pump(1.0, until=lambda: len(self.results) >= 2)
        self.assertEqual(self._outcomes(), [("RECAL", "REJECTED"), ("CLEAR_FAULT", "CANCELLED")])

        # ramped stop
        self.results.clear()
        w.motor_stop()
        self.assertTrue(self._wait_state(p.MOTOR_STOPPING, 0.5))
        self.assertTrue(self._wait_state(p.MOTOR_STOPPED, 1.5))
        self.assertIn(("MOTOR_STOP", "OK"), self._outcomes())

        # recal accepted when stopped
        self.results.clear()
        w.send_command(p.CMD_RECAL)
        self._pump(1.0, until=lambda: self.results)
        self.assertEqual(self._outcomes(), [("RECAL", "OK")])

        # E-STOP jumps the queue and cancels a pending start sequence
        self.results.clear()
        w.start_motor(60.0, 200.0)
        w.e_stop()
        self._pump(1.0, until=lambda: any(r.cmd == p.CMD_MOTOR_START for r in self.results)
                   and any(r.cmd == p.CMD_E_STOP for r in self.results))
        outcomes = dict(self._outcomes())
        self.assertEqual(outcomes["E_STOP"], "OK")
        self.assertEqual(outcomes["MOTOR_START"], "CANCELLED")
        self._pump(0.3)
        self.assertEqual(self.statuses[-1].motor_state, p.MOTOR_STOPPED)

        # E-STOP while running is immediate
        w.start_motor(60.0, 200.0)
        self.assertTrue(self._wait_state(p.MOTOR_ALIGN, 1.0))
        t0 = time.monotonic()
        w.e_stop()
        self.assertTrue(self._wait_state(p.MOTOR_STOPPED, 0.5))
        print(f"\n    e2e: E_STOP -> STOPPED status seen after {(time.monotonic() - t0) * 1000:.0f} ms "
              "(bounded by the 10 Hz STATUS rate)", end=" ")
        self.assertEqual(self.statuses[-1].speed_applied_rpm, 0.0)
        self.assertEqual(self.statuses[-1].v_amp, 0.0)


class FocEndToEndTests(_WorkerHarness):
    """Sim in FOC mode (--control-type 1): phases, HCA, angle source."""
    SIM_ARGS = ("--control-type", "1")

    def test_foc_phases_hca_and_angle_source(self):
        w = self.worker
        self.assertTrue(self._wait_status(lambda s: s.is_v4, 1.5))
        s = self.statuses[-1]
        self.assertEqual((s.control_type, s.angle_source, s.hca_state, s.foc_phase),
                         (p.CONTROL_FOC, p.ANGLE_ENCODERLESS, p.HCA_OFF, p.FOC_NA))

        # encoder: REJECTED (not implemented in firmware); encoderless: OK while stopped
        w.send_command(p.CMD_SET_ANGLE_SOURCE, 1.0)
        self.assertEqual(self._result(p.CMD_SET_ANGLE_SOURCE).outcome, "REJECTED")
        w.send_command(p.CMD_SET_ANGLE_SOURCE, 0.0)
        self.assertEqual(self._result(p.CMD_SET_ANGLE_SOURCE).outcome, "OK")

        # HCA requested while stopped -> waiting
        w.send_command(p.CMD_SET_HCA, 1.0)
        self.assertEqual(self._result(p.CMD_SET_HCA).outcome, "OK")
        self.assertTrue(self._wait_status(lambda s: s.hca_state == p.HCA_WAITING, 1.0))

        # align -> I/f -> handover -> closed loop -> RUN, then HCA ramping -> active
        self.statuses.clear()
        w.start_motor(600.0, 2000.0)
        self.assertTrue(self._wait_status(lambda s: s.hca_state == p.HCA_ACTIVE, 4.0),
                        [(s.motor_state, s.foc_phase, s.hca_state) for s in self.statuses])
        phases = [s.foc_phase for s in self.statuses]
        seen = [ph for i, ph in enumerate(phases) if i == 0 or ph != phases[i - 1]]
        print(f"\n    FOC: phases {[p.foc_phase_name(x) for x in seen]}, "
              f"hca {[p.hca_state_name(x) for x in dict.fromkeys(s.hca_state for s in self.statuses)]}",
              end=" ")
        self.assertEqual(seen, [p.FOC_ALIGN, p.FOC_IF, p.FOC_HANDOVER, p.FOC_CLOSED_LOOP])
        self.assertIn(p.HCA_RAMPING, [s.hca_state for s in self.statuses])
        last = self.statuses[-1]
        self.assertEqual(last.motor_state, p.MOTOR_RUN)
        self.assertAlmostEqual(last.speed_est_rpm, 600.0, delta=10.0)
        self.assertAlmostEqual(last.iq_A, 10.0, delta=0.5)
        self.assertLess(abs(last.id_A), 0.5)

        # angle source can't change while running
        w.send_command(p.CMD_SET_ANGLE_SOURCE, 0.0)
        self.assertEqual(self._result(p.CMD_SET_ANGLE_SOURCE).outcome, "REJECTED")
        # HCA off
        w.send_command(p.CMD_SET_HCA, 0.0)
        self.assertEqual(self._result(p.CMD_SET_HCA).outcome, "OK")
        self.assertTrue(self._wait_status(lambda s: s.hca_state == p.HCA_OFF, 1.0))
        w.e_stop()
        self.assertTrue(self._wait_status(lambda s: s.motor_state == p.MOTOR_STOPPED
                                          and s.foc_phase == p.FOC_NA, 1.0))


class DiagEndToEndTests(_WorkerHarness):
    """DIAG (50 Hz) and the reference / speed channels in FOC mode."""
    SIM_ARGS = ("--control-type", "1")

    def test_diag_and_references(self):
        w = self.worker
        self.assertTrue(self._pump(1.5, until=lambda: len(self.diags) >= 10))
        self.assertEqual(w.parser.version, "V6")
        t0 = time.monotonic()
        n0 = len(self.diags)
        self._pump(1.0)
        rate = (len(self.diags) - n0) / (time.monotonic() - t0)
        self.assertAlmostEqual(rate, p.DIAG_RATE_HZ, delta=8)
        d = self.diags[-1]
        # bridge off, HCA off: everything 0
        self.assertEqual((d.pll_err, d.flux_ratio, d.v_mag_unlim, d.hca_state, d.n_harm), (0.0, 0.0, 0.0, 0, 6))
        self.assertEqual(d.e_mag, (0.0,) * 6)
        self.assertEqual(d.u_mag, (0.0,) * 6)

        self.assertEqual(self._configure(p.StreamConfig(p.SIG_ALL)), "APPLIED")
        w.send_command(p.CMD_SET_HCA, 1.0)
        w.start_streaming()
        w.start_motor(600.0, 3000.0)
        self.assertTrue(self._pump(4.0, until=lambda: self.diags[-1].hca_state == p.HCA_ACTIVE))
        # E/U are 0 until the HCA ramps, then E decays (tau 40 ms) and U converges to (4/pi)*9.3/k
        before = [x for x in self.diags if x.hca_state in (p.HCA_OFF, p.HCA_WAITING)]
        self.assertTrue(before and all(x.e_mag == (0.0,) * 6 for x in before))
        energized = [x for x in self.diags[n0:] if x.v_mag_unlim > 0]
        self.assertTrue(energized and all(x.flux_ratio > 0 for x in energized))
        self._pump(0.5)
        d = self.diags[-1]
        for e, u, k in zip(d.e_mag, d.u_mag, p.HARMONIC_ORDERS):
            self.assertLess(e, 0.001)                                    # converged: < 1 mA
            self.assertAlmostEqual(u, 4 / math.pi * 9.3 / k, delta=0.01)
        ramp = [x for x in self.diags if x.hca_state == p.HCA_RAMPING]
        self.assertTrue(any(x.e_mag[0] > 0.01 for x in ramp), "E_5 visible while HCA ramps in")
        self.assertAlmostEqual(d.flux_ratio, 1.0, delta=0.05)
        self.assertLess(abs(d.pll_err), 0.05)
        self.assertEqual(d.vlim_flags, 0)
        self.assertAlmostEqual(d.v_mag_unlim, 2.0 + 0.022 * 600, delta=0.5)
        print(f"\n    DIAG: {rate:.1f} frames/s, E_k after HCA [mA] "
              f"{[round(x * 1000, 3) for x in d.e_mag]}, U_k [V] {[round(x, 3) for x in d.u_mag]}", end=" ")

        # stream channels in closed loop: speed ~ PLL estimate 600 rpm, iq_ref 10 A, id_ref 0
        self.chunks.clear()
        self._pump(0.3)
        raw = np.concatenate(self.chunks)
        speed = raw[:, p.SIGNAL_NAMES.index("speed")] * p.SIGNAL_SCALE["speed"]
        self.assertAlmostEqual(float(speed.mean()), 600.0, delta=5.0)
        self.assertEqual(set(raw[:, p.SIGNAL_NAMES.index("iq_ref")].tolist()), {10000})
        self.assertEqual(set(raw[:, p.SIGNAL_NAMES.index("id_ref")].tolist()), {0})
        w.e_stop()
        w.stop_streaming()
        self.assertTrue(self._pump(1.0, until=lambda: self.diags[-1].v_mag_unlim == 0.0))


class TelemetryRawTests(unittest.TestCase):
    """V6 commands and frames of the simulator, without SerialWorker."""

    def _apply(self, link, *values):
        n = len(link.cfgs)
        for cmd, v in zip((p.CMD_STREAM_SIGNALS, p.CMD_STREAM_WINDOW, p.CMD_STREAM_PERIOD, p.CMD_STREAM_DURATION,
                           p.CMD_STREAM_APPLY), values):
            link.send(cmd, v)
        self.assertTrue(link.pump(1.0, until=lambda: len(link.cfgs) > n))
        return link.cfgs[-1]

    def test_apply_checks_and_timing(self):
        link = _RawLink("--control-type", "1")
        try:
            link.send(p.CMD_STREAM_GET)
            self.assertTrue(link.pump(1.0, until=lambda: link.cfgs))
            self.assertEqual(link.cfgs[0][:4], (p.STREAM_REASON_REPORT, 6, 0, p.StreamConfig()))
            f = self._apply(link, 0x3, 100, 200, 1000, 1)
            self.assertEqual((f.reason, f.config), (p.STREAM_REASON_APPLIED, p.StreamConfig(3, 1, 100, 200, 1000)))
            for bad in ((0, 100, 200, 0, 1), (0x200, 0, 0, 0, 0), (1, 0, 200, 0, 1), (1, 201, 200, 0, 1), (1, 1, 1, 0, 2)):
                f = self._apply(link, *bad)
                self.assertEqual((f.reason, f.config), (p.STREAM_REASON_REJECTED, p.StreamConfig(3, 1, 100, 200, 1000)))
            f = self._apply(link, 0x1FF, 100, 200, 1000, 0)     # real time: no times
            self.assertEqual(f.config, p.StreamConfig(0x1FF))
            link.send(p.CMD_TIMING_GET)
            self.assertTrue(link.pump(1.0, until=lambda: link.timings))
            self.assertEqual((link.timings[0].n, link.timings[0].arr, link.timings[0].pos_mean), (0, 5666, None))
        finally:
            link.close()

    def test_old_firmware_does_not_know_v6_commands(self):
        for ident in ("V3", "V5"):
            link = _RawLink("--ident", ident)
            try:
                for cmd in sorted(p.V6_CMDS):
                    link.send(cmd, 1)
                self.assertTrue(link.pump(1.0, until=lambda: len(link.acks) >= 8))
                self.assertEqual({a.result for a in link.acks}, {p.ACK_BAD_FRAME}, ident)
                self.assertEqual((link.cfgs, link.timings), ([], []))
            finally:
                link.close()


class TelemetryEndToEndTests(_WorkerHarness):
    def test_realtime_signals_change_while_streaming(self):
        w = self.worker
        w.start_streaming()
        self._pump(0.3)
        self.assertEqual({m for b in self.batches for m in b.mask.tolist()}, {p.SIG_BOOT})
        cfg = p.StreamConfig(p.mask_of(("ib", "theta")))
        self.assertEqual(self._configure(cfg), "APPLIED")
        self.assertEqual(self.cfgs[-1].config, cfg)
        self.assertEqual(self.cfgs[-1].stream_on, 1)
        self._pump(0.4)
        b = p.StreamBatch.concat(self.batches)
        change = int(np.flatnonzero(b.mask == cfg.mask)[0])
        self.assertEqual(set(b.mask[change:].tolist()), {cfg.mask})
        self.assertEqual(int(b.window[change]) - int(b.window[change - 1]), 1)
        self.assertEqual(w.parser.dropped_frames, 0)               # a settings change is no loss
        _, piece = PieceTracker().feed(b)
        self.assertEqual(sorted(set(piece.tolist())), [1, 2])

    def test_interval_mode_finishes_by_itself(self):
        w = self.worker
        # 5 windows of 1003 samples (125 full frames + one of 3) every 0.2 s; the last one is not cut
        cfg = p.StreamConfig(0x101, p.STREAM_MODE_INTERVAL, 1003, 6000, 24001)
        self.assertEqual(self._configure(cfg, then_start=True), "APPLIED")
        self.assertTrue(self._pump(3.0, until=lambda: self.cfgs[-1].reason == p.STREAM_REASON_FINISHED))
        self.assertEqual(self.cfgs[-1].stream_on, 0)
        n = self.n_samples
        self._pump(0.4)
        self.assertEqual(self.n_samples, n)                          # everything came before FINISHED
        b = p.StreamBatch.concat(self.batches)
        tick, piece = PieceTracker().feed(b)
        self.assertEqual(np.bincount(piece, b.count)[1:].tolist(), [1003] * 5)
        first = tick[np.flatnonzero(np.diff(piece, prepend=0))]
        self.assertEqual(np.diff(first).tolist(), [6000] * 4)
        self.assertEqual(np.diff(b.seq.astype(np.int64)).tolist(), [1] * (len(b.seq) - 1))   # no hole in the pauses
        self.assertEqual(w.parser.dropped_frames, 0)
        self.assertEqual(set(b.mode.tolist()), {1})
        # a restart is not a loss either
        w.start_streaming()
        self._pump(0.3)
        w.stop_streaming()
        self.assertEqual(w.parser.dropped_frames, 0)

    def test_rejected_settings_change_nothing(self):
        self.assertEqual(self._configure(p.StreamConfig(0x1, 1, 100, 50), then_start=True), "REJECTED")
        self.assertEqual(self.cfgs[-1].config, p.StreamConfig())
        self._pump(0.3)
        self.assertIn(("STREAM_START", "CANCELLED"), self._outcomes())
        self.assertEqual(self.batches, [])


class LossTests(_WorkerHarness):
    SIM_ARGS = ("--free-run", "--lose-every", "50", "--corrupt-every", "70")

    def test_losses_counted_and_not_joined(self):
        w = self.worker
        w.start_streaming()
        self._pump(1.0)
        w.stop_streaming()
        self._pump(0.2)
        b = p.StreamBatch.concat(self.batches)
        seq = b.seq.astype(np.int64)
        lost = int(np.sum(np.diff(seq) - 1))
        self.assertGreater(lost, 60)
        self.assertEqual(w.parser.dropped_frames, lost)
        self.assertGreater(w.parser.bad_checksum, 30)
        self.assertFalse(((seq % 50 == 49) | (seq % 70 == 69)).any())
        ring = LiveRing(200_000)
        ring.append(b)
        v = ring.last(200_000)
        same = v.piece[1:] == v.piece[:-1]
        self.assertTrue(np.all(np.diff(v.tick)[same] == 1))
        self.assertTrue(np.all(np.diff(v.tick)[~same] > 1))
        self.assertLessEqual(len(ring.gap_free(0, 30_000)), 49 * 8)


class LostConfigFrameTests(_WorkerHarness):
    SIM_ARGS = ("--lose-cfg", "1")

    def test_asks_again(self):
        self.assertEqual(self._configure(p.StreamConfig(0x7)), "APPLIED")
        self.assertEqual([f.reason for f in self.cfgs], [p.STREAM_REASON_REPORT])
        self.assertEqual([r for r in self.results if not r.quiet], [])


class StopPriorityTests(_WorkerHarness):
    """The device takes 150 ms to answer every settings command."""
    SIM_ARGS = ("--control-type", "1", "--cfg-ack-delay", "0.15")

    def test_estop_and_heartbeat_during_settings(self):
        w = self.worker
        w.start_motor(600.0, 3000.0)
        self.assertTrue(self._wait_state(p.MOTOR_RAMP, 2.0))
        hb0, t0 = w.hb_acked_ok, time.monotonic()
        self.assertEqual(self._configure(p.StreamConfig(0x3)), "APPLIED")
        dt = time.monotonic() - t0
        self.assertGreater(dt, 0.7)                                  # 5 x 150 ms
        self.assertGreaterEqual(w.hb_acked_ok - hb0, int(dt / p.HEARTBEAT_PERIOD_S) - 1)
        self.assertNotEqual(self.statuses[-1].motor_state, p.MOTOR_FAULT)

        self.results.clear()
        token = w.request_stream_config(p.StreamConfig(0x1FF), then_start=True)
        self._pump(0.2)                                              # in the middle of the sequence
        t0 = time.monotonic()
        w.e_stop()
        self.assertTrue(self._pump(0.5, until=lambda: ("E_STOP", "OK") in self._outcomes()))
        ack = time.monotonic() - t0
        self.assertLess(ack, 0.12)                                   # did not wait for the pending ACK
        self.assertTrue(self._wait_state(p.MOTOR_STOPPED, 0.5))
        self._pump(0.5)
        self.assertEqual((self.config_results[-1].token, self.config_results[-1].outcome), (token, "CANCELLED"))
        w.send_command(p.CMD_STREAM_GET)
        self._pump(0.5, until=lambda: self.cfgs[-1].reason == p.STREAM_REASON_REPORT)
        self.assertEqual(self.cfgs[-1].config, p.StreamConfig(0x3))  # old settings still in force
        self.assertEqual(self.statuses[-1].stream_on, 0)
        print(f"\n    E_STOP ACK after {ack * 1000:.0f} ms during a settings change", end=" ")


class OldFirmwareTests(_WorkerHarness):
    """V5: STATUS and DIAG decoded, an old stream that is running is skipped, stop commands work."""
    SIM_ARGS = ("--ident", "V5", "--control-type", "1")

    def test_v5(self):
        w = self.worker
        self.assertTrue(self._pump(1.5, until=lambda: self.statuses and self.diags))
        self.assertEqual((w.parser.version, w.parser.layout), ("V5", p.LAYOUT_V5))
        w.send_command(p.CMD_STREAM_START)       # as if it had been left running
        w.start_motor(600.0, 2000.0)
        self.assertTrue(self._wait_state(p.MOTOR_RAMP, 2.0))
        self._pump(1.2)                          # > link watchdog: the heartbeat keeps it alive
        self.assertNotEqual(self.statuses[-1].motor_state, p.MOTOR_FAULT)
        self.assertGreater(w.parser.old_stream_frames, 1000)
        self.assertEqual((self.batches, w.parser.bad_checksum), ([], 0))
        self.assertEqual(self._configure(p.StreamConfig()), "BAD_FRAME")
        w.motor_stop()
        self.assertTrue(self._wait_state(p.MOTOR_STOPPING, 0.5))
        w.e_stop()
        self.assertTrue(self._wait_state(p.MOTOR_STOPPED, 0.5))


class UnsupportedIdentTests(_WorkerHarness):
    SIM_ARGS = ("--ident-string", "HCA1001_3PH_V9")

    def test_unsupported_ident_decodes_nothing(self):
        w = self.worker
        self._pump(2.5)
        self.assertIn("HCA1001_3PH_V9", self.idents)
        self.assertIsNone(w.parser.version)
        self.assertIsNone(w.parser.layout)
        self.assertEqual(self.statuses, [])           # can't know the STATUS length
        self.assertGreaterEqual(w.auto_pings_sent, 2)  # keeps trying to identify
        self.assertEqual([r for r in self.results if r.cmd == p.CMD_PING], [])   # not logged
        # ... but the stop commands and the heartbeat work
        self.assertGreaterEqual(w.hb_acked_ok, 10)
        w.e_stop()
        self.assertEqual(self._result(p.CMD_E_STOP).outcome, "OK")
        w.motor_stop()
        self.assertEqual(self._result(p.CMD_MOTOR_STOP).outcome, "OK")


class GuiTests(unittest.TestCase):
    """MainWindow (offscreen) against the sim: FOC group, encoder REJECT + UI
    revert, open-loop greying, legacy / unsupported versions."""

    @classmethod
    def setUpClass(cls):
        cls.app = _qapp()

    def setUp(self):
        import main as gui
        self.gui = gui
        self.dialogs = []
        self._orig = {}
        for name in ("information", "critical", "question", "warning"):
            self._orig[name] = getattr(gui.QMessageBox, name)
            setattr(gui.QMessageBox, name,
                    staticmethod(lambda *a, _n=name, **k: self.dialogs.append((_n, a[1:])) or gui.QMessageBox.Ok))
        self.sim = None
        self.win = None

    def tearDown(self):
        if self.win is not None:
            self.win.close()
            self._run(0.2)
        if self.sim is not None:
            self.sim.close()
        for name, fn in self._orig.items():
            setattr(self.gui.QMessageBox, name, fn)

    def _run(self, seconds, until=None):
        t_end = time.monotonic() + seconds
        while time.monotonic() < t_end:
            self.app.processEvents()
            if until is not None and until():
                return True
            time.sleep(0.01)
        return False

    def _open(self, *sim_args):
        self.sim = _Sim(*sim_args)
        self.win = self.gui.MainWindow(initial_port=self.sim.path)
        self.win.show()
        self.win.connect_btn.click()
        self.assertTrue(self._run(2.0, until=lambda: self.win._last_status is not None))
        return self.win

    def test_foc_group_encoder_rejected_reverts(self):
        w = self._open("--control-type", "1")
        self.assertTrue(w.foc_box.isEnabled())
        self.assertEqual(w._status_values["ident"].text(), "HCA1001_3PH_V6 (V6)")
        self.assertTrue(w.mismatch_label.isHidden())
        self.assertEqual(w.angle_combo.currentData(), p.ANGLE_ENCODERLESS)
        # user picks "Enkoderli" -> firmware REJECTs -> selector reverts + message
        w.angle_combo.setCurrentIndex(1)
        w.angle_combo.activated.emit(1)
        self.assertEqual(w.angle_combo.currentData(), p.ANGLE_ENCODER)   # until the ACK
        self.assertTrue(self._run(1.5, until=lambda: w.foc_msg.text() != ""))
        self.assertEqual(w.foc_msg.text(), self.gui.MSG_ENCODER_NOT_IMPLEMENTED)
        self.assertEqual(w.foc_msg.text(), "Enkoderli mod henüz firmware'de yok")
        self.assertEqual(w.angle_combo.currentData(), p.ANGLE_ENCODERLESS)
        self.assertIn("SET_ANGLE_SOURCE: REJECTED", w.cmd_log.toPlainText())
        self._run(0.8)   # STATUS keeps saying encoderless; nothing re-sent
        self.assertEqual(w.angle_combo.currentData(), p.ANGLE_ENCODERLESS)
        self.assertEqual(w.cmd_log.toPlainText().count("-> SET_ANGLE_SOURCE"), 1)
        # HCA toggle -> SET_HCA 1 -> status shows requested / waiting
        w.hca_btn.click()
        self.assertTrue(self._run(1.5, until=lambda: w._status_values["hca"].text() == "requested / waiting"))
        self.assertTrue(w.hca_btn.isChecked())
        self.assertIn("SET_HCA: OK", w.cmd_log.toPlainText())
        for key in ("angle", "focphase", "speedest", "idq"):
            self.assertNotEqual(w._status_values[key].text(), "-", key)
        self.assertEqual(self.dialogs, [])
        # OC trip button is available in FOC too
        self.assertTrue(w.oc_btn.isEnabled())
        self.assertEqual(w.oc_btn.text(), "OC koruma: AÇIK")

    def test_oc_trip_button_open_loop(self):
        w = self._open()   # --control-type 0: FOC group greyed, OC button must still work
        self.assertFalse(w.foc_box.isEnabled())
        self.assertTrue(w.oc_btn.isEnabled())
        self.assertTrue(w.oc_btn.isChecked())
        self.assertEqual(w.oc_btn.text(), "OC koruma: AÇIK")
        self.assertTrue(w.oc_warn_label.isHidden())
        # OFF: confirmation dialog (stub answers Ok) -> SET_OC_TRIP 0 -> STATUS bit0 -> red warning
        w.oc_btn.click()
        self.assertEqual([d[0] for d in self.dialogs], ["warning"])
        self.assertIn("25 A", self.dialogs[0][1][1])
        self.assertEqual(w.oc_btn.text(), "OC koruma: KAPALI")
        self.assertTrue(self._run(1.5, until=lambda: not w.oc_warn_label.isHidden()))
        self.assertEqual(w._last_status.prot_flags & p.PROT_OC_TRIP_DISABLED, 1)
        self.assertEqual(w.oc_warn_label.text(), self.gui.OC_WARNING_TEXT)
        self.assertIn("AŞIRI AKIM KORUMASI KAPALI", w.oc_warn_label.text())
        self.assertIn("SET_OC_TRIP 0: OK", w.cmd_log.toPlainText())
        self._run(0.8)   # STATUS keeps the button OFF
        self.assertFalse(w.oc_btn.isChecked())
        self.assertEqual(w.oc_btn.text(), "OC koruma: KAPALI")
        self.assertEqual(w.oc_btn.objectName(), "dangerButton")
        # ON: no dialog
        w.oc_btn.click()
        self.assertEqual(len(self.dialogs), 1)
        self.assertTrue(self._run(1.5, until=lambda: w.oc_warn_label.isHidden()))
        self.assertEqual(w._last_status.prot_flags, 0)
        self.assertTrue(w.oc_btn.isChecked())
        self.assertEqual(w.oc_btn.text(), "OC koruma: AÇIK")
        self.assertIn("SET_OC_TRIP 1: OK", w.cmd_log.toPlainText())
        # OFF but cancelled in the dialog: nothing sent, button back to ON
        sends = w.cmd_log.toPlainText().count("-> SET_OC_TRIP")
        self.gui.QMessageBox.warning = staticmethod(
            lambda *a, **k: self.dialogs.append(("warning", a[1:])) or self.gui.QMessageBox.Cancel)
        w.oc_btn.click()
        self.assertEqual(len(self.dialogs), 2)
        self.assertTrue(w.oc_btn.isChecked())
        self.assertEqual(w.oc_btn.text(), "OC koruma: AÇIK")
        self._run(0.5)
        self.assertEqual(w.cmd_log.toPlainText().count("-> SET_OC_TRIP"), sends)
        self.assertEqual(w._last_status.prot_flags, 0)
        self.assertTrue(w.oc_warn_label.isHidden())
        # The device (not our last click) decides: e.g. a STATUS saying the
        # trip is off flips the button and shows the banner at once.
        w._on_status(w._last_status._replace(prot_flags=p.PROT_OC_TRIP_DISABLED))
        self.assertEqual(w.oc_btn.text(), "OC koruma: KAPALI")
        self.assertFalse(w.oc_warn_label.isHidden())
        self.assertEqual(len(self.dialogs), 2)
        # disconnected: button disabled, warning hidden
        w.connect_btn.click()
        self._run(0.3)
        self.assertFalse(w.oc_btn.isEnabled())
        self.assertTrue(w.oc_warn_label.isHidden())

    def test_oc_trip_rejected_reverts_to_status(self):
        w = self._open()
        self.assertTrue(w.oc_btn.isChecked())
        # A REJECTED ACK (e.g. an older firmware) must put the button back to STATUS.
        from serial_worker import CommandResult
        w._set_oc_button(False)
        w._oc_pending = False
        w._on_command_result(CommandResult(p.CMD_SET_OC_TRIP, 0.0, "REJECTED"))
        self.assertIsNone(w._oc_pending)
        self.assertTrue(w.oc_btn.isChecked())
        self.assertEqual(w.oc_btn.text(), "OC koruma: AÇIK")
        self.assertIn("SET_OC_TRIP REJECTED", w.cmd_log.toPlainText())

    def test_diag_panel_and_all_rows(self):
        w = self._open("--control-type", "1", "--force-vlim-flags", "3")
        self.assertTrue(w.diag_panel.avail_label.isHidden())
        self._apply(w, mask=p.SIG_ALL)
        self.assertEqual(w._visible_signals, set(p.SIGNAL_NAMES))
        self.assertTrue(w.rows["id"].ref_curve.isVisible())
        w.tabs.setCurrentWidget(w.diag_panel)
        w.hca_btn.click()
        w.stream_btn.click()
        w.speed_spin.setValue(600)
        w.ramp_spin.setValue(3000)
        w.start_btn.click()
        panel = w.diag_panel
        self.assertTrue(self._run(5.0, until=lambda: panel.last is not None and panel.last.hca_state == p.HCA_ACTIVE))
        self._run(0.5)
        rows = panel.table_values()
        self.assertEqual([r[0] for r in rows], [str(k) for k in p.HARMONIC_ORDERS])
        self.assertAlmostEqual(float(rows[0][2]), 4 / math.pi * 9.3 / 5, delta=0.01)    # U_5 V
        self.assertLess(float(rows[0][1]), 1.0)                                          # E_5 mA, converged
        self.assertEqual(panel.vlim_ind.objectName(), "indicatorOn")
        self.assertEqual(panel.clamp_ind.objectName(), "indicatorOn")
        self.assertTrue(panel.values["pll_deg"].text().endswith("°"))
        self.assertIn("152.13", panel.values["vmag"].text())
        self.assertEqual(panel.values["hca"].text(), "active")
        # rolling log plot has data for all six harmonics
        self.assertTrue(all(c.getData()[0] is not None and len(c.getData()[0]) > 10 for c in panel.curves))
        # speed row shows the PLL speed in rpm
        self.assertIn("rpm", w.rows["speed"].stats_label.text())
        self.assertGreater(len(w.rows["speed"].curve.getData()[0]), 10)
        with tempfile.TemporaryDirectory() as d:
            path = os.path.join(d, "diag.csv")
            n = panel.export_csv(path)
            with open(path) as f:
                lines = f.read().splitlines()
            # main CSV with the new columns
            cpath = os.path.join(d, "sig.csv")
            w._start_csv_export(cpath, ["id_ref", "iq_ref", "speed"])
            self.assertTrue(self._run(10.0, until=lambda: w._csv_worker is None))
            with open(cpath) as f:
                header = f.readline().strip()
                first = f.readline().strip().split(",")
        self.assertGreater(n, 50)
        self.assertEqual(lines[0].split(",")[:4], ["timestamp_ms", "pll_err", "pll_err_deg", "flux_ratio"])
        self.assertEqual(lines[0].split(",")[-1], "U19_V")
        self.assertEqual(len(lines), n + 1)
        self.assertEqual(header, "seq,window,piece,tick,t_s,Id_ref_A,Iq_ref_A,Speed_rpm")
        self.assertEqual(len(first), 8)
        w.estop_btn.click()
        self._run(0.3)

    def _apply(self, w, mask, window_ms=None, period_s=1.0, duration_s=0.0):
        """Set the Telemetri widgets, press Uygula, wait for the device."""
        panel = w.telemetry_panel
        self.assertTrue(self._run(2.0, until=lambda: w._config is not None))
        for n, box in panel.boxes.items():
            box.setChecked(bool(mask & p.SIGNAL_BIT[n]))
        panel.mode.setCurrentIndex(0 if window_ms is None else 1)
        if window_ms is not None:
            panel.window.setValue(window_ms)
            panel.period.setValue(period_s)
            panel.duration.setValue(duration_s)
        want = panel.config()
        self.assertTrue(panel.apply_btn.isEnabled())
        panel.apply_btn.click()
        self.assertTrue(self._run(2.0, until=lambda: w._config == want and w._config_token is None))
        return want

    def _shown(self, w):
        return {n for n, row in w.rows.items() if row.isVisibleTo(w)}

    def test_open_loop_firmware_greys_foc_group(self):
        w = self._open()   # --control-type 0
        self.assertFalse(w.foc_box.isEnabled())
        self.assertIn("Open-loop", w.foc_box.toolTip())
        self.assertTrue(w.mismatch_label.isHidden())
        self.assertTrue(w.stream_btn.isEnabled())

    def test_telemetry_panel(self):
        w = self._open("--free-run")
        panel = w.telemetry_panel
        self.assertTrue(self._run(2.0, until=lambda: w._config is not None))
        # default = what the device reports after boot
        self.assertEqual(panel.config(), p.StreamConfig(p.SIG_BOOT))
        self.assertEqual(self._shown(w), set(p.names_of(p.SIG_BOOT)))
        self.assertIn("gerçek zamanlı", panel.confirmed_label.text())
        self.assertIn("424 kB/s, %54 dolu", panel.load_label.text())
        self.assertFalse(panel.window.isEnabled())
        # preset
        i = panel.preset.findData(p.SIG_ALL)
        panel.preset.setCurrentIndex(i)
        panel.preset.activated.emit(i)
        self.assertEqual(panel.config().mask, p.SIG_ALL)
        self.assertIn("%76 dolu", panel.load_label.text())
        self.assertIn("henüz gönderilmedi", panel.problem_label.text())
        self.assertEqual(w._config.mask, p.SIG_BOOT)                 # nothing sent yet
        # invalid: cannot be sent
        for box in panel.boxes.values():
            box.setChecked(False)
        self.assertFalse(panel.apply_btn.isEnabled())
        self.assertIn("en az bir sinyal", panel.problem_label.text())
        # interval mode; ms / s -> samples
        cfg = self._apply(w, p.mask_of(("ia", "theta")), 20.0, 0.1, 0.5)
        self.assertEqual(cfg, p.StreamConfig(0x081, 1, 600, 3000, 15002))
        self.assertEqual(self._shown(w), {"ia", "theta"})
        self.assertIn("600 örnek", panel.confirmed_label.text())
        self.assertIn("6 pencere", panel.confirmed_label.text())
        self.assertFalse(panel.dirty)
        w.stream_btn.click()
        self.assertTrue(self._run(2.0, until=lambda: w.stream_btn.isChecked() and w.session.n_samples > 0))
        self.assertTrue(self._run(3.0, until=lambda: "aralıklı ölçüm bitti" in w.cmd_log.toPlainText()))
        self.assertFalse(w.stream_btn.isChecked())
        self.assertEqual(w.session.n_samples, 6 * 600)
        self.assertEqual(w.worker.parser.dropped_frames, 0)
        # plot: windows not joined, mean over one window only
        tick, y, piece = w._signal(w.live.last(3600), "ia")
        self.assertEqual(len(set(piece.tolist())), 6)
        w.rows["ia"].window_spin.setValue(1.0)
        w._redraw()
        self.assertIn("600 örneklik", w.rows["ia"].stats_label.text())
        self.assertEqual(len(w._get_live_buffer("ia", 30000)), 600)
        self.assertEqual(len(w._get_live_buffer("iq", 30000)), 0)    # not selected
        # unsent edits survive a report, "Cihazdan oku" drops them
        panel.boxes["ib"].setChecked(True)
        w._on_stream_cfg(p.StreamCfgFrame(0, 6, 0, w._config, 1))
        self.assertTrue(panel.boxes["ib"].isChecked())
        panel.read_btn.click()
        self.assertFalse(panel.boxes["ib"].isChecked())
        # Start Streaming sends pending edits first
        panel.mode.setCurrentIndex(0)
        w.stream_btn.click()
        self.assertTrue(self._run(2.0, until=lambda: w._config == p.StreamConfig(0x081)
                                  and w._last_status.stream_on))
        self.assertEqual(self.dialogs, [])

    def _saved(self, w, path):
        """The export is through; a full disk shows up here by its message."""
        done = self._run(6.0, until=lambda: self.dialogs or (os.path.exists(path) and w._csv_worker is None))
        self.assertEqual(self.dialogs, [])
        return done

    def _record(self, w, path, preset, seconds):
        w.record_signals.setCurrentIndex(preset)
        w.record_seconds.setValue(seconds)
        w._start_recording(path)

    def test_record_adds_signals_and_restores(self):
        w = self._open("--free-run")
        mine = self._apply(w, p.mask_of(("ib", "speed")))
        with tempfile.TemporaryDirectory() as d:
            path = os.path.join(d, "r.csv")
            self._record(w, path, 2, 0.5)        # + Ia Ib Ic theta speed
            self.assertFalse(w.telemetry_panel.apply_btn.isEnabled())
            self.assertTrue(self._saved(w, path))
            self.assertTrue(self._run(2.0, until=lambda: not w.recorder.active))
            with open(path) as f:
                lines = f.read().splitlines()
        self.assertEqual(lines[0], "seq,window,piece,tick,t_s,Ia_A,Ib_A,Ic_A,Theta_deg,Speed_rpm")
        self.assertAlmostEqual(len(lines) - 1, 0.5 * p.SAMPLE_RATE_HZ, delta=8)
        self.assertEqual(w._config, mine)
        self.assertEqual(w.telemetry_panel.config(), mine)
        self.assertIsNone(w.worker.exit_config)
        self.assertTrue(self._run(1.0, until=lambda: not w._last_status.stream_on))    # was off before
        self.assertTrue(w.record_btn.isEnabled())

    def test_record_keeps_running_stream(self):
        w = self._open("--free-run")
        mine = self._apply(w, p.mask_of(("ib",)))
        w.stream_btn.click()
        self._run(0.3)
        with tempfile.TemporaryDirectory() as d:
            path = os.path.join(d, "r.csv")
            self._record(w, path, 0, 0.3)        # nothing to add: no settings change
            self.assertIsNone(w.recorder.restore)
            self.assertTrue(self._saved(w, path))
            self._record(w, path + "2", 3, 5.0)  # all signals, ended early by the user
            self.assertTrue(self._run(2.0, until=lambda: w.recorder.state == "running"))
            self._run(0.3)
            w.record_btn.click()
            self.assertTrue(self._saved(w, path + "2"))
            self.assertTrue(self._run(2.0, until=lambda: not w.recorder.active))
            with open(path + "2") as f:
                self.assertEqual(len(f.readline().split(",")), 5 + 9)
                self.assertGreater(len(f.readlines()), 3000)
        self.assertEqual(w._config, mine)
        self._run(0.3)
        self.assertTrue(w._last_status.stream_on)

    def test_record_restores_after_estop_finish_and_disconnect(self):
        w = self._open("--free-run", "--cfg-ack-delay", "0.03")
        # interval run that ends before the recording does
        mine = self._apply(w, 0x002, 20.0, 0.1, 0.3)
        with tempfile.TemporaryDirectory() as d:
            path = os.path.join(d, "a.csv")
            self._record(w, path, 3, 5.0)
            self.assertTrue(self._saved(w, path))
            self.assertIn("aralıklı ölçüm bitti", w.cmd_log.toPlainText())
            # E-STOP in the middle of the restoring: tried again
            w.estop_btn.click()
            self.assertTrue(self._run(4.0, until=lambda: not w.recorder.active))
            self.assertEqual(w._config, mine)
            # disconnect while recording: the worker restores on its way out
            path = os.path.join(d, "b.csv")
            self._record(w, path, 3, 5.0)
            self.assertTrue(self._run(2.0, until=lambda: w.recorder.state == "running"))
            self._run(0.3)
            w.connect_btn.click()
            self.assertTrue(self._saved(w, path))
            self.assertEqual(w.recorder.restore, mine)               # not confirmed yet
            self._run(0.3)
            w.connect_btn.click()
            self.assertTrue(self._run(3.0, until=lambda: w._config is not None))
            self.assertEqual(w._config, mine)
            self.assertTrue(self._run(2.0, until=lambda: not w.recorder.active))

    def test_timing_panel(self):
        w = self._open("--control-type", "1")
        w.tabs.setCurrentWidget(w.telemetry_tab)
        t = w.timing_panel
        self.assertTrue(self._run(2.5, until=lambda: t.last is not None))
        self.assertIn("YETERSİZ ÖRNEK", t.verdict.text())
        w.hca_btn.click()
        w.speed_spin.setValue(400)
        w.ramp_spin.setValue(3000)
        w.start_btn.click()
        self.assertTrue(self._run(5.0, until=lambda: "UYGUN" in t.verdict.text()), t.verdict.text())
        self.assertIn("5,666", t.values["budget"].text())
        n = t.last.n
        t.restart_btn.click()
        self.assertTrue(self._run(1.0, until=lambda: t.last.n < n / 2))
        self.assertNotIn("TIMING_GET", w.cmd_log.toPlainText())      # polling is not logged
        w.estop_btn.click()

    def test_timing_verdicts(self):
        from timing_panel import TimingPanel, timing_verdict
        ok = p.TimingFrame(p.TIMING_BUILT, 4, 3, 0, 5666, 65536, 50000, 0, 65536 * 3400, 65536 * 2700,
                           3300, 3510, 742, 2600, 2800, 3700)
        for change, word in (({}, "UYGUN"), (dict(n_late=1), "GEÇ"), (dict(n_late=1, n=100), "GEÇ"),
                             (dict(n=29_999), "YETERSİZ"), (dict(n_hca=0), "HCA ÖLÇÜLMEDİ"),
                             (dict(pos_max=5100), "UYARI"), (dict(pos_max=5099), "UYGUN"), (dict(flags=0), "ÖLÇÜM YOK")):
            self.assertTrue(timing_verdict(ok._replace(**change))[0].startswith(word), change)
        panel = TimingPanel()
        panel.show_frame(ok)
        panel._t_last -= 10
        panel.check_age()
        self.assertTrue(panel.verdict.text().startswith("ESKİ"))
        # all ticks late: no position, no division by zero
        panel.show_frame(ok._replace(n=5, n_late=5, pos_sum=0, pos_min=0, pos_max=0))
        self.assertEqual((panel.values["write"].text(), panel.values["margin"].text()), ("-", "yok"))

    def test_old_firmware_message(self):
        for ident in ("V5", "V4", "V3"):
            w = self._open("--ident", ident, "--control-type", "1")
            self.assertEqual(w._status_values["ident"].text(), f"HCA1001_3PH_{ident} ({ident}, uyuşmuyor)")
            self.assertTrue(w.mismatch_label.isVisibleTo(w))
            self.assertIn("FIRMWARE VE GUI UYUŞMUYOR", w.mismatch_label.text())
            self.assertIn("HCA1001_3PH_V6", w.mismatch_label.text())
            for widget in (w.stream_btn, w.record_btn, w.telemetry_panel, w.timing_panel):
                self.assertFalse(widget.isEnabled())
            for widget in (w.estop_btn, w.stop_btn, w.start_btn, w.ping_btn):
                self.assertTrue(widget.isEnabled())
            self.assertEqual(w.diag_panel.avail_label.isHidden(), ident == "V5")
            self.assertEqual(w.foc_box.isEnabled(), ident != "V3")
            self.assertEqual(w.oc_btn.isEnabled(), ident != "V3")   # legacy STATUS has no prot_flags byte
            w.start_btn.click()
            self.assertTrue(self._run(1.0, until=lambda: w._last_status.motor_state == p.MOTOR_ALIGN))
            w.estop_btn.click()
            self.assertTrue(self._run(1.0, until=lambda: w._last_status.motor_state == p.MOTOR_STOPPED))
            self.assertNotIn("STREAM_GET", w.cmd_log.toPlainText())
            w.connect_btn.click()
            self._run(0.2)
            self.assertFalse(w.mismatch_label.isVisibleTo(w))
            w.close()
            self.sim.close()
        self.sim = self.win = None

    def test_unknown_firmware_message(self):
        self.sim = _Sim("--ident-string", "HCA1001_3PH_V9")
        self.win = w = self.gui.MainWindow(initial_port=self.sim.path)
        w.show()
        w.connect_btn.click()
        self.assertTrue(self._run(2.0, until=lambda: w.mismatch_label.isVisibleTo(w)))
        self.assertIn("HCA1001_3PH_V9", w.mismatch_label.text())
        self.assertIn("Unsupported firmware version", w.statusBar().currentMessage())
        for widget in (w.foc_box, w.stream_btn, w.start_btn, w.record_btn, w.telemetry_panel):
            self.assertFalse(widget.isEnabled())
        for button, text in ((w.estop_btn, "E_STOP: OK"), (w.stop_btn, "MOTOR_STOP: OK")):
            self.assertTrue(button.isEnabled())
            button.click()
            self.assertTrue(self._run(1.0, until=lambda: text in w.cmd_log.toPlainText()))
        self.assertTrue(w._motor_active())       # STATUS unreadable: E_STOP on disconnect


class FaultTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = _qapp()

    def test_fault_and_clear(self):
        from serial_worker import CommandResult, SerialWorker
        sim = _Sim("--fault-after", "0.2")
        w = SerialWorker(sim.path)
        w.start()
        statuses, results = [], []

        def pump(sec, until):
            t_end = time.monotonic() + sec
            while time.monotonic() < t_end:
                self.app.processEvents()
                for ev in w.drain_events():
                    (statuses if isinstance(ev, p.StatusFrame) else results).append(ev)
                if until():
                    return True
                time.sleep(0.05)
            return False
        try:
            pump(0.3, lambda: False)
            w.start_motor(30.0, 1000.0)
            self.assertTrue(pump(4.0, lambda: statuses and statuses[-1].motor_state == p.MOTOR_FAULT))
            self.assertEqual(p.decode_fault_flags(statuses[-1].fault_flags), "OVERCURRENT")
            results.clear()
            w.start_motor(30.0, 1000.0)
            w.send_command(p.CMD_CLEAR_FAULT)
            self.assertTrue(pump(1.0, lambda: len(results) >= 4))
            self.assertEqual([(p.cmd_name(r.cmd), r.outcome) for r in results if isinstance(r, CommandResult)],
                             [("SET_SPEED", "OK"), ("SET_RAMP", "OK"), ("MOTOR_START", "REJECTED"),
                              ("CLEAR_FAULT", "OK")])
            self.assertTrue(pump(0.5, lambda: statuses[-1].motor_state == p.MOTOR_STOPPED))
            self.assertEqual(statuses[-1].fault_flags, 0)
        finally:
            w.stop()
            w.wait(3000)
            sim.close()


if __name__ == "__main__":
    unittest.main()
