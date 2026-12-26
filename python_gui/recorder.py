"""One recording of a given length straight to CSV.

If the recording needs signals the device is not sending, they are added for
the run only (never removed: the user's own selection stays on screen), and
the user's settings and stream state are put back afterwards -- whether the
run ended normally, was stopped, failed, or the link was lost. The last case:
SerialWorker writes the old settings on its way out (exit_config), and if
that did not work the next connection repairs it (on_config).

Lives in the GUI thread; MainWindow calls poll() from its update timer and
passes on the frames and results that matter here.
"""

import time

import numpy as np

from protocol import (
    CMD_STREAM_START, SAMPLE_RATE_HZ, STREAM_MODE_INTERVAL, STREAM_REASON_FINISHED, StreamConfig, names_of,
)

NO_DATA_S = 3.0
RETRY_S = 0.5
MAX_RETRIES = 20

IDLE, APPLYING, RUNNING = "idle", "applying", "running"


class Recorder:
    def __init__(self, session, log, done):
        """log(text); done(path, capture or None, mask, message): the run is over."""
        self.session = session
        self._log = log
        self._done = done
        self.worker = None
        self.state = IDLE
        self.restore: StreamConfig | None = None     # user's settings, not back on the device yet
        self._token = None                           # settings change under way ...
        self._token_restores = False                 # ... which puts the user's settings back
        self._run_config: StreamConfig | None = None
        self._stop_stream = False
        self._retry_at = 0.0
        self._tries = 0
        self._reset_run()

    def _reset_run(self):
        self._path, self._mask, self._target = "", 0, 0
        self._f0 = 0
        self._begin = 0.0              # when data may be expected
        self._wall0 = None             # when it came
        self._wait = NO_DATA_S
        self._finished = False

    @property
    def active(self) -> bool:
        """Running, or the user's settings are not back yet."""
        return self.state != IDLE or (self.worker is not None and self.restore is not None)

    def start(self, worker, path, mask, seconds, config: StreamConfig, stream_on: bool):
        assert self.state == IDLE and self.restore is None
        self.worker = worker
        self._reset_run()
        self._path, self._mask = path, mask
        self._target = max(1, int(round(seconds * SAMPLE_RATE_HZ)))
        self._stop_stream = not stream_on
        self._run_config = config._replace(mask=config.mask | mask)
        self._stream_on = stream_on
        if self._run_config != config:
            self.restore = config
            self._tries = 0
            worker.exit_config = config
            self._log("kayıt: şu sinyaller geçici olarak ekleniyor: "
                      + ", ".join(names_of(mask & ~config.mask)))
            self.state = APPLYING
            self._token = worker.request_stream_config(self._run_config)
            self._token_restores = False
        else:
            self._run()

    def _run(self):
        self.state = RUNNING
        self._f0 = self.session.n_frames
        self._begin = time.monotonic()
        if not self._stream_on:
            self.worker.send_command(CMD_STREAM_START)
        elif self._run_config.mode == STREAM_MODE_INTERVAL:
            self._wait += self._run_config.period / SAMPLE_RATE_HZ     # maybe in the pause between two windows

    # ------------------------------------------------------ from the device
    def on_config_result(self, r):
        if r.token != self._token:
            return
        self._token = None
        if self.state == APPLYING:
            if r.outcome == "APPLIED":
                self._run()
            else:
                if r.outcome in ("REJECTED", "CANCELLED"):
                    self._forget_restore()                # nothing has changed on the device
                self._finish(f"telemetri ayarı uygulanamadı ({r.outcome})", keep=False)
        elif not self._token_restores:
            pass                                          # run given up meanwhile; poll() restores
        elif self.restore is not None:
            if r.outcome == "APPLIED":
                self._log("kayıt: kullanıcının telemetri ayarı geri yüklendi")
                self._forget_restore()
            else:
                self._retry_at = time.monotonic() + RETRY_S

    def on_config(self, f):
        """Every STREAM_CFG frame."""
        if f.reason == STREAM_REASON_FINISHED and self.state == RUNNING:
            self._finished = True
        elif self.state == IDLE and self._token is None and self.restore is not None \
                and f.config == self.restore:
            self._forget_restore()                        # e.g. done by the worker on its way out

    def on_command_result(self, r):
        if self.state == RUNNING and r.cmd == CMD_STREAM_START and r.outcome != "OK":
            self._finish(f"STREAM_START {r.outcome}", keep=False)

    def on_device_reset(self):
        if self.state != IDLE:
            self._finish("cihaz yeniden başladı")

    # ------------------------------------------------------------- control
    def stop(self, stream_stopped=False):
        """User ends the run; what has been received is saved."""
        if stream_stopped:
            self._stop_stream = False
        if self.state != IDLE:
            self._finish("kullanıcı durdurdu")

    def link_closed(self):
        """The worker is gone. restore stays: see on_config / resume."""
        self.worker = None
        self._token = None
        if self.state != IDLE:
            self._finish("bağlantı kapandı")

    def resume(self, worker):
        """New connection to V6 firmware while settings are still to be put back."""
        self.worker = worker
        self._tries = 0
        if self.restore is not None:
            worker.exit_config = self.restore

    def poll(self):
        now = time.monotonic()
        if self.state == IDLE:
            if self.restore is not None and self.worker is not None and self._token is None \
                    and now >= self._retry_at:
                if self._tries >= MAX_RETRIES:
                    self._log("!! kayıt: eski telemetri ayarı geri yüklenemedi, elle uygulayın")
                    self._forget_restore()
                else:
                    self._tries += 1
                    self._token = self.worker.request_stream_config(self.restore)
                    self._token_restores = True
            return
        if self.state != RUNNING:
            return
        f0, f1, complete = self._frames()
        if f0 is not None and self._wall0 is None:
            self._wall0 = now
        if complete:
            self._finish("")
        elif self._finished:
            self._finish("aralıklı ölçüm bitti")
        elif self.session.full:
            self._finish("oturum belleği doldu")
        elif f0 is None and now - self._begin > self._wait:
            self._finish("veri gelmiyor", keep=False)
        elif self._wall0 is not None and now - self._wall0 > self._target / SAMPLE_RATE_HZ + 1.0:
            self._finish("")          # the end lies in a pause between two windows

    # ------------------------------------------------------------ internal
    def _frames(self):
        """(first frame with all signals or None, end frame, target reached)"""
        cap = self.session.snapshot()
        ok = np.flatnonzero(cap.mask[self._f0:] & self._mask == self._mask)
        if len(ok) == 0:
            return None, None, False
        f0 = self._f0 = self._f0 + int(ok[0])
        end = int(cap.tick[f0]) + self._target
        f1 = f0 + int(np.searchsorted(cap.tick[f0:], end))
        return f0, f1, int(cap.tick[-1]) + int(cap.count[-1]) >= end

    def _finish(self, why, keep=True):
        cap = None
        if keep and self.state == RUNNING:
            f0, f1, _ = self._frames()
            if f0 is not None:
                cap = self.session.snapshot().part(f0, f1)
        running, self.state = self.state == RUNNING, IDLE
        if self.worker is not None and running and self._stop_stream:
            self.worker.stop_streaming()         # before the settings, so they open no further window
        self._stop_stream = False
        self._retry_at = 0.0
        self._done(self._path, cap, self._mask, why)

    def _forget_restore(self):
        self.restore = None
        if self.worker is not None:
            self.worker.exit_config = None
