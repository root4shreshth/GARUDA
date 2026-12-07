"""
Scout Rover radar: a virtual X4M200 UWB radar (guide Step 29) and the breathing detector (Step 30).

The virtual radar stands in for the real sensor, which no simulator models. It may use the true
victim position, because it emulates what the radar physically measures. The detector is the
real algorithm and is meant to run unchanged on real radar frames later.
"""
import math

import numpy as np

C = 299_792_458.0


class VirtualUWB:
    """Complex baseband frames, range bins every 5 cm from 0.4 to 5 m, one frame every 50 ms."""

    def __init__(self, seed=7, fc_hz=7.29e9, fs=20.0, r0=0.4, r1=5.0, dr=0.05, fov_deg=60.0):
        self.rng = np.random.default_rng(seed)
        self.lam = C / fc_hz
        self.fs = fs
        self.ranges = np.arange(r0, r1 + 1e-9, dr)
        self.dr = dr
        self.half_fov = math.radians(fov_deg) / 2
        n = len(self.ranges)
        # static clutter from rubble and walls: a few strong reflectors plus weak diffuse returns
        amp = 0.08 * self.rng.random(n)
        for _ in range(6):
            k = self.rng.integers(0, n)
            amp += 1.2 * self.rng.random() * np.exp(-0.5 * ((np.arange(n) - k) / 1.5) ** 2)
        self.clutter = amp * np.exp(1j * self.rng.uniform(0, 2 * math.pi, n))

    def frame(self, t, rover_xy, rover_hdg_rad, victim=None, moving=False):
        """One radar frame. victim = dict(pos=(x, y), breath_bpm, chest_mm, wall_cm) or None."""
        n = len(self.ranges)
        f = self.clutter.copy()
        f += 0.03 * (self.rng.standard_normal(n) + 1j * self.rng.standard_normal(n))
        if moving:   # rover tracks and drone downwash shake the rubble: strong, changing clutter
            f += 0.5 * (self.rng.standard_normal(n) + 1j * self.rng.standard_normal(n)) * (0.5 + self.rng.random())
        if victim and victim.get('breath_bpm', 0) > 0:
            dx, dy = victim['pos'][0] - rover_xy[0], victim['pos'][1] - rover_xy[1]
            r = math.hypot(dx, dy)
            off = abs((math.atan2(dx, dy) - rover_hdg_rad + math.pi) % (2 * math.pi) - math.pi)
            if self.ranges[0] <= r <= self.ranges[-1] and off <= self.half_fov:
                disp = victim.get('chest_mm', 4) * 1e-3 * math.sin(2 * math.pi * victim['breath_bpm'] / 60.0 * t)
                atten_db = 4.5 * victim.get('wall_cm', 0) / 10.0           # ~3–6 dB per 10 cm of concrete
                a = 0.9 * 10 ** (-atten_db / 20) / max(r, 0.5)
                spread = np.exp(-0.5 * ((self.ranges - r) / (1.2 * self.dr)) ** 2)
                f += a * spread * np.exp(1j * 4 * math.pi * (r + disp) / self.lam)
        return f


class BreathingDetector:
    """Guide Step 30: mean removal, strongest-variance bin, unwrapped phase, Hann window, FFT,
    peak in 0.1–0.5 Hz compared with k x the median outside the band."""

    def __init__(self, fs=20.0, ranges=None, k=5.0, band=(0.1, 0.5), gate=3.0):
        self.fs, self.ranges, self.k, self.band, self.gate = fs, ranges, k, band, gate

    def best_bin(self, frames, with_snr=False):
        x = frames - frames.mean(axis=0)
        var = (np.abs(x) ** 2).mean(axis=0)
        b = int(np.argmax(var))
        if with_snr:
            return b, float(var[b] / (np.median(var) + 1e-12))
        return b

    def slow_time(self, frames, b=None):
        """Displacement signal (unwrapped phase, detrended) at one range bin."""
        if b is None:
            b = self.best_bin(frames)
        ph = np.unwrap(np.angle(frames[:, b]))
        tt = np.arange(len(ph))
        ph = ph - np.polyval(np.polyfit(tt, ph, 1), tt)
        return ph, b

    def analyse(self, frames):
        frames = np.asarray(frames)
        b, motion_snr = self.best_bin(frames, with_snr=True)
        sig, b = self.slow_time(frames, b)
        n = len(sig)
        nfft = 8192
        spec = np.abs(np.fft.rfft(sig * np.hanning(n), nfft))
        freqs = np.fft.rfftfreq(nfft, 1 / self.fs)
        inb = (freqs >= self.band[0]) & (freqs <= self.band[1])
        outb = ((freqs >= 0.05) & (freqs < self.band[0])) | ((freqs > self.band[1]) & (freqs <= 2.0))
        pk = int(np.argmax(np.where(inb, spec, 0)))
        ratio = float(spec[pk] / (np.median(spec[outb]) + 1e-12))
        # a moving target must stand out from the noise floor at its range, otherwise the phase of a
        # noise-only bin drifts like a slow rhythm and would raise false alarms
        detected = ratio >= self.k and motion_snr >= self.gate
        conf = min(0.97, 1 - math.exp(-max(0.0, ratio - self.k) / 12.0)) if detected else 0.0
        return {
            'detected': bool(detected), 'bpm': round(float(freqs[pk]) * 60.0, 1) if detected else None,
            'peak_hz': round(float(freqs[pk]), 3), 'ratio': round(ratio, 1), 'conf': round(conf, 2),
            'motion_snr': round(motion_snr, 1),
            'range_m': round(float(self.ranges[b]), 2) if self.ranges is not None else None, 'bin': b,
        }
