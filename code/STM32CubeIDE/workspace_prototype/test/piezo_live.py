#!/usr/bin/env python3
"""Live PC-side visualiser for the STM32G4 piezo ADC stream over USB CDC.

Frame format (little-endian):
    0xAA | type(1) | len(2) | payload[len]
    type 0x01 -> raw samples, payload = len/2 x uint16
    type 0x02 -> result,      payload = int32 peak, int32 mean

Threading model (Windows-safe):
    - one daemon reader thread owns the serial port and only touches the
      numpy history / result list under a lock; it never calls matplotlib.
    - the GUI + all matplotlib calls run on the main thread via
      FuncAnimation, pulling lock-protected snapshots.

Usage:
    python piezo_live.py                # live scope (0-3.3 V) + spectrogram
    python piezo_live.py --win 50000    # ~5 s time window
    python piezo_live.py --auto         # auto-range instead of fixed 0-3.3 V
    python piezo_live.py --test         # no GUI, 3 s capture, print stats
"""
import argparse
import struct
import threading
import time

import numpy as np
import serial

MAGIC = 0xAA
PKT_RAW = 0x01
PKT_RESULT = 0x02

STM32_VID = 0x0483
STM32_CDC_PID = 0x5740

VREF = 3.3          # ADC full-scale reference (VDDA) in volts
ADC_MAX = 4095.0    # 12-bit


def find_stm32_port():
    """Return the first STM32 Virtual COM Port device name, or None."""
    from serial.tools import list_ports
    for p in list_ports.comports():
        if p.vid == STM32_VID and p.pid == STM32_CDC_PID:
            return p.device
    return None


def envelope(v, factor):
    """Min/max decimation: preserves spikes while reducing point count."""
    if factor <= 1:
        return v
    m = (len(v) // factor) * factor
    if m == 0:
        return v
    b = v[:m].reshape(-1, factor)
    out = np.empty(2 * b.shape[0], dtype=np.float32)
    out[0::2] = b.min(axis=1)
    out[1::2] = b.max(axis=1)
    return out


class Reader(threading.Thread):
    def __init__(self, port, baud, fs, hist=600000):
        super().__init__(daemon=True)
        self.ser = serial.Serial(port, baud, timeout=0.05)
        self.fs = fs
        self.hist = np.zeros(hist, dtype=np.float32)
        self.widx = 0
        self.lock = threading.Lock()
        self.total = 0
        self.raw_frames = 0
        self.result_frames = 0
        self.errors = 0
        self.results = []
        self.rx = bytearray()
        self._stop = False
        self._started_once = False

    def start_once(self):
        if not self._started_once:
            self._started_once = True
            self.start()

    def run(self):
        while not self._stop:
            try:
                data = self.ser.read(8192)
            except Exception:
                time.sleep(0.05)
                continue
            if data:
                self.rx.extend(data)
                self._parse()

    def _parse(self):
        b = self.rx
        n = len(b)
        i = 0
        while i + 4 <= n:
            if b[i] != MAGIC:
                i += 1
                continue
            typ = b[i + 1]
            ln = b[i + 2] | (b[i + 3] << 8)
            if i + 4 + ln > n:
                break
            payload = bytes(b[i + 4:i + 4 + ln])
            if typ == PKT_RAW and ln >= 2:
                s = np.frombuffer(payload[:ln - (ln % 2)], dtype="<u2").astype(np.float32)
                m = len(s)
                with self.lock:
                    end = (self.widx + m) % len(self.hist)
                    if end > self.widx:
                        self.hist[self.widx:end] = s
                    else:
                        k = len(self.hist) - self.widx
                        self.hist[self.widx:] = s[:k]
                        self.hist[:end] = s[k:]
                    self.widx = end
                    self.total += m
                self.raw_frames += 1
            elif typ == PKT_RESULT and ln == 8:
                peak, mean = struct.unpack("<ii", payload)
                self.results.append((time.time(), peak, mean))
                if len(self.results) > 64:
                    self.results.pop(0)
                self.result_frames += 1
            else:
                self.errors += 1
            i += 4 + ln
        if i:
            del b[:i]

    def snapshot_into(self, dst):
        """Copy the newest len(dst) samples into dst (lock held briefly)."""
        cap = len(self.hist)
        with self.lock:
            avail = self.total if self.total < cap else cap
            m = min(len(dst), avail)
            if m <= 0:
                return 0
            idx = (self.widx - m) % cap
            if idx + m <= cap:
                dst[0:m] = self.hist[idx:idx + m]
            else:
                k = cap - idx
                dst[0:k] = self.hist[idx:]
                dst[k:m] = self.hist[:m - k]
            return m

    def stop(self):
        self._stop = True


def run_test(reader, secs):
    reader.start_once()
    time.sleep(secs)
    buf = np.zeros(reader.total, dtype=np.float32)
    m = reader.snapshot_into(buf)
    reader.stop()
    print(f"raw frames    : {reader.raw_frames}")
    print(f"result frames : {reader.result_frames}")
    print(f"bad frames    : {reader.errors}")
    print(f"samples total : {reader.total}  ({reader.total / secs:,.0f} Hz)")
    if m:
        d = buf[:m]
        print(f"raw min/max   : {d.min():.0f} / {d.max():.0f}  "
              f"({d.min() * VREF / ADC_MAX:.3f} / {d.max() * VREF / ADC_MAX:.3f} V)")
        print(f"raw mean      : {d.mean():.1f}")
    if reader.results:
        _, peak, mean = reader.results[-1]
        print(f"last result   : peak={peak} mean={mean}")


def run_gui(reader, win, nfft, cols, interval, use_blit, auto, points):
    import matplotlib
    matplotlib.use("TkAgg")
    import matplotlib.pyplot as plt
    from matplotlib.animation import FuncAnimation

    reader.start_once()

    # Display decimation: cap the number of plotted points.
    factor = 1 if win <= points else int(np.ceil(win / points))
    out_len = win if factor == 1 else 2 * (win // factor)

    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(11, 7))
    fig.suptitle("STM32G4 piezo live  (PA0)")
    fig.subplots_adjust(left=0.09, right=0.97, top=0.93, bottom=0.08, hspace=0.35)

    ax1.set_xlabel(f"time  ({win / reader.fs:.2f} s window, min/max envelope)")
    ax1.set_ylabel("Volts")
    ax1.set_xlim(0, out_len)
    ax1.grid(True, alpha=0.25)

    snap = np.empty(win, dtype=np.float32)
    y = np.zeros(out_len, dtype=np.float32)
    x = np.arange(out_len)

    if auto:
        lo, hi = float("inf"), float("-inf")
        t0 = time.time()
        while time.time() - t0 < 0.8:
            m = reader.snapshot_into(snap)
            if m:
                d = snap[:m] * (VREF / ADC_MAX)
                lo = min(lo, float(d.min()))
                hi = max(hi, float(d.max()))
            time.sleep(0.02)
        if not np.isfinite(lo) or not np.isfinite(hi) or hi < lo:
            lo, hi = 0.0, VREF
        span = max(hi - lo, VREF * 0.02)
        ymin, ymax = lo - 0.15 * span, hi + 0.15 * span
    else:
        ymin, ymax = 0.0, VREF

    ax1.set_ylim(ymin, ymax)
    ax1.set_title(f"time domain   y = {ymin:.2f} .. {ymax:.2f} V")
    (line,) = ax1.plot(x, y, lw=0.7, color="tab:blue", animated=use_blit)

    wf = np.full((nfft // 2 + 1, cols), -80.0, dtype=np.float32)
    img = ax2.imshow(wf, aspect="auto", origin="lower", cmap="magma",
                     extent=[0, cols, 0, reader.fs / 2.0], vmin=-80, vmax=0,
                     interpolation="nearest", animated=use_blit)
    ax2.set_title("spectrogram (waterfall)")
    ax2.set_xlabel("time ->")
    ax2.set_ylabel("Hz")

    window = np.hanning(nfft).astype(np.float32)
    wnorm = float(np.sum(window))
    peak_db = -60.0

    def update(_):
        nonlocal peak_db
        m = reader.snapshot_into(snap)
        if m:
            v = snap[:m] * (VREF / ADC_MAX)
            env = envelope(v, factor)
            n = min(env.size, out_len)
            y[:] = 0.0
            y[out_len - n:] = env[env.size - n:]
            line.set_ydata(y)
        if m >= nfft:
            seg = snap[-nfft:] * window
            X = np.fft.rfft(seg)
            col = 20.0 * np.log10(2.0 * np.abs(X) / wnorm + 1e-6)
            wf[:, :-1] = wf[:, 1:]
            wf[:, -1] = col
            cmax = float(col.max())
            if cmax > peak_db or peak_db < -60.0:
                peak_db = cmax
            else:
                peak_db = max(cmax, peak_db - 0.5)
            img.set_data(wf)
            img.set_clim(peak_db - 55.0, peak_db + 3.0)
        return (line, img)

    ani = FuncAnimation(fig, update, interval=interval, blit=use_blit,
                        cache_frame_data=False)
    fig._ani = ani
    try:
        plt.show()
    finally:
        reader.stop()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default="auto",
                    help="'auto' to detect the STM32 CDC port, or e.g. COM5")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--fs", type=float, default=10000.0)
    ap.add_argument("--win", type=int, default=20000, help="samples in the scope window")
    ap.add_argument("--points", type=int, default=4096,
                    help="max plotted points (envelope-decimated above this)")
    ap.add_argument("--nfft", type=int, default=256)
    ap.add_argument("--cols", type=int, default=300)
    ap.add_argument("--interval", type=int, default=33, help="ms between redraws")
    ap.add_argument("--auto", action="store_true", help="auto-range Y instead of 0-3.3 V")
    ap.add_argument("--noblit", action="store_true", help="disable blitting (fallback)")
    ap.add_argument("--test", action="store_true")
    ap.add_argument("--secs", type=float, default=3.0)
    args = ap.parse_args()

    port = args.port
    if port.lower() == "auto":
        port = find_stm32_port()
        if not port:
            print("No STM32 USB CDC device found (looking for VID_0483 PID_5740).")
            print("Check the board is running and its USB is plugged in, or pass --port COMx.")
            return 1
        print(f"Detected STM32 CDC on {port}")

    reader = Reader(port, args.baud, args.fs)
    if args.test:
        run_test(reader, args.secs)
    else:
        run_gui(reader, args.win, args.nfft, args.cols, args.interval,
                not args.noblit, args.auto, args.points)


if __name__ == "__main__":
    main()
