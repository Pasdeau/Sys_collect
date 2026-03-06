# ============== USER CONFIG ==============
GAIN           = 1.0
TRANSPORT      = "uart"   # "uart" or "ble" (ble optional, requires bleak)
WINDOW_CH7     = 2
WINDOW_CH8     = 0.1
SAVE_CSV       = False
# CH5/6/7 buckets: aggregate N DRDY frames, save the Nth (last) one.
# - Default: 4 (most stable, saves 4th DRDY of phase)
# - Press 'd' to toggle: 4 <-> 2
PD_AGG_DRDY    = 4  # 4 | 2

# Prints RX throughput periodically (bytes/s + frames/s).
SHOW_THROUGHPUT = False
THROUGHPUT_INTERVAL_S = 1.0

# ---- PPG preprocessing (CH5/6/7 buckets) ----
# 1) Dark subtraction (Matlab: Ch_xxxD = Ch_xxx - Ch_Dark).
#    This removes ambient light + photodiode offset and usually improves waveform quality.
ENABLE_DARK_SUBTRACT = True
# Only subtract DARK if the most recent DARK sample is recent enough.
# (Protects single-phase modes where DARK may not exist.)
DARK_SUBTRACT_MAX_AGE_S = 0.05
# Robust baseline: median of last N DARK samples (per PD channel).
DARK_BASELINE_MEDIAN_N = 5

# 2) Low-pass filter (display + downstream HR/RR window extraction).
# Butterworth IIR low-pass to attenuate mains and higher-frequency noise.
ENABLE_PD_LPF = True
PD_LPF_CUTOFF_HZ = 5.0
PD_LPF_ORDER = 16

# CH8 channel
ENABLE_CH8_LPF = True
CH8_LPF_CUTOFF_HZ = 2000.0
CH8_LPF_ORDER = 4

# CH5/6/7 amplification and filtering
ENABLE_CH567_AMPLIFY   = False   # Enable amplification for CH5, CH6, CH7
CH567_AMPLIFY_FACTOR   = 20.0    # Amplification factor (if enabled)

# ---- Visualization tuning ----
# PyQtGraph downsampling:
# - "peak" can look like sharp vertical spikes (min/max envelope) when signals change fast.
# - For LED windows (already low rate), "mean" is usually clearer.
PG_DOWNSAMPLE_LED = "mean"   # "mean" | "peak"
PG_DOWNSAMPLE_CH8 = "peak"   # "mean" | "peak"

# PD window display (CH5/6/7 buckets)
PD_AC_COUPLE = False

# CH8 window display
CH8_AC_COUPLE = False           # AC-couple CH8 (center around 0 axis)
CH8_AUTORANGE_Y = True          # Auto-scale CH8 Y axis like LED windows

# Auto-deletion threshold settings for CH5/6/7
VIS_DESPIKE_PD = True           # Enable auto-deletion of outlier points in CH5/6/7
VIS_PD_SPIKE_DV_FRAC = 0.05      # of full-scale (VREF/GAIN); 0.05 => 0.2V @ 4V FS
VIS_PD_SPIKE_DV_ABS = 0.1         # Volts. Effective threshold = min(FS*frac, abs). Use 0/None to disable.
VIS_PD_GLITCH_MAX_LEN = 3       # Fix glitches up to 3 samples long
VIS_PD_GLITCH_FIX = "nan"       # "interp" | "nan"  -- nan causes clean gap (no spike drawn)
# MAD-based single-sample outlier gate (in addition to neighbor-diff check).
# If |y[i] - rolling_median| > VIS_PD_MAD_K * MAD of local window, mark as spike.
# Set to 0 or None to disable.
VIS_PD_MAD_K = 10.0              # multiplier on MAD; 6 ≈ very conservative (only catches huge spikes)
VIS_PD_MAD_WINDOW = 31          # rolling window length (odd, in samples) for local median/MAD

# CH8 is usually a "reference"
VIS_DESPIKE_CH8 = False
VIS_CH8_GLITCH_DV_FRAC = 0.20   # of full-scale (VREF/GAIN); 0.2 => 0.8V @ 4V FS
VIS_CH8_GLITCH_DV_ABS = None    # Volts. Same rule as PD.
VIS_CH8_GLITCH_MAX_LEN = 3
VIS_CH8_GLITCH_FIX = "interp"

# ---- Vital signs (HR / RR) display ----
VITAL_ENABLE     = True       # Enable real-time HR/RR in plot titles
VITAL_HR_WINDOW  = 4.0        # seconds of data for HR computation (4s ~= 4-8 beats)
VITAL_RR_WINDOW  = 60.0       # seconds of data for RR computation
VITAL_HR_UPDATE  = 1.0        # update HR every N seconds
VITAL_RR_UPDATE  = 10.0       # update RR every N seconds
VITAL_BUF_S      = 65.0       # keep at least this many seconds in pd_buckets
# Fast SQI (Signal Quality Index) gate for HR:
# Uses a short recent window to detect bad/moved signal and immediately show '--'.
VITAL_SQI_WINDOW  = 2.0       # seconds of recent data for fast quality check
VITAL_SQI_SNR_MIN = 2.0       # dB: Welch in-band SNR must exceed this
VITAL_SQI_PI_MIN  = 0.05      # PI% minimum for fast gate (lower than overall PI gate)
# HR/RR extraction bands (Hz). Tuned to match legacy Matlab logic:
# - HR: high-pass (~0.7–0.9 Hz) + low-pass (~4–5 Hz)
# - RR: low-frequency band (0.1–0.7 Hz)
VITAL_HR_BAND_HZ = (0.7, 4.0)
VITAL_RR_BAND_HZ = (0.1, 0.7)
# PI (Perfusion Index) gate: below this, HR tends to be unreliable.
VITAL_PI_MIN_PCT = 0.10
# ========================================

import sys, time, struct, csv, math
import argparse
from collections import deque
from threading import Thread, Event
from typing import Optional, List, Callable

import numpy as np

# Serial
try:
    import serial
    from serial.tools import list_ports
except Exception:
    serial = None
    list_ports = None

# BLE (optional)
try:
    from bleak import BleakScanner, BleakClient
except Exception:
    BleakScanner = BleakClient = None

# PyQtGraph
import pyqtgraph as pg
from PyQt6 import QtWidgets, QtGui, QtCore

# Scipy (optional, for vital signs estimation)
try:
    from scipy.signal import butter as _sp_butter, sosfiltfilt as _sp_sosfiltfilt
    from scipy.signal import welch as _sp_welch, find_peaks as _sp_find_peaks
    _SCIPY_OK = True
except ImportError:
    _SCIPY_OK = False

# Peak analyzer for EMI analysis
try:
    from peak_analyzer import PeakAnalyzer
    PEAK_ANALYSIS_AVAILABLE = True
except ImportError:
    PEAK_ANALYSIS_AVAILABLE = False
    print("[WARNING] peak_analyzer.py not found - EMI analysis disabled")

# ---------------- BLE / NUS UUIDs ----------------
UART_SERVICE_UUID = "6E400001-B5A3-F393-E0A9-E50E24DCCA9E"
UART_TX_CHAR_UUID = "6E400003-B5A3-F393-E0A9-E50E24DCCA9E"
BLE_NAME = "ADS1298_Streamer"

# ---------------- UART config ----------------
PORT = "auto"  # Relay nRF5340 -> Host USB CDC, or set an explicit port path
BAUD = 1_000_000

# ---------------- Stream / ADC config ----------------
ADC_SPS = 4000
VREF = 4.0
PRINT_EVERY = 1

SAMP_DT = PRINT_EVERY / float(ADC_SPS)
EXPECTED_SPS = int(ADC_SPS // max(1, PRINT_EVERY))

# LED-chase
STEP_FRAMES = 4
CYCLE_STEPS = 5
STEP_LABELS = ["LED1", "LED2", "LED3", "LED4", "DARK"]

# Control packets
CTRL_MAGIC = 0xA55AF00D
CTRL_MAGIC_BYTES = CTRL_MAGIC.to_bytes(4, "big")
CTRL_TYPE_SYNC = 0x53  # 'S'
CTRL_TYPE_TIME = 0x54  # 'T'

IDLE_TIMEOUT = 0.3


# ---------------- Utilities ----------------
def counts_to_volts(counts: int, vref: Optional[float], gain: float) -> Optional[float]:
    if vref is None:
        return None
    lsb = (vref / (2**23 - 1)) / max(gain, 1e-12)
    return counts * lsb

def parse_s24be(b0: int, b1: int, b2: int) -> int:
    u = (b0 << 16) | (b1 << 8) | b2
    return u - (1 << 24) if (u & 0x800000) else u

class ThroughputMonitor:
    def __init__(self, enabled: bool = True, interval_s: float = 1.0):
        self.enabled = bool(enabled)
        self.interval_s = float(interval_s) if interval_s is not None else 0.0

        self._t0 = time.perf_counter()
        self._t_last = self._t0
        self._bytes_total = 0
        self._frames_total = 0
        self._bytes_last = 0
        self._frames_last = 0

        self.channels: Optional[int] = None
        self.frame_bytes: Optional[int] = None

    def set_stream_format(self, channels: int):
        try:
            ch = int(channels)
        except Exception:
            ch = None
        if ch is not None and ch > 0:
            self.channels = ch
            self.frame_bytes = 3 * ch + 1

    def add_bytes(self, n: int):
        if not self.enabled:
            return
        try:
            nn = int(n)
        except Exception:
            return
        if nn > 0:
            self._bytes_total += nn

    def add_frame(self, n: int = 1):
        if not self.enabled:
            return
        try:
            nn = int(n)
        except Exception:
            return
        if nn > 0:
            self._frames_total += nn

    def maybe_print(self, force: bool = False):
        if not self.enabled:
            return
        if not force and self.interval_s <= 0:
            return

        now = time.perf_counter()
        dt = now - self._t_last
        if (not force) and dt < self.interval_s:
            return
        if dt <= 0:
            return

        dbytes = self._bytes_total - self._bytes_last
        dframes = self._frames_total - self._frames_last

        self._t_last = now
        self._bytes_last = self._bytes_total
        self._frames_last = self._frames_total

        rx_bps = dbytes / dt
        rx_kib_s = rx_bps / 1024.0
        rx_kbps = (rx_bps * 8.0) / 1000.0
        fps = dframes / dt

        bpf = (float(dbytes) / float(dframes)) if dframes > 0 else None
        exp = EXPECTED_SPS
        pct = (100.0 * fps / float(exp)) if exp > 0 else None

        parts = [
            f"[THR] rx={rx_kib_s:.1f} KiB/s ({rx_kbps:.0f} kbps)",
            f"frames={fps:.0f} fps" + (f" ({pct:.1f}%)" if pct is not None else ""),
        ]
        if bpf is not None:
            parts.append(f"bpf={bpf:.1f}B")
        if self.frame_bytes is not None:
            parts.append(f"fmt={self.frame_bytes}B")
        print(", ".join(parts), flush=True)

class _ButterworthOnePole:
    def __init__(self, cutoff_hz: float):
        self.cutoff_hz = float(cutoff_hz)
        self._dt: Optional[float] = None
        self._b0 = 1.0
        self._b1 = 0.0
        self._a1 = 0.0
        self._x1: Optional[float] = None
        self._y1: Optional[float] = None

    def reset(self):
        self._x1 = None
        self._y1 = None

    def _design(self, dt_s: float) -> bool:
        dt = float(dt_s)
        if (not math.isfinite(dt)) or dt <= 0.0:
            return False

        fc = float(self.cutoff_hz)
        if (not math.isfinite(fc)) or fc <= 0.0:
            return False

        nyq = 0.5 / dt
        fc = min(fc, nyq * 0.99)
        if fc <= 0.0:
            return False

        k = math.tan(math.pi * fc * dt)  # pre-warp via bilinear transform
        if (not math.isfinite(k)) or k <= 0.0:
            return False

        inv = 1.0 / (1.0 + k)
        self._b0 = k * inv
        self._b1 = self._b0
        self._a1 = (k - 1.0) * inv
        self._dt = dt
        return True

    def update(self, x: float, dt_s: float) -> float:
        try:
            x_f = float(x)
        except Exception:
            return x

        if not math.isfinite(x_f):
            return x_f

        dt = float(dt_s) if dt_s is not None else 0.0
        if (not math.isfinite(dt)) or dt <= 0.0:
            return x_f

        if self._dt is None or abs(dt - self._dt) > max(1e-9, (self._dt or dt) * 0.01):
            if not self._design(dt):
                return x_f

        if self._x1 is None or self._y1 is None:
            self._x1 = x_f
            self._y1 = x_f
            return x_f

        y = (self._b0 * x_f) + (self._b1 * self._x1) - (self._a1 * self._y1)
        self._x1 = x_f
        self._y1 = y
        return y

class _ButterworthBiquad:
    def __init__(self, cutoff_hz: float, q: float):
        self.cutoff_hz = float(cutoff_hz)
        self.q = float(q)

        self._dt: Optional[float] = None
        self._b0 = 1.0
        self._b1 = 0.0
        self._b2 = 0.0
        self._a1 = 0.0
        self._a2 = 0.0

        self._x1: Optional[float] = None
        self._x2: Optional[float] = None
        self._y1: Optional[float] = None
        self._y2: Optional[float] = None

    def reset(self):
        self._x1 = None
        self._x2 = None
        self._y1 = None
        self._y2 = None

    def _design(self, dt_s: float) -> bool:
        dt = float(dt_s)
        if (not math.isfinite(dt)) or dt <= 0.0:
            return False

        fc = float(self.cutoff_hz)
        if (not math.isfinite(fc)) or fc <= 0.0:
            return False

        nyq = 0.5 / dt
        fc = min(fc, nyq * 0.99)
        if fc <= 0.0:
            return False

        q = max(float(self.q), 1e-6)
        k = math.tan(math.pi * fc * dt)  # pre-warp via bilinear transform
        if (not math.isfinite(k)) or k <= 0.0:
            return False

        k2 = k * k
        norm = 1.0 / (1.0 + (k / q) + k2)

        self._b0 = k2 * norm
        self._b1 = 2.0 * self._b0
        self._b2 = self._b0
        self._a1 = 2.0 * (k2 - 1.0) * norm
        self._a2 = (1.0 - (k / q) + k2) * norm

        self._dt = dt
        return True

    def update(self, x: float, dt_s: float) -> float:
        try:
            x_f = float(x)
        except Exception:
            return x

        if not math.isfinite(x_f):
            return x_f

        dt = float(dt_s) if dt_s is not None else 0.0
        if (not math.isfinite(dt)) or dt <= 0.0:
            return x_f

        if self._dt is None or abs(dt - self._dt) > max(1e-9, (self._dt or dt) * 0.01):
            if not self._design(dt):
                return x_f

        if self._x1 is None or self._x2 is None or self._y1 is None or self._y2 is None:
            self._x1 = x_f
            self._x2 = x_f
            self._y1 = x_f
            self._y2 = x_f
            return x_f

        y = (
            (self._b0 * x_f)
            + (self._b1 * self._x1)
            + (self._b2 * self._x2)
            - (self._a1 * self._y1)
            - (self._a2 * self._y2)
        )

        self._x2 = self._x1
        self._x1 = x_f
        self._y2 = self._y1
        self._y1 = y
        return y

class ButterworthLowPass:
    def __init__(self, cutoff_hz: float, order: int = 4):
        self.cutoff_hz = float(cutoff_hz)
        try:
            ord_i = int(order)
        except Exception:
            ord_i = 4

        self.order = max(1, min(4, ord_i))
        self._stages = []

        if (self.order % 2) == 1:
            self._stages.append(_ButterworthOnePole(self.cutoff_hz))

        n = self.order
        qs = []
        for k in range(n // 2):
            # Q_k = 1 / (2 * sin((2k+1)π/(2n)))  (Butterworth analog prototype)
            q = 1.0 / (2.0 * math.sin((2.0 * k + 1.0) * math.pi / (2.0 * float(n))))
            qs.append(float(q))
        qs.sort()  # smaller Q first -> less internal peaking
        for q in qs:
            self._stages.append(_ButterworthBiquad(self.cutoff_hz, q=q))

    def reset(self):
        for st in self._stages:
            st.reset()

    def update(self, x: float, dt_s: float) -> float:
        y = x
        for st in self._stages:
            y = st.update(y, dt_s)
        return y

# Back-compat name (previous implementation was one-pole cascade).
CascadedLowPass = ButterworthLowPass

def autodetect_port() -> Optional[str]:
    if list_ports is None:
        return None
    try:
        ports = list(list_ports.comports())
    except Exception:
        return None
    if not ports:
        return None
    for p in ports:
        desc = f"{p.device} {p.description or ''} {getattr(p,'hwid','')}".lower()
        if any(tag in desc for tag in ["acm", "usb", "cdc", "modem", "serial"]):
            return p.device
    return ports[0].device


# ---------------- Decoder ----------------
class StreamDecoder:
    """
    Stream format:
      - Data frame: (Nch * 3 bytes) + (1 phase byte)  ==> for 4ch => 13 bytes
      - Control packet: MAGIC(4) + type(1) + len(1) + payload(len)
    NOTE:
      Firmware flushes on frame boundary before emitting control packets.
    """

    def __init__(
        self,
        on_frame: Callable[[int, List[int], int], None],
        on_sync: Callable[[int, int], None],
        on_time: Callable[[int, int], None],
    ):
        self.buf = bytearray()
        self.started = False

        self.channels = 4
        self.frame_bytes = 3 * self.channels + 1  # 13B default (12B + phase)

        self.i_local = 0
        self.on_frame = on_frame
        self.on_sync = on_sync
        self.on_time = on_time

    def _find_magic_aligned(self) -> int:
        fb = self.frame_bytes
        start = 0
        first_any = -1

        while True:
            j = self.buf.find(CTRL_MAGIC_BYTES, start)
            if j < 0:
                return first_any
            if first_any < 0:
                first_any = j
            if fb > 0 and (j % fb) == 0:
                return j
            start = j + 1

    def _try_parse_control_at_0(self) -> bool:
        if len(self.buf) < 6:
            return False
        if self.buf[:4] != CTRL_MAGIC_BYTES:
            return False

        typ = self.buf[4]
        ln = self.buf[5]
        need = 6 + ln
        if len(self.buf) < need:
            return False

        payload = bytes(self.buf[6:need])
        del self.buf[:need]

        if typ == CTRL_TYPE_SYNC:
            version = payload[0] if len(payload) >= 1 else 1
            chans   = payload[1] if len(payload) >= 2 else 4
            if chans <= 0:
                chans = 4

            prev_started = self.started
            prev_channels = self.channels
            prev_frame_bytes = self.frame_bytes

            self.channels = chans
            self.frame_bytes = 3 * self.channels + 1  # 关键修复：保持 13B/帧
            self.started = True

            # Periodic SYNC should NOT reset time/index. Only reset if:
            # - first SYNC
            # - stream format changed (channels/frame_bytes)
            if not prev_started:
                self.i_local = 0
            elif self.channels != prev_channels or self.frame_bytes != prev_frame_bytes:
                self.i_local = 0
                self.buf.clear()

            self.on_sync(version, self.channels)

        elif typ == CTRL_TYPE_TIME:
            uptime_ms = struct.unpack("<I", payload[0:4])[0] if len(payload) >= 4 else 0
            frame_cnt = struct.unpack("<I", payload[4:8])[0] if len(payload) >= 8 else 0
            # phase_t 仅用于显示/校验（真正 demux 用每帧 phase）
            phase_t = payload[8] if len(payload) >= 9 else 0xFF
            _ = phase_t
            self.on_time(uptime_ms, frame_cnt)

        return True

    def _consume_frames_from_prefix(self, upto: int):
        n = upto // self.frame_bytes
        used = 0
        for _ in range(n):
            base = used
            ch_counts: List[int] = []
            for _ch in range(self.channels):
                b0, b1, b2 = self.buf[base:base+3]
                ch_counts.append(parse_s24be(b0, b1, b2))
                base += 3
            phase = self.buf[base]  # 每帧 phase
            used += self.frame_bytes

            self.i_local += 1
            self.on_frame(self.i_local, ch_counts, phase)

        if used:
            del self.buf[:used]
        return used

    def feed(self, data: bytes):
        if not data:
            return
        self.buf.extend(data)

        # 防止未同步时无限增长
        if not self.started and len(self.buf) > 8192:
            del self.buf[:-1024]

        while True:
            if not self.started:
                idx = self.buf.find(CTRL_MAGIC_BYTES)
                if idx < 0:
                    return
                if idx > 0:
                    del self.buf[:idx]
                if not self._try_parse_control_at_0():
                    return
                continue

            # 优先尝试解析 control（对齐时）
            if self._try_parse_control_at_0():
                continue

            idx = self._find_magic_aligned()
            if idx == 0:
                # buf[0:4] 是 MAGIC，但 control 未完整，等待更多数据
                return
            elif idx > 0:
                used = self._consume_frames_from_prefix(idx)
                rem = idx - used
                if rem > 0:
                    del self.buf[:rem]
                continue
            else:
                n_full = len(self.buf) // self.frame_bytes
                if n_full == 0:
                    return
                self._consume_frames_from_prefix(n_full * self.frame_bytes)


# ---------------- Data model ----------------
class DataModel:
    def __init__(self, expected_sps: int, samp_dt: float, vref: Optional[float], gain: float, pd_agg_drdy: int = PD_AGG_DRDY):
        self.expected_sps = max(1, expected_sps)
        self.samp_dt = samp_dt
        self.vref = vref
        self.gain = gain
        self.pd_agg_drdy = self._norm_pd_agg_drdy(pd_agg_drdy)

        # Global, monotonic frame index (does not reset on periodic SYNC)
        self.i_global = 0
        self.i0_global = None
        
        self._last_good = [None]*CYCLE_STEPS
        self.SPIKE_TH_V = 0.05   # 50mV 门限，按你的实际幅度调

        # continuous channels CH5..CH8
        self.win_ch = [
            max(int(WINDOW_CH8 * self.expected_sps * 1.25), 1000),
            max(int(WINDOW_CH8 * self.expected_sps * 1.25), 1000),
            max(int(WINDOW_CH7 * self.expected_sps * 1.25), 1000),
            max(int(WINDOW_CH8 * self.expected_sps * 1.25), 1000),
        ]
        self.ch_bufs = [deque(maxlen=n) for n in self.win_ch]

        # demux buckets for PD channels (CH5..CH7): 5 phases
        # NOTE: In BTN4 (LED chase), effective bucket rate is ~ expected_sps / (CYCLE_STEPS * pd_agg_drdy)
        #       In BTN1 (single-phase), effective bucket rate is ~ expected_sps / pd_agg_drdy
        # Use a conservative buffer so pd_agg_drdy can be changed at runtime.
        # Use worst-case rate (PD_AGG_DRDY=1) so we can change pd_agg_drdy at runtime
        bucket_sps_per_phase = float(self.expected_sps)
        # Ensure buffer holds enough data for vital signs (RR needs ~60s)
        # Worst case: PD_AGG_DRDY=2, rate = expected_sps / (2 * CYCLE_STEPS)
        _vital_worst_rate = bucket_sps_per_phase / max(1, 2 * CYCLE_STEPS)
        _vital_min = int(VITAL_BUF_S * _vital_worst_rate * 1.2) if VITAL_ENABLE else 200
        self.win_bucket = max(int(WINDOW_CH7 * bucket_sps_per_phase * 1.25), _vital_min, 200)
        self.pd_buckets = [
            [deque(maxlen=self.win_bucket) for _ in range(CYCLE_STEPS)] for _ in range(3)
        ]

        # ---- DARK subtraction state (per PD channel) ----
        self.dark_subtract_enabled = bool(ENABLE_DARK_SUBTRACT)
        try:
            self._dark_median_n = int(DARK_BASELINE_MEDIAN_N)
        except Exception:
            self._dark_median_n = 1
        self._dark_median_n = max(1, min(25, self._dark_median_n))

        try:
            max_age_s = float(DARK_SUBTRACT_MAX_AGE_S)
        except Exception:
            max_age_s = 0.05
        max_age_s = max(0.0, max_age_s)
        self._dark_max_age_frames = int(round(max_age_s / max(float(self.samp_dt), 1e-12)))

        self._dark_last_i: List[Optional[int]] = [None, None, None]
        self._dark_last_raw: List[Optional[float]] = [None, None, None]
        self._dark_hist = [deque(maxlen=self._dark_median_n) for _ in range(3)]

        self.last_rx_ts = 0.0
        self.current_phase = 0xFF

        # ---- Low-pass filter state (for display streams only) ----
        # CH8 filter
        self.lpf_ch8_enabled = bool(ENABLE_CH8_LPF) and (CH8_LPF_CUTOFF_HZ is not None)
        if self.lpf_ch8_enabled:
            try:
                self.lpf_ch8_enabled = float(CH8_LPF_CUTOFF_HZ) > 0.0
            except Exception:
                self.lpf_ch8_enabled = False
        
        self._lpf_ch8 = ButterworthLowPass(CH8_LPF_CUTOFF_HZ, order=CH8_LPF_ORDER) if self.lpf_ch8_enabled else None
        self._lpf_ch8_prev_i: Optional[int] = None
        
        # PD filter (CH5/6/7)
        self.lpf_pd_enabled = bool(ENABLE_PD_LPF) and (PD_LPF_CUTOFF_HZ is not None)
        if self.lpf_pd_enabled:
            try:
                self.lpf_pd_enabled = float(PD_LPF_CUTOFF_HZ) > 0.0
            except Exception:
                self.lpf_pd_enabled = False

        self._lpf_pd = (
            [[ButterworthLowPass(PD_LPF_CUTOFF_HZ, order=PD_LPF_ORDER) for _ in range(CYCLE_STEPS)] for _ in range(3)]
            if self.lpf_pd_enabled else None
        )
        self._lpf_pd_prev_i = [[None for _ in range(CYCLE_STEPS)] for _ in range(3)]

        # --- phase-aggregation for PD buckets (CH5..CH7) ---
        self._pd_agg_phase = None                 # 当前正在累积的 phase(0..4)
        self._pd_agg_vals  = [[] for _ in range(3)]  # 暂存该 phase 的 PD 值（单位：volts）
        self._pd_agg_meta  = []                   # 暂存 (i_global, ts)

        # Peak analyzer for EMI analysis
        if PEAK_ANALYSIS_AVAILABLE:
            self.peak_analyzer = PeakAnalyzer(window_size=2000, analysis_interval=10.0)
            self.start_time = time.time()
        else:
            self.peak_analyzer = None

    @staticmethod
    def _norm_pd_agg_drdy(n: int) -> int:
        try:
            nn = int(n)
        except Exception:
            nn = int(PD_AGG_DRDY)
        if nn not in (2, 4):
            # Fallback logic
            nn = int(PD_AGG_DRDY) if int(PD_AGG_DRDY) in (2, 4) else 4
        return nn

    def set_pd_agg_drdy(self, n: int):
        nn = self._norm_pd_agg_drdy(n)
        if int(nn) == int(self.pd_agg_drdy):
            return
        self.pd_agg_drdy = int(nn)

        # Reset PD aggregation + display filters (rate changes)
        self._pd_agg_phase = None
        for v in self._pd_agg_vals:
            v.clear()
        self._pd_agg_meta.clear()

        # Reset DARK subtraction state
        for dq in self._dark_hist:
            dq.clear()
        self._dark_last_i = [None, None, None]
        self._dark_last_raw = [None, None, None]

        if self._lpf_pd is not None:
            for pd in range(3):
                for ph in range(CYCLE_STEPS):
                    self._lpf_pd[pd][ph].reset()
        self._lpf_pd_prev_i = [[None for _ in range(CYCLE_STEPS)] for _ in range(3)]

    def clear(self):
        for dq in self.ch_bufs:
            dq.clear()
        for ch in range(3):
            for dq in self.pd_buckets[ch]:
                dq.clear()
        self.current_phase = 0xFF

        self._pd_agg_phase = None
        for v in self._pd_agg_vals:
            v.clear()
        self._pd_agg_meta.clear()

        for dq in self._dark_hist:
            dq.clear()
        self._dark_last_i = [None, None, None]
        self._dark_last_raw = [None, None, None]

        self.i_global = 0
        self.i0_global = None

        if self._lpf_ch8 is not None:
            self._lpf_ch8.reset()
        self._lpf_ch8_prev_i = None

        if self._lpf_pd is not None:
            for pd in range(3):
                for ph in range(CYCLE_STEPS):
                    self._lpf_pd[pd][ph].reset()
        self._lpf_pd_prev_i = [[None for _ in range(CYCLE_STEPS)] for _ in range(3)]

    def append_frame(self, i_local: int, ch_counts: List[int], phase: int):
        # Use a global, monotonic index as the time base
        self.i_global += 1
        i_g = self.i_global
        if self.i0_global is None:
            self.i0_global = i_g

        # ch_counts: [CH5, CH6, CH7, CH8]
        raw = [ch_counts[i] if i < len(ch_counts) else 0 for i in range(4)]
        vals = [
            counts_to_volts(raw[i], self.vref, self.gain) if self.vref is not None else float(raw[i])
            for i in range(4)
        ]

        self.current_phase = phase

        # 最稳：直接用每帧 phase 做 bucket（0..4）
        if phase in (0, 1, 2, 3, 4):
            bucket = phase
        else:
            # fallback：若 phase 不可用（理论上不会），用全局帧号估计
            base = int(self.i0_global or 1)
            bucket = ((i_g - base) // STEP_FRAMES) % CYCLE_STEPS

        ts = time.time()
        # self._drdy_dump_maybe_capture(i_g, raw, vals, phase, ts)  <-- Removed

        # ---- PD buckets (CH5..CH7): aggregate N DRDY frames per point ----
        if bucket in (0, 1, 2, 3, 4):
            if self._pd_agg_phase != bucket:
                self._pd_agg_phase = bucket
                for v in self._pd_agg_vals:
                    v.clear()
                self._pd_agg_meta.clear()

            for pd in range(3):
                self._pd_agg_vals[pd].append(vals[pd])
            self._pd_agg_meta.append((i_g, ts))

            agg_n = int(self.pd_agg_drdy or 1)
            agg_n = max(1, min(int(STEP_FRAMES), agg_n))
            if len(self._pd_agg_meta) >= agg_n:
                i_mid, ts_mid = self._pd_agg_meta[-1]
                for pd in range(3):
                    vv = self._pd_agg_vals[pd]
                    # Save the LAST (Nth) DRDY value instead of averaging
                    # This gives more stable data (e.g., 2nd DRDY after LED stabilizes)
                    y_raw = vv[-1] if vv else 0.0

                    # Matlab-style DARK subtraction: y_led - y_dark
                    # Only apply for LED buckets (0..3). DARK bucket(4) updates baseline.
                    y_val = y_raw
                    if self.dark_subtract_enabled:
                        if int(bucket) == 4:
                            self._dark_last_raw[pd] = float(y_raw)
                            self._dark_last_i[pd] = int(i_mid)
                            self._dark_hist[pd].append(float(y_raw))
                        else:
                            dark_i = self._dark_last_i[pd]
                            if dark_i is not None:
                                age = int(i_mid) - int(dark_i)
                            else:
                                age = None
                            if age is not None and age >= 0 and age <= int(self._dark_max_age_frames):
                                if len(self._dark_hist[pd]) > 0:
                                    dark_base = float(np.median(np.asarray(self._dark_hist[pd], dtype=np.float64)))
                                else:
                                    dark_base = self._dark_last_raw[pd]
                                if dark_base is not None and math.isfinite(float(dark_base)):
                                    y_val = float(y_raw) - float(dark_base)

                    if self._lpf_pd is not None:
                        prev_i = self._lpf_pd_prev_i[pd][bucket]
                        di = int(i_mid - prev_i) if prev_i is not None else 0
                        dt = (float(di) * float(self.samp_dt)) if di > 0 else float(self.samp_dt)
                        y_val = self._lpf_pd[pd][bucket].update(y_val, dt)
                        self._lpf_pd_prev_i[pd][bucket] = int(i_mid)
                    self.pd_buckets[pd][bucket].append((i_mid, y_val, ts_mid))

                for v in self._pd_agg_vals:
                    v.clear()
                self._pd_agg_meta.clear()
        
        # CH5..CH7: keep raw (do not mix phases). CH8: optionally filtered for display.
        for ch in range(3):
            self.ch_bufs[ch].append((i_g, vals[ch], ts))

        ch8_y = vals[3]
        if self._lpf_ch8 is not None:
            prev_i = self._lpf_ch8_prev_i
            di = int(i_g - prev_i) if prev_i is not None else 0
            dt = (float(di) * float(self.samp_dt)) if di > 0 else float(self.samp_dt)
            ch8_y = self._lpf_ch8.update(ch8_y, dt)
            self._lpf_ch8_prev_i = int(i_g)
        self.ch_bufs[3].append((i_g, ch8_y, ts))

        # Peak analysis for EMI detection
        if hasattr(self, 'peak_analyzer') and self.peak_analyzer and phase in (0, 1, 2, 3, 4):
            current_time = ts - self.start_time
            ch7_uv = vals[2] * 1e6  # CH7 voltage in microvolts
            self.peak_analyzer.add_sample(phase, ch7_uv, current_time)

        self.last_rx_ts = ts

    def get_window_ch(self, ch_idx: int):
        data = list(self.ch_bufs[ch_idx])
        if not data:
            return np.array([]), np.array([]), np.array([])
        idxs = np.array([i for (i, _, __) in data], dtype=np.int64)
        ys   = np.array([y for (_, y, __) in data], dtype=np.float32)
        i0 = int(self.i0_global) if self.i0_global is not None else int(idxs[0])
        xs   = (idxs - i0) * self.samp_dt
        return xs, ys, idxs

    def get_window_pd_bucket(self, pd_idx: int, phase_idx: int):
        if not (0 <= int(pd_idx) < 3) or not (0 <= int(phase_idx) < CYCLE_STEPS):
            return np.array([]), np.array([]), np.array([])
        data = list(self.pd_buckets[int(pd_idx)][int(phase_idx)])
        if not data:
            return np.array([]), np.array([]), np.array([])
        idxs = np.array([i for (i, _, __) in data], dtype=np.int64)
        ys   = np.array([y for (_, y, __) in data], dtype=np.float32)
        i0 = int(self.i0_global) if self.i0_global is not None else int(idxs[0])
        xs = (idxs - i0) * self.samp_dt
        return xs, ys, idxs


# ---------------- Vital signs estimation ----------------
class VitalSignsEstimator:
    """Lightweight real-time HR and RR estimator for PPG signals."""

    def __init__(self):
        # Results: [pd][phase] = (bpm, confident: bool, ...) or None
        self.hr = [[None] * 4 for _ in range(3)]
        self.rr = [[None] * 4 for _ in range(3)]
        # Perfusion Index (%): [pd][phase] = float or None
        self.pi = [[None] * 4 for _ in range(3)]

    def compute_pi(self, ys: np.ndarray, fs: float) -> Optional[float]:
        """Compute PI (Perfusion Index) from a PPG window.

        PI = AC_rms / DC_level * 100%
        - AC: RMS of HR-band component
        - DC: mean(|signal|) proxy (robust even if bipolar)
        """
        try:
            fs_f = float(fs)
        except Exception:
            return None
        if (not math.isfinite(fs_f)) or fs_f <= 0.0:
            return None

        min_n = int(2.0 * fs_f)
        if ys.size < min_n:
            return None

        y = ys.astype(np.float64, copy=False)
        y = y[np.isfinite(y)]
        if y.size < min_n:
            return None

        y_clip = self._mad_clip(y, k=6.0)
        dc_level = float(np.mean(np.abs(y_clip)))
        if (not math.isfinite(dc_level)) or dc_level <= 1e-12:
            return None

        y0 = y_clip - float(np.mean(y_clip))

        try:
            hr_lo, hr_hi = VITAL_HR_BAND_HZ
            hr_lo = float(hr_lo)
            hr_hi = float(hr_hi)
        except Exception:
            hr_lo, hr_hi = 0.7, 4.0
        hr_lo = max(0.05, hr_lo)
        hr_hi = min(hr_hi, 0.45 * fs_f)
        if hr_hi <= hr_lo:
            return None

        if _SCIPY_OK:
            try:
                sos = _sp_butter(4, [hr_lo, hr_hi], btype="bandpass", fs=fs_f, output="sos")
                ac = _sp_sosfiltfilt(sos, y0)
            except Exception:
                return None
        else:
            ac = self._fft_bandpass(y0, fs_f, hr_lo, hr_hi)

        ac_rms = float(np.sqrt(np.mean(np.square(ac)))) if ac.size else 0.0
        pi_pct = 100.0 * ac_rms / max(dc_level, 1e-12)
        return float(pi_pct) if math.isfinite(pi_pct) else None

    # ---- HR ----
    def compute_hr(self, ys: np.ndarray, fs: float):
        """Compute HR from a PPG window.

        Based on the legacy Matlab flow:
          DARK subtraction (done upstream) -> low-pass (~5 Hz) -> high-pass (~0.7–0.9 Hz) -> findpeaks -> HR.

        Returns: (hr_bpm, confident, pi_pct) or None.
        """
        try:
            fs_f = float(fs)
        except Exception:
            return None
        if (not math.isfinite(fs_f)) or fs_f <= 0.0:
            return None

        min_n = int(2.5 * fs_f)  # ~2.5s minimum: captures 3+ beats at 72 BPM
        if ys.size < min_n:
            return None

        y = ys.astype(np.float64, copy=False)
        y = y[np.isfinite(y)]
        if y.size < min_n:
            return None

        # Robust pre-clip to reduce ringing from transient spikes
        y_clip = self._mad_clip(y, k=6.0)
        y0 = y_clip - float(np.mean(y_clip))

        # Bandpass HR band
        try:
            hr_lo, hr_hi = VITAL_HR_BAND_HZ
            hr_lo = float(hr_lo)
            hr_hi = float(hr_hi)
        except Exception:
            hr_lo, hr_hi = 0.7, 4.0
        hr_lo = max(0.05, hr_lo)
        hr_hi = min(hr_hi, 0.45 * fs_f)
        if hr_hi <= hr_lo:
            return None

        if _SCIPY_OK:
            try:
                sos = _sp_butter(4, [hr_lo, hr_hi], btype="bandpass", fs=fs_f, output="sos")
                filt = _sp_sosfiltfilt(sos, y0)
            except Exception:
                return None
        else:
            filt = self._fft_bandpass(y0, fs_f, hr_lo, hr_hi)

        # ---- PI (Perfusion Index) ----
        # PI = AC_rms / DC_level * 100%
        # Use mean(|y|) as a robust DC proxy (works even if the signal is bipolar).
        dc_level = float(np.mean(np.abs(y_clip)))
        ac_rms = float(np.sqrt(np.mean(np.square(filt)))) if filt.size else 0.0
        pi_pct = (100.0 * ac_rms / max(dc_level, 1e-12)) if math.isfinite(dc_level) else 0.0
        if pi_pct < float(VITAL_PI_MIN_PCT):
            return None

        # ---- SNR (Welch peak / median floor, in-band) ----
        snr_db = self._band_snr_db(filt, fs_f, hr_lo, min(hr_hi, 4.0))
        sqi_ok = snr_db >= 3.0

        # Peak detection
        peaks = self._detect_peaks(filt, int(0.25 * fs_f))
        if len(peaks) < 3:
            return None

        # IBI
        ibis = np.diff(peaks) / fs_f
        ibis = ibis[(ibis >= 0.25) & (ibis <= 2.0)]
        if len(ibis) < 2:
            return None

        # Outlier removal: ±30% of median
        med = float(np.median(ibis))
        ibis = ibis[np.abs(ibis - med) <= 0.3 * med]
        if len(ibis) < 2:
            return None

        hr = 60.0 / float(np.median(ibis))
        if not (40.0 <= hr <= 220.0):
            return None
        cv = float(np.std(ibis) / np.mean(ibis)) if np.mean(ibis) > 0 else 1.0
        confident = (cv < 0.20) and sqi_ok
        # Always return estimate (even if not confident); caller shows '?' when not confident.
        # Non-confident results are far better than '--' when signal is partially good.
        # The SQI gate in _update_vital_hr already blocks truly bad signals.
        return (hr, confident, pi_pct)

    def compute_sqi_fast(self, ys: np.ndarray, fs: float) -> bool:
        """Fast signal quality check on a SHORT recent window (e.g. last 3s).

        Returns True  = signal is good enough to trust HR.
        Returns False = signal is bad  → caller should reset HR to None ('--').

        Checks (inspired by EXP2022 sqi.py):
          1. PI (perfusion index) above a low threshold.
          2. Welch in-band SNR >= VITAL_SQI_SNR_MIN dB.
        The short window makes this react within ~1–2 update cycles after the
        finger moves (~1–3 seconds), not 10 seconds.
        """
        try:
            fs_f = float(fs)
        except Exception:
            return False
        if not math.isfinite(fs_f) or fs_f <= 0.0:
            return False

        min_n = int(2.0 * fs_f)  # need at least 2s
        if ys.size < min_n:
            return False

        y = ys.astype(np.float64, copy=False)
        y = y[np.isfinite(y)]
        if y.size < min_n:
            return False

        # ---- PI gate (fast) ----
        y_clip = self._mad_clip(y, k=6.0)
        dc_level = float(np.mean(np.abs(y_clip)))
        if not math.isfinite(dc_level) or dc_level < 1e-12:
            return False

        try:
            hr_lo, hr_hi = VITAL_HR_BAND_HZ
            hr_lo = max(0.05, float(hr_lo))
            hr_hi = min(float(hr_hi), 0.45 * fs_f)
        except Exception:
            hr_lo, hr_hi = 0.7, 4.0
        if hr_hi <= hr_lo:
            return False

        if _SCIPY_OK:
            try:
                sos = _sp_butter(2, [hr_lo, hr_hi], btype="bandpass", fs=fs_f, output="sos")
                ac = _sp_sosfiltfilt(sos, y_clip - float(np.mean(y_clip)))
            except Exception:
                return False
        else:
            ac = self._fft_bandpass(y_clip - float(np.mean(y_clip)), fs_f, hr_lo, hr_hi)

        ac_rms = float(np.sqrt(np.mean(np.square(ac)))) if ac.size else 0.0
        pi_pct = 100.0 * ac_rms / max(dc_level, 1e-12)
        if pi_pct < float(VITAL_SQI_PI_MIN):
            return False

        # ---- Welch SNR gate ----
        snr_db = self._band_snr_db(ac, fs_f, hr_lo, min(hr_hi, 4.0))
        return snr_db >= float(VITAL_SQI_SNR_MIN)

    # ---- RR ----
    def compute_rr(self, ys: np.ndarray, fs: float):
        """Compute RR from PPG window (baseline-wander / low-frequency content).

        Legacy Matlab reference used: low-pass ~1 Hz + peak tracking.
        Here we combine:
          - Welch PSD peak in RR band
          - time-domain peak-to-peak periods (if enough peaks)

        Returns: (rr_bpm, confident, snr_db) or None.
        """
        try:
            fs_f = float(fs)
        except Exception:
            return None
        if (not math.isfinite(fs_f)) or fs_f <= 0.0:
            return None

        min_n = int(20.0 * fs_f)
        if ys.size < min_n:
            return None

        y = ys.astype(np.float64, copy=False)
        y = y[np.isfinite(y)]
        if y.size < min_n:
            return None

        y0 = self._mad_clip(y, k=6.0)
        y0 = y0 - float(np.mean(y0))

        # Pre-filter before decimation to reduce HF aliasing into the RR band.
        lp_cut = min(2.0, 0.45 * fs_f)
        if _SCIPY_OK:
            try:
                sos_lp = _sp_butter(2, lp_cut, btype="lowpass", fs=fs_f, output="sos")
                y_lp = _sp_sosfiltfilt(sos_lp, y0)
            except Exception:
                y_lp = y0
        else:
            y_lp = y0

        # Decimate to ~10 Hz (after low-pass)
        dec = max(1, int(fs_f / 10.0))
        y_dec = y_lp[::dec]
        fs_dec = fs_f / float(dec)
        n_dec = int(y_dec.size)
        if n_dec < 64:
            return None

        # Bandpass RR band
        try:
            rr_lo, rr_hi = VITAL_RR_BAND_HZ
            rr_lo = float(rr_lo)
            rr_hi = float(rr_hi)
        except Exception:
            rr_lo, rr_hi = 0.1, 0.7
        rr_lo = max(0.02, rr_lo)
        rr_hi = min(rr_hi, 0.45 * fs_dec)
        if rr_hi <= rr_lo:
            return None

        if _SCIPY_OK:
            try:
                sos = _sp_butter(2, [rr_lo, rr_hi], btype="bandpass", fs=fs_dec, output="sos")
                resp = _sp_sosfiltfilt(sos, y_dec)
            except Exception:
                return None
        else:
            resp = self._fft_bandpass(y_dec, fs_dec, rr_lo, rr_hi)

        # Welch PSD
        nperseg = min(n_dec, max(64, int(30 * fs_dec)))
        if _SCIPY_OK:
            try:
                freqs, psd = _sp_welch(resp, fs=fs_dec, nperseg=nperseg, noverlap=nperseg // 2)
            except Exception:
                return None
        else:
            freqs, psd = self._welch_np(resp, fs_dec, nperseg)

        mask = (freqs >= rr_lo) & (freqs <= rr_hi)
        if not np.any(mask):
            return None
        psd_b = psd[mask]
        f_b = freqs[mask]
        if len(psd_b) < 2:
            return None

        pk = int(np.argmax(psd_b))
        fp = float(f_b[pk])
        floor = float(np.median(psd_b))
        snr_lin = float(psd_b[pk]) / max(floor, 1e-18)
        snr_db = 10.0 * math.log10(max(snr_lin, 1e-18))
        rr_psd = 60.0 * fp

        # Time-domain peaks as a sanity check (Matlab-like)
        rr_td = None
        try:
            min_dist = int(fs_dec * 60.0 / 40.0)  # RR max 40 bpm
            peaks = self._detect_peaks(resp, max(1, min_dist))
            if peaks.size >= 3:
                periods = np.diff(peaks) / fs_dec
                periods = periods[(periods >= (60.0 / 40.0)) & (periods <= (60.0 / 4.0))]
                if periods.size >= 2:
                    rr_td = 60.0 / float(np.median(periods))
        except Exception:
            rr_td = None

        rr = float(rr_psd)
        if rr < 4.0 or rr > 40.0:
            return None

        agree = True
        if rr_td is not None and math.isfinite(rr_td):
            agree = (abs(rr_td - rr) / max(rr, 1e-9)) <= 0.20

        confident = (snr_db >= 3.0) and agree
        return (rr, confident, snr_db)

    # ---- helpers ----
    @staticmethod
    def _mad_clip(y: np.ndarray, k: float = 6.0) -> np.ndarray:
        """Clip extreme outliers using MAD (robust, preserves overall waveform)."""
        if y.size < 3:
            return y
        med = float(np.median(y))
        mad = float(np.median(np.abs(y - med)))
        if mad < 1e-12:
            return y
        bound = float(k) * mad
        return np.clip(y, med - bound, med + bound)

    @staticmethod
    def _band_snr_db(sig: np.ndarray, fs: float, lo: float, hi: float) -> float:
        """Welch in-band SNR estimate: 10log10(P_peak / median(P_band))."""
        if sig.size < 64 or fs <= 0.0 or (hi <= lo):
            return -99.0
        n = int(sig.size)
        nperseg = min(n, max(64, int(10.0 * fs)))
        if _SCIPY_OK:
            try:
                freqs, psd = _sp_welch(sig, fs=fs, nperseg=nperseg, noverlap=nperseg // 2)
            except Exception:
                return -99.0
        else:
            freqs, psd = VitalSignsEstimator._welch_np(sig, fs, nperseg)

        mask = (freqs >= lo) & (freqs <= hi)
        if not np.any(mask):
            return -99.0
        band = psd[mask]
        if band.size < 2:
            return -99.0
        p_peak = float(np.max(band))
        p_floor = float(np.median(band))
        return 10.0 * math.log10(max(p_peak, 1e-18) / max(p_floor, 1e-18))

    @staticmethod
    def _detect_peaks(y: np.ndarray, min_dist: int = 1) -> np.ndarray:
        """Robust peak detection using percentile-based threshold.

        Uses IQR instead of max-min to avoid threshold inflation from
        photodiode transient spikes. Pre-clips outliers using MAD.
        """
        n = len(y)
        if n < 3:
            return np.array([], dtype=int)

        # Pre-clip outliers using MAD (Median Absolute Deviation)
        med_val = float(np.median(y))
        mad = float(np.median(np.abs(y - med_val)))
        if mad < 1e-12:
            mad = float(np.std(y)) * 0.6745
        clip_bound = max(mad * 5.0, 1e-9)
        y_clean = np.clip(y, med_val - clip_bound, med_val + clip_bound)

        # Percentile-based threshold (robust to remaining outliers)
        p75 = float(np.percentile(y_clean, 75))
        p25 = float(np.percentile(y_clean, 25))
        iqr = max(p75 - p25, 1e-12)
        th = med_val + 0.3 * iqr
        prom = 0.2 * iqr

        if _SCIPY_OK:
            try:
                peaks, _ = _sp_find_peaks(y_clean, height=th, distance=min_dist, prominence=prom)
                return peaks
            except Exception:
                pass
        # manual fallback
        peaks = []
        for i in range(1, n - 1):
            if y_clean[i] > th and y_clean[i] > y_clean[i - 1] and y_clean[i] > y_clean[i + 1]:
                if not peaks or (i - peaks[-1]) >= min_dist:
                    peaks.append(i)
        return np.array(peaks, dtype=int)

    @staticmethod
    def _fft_bandpass(sig: np.ndarray, fs: float, lo: float, hi: float) -> np.ndarray:
        n = len(sig)
        if n < 4:
            return sig.copy()
        w = np.hanning(n)
        ec = max(1e-12, float(np.sqrt(np.mean(w ** 2))))
        fft = np.fft.rfft(sig * w)
        freqs = np.fft.rfftfreq(n, d=1.0 / fs)
        mask = np.zeros_like(freqs)
        mask[(freqs >= lo) & (freqs <= hi)] = 1.0
        fft *= mask
        return np.fft.irfft(fft, n=n) / ec

    @staticmethod
    def _welch_np(x: np.ndarray, fs: float, nperseg: int):
        noverlap = nperseg // 2
        step = nperseg - noverlap
        n_seg = max(1, (len(x) - nperseg) // step + 1)
        window = np.hanning(nperseg)
        nfft = nperseg // 2 + 1
        psd = np.zeros(nfft)
        for s in range(n_seg):
            seg = x[s * step: s * step + nperseg]
            if len(seg) < nperseg:
                break
            ft = np.fft.rfft(seg * window)
            psd += np.abs(ft) ** 2
        ws = float(np.sum(window ** 2))
        if n_seg > 0 and ws > 0:
            psd /= (n_seg * fs * ws)
        return np.fft.rfftfreq(nperseg, d=1.0 / fs), psd


# ---------------- PyQtGraph frontend ----------------
class PgFrontend(QtWidgets.QMainWindow):
    def __init__(self, model: DataModel, stop_evt: Optional["Event"] = None):
        super().__init__()
        self._stop_evt = stop_evt  # used to detect acquisition stopped immediately
        self.model = model
        self.paused = False
        self.view_mode = 3  # 0:CH5 1:CH6 2:CH7 3:ALL (default: show all)
        self.show_dark = False  # bottom plot: CH8 (default) <-> DARK bucket

        self.setWindowTitle("Receiver [PG]")

        self.win = pg.GraphicsLayoutWidget()
        self.setCentralWidget(self.win)

        # LED windows (2 rows x 2 cols): LED1..LED4
        self.led_plots = [
            self.win.addPlot(row=0, col=0, colspan=2),
            self.win.addPlot(row=0, col=2, colspan=2),
            self.win.addPlot(row=1, col=0, colspan=2),
            self.win.addPlot(row=1, col=2, colspan=2),
        ]

        # Bottom: CH8 continuous (colspan 4)
        self.p_ch8 = self.win.addPlot(row=2, col=0, colspan=4)

        for p in self.led_plots:
            p.showGrid(x=True, y=True)
            p.setClipToView(True)
            p.setDownsampling(mode=PG_DOWNSAMPLE_LED)

        self.p_ch8.showGrid(x=True, y=True)
        self.p_ch8.setClipToView(True)
        self.p_ch8.setDownsampling(mode=PG_DOWNSAMPLE_CH8)

        # Curves for LED windows: 3 PD channels (CH5..CH7) per LED
        self._pd_names = ["CH5", "CH6", "CH7"]
        self._pd_pens = [
            pg.mkPen('#1f77b4', width=2),  # CH5
            pg.mkPen('#2ca02c', width=2),  # CH6
            pg.mkPen('#d62728', width=2),  # CH7
        ]
        self.led_curves = []  # [phase0..3][pd0..2]
        for phase, p in enumerate(self.led_plots):
            p.addLegend(offset=(10, 10))
            curves = []
            for pd_idx, name in enumerate(self._pd_names):
                curves.append(p.plot(pen=self._pd_pens[pd_idx], name=name))
            self.led_curves.append(curves)

        self.c_ch8 = self.p_ch8.plot(pen=pg.mkPen('k', width=2), name="CH8")

        # DARK bucket curves (phase=4): reuse bottom plot area, toggled via key '0'
        self.dark_legend = self.p_ch8.addLegend(offset=(10, 10))
        self.dark_curves = []
        for pd_idx, name in enumerate(self._pd_names):
            self.dark_curves.append(self.p_ch8.plot(pen=self._pd_pens[pd_idx], name=name))

        # CH8 Y range: default to auto-range (like LED windows).
        if CH8_AUTORANGE_Y:
            try:
                self.p_ch8.enableAutoRange(axis="y", enable=True)
                self.p_ch8.setAutoVisible(y=True)
            except Exception:
                pass
        elif VREF is not None:
            vmax = VREF / max(GAIN, 1e-12)
            self.p_ch8.setYRange(-vmax * 1.05, +vmax * 1.05)

        # shortcuts: 1/2/3 select CH5/6/7, 4 = overlay all PD channels
        QtGui.QShortcut(QtGui.QKeySequence('1'), self, activated=lambda: self.set_view_mode(0))
        QtGui.QShortcut(QtGui.QKeySequence('2'), self, activated=lambda: self.set_view_mode(1))
        QtGui.QShortcut(QtGui.QKeySequence('3'), self, activated=lambda: self.set_view_mode(2))
        QtGui.QShortcut(QtGui.QKeySequence('4'), self, activated=lambda: self.set_view_mode(3))
        QtGui.QShortcut(QtGui.QKeySequence('0'), self, activated=self.toggle_bottom_mode)
        QtGui.QShortcut(QtGui.QKeySequence('d'), self, activated=self.cycle_pd_agg_drdy)
        QtGui.QShortcut(QtGui.QKeySequence('P'), self, activated=self.toggle_pause)

        # ---- Vital signs ----
        self.vital = VitalSignsEstimator() if VITAL_ENABLE else None
        self._vital_tick = 0
        self._hr_slot = 0   # round-robin: 0..11 (3 pd × 4 phase)
        self._rr_slot = 0
        self._hr_interval = max(1, int(VITAL_HR_UPDATE * 1000 / 30))  # ticks between HR updates
        self._rr_interval = max(1, int(VITAL_RR_UPDATE * 1000 / 30))  # ticks between RR updates

        self.timer = QtCore.QTimer(self)
        self.timer.timeout.connect(self.refresh)
        self.timer.start(30)

        self.update_titles()

    def update_titles(self):
        if self.view_mode in (0, 1, 2):
            view_lab = self._pd_names[self.view_mode]
        else:
            view_lab = "CH5+CH6+CH7"

        for phase, p in enumerate(self.led_plots):
            vital_str = self._format_vital(phase)
            p.setTitle(f"{STEP_LABELS[phase]}  [{view_lab}]  {vital_str}", size="18pt")

        if self.show_dark:
            self.p_ch8.setTitle(f"DARK  [{view_lab}]", size="18pt")
        else:
            self.p_ch8.setTitle("CH8", size="18pt")

        self.setWindowTitle(
            f"{TRANSPORT.upper()} Receiver [PG]  view={view_lab}  pd_agg={int(self.model.pd_agg_drdy)}DRDY  bottom={'DARK' if self.show_dark else 'CH8'}"
        )

        # Toggle curve visibility according to view mode
        for phase in range(4):
            for pd in range(3):
                visible = (self.view_mode == 3) or (pd == self.view_mode)
                self.led_curves[phase][pd].setVisible(visible)
        self.c_ch8.setVisible(not self.show_dark)
        self.dark_legend.setVisible(bool(self.show_dark))
        for pd in range(3):
            visible = self.show_dark and ((self.view_mode == 3) or (pd == self.view_mode))
            self.dark_curves[pd].setVisible(visible)

        # CH8 Y range handling when switching modes
        if self.show_dark:
            # DARK view uses manual y-range in refresh()
            if CH8_AUTORANGE_Y:
                try:
                    self.p_ch8.enableAutoRange(axis="y", enable=False)
                except Exception:
                    pass
        else:
            if CH8_AUTORANGE_Y:
                try:
                    self.p_ch8.enableAutoRange(axis="y", enable=True)
                    self.p_ch8.setAutoVisible(y=True)
                except Exception:
                    pass
            elif VREF is not None:
                vmax = VREF / max(GAIN, 1e-12)
                self.p_ch8.setYRange(-vmax * 1.05, +vmax * 1.05)

    def _format_vital(self, phase: int) -> str:
        """Format HR/RR string for a given LED phase."""
        if not self.vital or phase >= 4:
            return ""
        parts = []
        # HR
        if self.view_mode == 3:  # ALL: median of 3 channels
            hrs = [self.vital.hr[pd][phase] for pd in range(3) if self.vital.hr[pd][phase] is not None]
            if hrs:
                vals = [h[0] for h in hrs]
                conf = all(h[1] for h in hrs)
                parts.append(f"HR:{np.median(vals):.0f}{'' if conf else '?'}")
            else:
                parts.append("HR:--")
        else:
            r = self.vital.hr[self.view_mode][phase]
            parts.append(f"HR:{r[0]:.0f}{'' if r[1] else '?'}" if r else "HR:--")
        # RR
        if self.view_mode == 3:
            rrs = [self.vital.rr[pd][phase] for pd in range(3) if self.vital.rr[pd][phase] is not None]
            if rrs:
                vals = [r[0] for r in rrs]
                conf = all(r[1] for r in rrs)
                parts.append(f"RR:{np.median(vals):.0f}{'' if conf else '?'}")
            else:
                parts.append("RR:--")
        else:
            r = self.vital.rr[self.view_mode][phase]
            parts.append(f"RR:{r[0]:.0f}{'' if r[1] else '?'}" if r else "RR:--")

        # PI
        if hasattr(self.vital, "pi"):
            if self.view_mode == 3:
                pis = [self.vital.pi[pd][phase] for pd in range(3) if self.vital.pi[pd][phase] is not None]
                parts.append(f"PI:{np.median(pis):.1f}%" if pis else "PI:--")
            else:
                p = self.vital.pi[self.view_mode][phase]
                parts.append(f"PI:{float(p):.1f}%" if p is not None else "PI:--")
        return "  ".join(parts)

    def _get_pd_tail(self, pd: int, phase: int, window_s: float):
        """Extract last ~window_s seconds from one (pd, phase) bucket.

        Returns:
          ys: np.ndarray (float64)
          fs_est: float (Hz), estimated from the median sample spacing in this slice.

        Note: pd_buckets timestamps are derived from the global ADC frame index,
        so this works both for LED-chase mode and single-phase modes.
        """
        buf = self.model.pd_buckets[pd][phase]
        blen = len(buf)
        if blen < 2:
            return np.array([], dtype=np.float64), 0.0

        try:
            w = float(window_s)
        except Exception:
            w = 0.0
        if (not math.isfinite(w)) or w <= 0.0:
            return np.array([], dtype=np.float64), 0.0

        dt = max(float(self.model.samp_dt), 1e-12)
        i_last = int(buf[-1][0])
        i_cut = int(i_last - round(w / dt))

        # Find the first index >= i_cut (scan backwards; window is small).
        start = blen - 1
        while start > 0 and int(buf[start][0]) >= i_cut:
            start -= 1
        if int(buf[start][0]) < i_cut:
            start += 1
        take = blen - start
        if take <= 1:
            return np.array([], dtype=np.float64), 0.0

        idxs = np.empty(take, dtype=np.int64)
        ys = np.empty(take, dtype=np.float64)
        for k in range(take):
            i_g, y_val, _ts = buf[start + k]
            idxs[k] = int(i_g)
            ys[k] = float(y_val)

        # Estimate fs from median dt between bucket samples.
        di = np.diff(idxs)
        di = di[di > 0]
        if di.size == 0:
            fs_est = 0.0
        else:
            med_di = float(np.median(di))
            fs_est = (1.0 / (med_di * dt)) if med_di > 0 else 0.0
        return ys, float(fs_est)

    def _update_vital_hr(self, pd: int, phase: int):
        """Compute HR for one (pd, phase) slot.

        Two-stage approach:
          Stage 1 (fast SQI gate, last VITAL_SQI_WINDOW s):
            If signal quality is poor → immediately reset HR to None (shows '--').
            This reacts within 1–2 update cycles (~1–3 s) when finger moves.
          Stage 2 (full HR estimation, last VITAL_HR_WINDOW s):
            Only runs when SQI gate passes. Stores result only when confident.
        """
        # ---- Stage 1: fast SQI gate on recent short window ----
        ys_short, fs_short = self._get_pd_tail(pd, phase, VITAL_SQI_WINDOW)
        if ys_short.size == 0 or fs_short <= 0.0:
            # Not enough data yet; leave existing value
            return
        try:
            signal_ok = self.vital.compute_sqi_fast(ys_short, fs_short)
        except Exception:
            signal_ok = False

        if not signal_ok:
            # Signal is bad → immediately invalidate so display shows '--'
            self.vital.hr[pd][phase] = None
            self.vital.pi[pd][phase] = None
            return

        # ---- Stage 2: full HR computation on longer window ----
        ys, fs = self._get_pd_tail(pd, phase, VITAL_HR_WINDOW)
        if ys.size == 0 or fs <= 0.0:
            return
        try:
            pi = self.vital.compute_pi(ys, fs)
        except Exception:
            pi = None
        if pi is not None:
            self.vital.pi[pd][phase] = float(pi)
        result = self.vital.compute_hr(ys, fs)
        if result is not None:
            # compute_hr already refuses to return non-confident results
            self.vital.hr[pd][phase] = result

    def _update_vital_rr(self, pd: int, phase: int):
        """Compute RR for one (pd, phase) slot."""
        ys, fs = self._get_pd_tail(pd, phase, VITAL_RR_WINDOW)
        if ys.size == 0 or fs <= 0.0:
            return
        min_n = int(20.0 * float(fs))
        if ys.size < min_n:
            return
        result = self.vital.compute_rr(ys, fs)
        if result is not None:
            self.vital.rr[pd][phase] = result

    def set_view_mode(self, mode: int):
        self.view_mode = int(mode) % 4
        self.update_titles()

    def toggle_pause(self):
        self.paused = not self.paused
        print(f"[info] paused={self.paused}")

    def toggle_bottom_mode(self):
        self.show_dark = not self.show_dark
        self.p_ch8.setDownsampling(mode=PG_DOWNSAMPLE_LED if self.show_dark else PG_DOWNSAMPLE_CH8)
        print(f"[info] bottom={'DARK' if self.show_dark else 'CH8'}")
        self.update_titles()

    def cycle_pd_agg_drdy(self):
        cur = int(getattr(self.model, "pd_agg_drdy", PD_AGG_DRDY) or 4)
        # Toggle between 4 and 2
        # 4: save 4th DRDY (most stable)
        # 2: save 2nd & 4th DRDY (semi-stable, higher rate)
        nxt = 2 if cur >= 4 else 4
        self.model.set_pd_agg_drdy(nxt)
        mode_desc = "4th DRDY (most stable)" if nxt == 4 else "2nd/4th DRDY (semi-stable)"
        print(f"[info] pd_agg_drdy={int(self.model.pd_agg_drdy)} - {mode_desc} (press 'd' to toggle 4<->2)")
        self.update_titles()

    def _pd_display(self, ys: np.ndarray) -> np.ndarray:
        if ys.size == 0:
            return ys
        # AC-couple
        if PD_AC_COUPLE:
            try:
                base = float(np.nanmedian(ys))
            except Exception:
                base = 0.0
            if np.isfinite(base):
                ys = ys - base
        # Amplification (if enabled)
        if ENABLE_CH567_AMPLIFY:
            ys = ys * float(CH567_AMPLIFY_FACTOR)
        return ys

    @staticmethod
    def _mad_despike(y: np.ndarray, mad_k: float, win: int) -> np.ndarray:
        """Vectorised rolling-median MAD-based spike gate.

        Uses scipy.ndimage.median_filter (C-level) when available for ~100x
        speed-up vs a Python loop. Falls back to global MAD otherwise.

        For each sample: if |y[i] - local_median| > mad_k * local_MAD → NaN.
        """
        n = int(y.size)
        if n < 3 or mad_k <= 0:
            return y

        out = y.astype(np.float64, copy=True)

        try:
            from scipy.ndimage import median_filter as _mf
            # median_filter pads with 'reflect' by default – fine for spike detection.
            win_i = max(3, int(win) | 1)   # ensure odd
            rolling_med = _mf(out, size=win_i, mode='reflect')
            residual = np.abs(out - rolling_med)
            rolling_mad = _mf(residual, size=win_i, mode='reflect')
            rolling_mad = np.where(rolling_mad < 1e-12, np.nan, rolling_mad)
            with np.errstate(invalid='ignore'):
                out[residual > mad_k * rolling_mad] = np.nan
        except Exception:
            # Fallback: global median/MAD – not rolling, but still fast & useful.
            finite = out[np.isfinite(out)]
            if finite.size < 3:
                return out
            med = float(np.median(finite))
            mad = float(np.median(np.abs(finite - med)))
            if mad < 1e-12:
                return out
            out[np.abs(out - med) > mad_k * mad] = np.nan

        return out

    def _fix_glitches(self, ys: np.ndarray, dv_frac: float, dv_abs: Optional[float], max_len: int, fix: str,
                      mad_k: Optional[float] = None, mad_win: int = 31) -> np.ndarray:
        """
        Display-only glitch fix for occasional spikes.

        Detects:
          - 1-point glitches (big jump to both neighbors)  [neighbor-diff check]
          - short glitch segments (enter + exit jump within max_len samples, returning near baseline)
          - hard isolated transients via rolling MAD gate (if mad_k is set)

        Fix options:
          - "nan": set glitches to NaN (line breaks with connect="finite", spike simply disappears)
          - "interp": replace glitches by linear interpolation between nearest good points
        """
        if ys.size < 3:
            return ys
        if VREF is None:
            return ys

        fullscale = float(VREF) / max(float(GAIN), 1e-12)
        dv_th = max(1e-9, float(dv_frac) * fullscale)
        if dv_abs is not None:
            try:
                dv_abs_f = float(dv_abs)
            except Exception:
                dv_abs_f = None
            if dv_abs_f is not None and dv_abs_f > 0:
                dv_th = min(dv_th, dv_abs_f)

        y = ys.astype(np.float32, copy=True)
        bad = np.zeros(y.shape, dtype=bool)

        # ---- Pass 1: MAD-based hard outlier gate ----
        # Applied BEFORE neighbor-diff so the rolling median is computed on the
        # original (un-modified) signal.
        if mad_k is not None and float(mad_k) > 0:
            try:
                mad_win_i = max(3, int(mad_win) | 1)  # ensure odd
                y_mad = self._mad_despike(y, float(mad_k), mad_win_i)
                # Accumulate samples that the MAD gate flagged as NaN
                bad |= ~np.isfinite(y_mad)
            except Exception:
                pass

        # ---- Pass 2: neighbor-diff check (1-point glitch) ----
        y0 = y[:-2]
        y1 = y[1:-1]
        y2 = y[2:]
        # Require neighbors to be close ("returns to baseline") to avoid killing real peaks.
        bad_1pt = (np.abs(y1 - y0) > dv_th) & (np.abs(y1 - y2) > dv_th) & (np.abs(y2 - y0) <= dv_th)
        if np.any(bad_1pt):
            bad[1:-1] |= bad_1pt

        # ---- Pass 3: short glitch segments: enter + exit within max_len ----
        try:
            max_len_i = int(max_len)
        except Exception:
            max_len_i = 0
        max_len_i = max(1, max_len_i)

        dy = np.abs(np.diff(y))
        jumps = np.where(dy > dv_th)[0]  # boundaries between i and i+1
        if jumps.size >= 2:
            i = 0
            n = int(y.size)
            while i < int(jumps.size) - 1:
                a = int(jumps[i])
                b = int(jumps[i + 1])
                seg_len = b - a  # samples in (a, b]
                if 1 <= seg_len <= max_len_i and (b + 1) < n:
                    pre = y[a]
                    post = y[b + 1]
                    # "returns near baseline" -> likely a transient/glitch, not a real step
                    if np.isfinite(pre) and np.isfinite(post) and (abs(post - pre) <= dv_th):
                        bad[(a + 1):(b + 1)] = True
                        i += 2
                        continue
                i += 1

        if not np.any(bad):
            return y

        fix_mode = (fix or "").strip().lower()
        y[bad] = np.nan
        if fix_mode == "nan":
            return y

        # default: interpolate across *short* glitches only (<= max_len_i)
        nan_mask = ~np.isfinite(y)
        if not np.any(nan_mask):
            return y

        good = ~nan_mask
        if int(np.count_nonzero(good)) < 2:
            return y

        n = int(y.size)
        bad_idx = np.where(nan_mask)[0]

        # Find contiguous NaN runs
        runs = []
        start = int(bad_idx[0])
        prev = int(bad_idx[0])
        for ii in bad_idx[1:]:
            ii = int(ii)
            if ii == prev + 1:
                prev = ii
                continue
            runs.append((start, prev))
            start = prev = ii
        runs.append((start, prev))

        for (s, e) in runs:
            run_len = int(e - s + 1)
            if run_len > max_len_i:
                continue
            pre = s - 1
            post = e + 1
            if pre < 0 or post >= n:
                continue
            if not (np.isfinite(y[pre]) and np.isfinite(y[post])):
                continue
            if run_len == 1:
                y[s] = 0.5 * (y[pre] + y[post])
                continue
            denom = float(run_len + 1)
            for k in range(run_len):
                t = float(k + 1) / denom
                y[s + k] = (1.0 - t) * y[pre] + t * y[post]

        return y

    def refresh(self):
        if self.paused:
            return

        # ---- Vital signs scheduling ----
        if self.vital is not None:
            self._vital_tick += 1

            # Determine which slots to update based on view mode
            if self.view_mode < 3:
                hr_total = 4
                rr_total = 4
            else:
                hr_total = 12
                rr_total = 12

            # --- Fast-boot: when ALL HR slots are None (finger just placed),
            #     update every slot this tick instead of waiting for round-robin.
            #     This way HR appears within one update cycle (~0.5s) not 12 cycles (6s).
            if self.view_mode < 3:
                _hr_all_none = all(
                    self.vital.hr[self.view_mode][ph] is None for ph in range(4)
                )
            else:
                _hr_all_none = all(
                    self.vital.hr[pd][ph] is None
                    for pd in range(3) for ph in range(4)
                )

            if self._vital_tick % self._hr_interval == 0 or _hr_all_none:
                if _hr_all_none:
                    # Burst: update all slots at once to populate quickly
                    _slots_to_update = [
                        (self.view_mode if self.view_mode < 3 else pd, ph)
                        for pd in (range(1) if self.view_mode < 3 else range(3))
                        for ph in range(4)
                    ]
                    for _pd, _ph in _slots_to_update:
                        try:
                            self._update_vital_hr(_pd, _ph)
                        except Exception:
                            pass
                    self._hr_slot = 0
                    self.update_titles()
                else:
                    if self.view_mode < 3:
                        pd = self.view_mode
                        phase = self._hr_slot % 4
                    else:
                        pd = self._hr_slot // 4
                        phase = self._hr_slot % 4
                    try:
                        self._update_vital_hr(pd, phase)
                    except Exception:
                        pass
                    self._hr_slot = (self._hr_slot + 1) % hr_total
                    if self._hr_slot == 0:
                        self.update_titles()
            if self._vital_tick % self._rr_interval == 0:
                if self.view_mode < 3:
                    pd = self.view_mode
                    phase = self._rr_slot % 4
                else:
                    pd = self._rr_slot // 4
                    phase = self._rr_slot % 4
                try:
                    self._update_vital_rr(pd, phase)
                except Exception:
                    pass
                self._rr_slot = (self._rr_slot + 1) % rr_total
                if self._rr_slot == 0:
                    self.update_titles()

        now = time.time()
        # Treat as idle if stop_evt is set (acquisition stopped) OR no data for IDLE_TIMEOUT.
        # stop_evt check gives immediate response even when OS serial buffer is still draining.
        _stopped = (self._stop_evt is not None and self._stop_evt.is_set())
        if _stopped or (now - self.model.last_rx_ts) >= IDLE_TIMEOUT:
            # idle -> zero lines
            led_rate = self.model.expected_sps / max(1, int(self.model.pd_agg_drdy) * CYCLE_STEPS)
            Nled = max(int(WINDOW_CH7 * led_rate), 200)
            xled = np.linspace(0.0, WINDOW_CH7, Nled, dtype=float)
            zled = np.zeros_like(xled)
            for phase in range(4):
                for pd in range(3):
                    if self.led_curves[phase][pd].isVisible():
                        self.led_curves[phase][pd].setData(xled, zled)

            if self.show_dark:
                for pd in range(3):
                    if self.dark_curves[pd].isVisible():
                        self.dark_curves[pd].setData(xled, zled)
            else:
                N8 = max(int(WINDOW_CH8 * self.model.expected_sps), 400)
                x8 = np.linspace(0.0, WINDOW_CH8, N8, dtype=float)
                z8 = np.zeros_like(x8)
                self.c_ch8.setData(x8, z8)
            return

        # LED plots: phase 0..3 => LED1..LED4
        for phase in range(4):
            x_last = None
            if self.view_mode == 3:
                # overlay CH5/6/7
                for pd in range(3):
                    xs, ys, _ = self.model.get_window_pd_bucket(pd, phase)
                    if xs.size:
                        # CRITICAL: Apply AC coupling BEFORE despike filtering
                        # AC coupling normalizes the signal, then despike can work correctly
                        y_plot = self._pd_display(ys)  # AC couple + amplify
                        if VIS_DESPIKE_PD:
                            y_plot = self._fix_glitches(
                                y_plot,
                                VIS_PD_SPIKE_DV_FRAC,
                                VIS_PD_SPIKE_DV_ABS,
                                VIS_PD_GLITCH_MAX_LEN,
                                VIS_PD_GLITCH_FIX,
                                mad_k=VIS_PD_MAD_K,
                                mad_win=int(VIS_PD_MAD_WINDOW),
                            )
                        self.led_curves[phase][pd].setData(xs, y_plot, connect="finite")
                        x_last = xs[-1] if x_last is None else max(x_last, xs[-1])
                    else:
                        self.led_curves[phase][pd].setData([], [])
            else:
                # single channel
                pd = self.view_mode
                xs, ys, _ = self.model.get_window_pd_bucket(pd, phase)
                if xs.size:
                    # CRITICAL: Apply AC coupling BEFORE despike filtering
                    y_plot = self._pd_display(ys)  # AC couple + amplify
                    if VIS_DESPIKE_PD:
                        y_plot = self._fix_glitches(
                            y_plot,
                            VIS_PD_SPIKE_DV_FRAC,
                            VIS_PD_SPIKE_DV_ABS,
                            VIS_PD_GLITCH_MAX_LEN,
                            VIS_PD_GLITCH_FIX,
                            mad_k=VIS_PD_MAD_K,
                            mad_win=int(VIS_PD_MAD_WINDOW),
                        )
                    self.led_curves[phase][pd].setData(xs, y_plot, connect="finite")
                    x_last = xs[-1]
                else:
                    self.led_curves[phase][pd].setData([], [])

            if x_last is not None:
                # Fixed window size = WINDOW_CH7, data fills window
                # Early phase: [0, WINDOW_CH7], then switches to sliding: [x_last - WINDOW_CH7, x_last]
                if x_last >= WINDOW_CH7:
                    self.led_plots[phase].setXRange(x_last - WINDOW_CH7, x_last, padding=0)
                else:
                    self.led_plots[phase].setXRange(0.0, WINDOW_CH7, padding=0)

        if self.show_dark:
            # DARK bucket (phase=4): show CH5/6/7 using the same view_mode logic
            phase_dark = 4
            x_last = None
            y_min = None
            y_max = None

            def _accum_yrange(arr: np.ndarray):
                nonlocal y_min, y_max
                if arr.size == 0:
                    return
                m0 = float(np.nanmin(arr))
                m1 = float(np.nanmax(arr))
                if not (np.isfinite(m0) and np.isfinite(m1)):
                    return
                y_min = m0 if y_min is None else min(y_min, m0)
                y_max = m1 if y_max is None else max(y_max, m1)

            if self.view_mode == 3:
                for pd in range(3):
                    xs, ys, _ = self.model.get_window_pd_bucket(pd, phase_dark)
                    if xs.size:
                        y_plot = self._pd_display(ys)
                        if VIS_DESPIKE_PD:
                            y_plot = self._fix_glitches(
                                y_plot,
                                VIS_PD_SPIKE_DV_FRAC,
                                VIS_PD_SPIKE_DV_ABS,
                                VIS_PD_GLITCH_MAX_LEN,
                                VIS_PD_GLITCH_FIX,
                                mad_k=VIS_PD_MAD_K,
                                mad_win=int(VIS_PD_MAD_WINDOW),
                            )
                        self.dark_curves[pd].setData(xs, y_plot, connect="finite")
                        x_last = xs[-1] if x_last is None else max(x_last, xs[-1])
                        _accum_yrange(y_plot)
                    else:
                        self.dark_curves[pd].setData([], [])
            else:
                pd = self.view_mode
                xs, ys, _ = self.model.get_window_pd_bucket(pd, phase_dark)
                if xs.size:
                    y_plot = self._pd_display(ys)
                    if VIS_DESPIKE_PD:
                        y_plot = self._fix_glitches(
                            y_plot,
                            VIS_PD_SPIKE_DV_FRAC,
                            VIS_PD_SPIKE_DV_ABS,
                            VIS_PD_GLITCH_MAX_LEN,
                            VIS_PD_GLITCH_FIX,
                            mad_k=VIS_PD_MAD_K,
                            mad_win=int(VIS_PD_MAD_WINDOW),
                        )
                    self.dark_curves[pd].setData(xs, y_plot, connect="finite")
                    x_last = xs[-1]
                    _accum_yrange(y_plot)
                else:
                    self.dark_curves[pd].setData([], [])

            if x_last is not None:
                self.p_ch8.setXRange(max(0.0, x_last - WINDOW_CH7), x_last, padding=0)
            if y_min is not None and y_max is not None:
                if abs(y_max - y_min) < 1e-12:
                    span = max(1e-6, abs(y_max) * 0.05)
                    self.p_ch8.setYRange(y_min - span, y_max + span)
                else:
                    pad = (y_max - y_min) * 0.10
                    self.p_ch8.setYRange(y_min - pad, y_max + pad)
        else:
            # CH8 continuous
            xs8, ys8, _ = self.model.get_window_ch(3)
            if xs8.size:
                y8 = ys8
                # AC-couple CH8 if enabled (center around 0)
                if CH8_AC_COUPLE:
                    try:
                        base = float(np.nanmedian(y8))
                    except Exception:
                        base = 0.0
                    if np.isfinite(base):
                        y8 = y8 - base
                # Apply despike filter if enabled
                if VIS_DESPIKE_CH8:
                    y8 = self._fix_glitches(
                        y8,
                        VIS_CH8_GLITCH_DV_FRAC,
                        VIS_CH8_GLITCH_DV_ABS,
                        VIS_CH8_GLITCH_MAX_LEN,
                        VIS_CH8_GLITCH_FIX,
                    )
                self.c_ch8.setData(xs8, y8, connect="finite")
                self.p_ch8.setXRange(max(0.0, xs8[-1] - WINDOW_CH8), xs8[-1], padding=0)


# ---------------- Transport readers ----------------
def start_uart_reader(port: str, baud: int, stop_evt: Event, decoder: StreamDecoder, thr: Optional[ThroughputMonitor] = None):
    def run():
        if serial is None:
            print("[ERR] pyserial not installed")
            stop_evt.set()
            return

        p = port
        if isinstance(p, str) and p.lower() == "auto":
            p = autodetect_port()
            if not p:
                print("[ERR] auto-detect failed; set PORT manually")
                stop_evt.set()
                return

        try:
            ser = serial.Serial(
                p,
                baudrate=baud,
                timeout=1,
                rtscts=False,
                dsrdtr=False,
                exclusive=True if sys.platform.startswith("linux") else False,
            )
            time.sleep(0.5)
            ser.reset_input_buffer()
            ser.reset_output_buffer()
            print(f"[info] opened {p} @ {baud} baud")
        except Exception as e:
            print(f"[ERR] open serial failed: {e}")
            stop_evt.set()
            return

        try:
            while not stop_evt.is_set():
                chunk = ser.read(4096)
                if chunk:
                    if thr is not None:
                        thr.add_bytes(len(chunk))
                    decoder.feed(chunk)
                    if thr is not None:
                        thr.maybe_print()
        finally:
            try:
                # Flush OS-buffered data before close so the visualization
                # stops reacting to stale data immediately after device stops.
                ser.reset_input_buffer()
                ser.close()
            except Exception:
                pass

    t = Thread(target=run, daemon=True)
    t.start()
    return t

def start_ble_reader(stop_evt: Event, decoder: StreamDecoder, thr: Optional[ThroughputMonitor] = None):
    if BleakScanner is None or BleakClient is None:
        print("[ERR] bleak not installed")
        stop_evt.set()
        return Thread(target=lambda: None, daemon=True)

    def thread_target():
        import asyncio
        async def run():
            def match(dev, adv):
                if BLE_NAME and dev.name == BLE_NAME:
                    return True
                return (UART_SERVICE_UUID.lower() in (adv.service_uuids or []))

            device = await BleakScanner.find_device_by_filter(match)
            if not device:
                print("[ERR] BLE device not found")
                stop_evt.set()
                return

            def on_notify(_, data: bytearray):
                if thr is not None:
                    thr.add_bytes(len(data))
                decoder.feed(bytes(data))
                if thr is not None:
                    thr.maybe_print()

            async with BleakClient(device) as cli:
                await cli.start_notify(UART_TX_CHAR_UUID, on_notify)
                print(f"[info] BLE connected: {device.name or device.address}")
                try:
                    while not stop_evt.is_set():
                        await asyncio.sleep(0.05)
                finally:
                    try:
                        await cli.stop_notify(UART_TX_CHAR_UUID)
                    except Exception:
                        pass
        asyncio.run(run())

    t = Thread(target=thread_target, daemon=True)
    t.start()
    return t


# ---------------- Main ----------------
def main():
    ap = argparse.ArgumentParser(add_help=True)
    ap.add_argument(
        "--pd-agg-drdy",
        type=int,
        default=int(PD_AGG_DRDY),
        choices=[2, 4],
        help="Aggregate N DRDY frames, save the Nth. 4=save 4th DRDY (most stable), 2=save 2nd & 4th. Press 'd' to toggle.",
    )
    args, qt_args = ap.parse_known_args(sys.argv[1:])

    model = DataModel(EXPECTED_SPS, SAMP_DT, VREF, GAIN, pd_agg_drdy=int(args.pd_agg_drdy))
    thr = ThroughputMonitor(enabled=SHOW_THROUGHPUT, interval_s=THROUGHPUT_INTERVAL_S)

    # CSV
    csv_file = None
    csv_writer = None
    sync_seen = 0
    last_sync_channels = None
    frontend_ref = [None]   # mutable ref so on_frame can access vital signs
    def open_new_csv():
        nonlocal csv_file, csv_writer
        if not SAVE_CSV:
            return
        if csv_file:
            try: csv_file.close()
            except Exception: pass
        ts_str = time.strftime("%Y%m%d_%H%M%S")
        fname = f"ads_{ts_str}.csv"
        csv_file = open(fname, "w", newline="")
        
        # Write metadata header
        csv_file.write(f"# ADC_SPS={EXPECTED_SPS}\n")
        csv_file.write(f"# GAIN={GAIN}\n")
        csv_file.write(f"# VREF={VREF}\n")
        csv_file.write(f"# VITAL_HR_WINDOW={VITAL_HR_WINDOW}\n")
        csv_file.write(f"# VITAL_RR_WINDOW={VITAL_RR_WINDOW}\n")
        csv_file.write(f"# Created={ts_str}\n")
        
        csv_writer = csv.writer(csv_file)
        csv_writer.writerow([
            "global_frame", 
            "ch5_cnt", "ch6_cnt", "ch7_cnt", "ch8_cnt", 
            "phase_idx", "phase_label", 
            "pd_agg_setting",
            "host_time",
            "hr_bpm", "rr_bpm"
        ])
        print(f"[CSV] created {fname}")

    def on_sync(version: int, channels: int):
        nonlocal sync_seen, last_sync_channels

        sync_seen += 1
        print(f"[SYNC] #{sync_seen} version={version}, channels={channels} (expect 4)")
        thr.set_stream_format(channels)
        if sync_seen == 1 and SHOW_THROUGHPUT:
            # Print one line early to show expected baseline.
            fb = thr.frame_bytes or (3 * int(channels) + 1 if channels else None)
            if fb:
                exp_kib_s = (fb * float(EXPECTED_SPS)) / 1024.0
                exp_kbps = (fb * float(EXPECTED_SPS) * 8.0) / 1000.0
                print(f"[THR] expected≈{exp_kib_s:.1f} KiB/s ({exp_kbps:.0f} kbps), fmt={fb}B @ {EXPECTED_SPS} fps", flush=True)

        if sync_seen == 1:
            if model.lpf_ch8_enabled:
                print(f"[LPF] CH8 enabled: fc={float(CH8_LPF_CUTOFF_HZ):g}Hz, order={CH8_LPF_ORDER}", flush=True)
            if model.lpf_pd_enabled:
                print(f"[LPF] PD enabled: fc={float(PD_LPF_CUTOFF_HZ):g}Hz, order={PD_LPF_ORDER}", flush=True)

        if last_sync_channels is None:
            last_sync_channels = channels

        # Do NOT clear buffers on periodic SYNC (firmware sends SYNC periodically).
        # Only reset on the very first SYNC, or if stream format changes.
        if sync_seen == 1:
            model.clear()
            open_new_csv()
        elif channels != last_sync_channels:
            print(f"[SYNC] channels changed: {last_sync_channels} -> {channels}; resetting buffers")
            last_sync_channels = channels
            model.clear()
            open_new_csv()

    def on_time(uptime_ms: int, frame_cnt: int):
        # 仅用于打印：真正 demux 用每帧 phase
        print(f"[TIME] uptime={uptime_ms} ms, remote_frames={frame_cnt}")

    def on_frame(i_local: int, ch_counts: List[int], phase: int):
        thr.add_frame(1)
        model.append_frame(i_local, ch_counts, phase)
        if SAVE_CSV and csv_writer is not None:
            c = [ch_counts[i] if i < len(ch_counts) else 0 for i in range(4)]
            p_label = STEP_LABELS[phase] if 0 <= phase < len(STEP_LABELS) else str(phase)
            agg = int(model.pd_agg_drdy)
            
            # Read latest vital signs (thread-safe: tuple refs are atomic in CPython)
            hr_str = ""
            rr_str = ""
            fe = frontend_ref[0]
            if fe and fe.vital and 0 <= phase < 4:
                hrs = [fe.vital.hr[pd][phase] for pd in range(3)
                       if fe.vital.hr[pd][phase] is not None]
                if hrs:
                    hr_str = f"{float(np.median([h[0] for h in hrs])):.1f}"
                rrs = [fe.vital.rr[pd][phase] for pd in range(3)
                       if fe.vital.rr[pd][phase] is not None]
                if rrs:
                    rr_str = f"{float(np.median([r[0] for r in rrs])):.1f}"
            
            csv_writer.writerow([
                model.i_global, 
                c[0], c[1], c[2], c[3], 
                phase, p_label, 
                agg,
                time.time(),
                hr_str, rr_str
            ])
            if model.i_global % 100 == 0:
                csv_file.flush()

    decoder = StreamDecoder(on_frame=on_frame, on_sync=on_sync, on_time=on_time)
    stop_evt = Event()

    qt_argv = [sys.argv[0]] + list(qt_args)
    app = QtWidgets.QApplication(qt_argv)
    pg.setConfigOptions(antialias=True, useOpenGL=False, background='w', foreground='k')
    # Pass stop_evt so the frontend can immediately show idle state when acquisition stops,
    # rather than waiting for the OS serial buffer to drain (which can take several seconds).
    frontend = PgFrontend(model, stop_evt=stop_evt)
    frontend_ref[0] = frontend  # expose to on_frame for CSV vital signs logging
    frontend.resize(1600, 900)
    frontend.show()

    if TRANSPORT.lower() == "uart":
        start_uart_reader(PORT, BAUD, stop_evt, decoder, thr=thr)
    else:
        start_ble_reader(stop_evt, decoder, thr=thr)

    sys.exit(app.exec())


if __name__ == "__main__":
    main()
