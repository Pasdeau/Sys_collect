# ============== USER CONFIG ==============
GAIN = 1.0
TRANSPORT = "ble"      # "uart" or "ble"
VIS_LIB = "pg"         # "mpl" or "pg"
PREVIEW_5COL = True
WINDOW_CH7     = 0.1
WINDOW_CH8     = 0.05
WINDOW_PREVIEW = 0.05
# ========================================

import sys, time, struct
from collections import deque
from threading import Thread, Event
from typing import Optional, List
import numpy as np

try:
    import serial
    from serial.tools import list_ports
except Exception:
    serial = None
    list_ports = None

try:
    from bleak import BleakScanner, BleakClient
except Exception:
    BleakScanner = BleakClient = None

# Matplotlib
import matplotlib.pyplot as plt

# Pyqtgraph
import pyqtgraph as pg
from PyQt6 import QtWidgets, QtGui, QtCore

# Nordic NUS UUIDs
UART_SERVICE_UUID = "6E400001-B5A3-F393-E0A9-E50E24DCCA9E"
UART_TX_CHAR_UUID = "6E400003-B5A3-F393-E0A9-E50E24DCCA9E"
BLE_NAME = "ADS1298_Streamer"

# PORT = "/dev/tty.usbmodem21401"
PORT = "/dev/tty.usbmodem0010500344123"
BAUD = 1_000_000
ADC_SPS = 8000
VREF = 4.0
PRINT_EVERY = 1
PREVIEW_MAXPTS = 800
TITLE = f"{(TRANSPORT)} Mode Receiver"
WINDOW = max(WINDOW_CH7, WINDOW_CH8, WINDOW_PREVIEW)

# ---- Derived constants ----
SAMP_DT = PRINT_EVERY / float(ADC_SPS)
EXPECTED_SPS = int(ADC_SPS // max(1, PRINT_EVERY))

# ---- LED-chase parameters ----
STEP_FRAMES = 2           # switch every 2 DRDY
CYCLE_STEPS = 5           # LED1, LED2, LED3, LED4, DARK
STEP_LABELS = ["LED1", "LED2", "LED3", "LED4", "DARK"]

# ---- Control packet definitions ----
CTRL_MAGIC = 0xA55AF00D
CTRL_MAGIC_BYTES = CTRL_MAGIC.to_bytes(4, "big")
CTRL_TYPE_SYNC = 0x53  # 'S'
CTRL_TYPE_TIME = 0x54  # 'T'

BREAK_ON_GAP = True
GAP_FACTOR = 2.0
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

def autodetect_port() -> Optional[str]:
    if list_ports is None:
        return None
    try:
        ports = list(list_ports.comports())
    except Exception:
        return None
    cands = []
    for p in ports:
        desc = f"{p.device} {p.description or ''} {getattr(p, 'hwid', '')}".lower()
        if any(tag in desc for tag in ["acm", "usb", "serial", "cdc", "modem"]):
            cands.append(p.device)
    return (cands[0] if cands else (ports[0].device if ports else None))

# ---------------- Decoder ----------------
class StreamDecoder:
    """
    Byte-stream decoder that understands:
      - Raw data frames: Nch * 3 bytes per frame (big-endian twos complement)
      - Control packets with MAGIC + type + len + payload
    Waits for SYNC first.
    """
    
    def _find_magic_aligned(self) -> int:
        fb = self.frame_bytes
        start = 0
        while True:
            j = self.buf.find(CTRL_MAGIC_BYTES, start)
            if j < 0:
                return -1
            if (j % fb) == 0:
                return j
            start = j + 1
    
    def __init__(self, on_frame, on_sync, on_time, on_phase_update=None, on_phase_value=None):
        self.buf = bytearray()
        self.started = False
        self.channels = 2
        self.frame_bytes = 3 * self.channels
        self.i_local = 0  # frames consumed locally since SYNC
        self.on_frame = on_frame
        self.on_sync = on_sync
        self.on_time = on_time
        self.on_phase_update = on_phase_update
        
        self.time_last_local = 0
        self.time_last_remote = 0
        self.phase = 0xFF
        self.phase_offset_frames = 0
        self.on_phase_value = on_phase_value

    def _consume_frames_from_prefix(self, upto: int):
        count = (upto // self.frame_bytes)
        used = 0
        for _ in range(count):
            base = used
            ch_counts: List[int] = []
            for ch in range(self.channels):
                b0, b1, b2 = self.buf[base:base+3]
                val = parse_s24be(b0, b1, b2)
                ch_counts.append(val)
                base += 3
            used += self.frame_bytes
            self.i_local += 1
            self.on_frame(self.i_local, ch_counts)
        if used:
            del self.buf[:used]
        return used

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
            chans = payload[1] if len(payload) >= 2 else 2
            phase = payload[2] if len(payload) >= 3 else 0xFF
            if chans <= 0:
                chans = 2
            self.channels = chans
            self.frame_bytes = 3 * self.channels
            self.started = True
            self.i_local = 0
            self.time_last_local = 0
            self.time_last_remote = 0
            self.phase = phase
            if phase in (0,1,2,3,4):
                self.phase_offset_frames = phase * STEP_FRAMES
            else:
                self.phase_offset_frames = 0
            
            if self.on_phase_update:
                try: self.on_phase_update(self.phase_offset_frames)
                except Exception: pass
            
            if self.on_phase_value:
                try: self.on_phase_value(phase)
                except Exception: pass 
            
            try:
                self.on_sync(version, self.channels)
            except Exception:
                pass
            
        elif typ == CTRL_TYPE_TIME:
            if len(payload) >= 8:
                uptime_ms = struct.unpack("<I", payload[0:4])[0]
                frame_cnt = struct.unpack("<I", payload[4:8])[0]
            else:
                uptime_ms = 0
                frame_cnt = 0
            phase_t = payload[8] if len(payload) >= 9 else 0xFF
            try:
                self.on_time(uptime_ms, frame_cnt, self.i_local,
                            self.time_last_local, self.time_last_remote)
            except Exception:
                pass
            if phase_t in (0,1,2,3,4) and self.i_local >= STEP_FRAMES:
                local_phase = ((self.i_local + self.phase_offset_frames - 1) // STEP_FRAMES) % CYCLE_STEPS
                if local_phase != phase_t:
                    delta = (phase_t - local_phase) % CYCLE_STEPS
                    if delta > CYCLE_STEPS // 2:
                        delta -= CYCLE_STEPS
                    self.phase_offset_frames = (self.phase_offset_frames + delta * STEP_FRAMES) % (CYCLE_STEPS * STEP_FRAMES)
                    print(f"[INFO] phase re-align: remote={phase_t} local={local_phase} "
                        f"delta={delta} -> offset_frames={self.phase_offset_frames}")
                
                if self.on_phase_update:
                    try: self.on_phase_update(self.phase_offset_frames)
                    except Exception: pass
                                   
                if self.on_phase_value:
                    try: self.on_phase_value(phase)
                    except Exception: pass 
                
            self.time_last_local = self.i_local
            self.time_last_remote = frame_cnt
        else:
            pass
        return True

    def feed(self, data: bytes):
        self.buf.extend(data)
        while True:
            if not self.started:
                idx = self.buf.find(CTRL_MAGIC_BYTES)
                if idx < 0:
                    if len(self.buf) > 8192:
                        del self.buf[:-8]
                    return
                if len(self.buf) < idx + 6:
                    return
                if idx > 0:
                    del self.buf[:idx]
                if not self._try_parse_control_at_0():
                    return
                continue

            if self._try_parse_control_at_0():
                continue

            idx = self._find_magic_aligned()
            if idx == 0:
                continue
            elif idx > 0:
                used = self._consume_frames_from_prefix(idx)
                rem = idx - used
                if rem > 0:
                    del self.buf[:rem]
                continue
            else:
                n_full = (len(self.buf) // self.frame_bytes)
                if n_full == 0:
                    return
                self._consume_frames_from_prefix(n_full * self.frame_bytes)
                continue

# -------------- Data model ---------------
class DataModel:
    def __init__(self, window_s: float, expected_sps: int, samp_dt: float,
                 vref: Optional[float], gain: float):
        self.window = window_s
        self.expected_sps = max(1, expected_sps)
        self.samp_dt = samp_dt
        self.vref = vref
        self.gain = gain
        self.window_samples_ch8 = max(int(WINDOW_CH8 * self.expected_sps * 1.25), 1000)
        self.window_samples_ch7 = max(int(WINDOW_CH7 * self.expected_sps / CYCLE_STEPS * 1.25), 200)

        self.ch7_buckets = [deque(maxlen=self.window_samples_ch7) for _ in range(CYCLE_STEPS)]
        self.ch8_buf = deque(maxlen=self.window_samples_ch8)
        
        self.last_rx_ts = 0.0
        self.phase_offset_frames = 0
        
        self.demux_fixed = False          # False=all_run；True=CH7-only
        self.current_phase = 0xFF
        self.ch8_zero_flags = deque(maxlen=200)

    def clear(self):
        for dq in self.ch7_buckets: dq.clear()
        self.ch8_buf.clear()

    def append_frame(self, i_local: int, ch_counts: List[int]):
        c7 = ch_counts[0] if len(ch_counts) >= 1 else 0
        c8 = ch_counts[1] if len(ch_counts) >= 2 else 0
        v7 = counts_to_volts(c7, self.vref, self.gain)
        v8 = counts_to_volts(c8, self.vref, self.gain)
        ts = time.time()

        self.ch8_zero_flags.append(int(c8 == 0))

        if self.demux_fixed and self.current_phase in (0,1,2,3,4):
            bucket = self.current_phase
        else:
            bucket = (((i_local + self.phase_offset_frames) - 1) // STEP_FRAMES) % CYCLE_STEPS

        self.ch7_buckets[bucket].append((i_local, (v7 if self.vref is not None else float(c7)), ts))
        self.ch8_buf.append((i_local, (v8 if self.vref is not None else float(c8)), ts))
        self.last_rx_ts = ts
    
    def is_ch7only(self) -> bool:
        if not self.ch8_zero_flags: return False
        ratio = sum(self.ch8_zero_flags) / len(self.ch8_zero_flags)
        return ratio > 0.98

    def get_window_bucket(self, b: int):
        data = list(self.ch7_buckets[b])
        if not data: return np.array([]), np.array([]), np.array([]), np.array([])
        idxs = np.array([i for (i, *_rest) in data], dtype=np.int64)
        ys   = np.array([y for (_, y, _ts) in data], dtype=np.float32)
        ts   = np.array([ts for (*_, ts) in data], dtype=np.float64)
        xs   = (idxs - idxs[0]) * self.samp_dt
        return xs, ys, ts, idxs

    def get_window_ch8(self):
        data = list(self.ch8_buf)
        if not data: return np.array([]), np.array([]), np.array([]), np.array([])
        idxs = np.array([i for (i, *_rest) in data], dtype=np.int64)
        ys   = np.array([y for (_, y, _ts) in data], dtype=np.float32)
        ts   = np.array([ts for (*_, ts) in data], dtype=np.float64)
        xs   = (idxs - idxs[0]) * self.samp_dt
        return xs, ys, ts, idxs

# -------------- Transport readers ---------------
def make_decoder(model: DataModel):
    def on_sync(version: int, channels: int):
        model.clear()
        print(f"[SYNC] version={version}, channels={channels}, demux=({CYCLE_STEPS} steps @ {STEP_FRAMES} frames/step)")

    def on_time(uptime_ms: int, frame_count: int, i_local: int, last_local: int, last_remote: int):
        print(f"[TIME] uptime={uptime_ms} ms, remote_frames={frame_count}, local_frames={i_local}")
        model.demux_fixed = model.is_ch7only()

    def on_frame(i_local: int, ch_counts: List[int]):
        model.append_frame(i_local, ch_counts)

    def on_phase_update(offset_frames: int):
        model.phase_offset_frames = offset_frames

    def on_phase_value(phase: int):
        model.current_phase = phase   # 0..4 or 0xFF

    return StreamDecoder(on_frame=on_frame,
                         on_sync=on_sync,
                         on_time=on_time,
                         on_phase_update=on_phase_update,
                         on_phase_value=on_phase_value)

def start_uart_reader(port: str, baud: int, stop_evt: Event, decoder: StreamDecoder):
    def run():
        if serial is None:
            print("[ERR] pyserial not installed.", file=sys.stderr)
            stop_evt.set(); return
        p = port
        if isinstance(p, str) and p.lower() == "auto":
            ap = autodetect_port()
            if not ap:
                print("[ERR] auto-detect failed; please set PORT.", file=sys.stderr); return
            p = ap
        try:
            ser = serial.Serial(p, baudrate=baud, timeout=1, rtscts=False, dsrdtr=False,
                                exclusive=True if sys.platform.startswith("linux") else False)
            ser.reset_input_buffer()
            print(f"[info] opened {p} @ {baud} baud")
        except Exception as e:
            print(f"[ERR] Could not open serial port {p}: {e}", file=sys.stderr)
            stop_evt.set(); return
        try:
            while not stop_evt.is_set():
                chunk = ser.read(4096)
                if chunk:
                    decoder.feed(chunk)
        finally:
            try: ser.close()
            except Exception: pass
    t = Thread(target=run, daemon=True)
    t.start()
    return t

def start_ble_reader(stop_evt: Event, decoder: StreamDecoder):
    if BleakScanner is None or BleakClient is None:
        print("[ERR] bleak not installed.", file=sys.stderr)
        stop_evt.set()
        t = Thread(target=lambda: None, daemon=True); t.start(); return t

    def thread_target():
        import asyncio
        async def run():
            def match(dev, adv):
                if BLE_NAME and dev.name == BLE_NAME: return True
                return (UART_SERVICE_UUID.lower() in (adv.service_uuids or []))
            device = await BleakScanner.find_device_by_filter(match)
            if not device:
                print("[ERR] BLE device not found"); stop_evt.set(); return
            def on_notify(_, data: bytearray):
                decoder.feed(data)
            async with BleakClient(device) as cli:
                await cli.start_notify(UART_TX_CHAR_UUID, on_notify)
                print(f"[info] BLE connected: {device.name or device.address}")
                try:
                    while not stop_evt.is_set():
                        await asyncio.sleep(0.05)
                finally:
                    try: await cli.stop_notify(UART_TX_CHAR_UUID)
                    except Exception: pass
        asyncio.run(run())
    t = Thread(target=thread_target, daemon=True)
    t.start()
    return t

# -------------- Matplotlib ---------------
class MplFrontend:
    def __init__(self, model: DataModel, preview5: bool = True, title: str = "Viewer"):
        self.model = model
        self.preview5 = preview5
        self.led_sel = 0
        self.paused = False

        nrows = 3 if preview5 else 2
        self.fig = plt.figure(figsize=(12, 7))
        gs = self.fig.add_gridspec(nrows=nrows, ncols=1 if not preview5 else 5,
                                   height_ratios=[1, 1] + ([1] if preview5 else []))

        # CH7
        if preview5:
            self.ax7 = self.fig.add_subplot(gs[0, :])
        else:
            self.ax7 = self.fig.add_subplot(gs[0, 0])
        self.line7, = self.ax7.plot([], [], lw=1)
        self.ax7.set_ylabel("CH7 Voltage (V)" if VREF is not None else "CH7 Counts")
        
        base_sz = self.ax7.title.get_fontsize() or 12
        self._ch7_title_size = base_sz * 2
        self.ax7.set_title(f"CH7 - {STEP_LABELS[self.led_sel]}", fontsize=self._ch7_title_size)

        # CH8
        if preview5:
            self.ax8 = self.fig.add_subplot(gs[1, :])
        else:
            self.ax8 = self.fig.add_subplot(gs[1, 0])
        self.line8, = self.ax8.plot([], [], lw=1)
        self.ax8.set_ylabel("CH8 Voltage (V)" if VREF is not None else "CH8 Counts")
        self.ax8.set_xlabel("Time (s)")

        # previews
        self.prev_axes = []
        self.prev_lines = []
        if preview5:
            for c in range(5):
                ax = self.fig.add_subplot(gs[2, c])
                ln, = ax.plot([], [], lw=0.8)
                ax.set_title(STEP_LABELS[c], fontsize=22)
                ax.tick_params(labelsize=8)
                self.prev_axes.append(ax)
                self.prev_lines.append(ln)

        # Y range
        if VREF is not None:
            vmax = (VREF / max(GAIN, 1e-12))
            self.ax7.set_ylim(-vmax * 1.05, +vmax * 1.05)
            self.ax8.set_ylim(-vmax * 1.05, +vmax * 1.05)
            if preview5:
                for ax in self.prev_axes: ax.set_ylim(-vmax * 1.05, +vmax * 1.05)
        else:
            self.ax7.autoscale(enable=False, axis="y")
            self.ax8.autoscale(enable=False, axis="y")
            if preview5:
                for ax in self.prev_axes: ax.autoscale(enable=False, axis="y")

        axes_all = [self.ax7, self.ax8] + (self.prev_axes if self.preview5 else [])
        for ax in axes_all:
            ax.tick_params(axis='both', labelsize=16)
    
        self.fig.canvas.mpl_connect('key_press_event', self.on_key)
        self.fig.suptitle(f"{TITLE} [MPL] | CH7={STEP_LABELS[self.led_sel]} | preview={'ON' if preview5 else 'OFF'}")
        self.fig.tight_layout(rect=[0, 0, 1, 0.96])

    def on_key(self, event):
        if event.key in ('1','2','3','4','5'):
            self.led_sel = int(event.key) - 1
            self.fig.suptitle(f"{TITLE} [MPL] | CH7={STEP_LABELS[self.led_sel]} | preview={'ON' if self.preview5 else 'OFF'}")
            self.ax7.set_title(f"CH7 - {STEP_LABELS[self.led_sel]}", fontsize=self._ch7_title_size)
            self.fig.canvas.draw_idle()
        elif event.key == 'p':
            self.paused = not self.paused
            print(f"[info] paused={self.paused}")
        elif event.key == 's':
            fname = time.strftime("plot_%Y%m%d_%H%M%S.png")
            self.fig.savefig(fname, dpi=150)
            print(f"[info] saved snapshot: {fname}")
        elif event.key == 'v':
            self.preview5 = not self.preview5
            print(f"[info] preview5={self.preview5} (restart script to fully re-layout)")

    def _decimate(self, xs: np.ndarray, ys: np.ndarray, maxpts: int):
        n = xs.size
        if n <= maxpts: return xs, ys
        step = max(1, n // maxpts)
        return xs[::step], ys[::step]

    def loop(self):
        last_log = time.time()
        while True:
            if self.paused:
                plt.pause(0.05); continue

            now = time.time()
            # Idle -> zero lines
            if (now - self.model.last_rx_ts) >= IDLE_TIMEOUT:
                # CH7
                N7 = max(int(WINDOW_CH7 * self.model.expected_sps / CYCLE_STEPS), 400)
                xs7z = np.linspace(0.0, WINDOW_CH7, N7, dtype=float)
                z7   = np.zeros(N7, dtype=float)
                self.line7.set_data(xs7z, z7)
                self.ax7.set_xlim(0.0, WINDOW_CH7)

                # CH8
                N8 = max(int(WINDOW_CH8 * self.model.expected_sps), 400)
                xs8z = np.linspace(0.0, WINDOW_CH8, N8, dtype=float)
                z8   = np.zeros(N8, dtype=float)
                self.line8.set_data(xs8z, z8)
                self.ax8.set_xlim(0.0, WINDOW_CH8)

                # 5 windows
                if self.preview5:
                    Np  = max(int(WINDOW_PREVIEW * self.model.expected_sps / CYCLE_STEPS), 200)
                    xsp = np.linspace(0.0, WINDOW_PREVIEW, Np, dtype=float)
                    zp  = np.zeros(Np, dtype=float)
                    for ax, ln in zip(self.prev_axes, self.prev_lines):
                        ln.set_data(xsp, zp)
                        ax.set_xlim(0.0, WINDOW_PREVIEW)

                self.ax7.relim(); self.ax7.autoscale_view(scalex=False, scaley=True)
                self.ax8.relim(); self.ax8.autoscale_view(scalex=False, scaley=True)
                if self.preview5:
                    for ax in self.prev_axes:
                        ax.relim(); ax.autoscale_view(scalex=False, scaley=True)

                plt.pause(0.05)
                continue

            xs7, ys7, ts7, idxs7 = self.model.get_window_bucket(self.led_sel)
            xs8, ys8, ts8, idxs8 = self.model.get_window_ch8()

            # CH7
            if xs7.size:
                if BREAK_ON_GAP and idxs7.size >= 2:
                    mask = np.diff(idxs7) > 1
                    if mask.any():
                        insert_at = np.where(mask)[0] + 1
                        mid_x = xs7[insert_at - 1] + (xs7[insert_at] - xs7[insert_at - 1]) * 0.5
                        xs7 = np.insert(xs7, insert_at, mid_x)
                        ys7 = np.insert(ys7, insert_at, np.nan)
                self.line7.set_data(xs7, ys7)
                
                xmax7 = xs7[-1]
                self.ax7.set_xlim(max(0.0, xmax7 - WINDOW_CH7), xmax7)

            # CH8
            if xs8.size:
                if BREAK_ON_GAP and idxs8.size >= 2:
                    mask = np.diff(idxs8) > 1
                    if mask.any():
                        insert_at = np.where(mask)[0] + 1
                        mid_x = xs8[insert_at - 1] + (xs8[insert_at] - xs8[insert_at - 1]) * 0.5
                        xs8 = np.insert(xs8, insert_at, mid_x)
                        ys8 = np.insert(ys8, insert_at, np.nan)
                self.line8.set_data(xs8, ys8)
                
                xmax8 = xs8[-1]
                self.ax8.set_xlim(max(0.0, xmax8 - WINDOW_CH8), xmax8)

            if self.preview5:
                for b in range(5):
                    xsb, ysb, tsb, idxsb = self.model.get_window_bucket(b)
                    if xsb.size:
                        if BREAK_ON_GAP and idxsb.size >= 2:
                            mask = np.diff(idxsb) > 1
                            if mask.any():
                                insert_at = np.where(mask)[0] + 1
                                mid_x = xsb[insert_at - 1] + (xsb[insert_at] - xsb[insert_at - 1]) * 0.5
                                xsb = np.insert(xsb, insert_at, mid_x)
                                ysb = np.insert(ysb, insert_at, np.nan)
                        xsb_d, ysb_d = self._decimate(xsb, ysb, PREVIEW_MAXPTS)
                        self.prev_lines[b].set_data(xsb_d, ysb_d)
                        
                        xmaxp = xsb[-1]
                        self.prev_axes[b].set_xlim(max(0.0, xmaxp - WINDOW_PREVIEW), xmaxp)

            self.ax7.relim(); self.ax7.autoscale_view(scalex=False, scaley=False)
            self.ax8.relim(); self.ax8.autoscale_view(scalex=False, scaley=False)
            if self.preview5:
                for ax in self.prev_axes:
                    ax.relim(); ax.autoscale_view(scalex=False, scaley=False)

            if time.time() - last_log >= 1.0 and xs8.size > 1:
                sps = (xs8.size / (xs8[-1] - xs8[0])) if (xs8[-1] - xs8[0]) > 1e-6 else 0
                print(f"[info][MPL] window ~{sps:.0f} fps, CH7={STEP_LABELS[self.led_sel]}")
                last_log = time.time()

            plt.pause(0.01)

# -------------- PyQtGraph ---------------
class PgFrontend(QtWidgets.QMainWindow):
    def __init__(self, model: DataModel, preview5: bool = True, title: str = "Viewer"):
        super().__init__()
        self.model = model
        self.preview5 = preview5
        self.led_sel = 0
        self.paused = False

        self.setWindowTitle(f"{TITLE} [PG]")
        self.win = pg.GraphicsLayoutWidget()
        self.setCentralWidget(self.win)

        # CH7
        self.p7 = self.win.addPlot(row=0, col=0, colspan=5 if preview5 else 1, title="CH7")
        self.p7.showGrid(x=True, y=True)
        self.p7.setClipToView(True)
        self.p7.setDownsampling(mode='peak')
        self.curve7 = self.p7.plot(pen=pg.mkPen('r', width=3))

        # CH8
        self.p8 = self.win.addPlot(row=1, col=0, colspan=5 if preview5 else 1, title="CH8")
        self.p8.showGrid(x=True, y=True)
        self.p8.setClipToView(True)
        self.p8.setDownsampling(mode='peak')
        self.curve8 = self.p8.plot(pen=pg.mkPen('b', width=3))

        # previews
        self.prev_plots = []
        self.prev_curves = []
        if preview5:
            for c in range(5):
                p = self.win.addPlot(row=2, col=c, title=STEP_LABELS[c])
                p.setTitle(STEP_LABELS[c], size="22pt")
                p.showGrid(x=True, y=True)
                p.setClipToView(True)
                p.setDownsampling(mode='peak')
                self.prev_plots.append(p)
                self.prev_curves.append(p.plot(pen=pg.mkPen('k', width=3)))

        # y-range
        if VREF is not None:
            vmax = (VREF / max(GAIN, 1e-12))
            for p in [self.p7, self.p8] + self.prev_plots:
                p.setYRange(-vmax * 1.05, +vmax * 1.05)

        # Shortcuts
        for i in range(5):
            QtGui.QShortcut(QtGui.QKeySequence(str(i+1)), self, activated=lambda i=i: self.select_bucket(i))
        QtGui.QShortcut(QtGui.QKeySequence('P'), self, activated=self.toggle_pause)
        QtGui.QShortcut(QtGui.QKeySequence('S'), self, activated=self.snapshot)
        QtGui.QShortcut(QtGui.QKeySequence('V'), self, activated=self.toggle_preview)

        # Timer
        self.timer = QtCore.QTimer(self)
        self.timer.timeout.connect(self.refresh)
        self.timer.start(30)
        
        tick_font = QtGui.QFont()
        tick_font.setPointSize(16)
        plots_all = [self.p7, self.p8] + (self.prev_plots if self.preview5 else [])
        for p in plots_all:
            p.getAxis('bottom').setTickFont(tick_font)
            p.getAxis('left').setTickFont(tick_font)

        self.update_titles()

    def update_titles(self):
        self.p7.setTitle(f"CH7 ({STEP_LABELS[self.led_sel]})", size="24pt")
        self.p8.setTitle("CH8", size="24pt")

    def select_bucket(self, i):
        self.led_sel = i
        self.update_titles()
        print(f"[info][PG] CH7 bucket -> {STEP_LABELS[i]}")

    def toggle_pause(self):
        self.paused = not self.paused
        print(f"[info][PG] paused={self.paused}")

    def snapshot(self):
        exporter = pg.exporters.ImageExporter(self.win.scene())
        exporter.parameters()['width'] = 1600
        fname = time.strftime("pg_%Y%m%d_%H%M%S.png")
        exporter.export(fname)
        print(f"[info][PG] saved snapshot: {fname}")

    def toggle_preview(self):
        self.preview5 = not self.preview5
        print("[info][PG] Toggling preview at runtime not fully supported (layout fixed at start).")

    def refresh(self):
        if self.paused: return
        now = time.time()

        if (now - self.model.last_rx_ts) >= IDLE_TIMEOUT:
            # Idle -> zero lines
            xs7 = np.linspace(0.0, WINDOW_CH7,  max(int(WINDOW_CH7  * self.model.expected_sps / CYCLE_STEPS), 400), dtype=float)
            xs8 = np.linspace(0.0, WINDOW_CH8,  max(int(WINDOW_CH8  * self.model.expected_sps), 400), dtype=float)
            xsp = np.linspace(0.0, WINDOW_PREVIEW, max(int(WINDOW_PREVIEW * self.model.expected_sps / CYCLE_STEPS), 200), dtype=float)
            z7 = np.zeros_like(xs7); z8 = np.zeros_like(xs8); zp = np.zeros_like(xsp)

            self.curve7.setData(xs7, z7)
            self.curve8.setData(xs8, z8)
            if self.preview5:
                for b in range(5):
                    self.prev_curves[b].setData(xsp, zp)

            self.p7.setXRange(0.0, WINDOW_CH7, padding=0)
            self.p8.setXRange(0.0, WINDOW_CH8, padding=0)
            if self.preview5:
                for b in range(5):
                    self.prev_plots[b].setXRange(0.0, WINDOW_PREVIEW, padding=0)
            return

        xs7, ys7, ts7, idxs7 = self.model.get_window_bucket(self.led_sel)
        xs8, ys8, ts8, idxs8 = self.model.get_window_ch8()

        if xs7.size:
            self.curve7.setData(xs7, ys7, connect='finite')
            xmax7 = xs7[-1]
            self.p7.setXRange(max(0.0, xmax7 - WINDOW_CH7), xmax7, padding=0)
            
        if xs8.size:
            self.curve8.setData(xs8, ys8, connect='finite')
            xmax8 = xs8[-1]
            self.p8.setXRange(max(0.0, xmax8 - WINDOW_CH8), xmax8, padding=0)

        if self.preview5:
            for b in range(5):
                xsb, ysb, tsb, idxsb = self.model.get_window_bucket(b)
                if xsb.size:
                    self.prev_curves[b].setData(xsb, ysb, connect='finite')
                    xmaxp = xsb[-1]
                    self.prev_plots[b].setXRange(max(0.0, xmaxp - WINDOW_PREVIEW), xmaxp, padding=0)

# -------------- Main ---------------
def main():
    model = DataModel(WINDOW, EXPECTED_SPS, SAMP_DT, VREF, GAIN)
    decoder = make_decoder(model)
    stop_evt = Event()

    # Start transport
    if TRANSPORT.lower() == "uart":
        start_uart_reader(PORT, BAUD, stop_evt, decoder)
    else:
        start_ble_reader(stop_evt, decoder)

    if VIS_LIB.lower() == "pg":
        # PyQtGraph
        app = QtWidgets.QApplication(sys.argv)
        pg.setConfigOptions(
            antialias=True,
            useOpenGL=False,
            background='w',
            foreground='k'
        )
        viewer = PgFrontend(model, preview5=PREVIEW_5COL, title=TITLE)
        viewer.resize(1400, 800)
        viewer.show()
        sys.exit(app.exec())
    else:
        # Matplotlib
        frontend = MplFrontend(model, preview5=PREVIEW_5COL, title=TITLE)
        frontend.loop()

if __name__ == "__main__":
    main()
