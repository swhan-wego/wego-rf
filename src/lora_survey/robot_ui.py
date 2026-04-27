"""LoRaWAN RF Survey — Robot UI.

Runs on the robot host. Connects to the RAK3172 dongle via serial port,
periodically sends uplink frames (position + timestamp + index) and monitors
incoming downlink frames. Position is read from ROS 2 /amcl_pose if available,
otherwise from manual lat/lon input fields.

Usage::

    python robot_ui.py
"""

from __future__ import annotations

import csv
import json
import queue
import re
import serial
import serial.tools.list_ports
import struct
import threading
import time
import tkinter as tk
from dataclasses import dataclass
from datetime import datetime
from pathlib import Path
from tkinter import filedialog, messagebox, ttk
from typing import Optional

import survey_codec as sc

_CFG_FILE = Path(__file__).parent / 'robot_ui_config.json'

# ── ROS 2 optional import ────────────────────────────────────────────────────
try:
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, HistoryPolicy
    from geometry_msgs.msg import PoseWithCovarianceStamped
    try:
        from visualization_msgs.msg import Marker, MarkerArray
        _MARKER = True
    except ImportError:
        _MARKER = False
    _ROS = True
    _AMCL_QOS = QoSProfile(
        depth=10,
        history=HistoryPolicy.KEEP_LAST,
        reliability=ReliabilityPolicy.RELIABLE,
        durability=DurabilityPolicy.TRANSIENT_LOCAL,
    )
except ImportError:
    _ROS = False
    _MARKER = False
    _AMCL_QOS = None

# ── RX event parser (from downlink_mon.py) ───────────────────────────────────

_RX_DETAILED_RE = re.compile(
    r'^\+EVT:RX_(?P<win>[12C])[:,]'
    r'(?P<rssi>-?\d+)[:,](?P<snr>-?\d+(?:\.\d+)?)[:,]'
    r'(?:UNICAST|MULTICAST)[:,]'
    r'(?P<port>\d+)[:,](?P<hex>[0-9A-Fa-f]+)$'
)
_RX_TERSE_RE = re.compile(
    r'^\+EVT:RX[:,]'
    r'(?P<port>\d+)[:,](?P<rssi>-?\d+)[:,](?P<snr>-?\d+(?:\.\d+)?)[:,]'
    r'(?P<hex>[0-9A-Fa-f]+)$'
)

# Any of these on an incoming line means the radio is no longer busy, so
# _tx_worker may proceed to the next frame. Covers RAK3172 firmware variants
# and duty-cycle / channel-busy failures.
_TX_DONE_RE = re.compile(
    r'\+EVT:TX_DONE'
    r'|\+EVT:SEND_OK'
    r'|\+EVT:SEND_CONFIRMED_OK'
    r'|\+EVT:SEND_CONFIRMED_FAILED'
    r'|\+EVT:TX_CONFIRMED_FAILED'
    r'|AT_BUSY_ERROR'
    r'|AT_NO_CHANNEL_FREE_ERROR'
    r'|AT_DUTY_CYCLE_RESTRICTED'
)


@dataclass
class DownlinkRx:
    fport: int
    payload: bytes
    rssi: Optional[int] = None
    snr: Optional[float] = None
    rx_window: Optional[str] = None


def _parse_rx(line: str) -> Optional[DownlinkRx]:
    for regex in (_RX_DETAILED_RE, _RX_TERSE_RE):
        m = regex.match(line.strip())
        if not m:
            continue
        hex_str = m.group('hex')
        if len(hex_str) % 2:
            return None
        try:
            return DownlinkRx(
                fport=int(m.group('port')),
                payload=bytes.fromhex(hex_str),
                rssi=int(m.group('rssi')),
                snr=float(m.group('snr')),
                rx_window=m.group('win') if 'win' in m.groupdict() else None,
            )
        except ValueError:
            return None
    return None


# ── Serial AT helpers (from uplink.py) ───────────────────────────────────────

def _open_serial(port: str, baud: int = 115200) -> serial.Serial:
    return serial.Serial(port, baud, timeout=0.1, dsrdtr=False, rtscts=False)


def _query(ser: serial.Serial, cmd: str, timeout: float = 3.0,
           log_cb=None) -> list[str]:
    ser.reset_input_buffer()
    ser.write((cmd + '\r\n').encode('ascii'))
    if log_cb:
        log_cb('tx', cmd)
    ser.flush()
    deadline = time.monotonic() + timeout
    out: list[str] = []
    while time.monotonic() < deadline:
        raw = ser.readline()
        if not raw:
            continue
        line = raw.decode('ascii', errors='replace').strip()
        if not line:
            continue
        if log_cb:
            log_cb('rx', line)
        out.append(line)
        if (line == 'OK'
                or line.startswith('ERROR')
                or line.startswith('+CME ERROR')
                or 'AT_BUSY_ERROR' in line
                or 'AT_NO_CHANNEL_FREE_ERROR' in line
                or 'AT_DUTY_CYCLE_RESTRICTED' in line):
            break
    return out


def _send_at(ser: serial.Serial, fport: int, payload: bytes,
             log_cb=None) -> bool:
    hex_str = payload.hex().upper()
    resp = _query(ser, f'AT+SEND={fport}:{hex_str}', timeout=3.0, log_cb=log_cb)
    return any('OK' in l for l in resp)


# KR920 DR table (AS923-compat): DR0=SF12 … DR5=SF7
_DR_OPTS: list[tuple[str, int]] = [
    ('DR0 — SF12 / 250 bps (max range)',   0),
    ('DR1 — SF11 / 440 bps',                1),
    ('DR2 — SF10 / 980 bps',                2),
    ('DR3 — SF9  / 1.76 kbps',              3),
    ('DR4 — SF8  / 3.13 kbps',              4),
    ('DR5 — SF7  / 5.47 kbps (min range)', 5),
]
_DR_LABEL_BY_N = {v: t for (t, v) in _DR_OPTS}

# KR920 TXPower table: index n → (MaxEIRP − 2·n) dBm, MaxEIRP=14 dBm
_TXP_OPTS: list[tuple[str, int]] = [
    ('TXP0 — 14 dBm (25 mW, max)', 0),
    ('TXP1 — 12 dBm',               1),
    ('TXP2 — 10 dBm',               2),
    ('TXP3 — 8 dBm',                3),
    ('TXP4 — 6 dBm',                4),
    ('TXP5 — 4 dBm',                5),
    ('TXP6 — 2 dBm',                6),
    ('TXP7 — 0 dBm (min)',         7),
]
_TXP_LABEL_BY_N = {v: t for (t, v) in _TXP_OPTS}


def _parse_at_int(resp: list[str], prefixes: tuple[str, ...]) -> str:
    """Extract integer value from an AT query response (e.g. 'AT+DR=?').
    Returns the number as string, or '?' if not found."""
    for line in resp:
        s = line.strip()
        if s.isdigit() and len(s) <= 2:
            return s
        for p in prefixes:
            if s.startswith(p):
                tail = s[len(p):].strip()
                if tail.isdigit():
                    return tail
    return '?'


def _parse_dr_response(resp: list[str]) -> str:
    return _parse_at_int(resp, ('AT+DR=', '+DR:', '+DR='))


def _parse_txp_response(resp: list[str]) -> str:
    return _parse_at_int(resp, ('AT+TXP=', '+TXP:', '+TXP='))


# ── Stats ────────────────────────────────────────────────────────────────────

class Stats:
    def __init__(self) -> None:
        self.tx = 0
        self.rx = 0
        self.rssi: list[int] = []
        self.snr:  list[float] = []

    def add_rx(self, rssi, snr) -> None:
        self.rx += 1
        if rssi is not None: self.rssi.append(rssi)
        if snr  is not None: self.snr.append(snr)

    def pdr(self) -> float:
        return self.rx / self.tx * 100 if self.tx else 0.0

    def _fmt(self, vals: list, unit: str = '') -> str:
        if not vals:
            return '—'
        return f'{min(vals)}{unit} / {sum(vals)/len(vals):.1f}{unit} / {max(vals)}{unit}'

    def rssi_str(self) -> str: return self._fmt(self.rssi, ' dBm')
    def snr_str(self)  -> str: return self._fmt([round(v,1) for v in self.snr], ' dB')


# ── ROS 2 node (runs in background thread) ───────────────────────────────────

class _PoseNode(Node if _ROS else object):
    def __init__(self, pose_cb) -> None:
        if _ROS:
            super().__init__('survey_robot_ui')
            self.create_subscription(
                PoseWithCovarianceStamped, '/amcl_pose',
                lambda msg: pose_cb(
                    msg.pose.pose.position.x,
                    msg.pose.pose.position.y,
                    msg.header.frame_id,
                ), _AMCL_QOS)
            if _MARKER:
                self._marker_pub = self.create_publisher(
                    MarkerArray, '/lora_survey/markers', 10)
            else:
                self._marker_pub = None

    def publish_marker(self, x: float, y: float, rssi: int | None, idx: int) -> None:
        if not _MARKER or not self._marker_pub:
            return
        # Stronger RSSI → saturated green; weaker → faded toward white.
        if rssi is None:
            r, g, b = 0.85, 1.0, 0.85
        else:
            t = (rssi + 110) / 60.0   # -110 dBm → 0, -50 dBm → 1
            t = max(0.0, min(1.0, t))
            fade = (1.0 - t) * 0.85
            r, g, b = fade, 1.0, fade

        sphere = Marker()
        sphere.header.frame_id = 'map'
        sphere.ns = 'rssi'
        sphere.id = idx * 2
        sphere.type = Marker.SPHERE
        sphere.action = Marker.ADD
        sphere.pose.position.x = x
        sphere.pose.position.y = y
        sphere.pose.position.z = 0.1
        sphere.pose.orientation.w = 1.0
        sphere.scale.x = sphere.scale.y = sphere.scale.z = 0.3
        sphere.color.r, sphere.color.g, sphere.color.b, sphere.color.a = r, g, b, 1.0

        label = Marker()
        label.header.frame_id = 'map'
        label.ns = 'rssi_text'
        label.id = idx * 2 + 1
        label.type = Marker.TEXT_VIEW_FACING
        label.action = Marker.ADD
        label.pose.position.x = x
        label.pose.position.y = y
        label.pose.position.z = 0.5
        label.pose.orientation.w = 1.0
        label.scale.z = 0.25
        label.color.r = label.color.g = label.color.b = 0.0
        label.color.a = 1.0
        label.text = f'{rssi} dBm' if rssi is not None else 'n/a'

        ma = MarkerArray()
        ma.markers.append(sphere)
        ma.markers.append(label)
        self._marker_pub.publish(ma)


# ── main app ─────────────────────────────────────────────────────────────────

class RobotApp(tk.Tk):
    def __init__(self) -> None:
        super().__init__()
        self.title('LoRaWAN RF Survey — Robot')
        self.configure(bg='#0f1115')
        self._ser: serial.Serial | None = None
        self._stats = Stats()
        self._records: list[dict] = []
        self._running = False
        self._tx_after_id: Optional[str] = None
        self._index = 0
        self._pose = (0.0, 0.0)      # (lat/x, lon/y)
        self._map_name = ''
        self._q: queue.Queue = queue.Queue()
        self._tx_queue: queue.Queue = queue.Queue()
        self._ser_lock = threading.Lock()
        self._tx_worker_running = False
        self._join_abort = threading.Event()
        self._tx_done_event = threading.Event()
        self._ros_node: Optional[_PoseNode] = None
        self._build()
        self._refresh_ports()
        self._load_config()
        self.after(200, self._drain_queue)
        self.protocol('WM_DELETE_WINDOW', self._on_close)
        if _ROS:
            threading.Thread(target=self._ros_thread, daemon=True).start()

    # ── config persistence ────────────────────────────────────────────────────

    def _load_config(self) -> None:
        try:
            cfg = json.loads(_CFG_FILE.read_text(encoding='utf-8'))
        except Exception:
            return
        port = cfg.get('port', '')
        if port:
            vals = list(self._port_cb['values'])
            match = next((v for v in vals if v.startswith(port)), None)
            if match:
                self._port_var.set(match)

    def _save_config(self) -> None:
        try:
            port = self._selected_port()
            _CFG_FILE.write_text(
                json.dumps({'port': port}, indent=2),
                encoding='utf-8')
        except Exception:
            pass

    def _on_close(self) -> None:
        self._save_config()
        self.destroy()

    # ── layout ───────────────────────────────────────────────────────────────

    def _build(self) -> None:
        DARK = '#0f1115'; CARD = '#1a1d24'; MUT = '#8a92a3'
        style = ttk.Style(self)
        style.theme_use('clam')
        style.configure('TFrame',    background=DARK)
        style.configure('TLabel',    background=DARK, foreground='#e6e8ed')
        style.configure('TButton',   background='#2a2e38', foreground='#e6e8ed')
        style.configure('TEntry',    fieldbackground='#0c0e13', foreground='#e6e8ed',
                        insertcolor='#e6e8ed')
        style.configure('Treeview',  background=CARD, foreground='#e6e8ed',
                        fieldbackground=CARD, rowheight=22)
        style.configure('Treeview.Heading', background='#2a2e38',
                        foreground=MUT, font=('system', 9))

        # ── top bar ──
        top = ttk.Frame(self, padding=8)
        top.pack(fill='x')

        ttk.Label(top, text='Port:').pack(side='left')
        self._port_var = tk.StringVar()
        self._port_cb = ttk.Combobox(top, textvariable=self._port_var,
                                     width=24, state='readonly')
        self._port_cb.pack(side='left', padx=(4,4))
        ttk.Button(top, text='Refresh', command=self._refresh_ports).pack(side='left')
        self._conn_btn = ttk.Button(top, text='Connect', command=self._toggle_serial)
        self._conn_btn.pack(side='left', padx=(8,4))
        self._conn_lbl = ttk.Label(top, text='disconnected', foreground='#ff6b6b')
        self._join_btn = ttk.Button(top, text='Join', command=self._join,
                                    state='disabled')
        self._join_lbl = ttk.Label(top, text='not joined', foreground='#ff6b6b')
        self._conn_lbl.pack(side='left', padx=4)
        self._join_btn.pack(side='left', padx=(8,2))
        self._join_lbl.pack(side='left', padx=4)

        ros_color = '#3ddc84' if _ROS else '#ff6b6b'
        ros_text  = f'ROS {"OK" if _ROS else "N/A"}'
        ttk.Label(top, text=ros_text, foreground=ros_color).pack(side='left', padx=12)
        self._map_lbl = ttk.Label(top, text='map: —', foreground=MUT)
        self._map_lbl.pack(side='left')

        # fallback position input (shown when no ROS)
        self._pos_frame = ttk.Frame(self)
        ttk.Label(self._pos_frame, text='Lat/X:').pack(side='left', padx=(8,2))
        self._lat_var = tk.StringVar(value='0.0')
        ttk.Entry(self._pos_frame, textvariable=self._lat_var, width=12).pack(side='left')
        ttk.Label(self._pos_frame, text='Lon/Y:').pack(side='left', padx=(8,2))
        self._lon_var = tk.StringVar(value='0.0')
        ttk.Entry(self._pos_frame, textvariable=self._lon_var, width=12).pack(side='left')
        if not _ROS:
            self._pos_frame.pack(fill='x', padx=8, pady=2)

        # ── RF config (DR / SF) ──
        rf_frame = ttk.Frame(self, padding=(8, 2))
        rf_frame.pack(fill='x')
        ttk.Label(rf_frame, text='Data rate:', width=11,
                  anchor='w').pack(side='left')
        self._dr_var = tk.StringVar(value=_DR_OPTS[5][0])  # DR5 / SF7 default
        self._dr_cb = ttk.Combobox(rf_frame, textvariable=self._dr_var,
                                   values=[t for (t, _) in _DR_OPTS],
                                   state='readonly', width=36)
        self._dr_cb.pack(side='left', padx=(4, 4))
        self._apply_dr_btn = ttk.Button(rf_frame, text='Apply (ADR off)',
                                        command=self._apply_dr,
                                        state='disabled')
        self._apply_dr_btn.pack(side='left', padx=(4, 8))
        ttk.Label(rf_frame, text='Current:', foreground=MUT).pack(side='left')
        self._dr_cur_var = tk.StringVar(value='—')
        ttk.Label(rf_frame, textvariable=self._dr_cur_var,
                  font=('system', 10, 'bold')).pack(side='left', padx=(4, 0))

        # ── RF config (TX power) ──
        tp_frame = ttk.Frame(self, padding=(8, 2))
        tp_frame.pack(fill='x')
        ttk.Label(tp_frame, text='TX power:', width=11,
                  anchor='w').pack(side='left')
        self._txp_var = tk.StringVar(value=_TXP_OPTS[0][0])  # max power default
        self._txp_cb = ttk.Combobox(tp_frame, textvariable=self._txp_var,
                                    values=[t for (t, _) in _TXP_OPTS],
                                    state='readonly', width=36)
        self._txp_cb.pack(side='left', padx=(4, 4))
        self._apply_txp_btn = ttk.Button(tp_frame, text='Apply (ADR off)',
                                         command=self._apply_txp,
                                         state='disabled')
        self._apply_txp_btn.pack(side='left', padx=(4, 8))
        ttk.Label(tp_frame, text='Current:', foreground=MUT).pack(side='left')
        self._txp_cur_var = tk.StringVar(value='—')
        ttk.Label(tp_frame, textvariable=self._txp_cur_var,
                  font=('system', 10, 'bold')).pack(side='left', padx=(4, 0))

        # ── log area ──
        logs = ttk.Frame(self)
        logs.pack(fill='both', expand=True, padx=8, pady=4)

        # UL log
        ul_f = ttk.LabelFrame(logs, text='Uplink sent', padding=4)
        ul_f.pack(side='left', fill='both', expand=True)
        ul_cols = ('time','idx','lat','lon')
        self._ul_tree = ttk.Treeview(ul_f, columns=ul_cols, show='headings', height=10)
        for col, w in zip(ul_cols, (75,50,100,100)):
            self._ul_tree.heading(col, text=col)
            self._ul_tree.column(col, width=w, anchor='center')
        self._ul_tree.pack(fill='both', expand=True)

        # DL log
        dl_f = ttk.LabelFrame(logs, text='Downlink received', padding=4)
        dl_f.pack(side='right', fill='both', expand=True, padx=(8,0))
        dl_cols = ('time','idx','rssi','snr','win')
        self._dl_tree = ttk.Treeview(dl_f, columns=dl_cols, show='headings', height=10)
        for col, w in zip(dl_cols, (75,50,65,60,50)):
            self._dl_tree.heading(col, text=col)
            self._dl_tree.column(col, width=w, anchor='center')
        self._dl_tree.pack(fill='both', expand=True)

        # ── stats bar ──
        stat_f = ttk.Frame(self, padding=6)
        stat_f.pack(fill='x', padx=8)
        self._stat_vars: dict[str, tk.StringVar] = {}
        for label in ('TX', 'RX', 'PDR %', 'DL RSSI', 'DL SNR'):
            ttk.Label(stat_f, text=label+':', foreground=MUT).pack(side='left', padx=(8,2))
            v = tk.StringVar(value='—')
            ttk.Label(stat_f, textvariable=v, font=('system', 10, 'bold')).pack(side='left', padx=(0,6))
            self._stat_vars[label] = v

        # ── system log + raw serial, side by side ──
        term_row = ttk.Frame(self)
        term_row.pack(fill='x', padx=8, pady=(0, 4))

        term_frame = ttk.LabelFrame(term_row, text='System log', padding=4)
        term_frame.pack(side='left', fill='both', expand=True, padx=(0, 4))
        self._term = tk.Text(term_frame, height=8, width=48,
                             bg='#0c0e13', fg='#c8ccd4',
                             insertbackground='#c8ccd4', font=('Courier', 9),
                             state='disabled', wrap='none', borderwidth=0)
        term_vsb = ttk.Scrollbar(term_frame, orient='vertical',
                                 command=self._term.yview)
        self._term.configure(yscrollcommand=term_vsb.set)
        term_vsb.pack(side='right', fill='y')
        self._term.pack(side='left', fill='both', expand=True)
        for tag, color in (('info', '#c8ccd4'), ('warn', '#ffb454'),
                           ('err', '#ff6b6b'),  ('ok',  '#3ddc84'),
                           ('tx',  '#4ea8ff'),  ('rx',  '#89d185'),
                           ('mut', MUT)):
            self._term.tag_configure(tag, foreground=color)

        raw_frame = ttk.LabelFrame(term_row, text='Serial (raw)', padding=4)
        raw_frame.pack(side='left', fill='both', expand=True)
        self._raw_term = tk.Text(raw_frame, height=8, width=48,
                                 bg='#0c0e13', fg='#c8ccd4',
                                 insertbackground='#c8ccd4',
                                 font=('Courier', 9), state='disabled',
                                 wrap='none', borderwidth=0)
        raw_vsb = ttk.Scrollbar(raw_frame, orient='vertical',
                                command=self._raw_term.yview)
        self._raw_term.configure(yscrollcommand=raw_vsb.set)
        raw_vsb.pack(side='right', fill='y')
        self._raw_term.pack(side='left', fill='both', expand=True)
        self._raw_term.tag_configure('tx', foreground='#4ea8ff')
        self._raw_term.tag_configure('rx', foreground='#c8ccd4')

        # ── bottom bar ──
        bot = ttk.Frame(self, padding=8)
        bot.pack(fill='x')
        self._start_btn = ttk.Button(bot, text='▶ Start', command=self._start,
                                     state='disabled')
        self._start_btn.pack(side='left', padx=4)
        self._stop_btn = ttk.Button(bot, text='■ Stop', command=self._stop,
                                    state='disabled')
        self._stop_btn.pack(side='left', padx=4)
        ttk.Button(bot, text='💾 Save CSV', command=self._save_csv).pack(side='left', padx=4)
        ttk.Label(bot, text='Interval (s):').pack(side='left', padx=(16,2))
        self._interval = tk.StringVar(value='60')
        ttk.Entry(bot, textvariable=self._interval, width=5).pack(side='left')
        for s in (10, 30, 60):
            ttk.Button(bot, text=f'{s}s', width=4,
                       command=lambda v=s: self._interval.set(str(v))
                       ).pack(side='left', padx=(2, 0))
        self._status = tk.StringVar(value='Connect serial port first.')
        ttk.Label(bot, textvariable=self._status, foreground=MUT).pack(side='right', padx=8)

    # ── terminal log ─────────────────────────────────────────────────────────

    def _log(self, msg: str, level: str = 'info') -> None:
        ts = datetime.now().strftime('%H:%M:%S')
        self._term.configure(state='normal')
        self._term.insert('end', f'[{ts}] {msg}\n', level)
        end = int(self._term.index('end-1c').split('.')[0])
        if end > 500:
            self._term.delete('1.0', f'{end-500}.0')
        self._term.see('end')
        self._term.configure(state='disabled')

    def _raw_log(self, line: str, direction: str) -> None:
        ts = datetime.now().strftime('%H:%M:%S.%f')[:-3]
        arrow = '→' if direction == 'tx' else '←'
        self._raw_term.configure(state='normal')
        self._raw_term.insert('end', f'[{ts}] {arrow} {line}\n', direction)
        end = int(self._raw_term.index('end-1c').split('.')[0])
        if end > 1000:
            self._raw_term.delete('1.0', f'{end-1000}.0')
        self._raw_term.see('end')
        self._raw_term.configure(state='disabled')

    def _raw_cb(self, direction: str, line: str) -> None:
        """Thread-safe callback passed to _query() and _send_at(). Mirrors raw
        serial traffic to the main queue AND detects TX-completion events
        here so that no matter who consumed the line first — _query() reading
        its own response or _serial_reader() reading async events — the
        _tx_done_event gets set exactly once per incoming line."""
        self._q.put(('raw', direction, line))
        if direction != 'rx':
            return
        if _TX_DONE_RE.search(line):
            self._tx_done_event.set()

    # ── ports ─────────────────────────────────────────────────────────────────

    def _refresh_ports(self) -> None:
        ports = serial.tools.list_ports.comports()
        vals = [f'{p.device}  {p.description}' for p in ports]
        self._port_cb['values'] = vals
        if vals:
            self._port_cb.current(0)

    def _selected_port(self) -> str:
        raw = self._port_var.get()
        return raw.split()[0] if raw else ''

    # ── serial ────────────────────────────────────────────────────────────────

    def _toggle_serial(self) -> None:
        if self._ser and self._ser.is_open:
            self._running = False
            if self._tx_after_id is not None:
                self.after_cancel(self._tx_after_id)
                self._tx_after_id = None
            self._ser.close()
            self._ser = None
            while not self._tx_queue.empty():
                try:
                    self._tx_queue.get_nowait()
                except queue.Empty:
                    break
            self._conn_lbl.configure(text='disconnected', foreground='#ff6b6b')
            self._conn_btn.configure(text='Connect')
            self._start_btn['state'] = 'disabled'
            self._apply_dr_btn['state'] = 'disabled'
            self._apply_txp_btn['state'] = 'disabled'
            self._dr_cur_var.set('—')
            self._txp_cur_var.set('—')
            self._log('Serial closed', 'warn')
            return
        port = self._selected_port()
        if not port:
            return
        try:
            self._ser = _open_serial(port)
            time.sleep(0.5)
            self._ser.reset_input_buffer()
            self._conn_lbl.configure(text='connected', foreground='#3ddc84')
            self._conn_btn.configure(text='Disconnect')
            self._join_btn['state'] = 'normal'
            self._status.set(f'Connected to {port}. Checking join status…')
            self._log(f'Serial opened: {port} @ 115200', 'ok')
            self._save_config()
            self._apply_dr_btn['state'] = 'normal'
            self._apply_txp_btn['state'] = 'normal'
            threading.Thread(target=self._serial_reader, daemon=True).start()
            threading.Thread(target=self._check_join_status, daemon=True).start()
            threading.Thread(target=self._query_dr, daemon=True).start()
            threading.Thread(target=self._query_txp, daemon=True).start()
            if not self._tx_worker_running:
                self._tx_worker_running = True
                threading.Thread(target=self._tx_worker, daemon=True).start()
        except Exception as exc:
            messagebox.showerror('Serial error', str(exc))
            self._log(f'Serial error: {exc}', 'err')

    def _check_join_status(self) -> None:
        """Read AT+NJS=? once and report to main thread."""
        time.sleep(0.5)
        with self._ser_lock:
            resp = _query(self._ser, 'AT+NJS=?', timeout=3.0,
                          log_cb=self._raw_cb)
        joined = any('1' in l for l in resp if 'NJS' in l or l.strip() == '1')
        self._q.put(('join_status', joined))

    def _join(self) -> None:
        self._join_btn['state'] = 'disabled'
        self._join_lbl.configure(text='joining…', foreground='#ffb454')
        self._status.set('Sending AT+JOIN…')
        self._log('AT+JOIN=1:0:8:0', 'tx')
        threading.Thread(target=self._join_worker, daemon=True).start()

    def _join_worker(self) -> None:
        self._join_abort.clear()
        with self._ser_lock:
            resp = _query(self._ser, 'AT+JOIN=1:0:8:0', timeout=3.0,
                          log_cb=self._raw_cb)

        if any('+EVT:JOINED' in l for l in resp):
            self._q.put(('join_status', True))
            return

        for _ in range(30):
            if self._join_abort.wait(timeout=2.0):   # JOIN_FAILED 이벤트 → 즉시 종료
                break
            if not self._ser or not self._ser.is_open:
                return
            with self._ser_lock:
                njs_resp = _query(self._ser, 'AT+NJS=?', timeout=3.0,
                                  log_cb=self._raw_cb)
            if any('1' in l for l in njs_resp if 'NJS' in l or l.strip() == '1'):
                self._q.put(('join_status', True))
                return

        self._q.put(('join_status', False))

    # ── DR / SF control ──────────────────────────────────────────────────────

    def _apply_dr(self) -> None:
        label = self._dr_var.get()
        dr = next((v for (t, v) in _DR_OPTS if t == label), None)
        if dr is None:
            return
        self._apply_dr_btn['state'] = 'disabled'
        self._log(f'AT+ADR=0 ; AT+DR={dr}', 'tx')
        threading.Thread(target=self._apply_dr_worker, args=(dr,),
                         daemon=True).start()

    def _apply_dr_worker(self, dr: int) -> None:
        if not self._ser or not self._ser.is_open:
            self._q.put(('dr_applied', False, '?'))
            return
        with self._ser_lock:
            r1 = _query(self._ser, 'AT+ADR=0', timeout=2.0, log_cb=self._raw_cb)
            r2 = _query(self._ser, f'AT+DR={dr}', timeout=2.0, log_cb=self._raw_cb)
            r3 = _query(self._ser, 'AT+DR=?', timeout=2.0, log_cb=self._raw_cb)
        ok = (any('OK' in l for l in r1)
              and any('OK' in l for l in r2))
        self._q.put(('dr_applied', ok, _parse_dr_response(r3)))

    def _query_dr(self) -> None:
        time.sleep(0.3)  # let module settle after connect
        if not self._ser or not self._ser.is_open:
            return
        with self._ser_lock:
            resp = _query(self._ser, 'AT+DR=?', timeout=2.0,
                          log_cb=self._raw_cb)
        self._q.put(('dr_current', _parse_dr_response(resp)))

    def _apply_txp(self) -> None:
        label = self._txp_var.get()
        txp = next((v for (t, v) in _TXP_OPTS if t == label), None)
        if txp is None:
            return
        self._apply_txp_btn['state'] = 'disabled'
        self._log(f'AT+ADR=0 ; AT+TXP={txp}', 'tx')
        threading.Thread(target=self._apply_txp_worker, args=(txp,),
                         daemon=True).start()

    def _apply_txp_worker(self, txp: int) -> None:
        if not self._ser or not self._ser.is_open:
            self._q.put(('txp_applied', False, '?'))
            return
        with self._ser_lock:
            r1 = _query(self._ser, 'AT+ADR=0', timeout=2.0, log_cb=self._raw_cb)
            r2 = _query(self._ser, f'AT+TXP={txp}', timeout=2.0, log_cb=self._raw_cb)
            r3 = _query(self._ser, 'AT+TXP=?', timeout=2.0, log_cb=self._raw_cb)
        ok = (any('OK' in l for l in r1)
              and any('OK' in l for l in r2))
        self._q.put(('txp_applied', ok, _parse_txp_response(r3)))

    def _query_txp(self) -> None:
        time.sleep(0.5)  # stagger after _query_dr
        if not self._ser or not self._ser.is_open:
            return
        with self._ser_lock:
            resp = _query(self._ser, 'AT+TXP=?', timeout=2.0,
                          log_cb=self._raw_cb)
        self._q.put(('txp_current', _parse_txp_response(resp)))

    def _serial_reader(self) -> None:
        """Background thread: read serial lines and forward to queue.
        Holds _ser_lock for each short readline so _send_uplink can
        acquire the lock between reads to send its AT command safely.
        """
        while self._ser and self._ser.is_open:
            try:
                with self._ser_lock:
                    raw = self._ser.readline()   # returns after 0.1 s max
            except Exception as exc:
                self._q.put(('log', f'serial read error: {exc}', 'err'))
                break
            if not raw:
                continue
            line = raw.decode('ascii', errors='replace').strip()
            if not line:
                continue
            # Mirror to raw terminal and detect TX_DONE (via _raw_cb)
            self._raw_cb('rx', line)
            rx = _parse_rx(line)
            if rx is not None:
                self._q.put(('rx', rx))
            elif '+EVT:JOINED' in line:
                self._q.put(('join_status', True))
            elif '+EVT:JOIN_FAILED' in line:
                self._join_abort.set()
                self._q.put(('join_status', False))

    # ── queue drain ───────────────────────────────────────────────────────────

    def _drain_queue(self) -> None:
        try:
            while True:
                item = self._q.get_nowait()
                try:
                    self._handle_q_item(item)
                except Exception as exc:
                    # Never let one bad item kill the drain loop
                    import traceback
                    traceback.print_exc()
                    try:
                        self._log(f'drain error on {item[0] if item else "?"}: {exc}', 'err')
                    except Exception:
                        pass
        except queue.Empty:
            pass
        self.after(200, self._drain_queue)

    def _handle_q_item(self, item) -> None:
        tag = item[0]
        if tag == 'rx':
            self._handle_rx(item[1])
        elif tag == 'tx_done':
            _, x, y, idx, ok, done = item
            t = datetime.now().strftime('%H:%M:%S')
            self._ul_tree.insert('', 0, values=(t, idx, f'{x:.4f}', f'{y:.4f}'))
            if len(self._ul_tree.get_children()) > 200:
                self._ul_tree.delete(self._ul_tree.get_children()[-1])
            self._stats.tx += 1
            self._update_stats()
            if ok and done:
                status_txt, level = 'OK', 'tx'
            elif ok and not done:
                status_txt, level = 'OK (no TX_DONE within 3s)', 'warn'
            else:
                status_txt, level = 'FAILED', 'err'
            self._status.set(f'UL #{idx} {status_txt}  {t}')
            self._log(
                f'TX #{idx} x={x:.4f} y={y:.4f} {status_txt}',
                level,
            )
        elif tag == 'join_status':
            joined = item[1]
            if joined:
                self._join_lbl.configure(text='joined', foreground='#3ddc84')
                self._start_btn['state'] = 'normal'
                self._join_btn['state'] = 'disabled'
                self._log('JOINED', 'ok')
            else:
                self._join_lbl.configure(text='not joined', foreground='#ff6b6b')
                self._start_btn['state'] = 'disabled'
                self._join_btn['state'] = 'normal'
                self._log('not joined', 'warn')
        elif tag == 'pose':
            _, x, y, frame = item
            self._pose = (x, y)
            self._map_name = frame
            self._map_lbl.configure(text=f'map: {frame}')
        elif tag == 'raw':
            _, direction, line = item
            self._raw_log(line, direction)
        elif tag == 'log':
            _, msg, level = item
            self._log(msg, level)
        elif tag == 'dr_current':
            cur = item[1]
            if cur.isdigit():
                sf = 12 - int(cur)
                self._dr_cur_var.set(f'DR{cur} (SF{sf})')
                self._dr_var.set(_DR_LABEL_BY_N.get(int(cur),
                                                   self._dr_var.get()))
                self._log(f'Current data rate: DR{cur} (SF{sf})',
                          'info')
            else:
                self._dr_cur_var.set('?')
        elif tag == 'dr_applied':
            _, ok, cur = item
            if self._ser and self._ser.is_open:
                self._apply_dr_btn['state'] = 'normal'
            if cur.isdigit():
                sf = 12 - int(cur)
                self._dr_cur_var.set(f'DR{cur} (SF{sf})')
            self._log(
                f'DR apply: {"OK" if ok else "FAILED"}  '
                f'current=DR{cur}'
                + (f' (SF{12 - int(cur)})' if cur.isdigit() else ''),
                'ok' if ok else 'err',
            )
        elif tag == 'txp_current':
            cur = item[1]
            if cur.isdigit():
                dbm = 14 - 2 * int(cur)
                self._txp_cur_var.set(f'TXP{cur} ({dbm} dBm)')
                self._txp_var.set(_TXP_LABEL_BY_N.get(
                    int(cur), self._txp_var.get()))
                self._log(f'Current TX power: TXP{cur} ({dbm} dBm)',
                          'info')
            else:
                self._txp_cur_var.set('?')
        elif tag == 'txp_applied':
            _, ok, cur = item
            if self._ser and self._ser.is_open:
                self._apply_txp_btn['state'] = 'normal'
            if cur.isdigit():
                dbm = 14 - 2 * int(cur)
                self._txp_cur_var.set(f'TXP{cur} ({dbm} dBm)')
            self._log(
                f'TXP apply: {"OK" if ok else "FAILED"}  '
                f'current=TXP{cur}'
                + (f' ({14 - 2 * int(cur)} dBm)'
                   if cur.isdigit() else ''),
                'ok' if ok else 'err',
            )

    def _handle_rx(self, rx: DownlinkRx) -> None:
        dl_idx = '?'
        if rx.fport == sc.FPORT:
            try:
                d = sc.decode_downlink(rx.payload)
                dl_idx = d['index']
            except Exception:
                pass

        t = datetime.now().strftime('%H:%M:%S')
        self._dl_tree.insert('', 0, values=(t, dl_idx, rx.rssi, rx.snr, rx.rx_window or '?'))
        if len(self._dl_tree.get_children()) > 200:
            self._dl_tree.delete(self._dl_tree.get_children()[-1])

        self._stats.add_rx(rx.rssi, rx.snr)
        x, y = self._pose
        record = dict(robot_time=t, index=self._index,
                      lat=x, lon=y,
                      rssi=rx.rssi, snr=rx.snr,
                      window=rx.rx_window, rx_index=dl_idx)
        self._records.append(record)

        if self._ros_node and _MARKER:
            self._ros_node.publish_marker(x, y, rx.rssi, len(self._records))

        self._log(
            f'RX win={rx.rx_window or "?"} fPort={rx.fport} idx={dl_idx} '
            f'rssi={rx.rssi} snr={rx.snr}',
            'rx',
        )
        self._update_stats()

    def _update_stats(self) -> None:
        s = self._stats
        self._stat_vars['TX'].set(str(s.tx))
        self._stat_vars['RX'].set(str(s.rx))
        self._stat_vars['PDR %'].set(f'{s.pdr():.1f}%')
        self._stat_vars['DL RSSI'].set(s.rssi_str())
        self._stat_vars['DL SNR'].set(s.snr_str())

    # ── TX loop ───────────────────────────────────────────────────────────────

    def _start(self) -> None:
        # Defensive: if a previous chain's after() is still pending (e.g.
        # user double-clicked Start), cancel it before launching a fresh one.
        if self._tx_after_id is not None:
            self.after_cancel(self._tx_after_id)
            self._tx_after_id = None
        self._running = True
        self._start_btn['state'] = 'disabled'
        self._stop_btn['state']  = 'normal'
        self._log(f'TX loop started (interval={self._interval.get()}s)', 'ok')
        self._tx_loop()

    def _stop(self) -> None:
        self._running = False
        # Cancel the pending next tick so a later Start doesn't revive the
        # old chain alongside a new one (would double the TX frequency).
        if self._tx_after_id is not None:
            self.after_cancel(self._tx_after_id)
            self._tx_after_id = None
        self._start_btn['state'] = 'normal'
        self._stop_btn['state']  = 'disabled'
        self._status.set('Stopped.')
        self._log('TX loop stopped', 'warn')

    def _tx_loop(self) -> None:
        if not self._running:
            return
        try:
            ms = max(1000, int(float(self._interval.get()) * 1000))
        except ValueError:
            ms = 60000

        # Skip this tick if previous TX still in flight — keeps cadence
        # regular and prevents backlog / out-of-order completion.
        if self._tx_queue.qsize() > 0:
            self._log('TX skipped: previous frame still in flight', 'warn')
            self._tx_after_id = self.after(ms, self._tx_loop)
            return

        # Capture position and index on main thread, then enqueue for worker
        if _ROS:
            x, y = self._pose
        else:
            try:
                x = float(self._lat_var.get())
                y = float(self._lon_var.get())
            except ValueError:
                x = y = 0.0
        idx = self._index
        self._index = (self._index + 1) & 0xFFFF
        self._tx_queue.put((x, y, idx))
        self._tx_after_id = self.after(ms, self._tx_loop)

    def _tx_worker(self) -> None:
        """Single worker thread: drains _tx_queue FIFO, sends each frame
        under _ser_lock, then waits for +EVT:TX_DONE (or equivalent) before
        taking the next item. AT+SEND 'OK' only acknowledges command
        acceptance; RF transmission + RX windows take ~1-3 s more, during
        which the module rejects new sends. Waiting on TX_DONE keeps us in
        sync. _raw_cb sets the event whether the line was consumed by
        _query() or _serial_reader(), so detection is symmetric."""
        try:
            while True:
                try:
                    item = self._tx_queue.get(timeout=0.5)
                except queue.Empty:
                    if not self._ser or not self._ser.is_open:
                        return
                    continue
                if not self._ser or not self._ser.is_open:
                    continue
                try:
                    x, y, idx = item
                    payload = sc.encode_uplink(x, y, time.time(), idx)
                    self._tx_done_event.clear()
                    with self._ser_lock:
                        ok = _send_at(self._ser, sc.FPORT, payload,
                                      log_cb=self._raw_cb)
                    # 3 s is generous: SF12 airtime ~1.5 s + RX1/RX2 ~2 s.
                    # Lock is released so _serial_reader can parse events.
                    done = (self._tx_done_event.wait(timeout=3.0)
                            if ok else False)
                    self._q.put(('tx_done', x, y, idx, ok, done))
                except Exception as exc:
                    # Never let one bad frame kill the worker — survey runs
                    # for hours and must keep going.
                    self._q.put(('log', f'tx worker error: {exc}', 'err'))
        finally:
            self._tx_worker_running = False

    # ── ROS thread ────────────────────────────────────────────────────────────

    def _ros_thread(self) -> None:
        try:
            rclpy.init()
            self._ros_node = _PoseNode(
                lambda x, y, frame: self._q.put(('pose', x, y, frame))
            )
            rclpy.spin(self._ros_node)
        except Exception:
            pass

    # ── CSV ───────────────────────────────────────────────────────────────────

    def _save_csv(self) -> None:
        if not self._records:
            messagebox.showinfo('No data', 'No records to save.')
            return
        path = filedialog.asksaveasfilename(
            defaultextension='.csv',
            filetypes=[('CSV', '*.csv')],
            initialfile=f'survey_robot_{datetime.now().strftime("%Y%m%d_%H%M%S")}.csv',
        )
        if not path:
            return
        fields = ['robot_time','index','lat','lon','rssi','snr','window','rx_index']
        with open(path, 'w', newline='', encoding='utf-8') as f:
            w = csv.DictWriter(f, fieldnames=fields)
            w.writeheader()
            w.writerows(self._records)
        self._status.set(f'Saved {len(self._records)} records → {Path(path).name}')
        self._log(f'Saved {len(self._records)} records → {Path(path).name}', 'ok')


if __name__ == '__main__':
    app = RobotApp()
    app.mainloop()
