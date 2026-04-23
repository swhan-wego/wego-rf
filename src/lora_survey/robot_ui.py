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

# ── ROS 2 optional import ────────────────────────────────────────────────────
try:
    import rclpy
    from rclpy.node import Node
    from geometry_msgs.msg import PoseWithCovarianceStamped
    try:
        from visualization_msgs.msg import Marker, MarkerArray
        _MARKER = True
    except ImportError:
        _MARKER = False
    _ROS = True
except ImportError:
    _ROS = False
    _MARKER = False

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


def _query(ser: serial.Serial, cmd: str, timeout: float = 3.0) -> list[str]:
    ser.reset_input_buffer()
    ser.write((cmd + '\r\n').encode('ascii'))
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
        out.append(line)
        if line == 'OK' or line.startswith('ERROR') or line.startswith('+CME ERROR'):
            break
    return out


def _send_at(ser: serial.Serial, fport: int, payload: bytes) -> bool:
    hex_str = payload.hex().upper()
    resp = _query(ser, f'AT+SEND={fport}:{hex_str}', timeout=3.0)
    return any('OK' in l for l in resp)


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
                ), 10)
            if _MARKER:
                self._marker_pub = self.create_publisher(
                    MarkerArray, '/survey/rssi_markers', 10)
            else:
                self._marker_pub = None

    def publish_marker(self, x: float, y: float, rssi: int | None, idx: int) -> None:
        if not _MARKER or not self._marker_pub:
            return
        m = Marker()
        m.header.frame_id = 'map'
        m.id = idx
        m.type = Marker.SPHERE
        m.action = Marker.ADD
        m.pose.position.x = x
        m.pose.position.y = y
        m.pose.position.z = 0.1
        m.scale.x = m.scale.y = m.scale.z = 0.3
        r = 1.0 if rssi is None or rssi < -90 else (0.0 if rssi >= -70 else 1.0)
        g = 0.0 if rssi is None or rssi < -70 else (1.0 if rssi >= -70 else 0.5)
        m.color.r, m.color.g, m.color.b, m.color.a = r, g, 0.0, 1.0
        ma = MarkerArray()
        ma.markers.append(m)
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
        self._index = 0
        self._pose = (0.0, 0.0)      # (lat/x, lon/y)
        self._map_name = ''
        self._q: queue.Queue = queue.Queue()
        self._ser_lock = threading.Lock()
        self._join_abort = threading.Event()
        self._ros_node: Optional[_PoseNode] = None
        self._build()
        self._refresh_ports()
        self.after(200, self._drain_queue)
        if _ROS:
            threading.Thread(target=self._ros_thread, daemon=True).start()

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
        self._status = tk.StringVar(value='Connect serial port first.')
        ttk.Label(bot, textvariable=self._status, foreground=MUT).pack(side='right', padx=8)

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
            self._ser.close()
            self._ser = None
            self._conn_lbl.configure(text='disconnected', foreground='#ff6b6b')
            self._conn_btn.configure(text='Connect')
            self._start_btn['state'] = 'disabled'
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
            threading.Thread(target=self._serial_reader, daemon=True).start()
            threading.Thread(target=self._check_join_status, daemon=True).start()
        except Exception as exc:
            messagebox.showerror('Serial error', str(exc))

    def _check_join_status(self) -> None:
        """Read AT+NJS=? once and report to main thread."""
        time.sleep(0.5)
        with self._ser_lock:
            resp = _query(self._ser, 'AT+NJS=?', timeout=3.0)
        joined = any('1' in l for l in resp if 'NJS' in l or l.strip() == '1')
        self._q.put(('join_status', joined))

    def _join(self) -> None:
        self._join_btn['state'] = 'disabled'
        self._join_lbl.configure(text='joining…', foreground='#ffb454')
        self._status.set('Sending AT+JOIN…')
        threading.Thread(target=self._join_worker, daemon=True).start()

    def _join_worker(self) -> None:
        self._join_abort.clear()
        with self._ser_lock:
            resp = _query(self._ser, 'AT+JOIN=1:0:8:0', timeout=3.0)

        if any('+EVT:JOINED' in l for l in resp):
            self._q.put(('join_status', True))
            return

        for _ in range(30):
            if self._join_abort.wait(timeout=2.0):   # JOIN_FAILED 이벤트 → 즉시 종료
                break
            if not self._ser or not self._ser.is_open:
                return
            with self._ser_lock:
                njs_resp = _query(self._ser, 'AT+NJS=?', timeout=3.0)
            if any('1' in l for l in njs_resp if 'NJS' in l or l.strip() == '1'):
                self._q.put(('join_status', True))
                return

        self._q.put(('join_status', False))

    def _serial_reader(self) -> None:
        """Background thread: read serial lines and forward to queue.
        Holds _ser_lock for each short readline so _send_uplink can
        acquire the lock between reads to send its AT command safely.
        """
        while self._ser and self._ser.is_open:
            try:
                with self._ser_lock:
                    raw = self._ser.readline()   # returns after 0.1 s max
            except Exception:
                break
            if not raw:
                continue
            line = raw.decode('ascii', errors='replace').strip()
            if not line:
                continue
            rx = _parse_rx(line)
            if rx is not None:
                self._q.put(('rx', rx))
            elif '+EVT:JOINED' in line:
                self._q.put(('join_status', True))
            elif '+EVT:JOIN_FAILED' in line:
                self._join_abort.set()
                self._q.put(('join_status', False))
            else:
                self._q.put(('evt', line))

    # ── queue drain ───────────────────────────────────────────────────────────

    def _drain_queue(self) -> None:
        try:
            while True:
                item = self._q.get_nowait()
                tag = item[0]
                if tag == 'rx':
                    self._handle_rx(item[1])
                elif tag == 'tx_done':
                    _, x, y, idx, ok = item
                    t = datetime.now().strftime('%H:%M:%S')
                    self._ul_tree.insert('', 0, values=(t, idx, f'{x:.4f}', f'{y:.4f}'))
                    if len(self._ul_tree.get_children()) > 200:
                        self._ul_tree.delete(self._ul_tree.get_children()[-1])
                    self._stats.tx += 1
                    self._update_stats()
                    self._status.set(f'UL #{idx} {"sent" if ok else "FAILED"}  {t}')
                elif tag == 'join_status':
                    joined = item[1]
                    if joined:
                        self._join_lbl.configure(text='joined', foreground='#3ddc84')
                        self._start_btn['state'] = 'normal'
                        self._join_btn['state'] = 'disabled'
                    else:
                        self._join_lbl.configure(text='not joined', foreground='#ff6b6b')
                        self._start_btn['state'] = 'disabled'
                        self._join_btn['state'] = 'normal'
                elif tag == 'pose':
                    _, x, y, frame = item
                    self._pose = (x, y)
                    self._map_name = frame
                    self._map_lbl.configure(text=f'map: {frame}')
        except queue.Empty:
            pass
        self.after(200, self._drain_queue)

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
                      dl_rssi=rx.rssi, dl_snr=rx.snr,
                      dl_window=rx.rx_window, dl_index=dl_idx)
        self._records.append(record)

        if self._ros_node and _MARKER:
            self._ros_node.publish_marker(x, y, rx.rssi, len(self._records))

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
        self._running = True
        self._start_btn['state'] = 'disabled'
        self._stop_btn['state']  = 'normal'
        self._tx_loop()

    def _stop(self) -> None:
        self._running = False
        self._start_btn['state'] = 'normal'
        self._stop_btn['state']  = 'disabled'
        self._status.set('Stopped.')

    def _tx_loop(self) -> None:
        if not self._running:
            return
        # Capture position and index on main thread, then send in background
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
        threading.Thread(
            target=self._send_uplink_worker,
            args=(x, y, idx),
            daemon=True,
        ).start()
        try:
            ms = max(1000, int(float(self._interval.get()) * 1000))
        except ValueError:
            ms = 60000
        self.after(ms, self._tx_loop)

    def _send_uplink_worker(self, x: float, y: float, idx: int) -> None:
        """Background thread: does the actual serial I/O."""
        if not self._ser or not self._ser.is_open:
            return
        payload = sc.encode_uplink(x, y, time.time(), idx)
        with self._ser_lock:
            ok = _send_at(self._ser, sc.FPORT, payload)
        self._q.put(('tx_done', x, y, idx, ok))

    # ── ROS thread ────────────────────────────────────────────────────────────

    def _ros_thread(self) -> None:
        try:
            rclpy.init()
            self._ros_node = _PoseNode(
                lambda x, y, frame: self._q.put(('pose', None, x, y, frame))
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
        fields = ['robot_time','index','lat','lon','dl_rssi','dl_snr','dl_window','dl_index']
        with open(path, 'w', newline='', encoding='utf-8') as f:
            w = csv.DictWriter(f, fieldnames=fields)
            w.writeheader()
            w.writerows(self._records)
        self._status.set(f'Saved {len(self._records)} records → {Path(path).name}')


if __name__ == '__main__':
    app = RobotApp()
    app.mainloop()
