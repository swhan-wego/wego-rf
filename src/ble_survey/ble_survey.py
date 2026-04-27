"""BLE Survey Tool

Reads BLE scan data from NU40 DK (beacon_scanner.ino) via serial,
lets the user choose which devices to survey, records RSSI at each
robot position (from ROS 2 /amcl_pose), and publishes RViz markers.

Usage::
    python ble_survey.py
"""

from __future__ import annotations

import csv
import json
import queue
import serial
import serial.tools.list_ports
import threading
import time
import tkinter as tk
from datetime import datetime
from pathlib import Path
from tkinter import filedialog, messagebox, ttk
from typing import Optional

_CFG_FILE = Path(__file__).parent / 'ble_survey_config.json'

# ── ROS 2 optional ────────────────────────────────────────────────────────────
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

# ── helpers ───────────────────────────────────────────────────────────────────

def _rssi_color(rssi: int | None) -> tuple[float, float, float]:
    """Return (r, g, b) 0-1 for RViz marker color.

    Stronger RSSI → saturated blue; weaker RSSI → faded toward white.
    """
    if rssi is None:
        return (0.85, 0.85, 1.0)
    t = (rssi + 90) / 60.0   # -90 dBm → 0, -30 dBm → 1
    t = max(0.0, min(1.0, t))
    fade = (1.0 - t) * 0.85
    return (fade, fade, 1.0)

def _rssi_tk_color(rssi: int | None) -> str:
    if rssi is None or rssi < -90:
        return '#ff6b6b'
    if rssi < -70:
        return '#ffb454'
    return '#3ddc84'

def _parse_ble_line(line: str) -> dict | None:
    """Parse one CSV line from beacon_scanner.ino."""
    if line.startswith('#'):
        return None
    parts = line.split(',', 5)
    if len(parts) < 5:
        return None
    try:
        return {
            'ts_ms':   int(parts[0]),
            'mac':     parts[1].strip().lower(),
            'name':    parts[2].strip(),
            'rssi':    int(parts[3]),
            'type':    parts[4].strip(),
            'payload': parts[5].strip() if len(parts) > 5 else '',
        }
    except (ValueError, IndexError):
        return None

# ── ROS 2 node ────────────────────────────────────────────────────────────────

class _SurveyNode(Node if _ROS else object):
    def __init__(self, pose_cb) -> None:
        if not _ROS:
            return
        super().__init__('ble_survey')
        self.create_subscription(
            PoseWithCovarianceStamped, '/amcl_pose',
            lambda msg: pose_cb(
                msg.pose.pose.position.x,
                msg.pose.pose.position.y,
                msg.header.frame_id,
            ), _AMCL_QOS)
        if _MARKER:
            self._pub = self.create_publisher(MarkerArray, '/ble_survey/markers', 10)
        else:
            self._pub = None

    def publish_marker(self, mac: str, x: float, y: float,
                       rssi: int | None, uid: int) -> None:
        if not _MARKER or not self._pub:
            return
        r, g, b = _rssi_color(rssi)
        ns = mac.replace(':', '_')

        sphere = Marker()
        sphere.header.frame_id = 'map'
        sphere.ns     = ns
        sphere.id     = uid * 2
        sphere.type   = Marker.SPHERE
        sphere.action = Marker.ADD
        sphere.pose.position.x = x
        sphere.pose.position.y = y
        sphere.pose.position.z = 0.1
        sphere.pose.orientation.w = 1.0
        sphere.scale.x = sphere.scale.y = sphere.scale.z = 0.3
        sphere.color.r, sphere.color.g, sphere.color.b, sphere.color.a = r, g, b, 1.0

        label = Marker()
        label.header.frame_id = 'map'
        label.ns     = ns + '_text'
        label.id     = uid * 2 + 1
        label.type   = Marker.TEXT_VIEW_FACING
        label.action = Marker.ADD
        label.pose.position.x = x
        label.pose.position.y = y
        label.pose.position.z = 0.5
        label.pose.orientation.w = 1.0
        label.scale.z = 0.2
        label.color.r = label.color.g = label.color.b = 0.0
        label.color.a = 1.0
        label.text = f'{rssi} dBm' if rssi is not None else 'n/a'

        ma = MarkerArray()
        ma.markers.extend([sphere, label])
        self._pub.publish(ma)

# ── main app ──────────────────────────────────────────────────────────────────

class BLESurveyApp(tk.Tk):
    def __init__(self) -> None:
        super().__init__()
        self.title('BLE Survey Tool')
        self.configure(bg='#0f1115')
        self.resizable(True, True)

        self._ser: serial.Serial | None = None
        self._q:   queue.Queue = queue.Queue()
        self._running = False
        self._scanning = False          # Discovery scan in progress
        self._scan_stop_job: str | None = None

        self._discovered: dict[str, dict] = {}   # mac → latest parsed row
        self._check_vars: dict[str, tk.BooleanVar] = {}
        self._selected:  set[str] = set()
        self._sel_counts: dict[str, int] = {}    # mac → RSSI count in survey

        self._pose = (0.0, 0.0)
        self._map_frame = ''
        self._records: list[dict] = []
        self._marker_uid = 0

        self._ros_node: Optional[_SurveyNode] = None

        self._build()
        self._refresh_ports()
        self._load_config()
        self.after(200, self._drain_queue)
        self.protocol('WM_DELETE_WINDOW', self._on_close)

        if _ROS:
            threading.Thread(target=self._ros_thread, daemon=True).start()

    # ── layout ───────────────────────────────────────────────────────────────

    def _build(self) -> None:
        DARK = '#0f1115'; CARD = '#1a1d24'; MUT = '#8a92a3'
        style = ttk.Style(self)
        style.theme_use('clam')
        style.configure('TFrame',   background=DARK)
        style.configure('TLabel',   background=DARK, foreground='#e6e8ed')
        style.configure('TButton',  background='#2a2e38', foreground='#e6e8ed')
        style.configure('TEntry',   fieldbackground='#0c0e13', foreground='#e6e8ed',
                        insertcolor='#e6e8ed')
        style.configure('Treeview', background=CARD, foreground='#e6e8ed',
                        fieldbackground=CARD, rowheight=22)
        style.configure('Treeview.Heading', background='#2a2e38',
                        foreground=MUT, font=('system', 9))
        style.map('Treeview', background=[('selected', '#2a4a6e')])

        # ── top bar ──
        top = ttk.Frame(self, padding=8)
        top.pack(fill='x')

        ttk.Label(top, text='Port:').pack(side='left')
        self._port_var = tk.StringVar()
        self._port_cb  = ttk.Combobox(top, textvariable=self._port_var,
                                      width=24, state='readonly')
        self._port_cb.pack(side='left', padx=(4, 4))
        ttk.Button(top, text='Refresh', command=self._refresh_ports).pack(side='left')
        self._conn_btn = ttk.Button(top, text='Connect', command=self._toggle_serial)
        self._conn_btn.pack(side='left', padx=(8, 4))
        self._conn_lbl = ttk.Label(top, text='disconnected', foreground='#ff6b6b')
        self._conn_lbl.pack(side='left', padx=4)

        ttk.Separator(top, orient='vertical').pack(side='left', fill='y', padx=8)
        ros_fg = '#3ddc84' if _ROS else '#ff6b6b'
        self._ros_lbl = ttk.Label(
            top, text=f'ROS {"OK" if _ROS else "N/A"}', foreground=ros_fg)
        self._ros_lbl.pack(side='left', padx=4)
        self._frame_lbl = ttk.Label(top, text='waiting /amcl_pose…',
                                    foreground=MUT)
        self._frame_lbl.pack(side='left', padx=8)
        self._pose_lbl = ttk.Label(top, text='', foreground=MUT,
                                   font=('Consolas', 10, 'bold'))
        self._pose_lbl.pack(side='left', padx=8)

        # ── middle: discovery | selected (collapsible) ──
        mid_bar = ttk.Frame(self)
        mid_bar.pack(fill='x', padx=6)
        self._mid_visible = True
        self._mid_toggle_btn = ttk.Button(
            mid_bar, text='▲ Discovery / Devices',
            command=self._toggle_mid, width=26)
        self._mid_toggle_btn.pack(side='left')

        self._mid = ttk.PanedWindow(self, orient='horizontal')
        self._mid.pack(fill='both', expand=True, padx=6, pady=(0, 4))
        mid = self._mid

        # ── discovery panel ──
        disc = ttk.LabelFrame(mid, text='Discovery', padding=6)
        mid.add(disc, weight=1)

        disc_top = ttk.Frame(disc)
        disc_top.pack(fill='x', pady=(0, 4))
        self._scan_btn = ttk.Button(disc_top, text='Scan 10s',
                                    command=self._start_scan, state='disabled')
        self._scan_btn.pack(side='left', padx=2)
        ttk.Label(disc_top, text='s:', foreground=MUT).pack(side='left')
        self._scan_dur = tk.StringVar(value='10')
        ttk.Entry(disc_top, textvariable=self._scan_dur, width=4).pack(side='left', padx=2)
        self._scan_lbl = ttk.Label(disc_top, text='', foreground=MUT)
        self._scan_lbl.pack(side='left', padx=4)

        disc_btns = ttk.Frame(disc)
        disc_btns.pack(fill='x', pady=(0, 4))
        ttk.Button(disc_btns, text='☑ All',   command=self._check_all).pack(side='left', padx=2)
        ttk.Button(disc_btns, text='☐ Clear', command=self._check_none).pack(side='left', padx=2)
        ttk.Button(disc_btns, text='Add to Survey ▶',
                   command=self._add_to_survey).pack(side='left', padx=(8, 2))

        # Discovery treeview (with embedded checkboxes via tag color)
        disc_cols = ('check', 'mac', 'name', 'rssi', 'type')
        self._disc_tree = ttk.Treeview(disc, columns=disc_cols,
                                       show='headings', height=12)
        for col, w, label in [('check', 30, ''),
                               ('mac',   140, 'MAC'),
                               ('name',  80,  'Name'),
                               ('rssi',  55,  'RSSI'),
                               ('type',  70,  'Type')]:
            self._disc_tree.heading(col, text=label)
            self._disc_tree.column(col, width=w, anchor='center')
        disc_vsb = ttk.Scrollbar(disc, orient='vertical',
                                 command=self._disc_tree.yview)
        self._disc_tree.configure(yscrollcommand=disc_vsb.set)
        self._disc_tree.pack(side='left', fill='both', expand=True)
        disc_vsb.pack(side='left', fill='y')
        self._disc_tree.bind('<ButtonRelease-1>', self._on_disc_click)

        # ── selected panel ──
        sel = ttk.LabelFrame(mid, text='Selected Devices', padding=6)
        mid.add(sel, weight=1)

        sel_cols = ('mac', 'name', 'rssi', 'count')
        self._sel_tree = ttk.Treeview(sel, columns=sel_cols,
                                      show='headings', height=12)
        for col, w, label in [('mac',   140, 'MAC'),
                               ('name',  80,  'Name'),
                               ('rssi',  55,  'Last RSSI'),
                               ('count', 55,  'Count')]:
            self._sel_tree.heading(col, text=label)
            self._sel_tree.column(col, width=w, anchor='center')
        sel_vsb = ttk.Scrollbar(sel, orient='vertical',
                                 command=self._sel_tree.yview)
        self._sel_tree.configure(yscrollcommand=sel_vsb.set)
        self._sel_tree.pack(side='left', fill='both', expand=True)
        sel_vsb.pack(side='left', fill='y')

        ttk.Button(sel, text='Remove selected',
                   command=self._remove_selected).pack(pady=(4, 0))

        # ── log table ──
        self._log_frame = ttk.LabelFrame(self, text='Survey log', padding=4)
        self._log_frame.pack(fill='both', expand=True, padx=6, pady=(0, 4))
        log_frame = self._log_frame

        log_cols = ('robot_time', 'index', 'mac', 'name', 'rssi', 'type', 'lat', 'lon')
        self._log_tree = ttk.Treeview(log_frame, columns=log_cols,
                                      show='headings', height=7)
        for col, w in zip(log_cols, (75, 50, 140, 80, 55, 70, 90, 90)):
            self._log_tree.heading(col, text=col)
            self._log_tree.column(col, width=w, anchor='center')
        log_vsb = ttk.Scrollbar(log_frame, orient='vertical',
                                 command=self._log_tree.yview)
        log_hsb = ttk.Scrollbar(log_frame, orient='horizontal',
                                 command=self._log_tree.xview)
        self._log_tree.configure(yscrollcommand=log_vsb.set,
                                  xscrollcommand=log_hsb.set)
        self._log_tree.grid(row=0, column=0, sticky='nsew')
        log_vsb.grid(row=0, column=1, sticky='ns')
        log_hsb.grid(row=1, column=0, sticky='ew')
        log_frame.rowconfigure(0, weight=1)
        log_frame.columnconfigure(0, weight=1)

        self._log_tree.tag_configure('good', foreground='#3ddc84')
        self._log_tree.tag_configure('warn', foreground='#ffb454')
        self._log_tree.tag_configure('bad',  foreground='#ff6b6b')

        # ── bottom bar ──
        bot = ttk.Frame(self, padding=8)
        bot.pack(fill='x')
        self._start_btn = ttk.Button(bot, text='▶ Start Survey',
                                     command=self._start_survey, state='disabled')
        self._start_btn.pack(side='left', padx=4)
        self._stop_btn  = ttk.Button(bot, text='■ Stop',
                                     command=self._stop_survey, state='disabled')
        self._stop_btn.pack(side='left', padx=4)
        ttk.Button(bot, text='💾 Save CSV', command=self._save_csv).pack(side='left', padx=4)
        self._rec_lbl  = ttk.Label(bot, text='0 records', foreground=MUT)
        self._rec_lbl.pack(side='left', padx=12)
        self._status   = tk.StringVar(value='Connect serial port first.')
        ttk.Label(bot, textvariable=self._status,
                  foreground=MUT).pack(side='right', padx=8)

    # ── port ─────────────────────────────────────────────────────────────────

    def _refresh_ports(self) -> None:
        ports = serial.tools.list_ports.comports()
        vals  = [f'{p.device}  {p.description}' for p in ports]
        self._port_cb['values'] = vals
        if vals:
            self._port_cb.current(0)

    def _selected_port(self) -> str:
        return self._port_var.get().split()[0] if self._port_var.get() else ''

    # ── serial ────────────────────────────────────────────────────────────────

    def _toggle_serial(self) -> None:
        if self._ser and self._ser.is_open:
            self._ser.close()
            self._ser = None
            self._conn_lbl.configure(text='disconnected', foreground='#ff6b6b')
            self._conn_btn.configure(text='Connect')
            self._scan_btn['state'] = 'disabled'
            self._start_btn['state'] = 'disabled'
            return
        port = self._selected_port()
        if not port:
            return
        try:
            self._ser = serial.Serial(port, 115200, timeout=0.1,
                                      dsrdtr=False, rtscts=False)
            time.sleep(0.5)
            self._ser.reset_input_buffer()
        except serial.SerialException as exc:
            messagebox.showerror('Serial error', str(exc))
            return
        self._conn_lbl.configure(text='connected', foreground='#3ddc84')
        self._conn_btn.configure(text='Disconnect')
        self._scan_btn['state'] = 'normal'
        self._status.set(f'Connected to {port}.')
        self._save_config()
        threading.Thread(target=self._serial_reader, daemon=True).start()

    def _serial_reader(self) -> None:
        while self._ser and self._ser.is_open:
            try:
                raw = self._ser.readline()
            except Exception:
                break
            if not raw:
                continue
            line = raw.decode('ascii', errors='replace').strip()
            if not line:
                continue
            parsed = _parse_ble_line(line)
            if parsed:
                self._q.put(('ble', parsed))

    # ── queue drain ───────────────────────────────────────────────────────────

    def _drain_queue(self) -> None:
        try:
            while True:
                item = self._q.get_nowait()
                tag  = item[0]
                if tag == 'ble':
                    self._handle_ble(item[1])
                elif tag == 'pose':
                    _, x, y, frame = item
                    self._pose      = (x, y)
                    self._map_frame = frame
                    self._frame_lbl.configure(text=f'frame: {frame}',
                                              foreground='#3ddc84')
                    self._pose_lbl.configure(text=f'x={x:.3f}  y={y:.3f}',
                                             foreground='#3ddc84')
                elif tag == 'ros_err':
                    self._ros_lbl.configure(text=f'ROS ERR',
                                            foreground='#ff6b6b')
                    self._frame_lbl.configure(text=item[1], foreground='#ff6b6b')
        except queue.Empty:
            pass
        self.after(200, self._drain_queue)

    # ── BLE event ────────────────────────────────────────────────────────────

    def _handle_ble(self, d: dict) -> None:
        mac = d['mac']

        # Always update discovery
        self._discovered[mac] = d
        self._update_disc_row(mac, d)

        # Survey recording
        if self._running and mac in self._selected:
            x, y = self._pose
            t = datetime.now().strftime('%H:%M:%S')
            idx = len(self._records)
            rec = dict(robot_time=t, index=idx, mac=mac, name=d['name'],
                       rssi=d['rssi'], type=d['type'], lat=x, lon=y)
            self._records.append(rec)

            self._sel_counts[mac] = self._sel_counts.get(mac, 0) + 1
            self._update_sel_row(mac, d['rssi'])

            rssi = d['rssi']
            tag = 'good' if rssi >= -70 else ('warn' if rssi >= -90 else 'bad')
            self._log_tree.insert('', 0, tags=(tag,),
                                  values=(t, idx, mac, d['name'], rssi,
                                          d['type'], f'{x:.3f}', f'{y:.3f}'))
            if len(self._log_tree.get_children()) > 500:
                self._log_tree.delete(self._log_tree.get_children()[-1])

            self._rec_lbl.configure(text=f'{len(self._records)} records')

            if self._ros_node:
                self._ros_node.publish_marker(mac, x, y, rssi, self._marker_uid)
                self._marker_uid += 1

    # ── mid panel toggle ─────────────────────────────────────────────────────

    def _toggle_mid(self) -> None:
        if self._mid_visible:
            self._mid.pack_forget()
            self._mid_toggle_btn.configure(text='▼ Discovery / Devices')
        else:
            # Re-insert before the log frame to preserve layout order
            self._mid.pack(fill='both', expand=True, padx=6, pady=(0, 4),
                           before=self._log_frame)
            self._mid_toggle_btn.configure(text='▲ Discovery / Devices')
        self._mid_visible = not self._mid_visible

    # ── config persistence ────────────────────────────────────────────────────

    def _load_config(self) -> None:
        try:
            cfg = json.loads(_CFG_FILE.read_text(encoding='utf-8'))
        except Exception:
            return
        # Restore port selection
        port = cfg.get('port', '')
        if port:
            vals = list(self._port_cb['values'])
            match = next((v for v in vals if v.startswith(port)), None)
            if match:
                self._port_var.set(match)
        # Restore selected devices (shown even before discovery)
        for dev in cfg.get('selected_devices', []):
            mac  = dev.get('mac', '')
            name = dev.get('name', '')
            if mac and mac not in self._selected:
                self._selected.add(mac)
                self._discovered[mac] = {'mac': mac, 'name': name,
                                          'rssi': 0, 'type': '?', 'payload': ''}
                self._sel_tree.insert('', 'end', iid=mac,
                                      values=(mac, name, '—', 0))
        if self._selected:
            self._start_btn['state'] = 'normal'

    def _save_config(self) -> None:
        try:
            port = self._selected_port()
            devs = [{'mac': mac,
                     'name': self._discovered.get(mac, {}).get('name', '')}
                    for mac in self._selected]
            _CFG_FILE.write_text(
                json.dumps({'port': port, 'selected_devices': devs}, indent=2),
                encoding='utf-8')
        except Exception:
            pass

    def _on_close(self) -> None:
        self._save_config()
        self.destroy()

    # ── discovery tree ────────────────────────────────────────────────────────

    def _update_disc_row(self, mac: str, d: dict) -> None:
        if mac not in self._check_vars:
            self._check_vars[mac] = tk.BooleanVar(value=False)
        checked = '☑' if self._check_vars[mac].get() else '☐'
        rssi_str = f'{d["rssi"]} dBm'
        if self._disc_tree.exists(mac):
            self._disc_tree.item(mac, values=(checked, mac, d['name'],
                                              rssi_str, d['type']))
        else:
            self._disc_tree.insert('', 'end', iid=mac,
                                   values=(checked, mac, d['name'],
                                           rssi_str, d['type']))

    def _on_disc_click(self, event: tk.Event) -> None:
        col = self._disc_tree.identify_column(event.x)
        if col != '#1':   # only first column toggles
            return
        row = self._disc_tree.identify_row(event.y)
        if not row:
            return
        var = self._check_vars.get(row)
        if var:
            var.set(not var.get())
            self._update_disc_row(row, self._discovered[row])

    def _check_all(self) -> None:
        for mac, var in self._check_vars.items():
            var.set(True)
            self._update_disc_row(mac, self._discovered[mac])

    def _check_none(self) -> None:
        for mac, var in self._check_vars.items():
            var.set(False)
            self._update_disc_row(mac, self._discovered[mac])

    def _add_to_survey(self) -> None:
        added = 0
        for mac, var in self._check_vars.items():
            if var.get() and mac not in self._selected:
                self._selected.add(mac)
                d = self._discovered[mac]
                self._sel_tree.insert('', 'end', iid=mac,
                                      values=(mac, d['name'], '—', 0))
                added += 1
        if added:
            self._start_btn['state'] = 'normal'
            self._status.set(f'{added} device(s) added. Press ▶ Start Survey.')
            self._save_config()

    # ── selected tree ─────────────────────────────────────────────────────────

    def _update_sel_row(self, mac: str, rssi: int) -> None:
        if self._sel_tree.exists(mac):
            d = self._discovered.get(mac, {})
            self._sel_tree.item(mac, values=(
                mac, d.get('name', ''), f'{rssi} dBm',
                self._sel_counts.get(mac, 0)))

    def _remove_selected(self) -> None:
        for iid in self._sel_tree.selection():
            self._selected.discard(iid)
            self._sel_tree.delete(iid)
        self._save_config()

    # ── scan timer ────────────────────────────────────────────────────────────

    def _start_scan(self) -> None:
        try:
            dur = max(1, int(self._scan_dur.get()))
        except ValueError:
            dur = 10
        self._scan_btn['state'] = 'disabled'
        self._scan_lbl.configure(text=f'scanning {dur}s…')
        self._scanning = True
        if self._scan_stop_job:
            self.after_cancel(self._scan_stop_job)
        self._scan_stop_job = self.after(dur * 1000, self._stop_scan)

    def _stop_scan(self) -> None:
        self._scanning = False
        self._scan_btn['state'] = 'normal'
        n = len(self._discovered)
        self._scan_lbl.configure(text=f'{n} found')
        self._status.set(f'Scan done. {n} device(s) discovered. Check and Add to Survey.')

    # ── survey control ────────────────────────────────────────────────────────

    def _start_survey(self) -> None:
        if not self._selected:
            messagebox.showinfo('No devices', 'Add devices to survey first.')
            return
        self._running = True
        self._start_btn['state'] = 'disabled'
        self._stop_btn['state']  = 'normal'
        self._status.set(f'Surveying {len(self._selected)} device(s)…')

    def _stop_survey(self) -> None:
        self._running = False
        self._start_btn['state'] = 'normal'
        self._stop_btn['state']  = 'disabled'
        self._status.set(f'Stopped. {len(self._records)} records.')

    # ── CSV ───────────────────────────────────────────────────────────────────

    def _save_csv(self) -> None:
        if not self._records:
            messagebox.showinfo('No data', 'No records yet.')
            return
        path = filedialog.asksaveasfilename(
            defaultextension='.csv',
            filetypes=[('CSV', '*.csv')],
            initialfile=f'ble_survey_{datetime.now().strftime("%Y%m%d_%H%M%S")}.csv',
        )
        if not path:
            return
        fields = ['robot_time', 'index', 'mac', 'name', 'rssi', 'type', 'lat', 'lon']
        with open(path, 'w', newline='', encoding='utf-8') as f:
            w = csv.DictWriter(f, fieldnames=fields)
            w.writeheader()
            w.writerows(self._records)
        self._status.set(f'Saved {len(self._records)} records → {Path(path).name}')

    # ── ROS thread ────────────────────────────────────────────────────────────

    def _ros_thread(self) -> None:
        try:
            if not rclpy.ok():
                rclpy.init()
            self._ros_node = _SurveyNode(
                lambda x, y, frame: self._q.put(('pose', x, y, frame))
            )
            rclpy.spin(self._ros_node)
        except Exception as exc:
            self._q.put(('ros_err', f'ROS init failed: {exc}'))
            import traceback
            traceback.print_exc()


if __name__ == '__main__':
    app = BLESurveyApp()
    app.mainloop()
