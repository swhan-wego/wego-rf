"""LoRaWAN RF Survey — Gateway UI.

Connects to the RAK7268V2 built-in MQTT broker, receives uplinks from the
robot (fPort=3, 14-byte survey payload), sends periodic downlinks (2-byte
index), displays real-time stats, and optionally overlays robot positions
on a Nav2 .pgm map.

Usage::

    python gateway_ui.py
"""

from __future__ import annotations

import base64
import csv
import json
import math
import os
import queue
import threading
import time
import tkinter as tk
from datetime import datetime
from pathlib import Path
from tkinter import filedialog, messagebox, ttk
from typing import Any

import paho.mqtt.client as mqtt

import survey_codec as sc

try:
    from PIL import Image, ImageTk
    _PIL = True
except ImportError:
    _PIL = False

# DR index → SF (AU915 / KR920 approximation)
_DR_SF = {0: 12, 1: 11, 2: 10, 3: 9, 4: 8, 5: 7}


def _rssi_color(rssi: int | None) -> str:
    if rssi is None:
        return 'gray'
    if rssi >= -70:
        return '#3ddc84'   # green
    if rssi >= -90:
        return '#ffb454'   # yellow
    return '#ff6b6b'       # red


class Stats:
    def __init__(self) -> None:
        self.dl_sent = 0
        self.ul_recv = 0
        self.rssi: list[int] = []
        self.snr:  list[float] = []

    def add(self, rssi: int | None, snr: float | None) -> None:
        self.ul_recv += 1
        if rssi is not None:
            self.rssi.append(rssi)
        if snr is not None:
            self.snr.append(snr)

    def pdr(self) -> float:
        if self.dl_sent == 0:
            return 0.0
        return self.ul_recv / self.dl_sent * 100

    def _fmt(self, vals: list) -> str:
        if not vals:
            return '— / — / —'
        return f'{min(vals)} / {sum(vals)/len(vals):.1f} / {max(vals)}'

    def rssi_str(self) -> str: return self._fmt(self.rssi)
    def snr_str(self)  -> str: return self._fmt([round(v, 1) for v in self.snr])


class MapCanvas(tk.Canvas):
    """Canvas that shows a Nav2 .pgm map and overlays RSSI-colored circles."""

    def __init__(self, parent: tk.Widget, **kw) -> None:
        super().__init__(parent, bg='#1a1d24', **kw)
        self._photo: Any = None
        self._origin = (0.0, 0.0)   # map origin (m)
        self._res = 0.05             # m/pixel
        self._scale = 1.0            # canvas display scale
        self._img_w = self._img_h = 0

    def load_map(self, pgm: str, yaml_path: str) -> None:
        if not _PIL:
            messagebox.showwarning('Pillow missing',
                                   'pip install pillow  to enable map display.')
            return
        meta = _parse_yaml(yaml_path)
        self._res    = float(meta.get('resolution', 0.05))
        origin       = meta.get('origin', [0, 0, 0])
        self._origin = (float(origin[0]), float(origin[1]))

        img = Image.open(pgm).convert('RGB')
        # Scale to fit canvas
        cw, ch = self.winfo_width() or 600, self.winfo_height() or 400
        scale = min(cw / img.width, ch / img.height, 1.0)
        self._scale = scale
        self._img_w, self._img_h = img.width, img.height
        disp = img.resize((int(img.width * scale), int(img.height * scale)),
                          Image.LANCZOS)
        self._photo = ImageTk.PhotoImage(disp)
        self.delete('all')
        self.create_image(0, 0, anchor='nw', image=self._photo, tags='map')

    def world_to_canvas(self, lat: float, lon: float) -> tuple[float, float]:
        # Treat lat/lon as local metric (x,y) in m; origin is map origin
        mx = (lon - self._origin[0]) / self._res
        my = self._img_h - (lat - self._origin[1]) / self._res
        return mx * self._scale, my * self._scale

    def add_point(self, lat: float, lon: float, rssi: int | None) -> None:
        if not self._photo:
            return
        cx, cy = self.world_to_canvas(lat, lon)
        r = 8
        color = _rssi_color(rssi)
        self.create_oval(cx-r, cy-r, cx+r, cy+r, fill=color, outline='white',
                         width=1, tags='point')
        if rssi is not None:
            self.create_text(cx, cy, text=str(rssi), fill='white',
                             font=('system', 7), tags='point')


def _parse_yaml(path: str) -> dict:
    """Minimal YAML parser for Nav2 map metadata (no PyYAML dependency)."""
    result: dict = {}
    with open(path, encoding='utf-8') as f:
        for line in f:
            line = line.strip()
            if ':' not in line or line.startswith('#'):
                continue
            k, _, v = line.partition(':')
            v = v.strip()
            if v.startswith('['):
                items = v.strip('[]').split(',')
                try:
                    result[k.strip()] = [float(x.strip()) for x in items]
                except ValueError:
                    result[k.strip()] = [x.strip() for x in items]
            else:
                try:
                    result[k.strip()] = float(v) if '.' in v else int(v)
                except ValueError:
                    result[k.strip()] = v
    return result


_CFG_FILE = Path(__file__).parent / 'gateway_config.json'
_CFG_KEYS  = ('host', 'port', 'app', 'deveui')


class GatewayApp(tk.Tk):
    def __init__(self) -> None:
        super().__init__()
        self.title('LoRaWAN RF Survey — Gateway')
        self.configure(bg='#0f1115')
        self._mqtt: mqtt.Client | None = None
        self._stats = Stats()
        self._records: list[dict] = []
        self._dl_running = False
        self._dl_index = 0
        self._q: queue.Queue = queue.Queue()
        self._cfg = self._load_config()
        self._build()
        self.after(200, self._drain_queue)
        self.protocol('WM_DELETE_WINDOW', self._on_close)

    # ── config persistence ────────────────────────────────────────────────────

    def _load_config(self) -> dict:
        try:
            return json.loads(_CFG_FILE.read_text(encoding='utf-8'))
        except Exception:
            return {}

    def _save_config(self) -> None:
        try:
            cfg = {
                'host':   self._host.get().strip(),
                'port':   self._port.get().strip(),
                'app':    self._app.get().strip(),
                'deveui': self._deveui.get().strip(),
            }
            _CFG_FILE.write_text(json.dumps(cfg, indent=2), encoding='utf-8')
        except Exception:
            pass

    def _on_close(self) -> None:
        self._save_config()
        self.destroy()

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

    # ── layout ───────────────────────────────────────────────────────────────

    def _build(self) -> None:
        DARK  = '#0f1115'
        CARD  = '#1a1d24'
        ACC   = '#4ea8ff'
        MUT   = '#8a92a3'
        style = ttk.Style(self)
        style.theme_use('clam')
        style.configure('TFrame',   background=DARK)
        style.configure('TLabel',   background=DARK,   foreground='#e6e8ed')
        style.configure('TButton',  background='#2a2e38', foreground='#e6e8ed')
        style.configure('TEntry',   fieldbackground='#0c0e13', foreground='#e6e8ed',
                        insertcolor='#e6e8ed')
        style.configure('Treeview', background=CARD, foreground='#e6e8ed',
                        fieldbackground=CARD, rowheight=22)
        style.configure('Treeview.Heading', background='#2a2e38',
                        foreground=MUT, font=('system', 9))

        # ── connection bar ──
        top = ttk.Frame(self, padding=8)
        top.pack(fill='x')
        for lbl, var_name, cfg_key, default, w in [
            ('MQTT Host', '_host',   'host',   'localhost', 14),
            ('Port',      '_port',   'port',   '1883',      6),
            ('App',       '_app',    'app',    'RF_TEST',   10),
            ('DevEUI',    '_deveui', 'deveui', '',          18),
        ]:
            ttk.Label(top, text=lbl).pack(side='left', padx=(6,2))
            var = tk.StringVar(value=self._cfg.get(cfg_key, default))
            setattr(self, var_name, var)
            ttk.Entry(top, textvariable=var, width=w).pack(side='left', padx=(0,4))

        self._conn_btn = ttk.Button(top, text='Connect', command=self._toggle_mqtt)
        self._conn_btn.pack(side='left', padx=4)
        self._conn_lbl = ttk.Label(top, text='disconnected', foreground='#ff6b6b')
        self._conn_lbl.pack(side='left', padx=8)

        # ── main area ──
        mid = ttk.Frame(self)
        mid.pack(fill='both', expand=True, padx=8, pady=4)

        # map
        map_frame = ttk.LabelFrame(mid, text='Map', padding=4)
        map_frame.pack(side='left', fill='both', expand=True)
        self._map = MapCanvas(map_frame, width=560, height=380)
        self._map.pack(fill='both', expand=True)
        ttk.Button(map_frame, text='Load Map (.pgm)…',
                   command=self._load_map).pack(pady=4)

        # stats
        stat_frame = ttk.LabelFrame(mid, text='Statistics', padding=10)
        stat_frame.pack(side='right', fill='y', padx=(8,0))
        self._stat_vars: dict[str, tk.StringVar] = {}
        for label in ('DL sent', 'UL recv', 'PDR %',
                      'RSSI min/avg/max', 'SNR min/avg/max'):
            ttk.Label(stat_frame, text=label, foreground=MUT,
                      font=('system', 9)).pack(anchor='w')
            v = tk.StringVar(value='—')
            ttk.Label(stat_frame, textvariable=v,
                      font=('system', 11, 'bold')).pack(anchor='w', pady=(0,6))
            self._stat_vars[label] = v

        # ── log table ──
        log_frame = ttk.LabelFrame(self, text='Uplink log', padding=4)
        log_frame.pack(fill='both', expand=True, padx=8, pady=4)
        cols = ('server_time','robot_time','idx','lat','lon','rssi','snr','sf','dev_eui')
        self._tree = ttk.Treeview(log_frame, columns=cols, show='headings', height=8)
        widths = (80,80,50,100,100,60,60,40,160)
        for col, w in zip(cols, widths):
            self._tree.heading(col, text=col)
            self._tree.column(col, width=w, anchor='center')
        vsb = ttk.Scrollbar(log_frame, orient='vertical', command=self._tree.yview)
        self._tree.configure(yscrollcommand=vsb.set)
        self._tree.pack(side='left', fill='both', expand=True)
        vsb.pack(side='right', fill='y')

        # ── terminal log ──
        term_frame = ttk.LabelFrame(self, text='Terminal log', padding=4)
        term_frame.pack(fill='x', padx=8, pady=(0, 4))
        self._term = tk.Text(term_frame, height=8, bg='#0c0e13', fg='#c8ccd4',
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

        # ── bottom bar ──
        bot = ttk.Frame(self, padding=8)
        bot.pack(fill='x')
        self._start_btn = ttk.Button(bot, text='▶ Start DL',
                                     command=self._start_dl, state='disabled')
        self._start_btn.pack(side='left', padx=4)
        self._stop_btn = ttk.Button(bot, text='■ Stop',
                                    command=self._stop_dl, state='disabled')
        self._stop_btn.pack(side='left', padx=4)
        ttk.Button(bot, text='💾 Save CSV', command=self._save_csv).pack(side='left', padx=4)

        ttk.Label(bot, text='Interval (s):').pack(side='left', padx=(16,2))
        self._interval = tk.StringVar(value='5')
        ttk.Entry(bot, textvariable=self._interval, width=5).pack(side='left')

        self._status = tk.StringVar(value='Connect to MQTT broker first.')
        ttk.Label(bot, textvariable=self._status,
                  foreground=MUT).pack(side='right', padx=8)

    # ── MQTT ─────────────────────────────────────────────────────────────────

    def _toggle_mqtt(self) -> None:
        self._save_config()
        if self._mqtt and self._mqtt.is_connected():
            self._mqtt.disconnect()
            self._mqtt = None
            self._conn_lbl.configure(text='disconnected', foreground='#ff6b6b')
            self._conn_btn.configure(text='Connect')
            self._start_btn['state'] = 'disabled'
            self._log('MQTT disconnected', 'warn')
            return

        host   = self._host.get().strip()
        port   = int(self._port.get())
        client = mqtt.Client(client_id=f'survey-gw-{os.getpid()}',
                             protocol=mqtt.MQTTv311)
        client.on_connect = self._on_connect
        client.on_message = self._on_message
        try:
            client.connect_async(host, port, keepalive=30)
            client.loop_start()
            self._mqtt = client
            self._conn_btn.configure(text='Disconnect')
            self._status.set(f'Connecting to {host}:{port}…')
            self._log(f'MQTT connecting to {host}:{port}…')
        except Exception as exc:
            messagebox.showerror('MQTT error', str(exc))
            self._log(f'MQTT error: {exc}', 'err')

    def _on_connect(self, client: mqtt.Client, *_) -> None:
        client.subscribe('application/+/device/+/rx', qos=1)
        client.subscribe('loranet/application/+/device/+/rx', qos=1)
        self._q.put(('connected',))

    def _on_message(self, _client, _ud, msg: mqtt.MQTTMessage) -> None:
        parts = msg.topic.lstrip('/').split('/')
        if parts[0] == 'loranet':
            parts = parts[1:]
        if len(parts) != 5 or parts[4] != 'rx':
            return
        dev_eui = parts[3]
        try:
            env = json.loads(msg.payload.decode('utf-8'))
        except Exception:
            return
        self._q.put(('uplink', dev_eui, env))

    # ── queue drain (main thread) ─────────────────────────────────────────────

    def _drain_queue(self) -> None:
        try:
            while True:
                item = self._q.get_nowait()
                tag = item[0]
                if tag == 'connected':
                    self._conn_lbl.configure(text='connected', foreground='#3ddc84')
                    self._start_btn['state'] = 'normal'
                    self._status.set('Connected. Press ▶ Start DL to begin.')
                    self._log('MQTT connected, subscribed to rx topics', 'ok')
                elif tag == 'uplink':
                    _, dev_eui, env = item
                    self._handle_uplink(dev_eui, env)
        except queue.Empty:
            pass
        self.after(200, self._drain_queue)

    def _handle_uplink(self, dev_eui: str, env: dict) -> None:
        fport = env.get('fPort', 0)
        data_b64 = env.get('data', '')
        rx_list = env.get('rxInfo') or []
        rssi = max((r.get('rssi', -999) for r in rx_list), default=None)
        snr  = max((r.get('loRaSNR', r.get('snr', -99)) for r in rx_list), default=None)
        dr   = (env.get('txInfo') or {}).get('dr')
        sf   = _DR_SF.get(dr, '?') if dr is not None else '?'

        server_t = datetime.now().strftime('%H:%M:%S')
        robot_t, idx, lat, lon = '—', '—', None, None

        if fport == sc.FPORT and data_b64:
            try:
                raw = base64.b64decode(data_b64)
                d = sc.decode_uplink(raw)
                idx  = d['index']
                lat  = d['lat']
                lon  = d['lon']
                robot_t = datetime.fromtimestamp(d['timestamp']).strftime('%H:%M:%S')
            except Exception:
                pass

        # Dedup mirror
        fcnt = env.get('fCnt', -1)
        key = (dev_eui, fcnt)
        if hasattr(self, '_seen') and key in self._seen:
            return
        if not hasattr(self, '_seen'):
            self._seen: set = set()
        self._seen.add(key)

        self._stats.add(rssi, snr)

        record = dict(server_time=server_t, robot_time=robot_t,
                      index=idx, lat=lat, lon=lon,
                      rssi=rssi, snr=snr, sf=sf, dev_eui=dev_eui)
        self._records.append(record)

        self._tree.insert('', 0, values=(
            server_t, robot_t, idx,
            f'{lat:.6f}' if lat else '—',
            f'{lon:.6f}' if lon else '—',
            rssi, snr, sf, dev_eui,
        ))
        if len(self._tree.get_children()) > 200:
            self._tree.delete(self._tree.get_children()[-1])

        if lat is not None and lon is not None:
            self._map.add_point(lat, lon, rssi)

        pos = (f'({lat:.4f},{lon:.4f})' if lat is not None and lon is not None
               else '(—,—)')
        self._log(
            f'UL {dev_eui[-6:]} fCnt={fcnt} fPort={fport} idx={idx} '
            f'rssi={rssi} snr={snr} sf={sf} {pos}',
            'rx',
        )
        self._update_stats()

    def _update_stats(self) -> None:
        s = self._stats
        self._stat_vars['DL sent'].set(str(s.dl_sent))
        self._stat_vars['UL recv'].set(str(s.ul_recv))
        self._stat_vars['PDR %'].set(f'{s.pdr():.1f} %')
        self._stat_vars['RSSI min/avg/max'].set(s.rssi_str() + ' dBm')
        self._stat_vars['SNR min/avg/max'].set(s.snr_str() + ' dB')

    # ── downlink timer ────────────────────────────────────────────────────────

    def _start_dl(self) -> None:
        if not self._mqtt or not self._mqtt.is_connected():
            return
        self._dl_running = True
        self._start_btn['state'] = 'disabled'
        self._stop_btn['state']  = 'normal'
        self._log(f'DL loop started (interval={self._interval.get()}s)', 'ok')
        self._dl_loop()

    def _stop_dl(self) -> None:
        self._dl_running = False
        self._start_btn['state'] = 'normal'
        self._stop_btn['state']  = 'disabled'
        self._status.set('DL stopped.')
        self._log('DL loop stopped', 'warn')

    def _dl_loop(self) -> None:
        if not self._dl_running:
            return
        self._send_downlink()
        try:
            interval_ms = max(1, int(float(self._interval.get()) * 1000))
        except ValueError:
            interval_ms = 5000
        self.after(interval_ms, self._dl_loop)

    def _send_downlink(self) -> None:
        if not self._mqtt:
            return
        app     = self._app.get().strip()
        dev_eui = self._deveui.get().strip().lower()
        if not app or not dev_eui:
            self._status.set('Set App and DevEUI first.')
            self._log('DL skipped: App or DevEUI is empty', 'err')
            return
        payload = sc.encode_downlink(self._dl_index)
        body = {
            'confirmed': False,
            'fPort':     sc.FPORT,
            'data':      base64.b64encode(payload).decode('ascii'),
        }
        topic = f'application/{app}/device/{dev_eui}/tx'
        self._mqtt.publish(topic, json.dumps(body), qos=1)
        self._stats.dl_sent += 1
        self._dl_index = (self._dl_index + 1) & 0xFFFF
        self._update_stats()
        self._status.set(f'DL #{self._dl_index-1} sent  ({datetime.now().strftime("%H:%M:%S")})')
        self._log(f'DL #{self._dl_index-1} → {app}/{dev_eui}', 'tx')

    # ── map & CSV ─────────────────────────────────────────────────────────────

    def _load_map(self) -> None:
        pgm = filedialog.askopenfilename(
            title='Select .pgm map file',
            filetypes=[('PGM', '*.pgm'), ('All', '*.*')])
        if not pgm:
            return
        yaml = Path(pgm).with_suffix('.yaml')
        if not yaml.exists():
            yaml_path = filedialog.askopenfilename(
                title='Select map .yaml metadata',
                filetypes=[('YAML', '*.yaml *.yml'), ('All', '*.*')])
            if not yaml_path:
                return
        else:
            yaml_path = str(yaml)
        try:
            self._map.load_map(pgm, yaml_path)
            self._status.set(f'Map loaded: {Path(pgm).name}')
            self._log(f'Map loaded: {Path(pgm).name}', 'ok')
        except Exception as exc:
            messagebox.showerror('Map error', str(exc))
            self._log(f'Map error: {exc}', 'err')

    def _save_csv(self) -> None:
        if not self._records:
            messagebox.showinfo('No data', 'No records to save.')
            return
        path = filedialog.asksaveasfilename(
            defaultextension='.csv',
            filetypes=[('CSV', '*.csv'), ('All', '*.*')],
            initialfile=f'survey_gw_{datetime.now().strftime("%Y%m%d_%H%M%S")}.csv',
        )
        if not path:
            return
        fields = ['server_time','robot_time','index','lat','lon','rssi','snr','sf','dev_eui']
        with open(path, 'w', newline='', encoding='utf-8') as f:
            w = csv.DictWriter(f, fieldnames=fields)
            w.writeheader()
            w.writerows(self._records)
        self._status.set(f'Saved {len(self._records)} records → {Path(path).name}')
        self._log(f'Saved {len(self._records)} records → {Path(path).name}', 'ok')


if __name__ == '__main__':
    app = GatewayApp()
    app.mainloop()
