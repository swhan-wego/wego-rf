"""RAK3172 Dongle Configurator — tkinter GUI.

Persistent serial connection — one port open for monitoring and all
AT commands (read / write / join).  Terminal log on the right shows
every line from the dongle in real time.

Usage::

    python dongle_gui.py
"""

from __future__ import annotations

import queue
import threading
import time
import tkinter as tk
from tkinter import filedialog, messagebox, scrolledtext, ttk
from datetime import datetime
from pathlib import Path

import dongle as _dongle
import serial

# ── option maps ──────────────────────────────────────────────────────────────

BAND_OPTS: dict[str, int] = {
    'EU433 (0)': 0, 'CN470 (1)': 1, 'RU864 (2)': 2, 'IN865 (3)': 3,
    'EU868 (4)': 4, 'US915 (5)': 5, 'AU915 (6)': 6, 'KR920 (7)': 7,
    'AS923 (8)': 8, 'AS923-2 (9)': 9, 'AS923-3 (10)': 10, 'AS923-4 (11)': 11,
}
BAND_BY_INT  = {v: k for k, v in BAND_OPTS.items()}
NWM_OPTS     = {'LoRaWAN (1)': 1, 'P2P (0)': 0}
NWM_BY_INT   = {v: k for k, v in NWM_OPTS.items()}
NJM_OPTS     = {'OTAA (1)': 1, 'ABP (0)': 0}
NJM_BY_INT   = {v: k for k, v in NJM_OPTS.items()}
CLASS_OPTS   = ['A', 'B', 'C']
DR_OPTS      = [str(i) for i in range(16)]   # default; narrowed per band
TXP_OPTS     = [str(i) for i in range(16)]

# Maximum DR index per band (uplink)
BAND_DR_MAX: dict[int, int] = {
    0: 7,   # EU433
    1: 7,   # CN470
    2: 7,   # RU864
    3: 7,   # IN865
    4: 7,   # EU868
    5: 4,   # US915
    6: 13,  # AU915
    7: 5,   # KR920
    8: 7,   # AS923
    9: 7,   # AS923-2
    10: 7,  # AS923-3
    11: 7,  # AS923-4
}


# ── main window ──────────────────────────────────────────────────────────────

class App(tk.Tk):
    def __init__(self) -> None:
        super().__init__()
        self.title('RAK3172 Dongle Configurator')
        self.resizable(True, True)

        self._info: _dongle.DongleInfo | None = None
        self._orig: dict = {}
        self._busy = False

        # persistent serial
        self._ser: serial.Serial | None = None
        self._ser_lock = threading.Lock()
        self._q: queue.Queue = queue.Queue()
        self._join_abort = threading.Event()

        self._build()
        self._refresh_ports()
        self.after(100, self._drain_queue)

    # ── layout ───────────────────────────────────────────────────────────────

    def _build(self) -> None:
        PAD = dict(padx=8, pady=3)

        # ── top bar ──
        top = ttk.Frame(self, padding=6)
        top.pack(fill='x')

        ttk.Label(top, text='Port:').pack(side='left')
        self._port_var = tk.StringVar()
        self._port_cb = ttk.Combobox(top, textvariable=self._port_var,
                                     width=26, state='readonly')
        self._port_cb.pack(side='left', padx=(4, 6))
        ttk.Button(top, text='Refresh', command=self._refresh_ports).pack(side='left', padx=2)

        self._conn_btn = ttk.Button(top, text='Connect', command=self._toggle_connect)
        self._conn_btn.pack(side='left', padx=(6, 2))
        self._conn_lbl = ttk.Label(top, text='disconnected', foreground='#cc4444')
        self._conn_lbl.pack(side='left', padx=4)

        ttk.Separator(top, orient='vertical').pack(side='left', fill='y', padx=8)

        self._read_btn = ttk.Button(top, text='Read dongle',
                                    command=self._read, state='disabled')
        self._read_btn.pack(side='left', padx=2)

        self._join_btn = ttk.Button(top, text='Join',
                                    command=self._join, state='disabled')
        self._join_btn.pack(side='left', padx=(8, 2))
        self._join_lbl = ttk.Label(top, text='—', foreground='gray')
        self._join_lbl.pack(side='left', padx=4)

        # ── main area: form (left) + terminal (right) ──
        main = ttk.PanedWindow(self, orient='horizontal')
        main.pack(fill='both', expand=True, padx=6, pady=4)

        # ── parameter form ──
        form_outer = ttk.LabelFrame(main, text='Parameters', padding=8)
        main.add(form_outer, weight=1)

        self._vars:    dict[str, tk.StringVar] = {}
        self._widgets: dict[str, tk.Widget]    = {}

        rows = [
            ('dev_eui',      'Device EUI',   'entry', None,                  None),
            ('join_eui',     'Join EUI',     'entry', None,                  'AT+APPEUI={}'),
            ('app_key',      'App Key',      'entry', None,                  'AT+APPKEY={}'),
            ('band',         'Band',         'combo', list(BAND_OPTS.keys()), 'AT+BAND={}'),
            ('datarate',     'Datarate',     'combo', DR_OPTS,               'AT+DR={}'),
            ('device_class', 'Class',        'combo', CLASS_OPTS,            'AT+CLASS={}'),
            ('network_mode', 'Network mode', 'combo', list(NWM_OPTS.keys()),  'AT+NWM={}'),
            ('join_mode',    'Join mode',    'combo', list(NJM_OPTS.keys()),  'AT+NJM={}'),
            ('tx_power',     'TX Power',     'combo', TXP_OPTS,              'AT+TXP={}'),
            ('firmware',     'Firmware',     'entry', None,                  None),
        ]
        self._write_fmt: dict[str, str] = {}

        for r, (key, label, wtype, opts, fmt) in enumerate(rows):
            ttk.Label(form_outer, text=label, anchor='e', width=13).grid(
                row=r, column=0, sticky='e', **PAD)
            var = tk.StringVar()
            self._vars[key] = var
            if wtype == 'combo':
                w = ttk.Combobox(form_outer, textvariable=var, values=opts,
                                 state='disabled', width=34)
            else:
                w = ttk.Entry(form_outer, textvariable=var, width=36,
                              state='disabled')
            w.grid(row=r, column=1, sticky='w', **PAD)
            self._widgets[key] = w
            if fmt:
                self._write_fmt[key] = fmt

        # Update DR range when band selection changes
        self._vars['band'].trace_add('write', self._on_band_change)

        # ── terminal log ──
        term_outer = ttk.LabelFrame(main, text='Terminal log', padding=4)
        main.add(term_outer, weight=1)

        self._term = scrolledtext.ScrolledText(
            term_outer,
            width=52, height=20,
            bg='#0c0e13', fg='#b0ffb0',
            font=('Consolas', 9),
            state='disabled',
            wrap='none',
        )
        self._term.pack(fill='both', expand=True)
        self._term.tag_configure('tx',  foreground='#4ea8ff')
        self._term.tag_configure('rx',  foreground='#b0ffb0')
        self._term.tag_configure('evt', foreground='#ffb454')
        self._term.tag_configure('err', foreground='#ff6b6b')
        self._term.tag_configure('ts',  foreground='#555566')

        ttk.Button(term_outer, text='Clear log',
                   command=self._clear_log).pack(anchor='e', pady=(4, 0))

        # ── bottom bar ──
        bot = ttk.Frame(self, padding=6)
        bot.pack(fill='x')

        self._write_btn = ttk.Button(bot, text='Write changes',
                                     command=self._write, state='disabled')
        self._write_btn.pack(side='left', padx=4)
        ttk.Button(bot, text='Export YAML…',
                   command=self._export_yaml).pack(side='left', padx=4)

        self._prog = ttk.Progressbar(bot, mode='indeterminate', length=80)
        self._prog.pack(side='left', padx=4)
        self._prog.pack_forget()

        self._status_var = tk.StringVar(value='Connect to begin.')
        ttk.Label(bot, textvariable=self._status_var,
                  foreground='gray').pack(side='right', padx=8)

    # ── port helpers ─────────────────────────────────────────────────────────

    def _on_band_change(self, *_) -> None:
        band_disp = self._vars['band'].get()
        band_int = BAND_OPTS.get(band_disp)
        if band_int is None:
            return
        max_dr = BAND_DR_MAX.get(band_int, 15)
        new_opts = [str(i) for i in range(max_dr + 1)]
        dr_cb = self._widgets['datarate']
        dr_cb['values'] = new_opts
        # Clamp current value if out of range
        cur = self._vars['datarate'].get()
        if cur.isdigit() and int(cur) > max_dr:
            self._vars['datarate'].set(str(max_dr))

    def _refresh_ports(self) -> None:
        ports = _dongle.list_ports()
        values = [f"{p['device']}  {p['description']}" for p in ports]
        self._port_cb['values'] = values
        if values:
            self._port_cb.current(0)

    def _selected_port(self) -> str:
        raw = self._port_var.get()
        return raw.split()[0] if raw else ''

    # ── connect / disconnect ──────────────────────────────────────────────────

    def _toggle_connect(self) -> None:
        if self._ser and self._ser.is_open:
            self._ser.close()
            self._ser = None
            self._conn_lbl.configure(text='disconnected', foreground='#cc4444')
            self._conn_btn.configure(text='Connect')
            self._read_btn['state'] = 'disabled'
            self._join_btn['state'] = 'disabled'
            self._join_lbl.configure(text='—', foreground='gray')
            self._set_status('Disconnected.')
            return

        port = self._selected_port()
        if not port:
            messagebox.showwarning('No port', 'Select a serial port first.')
            return
        try:
            self._ser = serial.Serial(port, 115200, timeout=0.1,
                                      dsrdtr=False, rtscts=False)
            time.sleep(0.5)
            self._ser.reset_input_buffer()
        except serial.SerialException as exc:
            messagebox.showerror('Serial error', str(exc))
            return

        self._conn_lbl.configure(text='connected', foreground='#44aa44')
        self._conn_btn.configure(text='Disconnect')
        self._read_btn['state'] = 'normal'
        self._join_btn['state'] = 'normal'
        self._set_status(f'Connected to {port}.')
        self._log(f'=== connected to {port} ===\n', 'evt')
        threading.Thread(target=self._reader_thread, daemon=True).start()

    # ── background serial reader ──────────────────────────────────────────────

    def _reader_thread(self) -> None:
        while self._ser and self._ser.is_open:
            try:
                with self._ser_lock:
                    raw = self._ser.readline()
            except Exception:
                break
            if not raw:
                continue
            line = raw.decode('ascii', errors='replace').strip()
            if not line:
                continue
            tag = 'evt' if line.startswith('+EVT') else 'rx'
            self._q.put(('log', line, tag))
            if '+EVT:JOINED' in line:
                self._q.put(('joined', True))
            elif '+EVT:JOIN_FAILED' in line:
                self._join_abort.set()
                self._q.put(('joined', False))

    # ── queue drain (main thread) ─────────────────────────────────────────────

    def _drain_queue(self) -> None:
        try:
            while True:
                item = self._q.get_nowait()
                if item[0] == 'log':
                    self._log(item[1] + '\n', item[2])
                elif item[0] == 'joined':
                    self._on_join_result(item[1])
                elif item[0] == 'read_done':
                    self._read_done(item[1])
                elif item[0] == 'write_done':
                    self._write_done(item[1])
                elif item[0] == 'status':
                    self._set_status(item[1], item[2] if len(item) > 2 else 'gray')
                elif item[0] == 'busy_stop':
                    self._busy_stop()
        except queue.Empty:
            pass
        self.after(100, self._drain_queue)

    # ── terminal log helpers ──────────────────────────────────────────────────

    def _log(self, text: str, tag: str = 'rx') -> None:
        ts = datetime.now().strftime('%H:%M:%S')
        self._term['state'] = 'normal'
        self._term.insert('end', f'[{ts}] ', 'ts')
        self._term.insert('end', text, tag)
        self._term.see('end')
        self._term['state'] = 'disabled'

    def _log_tx(self, cmd: str) -> None:
        self._log(f'> {cmd}\n', 'tx')

    def _clear_log(self) -> None:
        self._term['state'] = 'normal'
        self._term.delete('1.0', 'end')
        self._term['state'] = 'disabled'

    # ── status / busy helpers ─────────────────────────────────────────────────

    def _set_status(self, msg: str, color: str = 'gray') -> None:
        self._status_var.set(msg)

    def _busy_start(self, msg: str) -> None:
        self._busy = True
        self._set_status(msg)
        self._read_btn['state']  = 'disabled'
        self._write_btn['state'] = 'disabled'
        self._join_btn['state']  = 'disabled'
        self._prog.pack(side='left', padx=4)
        self._prog.start(10)

    def _busy_stop(self) -> None:
        self._busy = False
        self._prog.stop()
        self._prog.pack_forget()
        connected = bool(self._ser and self._ser.is_open)
        self._read_btn['state']  = 'normal' if connected else 'disabled'
        self._write_btn['state'] = 'normal' if self._info else 'disabled'
        self._join_btn['state']  = 'normal' if connected else 'disabled'

    # ── shared AT query (uses persistent _ser) ────────────────────────────────

    def _query(self, cmd: str, timeout: float = 3.0) -> list[str]:
        if not self._ser or not self._ser.is_open:
            return []
        self._q.put(('log', f'> {cmd}\n', 'tx'))
        with self._ser_lock:
            self._ser.reset_input_buffer()
            self._ser.write((cmd + '\r\n').encode('ascii'))
            self._ser.flush()
            deadline = time.monotonic() + timeout
            out: list[str] = []
            while time.monotonic() < deadline:
                raw = self._ser.readline()
                if not raw:
                    continue
                line = raw.decode('ascii', errors='replace').strip()
                if not line:
                    continue
                out.append(line)
                tag = 'evt' if line.startswith('+EVT') else 'rx'
                self._q.put(('log', line + '\n', tag))
                if line == 'OK' or line.startswith('ERROR') or line.startswith('+CME'):
                    break
        return out

    # ── read ─────────────────────────────────────────────────────────────────

    def _read(self) -> None:
        self._busy_start('Reading dongle…')
        threading.Thread(target=self._read_worker, daemon=True).start()

    def _read_worker(self) -> None:
        try:
            port = self._selected_port()
            info = _dongle.DongleInfo(port=port)
            time.sleep(0.5)

            # Probe
            for _ in range(3):
                resp = self._query('AT', timeout=2.0)
                if any('OK' in l for l in resp):
                    break
                time.sleep(0.3)

            for cmd, key, field_name in _dongle._AT_QUERIES:
                lines = self._query(cmd, timeout=3.0)
                val = _dongle.extract(lines, key)
                if val is None:
                    info.errors.append(f'{cmd}: no response')
                    continue
                if field_name in _dongle._INT_FIELDS:
                    try:
                        setattr(info, field_name, int(val))
                    except ValueError:
                        info.errors.append(f'{cmd}: bad value "{val}"')
                else:
                    setattr(info, field_name, val)

            if info.band is not None:
                info.band_name = _dongle.BAND_NAMES.get(info.band)
            if info.joined_raw is not None:
                info.joined = info.joined_raw.strip() == '1'
                info.joined_raw = None

        except Exception as exc:
            info = _dongle.DongleInfo(port=self._selected_port(),
                                      errors=[str(exc)])
        self._q.put(('read_done', info))
        self._q.put(('busy_stop',))

    def _read_done(self, info: _dongle.DongleInfo) -> None:
        self._info = info
        port = self._selected_port()

        if info.errors and info.dev_eui is None:
            self._set_status(f'Read failed: {info.errors[0]}', 'red')
            return

        self._vars['dev_eui'].set(info.dev_eui or '')
        self._vars['join_eui'].set(info.join_eui or '')
        self._vars['app_key'].set(info.app_key or '')
        self._vars['datarate'].set(str(info.datarate) if info.datarate is not None else '')
        self._vars['device_class'].set(info.device_class or '')
        self._vars['tx_power'].set(str(info.tx_power) if info.tx_power is not None else '')
        self._vars['firmware'].set(info.firmware or '')
        if info.band is not None:
            self._vars['band'].set(BAND_BY_INT.get(info.band, str(info.band)))
        if info.network_mode is not None:
            self._vars['network_mode'].set(NWM_BY_INT.get(info.network_mode, str(info.network_mode)))
        if info.join_mode is not None:
            self._vars['join_mode'].set(NJM_BY_INT.get(info.join_mode, str(info.join_mode)))

        readonly = {'dev_eui', 'firmware'}
        for key, w in self._widgets.items():
            state = 'disabled' if key in readonly else (
                'readonly' if isinstance(w, ttk.Combobox) else 'normal')
            w['state'] = state

        self._orig = {k: v.get() for k, v in self._vars.items()}

        # show join status
        if info.joined is True:
            self._join_lbl.configure(text='joined', foreground='#44aa44')
        elif info.joined is False:
            self._join_lbl.configure(text='not joined', foreground='#cc4444')

        errs = len(info.errors)
        self._set_status(f'Read OK — {port}' + (f'  ({errs} warnings)' if errs else ''))

    # ── write ─────────────────────────────────────────────────────────────────

    def _write(self) -> None:
        if self._info is None:
            return
        LABELS = {
            'join_eui': 'Join EUI', 'app_key': 'App Key', 'band': 'Band',
            'datarate': 'Datarate', 'device_class': 'Class',
            'network_mode': 'Network mode', 'join_mode': 'Join mode',
            'tx_power': 'TX Power',
        }
        changes: list[tuple[str, str]] = []
        for key, fmt in self._write_fmt.items():
            cur = self._vars[key].get().strip()
            if cur == self._orig.get(key, ''):
                continue
            val = self._resolve_write_val(key, cur)
            if val is None:
                messagebox.showerror('Invalid', f'{LABELS[key]}: "{cur}" is not valid.')
                return
            changes.append((fmt.format(val), LABELS[key]))

        if not changes:
            self._set_status('No changes to write.')
            return
        if not messagebox.askyesno('Confirm write',
                                   f'Write {len(changes)} change(s)?\n\n' +
                                   ', '.join(lbl for _, lbl in changes)):
            return
        self._busy_start(f'Writing {len(changes)} parameter(s)…')
        threading.Thread(target=self._write_worker, args=(changes,), daemon=True).start()

    def _resolve_write_val(self, key: str, display: str) -> str | None:
        if key == 'band':
            v = BAND_OPTS.get(display)
            return str(v) if v is not None else None
        if key == 'network_mode':
            v = NWM_OPTS.get(display)
            return str(v) if v is not None else None
        if key == 'join_mode':
            v = NJM_OPTS.get(display)
            return str(v) if v is not None else None
        return display or None

    def _write_worker(self, changes: list[tuple[str, str]]) -> None:
        results: list[tuple[str, bool]] = []
        for cmd, label in changes:
            resp = self._query(cmd)
            ok = any('OK' in l for l in resp)
            results.append((label, ok))
        self._q.put(('write_done', results))
        self._q.put(('busy_stop',))

    def _write_done(self, results: list[tuple[str, bool]]) -> None:
        failed = [lbl for lbl, ok in results if not ok]
        if failed:
            self._set_status(f'Write failed: {", ".join(failed)}', 'red')
        else:
            self._set_status(f'{len(results)} parameter(s) written OK.')
            self._orig = {k: v.get() for k, v in self._vars.items()}

    # ── join ──────────────────────────────────────────────────────────────────

    def _join(self) -> None:
        self._busy_start('Joining…')
        self._join_lbl.configure(text='joining…', foreground='#ffb454')
        threading.Thread(target=self._join_worker, daemon=True).start()

    def _join_worker(self) -> None:
        self._join_abort.clear()
        resp = self._query('AT+JOIN=1:0:8:0', timeout=3.0)
        if any('+EVT:JOINED' in l for l in resp):
            self._q.put(('joined', True))
            self._q.put(('busy_stop',))
            return
        # Poll NJS every 2 s; _join_abort is set immediately on JOIN_FAILED event
        for _ in range(30):
            if self._join_abort.wait(timeout=2.0):   # returns True → abort
                break
            if not self._ser or not self._ser.is_open:
                break
            njs = self._query('AT+NJS=?', timeout=3.0)
            if any('1' in l for l in njs if 'NJS' in l or l.strip() == '1'):
                self._q.put(('joined', True))
                self._q.put(('busy_stop',))
                return
        self._q.put(('joined', False))
        self._q.put(('busy_stop',))

    def _on_join_result(self, joined: bool) -> None:
        if joined:
            self._join_lbl.configure(text='joined', foreground='#44aa44')
            self._set_status('Joined successfully.')
        else:
            self._join_lbl.configure(text='not joined', foreground='#cc4444')
            self._set_status('Join failed or timed out.')

    # ── export YAML ──────────────────────────────────────────────────────────

    def _export_yaml(self) -> None:
        if self._info is None:
            messagebox.showinfo('No data', 'Read the dongle first.')
            return
        path = filedialog.asksaveasfilename(
            defaultextension='.yaml',
            filetypes=[('YAML', '*.yaml *.yml'), ('All', '*.*')],
            initialfile='transponder.yaml',
        )
        if not path:
            return
        self._sync_info_from_form()
        Path(path).write_text(_dongle.render_yaml(self._info), encoding='utf-8')
        self._set_status(f'Saved → {Path(path).name}')

    def _sync_info_from_form(self) -> None:
        if self._info is None:
            return
        self._info.join_eui = self._vars['join_eui'].get().strip() or None
        self._info.app_key  = self._vars['app_key'].get().strip() or None
        band_d = self._vars['band'].get()
        if band_d in BAND_OPTS:
            v = BAND_OPTS[band_d]
            self._info.band = v
            self._info.band_name = _dongle.BAND_NAMES.get(v)
        dr = self._vars['datarate'].get().strip()
        self._info.datarate = int(dr) if dr.isdigit() else self._info.datarate
        self._info.device_class = self._vars['device_class'].get().strip() or None
        txp = self._vars['tx_power'].get().strip()
        self._info.tx_power = int(txp) if txp.isdigit() else self._info.tx_power


if __name__ == '__main__':
    app = App()
    app.mainloop()
