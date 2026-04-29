"""LoRaWAN RF Survey — CSV Result Viewer.

Load a survey CSV saved by gateway_ui.py and overlay RSSI-colored markers
on a Nav2 .pgm map.  Click a table row to highlight the corresponding marker.

Usage::

    python survey_viewer.py
    python survey_viewer.py survey_gw_20260423_220627.csv
"""

from __future__ import annotations

import csv
import sys
import tkinter as tk
from pathlib import Path
from tkinter import filedialog, messagebox, ttk
from typing import Any

try:
    from PIL import Image, ImageTk
    _PIL = True
except ImportError:
    _PIL = False


# ── helpers (mirrored from gateway_ui.py) ────────────────────────────────────

def _rssi_color(rssi: int | None) -> str:
    if rssi is None:
        return '#888888'
    if rssi >= -70:
        return '#3ddc84'
    if rssi >= -90:
        return '#ffb454'
    return '#ff6b6b'


def _parse_yaml(path: str) -> dict:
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


# ── map canvas ────────────────────────────────────────────────────────────────

class MapCanvas(tk.Canvas):
    """Zoomable/scrollable map canvas.

    - Mouse wheel: zoom in/out around cursor
    - Window resize: auto-fit when zoom == 1.0
    - Stores plotted points internally and replots after every render
    """

    ZOOM_STEP = 1.25
    ZOOM_MIN  = 0.05
    ZOOM_MAX  = 20.0

    def __init__(self, parent: tk.Widget, **kw) -> None:
        super().__init__(parent, bg='#1a1d24', **kw)
        self._orig_img: Any = None      # original PIL Image
        self._photo:    Any = None      # current ImageTk.PhotoImage
        self._origin  = (0.0, 0.0)
        self._res     = 0.05
        self._img_w   = self._img_h = 0

        # _base_scale = fit-to-window; _zoom = user multiplier
        self._base_scale = 1.0
        self._zoom       = 1.0

        self._points: list[tuple] = []  # (x, y, rssi, tag)
        self._resize_job: str | None = None

        self.bind('<MouseWheel>', self._on_wheel)   # Windows / macOS
        self.bind('<Button-4>',   self._on_wheel)   # Linux up
        self.bind('<Button-5>',   self._on_wheel)   # Linux down
        self.bind('<Configure>',  self._on_resize)
        self.bind('<ButtonPress-2>',  self._on_pan_start)
        self.bind('<B2-Motion>',      self._on_pan_move)
        self._pan_x = self._pan_y = 0

    # ── public API ────────────────────────────────────────────────────────────

    def load_map(self, pgm: str, yaml_path: str) -> None:
        if not _PIL:
            messagebox.showwarning('Pillow missing', 'pip install pillow')
            return
        meta = _parse_yaml(yaml_path)
        self._res    = float(meta.get('resolution', 0.05))
        origin       = meta.get('origin', [0, 0, 0])
        self._origin = (float(origin[0]), float(origin[1]))
        self._orig_img = Image.open(pgm).convert('RGB')
        self._img_w, self._img_h = self._orig_img.size
        self._zoom = 1.0        # reset zoom on new map
        self._points.clear()
        self._render()

    def has_map(self) -> bool:
        return self._orig_img is not None

    def clear_points(self) -> None:
        self._points.clear()
        self.delete('point', 'label')

    def plot_point(self, x: float, y: float, rssi: int | None, tag: str) -> None:
        self._points.append((x, y, rssi, tag))
        self._draw_point(x, y, rssi, tag)

    def zoom_in(self)  -> None: self._zoom_by(self.ZOOM_STEP)
    def zoom_out(self) -> None: self._zoom_by(1 / self.ZOOM_STEP)
    def zoom_fit(self) -> None:
        self._zoom = 1.0
        self._render()

    def zoom_label(self) -> str:
        return f'{self._base_scale * self._zoom * 100:.0f}%'

    def highlight(self, tag: str) -> None:
        for item in self.find_withtag('point'):
            self.itemconfig(item, width=1, outline='white')
        for item in self.find_withtag(tag):
            if 'point' in self.gettags(item):
                self.itemconfig(item, width=3, outline='#ffff00')
                x1, y1, x2, y2 = self.bbox(item)
                cx, cy = (x1 + x2) / 2, (y1 + y2) / 2
                sw = self._img_w * self._scale
                sh = self._img_h * self._scale
                W  = max(self.winfo_width(),  1)
                H  = max(self.winfo_height(), 1)
                self.xview_moveto(max(0.0, min(1.0, (cx - W/2) / sw)))
                self.yview_moveto(max(0.0, min(1.0, (cy - H/2) / sh)))

    # ── internal ──────────────────────────────────────────────────────────────

    @property
    def _scale(self) -> float:
        return self._base_scale * self._zoom

    def _render(self) -> None:
        if self._orig_img is None:
            return
        cw = max(self.winfo_width(),  100)
        ch = max(self.winfo_height(), 100)
        self._base_scale = min(cw / self._img_w, ch / self._img_h)
        s  = self._scale
        disp_w = max(1, int(self._img_w * s))
        disp_h = max(1, int(self._img_h * s))
        disp = self._orig_img.resize((disp_w, disp_h), Image.LANCZOS)
        self._photo = ImageTk.PhotoImage(disp)
        self.delete('all')
        self.configure(scrollregion=(0, 0, disp_w, disp_h))
        self.create_image(0, 0, anchor='nw', image=self._photo, tags='map')
        for x, y, rssi, tag in self._points:
            self._draw_point(x, y, rssi, tag)
        self.event_generate('<<ZoomChanged>>')

    def _draw_point(self, x: float, y: float, rssi: int | None, tag: str) -> None:
        if self._orig_img is None:
            return
        cx, cy = self._world_to_canvas(x, y)
        r = max(5, int(9 * min(self._scale, 1.5)))
        color = _rssi_color(rssi)
        self.create_oval(cx-r, cy-r, cx+r, cy+r,
                         fill=color, outline='white', width=1,
                         tags=('point', tag))
        if rssi is not None and self._scale > 0.4:
            self.create_text(cx, cy, text=str(rssi), fill='black',
                             font=('Consolas', max(6, int(7 * self._scale)), 'bold'),
                             tags=('label', tag))

    def _world_to_canvas(self, x: float, y: float) -> tuple[float, float]:
        s  = self._scale
        cx = (x - self._origin[0]) / self._res * s
        cy = (self._img_h - (y - self._origin[1]) / self._res) * s
        return cx, cy

    def _world_to_image(self, x: float, y: float) -> tuple[float, float]:
        ix = (x - self._origin[0]) / self._res
        iy = self._img_h - (y - self._origin[1]) / self._res
        return ix, iy

    def export_image(self, path: str) -> None:
        """Save the original-resolution map with current markers burned in."""
        if self._orig_img is None:
            raise RuntimeError('No map loaded.')
        from PIL import ImageDraw, ImageFont
        img  = self._orig_img.copy()
        draw = ImageDraw.Draw(img)
        try:
            font = ImageFont.truetype('arial.ttf', 11)
        except Exception:
            font = ImageFont.load_default()
        r = max(6, min(14, self._img_w // 150))
        for x, y, rssi, _tag in self._points:
            ix, iy = self._world_to_image(x, y)
            color = _rssi_color(rssi)
            draw.ellipse([ix - r, iy - r, ix + r, iy + r],
                         fill=color, outline='white', width=1)
            if rssi is not None:
                text = str(rssi)
                try:
                    bbox = draw.textbbox((0, 0), text, font=font)
                    tw, th = bbox[2] - bbox[0], bbox[3] - bbox[1]
                except AttributeError:
                    tw, th = draw.textsize(text, font=font)
                draw.text((ix - tw / 2, iy - th / 2), text,
                          fill='black', font=font)
        img.save(path)

    def _zoom_by(self, factor: float, cx: float | None = None,
                 cy: float | None = None) -> None:
        new_zoom = max(self.ZOOM_MIN,
                       min(self.ZOOM_MAX, self._zoom * factor))
        if new_zoom == self._zoom:
            return
        # Keep the canvas point under the cursor stationary
        if cx is not None and cy is not None:
            old_s = self._scale
            self._zoom = new_zoom
            new_s = self._scale
            ratio = new_s / old_s
            # Adjust scroll so the point under cursor stays fixed
            self._render()
            # After render scroll region changed; re-centre on cursor
            sr = self.cget('scrollregion').split() if self.cget('scrollregion') else []
            if len(sr) == 4:
                W, H = self.winfo_width(), self.winfo_height()
                new_cx = cx * ratio
                new_cy = cy * ratio
                sw, sh = float(sr[2]), float(sr[3])
                self.xview_moveto(max(0, (new_cx - W/2)) / sw)
                self.yview_moveto(max(0, (new_cy - H/2)) / sh)
        else:
            self._zoom = new_zoom
            self._render()

    def _on_wheel(self, event: tk.Event) -> None:
        if self._orig_img is None:
            return
        # Canvas coordinates of cursor
        cx = self.canvasx(event.x)
        cy = self.canvasy(event.y)
        if event.num == 4 or (hasattr(event, 'delta') and event.delta > 0):
            self._zoom_by(self.ZOOM_STEP, cx, cy)
        else:
            self._zoom_by(1 / self.ZOOM_STEP, cx, cy)

    def _on_pan_start(self, event: tk.Event) -> None:
        self._pan_x = event.x
        self._pan_y = event.y
        self.configure(cursor='fleur')

    def _on_pan_move(self, event: tk.Event) -> None:
        dx = self._pan_x - event.x
        dy = self._pan_y - event.y
        self._pan_x = event.x
        self._pan_y = event.y
        sr = self.cget('scrollregion').split()
        if len(sr) == 4:
            sw, sh = float(sr[2]), float(sr[3])
            if sw > 0:
                self.xview_moveto(max(0.0, min(1.0, self.xview()[0] + dx / sw)))
            if sh > 0:
                self.yview_moveto(max(0.0, min(1.0, self.yview()[0] + dy / sh)))

    def _on_resize(self, _event: tk.Event) -> None:
        if self._orig_img is None:
            return
        if self._resize_job:
            self.after_cancel(self._resize_job)
        self._resize_job = self.after(120, self._render)


# ── main app ──────────────────────────────────────────────────────────────────

class ViewerApp(tk.Tk):
    def __init__(self, csv_path: str | None = None) -> None:
        super().__init__()
        self.title('LoRaWAN RF Survey Viewer')
        self.configure(bg='#0f1115')
        self.resizable(True, True)

        self._rows:    list[dict] = []
        self._visible: list[int] = []   # row indices currently shown
        self._id_col:  str = 'dev_eui'  # 'dev_eui' for LoRa / 'mac' for BLE

        self._build()
        if csv_path:
            self._load_csv(csv_path)

    # ── layout ───────────────────────────────────────────────────────────────

    def _build(self) -> None:
        DARK = '#0f1115'; CARD = '#1a1d24'; MUT = '#8a92a3'
        style = ttk.Style(self)
        style.theme_use('clam')
        style.configure('TFrame',   background=DARK)
        style.configure('TLabel',   background=DARK, foreground='#e6e8ed')
        style.configure('TButton',  background='#2a2e38', foreground='#e6e8ed')
        style.configure('TCombobox', fieldbackground='#0c0e13',
                        foreground='#e6e8ed', background='#2a2e38')
        style.configure('Treeview', background=CARD, foreground='#e6e8ed',
                        fieldbackground=CARD, rowheight=20)
        style.configure('Treeview.Heading', background='#2a2e38',
                        foreground=MUT, font=('system', 9))
        style.map('Treeview', background=[('selected', '#2a4a6e')])

        # ── top bar ──
        top = ttk.Frame(self, padding=8)
        top.pack(fill='x')

        ttk.Button(top, text='Load CSV', command=self._open_csv).pack(side='left', padx=4)
        self._csv_lbl = ttk.Label(top, text='no file', foreground=MUT)
        self._csv_lbl.pack(side='left', padx=(2, 16))

        ttk.Button(top, text='Load Map (.pgm)', command=self._open_map).pack(side='left', padx=4)
        self._map_lbl = ttk.Label(top, text='no map', foreground=MUT)
        self._map_lbl.pack(side='left', padx=(2, 8))

        ttk.Button(top, text='＋', width=2,
                   command=lambda: self._map_canvas.zoom_in()).pack(side='left', padx=2)
        ttk.Button(top, text='－', width=2,
                   command=lambda: self._map_canvas.zoom_out()).pack(side='left', padx=2)
        ttk.Button(top, text='Fit', width=4,
                   command=lambda: self._map_canvas.zoom_fit()).pack(side='left', padx=2)
        self._zoom_lbl = ttk.Label(top, text='', foreground=MUT, width=6)
        self._zoom_lbl.pack(side='left', padx=(2, 8))

        ttk.Button(top, text='💾 Save Image',
                   command=self._save_image).pack(side='left', padx=(0, 12))

        ttk.Label(top, text='DevEUI:').pack(side='left', padx=(8, 2))
        self._filter_var = tk.StringVar(value='all')
        self._filter_cb  = ttk.Combobox(top, textvariable=self._filter_var,
                                        width=20, state='readonly')
        self._filter_cb['values'] = ['all']
        self._filter_cb.pack(side='left')
        self._filter_var.trace_add('write', lambda *_: self._apply_filter())

        # ── middle: map + stats ──
        mid = ttk.PanedWindow(self, orient='horizontal')
        mid.pack(fill='both', expand=True, padx=6, pady=4)

        # map frame (scrollable)
        map_outer = ttk.LabelFrame(mid, text='Map', padding=2)
        mid.add(map_outer, weight=3)

        map_scroll_frame = ttk.Frame(map_outer)
        map_scroll_frame.pack(fill='both', expand=True)
        self._map_canvas = MapCanvas(map_scroll_frame, width=700, height=480)
        hbar = ttk.Scrollbar(map_scroll_frame, orient='horizontal',
                             command=self._map_canvas.xview)
        vbar = ttk.Scrollbar(map_scroll_frame, orient='vertical',
                             command=self._map_canvas.yview)
        self._map_canvas.configure(xscrollcommand=hbar.set,
                                   yscrollcommand=vbar.set)
        self._map_canvas.grid(row=0, column=0, sticky='nsew')
        vbar.grid(row=0, column=1, sticky='ns')
        hbar.grid(row=1, column=0, sticky='ew')
        map_scroll_frame.rowconfigure(0, weight=1)
        map_scroll_frame.columnconfigure(0, weight=1)
        self._map_canvas.bind('<<ZoomChanged>>',
                              lambda _: self._zoom_lbl.configure(
                                  text=self._map_canvas.zoom_label()))

        # legend
        leg = ttk.Frame(map_outer)
        leg.pack(fill='x', pady=(4, 0))
        for color, label in [('#3ddc84', '> -70 dBm'),
                              ('#ffb454', '-70 ~ -90 dBm'),
                              ('#ff6b6b', '< -90 dBm'),
                              ('#888888', 'no position')]:
            tk.Label(leg, bg=color, width=2).pack(side='left', padx=(8, 2))
            ttk.Label(leg, text=label, foreground=MUT).pack(side='left', padx=(0, 12))

        # stats panel
        stat_outer = ttk.LabelFrame(mid, text='Statistics', padding=10)
        mid.add(stat_outer, weight=1)

        self._stat_vars: dict[str, tk.StringVar] = {}
        for label in ('Packets', 'RSSI min', 'RSSI avg', 'RSSI max',
                      'SNR min', 'SNR avg', 'SNR max'):
            ttk.Label(stat_outer, text=label, foreground=MUT,
                      font=('system', 9)).pack(anchor='w')
            v = tk.StringVar(value='—')
            ttk.Label(stat_outer, textvariable=v,
                      font=('Consolas', 11, 'bold')).pack(anchor='w', pady=(0, 6))
            self._stat_vars[label] = v

        # ── table ──
        tbl_frame = ttk.LabelFrame(self, text='Records', padding=4)
        tbl_frame.pack(fill='both', expand=True, padx=6, pady=(0, 6))

        cols = ('index', 'robot_time', 'lat', 'lon', 'rssi', 'snr', 'sf', 'dev_eui')
        self._tree = ttk.Treeview(tbl_frame, columns=cols,
                                  show='headings', height=8, selectmode='browse')
        widths = (50, 80, 110, 110, 60, 60, 40, 170)
        for col, w in zip(cols, widths):
            self._tree.heading(col, text=col,
                               command=lambda c=col: self._sort(c))
            self._tree.column(col, width=w, anchor='center')

        vsb = ttk.Scrollbar(tbl_frame, orient='vertical', command=self._tree.yview)
        hsb = ttk.Scrollbar(tbl_frame, orient='horizontal', command=self._tree.xview)
        self._tree.configure(yscrollcommand=vsb.set, xscrollcommand=hsb.set)
        self._tree.grid(row=0, column=0, sticky='nsew')
        vsb.grid(row=0, column=1, sticky='ns')
        hsb.grid(row=1, column=0, sticky='ew')
        tbl_frame.rowconfigure(0, weight=1)
        tbl_frame.columnconfigure(0, weight=1)

        self._tree.bind('<<TreeviewSelect>>', self._on_row_select)

        # colour odd/even rows
        self._tree.tag_configure('good',  foreground='#3ddc84')
        self._tree.tag_configure('warn',  foreground='#ffb454')
        self._tree.tag_configure('bad',   foreground='#ff6b6b')
        self._tree.tag_configure('nopos', foreground='#888888')

        # status bar
        self._status = tk.StringVar(value='Load a CSV file to begin.')
        ttk.Label(self, textvariable=self._status,
                  foreground=MUT).pack(anchor='w', padx=8, pady=(0, 4))

    # ── file loading ──────────────────────────────────────────────────────────

    def _open_csv(self) -> None:
        path = filedialog.askopenfilename(
            title='Select survey CSV',
            filetypes=[('CSV', '*.csv'), ('All', '*.*')])
        if path:
            self._load_csv(path)

    def _load_csv(self, path: str) -> None:
        try:
            with open(path, newline='', encoding='utf-8') as f:
                self._rows = list(csv.DictReader(f))
        except Exception as exc:
            messagebox.showerror('CSV error', str(exc))
            return

        self._csv_lbl.configure(text=Path(path).name)

        # Auto-detect ID column: LoRa CSV has 'dev_eui', BLE has 'mac'
        if self._rows and 'mac' in self._rows[0]:
            self._id_col = 'mac'
        else:
            self._id_col = 'dev_eui'

        ids = sorted({r.get(self._id_col, '') for r in self._rows if r.get(self._id_col)})
        self._filter_cb['values'] = ['all'] + ids
        self._filter_var.set('all')

        # Update table heading for the last column to reflect the actual ID
        self._tree.heading('dev_eui', text=self._id_col)

        self._apply_filter()
        self._status.set(f'Loaded {len(self._rows)} records from {Path(path).name}')

    def _open_map(self) -> None:
        pgm = filedialog.askopenfilename(
            title='Select .pgm map file',
            filetypes=[('PGM', '*.pgm'), ('All', '*.*')])
        if not pgm:
            return
        yaml_path = str(Path(pgm).with_suffix('.yaml'))
        if not Path(yaml_path).exists():
            yaml_path = filedialog.askopenfilename(
                title='Select map .yaml',
                filetypes=[('YAML', '*.yaml *.yml'), ('All', '*.*')])
            if not yaml_path:
                return
        try:
            self.update_idletasks()   # ensure canvas has real size
            self._map_canvas.load_map(pgm, yaml_path)
            self._map_lbl.configure(text=Path(pgm).name)
            self._replot()
        except Exception as exc:
            messagebox.showerror('Map error', str(exc))

    def _save_image(self) -> None:
        if not self._map_canvas.has_map():
            messagebox.showinfo('No map', 'Load a map first.')
            return
        csv_stem = Path(self._csv_lbl.cget('text')).stem
        default  = f'{csv_stem or "survey"}_markers.png'
        path = filedialog.asksaveasfilename(
            title='Save map with markers',
            defaultextension='.png',
            filetypes=[('PNG', '*.png'), ('JPEG', '*.jpg *.jpeg'),
                       ('All', '*.*')],
            initialfile=default,
        )
        if not path:
            return
        try:
            self._map_canvas.export_image(path)
            self._status.set(f'Saved image → {Path(path).name}')
        except Exception as exc:
            messagebox.showerror('Save error', str(exc))

    # ── filter / plot ─────────────────────────────────────────────────────────

    def _apply_filter(self) -> None:
        sel = self._filter_var.get()
        if sel == 'all':
            self._visible = list(range(len(self._rows)))
        else:
            self._visible = [i for i, r in enumerate(self._rows)
                             if r.get(self._id_col, '') == sel]
        self._rebuild_table()
        self._replot()
        self._update_stats()

    def _rebuild_table(self) -> None:
        self._tree.delete(*self._tree.get_children())
        for i in self._visible:
            r = self._rows[i]
            try:
                rssi = int(r.get('rssi', 0) or 0)
            except ValueError:
                rssi = 0
            try:
                lat = float(r.get('lat', 0) or 0)
                lon = float(r.get('lon', 0) or 0)
            except ValueError:
                lat = lon = 0.0

            no_pos = (lat == 0.0 and lon == 0.0)
            if no_pos:
                tag = 'nopos'
            elif rssi >= -70:
                tag = 'good'
            elif rssi >= -90:
                tag = 'warn'
            else:
                tag = 'bad'

            self._tree.insert('', 'end', iid=str(i), tags=(tag,),
                              values=(
                                  r.get('index', ''),
                                  r.get('robot_time', ''),
                                  f'{lat:.6f}',
                                  f'{lon:.6f}',
                                  r.get('rssi', ''),
                                  r.get('snr', ''),
                                  r.get('sf', ''),
                                  r.get(self._id_col, ''),
                              ))

    def _replot(self) -> None:
        self._map_canvas.clear_points()
        if not self._map_canvas.has_map():
            return
        for i in self._visible:
            r = self._rows[i]
            try:
                lat  = float(r.get('lat',  0) or 0)
                lon  = float(r.get('lon',  0) or 0)
                rssi = int(r.get('rssi', 0) or 0) if r.get('rssi') else None
            except ValueError:
                continue
            self._map_canvas.plot_point(lat, lon, rssi, tag=f'pt_{i}')

    def _update_stats(self) -> None:
        rssi_vals, snr_vals = [], []
        for i in self._visible:
            r = self._rows[i]
            try:
                rssi_vals.append(int(r['rssi']))
            except (KeyError, ValueError, TypeError):
                pass
            try:
                snr_vals.append(float(r['snr']))
            except (KeyError, ValueError, TypeError):
                pass

        self._stat_vars['Packets'].set(str(len(self._visible)))

        def _fmt(vals, unit='', decimals=1):
            if not vals:
                return '—'
            return (f'{min(vals):.{decimals}f}{unit}  '
                    f'{sum(vals)/len(vals):.{decimals}f}{unit}  '
                    f'{max(vals):.{decimals}f}{unit}')

        self._stat_vars['RSSI min'].set(f'{min(rssi_vals)} dBm' if rssi_vals else '—')
        self._stat_vars['RSSI avg'].set(f'{sum(rssi_vals)/len(rssi_vals):.1f} dBm' if rssi_vals else '—')
        self._stat_vars['RSSI max'].set(f'{max(rssi_vals)} dBm' if rssi_vals else '—')
        self._stat_vars['SNR min'].set(f'{min(snr_vals):.1f} dB' if snr_vals else '—')
        self._stat_vars['SNR avg'].set(f'{sum(snr_vals)/len(snr_vals):.1f} dB' if snr_vals else '—')
        self._stat_vars['SNR max'].set(f'{max(snr_vals):.1f} dB' if snr_vals else '—')

    # ── interaction ───────────────────────────────────────────────────────────

    def _on_row_select(self, _event: tk.Event) -> None:
        sel = self._tree.selection()
        if not sel:
            return
        row_idx = int(sel[0])
        self._map_canvas.highlight(f'pt_{row_idx}')

    def _sort(self, col: str) -> None:
        """Sort table by column (toggle asc/desc)."""
        data = [(self._tree.set(iid, col), iid)
                for iid in self._tree.get_children('')]
        try:
            data.sort(key=lambda x: float(x[0]) if x[0] else 0,
                      reverse=getattr(self, f'_sort_rev_{col}', False))
        except ValueError:
            data.sort(key=lambda x: x[0],
                      reverse=getattr(self, f'_sort_rev_{col}', False))
        for pos, (_, iid) in enumerate(data):
            self._tree.move(iid, '', pos)
        setattr(self, f'_sort_rev_{col}',
                not getattr(self, f'_sort_rev_{col}', False))


if __name__ == '__main__':
    csv_arg = sys.argv[1] if len(sys.argv) > 1 else None
    app = ViewerApp(csv_arg)
    app.mainloop()
