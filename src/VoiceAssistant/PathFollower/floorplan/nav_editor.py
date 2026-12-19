#!/usr/bin/env python3
"""
Navigation editor: set the robot's homebase, named locations (waypoints) and the paths between them
on the floor-plan map, pick the guide walls the robot corrects its position against, then export the
result for the robot.

    python3 nav_editor.py [project.json]

Needs Python 3 with Tkinter, numpy and Pillow. The map (map/) is made from floorplan.svg by
generate_map.py; the editor runs it by itself when floorplan.svg has changed.
Project files hold map coordinates (metres); the guide walls are kept in guides.json.
"Export for robot" writes nav/nav.txt and nav/grid.bin in the homebase frame (millimetres) - see
README.md, sections "Navigation editor" and "Guide walls".
"""
import glob, json, math, os, queue, subprocess, sys, threading
import tkinter as tk
from tkinter import ttk, messagebox, simpledialog, filedialog
from PIL import Image

import nav_model as nm
import guide_replay as gr
import scan_overlay as so

HERE = os.path.dirname(os.path.abspath(__file__))
DEFAULT_PROJECT = os.path.join(HERE, 'nav_project.json')
DEFAULT_EXPORT = os.path.join(HERE, 'nav')

TOOLS = [('select', 'Select / edit', 's'), ('home', 'Set homebase', 'h'), ('waypoint', 'Add location', 'w'),
         ('draw', 'Draw path', 'd'), ('auto', 'Auto path', 'a'), ('guide', 'Draw guide wall', 'g'),
         ('measure', 'Measure', 'm')]
HELP = {
    'select': 'Drag locations or path points. Double-click a path to add a point. Right-click for more. '
              'Click a guide wall, then drag its round end points to move them. Right-click a door for its settings. '
              'Drag empty space to pan, wheel to zoom.',
    'home': 'Press where the homebase is and drag in the direction the robot faces.',
    'waypoint': 'Press at the location, optionally drag to give a heading, then type a caption. '
                'Pressing an existing location switches to Select.',
    'draw': 'Click a start location, then points along the way, then the end location. '
            'Backspace = undo point, Esc = cancel. Dragging a location or clicking a path switches to Select.',
    'auto': 'Click a start location, then an end location: the path is planned on the drivable area. '
            'Dragging a location or clicking a path switches to Select.',
    'guide': 'Zoom in, press on one end of a straight, fixed face (wall, built-in cabinet) and drag along it to the '
             'other end. The arrow shows the room side; right-click the guide wall to flip it. Click a guide wall to select '
             'it and drag its round end points to move them (Shift: draw a new one from there).',
    'measure': 'Click, or press Space, to set the origin at the mouse pointer: the distance from there is shown while '
               'you move the mouse. Esc or a right-click ends measuring.',
}
SNAP_PX = 14
FIT_MARGIN_PX = 24           # room around the building, for the metre scale at the edges
COL = dict(path='#1565c0', path_sel='#ff6f00', bad='#e53935', node='#6a1b9a', home='#ef6c00',
           route='#00c853', text='#1a237e', guide_on='#00897b', guide_off='#f57c00', guide_blocked='#9e9e9e',
           guide_new='#d500f9', door='#6d4c41', door_off='#a1887f', measure='#c2185b', test_raw='#757575', test_corr='#212121', test_match='#00e5ff')
MIN_GUIDE_DRAW_M = 0.4       # the robot uses no shorter lines (GF_LINE_MIN_LEN_MM in src/guide_fix.h)
GUIDE_END_PX = 10            # this near to an end point of the selected guide wall: drag it
GUIDE_ALONG_PX = 8           # an end point dragged this near to the wall's line stays on it


class Editor:
    def __init__(self, root, project_file=None):
        self.root = root
        self._busy = None            # what runs in the background (rebuild, recordings, test)
        self._svg_mtime = _mtime(nm.PLAN_SVG)
        if nm.map_is_stale() and messagebox.askyesno(
                'Floor plan changed', 'floorplan.svg has changed since the map was made.\n\n'
                'Make the map again now (about 10 seconds)?', parent=root):
            try:
                _rebuild_map()
            except Exception as ex:
                messagebox.showerror('Make the map', str(ex), parent=root)
        self.map = nm.NavMap()
        self.radius = self.map.meta.get('robot_radius_m', 0.15)
        self.proj = nm.Project()
        self.undo_stack, self.redo_stack = [], []
        self.dirty = False
        self.tool = tk.StringVar(value='select')
        self.bg_mode = tk.StringVar(value='plan')
        self.show_grid = tk.BooleanVar(value=True)
        self.show_guides = tk.BooleanVar(value=True)
        self.show_guides_off = tk.BooleanVar(value=True)
        self.show_rec = tk.BooleanVar(value=False)
        self.rec_force = tk.BooleanVar(value=False)
        self.rec_img = None          # (RGBA picture of the recordings on the map grid, files it was made of)
        self.test = None             # result of "Test with recordings": dict(results, stats, skipped)
        self.guides_dirty = False
        self.new_doors = set()
        self.new_guides = set()      # ids of guide walls that came with the last change of the floor plan
        try:
            self.guides = nm.GuideSet.load()
        except ValueError as ex:
            messagebox.showwarning('Guide walls', f'{ex}\n\nThe guide walls are suggested again; saving replaces '
                                   'the file.', parent=root)
            self.guides = nm.GuideSet()
        self.sel = None              # ('node', id) | ('path', id) | ('vertex', path_id, index)
        self.drag = None
        self.pending = None          # path being drawn: dict(a=node, via=[...])
        self.auto_start = None
        self.route_pts = None
        self.cursor = None           # mouse position on the map (m)
        self.origin = None           # where the distance to the mouse is measured from (m), None = off
        self._bg_cache = {}
        self._redraw_job = None
        self._fitted = True          # the map follows the window size, until the user zooms or pans
        self.proj.guide_set = self.guides
        self._build_ui()
        self.root.update_idletasks()
        self.fit()
        if project_file and os.path.exists(project_file):
            self.open_file(project_file)
        elif project_file is None and os.path.exists(DEFAULT_PROJECT):
            self.open_file(DEFAULT_PROJECT)
        note = self.refresh_guides()
        if note:
            self.set_status(note)
        self.changed()

    # ================================================================= UI ==========================
    def _build_ui(self):
        r = self.root
        sw, sh = r.winfo_screenwidth(), r.winfo_screenheight()
        r.geometry(f'{int(sw * 0.85)}x{int(sh * 0.85)}+{int(sw * 0.05)}+{int(sh * 0.04)}')
        menu = tk.Menu(r)
        fm = tk.Menu(menu, tearoff=0)
        fm.add_command(label='New', command=self.new_file, accelerator='Ctrl+N')
        fm.add_command(label='Open…', command=self.open_dialog, accelerator='Ctrl+O')
        fm.add_command(label='Save', command=self.save, accelerator='Ctrl+S')
        fm.add_command(label='Save as…', command=self.save_as)
        fm.add_separator()
        fm.add_command(label='Export for robot', command=self.export, accelerator='Ctrl+E')
        fm.add_command(label='Export for robot to…', command=lambda: self.export(ask=True))
        fm.add_separator()
        fm.add_command(label='Make the map again from floorplan.svg', command=self.rebuild_map)
        fm.add_separator()
        fm.add_command(label='Quit', command=self.quit)
        menu.add_cascade(label='File', menu=fm)
        em = tk.Menu(menu, tearoff=0)
        em.add_command(label='Undo', command=self.undo, accelerator='Ctrl+Z')
        em.add_command(label='Redo', command=self.redo, accelerator='Ctrl+Y')
        em.add_command(label='Delete selected', command=self.delete_selected, accelerator='Del')
        menu.add_cascade(label='Edit', menu=em)
        vm = tk.Menu(menu, tearoff=0)
        vm.add_radiobutton(label='Background: floor plan', variable=self.bg_mode, value='plan',
                           command=self.redraw)
        vm.add_radiobutton(label='Background: drivable map', variable=self.bg_mode, value='map',
                           command=self.redraw)
        vm.add_checkbutton(label='1 m grid', variable=self.show_grid, command=self.redraw)
        vm.add_separator()
        vm.add_checkbutton(label='Guide walls', variable=self.show_guides, command=self.redraw)
        vm.add_checkbutton(label='Guide walls: also the switched-off ones', variable=self.show_guides_off,
                           command=self.redraw)
        vm.add_checkbutton(label='Sensor recordings', variable=self.show_rec, command=self.recordings_toggled)
        vm.add_checkbutton(label='Recordings: also those made with another map', variable=self.rec_force,
                           command=self.recordings_changed)
        vm.add_command(label='Clear the test result', command=self.clear_test)
        vm.add_command(label='Fit to window', command=self.fit, accelerator='0')
        menu.add_cascade(label='View', menu=vm)
        r.config(menu=menu)

        bar = ttk.Frame(r, padding=(4, 3)); bar.pack(fill='x')
        for key, label, sc in TOOLS:
            ttk.Radiobutton(bar, text=f'{label} [{sc.upper()}]', variable=self.tool, value=key,
                            command=self.tool_changed, style='Toolbutton').pack(side='left', padx=1)
        ttk.Separator(bar, orient='vertical').pack(side='left', fill='y', padx=6)
        ttk.Radiobutton(bar, text='Floor plan', variable=self.bg_mode, value='plan', style='Toolbutton',
                        command=self.redraw).pack(side='left')
        ttk.Radiobutton(bar, text='Drivable map', variable=self.bg_mode, value='map', style='Toolbutton',
                        command=self.redraw).pack(side='left')
        ttk.Checkbutton(bar, text='Grid', variable=self.show_grid, style='Toolbutton',
                        command=self.redraw).pack(side='left', padx=4)
        ttk.Checkbutton(bar, text='Guide walls', variable=self.show_guides, style='Toolbutton',
                        command=self.redraw).pack(side='left', padx=1)
        ttk.Checkbutton(bar, text='Recordings', variable=self.show_rec, style='Toolbutton',
                        command=self.recordings_toggled).pack(side='left', padx=1)
        self.help = ttk.Label(r, foreground='#444', padding=(6, 0, 6, 3))
        self.help.pack(fill='x')

        main = ttk.PanedWindow(r, orient='horizontal'); main.pack(fill='both', expand=True)
        self.canvas = tk.Canvas(main, bg='#dddddd', highlightthickness=0, cursor='crosshair')
        side = ttk.Frame(main, padding=4)
        main.add(self.canvas, weight=4); main.add(side, weight=1)
        self.help.bind('<Configure>', lambda e: self.help.config(wraplength=max(200, e.width - 12)))

        lf = ttk.LabelFrame(side, text='Locations', padding=4); lf.pack(fill='both', expand=True)
        first = lf          # the route test and the check are packed before it: they keep their room
        self.node_list = tk.Listbox(lf, height=5, exportselection=False)
        self.node_list.pack(fill='both', expand=True)
        self.node_list.bind('<<ListboxSelect>>', self.list_select_node)
        self.node_list.bind('<Double-Button-1>', lambda e: self.rename_node())
        bf = ttk.Frame(lf); bf.pack(fill='x', side='bottom', before=self.node_list)
        ttk.Button(bf, text='Rename', command=self.rename_node).pack(side='left')
        ttk.Button(bf, text='Position…', command=self.set_position_dialog).pack(side='left')
        ttk.Button(bf, text='Heading…', command=self.set_heading_dialog).pack(side='left')
        ttk.Button(bf, text='Delete', command=self.delete_selected).pack(side='left')

        lf = ttk.LabelFrame(side, text='Paths', padding=4); lf.pack(fill='both', expand=True)
        self.path_list = tk.Listbox(lf, height=5, exportselection=False)
        self.path_list.pack(fill='both', expand=True)
        self.path_list.bind('<<ListboxSelect>>', self.list_select_path)
        bf = ttk.Frame(lf); bf.pack(fill='x', side='bottom', before=self.path_list)
        ttk.Button(bf, text='Re-plan', command=self.replan_path).pack(side='left')
        ttk.Button(bf, text='Straighten', command=self.straighten_path).pack(side='left')
        ttk.Button(bf, text='Delete', command=self.delete_selected).pack(side='left')

        lf = ttk.LabelFrame(side, text='Guide walls and doors (position fix while driving)', padding=4)
        lf.pack(fill='both', expand=True)
        self.guide_list = tk.Listbox(lf, height=6, exportselection=False)
        self.guide_list.pack(fill='both', expand=True)
        self.guide_list.bind('<<ListboxSelect>>', self.list_select_guide)
        self.guide_list.bind('<Double-Button-1>', lambda e: self.toggle_guide())
        self.guide_list.bind('<space>', lambda e: self.toggle_guide())
        self.guide_info = ttk.Label(lf, text='', foreground='#444')
        self.guide_info.bind('<Configure>', lambda e: self.guide_info.config(wraplength=max(150, e.width - 4)))
        bf = ttk.Frame(lf); bf.pack(fill='x', side='bottom', before=self.guide_list)
        self.guide_info.pack(fill='x', side='bottom', before=bf)
        ttk.Button(bf, text='On / off', command=self.toggle_guide).pack(side='left')
        self.test_button = ttk.Button(bf, text='Test with recordings', command=self.test_guides)
        self.test_button.pack(side='left')
        ttk.Button(bf, text='Reset…', command=self.reset_guides).pack(side='left')

        lf_route = lf = ttk.LabelFrame(side, text='Test a route', padding=4)
        self.route_from = ttk.Combobox(lf, state='readonly', width=11)
        self.route_to = ttk.Combobox(lf, state='readonly', width=11)
        self.route_from.grid(row=0, column=0, sticky='ew'); ttk.Label(lf, text='→').grid(row=0, column=1)
        self.route_to.grid(row=0, column=2, sticky='ew'); lf.columnconfigure(0, weight=1); lf.columnconfigure(2, weight=1)
        ttk.Button(lf, text='Show', command=self.show_route).grid(row=1, column=0, sticky='w')
        ttk.Button(lf, text='Clear', command=self.clear_route).grid(row=1, column=2, sticky='e')
        self.route_info = ttk.Label(lf, text=''); self.route_info.grid(row=2, column=0, columnspan=3)

        lf = ttk.LabelFrame(side, text='Check', padding=4)
        lf.pack(fill='x', side='bottom', before=first)
        lf_route.pack(fill='x', side='bottom', before=first)
        self.check_text = tk.Text(lf, height=4, wrap='word', font='TkSmallCaptionFont', relief='flat', width=30,
                                  background=self.root.cget('background'))
        self.check_text.pack(fill='x')
        self.check_text.tag_config('error', foreground='#c62828')
        self.check_text.tag_config('warn', foreground='#e65100')
        self.check_text.tag_config('ok', foreground='#2e7d32')

        sf = ttk.Frame(r); sf.pack(fill='x', side='bottom')
        self.measure_info = ttk.Label(sf, text='', anchor='e', padding=(6, 2), relief='sunken', foreground=COL['measure'])
        self.measure_info.pack(side='right')                  # first: it keeps its room beside a long status text
        self.status = ttk.Label(sf, text='', anchor='w', padding=(6, 2), relief='sunken')
        self.status.pack(side='left', fill='x', expand=True)

        c = self.canvas
        c.bind('<Configure>', self.on_resize)
        c.bind('<ButtonPress-1>', self.on_press)
        c.bind('<B1-Motion>', self.on_drag)
        c.bind('<ButtonRelease-1>', self.on_release)
        c.bind('<Double-Button-1>', self.on_double)
        c.bind('<ButtonPress-3>', self.on_right)
        c.bind('<ButtonPress-2>', self.pan_start)
        c.bind('<B2-Motion>', self.pan_move)
        c.bind('<Motion>', self.on_motion)
        c.bind('<MouseWheel>', lambda e: self.zoom_at(e.x, e.y, 1.2 if e.delta > 0 else 1 / 1.2))
        c.bind('<Button-4>', lambda e: self.zoom_at(e.x, e.y, 1.2))
        c.bind('<Button-5>', lambda e: self.zoom_at(e.x, e.y, 1 / 1.2))
        for seq, fn in (('<Control-z>', self.undo), ('<Control-y>', self.redo), ('<Control-s>', self.save),
                        ('<Control-o>', self.open_dialog), ('<Control-n>', self.new_file),
                        ('<Control-e>', self.export), ('<Delete>', self.delete_selected),
                        ('<Escape>', self.cancel), ('<BackSpace>', self.backspace)):
            r.bind(seq, lambda e, f=fn: (None if self._typing(e) else f()))
        for key, _, sc in TOOLS:
            r.bind(sc, lambda e, k=key: (None if self._typing(e) else self.set_tool(k)))
        r.bind('<space>', lambda e: None if self._typing(e) or e.widget is self.guide_list else self.on_space())
        r.bind('<FocusIn>', self.on_focus)
        r.bind('0', lambda e: None if self._typing(e) else self.fit())
        r.bind('+', lambda e: None if self._typing(e) else self.zoom_at(*self._center(), 1.25))
        r.bind('-', lambda e: None if self._typing(e) else self.zoom_at(*self._center(), 0.8))
        r.protocol('WM_DELETE_WINDOW', self.quit)
        self.tool_changed()

    def _typing(self, e):
        return isinstance(e.widget, (tk.Entry, ttk.Entry, ttk.Combobox, tk.Text))

    def _center(self):
        return self.canvas.winfo_width() / 2, self.canvas.winfo_height() / 2

    # ================================================================= view ========================
    def on_resize(self, e):
        if self._fitted:                                      # also the first real size of the window after the start
            self.fit()
        else:
            self.redraw()

    def used_area(self):
        """(x0, y0, x1, y1) in m: the building and everything placed on the map, without the empty margins."""
        rows, cols = (self.map.occupancy == 0).nonzero()      # walls and furniture
        if len(rows):
            pts = [self.map.xy(cols.min(), rows.max()), self.map.xy(cols.max(), rows.min())]
        else:
            pts = [(0.0, 0.0), (self.map.W * self.map.res, self.map.H * self.map.res)]
        pts += [(n['x'], n['y']) for n in self.proj.nodes()]
        pts += [v for p in self.proj.paths for v in p['via']]
        xs, ys = [p[0] for p in pts], [p[1] for p in pts]
        return min(xs), min(ys), max(xs), max(ys)

    def fit(self):
        W = max(100, self.canvas.winfo_width()); H = max(100, self.canvas.winfo_height())
        x0, y0, x1, y1 = self.used_area()
        self.s = max(1.0, min((W - 2 * FIT_MARGIN_PX) / (x1 - x0), (H - 2 * FIT_MARGIN_PX) / (y1 - y0)))
        self.vx = (x0 + x1) / 2 - W / 2 / self.s
        self.vy = (y0 + y1) / 2 + H / 2 / self.s
        self._fitted = True
        self.redraw()

    def w2s(self, x, y):
        return (x - self.vx) * self.s, (self.vy - y) * self.s

    def s2w(self, X, Y):
        return self.vx + X / self.s, self.vy - Y / self.s

    def zoom_at(self, X, Y, f):
        x, y = self.s2w(X, Y)
        self._fitted = False
        self.s = min(800.0, max(5.0, self.s * f))
        self.vx = x - X / self.s; self.vy = y + Y / self.s
        self.redraw()

    def pan_start(self, e):
        self._pan = (e.x, e.y, self.vx, self.vy)

    def pan_move(self, e):
        x0, y0, vx, vy = self._pan
        self._fitted = False
        self.vx = vx - (e.x - x0) / self.s; self.vy = vy + (e.y - y0) / self.s
        self.redraw(fast=True)

    # ---- background image ------------------------------------------------------------------------
    def bg_source(self):
        mode = self.bg_mode.get()
        if mode in self._bg_cache:
            return self._bg_cache[mode]
        src = None
        pv = self.map.meta.get('preview_png')
        if mode == 'plan' and pv and os.path.exists(os.path.join(HERE, pv['file'])):
            im = Image.open(os.path.join(HERE, pv['file'])).convert('RGB')
            src = (im, tuple(pv['extent_m']))
        if src is None:
            occ = self.map.occupancy; drv = self.map.drivable
            import numpy as np
            rgb = np.zeros(occ.shape + (3,), np.uint8)
            rgb[...] = (225, 225, 225)
            rgb[occ == 254] = (245, 245, 240)
            rgb[drv] = (190, 230, 190)
            rgb[occ == 0] = (40, 40, 40)
            im = Image.fromarray(rgb)
            src = (im, (0.0, 0.0, self.map.W * self.map.res, self.map.H * self.map.res))
            if mode == 'plan':
                self.bg_mode.set('map')
        self._bg_cache[self.bg_mode.get()] = src
        return src

    def render_bg(self, fast=False):
        W, H = self.canvas.winfo_width(), self.canvas.winfo_height()
        if W < 2 or H < 2:
            return
        im, (L, B, R, T) = self.bg_source()
        kx, ky = im.width / (R - L), im.height / (T - B)
        x0, y1 = self.vx, self.vy; x1, y0 = self.s2w(W, H)
        box = ((x0 - L) * kx, (T - y1) * ky, (x1 - L) * kx, (T - y0) * ky)
        method = Image.Resampling.NEAREST if fast or self.s * (R - L) / im.width > 1.5 else Image.Resampling.BILINEAR
        view = im.transform((W, H), Image.Transform.EXTENT, box, method, fillcolor=(221, 221, 221))
        if self.show_rec.get() and self.rec_img is not None:     # the recordings, on the map grid
            ov = self.rec_img[0]
            R2, T2 = self.map.W * self.map.res, self.map.H * self.map.res
            k2x, k2y = ov.width / R2, ov.height / T2
            box2 = (x0 * k2x, (T2 - y1) * k2y, x1 * k2x, (T2 - y0) * k2y)
            layer = ov.transform((W, H), Image.Transform.EXTENT, box2, Image.Resampling.NEAREST, fillcolor=(0, 0, 0, 0))
            view = view.convert('RGBA')
            view.alpha_composite(layer)
            view = view.convert('RGB')
        data = b'P6 %d %d 255\n' % (W, H) + view.tobytes()
        self._photo = tk.PhotoImage(width=W, height=H, data=data, format='PPM')
        self.canvas.create_image(0, 0, image=self._photo, anchor='nw')

    # ================================================================= drawing =====================
    def redraw(self, fast=False):
        if self._redraw_job:
            self.root.after_cancel(self._redraw_job)
        self._redraw_job = self.root.after(10 if fast else 1, lambda: self._redraw(fast))

    def _redraw(self, fast=False):
        self._redraw_job = None
        if not hasattr(self, 's'):
            return
        c = self.canvas
        c.delete('all')
        self.render_bg(fast)
        if self.show_grid.get():
            self.draw_grid()
        self.draw_guides()
        self.draw_doors()
        self.draw_test()
        self.draw_paths()
        if self.route_pts:
            c.create_line(*[v for p in self.route_pts for v in self.w2s(*p)], fill=COL['route'], width=6,
                          capstyle='round', joinstyle='round', stipple='gray50')
        self.draw_nodes()
        self.draw_pending()
        self.draw_measure()

    def draw_grid(self):
        c = self.canvas; W, H = c.winfo_width(), c.winfo_height()
        x0, y1 = self.s2w(0, 0); x1, y0 = self.s2w(W, H)
        step = 1 if self.s > 12 else 5
        lines = self.bg_mode.get() == 'map' or self.s > 150   # the floor-plan PNG has its own 1 m grid
        for X in range(int(math.floor(x0 / step)) * step, int(x1) + step, step):
            sx, _ = self.w2s(X, 0)
            if lines:
                c.create_line(sx, 0, sx, H, fill='#90caf9' if X % 5 else '#42a5f5', dash=(2, 4) if X % 5 else None)
            c.create_text(sx + 2, 2, text=str(X), anchor='nw', fill='#1565c0', font=('TkDefaultFont', 8))
        for Y in range(int(math.floor(y0 / step)) * step, int(y1) + step, step):
            _, sy = self.w2s(0, Y)
            if lines:
                c.create_line(0, sy, W, sy, fill='#90caf9' if Y % 5 else '#42a5f5', dash=(2, 4) if Y % 5 else None)
            c.create_text(2, sy - 2, text=str(Y), anchor='sw', fill='#1565c0', font=('TkDefaultFont', 8))

    def draw_paths(self):
        c = self.canvas
        for p in self.proj.paths:
            pts = self.proj.path_points(p)
            if len(pts) < 2:
                continue
            selected = self.sel and self.sel[0] in ('path', 'vertex') and self.sel[1] == p['id']
            w = 4 if selected else 3
            for a, b in zip(pts, pts[1:]):
                ok = self.map.segment_ok(a, b)
                col = COL['bad'] if not ok else (COL['path_sel'] if selected else COL['path'])
                c.create_line(*self.w2s(*a), *self.w2s(*b), fill=col, width=w, capstyle='round',
                              arrow=None, dash=None if ok else (6, 3))
            mid = pts[len(pts) // 2] if len(pts) > 2 else ((pts[0][0] + pts[1][0]) / 2, (pts[0][1] + pts[1][1]) / 2)
            sx, sy = self.w2s(*mid)
            c.create_text(sx, sy, text=str(p['id']), fill='white', font=('TkDefaultFont', 8, 'bold'))
            if selected:
                for i, v in enumerate(p['via']):
                    sx, sy = self.w2s(*v)
                    on = self.sel[0] == 'vertex' and self.sel[2] == i
                    h = 8 if on else 5
                    c.create_rectangle(sx - h, sy - h, sx + h, sy + h, fill='#ffeb3b' if on else 'white',
                                       outline=COL['path_sel'], width=3 if on else 2)
                # the path's end locations
                for nid in (p['a'], p['b']):
                    sx, sy = self.w2s(*self.node_xy(nid))
                    c.create_oval(sx - 13, sy - 13, sx + 13, sy + 13, outline=COL['path_sel'], width=2)

    def draw_nodes(self):
        c = self.canvas
        rpx = self.radius * self.s
        for n in self.proj.nodes():
            sx, sy = self.w2s(n['x'], n['y'])
            is_home = n['id'] == 0
            col = COL['home'] if is_home else COL['node']
            selected = self.sel == ('node', n['id'])
            c.create_oval(sx - rpx, sy - rpx, sx + rpx, sy + rpx, outline=col, dash=(3, 3))
            rr = (9 if is_home else 7) + (4 if selected else 0)
            if selected:                                      # halo: easy to spot at any zoom
                c.create_oval(sx - rr - 6, sy - rr - 6, sx + rr + 6, sy + rr + 6, outline='#ffeb3b', width=4)
                c.create_oval(sx - rr - 9, sy - rr - 9, sx + rr + 9, sy + rr + 9, outline=col, width=1)
            c.create_oval(sx - rr, sy - rr, sx + rr, sy + rr, fill=col, outline='#ffeb3b' if selected else 'white',
                          width=3 if selected else 2)
            if is_home:
                c.create_text(sx, sy, text='H', fill='white', font=('TkDefaultFont', 9, 'bold'))
            th = n.get('th_deg')
            if th is not None:
                L = max(28, rpx * 1.6); t = math.radians(th)
                c.create_line(sx, sy, sx + L * math.cos(t), sy - L * math.sin(t), fill=col, width=3, arrow='last',
                              arrowshape=(12, 14, 5))
            label = n['name']
            off = 12 + (8 if selected else 0)
            c.create_text(sx + off, sy - off, text=label, anchor='sw', fill=COL['text'],
                          font=('TkDefaultFont', 10, 'bold'))

    def draw_pending(self):
        c = self.canvas
        if self.pending:
            pts = [self.node_xy(self.pending['a'])] + self.pending['via']
            if self.cursor:
                pts = pts + [self.cursor]
            for a, b in zip(pts, pts[1:]):
                ok = self.map.segment_ok(a, b)
                c.create_line(*self.w2s(*a), *self.w2s(*b), fill=COL['path_sel'] if ok else COL['bad'], width=3,
                              dash=(5, 3))
        if self.auto_start is not None:
            sx, sy = self.w2s(*self.node_xy(self.auto_start))
            c.create_oval(sx - 14, sy - 14, sx + 14, sy + 14, outline=COL['route'], width=3)
        if self.drag and self.drag.get('kind') == 'guide_new' and self.drag.get('q'):
            p, q = self.drag['p'], self.drag['q']
            ok = math.hypot(q[0] - p[0], q[1] - p[1]) >= MIN_GUIDE_DRAW_M
            col = COL['guide_on'] if ok else COL['bad']
            c.create_line(*self.w2s(*p), *self.w2s(*q), fill=col, width=4)
            if ok:
                nx, ny = self.guide_side(p, q)
                mx, my = (p[0] + q[0]) / 2, (p[1] + q[1]) / 2
                L = max(0.15, 24 / self.s)
                c.create_line(*self.w2s(mx, my), *self.w2s(mx + nx * L, my + ny * L), fill=col, width=2,
                              arrow='last')
        if self.drag and self.drag.get('kind') in ('home_new', 'wp_new'):
            d = self.drag
            sx, sy = self.w2s(*d['p'])
            col = COL['home'] if d['kind'] == 'home_new' else COL['node']
            c.create_oval(sx - 8, sy - 8, sx + 8, sy + 8, fill=col, outline='white', width=2)
            if d.get('q'):
                c.create_line(sx, sy, *self.w2s(*d['q']), fill=col, width=3, arrow='last')

    # ================================================================= measuring ===================
    def drawn_lengths(self):
        """Lengths (m) of the line being drawn: (the part at the mouse, all of it), or None."""
        if self.pending:
            pts = [self.node_xy(self.pending['a'])] + self.pending['via'] + ([self.cursor] if self.cursor else [])
            return (math.dist(pts[-2], pts[-1]) if len(pts) > 1 else 0.0), nm.polyline_length(pts)
        d = self.drag
        if d and d['kind'] == 'guide_new' and d.get('q'):
            L = math.dist(d['p'], d['q'])
            return L, L
        return None

    def selected_length(self):
        """The length of the selected guide wall or path as text, or None."""
        g = self.selected_door()
        if g:
            return f'door D{g["id"]}: {_cm(math.hypot(g["x2"] - g["x1"], g["y2"] - g["y1"]))}'
        g = self.selected_guide()
        if g:
            return f'guide wall {g["id"]}: {_cm(math.hypot(g["x2"] - g["x1"], g["y2"] - g["y1"]))}'
        if self.sel and self.sel[0] in ('path', 'vertex'):
            p = self.get_path(self.sel[1])
            if p:
                pts = self.proj.path_points(p)
                text = f'path {p["id"]}: {_cm(nm.polyline_length(pts))}'
                if self.sel[0] == 'vertex' and self.sel[2] + 2 < len(pts):
                    i = self.sel[2] + 1                        # its place in pts (0 = the first location)
                    text += f' (beside the point: {_cm(math.dist(pts[i - 1], pts[i]))}, {_cm(math.dist(pts[i], pts[i + 1]))})'
                return text
        return None

    def draw_measure(self):
        """The measuring field of the status bar, and the lengths beside the mouse pointer."""
        c = self.canvas
        c.delete('measure')
        field, tip = [], []
        drawn = self.drawn_lengths()
        if drawn:
            tip.append(_cm(drawn[0]))
            field.append(f'line: {_cm(drawn[0])}' + (f', path so far: {_cm(drawn[1])}' if self.pending else ''))
        else:
            field.append(self.selected_length())
            g = self.selected_guide()
            if g and self.drag and self.drag['kind'] == 'guide_end' and self.drag['moved']:
                tip.append(_cm(math.hypot(g['x2'] - g['x1'], g['y2'] - g['y1'])))
        if self.origin:
            ox, oy = self.w2s(*self.origin)
            if self.cursor:
                L = math.dist(self.origin, self.cursor)
                dx, dy = ((b - a) * 100 for a, b in zip(self.origin, self.cursor))
                field.append(f'from the origin: {_cm(L)} (x {dx:+.0f}, y {dy:+.0f})')
                tip.append(('from the origin: ' if drawn else '') + _cm(L))
                c.create_line(ox, oy, *self.w2s(*self.cursor), fill=COL['measure'], width=2, dash=(6, 3), tags='measure')
            for a, b in (((ox - 9, oy), (ox + 9, oy)), ((ox, oy - 9), (ox, oy + 9))):
                c.create_line(*a, *b, fill=COL['measure'], width=3, tags='measure')
        if tip and self.cursor:
            X, Y = self.w2s(*self.cursor)
            right, low = X < c.winfo_width() - 190, Y > 50      # stay inside the map
            t = c.create_text(X + (16 if right else -16), Y + (-12 if low else 16), text='\n'.join(tip),
                              anchor=('s' if low else 'n') + ('w' if right else 'e'), fill=COL['measure'],
                              font=('TkDefaultFont', 11, 'bold'), tags='measure')
            x0, y0, x1, y1 = c.bbox(t)
            c.create_rectangle(x0 - 4, y0 - 2, x1 + 4, y1 + 2, fill='white', outline=COL['measure'], tags='measure')
            c.tag_raise(t)
        self.measure_info.config(text='   |   '.join(f for f in field if f))

    def set_origin(self):
        """Starts measuring at the mouse pointer."""
        if self.cursor is None:
            self.set_status('Move the mouse onto the map first, then press Space to measure from there.'); return
        self.origin = self.cursor
        self.draw_measure()

    def end_measuring(self):
        """Esc or a right-click: removes the origin and leaves the Measure tool. False if not measuring."""
        if self.origin is None and self.tool.get() != 'measure':
            return False
        self.origin = None
        if self.tool.get() == 'measure':
            self.set_tool('select')
        self.set_status('Measuring ended.'); self.redraw()
        return True

    def on_space(self):
        if self.tool.get() != 'measure' and (self.selected_guide() or self.selected_door()):
            self.toggle_guide()
        else:
            self.set_origin()

    # ================================================================= helpers =====================
    def node_xy(self, nid):
        n = self.proj.node(nid)
        return (n['x'], n['y'])

    def hit_node(self, X, Y):
        best = None
        for n in self.proj.nodes():
            sx, sy = self.w2s(n['x'], n['y'])
            d = math.hypot(sx - X, sy - Y)
            if d <= SNAP_PX and (best is None or d < best[0]):
                best = (d, n['id'])
        return None if best is None else best[1]

    def hit_vertex(self, X, Y):
        if not self.sel or self.sel[0] not in ('path', 'vertex'):
            return None
        p = self.get_path(self.sel[1])
        if p is None:
            return None
        for i, v in enumerate(p['via']):
            sx, sy = self.w2s(*v)
            h = 9 if self.sel[0] == 'vertex' and self.sel[2] == i else 7
            if abs(sx - X) <= h and abs(sy - Y) <= h:
                return (p['id'], i)
        return None

    def hit_path(self, X, Y):
        """Returns (path_id, segment index) of the nearest path segment within SNAP_PX."""
        best = None
        for p in self.proj.paths:
            pts = [self.w2s(*q) for q in self.proj.path_points(p)]
            for i, (a, b) in enumerate(zip(pts, pts[1:])):
                d = _seg_dist((X, Y), a, b)
                if d <= SNAP_PX * 0.7 and (best is None or d < best[0]):
                    best = (d, p['id'], i)
        return None if best is None else best[1:]

    def get_path(self, pid):
        for p in self.proj.paths:
            if p['id'] == pid:
                return p
        return None

    def snapshot(self):
        return self.proj.snapshot(), self.guides.snapshot()

    def restore(self, snap):
        self.proj.restore(snap[0])
        if snap[1] != self.guides.snapshot():
            self.guides.restore(snap[1]); self.guides_dirty = True

    def push_undo(self, guides=False):
        self.undo_stack.append(self.snapshot())
        self.undo_stack = self.undo_stack[-100:]
        self.redo_stack.clear()
        if guides:
            self.guides_dirty = True
        else:
            self.dirty = True

    def changed(self):
        self.refresh_lists()
        self.redraw()
        self.update_title()

    def update_title(self):
        name = os.path.basename(self.proj.path) if self.proj.path else 'untitled'
        self.root.title(f'{"*" if self.dirty or self.guides_dirty else ""}{name} – RoboFriend navigation editor')

    def set_status(self, text):
        self.status.config(text=text)

    def set_tool(self, key):
        self.tool.set(key); self.tool_changed()

    def tool_changed(self):
        self.pending = None; self.auto_start = None
        if self.tool.get() != 'measure':
            self.origin = None                                # another tool ends measuring
        self.help.config(text=HELP[self.tool.get()])
        if self.tool.get() == 'measure':
            self.canvas.focus_set()                           # Space must not go to a list
        self.redraw()

    def ask_name(self, title, initial=''):
        while True:
            name = simpledialog.askstring(title, f'Caption (1..{nm.MAX_NAME_BYTES} bytes, e.g. Kitchen):',
                                          initialvalue=initial, parent=self.root)
            if name is None:
                return None
            name = name.strip()
            used = {n['name'].lower() for n in self.proj.nodes() if n['name'] != initial}
            if not name or len(name.encode('utf-8')) > nm.MAX_NAME_BYTES:
                messagebox.showwarning('Caption', f'Use 1 to {nm.MAX_NAME_BYTES} bytes '
                                       '(umlauts count as 2).', parent=self.root)
            elif name.lower() in used or name.lower() == 'home' and initial.lower() != 'home':
                messagebox.showwarning('Caption', f'"{name}" is already used.', parent=self.root)
            else:
                return name

    # ================================================================= mouse =======================
    def on_motion(self, e):
        x, y = self.s2w(e.x, e.y)
        self.cursor = (x, y)
        txt = f'map x {x:6.2f} m  y {y:6.2f} m'
        if self.proj.home:
            hx, hy = self.proj.to_home(x, y)
            txt += f'   |   homebase frame x {hx:6.0f} mm  y {hy:6.0f} mm'
        room = self.map.room_at(x, y)
        txt += f'   |   {room or "-"}   |   {"drivable" if self.map.is_drivable(x, y) else "not drivable"}'
        self.set_status(txt)
        self.canvas.config(cursor='fleur' if self.tool.get() in ('select', 'guide') and self.hit_guide_end(e.x, e.y) else 'crosshair')
        if self.pending:
            self.redraw(fast=True)
        else:
            self.draw_measure()

    def on_press(self, e):
        self.canvas.focus_set()
        x, y = self.s2w(e.x, e.y)
        t = self.tool.get()
        shift = getattr(e, 'state', 0) & 1
        end = self.hit_guide_end(e.x, e.y) if t == 'select' or t == 'guide' and not shift else None
        if end:                                           # an end point of the selected guide wall
            g = self.guides.get(self.sel[1])
            self.drag = dict(kind='guide_end', end=end, x=e.x, y=e.y, moved=False,
                             p1=(g['x1'], g['y1']), p2=(g['x2'], g['y2']))
        elif t == 'select':
            v = self.hit_vertex(e.x, e.y)
            n0 = self.hit_node(e.x, e.y)
            if v and n0 is not None:                      # both under the cursor: the closer one wins
                nx, ny = self.w2s(*self.node_xy(n0)); vx, vy = self.w2s(*self.get_path(v[0])['via'][v[1]])
                if math.hypot(nx - e.x, ny - e.y) <= math.hypot(vx - e.x, vy - e.y) + 4:
                    v = None
            if v:
                self.sel = ('vertex', v[0], v[1]); self.drag = dict(kind='vertex', moved=False)
            else:
                n = self.hit_node(e.x, e.y)
                if n is not None:
                    self.sel = ('node', n); self.drag = dict(kind='node', moved=False)
                else:
                    hp = self.hit_path(e.x, e.y)
                    hg = None if hp else self.hit_surface(e.x, e.y)
                    if hp:
                        self.sel = ('path', hp[0]); self.drag = None
                    elif hg is not None:
                        self.sel = hg; self.report_selected()
                        self.drag = dict(kind='pan', x=e.x, y=e.y, vx=self.vx, vy=self.vy)
                    else:
                        self.sel = None; self.drag = dict(kind='pan', x=e.x, y=e.y, vx=self.vx, vy=self.vy)
            self.sync_list_selection(); self.redraw()
        elif t in ('home', 'waypoint'):
            n = self.hit_node(e.x, e.y)
            if self.hit_vertex(e.x, e.y) or (n is not None and not (t == 'home' and n == 0)):
                self.switch_to_select(e); return            # an existing location: select / move it
            self.drag = dict(kind='home_new' if t == 'home' else 'wp_new', p=(x, y), q=None)
            self.redraw()
        elif t == 'draw':
            n = self.hit_node(e.x, e.y)
            if self.pending is None:
                if n is not None:                             # click = start here, drag = move the location
                    self.drag = dict(kind='maybe_node', n=n, x=e.x, y=e.y)
                elif self.hit_vertex(e.x, e.y) or self.hit_path(e.x, e.y):
                    self.switch_to_select(e)
                else:
                    self.set_status('Start the path on a location (or the homebase).')
                return
            elif n is not None and n != self.pending['a']:
                self.finish_path(n)
            elif n is None:
                self.pending['via'].append((x, y))
            self.redraw()
        elif t == 'guide':
            # a click selects the guide wall there, a drag draws a new one (also from the corner of another)
            self.drag = dict(kind='guide_new', p=(x, y), q=None, x=e.x, y=e.y, hit=self.hit_surface(e.x, e.y))
        elif t == 'measure':
            self.cursor = (x, y); self.set_origin()
        elif t == 'auto':
            n = self.hit_node(e.x, e.y)
            if n is not None:                                 # click = use it, drag = move the location
                self.drag = dict(kind='maybe_node', n=n, x=e.x, y=e.y)
            elif self.auto_start is None and (self.hit_vertex(e.x, e.y) or self.hit_path(e.x, e.y)):
                self.switch_to_select(e)
            else:
                self.set_status('Click a location (or the homebase).')

    def switch_to_select(self, e=None):
        self.tool.set('select'); self.tool_changed()
        if e is not None:
            self.on_press(e)

    def node_click(self, n):
        """A click (without dragging) on location n in the draw or auto tool."""
        t = self.tool.get()
        if t == 'draw' and self.pending is None:
            self.pending = dict(a=n, via=[])
        elif t == 'auto':
            if self.auto_start is None:
                self.auto_start = n
            elif n != self.auto_start:
                a = self.auto_start; self.auto_start = None
                self.auto_path(a, n)
                return
        self.redraw()

    def on_drag(self, e):
        d = self.drag
        x, y = self.s2w(e.x, e.y)
        if not d or d['kind'] != 'pan':
            self.cursor = (x, y)                              # Tk sends no <Motion> while the button is down
        if not d:
            self.draw_measure(); return
        if d['kind'] == 'pan':
            self._fitted = False
            self.vx = d['vx'] - (e.x - d['x']) / self.s; self.vy = d['vy'] + (e.y - d['y']) / self.s
            self.redraw(fast=True); return
        if d['kind'] == 'guide_new' and not d['q'] and math.hypot(e.x - d['x'], e.y - d['y']) < 5:
            return                                            # still a click
        if d['kind'] in ('home_new', 'wp_new', 'guide_new'):
            d['q'] = (x, y); self.redraw(fast=True); return
        if d['kind'] == 'guide_end':
            self.drag_guide_end(d, e); return
        if d['kind'] == 'maybe_node':                         # dragging a location: switch to select and move it
            if math.hypot(e.x - d['x'], e.y - d['y']) < 5:
                return
            n = d['n']
            self.switch_to_select()
            self.sel = ('node', n); self.sync_list_selection()
            d = self.drag = dict(kind='node', moved=False)
        if not d['moved']:
            self.push_undo(); d['moved'] = True
        if d['kind'] == 'node':
            nid = self.sel[1]
            if nid == 0:
                self.proj.home['x'], self.proj.home['y'] = x, y
            else:
                n = self.proj.node(nid); n['x'], n['y'] = x, y
        elif d['kind'] == 'vertex':
            p = self.get_path(self.sel[1]); p['via'][self.sel[2]] = [x, y]
        self.redraw(fast=True)

    def on_release(self, e):
        d = self.drag; self.drag = None
        if not d:
            return
        if d['kind'] == 'maybe_node':
            self.node_click(d['n']); return
        if d['kind'] == 'guide_new':
            p, q = d['p'], d.get('q')
            if not q and d['hit'] is not None:
                self.sel = d['hit']
                self.sync_list_selection(); self.redraw(); self.report_selected(); return
            if not q:
                self.sel = None; self.sync_list_selection()   # a click beside the walls
            if not q or math.hypot(q[0] - p[0], q[1] - p[1]) < MIN_GUIDE_DRAW_M:
                self.set_status(f'A guide wall must be at least {MIN_GUIDE_DRAW_M * 100:.0f} cm long: '
                                'press on one end and drag to the other.')
                self.redraw(); return
            self.push_undo(guides=True)
            g = self.guides.add(*p, *q, *self.guide_side(p, q))
            self.sel = ('guide', g['id'])
            self.changed(); self.report_guide(g['id']); return
        if d['kind'] in ('home_new', 'wp_new'):
            px, py = d['p']; q = d.get('q')
            heading = None
            if q and math.hypot(q[0] - px, q[1] - py) * self.s > 10:
                heading = round(math.degrees(math.atan2(q[1] - py, q[0] - px)), 1)
            if not self.map.is_drivable(px, py) and not messagebox.askyesno(
                    'Not drivable', 'This point is not on the drivable area (too close to a wall or furniture). '
                    'Place it anyway?', parent=self.root):
                self.redraw(); return
            if d['kind'] == 'home_new':
                old = self.proj.home
                if heading is None:
                    heading = old['th_deg'] if old else 0.0
                self.push_undo()
                self.proj.home = dict(x=px, y=py, th_deg=heading)
                self.sel = ('node', 0)
            else:
                name = self.ask_name('New location')
                if name is None:
                    self.redraw(); return
                self.push_undo()
                w = self.proj.add_waypoint(name, px, py, heading)
                self.sel = ('node', w['id'])
            self.changed()
        elif d.get('moved'):
            self.changed()
            if d['kind'] == 'guide_end':
                self.report_guide(self.sel[1])

    def on_double(self, e):
        # Tk sends only this event (not <ButtonPress-1>) for a quick second click: treat it as a normal
        # click unless it is a double-click on a path line in the select tool (= add a point)
        hp = self.hit_path(e.x, e.y)
        if self.tool.get() in ('select', 'guide') and not hp and self.hit_node(e.x, e.y) is None \
                and not self.hit_vertex(e.x, e.y):
            hg = self.hit_surface(e.x, e.y)
            if hg is not None:                                # double-click on a guide wall: on / off
                self.sel = hg; self.toggle_guide(); return
        if self.tool.get() != 'select' or not hp or self.hit_node(e.x, e.y) is not None \
                or self.hit_vertex(e.x, e.y):
            self.on_press(e)
            return
        pid, seg = hp
        p = self.get_path(pid)
        self.push_undo()
        p['via'].insert(seg, list(self.s2w(e.x, e.y)))
        self.sel = ('vertex', pid, seg)
        self.changed()

    def on_right(self, e):
        if self.end_measuring():
            return
        m = tk.Menu(self.root, tearoff=0)
        n = self.hit_node(e.x, e.y)
        v = self.hit_vertex(e.x, e.y)
        hp = self.hit_path(e.x, e.y)
        if v:
            self.sel = ('vertex', v[0], v[1])
            m.add_command(label='Set position…', command=self.set_position_dialog)
            m.add_command(label='Delete point', command=self.delete_selected)
        elif n is not None:
            self.sel = ('node', n)
            if n != 0:
                m.add_command(label='Rename…', command=self.rename_node)
            m.add_command(label='Set position…', command=self.set_position_dialog)
            m.add_command(label='Set heading…', command=self.set_heading_dialog)
            if n != 0 and self.proj.node(n).get('th_deg') is not None:
                m.add_command(label='Remove heading', command=self.clear_heading)
            m.add_separator()
            m.add_command(label='Delete', command=self.delete_selected)
        elif hp:
            self.sel = ('path', hp[0])
            x, y = self.s2w(e.x, e.y)
            m.add_command(label='Add point here', command=lambda: self.insert_vertex(hp[0], hp[1], (x, y)))
            m.add_command(label='Re-plan (auto)', command=self.replan_path)
            m.add_command(label='Straighten', command=self.straighten_path)
            m.add_separator()
            m.add_command(label='Delete path', command=self.delete_selected)
        elif self.hit_door(e.x, e.y) is not None:
            self.sel = ('door', self.hit_door(e.x, e.y)); self.report_selected()
            d = self.selected_door()
            m.add_command(label="Don't use this door" if d['use'] else 'Use this door', command=self.toggle_guide)
            m.add_command(label='Stop distance…', command=self.door_stop_dialog)
            m.add_command(label='Spoken name…', command=self.door_name_dialog)
            m.add_command(label='Door opener…', command=self.door_opener_dialog)
        elif self.hit_guide(e.x, e.y) is not None:
            gid = self.hit_guide(e.x, e.y)
            g = self.guides.get(gid)
            self.sel = ('guide', gid); self.report_guide(gid)
            m.add_command(label="Don't use this guide wall" if g['use'] else 'Use as guide wall',
                          command=self.toggle_guide)
            if g['kind'] == 'custom':
                m.add_command(label='Flip the room side', command=self.flip_guide)
                m.add_separator()
                m.add_command(label='Delete guide wall', command=self.delete_selected)
        else:
            return
        self.sync_list_selection(); self.redraw()
        m.tk_popup(e.x_root, e.y_root)

    # ================================================================= edit actions ================
    def finish_path(self, b):
        a = self.pending['a']; via = self.pending['via']
        self.pending = None
        self.push_undo()
        p = self.proj.add_path(a, b, via)
        self.sel = ('path', p['id'])
        self.changed()
        self.report_path(p)

    def auto_path(self, a, b):
        self.root.config(cursor='watch'); self.root.update()
        try:
            pts = self.map.plan(self.node_xy(a), self.node_xy(b))
        finally:
            self.root.config(cursor='')
        if pts is None:
            messagebox.showwarning('Auto path', 'No drivable connection found between these locations.',
                                   parent=self.root)
            self.redraw(); return
        self.push_undo()
        p = self.proj.add_path(a, b, pts[1:-1])
        self.sel = ('path', p['id'])
        self.changed()
        self.report_path(p)

    def report_path(self, p):
        pts = self.proj.path_points(p)
        bad = sum(not self.map.segment_ok(a, b) for a, b in zip(pts, pts[1:]))
        self.set_status(f'{self.proj.path_label(p)}: {nm.polyline_length(pts):.2f} m, {len(pts)} points'
                        + (f', {bad} segment(s) NOT drivable (red)' if bad else ''))

    def insert_vertex(self, pid, seg, xy):
        self.push_undo()
        self.get_path(pid)['via'].insert(seg, list(xy))
        self.sel = ('vertex', pid, seg)
        self.changed()

    def replan_path(self):
        p = self.selected_path()
        if not p:
            return
        pts = self.map.plan(self.node_xy(p['a']), self.node_xy(p['b']))
        if pts is None:
            messagebox.showwarning('Re-plan', 'No drivable connection found.', parent=self.root); return
        self.push_undo(); p['via'] = [list(v) for v in pts[1:-1]]; self.changed(); self.report_path(p)

    def straighten_path(self):
        p = self.selected_path()
        if not p:
            return
        pts = self.proj.path_points(p)
        if not all(self.map.segment_ok(a, b) for a, b in zip(pts, pts[1:])):
            messagebox.showinfo('Straighten', 'Fix the red segments first (or use Re-plan).', parent=self.root)
            return
        new = self.map.straighten(pts)
        self.push_undo(); p['via'] = [list(v) for v in new[1:-1]]; self.changed(); self.report_path(p)

    def selected_path(self):
        if self.sel and self.sel[0] in ('path', 'vertex'):
            return self.get_path(self.sel[1])
        messagebox.showinfo('Path', 'Select a path first.', parent=self.root)
        return None

    def rename_node(self):
        if not self.sel or self.sel[0] != 'node' or self.sel[1] == 0:
            return
        n = self.proj.node(self.sel[1])
        name = self.ask_name('Rename location', n['name'])
        if name and name != n['name']:
            self.push_undo(); n['name'] = name; self.changed()

    def set_heading_dialog(self):
        if not self.sel or self.sel[0] != 'node':
            return
        n = self.proj.node(self.sel[1])
        cur = n.get('th_deg')
        v = simpledialog.askstring('Heading', 'Heading in degrees, counter-clockwise from the +x axis '
                                   '(0 = right, 90 = up in the plan). Empty = none.',
                                   initialvalue='' if cur is None else f'{cur:g}', parent=self.root)
        if v is None:
            return
        v = v.strip()
        if v == '' and self.sel[1] == 0:
            messagebox.showwarning('Heading', 'The homebase needs a heading.', parent=self.root); return
        try:
            val = None if v == '' else (float(v) + 180) % 360 - 180
        except ValueError:
            messagebox.showwarning('Heading', 'Not a number.', parent=self.root); return
        self.push_undo()
        if self.sel[1] == 0:
            self.proj.home['th_deg'] = val
        else:
            n['th_deg'] = val
        self.changed()

    def selected_point(self):
        """(label, (x, y), setter) of the selected location, homebase or path point, else None."""
        s = self.sel
        if s and s[0] == 'node':
            n = self.proj.node(s[1])
            target = self.proj.home if s[1] == 0 else n
            return f'"{n["name"]}"', (n['x'], n['y']), lambda x, y: target.update(x=x, y=y)
        if s and s[0] == 'vertex':
            p = self.get_path(s[1])
            v = p['via'][s[2]]
            return (f'point {s[2] + 1} of {self.proj.path_label(p)}', tuple(v),
                    lambda x, y: v.__setitem__(slice(None), [x, y]))
        return None

    def set_position_dialog(self):
        """Places the selected location or path point by typed map coordinates, or by distances to walls
        and furniture measured with a tape measure in the room."""
        sp = self.selected_point()
        if not sp:
            messagebox.showinfo('Set position', 'Select a location, the homebase or a path point first.',
                                parent=self.root)
            return
        label, (x0, y0), setter = sp
        faces = {d: self.map.obstacle_face(x0, y0, d) for d in nm.NavMap.AXIS_DIRS}

        dlg = tk.Toplevel(self.root)
        dlg.title('Set position')
        dlg.transient(self.root)
        dlg.resizable(False, False)
        f = ttk.Frame(dlg, padding=12); f.pack(fill='both', expand=True)
        f.columnconfigure(1, minsize=70)
        wrap = int(f.winfo_fpixels('11c'))                # wrap long help texts at 11 cm on screen
        ttk.Label(f, text=f'Set position of {label}', font='TkHeadingFont').grid(row=0, column=0, columnspan=3,
                                                                                 sticky='w')
        ttk.Label(f, text='Map coordinates (x to the right, y up in the plan)').grid(
            row=1, column=0, columnspan=3, sticky='w', pady=(10, 2))
        xv, yv = tk.StringVar(value=f'{x0:.3f}'), tk.StringVar(value=f'{y0:.3f}')
        ttk.Label(f, text='x (m)').grid(row=2, column=0, sticky='e')
        ex = ttk.Entry(f, textvariable=xv, width=9); ex.grid(row=2, column=2, sticky='w', padx=6, pady=1)
        ttk.Label(f, text='y (m)').grid(row=3, column=0, sticky='e')
        ttk.Entry(f, textvariable=yv, width=9).grid(row=3, column=2, sticky='w', padx=6, pady=1)

        ttk.Label(f, text='or: distance to the nearest wall or furniture (cm)').grid(
            row=4, column=0, columnspan=3, sticky='w', pady=(12, 2))
        ttk.Label(f, text='plan now', foreground='#666').grid(row=5, column=1, sticky='e', padx=6)
        ttk.Label(f, text='measured', foreground='#666').grid(row=5, column=2, sticky='w', padx=6)
        dist = {}
        for i, d in enumerate(('left', 'right', 'below', 'above')):
            ttk.Label(f, text={'left': 'to the left', 'right': 'to the right', 'below': 'below (in the plan)',
                               'above': 'above (in the plan)'}[d]).grid(row=6 + i, column=0, sticky='e')
            fc = faces[d]
            now = '–' if fc is None else f'{abs((x0 if d in ("left", "right") else y0) - fc) * 100:.0f}'
            ttk.Label(f, text=now).grid(row=6 + i, column=1, sticky='e', padx=6)
            dist[d] = tk.StringVar()
            ttk.Entry(f, textvariable=dist[d], width=9, state='normal' if fc is not None else 'disabled').grid(
                row=6 + i, column=2, sticky='w', padx=6, pady=1)
        msg = ttk.Label(f, text='', foreground='#c62828', wraplength=wrap)
        msg.grid(row=10, column=0, columnspan=3, sticky='w', pady=(6, 0))
        ttk.Label(f, foreground='#555', wraplength=wrap, justify='left',
                  text='Fill at most one of left/right and one of below/above; x and y follow. The distance is '
                       'taken straight along the plan axes from the current position, so drag the point near '
                       'its place first. The plan must show the wall or furniture where it really is.').grid(
            row=11, column=0, columnspan=3, sticky='w', pady=(6, 0))

        dist_err = []

        def from_distances(*_):
            err = dist_err; err.clear()
            for axis, (lo, hi), var, cur in (('x', ('left', 'right'), xv, x0), ('y', ('below', 'above'), yv, y0)):
                given = {}
                for d in (lo, hi):
                    t = dist[d].get().strip().replace(',', '.')
                    if t:
                        try:
                            given[d] = float(t) / 100
                        except ValueError:
                            err.append(f'"{t}" is not a number.')
                if len(given) == 2:
                    err.append(f'Fill only one of {lo} and {hi}.')
                elif given:
                    d, v = next(iter(given.items()))
                    var.set(f'{faces[d] + v if d == lo else faces[d] - v:.3f}')
                else:
                    var.set(f'{cur:.3f}')
            msg.config(text=' '.join(err))
        for v in dist.values():
            v.trace_add('write', from_distances)

        def apply(*_):
            try:
                x = float(xv.get().replace(',', '.')); y = float(yv.get().replace(',', '.'))
            except ValueError:
                msg.config(text='x and y must be numbers.'); return
            if dist_err:
                msg.config(text=' '.join(dist_err)); return
            if not self.map.is_drivable(x, y) and not messagebox.askyesno(
                    'Set position', 'The robot centre cannot be there (too close to a wall or furniture, '
                    'or outside the drivable area). Place it anyway?', parent=dlg):
                return
            self.push_undo()
            setter(x, y)
            dlg.destroy()
            self.changed()
            self.set_status(f'{label} moved to x {x:.3f} m, y {y:.3f} m '
                            f'({math.hypot(x - x0, y - y0) * 100:.0f} cm).')

        bf = ttk.Frame(f); bf.grid(row=12, column=0, columnspan=3, sticky='e', pady=(10, 0))
        ttk.Button(bf, text='Apply', command=apply).pack(side='left', padx=4)
        ttk.Button(bf, text='Cancel', command=dlg.destroy).pack(side='left')
        dlg.bind('<Return>', apply)
        dlg.bind('<Escape>', lambda e: dlg.destroy())
        ex.focus_set(); ex.select_range(0, 'end')
        self._pos_dialog = dlg
        dlg.wait_visibility(); dlg.grab_set()

    def clear_heading(self):
        if self.sel and self.sel[0] == 'node' and self.sel[1] != 0:
            self.push_undo(); self.proj.node(self.sel[1])['th_deg'] = None; self.changed()

    def delete_selected(self):
        s = self.sel
        if not s:
            return
        if s[0] == 'node':
            n = self.proj.node(s[1])
            k = sum(s[1] in (p['a'], p['b']) for p in self.proj.paths)
            if k and not messagebox.askyesno('Delete', f'Delete "{n["name"]}" and its {k} path(s)?',
                                             parent=self.root):
                return
            self.push_undo(); self.proj.delete_node(s[1])
        elif s[0] == 'path':
            self.push_undo(); self.proj.paths = [p for p in self.proj.paths if p['id'] != s[1]]
        elif s[0] == 'vertex':
            self.push_undo(); del self.get_path(s[1])['via'][s[2]]
            self.sel = ('path', s[1]); self.changed(); return
        elif s[0] == 'door':                          # comes from the plan, like the suggested guide walls
            if self.selected_door() and self.selected_door()['use']:
                self.toggle_guide()
            self.set_status(f'Door D{s[1]} comes from the floor plan: it is switched off, not deleted.')
            return
        elif s[0] == 'guide':
            g = self.guides.get(s[1])
            if g is None:
                return
            if g['kind'] != 'custom':                 # suggested from the plan: comes back with every suggestion
                if g['use']:
                    self.toggle_guide()
                self.set_status(f'Guide wall {g["id"]} comes from the floor plan: it is switched off, not deleted.')
                return
            self.push_undo(guides=True); self.guides.remove(s[1])
        self.sel = None
        self.changed()

    def cancel(self):
        if not self.pending and self.auto_start is None and not self.drag and self.end_measuring():
            return
        self.pending = None; self.auto_start = None; self.drag = None
        self.set_status('Cancelled.'); self.redraw()

    def backspace(self):
        if self.pending and self.pending['via']:
            self.pending['via'].pop(); self.redraw()
        elif self.pending:
            self.cancel()

    def undo(self):
        if not self.undo_stack:
            return
        self.redo_stack.append(self.snapshot())
        before = self.proj.snapshot()
        self.restore(self.undo_stack.pop())
        self.dirty |= before != self.proj.snapshot()
        self.sel = None; self.changed()

    def redo(self):
        if not self.redo_stack:
            return
        self.undo_stack.append(self.snapshot())
        before = self.proj.snapshot()
        self.restore(self.redo_stack.pop())
        self.dirty |= before != self.proj.snapshot()
        self.sel = None; self.changed()

    # ================================================================= lists / route ===============
    def refresh_lists(self):
        self.node_list.delete(0, 'end'); self._node_ids = []
        for n in self.proj.nodes():
            th = '' if n.get('th_deg') is None else f'  {n["th_deg"]:.0f}°'
            room = self.map.room_at(n['x'], n['y']) or '-'
            self.node_list.insert('end', f'{"⌂ " if n["id"] == 0 else "● "}{n["name"]}  ({n["x"]:.2f}, {n["y"]:.2f}){th}  {room}')
            self._node_ids.append(n['id'])
        self.path_list.delete(0, 'end'); self._path_ids = []
        for p in self.proj.paths:
            pts = self.proj.path_points(p)
            bad = any(not self.map.segment_ok(a, b) for a, b in zip(pts, pts[1:]))
            self.path_list.insert('end', f'{"✗ " if bad else ""}{self.proj.path_label(p)}  {nm.polyline_length(pts):.1f} m')
            if bad:
                self.path_list.itemconfig('end', foreground=COL['bad'])
            self._path_ids.append(p['id'])
        self.guide_list.delete(0, 'end'); self._guide_ids = []
        for d in self.guides.doors:
            here = [self.map.room_at((d['x1'] + d['x2']) / 2 + k * d['nx'], (d['y1'] + d['y2']) / 2 + k * d['ny']) or '-'
                    for k in (0.4, -0.4)]
            self.guide_list.insert('end', f'{"✓" if d["use"] else "   "} D{d["id"]}  {d["name"] or "door"}  {here[0]} / {here[1]}  '
                                          f'stop {d["stop"] * 100:.0f} cm' + (f'  opener: {d["opener"]}' if d['opener'] else '')
                                          + ('  NEW' if d['id'] in self.new_doors else ''))
            self.guide_list.itemconfig('end', foreground=COL['door'] if d['use'] else '#9e9e9e')
            self._guide_ids.append(('door', d['id']))
        kinds = dict(wall='wall', furniture='furniture', custom='drawn')
        for g in sorted(self.guides.items, key=lambda g: (not g['use'], g['id'])):
            L = math.hypot(g['x2'] - g['x1'], g['y2'] - g['y1'])
            room = self.map.room_at((g['x1'] + g['x2']) / 2 + g['nx'] * 0.3, (g['y1'] + g['y2']) / 2 + g['ny'] * 0.3)
            new = '  NEW' if g['id'] in self.new_guides else ''
            self.guide_list.insert('end', f'{"✓" if g["use"] else "   "} {g["id"]:3d}  {kinds.get(g["kind"], g["kind"])} '
                                          f'{L:.1f} m  {room or "-"}{new}')
            if not g['use']:
                self.guide_list.itemconfig('end', foreground='#9e9e9e' if g.get('blocked') else '#ef6c00')
            self._guide_ids.append(('guide', g['id']))
        on = sum(1 for g in self.guides.items if g['use'])
        self.guide_info.config(text=f'{on} of {len(self.guides.items)} walls switched on (the robot holds {nm.MAX_GUIDES}), '
                                    f'{len(self.guides.used_doors())} of {len(self.guides.doors)} doors. '
                                    'Double-click or Space: on / off. Teal = on, orange = off, brown = door.')
        names = [n['name'] for n in self.proj.nodes()]
        self.route_from['values'] = names; self.route_to['values'] = names
        self.sync_list_selection()
        self.update_check()

    def sync_list_selection(self):
        self.node_list.selection_clear(0, 'end'); self.path_list.selection_clear(0, 'end')
        self.guide_list.selection_clear(0, 'end')
        if not self.sel:
            return
        if self.sel in getattr(self, '_guide_ids', []):
            i = self._guide_ids.index(self.sel); self.guide_list.selection_set(i); self.guide_list.see(i)
            return
        if self.sel[0] == 'node' and self.sel[1] in getattr(self, '_node_ids', []):
            i = self._node_ids.index(self.sel[1]); self.node_list.selection_set(i); self.node_list.see(i)
        elif self.sel[0] in ('path', 'vertex') and self.sel[1] in getattr(self, '_path_ids', []):
            i = self._path_ids.index(self.sel[1]); self.path_list.selection_set(i); self.path_list.see(i)

    def list_select_node(self, e):
        s = self.node_list.curselection()
        if s:
            self.sel = ('node', self._node_ids[s[0]]); self.path_list.selection_clear(0, 'end'); self.redraw()

    def list_select_guide(self, e):
        s = self.guide_list.curselection()
        if s:
            self.sel = self._guide_ids[s[0]]; self.node_list.selection_clear(0, 'end'); self.path_list.selection_clear(0, 'end')
            g = self.selected_door() or self.selected_guide()
            if not self.show_guides.get():
                self.show_guides.set(True)
            if not g['use']:
                self.show_guides_off.set(True)
            self.show_point((g['x1'] + g['x2']) / 2, (g['y1'] + g['y2']) / 2)
            self.report_selected()

    def show_point(self, x, y):
        """Pan so that (x, y) is in view (it stays where it is if it already is)."""
        W, H = self.canvas.winfo_width(), self.canvas.winfo_height()
        sx, sy = self.w2s(x, y)
        if not (0.1 * W < sx < 0.9 * W and 0.1 * H < sy < 0.9 * H):
            self._fitted = False
            self.vx = x - W / 2 / self.s; self.vy = y + H / 2 / self.s
        self.redraw()

    def list_select_path(self, e):
        s = self.path_list.curselection()
        if s:
            self.sel = ('path', self._path_ids[s[0]]); self.node_list.selection_clear(0, 'end'); self.redraw()
            self.report_path(self.get_path(self.sel[1]))

    def update_check(self):
        t = self.check_text; t.config(state='normal'); t.delete('1.0', 'end')
        msgs = self.proj.check(self.map)
        if not msgs:
            t.insert('end', '✓ Ready to export.\n', 'ok')
        for lvl, m in msgs:
            t.insert('end', ('✗ ' if lvl == 'error' else '! ') + m + '\n', lvl)
        n = len(self.proj.nodes()); e = len(self.proj.paths)
        ng = sum(1 for g in self.guides.items if g['use'])
        t.insert('end', f'{n}/{nm.MAX_NODES} locations, {e}/{nm.MAX_EDGES} paths, {ng}/{nm.MAX_GUIDES} guide walls, '
                        f'{len(self.guides.used_doors())}/{nm.MAX_DOORS} doors',
                 'ok' if not msgs else None)
        if not ng:
            t.insert('end', '\n! No guide walls: the robot drives on odometry alone.', 'warn')
        t.config(state='disabled')

    def show_route(self):
        names = {n['name']: n['id'] for n in self.proj.nodes()}
        a, b = names.get(self.route_from.get()), names.get(self.route_to.get())
        if a is None or b is None or a == b:
            self.route_info.config(text='Choose two different locations.'); return
        r = self.proj.route(a, b)
        if r is None:
            self.route_pts = None
            self.route_info.config(text='No route: these locations are not connected by paths.')
        else:
            self.route_pts = r[1]
            n50 = int(r[0] / 0.05) + 1
            warn = '  – too long for the robot!' if r[0] > nm.MAX_ROUTE_M else ''
            self.route_info.config(text=f'{r[0]:.2f} m, about {n50} breadcrumbs{warn}')
        self.redraw()

    def clear_route(self):
        self.route_pts = None; self.route_info.config(text=''); self.redraw()

    # ================================================================= guide walls =================
    def draw_guides(self):
        if not self.show_guides.get():
            return
        c = self.canvas
        for g in self.guides.items:
            sel = self.sel == ('guide', g['id'])
            if not g['use'] and not self.show_guides_off.get() and not sel:
                continue
            a, b = self.w2s(g['x1'], g['y1']), self.w2s(g['x2'], g['y2'])
            if sel:
                c.create_line(*a, *b, fill='#ffeb3b', width=12, capstyle='round')
            elif g['id'] in self.new_guides:
                c.create_line(*a, *b, fill=COL['guide_new'], width=9, capstyle='round')
            if g['use']:
                col, width, dash = COL['guide_on'], 4, None
            else:
                col, width, dash = COL['guide_blocked' if g.get('blocked') else 'guide_off'], 2, (5, 3)
            c.create_line(*a, *b, fill=col, width=width, dash=dash)
            # room side and number: for the switched-off ones (many, often close together) only when zoomed in far
            if sel or self.s > (25 if g['use'] else 110):
                mx, my = (g['x1'] + g['x2']) / 2, (g['y1'] + g['y2']) / 2
                L = max(0.12, 14 / self.s)
                c.create_line(*self.w2s(mx, my), *self.w2s(mx + g['nx'] * L, my + g['ny'] * L), fill=col, width=2,
                              arrow='last', arrowshape=(6, 7, 3))
                tx, ty = self.w2s(mx + g['nx'] * L * 1.8, my + g['ny'] * L * 1.8)
                c.create_text(tx, ty, text=str(g['id']), fill=col, font=('TkDefaultFont', 8, 'bold'))
        g = self.selected_guide()
        if g:                                                 # handles to drag, above all walls
            for k in ('1', '2'):
                sx, sy = self.w2s(g['x' + k], g['y' + k])
                c.create_oval(sx - 6, sy - 6, sx + 6, sy + 6, fill='white', outline=COL['path_sel'], width=2)

    # ---- doors ----
    def draw_doors(self):
        """The closed leaf, the swing (thin) and, for the selected one, where the robot waits on both sides."""
        if not self.show_guides.get():
            return
        c = self.canvas
        for d in self.guides.doors:
            sel = self.sel == ('door', d['id'])
            if not d['use'] and not self.show_guides_off.get() and not sel:
                continue
            col = COL['door' if d['use'] else 'door_off']
            hinge, shut = (d['x1'], d['y1']), (d['x2'], d['y2'])
            L = math.dist(hinge, shut)
            a, b = self.w2s(*hinge), self.w2s(*shut)
            if sel:
                c.create_line(*a, *b, fill='#ffeb3b', width=14, capstyle='round')
            elif d['id'] in self.new_doors:
                c.create_line(*a, *b, fill=COL['guide_new'], width=11, capstyle='round')
            c.create_line(*a, *b, fill=col, width=6 if d['use'] else 3, dash=None if d['use'] else (5, 3))
            swing = []
            for i in range(13):
                t = math.pi / 2 * i / 12
                swing += self.w2s(*(h + math.cos(t) * (s - h) + math.sin(t) * L * n
                                    for h, s, n in zip(hinge, shut, (d['nx'], d['ny']))))
            c.create_line(*swing, *a, fill=col, width=1)
            if sel or self.s > 25:
                tx, ty = self.w2s((hinge[0] + shut[0]) / 2 + d['nx'] * 0.3, (hinge[1] + shut[1]) / 2 + d['ny'] * 0.3)
                c.create_text(tx, ty, text=f'D{d["id"]}', fill=col, font=('TkDefaultFont', 8, 'bold'))
            if sel and d['use']:
                for off in (d['stop'], -nm.DOOR_LEAF_M - d['stop']):
                    c.create_line(*self.w2s(hinge[0] + d['nx'] * off, hinge[1] + d['ny'] * off),
                                  *self.w2s(shut[0] + d['nx'] * off, shut[1] + d['ny'] * off), fill=col, width=2, dash=(3, 3))

    def hit_door(self, X, Y):
        """Id of the nearest shown door within the snap distance, or None."""
        if not self.show_guides.get():
            return None
        near = [(_seg_dist((X, Y), self.w2s(d['x1'], d['y1']), self.w2s(d['x2'], d['y2'])), d['id'])
                for d in self.guides.doors if d['use'] or self.show_guides_off.get()]
        best = min(near, default=(math.inf, None))
        return best[1] if best[0] <= SNAP_PX * 0.7 else None

    def hit_surface(self, X, Y):
        """The door or guide wall there as a selection, ('door', id) or ('guide', id), or None."""
        d = self.hit_door(X, Y)
        if d is not None:
            return 'door', d
        g = self.hit_guide(X, Y)
        return None if g is None else ('guide', g)

    def selected_door(self):
        return self.guides.door(self.sel[1]) if self.sel and self.sel[0] == 'door' else None

    def report_selected(self):
        d = self.selected_door()
        if d is None:
            if self.selected_guide():
                self.report_guide(self.sel[1])
            return
        opener = f', opener "{d["opener"]}"' if d['opener'] else ''
        name = f' "{d["name"]}"' if d['name'] else ''
        self.set_status(f'Door D{d["id"]}{name}: {"ON" if d["use"] else "off"}, the robot waits {d["stop"] * 100:.0f} cm in front of '
                        f'it while it is closed{opener}. Double-click or Space: on / off. Right-click: settings.')

    def door_stop_dialog(self):
        d = self.selected_door()
        lo, hi = (v * 100 for v in nm.DOOR_STOP_RANGE_M)
        v = simpledialog.askfloat(f'Door D{d["id"]}', 'Stop distance in front of the closed door, in cm\n'
                                  f'({lo:.0f} to {hi:.0f}; a door that swings towards the robot needs its width and some room):',
                                  initialvalue=round(d['stop'] * 100), minvalue=lo, maxvalue=hi, parent=self.root)
        if v is not None:
            self.push_undo(guides=True); d['stop'] = round(v / 100, 3)
            self.changed(); self.report_selected()

    def door_name_dialog(self):
        self.door_text_dialog('name', 'What the robot calls this door when it asks somebody to open it, e.g. "IoT lab":\n'
                              '"Please open the IoT lab door."\nEmpty = it names the room behind the door.')

    def door_opener_dialog(self):
        self.door_text_dialog('opener', 'Name of the device in the hub\'s skills.yaml that opens this door, '
                              'empty = none.\nThe robot opens the door with it (command "open") when it waits there.')

    def door_text_dialog(self, key, question):
        d = self.selected_door()
        v = simpledialog.askstring(f'Door D{d["id"]}', question, initialvalue=d[key], parent=self.root)
        if v is None:
            return
        v = ' '.join(v.replace('|', ' ').split())
        if len(v.encode('utf-8')) > nm.MAX_OPENER_BYTES:
            messagebox.showwarning(f'Door D{d["id"]}', f'Use at most {nm.MAX_OPENER_BYTES} bytes.', parent=self.root); return
        self.push_undo(guides=True); d[key] = v
        self.changed(); self.report_selected()

    def hit_guide_end(self, X, Y):
        """1 or 2 if (X, Y) is on that end point of the selected guide wall, else None."""
        g = self.selected_guide()
        if g is None or not self.show_guides.get():
            return None
        d1, d2 = (math.hypot(sx - X, sy - Y) for sx, sy in (self.w2s(g['x1'], g['y1']), self.w2s(g['x2'], g['y2'])))
        if min(d1, d2) > GUIDE_END_PX:
            return None
        return 1 if d1 < d2 else 2

    def drag_guide_end(self, d, e):
        """Moves an end point of the selected guide wall; near the wall's own line it slides along it."""
        g = self.selected_guide()
        if g is None or not d['moved'] and math.hypot(e.x - d['x'], e.y - d['y']) < 4:
            return
        (ax, ay), (bx, by) = (d['p2'], d['p1']) if d['end'] == 1 else (d['p1'], d['p2'])    # a stays, b moves
        x, y = bx + (e.x - d['x']) / self.s, by - (e.y - d['y']) / self.s
        L = math.hypot(bx - ax, by - ay)
        ux, uy = (bx - ax) / L, (by - ay) / L
        if abs((y - ay) * ux - (x - ax) * uy) * self.s <= GUIDE_ALONG_PX:
            t = (x - ax) * ux + (y - ay) * uy
            x, y = ax + ux * t, ay + uy * t
        if not d['moved']:
            self.push_undo(guides=True); d['moved'] = True
        if self.guides.move_end(g['id'], d['end'], x, y, MIN_GUIDE_DRAW_M):
            self.set_status(f'Guide wall {g["id"]}: {math.hypot(g["x2"] - g["x1"], g["y2"] - g["y1"]):.2f} m, '
                            f'end point at x {x:.2f} m, y {y:.2f} m')
        else:
            self.set_status(f'A guide wall must be at least {MIN_GUIDE_DRAW_M * 100:.0f} cm long.')
        self.redraw(fast=True)

    def hit_guide(self, X, Y):
        """Id of the nearest shown guide wall within the snap distance, or None."""
        if not self.show_guides.get():
            return None
        best = None
        for g in self.guides.items:
            if not g['use'] and not self.show_guides_off.get():
                continue
            d = _seg_dist((X, Y), self.w2s(g['x1'], g['y1']), self.w2s(g['x2'], g['y2']))
            if d <= SNAP_PX * 0.7 and (best is None or d < best[0]):
                best = (d, g['id'])
        return None if best is None else best[1]

    def guide_side(self, p, q):
        """Unit normal of the face p-q pointing to the side with more drivable floor in front of it."""
        L = math.hypot(q[0] - p[0], q[1] - p[1]) or 1.0
        nx, ny = -(q[1] - p[1]) / L, (q[0] - p[0]) / L
        score = 0
        for i in range(11):
            t = i / 10
            x, y = p[0] + (q[0] - p[0]) * t, p[1] + (q[1] - p[1]) * t
            for e in (0.2, 0.35, 0.5, 0.7):
                score += self.map.is_drivable(x + nx * e, y + ny * e) - self.map.is_drivable(x - nx * e, y - ny * e)
        return (nx, ny) if score >= 0 else (-nx, -ny)

    def selected_guide(self):
        if self.sel and self.sel[0] == 'guide':
            return self.guides.get(self.sel[1])
        return None

    def report_guide(self, gid):
        g = self.guides.get(gid)
        if g is None:
            return
        L = math.hypot(g['x2'] - g['x1'], g['y2'] - g['y1'])
        kind = dict(wall='wall from the plan', furniture='furniture face from the plan', custom='drawn by hand')
        if g.get('from'):
            kind['custom'] = 'wall from the plan, moved by hand'
        hidden = '; partly hidden behind furniture' if g.get('blocked') else ''
        self.set_status(f'Guide wall {g["id"]}: {kind.get(g["kind"], g["kind"])}, {L:.2f} m{hidden}, '
                        f'{"ON" if g["use"] else "off"}. Double-click or Space: on / off.')

    def toggle_guide(self, gid=None):
        d = self.selected_door()
        if gid is None and d:
            self.push_undo(guides=True)
            d['use'] = not d['use']
            self.changed(); self.report_selected(); return
        g = self.guides.get(gid) if gid is not None else self.selected_guide()
        if g is None:
            self.set_status('Select a guide wall first (click it on the map or in the list).')
            return
        self.push_undo(guides=True)
        g['use'] = not g['use']
        self.sel = ('guide', g['id'])
        self.changed(); self.report_guide(g['id'])

    def flip_guide(self):
        g = self.selected_guide()
        if g is None:
            return
        self.push_undo(guides=True)
        g['nx'], g['ny'] = -g['nx'], -g['ny']
        self.changed()

    def refresh_guides(self, forget=False):
        """
        Suggests the guide walls again if the floor plan or the map changed since the last suggestion
        (or `forget`: then the choices made are dropped too). Returns a note for the status line, or None.
        """
        stamp = nm.plan_stamp()
        if not forget and self.guides.items and self.guides.plan == stamp:
            return None
        try:
            suggested, doors = gr.suggest(), gr.suggest_doors()
        except (Exception, SystemExit) as ex:
            messagebox.showerror('Guide walls', f'Cannot suggest guide walls:\n{ex}', parent=self.root)
            return None
        first = not self.guides.items or forget
        if forget:
            self.guides.items = [g for g in self.guides.items if g['kind'] == 'custom']
            self.guides.doors = []
        info = self.guides.merge(suggested, stamp)
        dinfo = self.guides.merge_doors(doors)
        if not first and not any(i[k] for i in (info, dinfo) for k in ('new', 'gone')) and not self.guides_dirty:
            self.guides.save()                    # the same faces: only the name of the plan changes in the file
            return None
        self.guides_dirty = True
        on = sum(1 for g in self.guides.items if g['use'])
        if first:
            self.new_guides = set(); self.new_doors = set()
            return (f'Guide walls suggested from the floor plan: {len(suggested)} faces, {on} switched on '
                    f'(walls in view of the drivable area), and {len(doors)} doors. Check them, then save.')
        self.new_guides = set(info['new_ids']); self.new_doors = set(dinfo['new_ids'])
        return (f'Guide walls suggested again. {info["kept"]} kept as they were, '
                f'{info["new"]} new (marked in the list and on the map), {info["gone"]} no longer in the plan. '
                f'Doors: {dinfo["kept"]} kept, {dinfo["new"]} new, {dinfo["gone"]} gone.')

    def reset_guides(self):
        if not messagebox.askyesno('Guide walls', 'Suggest the guide walls and doors again from the floor plan and forget '
                                   'which ones were switched on or off, the stop distances and the door openers?\n\nWalls drawn or moved by hand are kept. '
                                   'Undo brings the old choice back.', parent=self.root):
            return
        self.push_undo(guides=True)
        note = self.refresh_guides(forget=True)
        self.sel = None; self.changed()
        if note:
            self.set_status(note)

    # ================================================================= floor plan changed ==========
    def on_focus(self, e):
        """Back from Inkscape: offer to make the map again if floorplan.svg was saved meanwhile."""
        if e.widget is not self.root or self._busy:
            return
        m = _mtime(nm.PLAN_SVG)
        if m == self._svg_mtime:
            return
        self._svg_mtime = m
        if nm.map_is_stale() and messagebox.askyesno(
                'Floor plan changed', 'floorplan.svg has been saved since the map was made.\n\n'
                'Make the map again now (about 10 seconds)?', parent=self.root):
            self.rebuild_map()

    def rebuild_map(self):
        def done(out):
            self._svg_mtime = _mtime(nm.PLAN_SVG)
            self.map = nm.NavMap()
            self._bg_cache.clear()
            self.test = None
            note = self.refresh_guides()
            self.sel = None
            self.changed()
            if self.show_rec.get():
                self.rec_img = None; self.recordings_toggled()
            bad = [m for lvl, m in self.proj.check(self.map) if 'drivable' in m]
            text = 'The map was made again from floorplan.svg.'
            if note:
                text += '\n\n' + note
            if bad:
                text += '\n\nSee "Check" on the right: ' + str(len(bad)) + ' place(s) no longer on the drivable area.'
            messagebox.showinfo('Map', text, parent=self.root)
            self.set_status(note or 'Map made again.')
        self.run_bg('Making the map from floorplan.svg', _rebuild_map, done)

    # ================================================================= recordings ===================
    def run_bg(self, what, fn, done):
        """Runs fn() in a thread (the window stays usable) and then done(result) in the Tk thread."""
        if self._busy:
            self.set_status(f'Still busy: {self._busy}…'); return
        self._busy = what
        self.set_status(what + '…')
        self.root.config(cursor='watch')
        q = queue.Queue()

        def work():
            try:
                q.put((True, fn()))
            except BaseException as ex:                      # SystemExit from the map scripts, too
                q.put((False, ex))
        threading.Thread(target=work, daemon=True).start()

        def poll():
            try:
                ok, val = q.get_nowait()
            except queue.Empty:
                self.root.after(100, poll); return
            self._busy = None
            self.root.config(cursor='')
            if ok:
                done(val)
            else:
                self.set_status(f'{what}: failed.')
                messagebox.showerror(what, str(val) or type(val).__name__, parent=self.root)
        self.root.after(100, poll)

    def recording_files(self):
        return sorted(glob.glob(os.path.join(so.REC_DIR, '*.jsonl')))

    def recordings_changed(self):
        self.rec_img = None
        if self.test is not None:
            self.test = None
        if self.show_rec.get():
            self.recordings_toggled()
        else:
            self.redraw()

    def recordings_toggled(self):
        """Shows what the robot's distance sensor saw (all recordings in recordings/) on the map."""
        if not self.show_rec.get():
            self.redraw(); return
        files = self.recording_files()
        key = (tuple((f, _mtime(f)) for f in files), self.rec_force.get(), _mtime(so.NAV_FILE))
        if self.rec_img is not None and self.rec_img[1] == key:
            self.redraw(); return
        if not files:
            self.show_rec.set(False)
            messagebox.showinfo('Recordings', 'There are no sensor recordings yet (recordings/*.jsonl).\n\n'
                                'Make one in the Robot tab of the AI hub: "Start recording", drive, "Stop".',
                                parent=self.root)
            return
        force = self.rec_force.get()

        def work():
            ov, skipped = so.combine(files, force=force)
            unknown, through, _, _ = ov.differences(so.TOLERANCE_M)
            return ov.render(unknown, through), ov.used, skipped

        def done(res):
            img, used, skipped = res
            if img.size != (self.map.W, self.map.H):
                messagebox.showerror('Recordings', 'The recordings picture does not fit the map: make the map again.',
                                     parent=self.root); return
            self.rec_img = (img, key)
            self.redraw()
            self.set_status(self.recordings_note(len(used), skipped) +
                            '  Red: seen at wall height, orange: low objects, magenta: not in the plan, '
                            'blue: seen through something drawn, grey: way of the robot.')
        self.run_bg('Reading the sensor recordings', work, done)

    def recordings_note(self, used, skipped):
        other = sum(1 for s in skipped if 'another map' in s['why'])
        text = f'{used} recording(s) shown.'
        if other:
            text += (f' {other} made with another map left out (the homebase may have moved since; '
                     'View menu: "also those made with another map").')
        if len(skipped) > other:
            text += f' {len(skipped) - other} unreadable.'
        return text

    def test_guides(self):
        """Replays the recordings with the guide walls switched on now: does the position get better?"""
        files = self.recording_files()
        if not files:
            messagebox.showinfo('Test with recordings', 'There are no sensor recordings yet (recordings/*.jsonl).\n\n'
                                'Make one in the Robot tab of the AI hub: "Start recording", drive along some '
                                'walls, "Stop". Then test here.', parent=self.root)
            return
        items = [dict(g) for g in self.guides.items] + nm.door_faces(self.guides.doors)
        if not any(g['use'] for g in items):
            messagebox.showinfo('Test with recordings', 'Switch some guide walls on first.', parent=self.root)
            return
        force = self.rec_force.get()

        def done(res):
            results, stats, skipped = res
            self.test = dict(results=results, stats=stats, skipped=skipped)
            self.redraw()
            self.show_test_report()
        self.run_bg('Testing the guide walls with the recordings', lambda: gr.replay_all(files, items, force), done)

    def show_test_report(self):
        t = self.test
        lines = []
        for s in t['stats']:
            upd = max(1, s['updates'])
            lines.append(f'{s["file"]}: {s["driven_m"]} m driven')
            lines.append(f'   position corrected {s["applied"]} times ({100 * s["applied"] / upd:.0f} % of the checks), '
                         f'longest stretch without a guide wall {s["longest_without_match_m"]} m')
            if s.get('side_frames'):
                lines.append(f'   side sensors: {s["side_applied"]} of these corrections ({s["side_heading"]} of the heading) '
                             f'from {s["side_lines"]} wall lines')
            fr, fc = s.get('fit_raw'), s.get('fit_corrected')
            if fr and fr.get('points') and fc and fc.get('points'):
                lines.append(f'   sensor points on the guide walls: {fr["median_m"] * 100:.1f} cm off without, '
                             f'{fc["median_m"] * 100:.1f} cm with the correction')
            fcor = s['final_correction']
            lines.append(f'   correction at the end: {math.hypot(fcor["dx_m"], fcor["dy_m"]) * 100:.0f} cm, '
                         f'{fcor["dth_deg"]:+.1f}°')
        if not t['stats']:
            lines.append('No recording could be used.')
        note = self.recordings_note(len(t['stats']), t['skipped'])
        messagebox.showinfo('Test with recordings', 'Grey: the way the robot measured. Green: corrected with the guide '
                            'walls. Magenta: sensor points that were matched to a guide wall.',
                            detail='\n'.join(lines) + '\n\n' + note + '\n\nFewer centimetres "with the correction" '
                            'is better. Long stretches without a guide wall: switch more walls on there, or draw '
                            'guide walls along fixed furniture.', parent=self.root)
        self.set_status(note + ' View menu: "Clear the test result".')

    def draw_test(self):
        if not self.test:
            return
        c = self.canvas
        for r in self.test['results']:
            for key, col, width, dash in (('raw', COL['test_raw'], 2, (4, 3)), ('corr', COL['test_corr'], 3, None)):
                T = r[key][::3]
                if len(T) > 1:
                    c.create_line(*[v for X, Y, _ in T for v in self.w2s(X, Y)], fill=col, width=width, dash=dash)
            P = r['matched']
            step = max(1, len(P) // 3000)
            for X, Y in P[::step]:
                sx, sy = self.w2s(X, Y)
                c.create_rectangle(sx - 2, sy - 2, sx + 2, sy + 2, outline='#006064', fill=COL['test_match'])

    def clear_test(self):
        self.test = None; self.redraw()

    # ================================================================= files =======================
    def confirm_discard(self):
        if not self.dirty:
            return True
        r = messagebox.askyesnocancel('Unsaved changes', 'Save the changes first?', parent=self.root)
        if r is None:
            return False
        return self.save() if r else True

    def new_file(self):
        if not self.confirm_discard():
            return
        self.proj = nm.Project(); self.proj.guide_set = self.guides
        self.undo_stack.clear(); self.redo_stack.clear()
        self.dirty = False; self.sel = None; self.route_pts = None
        self.changed()

    def open_dialog(self):
        if not self.confirm_discard():
            return
        fn = filedialog.askopenfilename(parent=self.root, initialdir=HERE, title='Open navigation project',
                                        filetypes=[('Navigation project', '*.json'), ('All files', '*')])
        if fn:
            self.open_file(fn)

    def open_file(self, fn):
        try:
            self.proj = nm.Project.load(fn)
        except Exception as ex:
            messagebox.showerror('Open', f'Cannot open {fn}:\n{ex}', parent=self.root); return
        self.proj.guide_set = self.guides
        self.undo_stack.clear(); self.redo_stack.clear()
        self.dirty = False; self.sel = None; self.route_pts = None
        self.changed()

    def save(self):
        """Saves the project and the guide walls (guides.json)."""
        saved = []
        if self.guides_dirty:
            self.save_guides(); saved.append(os.path.basename(self.guides.path))
        if self.dirty or self.proj.path:
            if not self.proj.path:
                return self.save_as()
            self.proj.save(self.proj.path)
            self.dirty = False; saved.append(self.proj.path)
        self.update_title()
        self.set_status('Saved ' + ', '.join(saved) if saved else 'Nothing to save.')
        return True

    def save_guides(self):
        self.guides.save()
        self.guides_dirty = False; self.new_guides.clear(); self.new_doors.clear()
        self.update_title()

    def save_as(self):
        fn = filedialog.asksaveasfilename(parent=self.root, initialdir=HERE, initialfile='nav_project.json',
                                          defaultextension='.json', title='Save navigation project',
                                          filetypes=[('Navigation project', '*.json')])
        if not fn:
            return False
        self.proj.path = fn
        return self.save()

    def export(self, ask=False):
        out = DEFAULT_EXPORT
        if ask:
            out = filedialog.askdirectory(parent=self.root, initialdir=HERE, title='Export folder')
            if not out:
                return
        try:
            files = self.proj.export_robot(self.map, out)
        except ValueError as ex:
            messagebox.showerror('Export', f'Fix these problems first:\n\n{ex}', parent=self.root); return
        if self.guides_dirty:                     # the exported guide walls and guides.json stay the same
            self.save_guides()
        warns = [m for lvl, m in self.proj.check(self.map) if lvl == 'warn']
        folder = os.path.dirname(files[0]) if files else out
        shown = so.gm.show_path(folder)
        detail = '\n'.join(f'{os.path.basename(f)}  ({os.path.getsize(f):,} bytes)' for f in files)
        n_guides = len(self.guides.used())
        detail += (f'\n\n{n_guides} guide walls' if n_guides else
                   '\n\nNo guide walls: the robot drives on odometry alone.')
        n_doors = len(self.guides.used_doors())
        if n_doors:
            detail += f'\n{n_doors} doors (the robot needs firmware v0.8 for this map)'
        detail += f'\n\nFolder: {shown}'
        if warns:
            detail += '\n\nWarnings:\n' + '\n'.join(warns)
        messagebox.showinfo('Export for robot', f'Exported {len(files)} files', detail=detail,
                            parent=self.root)

    def quit(self):
        if self.guides_dirty and not self.dirty:
            r = messagebox.askyesnocancel('Unsaved changes', 'Save the guide walls first?', parent=self.root)
            if r is None:
                return
            if r:
                self.save_guides()
        if self.confirm_discard():
            self.root.destroy()


def _mtime(path):
    try:
        return os.path.getmtime(path)
    except OSError:
        return None


def _rebuild_map(map_dir=nm.MAP_DIR):
    """Runs generate_map.py with the robot radius, grid size and furniture setting of the present map."""
    args = [sys.executable, os.path.join(HERE, 'generate_map.py')]
    try:
        with open(os.path.join(map_dir, 'map.json'), encoding='utf-8') as f:
            meta = json.load(f)
        args += ['--robot-radius', str(meta.get('robot_radius_m', 0.15)),
                 '--resolution', str(meta['grid']['resolution_m'])]
        if meta.get('furniture_is_obstacle') is False:
            args.append('--no-furniture')
    except (OSError, ValueError, KeyError):
        pass
    r = subprocess.run(args, cwd=HERE, capture_output=True, text=True)
    if r.returncode:
        raise RuntimeError('generate_map.py failed:\n' + (r.stderr or r.stdout).strip()[-1500:])
    return r.stdout


def _cm(metres):
    return f'{metres * 100:.0f} cm'


def _seg_dist(p, a, b):
    ax, ay = a; bx, by = b; px, py = p
    dx, dy = bx - ax, by - ay
    L2 = dx * dx + dy * dy
    t = 0 if L2 == 0 else max(0, min(1, ((px - ax) * dx + (py - ay) * dy) / L2))
    return math.hypot(px - ax - t * dx, py - ay - t * dy)


def main():
    root = tk.Tk()
    Editor(root, sys.argv[1] if len(sys.argv) > 1 else None)
    root.mainloop()


if __name__ == '__main__':
    main()
