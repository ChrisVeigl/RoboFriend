#!/usr/bin/env python3
"""
Navigation editor: set the robot's homebase, named locations (waypoints) and the paths between them
on the floor-plan map, then export the result for the robot.

    python3 nav_editor.py [project.json]

Needs Python 3 with Tkinter, numpy and Pillow, and the map files from generate_map.py (map/).
Project files hold map coordinates (metres).  "Export for robot" writes nav/nav.txt and nav/grid.bin
in the homebase frame (millimetres) - see README.md, section "Navigation editor".
"""
import math, os, sys
import tkinter as tk
from tkinter import ttk, messagebox, simpledialog, filedialog
from PIL import Image

import nav_model as nm

HERE = os.path.dirname(os.path.abspath(__file__))
DEFAULT_PROJECT = os.path.join(HERE, 'nav_project.json')
DEFAULT_EXPORT = os.path.join(HERE, 'nav')

TOOLS = [('select', 'Select / edit', 's'), ('home', 'Set homebase', 'h'), ('waypoint', 'Add location', 'w'),
         ('draw', 'Draw path', 'd'), ('auto', 'Auto path', 'a')]
HELP = {
    'select': 'Drag locations or path points. Double-click a path to add a point. Right-click for more. '
              'Drag empty space to pan, wheel to zoom.',
    'home': 'Press where the homebase is and drag in the direction the robot faces.',
    'waypoint': 'Press at the location, optionally drag to give a heading, then type a caption. '
                'Pressing an existing location switches to Select.',
    'draw': 'Click a start location, then points along the way, then the end location. '
            'Backspace = undo point, Esc = cancel. Dragging a location or clicking a path switches to Select.',
    'auto': 'Click a start location, then an end location: the path is planned on the drivable area. '
            'Dragging a location or clicking a path switches to Select.',
}
SNAP_PX = 14
COL = dict(path='#1565c0', path_sel='#ff6f00', bad='#e53935', node='#6a1b9a', home='#ef6c00',
           route='#00c853', text='#1a237e')


class Editor:
    def __init__(self, root, project_file=None):
        self.root = root
        self.map = nm.NavMap()
        self.radius = self.map.meta.get('robot_radius_m', 0.15)
        self.proj = nm.Project()
        self.undo_stack, self.redo_stack = [], []
        self.dirty = False
        self.tool = tk.StringVar(value='select')
        self.bg_mode = tk.StringVar(value='plan')
        self.show_grid = tk.BooleanVar(value=True)
        self.sel = None              # ('node', id) | ('path', id) | ('vertex', path_id, index)
        self.drag = None
        self.pending = None          # path being drawn: dict(a=node, via=[...])
        self.auto_start = None
        self.route_pts = None
        self.cursor = None
        self._bg_cache = {}
        self._redraw_job = None
        self._build_ui()
        self.root.update_idletasks()
        self.fit()
        if project_file and os.path.exists(project_file):
            self.open_file(project_file)
        elif project_file is None and os.path.exists(DEFAULT_PROJECT):
            self.open_file(DEFAULT_PROJECT)
        self.update_title()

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
        self.help = ttk.Label(r, foreground='#444', padding=(6, 0, 6, 3))
        self.help.pack(fill='x')

        main = ttk.PanedWindow(r, orient='horizontal'); main.pack(fill='both', expand=True)
        self.canvas = tk.Canvas(main, bg='#dddddd', highlightthickness=0, cursor='crosshair')
        side = ttk.Frame(main, padding=4)
        main.add(self.canvas, weight=4); main.add(side, weight=1)
        self.help.bind('<Configure>', lambda e: self.help.config(wraplength=max(200, e.width - 12)))

        lf = ttk.LabelFrame(side, text='Locations', padding=4); lf.pack(fill='both', expand=True)
        self.node_list = tk.Listbox(lf, height=5, exportselection=False)
        self.node_list.pack(fill='both', expand=True)
        self.node_list.bind('<<ListboxSelect>>', self.list_select_node)
        self.node_list.bind('<Double-Button-1>', lambda e: self.rename_node())
        bf = ttk.Frame(lf); bf.pack(fill='x')
        ttk.Button(bf, text='Rename', command=self.rename_node).pack(side='left')
        ttk.Button(bf, text='Position…', command=self.set_position_dialog).pack(side='left')
        ttk.Button(bf, text='Heading…', command=self.set_heading_dialog).pack(side='left')
        ttk.Button(bf, text='Delete', command=self.delete_selected).pack(side='left')

        lf = ttk.LabelFrame(side, text='Paths', padding=4); lf.pack(fill='both', expand=True)
        self.path_list = tk.Listbox(lf, height=5, exportselection=False)
        self.path_list.pack(fill='both', expand=True)
        self.path_list.bind('<<ListboxSelect>>', self.list_select_path)
        bf = ttk.Frame(lf); bf.pack(fill='x')
        ttk.Button(bf, text='Re-plan', command=self.replan_path).pack(side='left')
        ttk.Button(bf, text='Straighten', command=self.straighten_path).pack(side='left')
        ttk.Button(bf, text='Delete', command=self.delete_selected).pack(side='left')

        lf = ttk.LabelFrame(side, text='Test a route', padding=4); lf.pack(fill='x')
        self.route_from = ttk.Combobox(lf, state='readonly', width=11)
        self.route_to = ttk.Combobox(lf, state='readonly', width=11)
        self.route_from.grid(row=0, column=0, sticky='ew'); ttk.Label(lf, text='→').grid(row=0, column=1)
        self.route_to.grid(row=0, column=2, sticky='ew'); lf.columnconfigure(0, weight=1); lf.columnconfigure(2, weight=1)
        ttk.Button(lf, text='Show', command=self.show_route).grid(row=1, column=0, sticky='w')
        ttk.Button(lf, text='Clear', command=self.clear_route).grid(row=1, column=2, sticky='e')
        self.route_info = ttk.Label(lf, text=''); self.route_info.grid(row=2, column=0, columnspan=3)

        lf = ttk.LabelFrame(side, text='Check', padding=4); lf.pack(fill='x')
        self.check_text = tk.Text(lf, height=5, wrap='word', font='TkSmallCaptionFont', relief='flat', width=30,
                                  background=self.root.cget('background'))
        self.check_text.pack(fill='x')
        self.check_text.tag_config('error', foreground='#c62828')
        self.check_text.tag_config('warn', foreground='#e65100')
        self.check_text.tag_config('ok', foreground='#2e7d32')

        self.status = ttk.Label(r, text='', anchor='w', padding=(6, 2), relief='sunken')
        self.status.pack(fill='x', side='bottom')

        c = self.canvas
        c.bind('<Configure>', lambda e: self.redraw())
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
    def fit(self):
        W = max(100, self.canvas.winfo_width()); H = max(100, self.canvas.winfo_height())
        mw, mh = self.map.W * self.map.res, self.map.H * self.map.res
        self.s = min(W / mw, H / mh) * 0.97
        self.vx = mw / 2 - W / 2 / self.s
        self.vy = mh / 2 + H / 2 / self.s
        self.redraw()

    def w2s(self, x, y):
        return (x - self.vx) * self.s, (self.vy - y) * self.s

    def s2w(self, X, Y):
        return self.vx + X / self.s, self.vy - Y / self.s

    def zoom_at(self, X, Y, f):
        x, y = self.s2w(X, Y)
        self.s = min(800.0, max(5.0, self.s * f))
        self.vx = x - X / self.s; self.vy = y + Y / self.s
        self.redraw()

    def pan_start(self, e):
        self._pan = (e.x, e.y, self.vx, self.vy)

    def pan_move(self, e):
        x0, y0, vx, vy = self._pan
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
        self.draw_paths()
        if self.route_pts:
            c.create_line(*[v for p in self.route_pts for v in self.w2s(*p)], fill=COL['route'], width=6,
                          capstyle='round', joinstyle='round', stipple='gray50')
        self.draw_nodes()
        self.draw_pending()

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
        if self.drag and self.drag.get('kind') in ('home_new', 'wp_new'):
            d = self.drag
            sx, sy = self.w2s(*d['p'])
            col = COL['home'] if d['kind'] == 'home_new' else COL['node']
            c.create_oval(sx - 8, sy - 8, sx + 8, sy + 8, fill=col, outline='white', width=2)
            if d.get('q'):
                c.create_line(sx, sy, *self.w2s(*d['q']), fill=col, width=3, arrow='last')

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

    def push_undo(self):
        self.undo_stack.append(self.proj.snapshot())
        self.undo_stack = self.undo_stack[-100:]
        self.redo_stack.clear()
        self.dirty = True

    def changed(self):
        self.refresh_lists()
        self.redraw()
        self.update_title()

    def update_title(self):
        name = os.path.basename(self.proj.path) if self.proj.path else 'untitled'
        self.root.title(f'{"*" if self.dirty else ""}{name} – RoboFriend navigation editor')

    def set_status(self, text):
        self.status.config(text=text)

    def set_tool(self, key):
        self.tool.set(key); self.tool_changed()

    def tool_changed(self):
        self.pending = None; self.auto_start = None
        self.help.config(text=HELP[self.tool.get()])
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
        if self.pending:
            self.redraw(fast=True)

    def on_press(self, e):
        self.canvas.focus_set()
        x, y = self.s2w(e.x, e.y)
        t = self.tool.get()
        if t == 'select':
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
                    if hp:
                        self.sel = ('path', hp[0]); self.drag = None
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
        if not d:
            return
        x, y = self.s2w(e.x, e.y)
        if d['kind'] == 'pan':
            self.vx = d['vx'] - (e.x - d['x']) / self.s; self.vy = d['vy'] + (e.y - d['y']) / self.s
            self.redraw(fast=True); return
        if d['kind'] in ('home_new', 'wp_new'):
            d['q'] = (x, y); self.redraw(fast=True); return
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

    def on_double(self, e):
        # Tk sends only this event (not <ButtonPress-1>) for a quick second click: treat it as a normal
        # click unless it is a double-click on a path line in the select tool (= add a point)
        hp = self.hit_path(e.x, e.y)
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
        self.sel = None
        self.changed()

    def cancel(self):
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
        self.redo_stack.append(self.proj.snapshot())
        self.proj.restore(self.undo_stack.pop())
        self.sel = None; self.dirty = True; self.changed()

    def redo(self):
        if not self.redo_stack:
            return
        self.undo_stack.append(self.proj.snapshot())
        self.proj.restore(self.redo_stack.pop())
        self.sel = None; self.dirty = True; self.changed()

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
        names = [n['name'] for n in self.proj.nodes()]
        self.route_from['values'] = names; self.route_to['values'] = names
        self.sync_list_selection()
        self.update_check()

    def sync_list_selection(self):
        self.node_list.selection_clear(0, 'end'); self.path_list.selection_clear(0, 'end')
        if not self.sel:
            return
        if self.sel[0] == 'node' and self.sel[1] in getattr(self, '_node_ids', []):
            i = self._node_ids.index(self.sel[1]); self.node_list.selection_set(i); self.node_list.see(i)
        elif self.sel[0] in ('path', 'vertex') and self.sel[1] in getattr(self, '_path_ids', []):
            i = self._path_ids.index(self.sel[1]); self.path_list.selection_set(i); self.path_list.see(i)

    def list_select_node(self, e):
        s = self.node_list.curselection()
        if s:
            self.sel = ('node', self._node_ids[s[0]]); self.path_list.selection_clear(0, 'end'); self.redraw()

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
        t.insert('end', f'{n}/{nm.MAX_NODES} locations, {e}/{nm.MAX_EDGES} paths', 'ok' if not msgs else None)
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
        self.proj = nm.Project(); self.undo_stack.clear(); self.redo_stack.clear()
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
        self.undo_stack.clear(); self.redo_stack.clear()
        self.dirty = False; self.sel = None; self.route_pts = None
        self.changed()

    def save(self):
        if not self.proj.path:
            return self.save_as()
        self.proj.save(self.proj.path)
        self.dirty = False; self.update_title()
        self.set_status(f'Saved {self.proj.path}')
        return True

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
        warns = [m for lvl, m in self.proj.check(self.map) if lvl == 'warn']
        folder = os.path.dirname(files[0]) if files else out
        try:
            shown = os.path.relpath(folder, HERE)
            if shown.startswith('..'):
                shown = folder
        except ValueError:
            shown = folder
        detail = '\n'.join(f'{os.path.basename(f)}  ({os.path.getsize(f):,} bytes)' for f in files)
        detail += f'\n\nFolder: {shown}'
        if warns:
            detail += '\n\nWarnings:\n' + '\n'.join(warns)
        messagebox.showinfo('Export for robot', f'Exported {len(files)} files', detail=detail,
                            parent=self.root)

    def quit(self):
        if self.confirm_discard():
            self.root.destroy()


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
