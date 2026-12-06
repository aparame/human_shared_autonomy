#!/usr/bin/env python3
"""Grid GUI for the multi-block pick and place.

The calibrated workspace is split into a grid of cells. Click cells to place
the blocks (in order: red, green, blue, yellow), then click where the box
goes. "Check plan" runs the planner (in simulation, no hardware); "Run pick &
place" runs it on the robot. The blocks are picked in the order they are
listed (red first), each dropped into the box.

"Mark grid on table" drives the closed fingertips to the grid corners (or every
cell) and waits at each one until you press Enter / "Next" in this window, so
you can mark the spot on the table.

  python3 tools/scene_gui.py                      # robot IP from calibration.json
  python3 tools/scene_gui.py --pitch-x 0.2 --pitch-y 0.15 --box-yaw 90

Start it from a terminal in the repo: the robot programs print their progress
there. Don't run it while jog / pick_place / calibrate_workspace are connected.
"""
import argparse
import json
import math
import os
import queue
import re
import signal
import subprocess
import sys
import threading
import tkinter as tk
from pathlib import Path
from tkinter import filedialog, messagebox, ttk

REPO = Path(__file__).resolve().parent.parent
COLORS = ["red", "green", "blue", "yellow"]
FILL = {"red": "#d62728", "green": "#2ca02c", "blue": "#1f77b4", "yellow": "#e8c31c"}
ANSI = re.compile(r"\x1b\[[0-9;]*m")


def load_jsonc(path):
    """JSON with // comments (as the C++ side reads it)."""
    out, i, s, in_str = [], 0, Path(path).read_text(), False
    while i < len(s):
        c = s[i]
        if in_str:
            out.append(c)
            if c == "\\":
                out.append(s[i + 1])
                i += 1
            elif c == '"':
                in_str = False
        elif c == '"':
            in_str = True
            out.append(c)
        elif s.startswith("//", i):
            while i < len(s) and s[i] != "\n":
                i += 1
            continue
        elif s.startswith("/*", i):
            i = s.index("*/", i) + 2
            continue
        else:
            out.append(c)
        i += 1
    return json.loads("".join(out))


def lattice(lo, hi, pitch):
    """Points `pitch` apart, centred in [lo, hi]."""
    n = int(math.floor((hi - lo) / pitch + 1e-9)) + 1
    mid = 0.5 * (lo + hi)
    while n > 1:
        for step in (0.005, 0.001):  # tidy coordinates (5 mm, else 1 mm) unless that loses a cell
            c = round(mid / step) * step
            pts = [round(c + (k - 0.5 * (n - 1)) * pitch, 4) for k in range(n)]
            if pts[0] >= lo - 1e-9 and pts[-1] <= hi + 1e-9:
                return pts
        n -= 1
    return [round(mid, 4)]


class Geometry:
    def __init__(self, cal, cfg, pitch_x, pitch_y):
        ws = cal["workspace"]
        self.wmin, self.wmax = ws["min"][:2], ws["max"][:2]
        self.xs = lattice(self.wmin[0], self.wmax[0], pitch_x)
        self.ys = lattice(self.wmin[1], self.wmax[1], pitch_y)
        self.pitch = (pitch_x, pitch_y)
        # The box centre may also sit half-way between cells.
        b, g, x = cfg["block"], cfg["gripper"], cfg["box"]
        self.block = (b["size_x"], b["size_y"])
        # Same clearance rule as planMultiPickPlace: open fingers beside a neighbour / a box wall.
        along = 0.5 * (b["size_x"] + 2 * g["open_clearance"]) + g["finger_thickness"]
        self.gap = along + 0.5 * math.hypot(b["size_x"], b["size_y"]) + 0.005
        # Open fingers around a block, in the block frame (fingers along x): for the box wall check.
        self.fingers = (along, max(0.5 * b["size_y"], 0.5 * g.get("finger_width", 0.022)))
        self.box_margin = 0.005
        self.box_half = (0.5 * x["inner_x"] + x["wall_thickness"], 0.5 * x["inner_y"] + x["wall_thickness"])

    def cells(self):
        return [(x, y) for x in self.xs for y in self.ys]

    def in_workspace(self, x, y):
        return self.wmin[0] - 1e-6 <= x <= self.wmax[0] + 1e-6 and self.wmin[1] - 1e-6 <= y <= self.wmax[1] + 1e-6

    def half(self, yaw):
        """Box half-size along robot (x, y) for yaw 0 or 90 degrees."""
        return self.box_half if round(yaw) % 180 == 0 else self.box_half[::-1]

    def fingers_to_box(self, p, block_yaw, box, box_yaw):
        """Gap between the open fingers around a block at p and the box wall (as the planner computes it,
        for yaws in steps of 90 degrees)."""
        fx, fy = self.fingers if round(block_yaw) % 180 == 0 else self.fingers[::-1]
        hx, hy = self.half(box_yaw)
        gx, gy = abs(p[0] - box[0]) - hx - fx, abs(p[1] - box[1]) - hy - fy
        return math.hypot(gx, gy) if gx > 0 and gy > 0 else max(gx, gy)

    def dist_to_box(self, p, box, yaw=0.0):
        hx, hy = self.half(yaw)
        dx = max(abs(p[0] - box[0]) - hx, 0.0)
        dy = max(abs(p[1] - box[1]) - hy, 0.0)
        return math.hypot(dx, dy)


class App:
    def __init__(self, root, a):
        self.root, self.a = root, a
        self.cal = load_jsonc(a.calib)
        self.cfg = load_jsonc(a.config)
        self.geo = Geometry(self.cal, self.cfg, a.pitch_x, a.pitch_y)
        self.blocks = {}   # color -> [x, y, yaw_deg]
        self.box = None    # (x, y), on a cell
        self.box_yaw = a.box_yaw  # 0 or 90 (right-click the box)
        self.flip = not a.no_flip  # default: the view from across the table, facing the robot
        self.proc = None
        self.proc_kind = None
        self.events = queue.Queue()
        self.tour_waiting = False

        root.title("Pick & place scene")
        self.canvas = tk.Canvas(root, width=1000, height=560, bg="white", highlightthickness=0)
        self.canvas.grid(row=0, column=0, sticky="nsew")
        side = ttk.Frame(root, padding=8)
        side.grid(row=0, column=1, sticky="ns")
        root.columnconfigure(0, weight=1)
        root.rowconfigure(0, weight=1)

        self.mode = tk.StringVar(value="blocks")
        ttk.Label(side, text="Click places:", font=("TkDefaultFont", 10, "bold")).pack(anchor="w")
        ttk.Radiobutton(side, text="Blocks (red, green, blue, yellow)", variable=self.mode, value="blocks",
                        command=self.redraw).pack(anchor="w")
        ttk.Radiobutton(side, text="Box", variable=self.mode, value="box", command=self.redraw).pack(anchor="w")
        ttk.Label(side, text="Click a block to remove it,\nright-click a block / the box to\nturn it 90°.", foreground="#666").pack(
            anchor="w", pady=(2, 8))
        self.order = ttk.Label(side, text="", justify="left", font=("TkFixedFont", 9))
        self.order.pack(anchor="w", pady=(0, 8))

        f = ttk.Frame(side)
        f.pack(anchor="w", fill="x")
        ttk.Label(f, text="Robot IP").grid(row=0, column=0, sticky="w")
        self.ip = tk.StringVar(value=a.ip)
        ttk.Entry(f, textvariable=self.ip, width=16).grid(row=0, column=1, sticky="w")
        ttk.Label(f, text="Speed (0-1]").grid(row=1, column=0, sticky="w")
        self.speed = tk.StringVar(value="1.0")
        ttk.Entry(f, textvariable=self.speed, width=6).grid(row=1, column=1, sticky="w")

        def button(text, cmd):
            b = ttk.Button(side, text=text, command=cmd)
            b.pack(fill="x", pady=2)
            return b

        ttk.Separator(side).pack(fill="x", pady=6)
        self.b_check = button("Check plan (simulation)", self.check)
        self.b_run = button("Run pick & place on robot", self.run)
        ttk.Separator(side).pack(fill="x", pady=6)
        self.b_corners = button("Mark grid corners on table", lambda: self.tour(corners=True))
        self.b_all = button("Mark every cell on table", lambda: self.tour(corners=False))
        self.b_next = button("Next point (Enter)", self.tour_next)
        self.b_stop = button("Stop", self.stop)
        ttk.Separator(side).pack(fill="x", pady=6)
        button("Save scene...", self.save_as)
        button("Load scene...", self.load_dialog)
        button("Clear", self.clear)
        button("Flip view 180°", self.toggle_flip)
        self.status = ttk.Label(side, text="", wraplength=260, justify="left")
        self.status.pack(anchor="w", pady=(10, 0))

        self.canvas.bind("<Button-1>", self.on_click)
        self.canvas.bind("<Button-3>", self.on_right_click)
        self.canvas.bind("<Configure>", lambda e: self.redraw())
        root.bind("<Return>", lambda e: self.tour_next())
        root.protocol("WM_DELETE_WINDOW", self.on_close)

        if a.scene.exists():
            try:
                self.load(a.scene)
            except Exception as e:  # a stale / hand-edited file shouldn't block the GUI
                self.say(f"Couldn't load {a.scene.name}: {e}")
        nx, ny = len(self.geo.xs), len(self.geo.ys)
        print(f"Grid: {nx} rows x {ny} columns = {nx * ny} cells")
        print(f"  rows (robot x, {a.pitch_x * 1e3:.0f} mm apart):   ", ", ".join(f"{v:+.3f}" for v in self.geo.xs))
        print(f"  columns (robot y, {a.pitch_y * 1e3:.0f} mm apart):", ", ".join(f"{v:+.3f}" for v in self.geo.ys))
        if not self.status.cget("text"):
            self.say(f"Grid: {nx} rows x {ny} columns, cells {a.pitch_x * 1e3:.0f} x {a.pitch_y * 1e3:.0f} mm "
                     "apart. Click a cell to place the red block.")
        self.update_buttons()
        self.root.after(100, self.poll)

    # ---- view ---------------------------------------------------------------
    def view(self):
        """Top-down, looking from behind the robot base: up = -x (away from the base), right = +y."""
        g = self.geo
        x0 = min(g.wmin[0], (self.box[0] - g.half(self.box_yaw)[0]) if self.box else 0) - 0.05
        x1 = 0.06  # include the robot base
        y0, y1 = g.wmin[1] - 0.09, g.wmax[1] + 0.05
        W, H = max(self.canvas.winfo_width(), 200), max(self.canvas.winfo_height(), 200)
        s = min((W - 20) / (y1 - y0), (H - 20) / (x1 - x0))
        return x0, y0, s, W, H

    def to_px(self, x, y):
        x0, y0, s, W, H = self.view()
        u, v = 10 + (y - y0) * s, 10 + (x - x0) * s
        return (W - u, H - v) if self.flip else (u, v)

    def to_xy(self, u, v):
        x0, y0, s, W, H = self.view()
        if self.flip:
            u, v = W - u, H - v
        return x0 + (v - 10) / s, y0 + (u - 10) / s

    def rect(self, cx, cy, hx, hy, **kw):
        (u0, v0), (u1, v1) = self.to_px(cx - hx, cy - hy), self.to_px(cx + hx, cy + hy)
        return self.canvas.create_rectangle(min(u0, u1), min(v0, v1), max(u0, u1), max(v0, v1), **kw)

    def redraw(self):
        c, g = self.canvas, self.geo
        c.delete("all")
        cx, cy = 0.5 * (g.wmin[0] + g.wmax[0]), 0.5 * (g.wmin[1] + g.wmax[1])
        self.rect(cx, cy, 0.5 * (g.wmax[0] - g.wmin[0]), 0.5 * (g.wmax[1] - g.wmin[1]), outline="#999", dash=(4, 3))
        # Robot base
        u, v = self.to_px(0, 0)
        c.create_oval(u - 18, v - 18, u + 18, v + 18, fill="#ddd", outline="#888")
        c.create_text(u, v, text="base", fill="#555")
        ux, vx = self.to_px(-0.06, 0)
        c.create_line(u, v, ux, vx, arrow="last", fill="#c00")
        c.create_text(ux, vx - 8 if not self.flip else vx + 8, text="-x", fill="#c00")
        uy, vy = self.to_px(0, 0.06)
        c.create_line(u, v, uy, vy, arrow="last", fill="#080")
        c.create_text(uy + (10 if not self.flip else -10), vy, text="+y", fill="#080")
        # Box
        if self.box:
            self.rect(*self.box, *g.half(self.box_yaw), outline="#8b5a2b", width=3, fill="#f3e9dc")
            u, v = self.to_px(*self.box)
            c.create_text(u, v, text="box", fill="#8b5a2b")
        # Cells
        r = 6
        for i, (x, y) in enumerate(g.cells()):
            u, v = self.to_px(x, y)
            ok = self.mode.get() != "blocks" or self.cell_problem((x, y)) is None
            col = "#555" if ok else "#ccc"
            c.create_line(u - r, v, u + r, v, fill=col)
            c.create_line(u, v - r, u, v + r, fill=col)
        # As seen from behind the base: a row is the cells at one distance from the base (one robot x,
        # row 1 farthest), a column the cells at one robot y.
        for k, xi in enumerate(g.xs):
            u, v = self.to_px(xi, g.ys[0] - 0.06)
            c.create_text(u, v, text=f"row {k + 1}", fill="#888")
        for k, yi in enumerate(g.ys):
            u, v = self.to_px(g.xs[0] - 0.045, yi)
            c.create_text(u, v, text=f"col {k + 1}", fill="#888")
        # Blocks
        for n, color in enumerate(COLORS):
            if color not in self.blocks:
                continue
            x, y, yaw = self.blocks[color]
            sx, sy = g.block
            hx, hy = (sx / 2, sy / 2) if round(yaw) % 180 == 0 else (sy / 2, sx / 2)  # yaw 0: long side along y
            self.rect(x, y, hx, hy, fill=FILL[color], outline="black")
            u, v = self.to_px(x, y)
            c.create_text(u, v, text=str(n + 1), fill="white" if color != "yellow" else "black",
                          font=("TkDefaultFont", 10, "bold"))
        self.update_order()

    def update_order(self):
        lines = []
        for n, color in enumerate(COLORS):
            p = self.blocks.get(color)
            where = f"({p[0]:+.3f}, {p[1]:+.3f}) {p[2]:.0f}°" if p else "-- click a cell"
            lines.append(f"{n + 1}. {color:<6} {where}")
        lines.append("   box    " + (f"({self.box[0]:+.3f}, {self.box[1]:+.3f}) {self.box_yaw:.0f}°" if self.box
                                     else "-- not placed"))
        self.order.config(text="\n".join(lines))

    def say(self, text):
        self.status.config(text=text)

    # ---- placing --------------------------------------------------------------
    def cell_problem(self, p, ignore=None):
        g = self.geo
        for color, (x, y, _) in self.blocks.items():
            if color != ignore and math.dist(p, (x, y)) < g.gap - 1e-9:
                return f"too close to the {color} block (the open fingers need {g.gap * 1e3:.0f} mm)"
        if self.box and math.dist(p, self.box) < 1e-6:
            return "the box is there"
        if self.box and g.fingers_to_box(p, 0.0, self.box, self.box_yaw) < g.box_margin - 1e-9:
            return "the open fingers would hit the box wall"
        return None

    def nearest(self, pts, x, y, within):
        best = min(pts, key=lambda p: math.dist(p, (x, y)))
        return best if math.dist(best, (x, y)) <= within else None

    def block_at(self, x, y):
        for color, (bx, by, _) in self.blocks.items():
            if math.dist((bx, by), (x, y)) < 0.035:
                return color
        return None

    def on_click(self, e):
        if self.proc:
            return
        x, y = self.to_xy(e.x, e.y)
        if self.mode.get() == "blocks":
            hit = self.block_at(x, y)
            if hit:
                del self.blocks[hit]
                self.say(f"Removed the {hit} block.")
                self.redraw()
                return
            cell = self.nearest(self.geo.cells(), x, y, 0.5 * min(self.geo.pitch))
            if not cell:
                return
            free = [c for c in COLORS if c not in self.blocks]
            if not free:
                self.say("All four blocks are placed. Click one to remove it, or switch to Box.")
                return
            why = self.cell_problem(cell)
            if why:
                self.say(f"Can't put a block at ({cell[0]:+.3f}, {cell[1]:+.3f}): {why}.")
                return
            self.blocks[free[0]] = [cell[0], cell[1], 0.0]
            left = [c for c in COLORS if c not in self.blocks]
            if left:
                self.say(f"{free[0]} placed. Next: the {left[0]} block.")
            else:
                self.say("All blocks placed. Now click where the box goes.")
                if not self.box:
                    self.mode.set("box")
        else:
            p = self.nearest(self.geo.cells(), x, y, 0.5 * min(self.geo.pitch))
            if not p:
                return
            why = self.box_problem(p, self.box_yaw)
            if why:
                self.say(f"Can't put the box there: {why}.")
                return
            self.box = p
            self.say("Box placed (right-click it to turn it 90°). 'Check plan', then 'Run pick & place on robot'.")
        self.redraw()

    def on_right_click(self, e):
        if self.proc:
            return
        x, y = self.to_xy(e.x, e.y)
        hit = self.block_at(x, y)
        if hit:
            self.blocks[hit][2] = 90.0 if self.blocks[hit][2] == 0 else 0.0
            self.redraw()
        elif self.box and self.geo.dist_to_box((x, y), self.box, self.box_yaw) == 0.0:
            yaw = 90.0 if self.box_yaw == 0 else 0.0
            why = self.box_problem(self.box, yaw)
            if why:
                self.say(f"Can't turn the box: {why}.")
                return
            self.box_yaw = yaw
            self.redraw()

    def box_problem(self, p, yaw):
        for color, (bx, by, byaw) in self.blocks.items():
            if self.geo.fingers_to_box((bx, by), byaw, p, yaw) < self.geo.box_margin - 1e-9:
                return f"the open fingers at the {color} block would hit the box wall"
        return None

    def clear(self):
        self.blocks.clear()
        self.box = None
        self.box_yaw = self.a.box_yaw
        self.mode.set("blocks")
        self.say("Cleared. Click a cell to place the red block.")
        self.redraw()

    def toggle_flip(self):
        self.flip = not self.flip
        self.redraw()

    # ---- scene files ------------------------------------------------------------
    def scene_dict(self):
        return {
            "box": {"x": self.box[0], "y": self.box[1], "yaw_deg": self.box_yaw},
            "blocks": [{"color": c, "x": self.blocks[c][0], "y": self.blocks[c][1], "yaw_deg": self.blocks[c][2]}
                       for c in COLORS if c in self.blocks],
        }

    def ready(self):
        if not self.blocks:
            self.say("Place at least one block first.")
            return False
        if not self.box:
            self.say("Place the box first.")
            return False
        return True

    def write_scene(self, path):
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(json.dumps(self.scene_dict(), indent=2) + "\n")

    def save_as(self):
        if not self.ready():
            return
        f = filedialog.asksaveasfilename(initialdir=REPO / "config/scenes", defaultextension=".json",
                                         filetypes=[("Scene", "*.json")])
        if f:
            self.write_scene(Path(f))
            self.say(f"Saved {f}")

    def load_dialog(self):
        f = filedialog.askopenfilename(initialdir=REPO / "config/scenes", filetypes=[("Scene", "*.json")])
        if f:
            try:
                self.load(Path(f))
            except Exception as e:
                messagebox.showerror("Load scene", str(e))

    def load(self, path):
        d = load_jsonc(path)
        if "blocks" not in d:
            raise ValueError("not a multi-block scene (no \"blocks\" list)")
        blocks = {}
        for b in d["blocks"]:
            if b.get("color") in COLORS:
                blocks[b["color"]] = [float(b["x"]), float(b["y"]), float(b.get("yaw_deg", 0))]
        self.blocks = blocks
        self.box = (float(d["box"]["x"]), float(d["box"]["y"])) if "box" in d else None
        self.box_yaw = 90.0 if self.box and round(float(d["box"].get("yaw_deg", 0))) % 180 == 90 else 0.0
        self.say(f"Loaded {path.name}.")
        self.redraw()

    # ---- running programs ---------------------------------------------------------
    def env(self):
        e = dict(os.environ)
        home = Path.home()
        e["LD_LIBRARY_PATH"] = f"{home}/.local/lib:{home}/anaconda3/lib:" + e.get("LD_LIBRARY_PATH", "")
        return e

    def binary(self, name):
        b = REPO / self.a.build / name
        if not b.exists():
            raise FileNotFoundError(f"{b} not found: build the project first (cmake --build {self.a.build})")
        return str(b)

    def common(self):
        return ["--calib", str(self.a.calib)]

    def target(self, fast=False):
        if self.a.sim:
            return ["--sim", "--fast"] if fast else ["--sim"]
        return ["--ip", self.ip.get().strip()]

    def speed_value(self):
        v = float(self.speed.get())
        if not 0 < v <= 1:
            raise ValueError("speed must be in (0, 1]")
        return v

    def update_buttons(self):
        busy = self.proc is not None
        for b in (self.b_check, self.b_run, self.b_corners, self.b_all):
            b.state(["disabled"] if busy else ["!disabled"])
        self.b_stop.state(["!disabled"] if busy else ["disabled"])
        self.b_next.state(["!disabled"] if self.tour_waiting else ["disabled"])

    def check(self):
        if not self.ready():
            return
        try:
            cmd = [self.binary("pick_place"), "--sim", "--plan-only", "--scene", str(self.a.scene),
                   "--config", str(self.a.config), "--speed", str(self.speed_value())] + self.common()
        except Exception as e:
            self.say(str(e))
            return
        self.write_scene(self.a.scene)
        self.say("Planning...")
        self.b_check.state(["disabled"])

        def work():
            r = subprocess.run(cmd, cwd=REPO, env=self.env(), capture_output=True, text=True)
            out = ANSI.sub("", r.stdout + r.stderr)
            self.events.put(("check", r.returncode, out))

        threading.Thread(target=work, daemon=True).start()

    def start(self, kind, cmd, pipes):
        print("\n$ " + " ".join(cmd), flush=True)
        old = signal.signal(signal.SIGINT, signal.SIG_IGN)  # Ctrl-C in the terminal goes to the robot program

        def child():
            signal.signal(signal.SIGINT, signal.SIG_DFL)

        try:
            if pipes:
                self.proc = subprocess.Popen(cmd, cwd=REPO, env=self.env(), stdin=subprocess.PIPE,
                                             stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
                                             bufsize=1, preexec_fn=child)
                threading.Thread(target=self.read_output, args=(self.proc,), daemon=True).start()
            else:
                self.proc = subprocess.Popen(cmd, cwd=REPO, env=self.env(), stdin=subprocess.DEVNULL,
                                             preexec_fn=child)
        except Exception:
            signal.signal(signal.SIGINT, old)
            raise
        self.old_sigint = old
        self.proc_kind = kind
        self.update_buttons()

    def read_output(self, proc):
        for line in proc.stdout:
            if line.startswith("@"):
                self.events.put(("tour", line.strip()))
            else:
                sys.stdout.write(line)
                sys.stdout.flush()

    def run(self):
        if not self.ready():
            return
        try:
            cmd = [self.binary("pick_place")] + self.target(fast=True) + ["--scene", str(self.a.scene),
                   "--config", str(self.a.config), "--speed", str(self.speed_value()), "--yes"] + self.common()
        except Exception as e:
            self.say(str(e))
            return
        order = ", ".join(c for c in COLORS if c in self.blocks)
        if not messagebox.askokcancel(
                "Run on the robot",
                f"The arm at {self.ip.get()} will move on its own: {order}, each into the box.\n\n"
                "Keep the area clear and a hand on the E-stop. 'Stop' (or Ctrl-C in the terminal) stops it.",
                icon="warning"):
            return
        self.write_scene(self.a.scene)
        self.start("run", cmd, pipes=False)
        self.say("Running pick and place: progress in the terminal.")

    def tour_points(self, corners):
        g = self.geo
        if corners:
            xs, ys = [g.xs[0], g.xs[-1]], [g.ys[0], g.ys[-1]]
            pts = [(xs[0], ys[0]), (xs[0], ys[1]), (xs[1], ys[1]), (xs[1], ys[0])]
            return list(dict.fromkeys(pts))
        pts = []
        for i, x in enumerate(g.xs):  # snake, so neighbouring points follow each other
            row = g.ys if i % 2 == 0 else list(reversed(g.ys))
            pts += [(x, y) for y in row]
        return pts

    def tour(self, corners):
        pts = self.tour_points(corners)
        try:
            cmd = [self.binary("grid_tour")] + self.target() + ["--yes",
                   "--hover", str(self.a.hover)] + self.common()
        except Exception as e:
            self.say(str(e))
            return
        for x, y in pts:
            cmd += ["--point", f"{x:.4f}", f"{y:.4f}"]
        what = "the 4 grid corners" if corners else f"all {len(pts)} cells"
        if not messagebox.askokcancel(
                "Mark the grid",
                f"The gripper will close and the arm at {self.ip.get()} will visit {what}, stopping with the "
                f"closed fingertips {self.a.hover * 1e3:.0f} mm above the table at each.\n\n"
                "Clear the table, keep a hand on the E-stop. Press Enter / 'Next point' after marking each spot.",
                icon="warning"):
            return
        self.tour_pts = pts
        self.start("tour", cmd, pipes=True)
        self.say(f"Moving to point 1 of {len(pts)}...")

    def tour_next(self):
        if self.proc_kind != "tour" or not self.tour_waiting:
            return
        self.tour_waiting = False
        self.update_buttons()
        self.proc.stdin.write("\n")
        self.proc.stdin.flush()
        self.say("Moving...")
        self.redraw()

    def stop(self):
        if not self.proc:
            return
        if self.proc_kind == "tour" and self.tour_waiting:
            self.tour_waiting = False
            self.proc.stdin.write("q\n")
            self.proc.stdin.flush()
        else:
            self.proc.send_signal(signal.SIGINT)
        self.say("Stopping...")

    def poll(self):
        try:
            while True:
                ev = self.events.get_nowait()
                if ev[0] == "check":
                    _, code, out = ev
                    self.b_check.state(["!disabled"])
                    if code == 0:
                        self.say("Plan OK: reachable, inside the workspace, clear of the box and the other blocks.")
                    else:
                        err = [l.strip() for l in out.splitlines() if "Error" in l]
                        self.say("Plan refused: " + (err[-1] if err else out.strip()[-300:]))
                        print(out)
                elif ev[0] == "tour":
                    msg = ev[1]
                    if msg.startswith("@AT"):
                        _, i, n, x, y = msg.split()
                        self.tour_waiting = True
                        self.update_buttons()
                        self.say(f"At point {i}/{n} ({float(x):+.3f}, {float(y):+.3f}). Mark it on the table, "
                                 "then press Enter or 'Next point'.")
                        self.redraw()
                        u, v = self.to_px(float(x), float(y))
                        self.canvas.create_oval(u - 12, v - 12, u + 12, v + 12, outline="#f0f", width=3)
                    elif msg.startswith("@ERROR"):
                        self.say("Tour stopped: " + msg[7:])
        except queue.Empty:
            pass
        if self.proc and self.proc.poll() is not None:
            code = self.proc.returncode
            kind = self.proc_kind
            self.proc, self.proc_kind, self.tour_waiting = None, None, False
            signal.signal(signal.SIGINT, self.old_sigint)
            self.update_buttons()
            if kind == "run":
                self.say("Pick and place finished." if code == 0 else
                         f"Pick and place stopped (exit {code}): see the terminal.")
            elif code == 0:
                self.say("Tour done. Grid: "
                         f"{len(self.geo.xs)} rows x {len(self.geo.ys)} columns.")
            elif not self.status.cget("text").startswith("Tour stopped"):
                self.say(f"Tour stopped (exit {code}): see the terminal.")
            self.redraw()
        self.root.after(100, self.poll)

    def on_close(self):
        if self.proc and not messagebox.askokcancel("Quit", "A robot program is running. Stop it and quit?"):
            return
        if self.proc:
            self.proc.send_signal(signal.SIGINT)
        self.root.destroy()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--calib", type=Path, default=REPO / "calibration.json")
    ap.add_argument("--config", type=Path, default=REPO / "config/pick_place.json")
    ap.add_argument("--scene", type=Path, default=REPO / "config/scenes/gui_scene.json",
                    help="scene file the GUI writes (and loads at start if it exists)")
    ap.add_argument("--ip", default=None, help="robot IP (default: the one in the calibration file)")
    ap.add_argument("--pitch-x", type=float, default=0.20, help="cell spacing along robot x [m] (default 0.20)")
    ap.add_argument("--pitch-y", type=float, default=0.15, help="cell spacing along robot y [m] (default 0.15)")
    ap.add_argument("--box-yaw", type=float, default=90.0, choices=[0.0, 90.0],
                    help="box yaw for a new box [deg]: 90 = its long (15 cm) side along robot y (default)")
    ap.add_argument("--hover", type=float, default=0.005,
                    help="closed fingertips above the table when marking the grid [m] (default 0.005)")
    ap.add_argument("--build", default="build", help="build directory (default build)")
    ap.add_argument("--no-flip", action="store_true",
                    help="start with the view from behind the robot base (default: flipped, facing the robot)")
    ap.add_argument("--sim", action="store_true", help="run the robot programs in simulation (testing)")
    a = ap.parse_args()
    cal = load_jsonc(a.calib)
    if a.ip is None:
        a.ip = cal.get("meta", {}).get("robot_ip", "")
    root = tk.Tk()
    App(root, a)
    try:
        root.mainloop()
    except KeyboardInterrupt:  # Ctrl-C in the terminal while idle: just quit
        print()


if __name__ == "__main__":
    main()
