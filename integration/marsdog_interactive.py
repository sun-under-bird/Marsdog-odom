"""Local keyboard commands and live, evaluation-only trajectory display."""
import math
from queue import Empty, SimpleQueue

import numpy as np


class KeyboardCommand:
    """Viewer callbacks enqueue keys; the simulation thread owns the command."""

    def __init__(self, ranges):
        self.ranges = ranges
        self.keys = SimpleQueue()
        self.velocity = np.zeros(3)
        self.finished = False

    def enqueue(self, key):
        # GLFW codes from MuJoCo, or Tk keysyms from the control panel.
        if isinstance(key, int):
            key = {256: "escape", 262: "d", 263: "a", 264: "s", 265: "w"}.get(
                key, chr(key) if 0 <= key < 128 else "")
        self.keys.put(str(key).lower())

    def update(self, enabled=True):
        while True:
            try:
                key = self.keys.get_nowait()
            except Empty:
                break
            key = {"up": "w", "down": "s", "left": "a", "right": "d"}.get(key, key)
            if key == "escape":
                self.finished = True
            if key in (" ", "space", "x", "escape"):
                self.velocity[:] = 0
            elif enabled and not self.finished:
                if key == "w": self.velocity[0] += .05
                elif key == "s": self.velocity[0] -= .05
                elif key == "a": self.velocity[2] += .1
                elif key == "d": self.velocity[2] -= .1
                elif key == "z": self.velocity[0] = 0
                elif key == "c": self.velocity[2] = 0
            for axis, name in enumerate(("vx", "vy", "yaw")):
                self.velocity[axis] = round(float(np.clip(self.velocity[axis], *self.ranges[name])), 6)
        if not enabled or self.finished:
            self.velocity[:] = 0
        return self.velocity.copy()


class TrajectoryTracker:
    """Align once at warmup end, never fit a scale or feed back into control."""

    def __init__(self):
        self.estimate, self.truth = [], []
        self.error = self.max_error = self.squared_error = self.path = 0.
        self.count = 0
        self.rotation = np.eye(2)
        self.origin_estimate = self.origin_truth = None

    def add(self, row):
        est = np.array([row["capo_x"], row["capo_y"]])
        truth = np.array([row["gt_x"], row["gt_y"]])
        if self.origin_estimate is None:
            self.origin_estimate, self.origin_truth = est.copy(), truth.copy()
            angle = row["capo_yaw"] - row["gt_yaw"]
            self.rotation = np.array([[math.cos(angle), -math.sin(angle)],
                                      [math.sin(angle), math.cos(angle)]])
        est = est - self.origin_estimate
        truth = self.rotation @ (truth - self.origin_truth)
        if self.truth: self.path += float(np.linalg.norm(truth - self.truth[-1]))
        self.estimate.append(est)
        self.truth.append(truth)
        self.error = float(np.linalg.norm(est - truth))
        self.max_error = max(self.max_error, self.error)
        self.squared_error += self.error**2
        self.count += 1
        # Display-only reduction; aggregate metrics retain every added sample.
        if len(self.truth) > 3000:
            self.estimate = self.estimate[::2] + [self.estimate[-1]]
            self.truth = self.truth[::2] + [self.truth[-1]]

    @property
    def rmse(self):
        return math.sqrt(self.squared_error / max(1, self.count))


class ControlPanel:
    def __init__(self, control, output):
        import tkinter as tk
        from tkinter import ttk

        self.control = control
        self.tracker = TrajectoryTracker()
        self.root = tk.Tk()
        self.root.title("Marsdog 键盘控制 · 实时轨迹对比")
        self.root.geometry("760x790+20+40")
        self.root.minsize(640, 660)
        self.root.option_add("*Font", "{Noto Sans CJK SC} 10")
        self.root.protocol("WM_DELETE_WINDOW", lambda: control.enqueue("escape"))
        self.root.bind("<KeyPress>", self.on_key)
        self.closed = False
        main = ttk.Frame(self.root, padding=14)
        main.pack(fill="both", expand=True)
        ttk.Label(main, text="Marsdog · 新 URDF / 14 轴 / CAPO", font=("Noto Sans CJK SC", 15, "bold")).pack(anchor="w")
        ttk.Label(main, text="绿线：仿真真值    橙线：CAPO 里程计    仅对齐起点，无尺度拟合").pack(anchor="w", pady=(5, 8))
        self.status = tk.StringVar(value="正在预热，暂不接受运动指令…")
        self.command = tk.StringVar()
        self.metrics = tk.StringVar()
        ttk.Label(main, textvariable=self.status).pack(anchor="w")
        ttk.Label(main, textvariable=self.command, font=("Noto Sans CJK SC", 12, "bold")).pack(anchor="w", pady=5)
        self.canvas = tk.Canvas(main, bg="#f8fafc", highlightthickness=1, highlightbackground="#d5dde5")
        self.canvas.pack(fill="both", expand=True, pady=6)
        ttk.Label(main, textvariable=self.metrics).pack(anchor="w", pady=5)
        ttk.Label(main, text="W/S 或 ↑/↓：前后速度 ±0.05 m/s    A/D 或 ←/→：转速 ±0.1 rad/s").pack(anchor="w")
        ttk.Label(main, text="松开保持指令；空格 / X 全部归零；Z 前后归零；C 转向归零。", foreground="#9b351a").pack(anchor="w")
        ttk.Label(main, text="预热后按 W 5 次为 0.25 m/s；模型窗口和本窗口均可控制。").pack(anchor="w")
        buttons = ttk.Frame(main)
        buttons.pack(fill="x", pady=7)
        for label, key in [("W 前进 +", "w"), ("S 后退 −", "s"), ("A 左转 +", "a"),
                           ("D 右转 −", "d"), ("停止 [X]", "x"), ("保存并退出", "escape")]:
            ttk.Button(buttons, text=label, command=lambda k=key: control.enqueue(k), takefocus=False).pack(side="left", padx=2)
        ttk.Label(main, text="鼠标在模型窗口拖动旋转视角，滚轮缩放；Esc 或关闭任一窗口结束。").pack(anchor="w")
        ttk.Label(main, text=f"记录目录：{output}", wraplength=720, foreground="#586474").pack(anchor="w", pady=(4, 0))
        self.root.update()

    def on_key(self, event):
        self.control.enqueue(event.keysym)
        return "break"

    def pump(self):
        if not self.closed:
            self.root.update_idletasks()
            self.root.update()

    def refresh(self, row, warmup, realtime_factor):
        t = row["t"] - warmup
        self.status.set(f"预热中，还需 {max(0., -t):.1f} s" if t < 0 else
                        f"运行 {t:.1f} s    仿真速度 {realtime_factor:.2f}×    机身高度 {row['gt_z']:.3f} m")
        vx, _, wz = self.control.velocity
        self.command.set(f"目标前后速度 {vx:+.2f} m/s    目标转速 {wz:+.2f} rad/s")
        tracker = self.tracker
        self.metrics.set(f"当前误差 {100*tracker.error:.2f} cm    RMSE {100*tracker.rmse:.2f} cm    "
                         f"最大误差 {100*tracker.max_error:.2f} cm\n实际累计行程 {tracker.path:.2f} m")
        self.draw()

    def draw(self):
        canvas, tracker = self.canvas, self.tracker
        canvas.delete("all")
        width, height = max(100, canvas.winfo_width()), max(100, canvas.winfo_height())
        if not tracker.truth:
            canvas.create_text(width/2, height/2, text="预热结束后开始记录轨迹", fill="#687586")
            return
        estimate, truth = np.array(tracker.estimate), np.array(tracker.truth)
        points = np.concatenate([estimate, truth])
        lo, hi = points.min(axis=0), points.max(axis=0)
        center = (lo + hi)/2
        scale = min((width-100)/max(2., hi[0]-lo[0]+.5), (height-80)/max(2., hi[1]-lo[1]+.5))

        def project(p):
            return np.array([width/2, height/2]) + (p-center)*[scale, -scale]

        span = max(width, height)/scale
        step = 10**math.floor(math.log10(max(.01, span/6)))
        if span/step > 12: step *= 2
        if span/step > 12: step *= 2.5
        for axis in (0, 1):
            extent = (width if axis == 0 else height)/(2*scale)
            start = math.ceil((center[axis]-extent)/step)*step
            for value in np.arange(start, center[axis]+extent, step):
                p = center.copy(); p[axis] = value
                x, y = project(p)
                if axis == 0:
                    canvas.create_line(x, 0, x, height, fill="#e1e7ed")
                    canvas.create_text(x, height-12, text=f"{value:.2f}", fill="#758190")
                else:
                    canvas.create_line(0, y, width, y, fill="#e1e7ed")
                    canvas.create_text(27, y, text=f"{value:.2f}", fill="#758190")
        for path, color in [(truth, "#18966b"), (estimate, "#ed7b24")]:
            indices = np.unique(np.linspace(0, len(path)-1, min(1500, len(path)), dtype=int))
            projected = [project(p) for p in path[indices]]
            if len(projected) > 1:
                canvas.create_line(*np.array(projected).ravel(), fill=color, width=2)
            x, y = projected[-1]
            canvas.create_oval(x-4, y-4, x+4, y+4, fill=color, outline="white")
        x, y = project(np.zeros(2))
        canvas.create_text(x+16, y-12, text="起点", fill="#364454")
        canvas.create_text(width-43, height-30, text="x / m", fill="#364454")
        canvas.create_text(25, 14, text="y / m", fill="#364454")

    def draw_in_viewer(self, viewer):
        import mujoco

        tracker = self.tracker
        if not tracker.truth: return
        with viewer.lock():
            scene = viewer.user_scn
            scene.ngeom = 0
            for path, color in [(tracker.truth, [.1, .8, .45, 1]), (tracker.estimate, [1., .4, .05, 1])]:
                indices = np.unique(np.linspace(0, len(path)-1, min(350, len(path)), dtype=int))
                points = np.array(path)[indices] @ tracker.rotation + tracker.origin_truth
                for p, q in zip(points[:-1], points[1:]):
                    if scene.ngeom >= scene.maxgeom: break
                    geom = scene.geoms[scene.ngeom]
                    mujoco.mjv_initGeom(geom, mujoco.mjtGeom.mjGEOM_CAPSULE, np.zeros(3), np.zeros(3), np.eye(3).ravel(), np.array(color))
                    mujoco.mjv_connector(geom, mujoco.mjtGeom.mjGEOM_CAPSULE, .008,
                                         np.r_[p, .012], np.r_[q, .012])
                    scene.ngeom += 1

    def close(self):
        if not self.closed:
            self.closed = True
            self.root.destroy()
