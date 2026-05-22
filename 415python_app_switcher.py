import argparse
import os
import subprocess
import sys
import tkinter as tk
import time
from tkinter import messagebox, ttk

from gui_input_utils import parse_float_var, parse_int_var
from stm32_ultra_adapter import STM32_BAUD
from stm32_stream_hub import SerialBroadcastHub


APPS = (
    {
        "key": "grid",
        "title": "Grid Monitor",
        "script": "415python.py",
        "description": "Distance panels, motor duty, target sensor/zone, and MPU-6050 raw-scaled values.",
        "uses_trail": False,
    },
    {
        "key": "location",
        "title": "2D Location",
        "script": "415python_location_gui.py",
        "description": "2D distance map with red-to-blue dots, range rings, PWM, and IMU status.",
        "uses_trail": True,
    },
    {
        "key": "hat",
        "title": "Hat Orientation",
        "script": "415python_hat_orientation_gui.py",
        "description": "Top-view hat orientation with 2D distance dots and MPU-6050 orientation readout.",
        "uses_trail": True,
    },
    {
        "key": "hat3d",
        "title": "3D Hat",
        "script": "415python_3d_hat_gui.py",
        "description": "3D hat, 3D distance dots, orbit camera, zoom, and IMU orientation.",
        "uses_trail": True,
    },
    {
        "key": "flow",
        "title": "Code Flowchart",
        "script": "415python_code_flow_gui.py",
        "description": "Analyzes the active STM32 sources, builds a detailed execution flowchart, and exports Mermaid/Markdown reports.",
        "uses_trail": False,
    },
    {
        "key": "calibration",
        "title": "Sensor Calibration",
        "script": "415python_single_sensor_calibration_gui.py",
        "description": "Single-sensor style heatmap adapted to the STM32 ultrasonic readings.",
        "uses_trail": False,
    },
)


def app_by_key(key):
    for app in APPS:
        if app["key"] == key:
            return app
    return None


class AppSwitcher(tk.Tk):
    def __init__(self, default_app=None):
        super().__init__()
        self.title("415 Python GUI Switcher")
        self.geometry("760x500")
        self.minsize(680, 440)
        self.configure(bg="#f8fafc")

        self.base_dir = os.path.dirname(os.path.abspath(__file__))
        self.log_dir = os.path.join(self.base_dir, "gui_logs")
        os.makedirs(self.log_dir, exist_ok=True)
        self.launcher_log_path = os.path.join(self.log_dir, "launcher.log")
        self.active_process = None
        self.active_app = None
        self.active_processes = []
        self.hub = None
        self.pending_dashboard_apps = []
        self.pending_dashboard_config = None

        self.port = tk.StringVar(value="COM13")
        self.baudrate = tk.IntVar(value=STM32_BAUD)
        self.demo_mode = tk.BooleanVar(value=False)
        self.trail_seconds = tk.DoubleVar(value=5.0)
        self.sample_seconds = tk.DoubleVar(value=0.2)
        self.switch_mode = tk.BooleanVar(value=True)
        self.status = tk.StringVar(value="No GUI running")

        self.build_layout()
        self.after(500, self.watch_process)
        self.protocol("WM_DELETE_WINDOW", self.on_close)

        if default_app:
            
            app = app_by_key(default_app)
            if app is not None:
                self.after(300, lambda: self.launch_app(app))

    def log_launcher(self, text):
        try:
            with open(self.launcher_log_path, "a", encoding="utf-8") as log:
                log.write(f"{time.strftime('%Y-%m-%d %H:%M:%S')} {text}\n")
        except OSError:
            pass

    def build_layout(self):
        header = tk.Frame(self, bg="#111827")
        header.pack(fill="x")

        tk.Label(
            header,
            text="415 Python GUI Switcher",
            bg="#111827",
            fg="#ffffff",
            font=("Segoe UI", 18, "bold"),
            padx=18,
            pady=14,
        ).pack(side="left")

        controls = tk.Frame(self, bg="#f8fafc")
        controls.pack(fill="x", padx=18, pady=(16, 8))

        ttk.Label(controls, text="Port").grid(row=0, column=0, sticky="w")
        ttk.Entry(controls, textvariable=self.port, width=12).grid(row=0, column=1, sticky="w", padx=(6, 18))

        ttk.Label(controls, text="Baud").grid(row=0, column=2, sticky="w")
        ttk.Entry(controls, textvariable=self.baudrate, width=10).grid(row=0, column=3, sticky="w", padx=(6, 18))

        ttk.Checkbutton(controls, text="Demo data", variable=self.demo_mode).grid(row=0, column=4, sticky="w", padx=(0, 18))
        ttk.Checkbutton(controls, text="Stop current when switching", variable=self.switch_mode).grid(row=0, column=5, sticky="w")

        ttk.Label(controls, text="Trail sec").grid(row=1, column=0, sticky="w", pady=(12, 0))
        ttk.Spinbox(controls, from_=2.0, to=120.0, increment=1.0, textvariable=self.trail_seconds, width=8).grid(
            row=1,
            column=1,
            sticky="w",
            padx=(6, 18),
            pady=(12, 0),
        )

        ttk.Label(controls, text="Sample sec").grid(row=1, column=2, sticky="w", pady=(12, 0))
        ttk.Spinbox(controls, from_=0.1, to=2.0, increment=0.1, textvariable=self.sample_seconds, width=8).grid(
            row=1,
            column=3,
            sticky="w",
            padx=(6, 18),
            pady=(12, 0),
        )

        app_frame = tk.Frame(self, bg="#f8fafc")
        app_frame.pack(fill="both", expand=True, padx=18, pady=8)
        app_frame.grid_columnconfigure(0, weight=1)
        app_frame.grid_columnconfigure(1, weight=1)

        for index, app in enumerate(APPS):
            row = index // 2
            column = index % 2
            card = tk.Frame(app_frame, bg="#ffffff", highlightbackground="#cbd5e1", highlightthickness=1)
            card.grid(row=row, column=column, sticky="nsew", padx=8, pady=8)
            card.grid_columnconfigure(0, weight=1)

            tk.Label(
                card,
                text=app["title"],
                bg="#ffffff",
                fg="#111827",
                font=("Segoe UI", 14, "bold"),
                anchor="w",
                padx=12,
                pady=8,
            ).grid(row=0, column=0, sticky="ew")

            tk.Label(
                card,
                text=app["description"],
                bg="#ffffff",
                fg="#475569",
                font=("Segoe UI", 9),
                anchor="w",
                justify="left",
                wraplength=300,
                padx=12,
                pady=8,
            ).grid(row=1, column=0, sticky="ew")

            tk.Button(
                card,
                text=f"open {app['title']}",
                command=lambda selected=app: self.launch_app(selected),
                bg="#111827",
                fg="#ffffff",
                activebackground="#1f2937",
                activeforeground="#ffffff",
                relief="solid",
                borderwidth=1,
                font=("Segoe UI", 10, "bold"),
                padx=10,
                pady=5,
            ).grid(row=2, column=0, sticky="w", padx=12, pady=(0, 12))

        bottom = tk.Frame(self, bg="#f8fafc")
        bottom.pack(fill="x", padx=18, pady=(0, 18))

        tk.Label(
            bottom,
            textvariable=self.status,
            bg="#f8fafc",
            fg="#111827",
            font=("Segoe UI", 10, "bold"),
            anchor="w",
        ).pack(side="left", fill="x", expand=True)

        tk.Button(
            bottom,
            text="open 4 live dashboard",
            command=self.launch_all_visual_apps,
            bg="#14532d",
            fg="#ffffff",
            activebackground="#166534",
            activeforeground="#ffffff",
            relief="solid",
            borderwidth=1,
            font=("Segoe UI", 10, "bold"),
            padx=12,
            pady=5,
        ).pack(side="right", padx=(0, 10))

        tk.Button(
            bottom,
            text="stop GUIs",
            command=self.stop_active_app,
            bg="#7f1d1d",
            fg="#ffffff",
            activebackground="#991b1b",
            activeforeground="#ffffff",
            relief="solid",
            borderwidth=1,
            font=("Segoe UI", 10, "bold"),
            padx=12,
            pady=5,
        ).pack(side="right")

    def running_processes(self):
        self.active_processes = [
            item for item in self.active_processes if item["process"].poll() is None
        ]
        return self.active_processes

    def command_for_app(self, app, baudrate, trail_seconds, sample_seconds, stream_port=None, auto_start=False, geometry=None):
        command = [
            sys.executable,
            os.path.join(self.base_dir, app["script"]),
            "--port",
            self.port.get().strip() or "COM13",
            "--baud",
            str(baudrate),
        ]

        if self.demo_mode.get():
            command.append("--demo")

        if stream_port:
            command.extend(("--stream-port", str(stream_port)))

        if auto_start:
            command.append("--auto-start")

        if geometry:
            command.extend(("--geometry", geometry))

        if app["uses_trail"]:
            command.extend((
                "--trail-minutes",
                f"{max(0.033, trail_seconds / 60.0):.4f}",
                "--sample-seconds",
                f"{max(0.1, sample_seconds):.3f}",
            ))

        return command

    def launch_process(self, app, baudrate, trail_seconds, sample_seconds, stream_port=None, auto_start=False, geometry=None):
        script_path = os.path.join(self.base_dir, app["script"])
        if not os.path.exists(script_path):
            messagebox.showerror("Missing file", f"Could not find {app['script']}")
            return None

        os.makedirs(self.log_dir, exist_ok=True)
        log_name = f"{app['key']}_{int(time.time())}.log"
        log_path = os.path.join(self.log_dir, log_name)
        log_file = open(log_path, "w", encoding="utf-8")
        log_file.write("Command:\n")
        log_file.write(" ".join(self.command_for_app(app, baudrate, trail_seconds, sample_seconds, stream_port, auto_start, geometry)))
        log_file.write("\n\nOutput:\n")
        log_file.flush()

        process = subprocess.Popen(
            self.command_for_app(app, baudrate, trail_seconds, sample_seconds, stream_port, auto_start, geometry),
            cwd=self.base_dir,
            stdout=log_file,
            stderr=subprocess.STDOUT,
        )
        self.active_processes.append({"app": app, "process": process, "log": log_file, "log_path": log_path})
        self.active_process = process
        self.active_app = app
        return process

    def launch_app(self, app):
        if self.running_processes():
            if self.switch_mode.get():
                self.stop_active_app(wait=True)
            else:
                messagebox.showwarning("GUI already running", "Stop the current GUI first, or enable switching.")
                return

        try:
            baudrate = parse_int_var(self.baudrate, "Baud", minimum=1)
            trail_seconds = parse_float_var(self.trail_seconds, "Trail sec", minimum=2.0, maximum=120.0)
            sample_seconds = parse_float_var(self.sample_seconds, "Sample sec", minimum=0.1, maximum=2.0)
        except ValueError as exc:
            messagebox.showerror("Invalid settings", str(exc))
            self.status.set("Invalid launch settings")
            return

        try:
            process = self.launch_process(app, baudrate, trail_seconds, sample_seconds)
        except OSError as exc:
            messagebox.showerror("Launch failed", str(exc))
            self.active_process = None
            self.active_app = None
            self.status.set("Launch failed")
            return

        if process is None:
            return

        self.active_app = app
        self.status.set(f"Running: {app['title']} on {self.port.get().strip() or 'COM13'}")

    def launch_all_visual_apps(self):
        if self.running_processes():
            self.stop_active_app(wait=True)

        try:
            baudrate = parse_int_var(self.baudrate, "Baud", minimum=1)
            trail_seconds = parse_float_var(self.trail_seconds, "Trail sec", minimum=2.0, maximum=120.0)
            sample_seconds = parse_float_var(self.sample_seconds, "Sample sec", minimum=0.1, maximum=2.0)
        except ValueError as exc:
            messagebox.showerror("Invalid settings", str(exc))
            self.status.set("Invalid launch settings")
            return

        visual_keys = ("grid", "location", "hat", "hat3d")
        visual_apps = [app for app in APPS if app["key"] in visual_keys]
        geometries = self.dashboard_geometries()
        stream_port = None
        if not self.demo_mode.get():
            try:
                self.log_launcher(f"Starting hub on {self.port.get().strip() or 'COM13'} at {baudrate}")
                self.hub = SerialBroadcastHub(self.port.get().strip() or "COM13", baudrate)
                stream_port = self.hub.start()
                self.log_launcher(f"Hub listening on localhost:{stream_port}")
            except Exception as exc:
                self.log_launcher(f"Hub failed: {exc}")
                messagebox.showerror("Serial hub failed", str(exc))
                self.status.set("Could not start shared serial stream")
                return

        source = "demo data" if self.demo_mode.get() else f"shared {self.port.get().strip() or 'COM13'}"
        self.pending_dashboard_apps = list(zip(visual_apps, geometries))
        self.pending_dashboard_config = (baudrate, trail_seconds, sample_seconds, stream_port, source)
        self.status.set(f"Starting tiled GUIs on {source}")
        self.after(100, self.launch_next_dashboard_app)

    def launch_next_dashboard_app(self):
        if not self.pending_dashboard_apps or self.pending_dashboard_config is None:
            running = len(self.running_processes())
            source = self.pending_dashboard_config[4] if self.pending_dashboard_config else "shared stream"
            self.status.set(f"Running {running} tiled GUIs on {source}")
            self.pending_dashboard_config = None
            return

        app, geometry = self.pending_dashboard_apps.pop(0)
        baudrate, trail_seconds, sample_seconds, stream_port, source = self.pending_dashboard_config
        try:
            self.log_launcher(f"Launching {app['title']} {geometry or ''}")
            self.launch_process(app, baudrate, trail_seconds, sample_seconds, stream_port, auto_start=True, geometry=geometry)
            self.status.set(f"Starting {app['title']} on {source}")
        except OSError as exc:
            self.log_launcher(f"Launch failed for {app['title']}: {exc}")
            messagebox.showerror("Launch failed", f"{app['title']}: {exc}")

        self.after(250, self.launch_next_dashboard_app)

    def dashboard_geometries(self):
        screen_w = self.winfo_screenwidth()
        screen_h = self.winfo_screenheight()
        reserved_h = 80
        usable_h = max(600, screen_h - reserved_h)
        tile_w = max(640, screen_w // 2)
        tile_h = max(430, usable_h // 2)
        return [
            f"{tile_w}x{tile_h}+0+0",
            f"{tile_w}x{tile_h}+{tile_w}+0",
            f"{tile_w}x{tile_h}+0+{tile_h}",
            f"{tile_w}x{tile_h}+{tile_w}+{tile_h}",
        ]

    def stop_active_app(self, wait=False):
        running = self.running_processes()
        if not running:
            if self.hub:
                self.hub.stop()
                self.hub = None
            self.active_process = None
            self.active_app = None
            self.status.set("No GUI running")
            return

        titles = [item["app"]["title"] for item in running]
        for item in running:
            item["process"].terminate()

        if wait:
            for item in running:
                try:
                    item["process"].wait(timeout=2.0)
                except subprocess.TimeoutExpired:
                    item["process"].kill()
                    item["process"].wait(timeout=2.0)
                try:
                    item["log"].close()
                except Exception:
                    pass

        self.active_processes = []
        if self.hub:
            self.hub.stop()
            self.hub = None
        self.active_process = None
        self.active_app = None
        self.status.set(f"Stopped: {', '.join(titles)}")

    def watch_process(self):
        for item in list(self.active_processes):
            if item["process"].poll() is not None:
                try:
                    item["log"].close()
                except Exception:
                    pass
        before = len(self.active_processes)
        self.running_processes()
        after = len(self.active_processes)
        if before != after:
            if after:
                self.status.set(f"Running {after} GUI(s)")
            else:
                self.status.set(f"No GUI running. Logs: {self.log_dir}")
        self.after(500, self.watch_process)

    def on_close(self):
        self.stop_active_app(wait=True)
        self.destroy()


def main():
    parser = argparse.ArgumentParser(description="Launcher for all 415 Python GUIs")
    parser.add_argument("--app", choices=[app["key"] for app in APPS], help="Open one GUI immediately")
    args = parser.parse_args()

    switcher = AppSwitcher(args.app)
    switcher.mainloop()


if __name__ == "__main__":
    main()
