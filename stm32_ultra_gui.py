import queue
import sys
import threading
import time
import tkinter as tk
from tkinter import messagebox, ttk

SERIAL_IMPORT_ERROR = ""
try:
    import serial
    from serial.serialutil import SerialException
    from serial.tools import list_ports

    if not hasattr(serial, "Serial"):
        module_path = getattr(serial, "__file__", "unknown location")
        raise ImportError(f"imported non-PySerial 'serial' module from {module_path}")
except ImportError as exc:  # pragma: no cover - shown in GUI at runtime
    serial = None
    SerialException = Exception
    list_ports = None
    SERIAL_IMPORT_ERROR = str(exc)


BAUD_RATE = 250000
DEFAULT_PORT = "COM13"
FIELD_NAMES = [
    "tag",
    "s1",
    "s2",
    "s3",
    "s4",
    "encoder",
    "button",
    "motor_enabled",
    "motor_strength",
    "filter_mode",
    "imu_status",
    "imu_id",
    "ax",
    "ay",
    "az",
    "gx",
    "gy",
    "gz",
    "h1",
    "h2",
    "h3",
    "h4",
    "h5",
    "h6",
    "h7",
    "h8",
    "force",
]

SENSOR_DIRECTIONS = ["right", "bottom", "left", "top"]
SENSOR_COLORS = ["#2563eb", "#dc2626", "#facc15", "#16a34a"]


class SerialReader(threading.Thread):
    def __init__(self, port, baud, output_queue, stop_event):
        super().__init__(daemon=True)
        self.port = port
        self.baud = baud
        self.output_queue = output_queue
        self.stop_event = stop_event

    def run(self):
        try:
            with serial.Serial(self.port, self.baud, timeout=0.25) as connection:
                self.output_queue.put(("status", f"Connected to {self.port} @ {self.baud}"))
                while not self.stop_event.is_set():
                    raw = connection.readline()
                    if not raw:
                        continue
                    line = raw.decode("utf-8", errors="replace").strip()
                    if line:
                        self.output_queue.put(("line", line))
        except SerialException as exc:
            message = str(exc)
            if "Access is denied" in message:
                message = f"{self.port} is already open in another program. Close miniterm/serial monitor first."
            self.output_queue.put(("error", message))
        except Exception as exc:
            self.output_queue.put(("error", str(exc)))


class FakeDataReader(threading.Thread):
    def __init__(self, output_queue, stop_event):
        super().__init__(daemon=True)
        self.output_queue = output_queue
        self.stop_event = stop_event
        self.tick = 0

    def run(self):
        self.output_queue.put(("status", "Fake data running"))
        while not self.stop_event.is_set():
            self.output_queue.put(("line", self._make_line()))
            self.tick += 1
            time.sleep(0.08)

    def _make_line(self):
        phase = self.tick % 160
        wave = phase if phase < 80 else 160 - phase
        sensors = [
            25 + wave,
            50 + ((phase * 2) % 90),
            140 - wave,
            35 + ((phase * 3) % 75),
        ]
        encoder = self.tick % 96
        button = 1 if (self.tick // 30) % 2 else 0
        motor_enabled = 1 if (self.tick // 100) % 2 == 0 else 0
        motor_strength = (self.tick * 3) % 101 if motor_enabled else 0
        filter_mode = (self.tick // 60) % 6
        imu_status = 0
        imu_id = 104
        ax = -1200 + wave * 30
        ay = 800 - wave * 18
        az = 16384 + ((phase % 20) - 10) * 25
        gx = -250 + (phase * 7) % 500
        gy = 180 - (phase * 5) % 360
        gz = -90 + (phase * 3) % 180
        haptics = [((self.tick * (i + 2)) + i * 85) % 1000 for i in range(8)]
        force = 250 + ((self.tick * 43) % 3600)
        values = [
            "cm",
            *sensors,
            encoder,
            button,
            motor_enabled,
            motor_strength,
            filter_mode,
            imu_status,
            imu_id,
            ax,
            ay,
            az,
            gx,
            gy,
            gz,
            *haptics,
            force,
        ]
        return ",".join(str(value) for value in values)


class UltraDashboard(tk.Tk):
    def __init__(self):
        super().__init__()
        self.title("STM32 Ultra Dashboard")
        self.geometry("1120x720")
        self.minsize(980, 620)

        self.serial_queue = queue.Queue()
        self.stop_event = threading.Event()
        self.reader = None
        self.fake_stop_event = threading.Event()
        self.fake_reader = None
        self.last_line_time = None

        self.sensor_vars = [tk.StringVar(value="--") for _ in range(4)]
        self.haptic_vars = [tk.IntVar(value=0) for _ in range(8)]
        self.imu_vars = {name: tk.StringVar(value="--") for name in ["status", "id", "ax", "ay", "az", "gx", "gy", "gz"]}
        self.encoder_var = tk.StringVar(value="--")
        self.button_var = tk.StringVar(value="--")
        self.motor_enabled_var = tk.StringVar(value="--")
        self.motor_strength_var = tk.StringVar(value="--")
        self.motor_strength_bar_var = tk.IntVar(value=0)
        self.filter_mode_var = tk.StringVar(value="--")
        self.force_var = tk.StringVar(value="--")
        self.force_bar_var = tk.IntVar(value=0)
        self.status_var = tk.StringVar(value="Disconnected")
        self.raw_var = tk.StringVar(value="")
        self.rate_var = tk.StringVar(value="0.0 Hz")
        self.baud_var = tk.StringVar(value=f"{BAUD_RATE} baud")

        self._configure_style()
        self._build_ui()
        self._refresh_ports()
        self.after(50, self._process_serial_queue)
        self.protocol("WM_DELETE_WINDOW", self._on_close)

    def _configure_style(self):
        style = ttk.Style(self)
        style.theme_use("clam")
        style.configure(".", font=("Segoe UI", 10))
        style.configure("Title.TLabel", font=("Segoe UI", 15, "bold"))
        style.configure("Value.TLabel", font=("Segoe UI", 18, "bold"))
        style.configure("Small.TLabel", font=("Segoe UI", 9))
        style.configure("Danger.Horizontal.TProgressbar", troughcolor="#e5e7eb", background="#ef4444")
        style.configure("Warn.Horizontal.TProgressbar", troughcolor="#e5e7eb", background="#f59e0b")
        style.configure("Ok.Horizontal.TProgressbar", troughcolor="#e5e7eb", background="#22c55e")

    def _build_ui(self):
        root = ttk.Frame(self, padding=14)
        root.pack(fill=tk.BOTH, expand=True)

        top = ttk.Frame(root)
        top.pack(fill=tk.X)

        ttk.Label(top, text="STM32 Ultra Dashboard", style="Title.TLabel").pack(side=tk.LEFT)
        ttk.Label(top, textvariable=self.status_var).pack(side=tk.RIGHT)

        controls = ttk.Frame(root, padding=(0, 12, 0, 8))
        controls.pack(fill=tk.X)

        ttk.Label(controls, text="Port").pack(side=tk.LEFT)
        self.port_combo = ttk.Combobox(controls, width=18, state="readonly")
        self.port_combo.pack(side=tk.LEFT, padx=(6, 10))

        ttk.Button(controls, text="Refresh", command=self._refresh_ports).pack(side=tk.LEFT)
        self.connect_button = ttk.Button(controls, text="Connect", command=self._toggle_connection)
        self.connect_button.pack(side=tk.LEFT, padx=(10, 0))
        self.fake_button = ttk.Button(controls, text="Fake Data", command=self._toggle_fake_data)
        self.fake_button.pack(side=tk.LEFT, padx=(10, 0))

        ttk.Label(controls, text="Update").pack(side=tk.LEFT, padx=(24, 6))
        ttk.Label(controls, textvariable=self.rate_var).pack(side=tk.LEFT)
        ttk.Label(controls, text="Baud").pack(side=tk.LEFT, padx=(24, 6))
        ttk.Label(controls, textvariable=self.baud_var).pack(side=tk.LEFT)

        main = ttk.PanedWindow(root, orient=tk.HORIZONTAL)
        main.pack(fill=tk.BOTH, expand=True)

        left = ttk.Frame(main, padding=(0, 0, 12, 0))
        right = ttk.Frame(main)
        main.add(left, weight=3)
        main.add(right, weight=2)

        self._build_ultrasonic_panel(left)
        self._build_force_panel(left)
        self._build_haptic_panel(left)
        self._build_imu_panel(right)
        self._build_raw_panel(right)

    def _build_ultrasonic_panel(self, parent):
        frame = ttk.LabelFrame(parent, text="Ultrasonic Distance")
        frame.pack(fill=tk.X, pady=(0, 12))

        badge_bg = ttk.Style(self).lookup("TFrame", "background") or "#f0f0f0"
        for i, label in enumerate(SENSOR_DIRECTIONS):
            row = ttk.Frame(frame, padding=8)
            row.grid(row=i // 2, column=i % 2, sticky="ew", padx=6, pady=6)
            frame.columnconfigure(i % 2, weight=1)
            header = ttk.Frame(row)
            header.pack(anchor=tk.W)
            badge = tk.Canvas(header, width=34, height=34, bg=badge_bg, highlightthickness=0)
            badge.create_oval(4, 4, 30, 30, fill=SENSOR_COLORS[i], outline="#ffffff", width=2)
            badge.pack(side=tk.LEFT)
            ttk.Label(header, text=label).pack(side=tk.LEFT, padx=(8, 0))
            ttk.Label(row, textvariable=self.sensor_vars[i], style="Value.TLabel").pack(anchor=tk.W)

        encoder = ttk.Frame(frame, padding=8)
        encoder.grid(row=2, column=0, sticky="ew", padx=6, pady=6)
        ttk.Label(encoder, text="encoder").pack(anchor=tk.W)
        ttk.Label(encoder, textvariable=self.encoder_var, style="Value.TLabel").pack(anchor=tk.W)

        button = ttk.Frame(frame, padding=8)
        button.grid(row=2, column=1, sticky="ew", padx=6, pady=6)
        ttk.Label(button, text="button").pack(anchor=tk.W)
        ttk.Label(button, textvariable=self.button_var, style="Value.TLabel").pack(anchor=tk.W)

        motor = ttk.Frame(frame, padding=8)
        motor.grid(row=3, column=0, sticky="ew", padx=6, pady=6)
        ttk.Label(motor, text="motors").pack(anchor=tk.W)
        ttk.Label(motor, textvariable=self.motor_enabled_var, style="Value.TLabel").pack(anchor=tk.W)

        strength = ttk.Frame(frame, padding=8)
        strength.grid(row=3, column=1, sticky="ew", padx=6, pady=6)
        ttk.Label(strength, text="strength").pack(anchor=tk.W)
        ttk.Progressbar(strength, maximum=100, variable=self.motor_strength_bar_var).pack(fill=tk.X, pady=(4, 2))
        ttk.Label(strength, textvariable=self.motor_strength_var).pack(anchor=tk.W)

        mode = ttk.Frame(frame, padding=8)
        mode.grid(row=4, column=0, columnspan=2, sticky="ew", padx=6, pady=6)
        ttk.Label(mode, text="filter mode").pack(anchor=tk.W)
        ttk.Label(mode, textvariable=self.filter_mode_var, style="Value.TLabel").pack(anchor=tk.W)

    def _build_force_panel(self, parent):
        frame = ttk.LabelFrame(parent, text="Force Sensor")
        frame.pack(fill=tk.X, pady=(0, 12))

        row = ttk.Frame(frame, padding=8)
        row.pack(fill=tk.X)
        ttk.Label(row, text="A4 / PC1", width=10).pack(side=tk.LEFT)
        ttk.Progressbar(row, maximum=4095, variable=self.force_bar_var).pack(side=tk.LEFT, fill=tk.X, expand=True, padx=8)
        ttk.Label(row, textvariable=self.force_var, style="Value.TLabel", width=7).pack(side=tk.LEFT)

    def _build_haptic_panel(self, parent):
        frame = ttk.LabelFrame(parent, text="Haptic PWM Duty")
        frame.pack(fill=tk.BOTH, expand=True)

        for i in range(8):
            row = ttk.Frame(frame, padding=(8, 5))
            row.pack(fill=tk.X)
            ttk.Label(row, text=f"m{i + 1}", width=4).pack(side=tk.LEFT)
            bar = ttk.Progressbar(row, maximum=999, variable=self.haptic_vars[i])
            bar.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=8)
            ttk.Label(row, textvariable=self.haptic_vars[i], width=5).pack(side=tk.LEFT)

    def _build_imu_panel(self, parent):
        frame = ttk.LabelFrame(parent, text="GY-521 / MPU-6050")
        frame.pack(fill=tk.X, pady=(0, 12))

        rows = [
            ("status", "status"),
            ("WHO_AM_I", "id"),
            ("accel x", "ax"),
            ("accel y", "ay"),
            ("accel z", "az"),
            ("gyro x", "gx"),
            ("gyro y", "gy"),
            ("gyro z", "gz"),
        ]
        for label, key in rows:
            row = ttk.Frame(frame, padding=(8, 4))
            row.pack(fill=tk.X)
            ttk.Label(row, text=label, width=12).pack(side=tk.LEFT)
            ttk.Label(row, textvariable=self.imu_vars[key], style="Value.TLabel").pack(side=tk.LEFT)

    def _build_raw_panel(self, parent):
        frame = ttk.LabelFrame(parent, text="Raw UART")
        frame.pack(fill=tk.BOTH, expand=True)

        ttk.Label(frame, textvariable=self.raw_var, wraplength=390, justify=tk.LEFT).pack(fill=tk.X, padx=8, pady=8)
        self.log = tk.Text(frame, height=12, wrap=tk.NONE, font=("Consolas", 9))
        self.log.pack(fill=tk.BOTH, expand=True, padx=8, pady=(0, 8))

    def _refresh_ports(self):
        if list_ports is None:
            self.port_combo["values"] = [DEFAULT_PORT]
            self.port_combo.set(DEFAULT_PORT)
            return

        ports = [port.device for port in list_ports.comports()]
        if DEFAULT_PORT not in ports:
            ports.insert(0, DEFAULT_PORT)
        self.port_combo["values"] = ports
        if not self.port_combo.get():
            self.port_combo.set(DEFAULT_PORT if DEFAULT_PORT in ports else ports[0])

    def _toggle_connection(self):
        if self.reader and self.reader.is_alive():
            self._disconnect()
        else:
            self._connect()

    def _connect(self):
        if serial is None:
            detail = f"\n\nDetails: {SERIAL_IMPORT_ERROR}" if SERIAL_IMPORT_ERROR else ""
            messagebox.showerror(
                "Missing PySerial",
                "This GUI needs PySerial for COM-port access.\n\n"
                f"Run:\n{sys.executable} -m pip uninstall -y serial\n"
                f"{sys.executable} -m pip install -r requirements_stm32_ultra.txt"
                f"{detail}",
            )
            return

        self._stop_fake_data()
        port = self.port_combo.get().strip() or DEFAULT_PORT
        self.stop_event.clear()
        self.reader = SerialReader(port, BAUD_RATE, self.serial_queue, self.stop_event)
        self.reader.start()
        self.connect_button.configure(text="Disconnect")
        self.status_var.set("Connecting...")

    def _disconnect(self):
        self.stop_event.set()
        self.connect_button.configure(text="Connect")
        self.status_var.set("Disconnected")

    def _toggle_fake_data(self):
        if self.fake_reader and self.fake_reader.is_alive():
            self._stop_fake_data()
            self.status_var.set("Disconnected")
        else:
            self._disconnect()
            self.fake_stop_event.clear()
            self.fake_reader = FakeDataReader(self.serial_queue, self.fake_stop_event)
            self.fake_reader.start()
            self.fake_button.configure(text="Stop Fake")

    def _stop_fake_data(self):
        self.fake_stop_event.set()
        self.fake_button.configure(text="Fake Data")

    def _process_serial_queue(self):
        while True:
            try:
                kind, payload = self.serial_queue.get_nowait()
            except queue.Empty:
                break

            if kind == "line":
                self._handle_line(payload)
            elif kind == "status":
                self.status_var.set(payload)
            elif kind == "error":
                self.status_var.set(f"Serial error: {payload}")
                self.connect_button.configure(text="Connect")

        self.after(50, self._process_serial_queue)

    def _handle_line(self, line):
        self.raw_var.set(line)
        self.log.insert(tk.END, line + "\n")
        self.log.see(tk.END)

        now = time.monotonic()
        if self.last_line_time is not None:
            dt = now - self.last_line_time
            if dt > 0:
                self.rate_var.set(f"{1.0 / dt:.1f} Hz")
        self.last_line_time = now

        parts = [part.strip() for part in line.split(",")]
        if len(parts) < len(FIELD_NAMES) or parts[0] != "cm":
            return

        values = {}
        for name, value in zip(FIELD_NAMES[1:], parts[1:]):
            try:
                values[name] = int(value)
            except ValueError:
                return

        for i, name in enumerate(["s1", "s2", "s3", "s4"]):
            self.sensor_vars[i].set(f"{values[name]} cm")

        self.encoder_var.set(str(values["encoder"]))
        self.button_var.set("pressed" if values["button"] else "released")
        self.motor_enabled_var.set("on" if values["motor_enabled"] else "off")
        self.motor_strength_bar_var.set(max(0, min(100, values["motor_strength"])))
        self.motor_strength_var.set(f"{values['motor_strength']}%")
        mode_names = {
            0: "0 quick",
            1: "1 fast",
            2: "2 adaptive",
            3: "3 slow",
            4: "4 very slow",
            5: "5 motors off",
        }
        self.filter_mode_var.set(mode_names.get(values["filter_mode"], str(values["filter_mode"])))

        imu_status = values["imu_status"]
        status_text = {0: "OK", 1: "I2C error", 2: "bad WHO_AM_I"}.get(imu_status, str(imu_status))
        self.imu_vars["status"].set(status_text)
        self.imu_vars["id"].set(f"{values['imu_id']} / 0x{values['imu_id']:02X}")
        for key in ["ax", "ay", "az", "gx", "gy", "gz"]:
            self.imu_vars[key].set(str(values[key]))

        for i in range(8):
            self.haptic_vars[i].set(max(0, min(999, values[f"h{i + 1}"])))

        force = max(0, min(4095, values["force"]))
        self.force_bar_var.set(force)
        self.force_var.set(str(force))

    def _on_close(self):
        self._disconnect()
        self._stop_fake_data()
        self.destroy()


if __name__ == "__main__":
    app = UltraDashboard()
    app.mainloop()
