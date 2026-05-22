import argparse
import json
import math
import queue
import random
import re
import sys
import threading
import time
import tkinter as tk
from tkinter import messagebox, ttk

from gui_input_utils import parse_int_var
from stm32_ultra_adapter import (
    STM32_BAUD,
    SocketLineReader,
    looks_like_stm32_line,
    parse_stm32_calibration_line,
)

PY313_SITE_PACKAGES = r"C:\Users\mtino\AppData\Local\Programs\Python\Python313\Lib\site-packages"
if PY313_SITE_PACKAGES not in sys.path:
    sys.path.append(PY313_SITE_PACKAGES)

try:
    import serial
    import serial.tools.list_ports
except ImportError:
    serial = None


DEFAULT_RESOLUTION = 64
DEFAULT_GRID_SIDE = 8
DEFAULT_PORT = "COM13"
DEFAULT_BAUD = STM32_BAUD
PRESSURE_LOST_TIMEOUT_SECONDS = 1.0

FIELDS = (
    ("distance_mm", "Distance m"),
    ("target_status", "Target status"),
    ("nb_target_detected", "Targets"),
    ("signal_per_spad", "Signal/SPAD"),
    ("ambient_per_spad", "Ambient/SPAD"),
    ("range_sigma_mm", "Sigma mm"),
    ("reflectance", "Reflectance"),
)

FIELD_LIMITS = {
    "distance_mm": (0.0, 4000.0),
    "target_status": (0.0, 15.0),
    "nb_target_detected": (0.0, 4.0),
    "signal_per_spad": (0.0, 2500.0),
    "ambient_per_spad": (0.0, 300.0),
    "range_sigma_mm": (0.0, 100.0),
    "reflectance": (0.0, 100.0),
}


def com_sort_key(port_name):
    match = re.fullmatch(r"COM(\d+)", port_name.upper())
    if match:
        return int(match.group(1))
    return -1


class SerialReader(threading.Thread):
    def __init__(self, port, baudrate, output_queue, stop_event):
        super().__init__(daemon=True)
        self.port = port
        self.baudrate = baudrate
        self.output_queue = output_queue
        self.stop_event = stop_event
        self.connection = None

    def run(self):
        if serial is None:
            self.output_queue.put(("error", f"pyserial is not installed for {sys.executable}"))
            return

        try:
            self.connection = serial.Serial(self.port, self.baudrate, timeout=0.2)
            time.sleep(0.2)
            self.output_queue.put(("status", f"Connected to {self.port} at {self.baudrate} baud"))
        except serial.SerialException as exc:
            self.output_queue.put(("error", f"Could not open {self.port}: {exc}"))
            return

        while not self.stop_event.is_set():
            try:
                raw_line = self.connection.readline()
            except serial.SerialException as exc:
                self.output_queue.put(("error", f"Serial read failed: {exc}"))
                break

            if not raw_line:
                continue

            line = raw_line.decode("utf-8", errors="replace").strip()
            if line:
                self.output_queue.put(("line", line))

        self.close()
        self.output_queue.put(("status", "Disconnected"))

    def close(self):
        if self.connection and self.connection.is_open:
            try:
                self.connection.close()
            except serial.SerialException:
                pass


def flatten_numbers(value):
    if isinstance(value, (int, float)):
        return [float(value)]
    if isinstance(value, list):
        result = []
        for item in value:
            result.extend(flatten_numbers(item))
        return result
    raise ValueError("Expected numeric array values")


def parse_calibration_line(line):
    if looks_like_stm32_line(line):
        return parse_stm32_calibration_line(line)

    try:
        payload = json.loads(line)
    except json.JSONDecodeError as exc:
        if re.search(r"[A-Za-z]", line):
            raise ValueError("status line") from exc
        raise ValueError("Expected JSON calibration frame") from exc

    if not isinstance(payload, dict):
        raise ValueError("Calibration frame must be a JSON object")

    resolution = int(payload.get("resolution", DEFAULT_RESOLUTION))
    side = int(round(resolution ** 0.5))
    if side * side != resolution:
        raise ValueError(f"Resolution {resolution} is not a square grid")

    frame = {
        "frame": int(payload.get("frame", 0)),
        "tick_ms": int(payload.get("tick_ms", 0)),
        "resolution": resolution,
        "side": side,
    }

    for key, _label in FIELDS:
        if key not in payload:
            frame[key] = [0.0] * resolution
            continue

        values = flatten_numbers(payload[key])
        if len(values) < resolution:
            raise ValueError(f"{key} expected {resolution} values, received {len(values)}")
        frame[key] = values[:resolution]

    return frame


def color_for_value(value, minimum, maximum, invert=False):
    if maximum <= minimum:
        ratio = 0.0
    else:
        ratio = max(0.0, min(1.0, (value - minimum) / (maximum - minimum)))
    if invert:
        ratio = 1.0 - ratio

    low = (37, 99, 235)
    mid = (22, 163, 74)
    high = (239, 68, 68)
    if ratio < 0.5:
        t = ratio * 2.0
        rgb = tuple(int(low[i] + (mid[i] - low[i]) * t) for i in range(3))
    else:
        t = (ratio - 0.5) * 2.0
        rgb = tuple(int(mid[i] + (high[i] - mid[i]) * t) for i in range(3))
    return f"#{rgb[0]:02x}{rgb[1]:02x}{rgb[2]:02x}"


def value_text(value, field):
    if field == "distance_mm":
        return f"{value / 1000.0:.2f} m"
    if field in ("target_status", "nb_target_detected"):
        return f"{value:.0f}"
    return f"{value:.1f}"


class ZoneGrid(tk.Frame):
    def __init__(self, parent):
        super().__init__(parent, bg="#0f172a")
        self.cells = []
        self.side = 0

    def ensure_grid(self, side):
        if side == self.side:
            return

        for child in self.winfo_children():
            child.destroy()

        self.side = side
        self.cells = []
        for row in range(side):
            self.grid_rowconfigure(row, weight=1, uniform="zones")
            cell_row = []
            for col in range(side):
                self.grid_columnconfigure(col, weight=1, uniform="zones")
                zone_index = row * side + col
                cell = tk.Label(
                    self,
                    text=f"Z{zone_index}\n--",
                    bg="#111827",
                    fg="#ffffff",
                    font=("Segoe UI", 8, "bold"),
                    width=7,
                    height=3,
                    borderwidth=1,
                    relief="solid",
                    justify="center",
                )
                cell.grid(row=row, column=col, sticky="nsew")
                cell_row.append(cell)
            self.cells.append(cell_row)

    def update_values(self, frame, field, flip_x, flip_y):
        side = frame["side"]
        self.ensure_grid(side)
        values = frame[field]
        minimum, maximum = FIELD_LIMITS.get(field, (min(values), max(values)))
        if field == "distance_mm":
            maximum = max(minimum + 1.0, max(values, default=minimum + 1.0))
        invert = field == "distance_mm"

        for display_row in range(side):
            for display_col in range(side):
                source_row = side - display_row - 1 if flip_y else display_row
                source_col = side - display_col - 1 if flip_x else display_col
                source_index = source_row * side + source_col
                value = values[source_index]
                self.cells[display_row][display_col].configure(
                    text=f"Z{source_index}\n{value_text(value, field)}",
                    bg=color_for_value(value, minimum, maximum, invert=invert),
                )


class CalibrationGui(tk.Tk):
    def __init__(self, port, baudrate, demo, stream_port=None, auto_start=False):
        super().__init__()
        self.title("VL53L5CX Single Sensor Calibration")
        self.geometry("980x820")
        self.minsize(780, 680)
        self.configure(bg="#0f172a")

        self.port = tk.StringVar(value=port or self.default_port())
        self.baudrate = tk.IntVar(value=baudrate)
        self.stream_port = stream_port
        self.demo_mode = tk.BooleanVar(value=demo)
        self.field = tk.StringVar(value="distance_mm")
        self.flip_x = tk.BooleanVar(value=True)
        self.flip_y = tk.BooleanVar(value=False)
        self.running = False
        self.reader = None
        self.stop_event = threading.Event()
        self.input_queue = queue.Queue()
        self.last_frame_time = None
        self.frame_data = None

        self.build_layout()
        self.after(50, self.process_queue)
        if auto_start:
            self.after(300, self.start)

    def default_port(self):
        if serial is None:
            return DEFAULT_PORT
        ports = list(serial.tools.list_ports.comports())
        if not ports:
            return DEFAULT_PORT
        port_names = [port.device for port in ports]
        if DEFAULT_PORT in port_names:
            return DEFAULT_PORT
        return max(port_names, key=com_sort_key)

    def build_layout(self):
        controls = tk.Frame(self, bg="#0f172a")
        controls.pack(fill="x", padx=24, pady=(20, 12))

        ttk.Label(controls, text="Port").pack(side="left")
        ttk.Entry(controls, textvariable=self.port, width=12).pack(side="left", padx=(6, 14))

        ttk.Label(controls, text="Baud").pack(side="left")
        ttk.Entry(controls, textvariable=self.baudrate, width=10).pack(side="left", padx=(6, 14))

        ttk.Label(controls, text="View").pack(side="left")
        field_box = ttk.Combobox(
            controls,
            textvariable=self.field,
            values=[key for key, _label in FIELDS],
            width=20,
            state="readonly",
        )
        field_box.pack(side="left", padx=(6, 14))
        field_box.bind("<<ComboboxSelected>>", lambda _event: self.refresh_grid())

        ttk.Checkbutton(controls, text="Flip X", variable=self.flip_x, command=self.refresh_grid).pack(side="left")
        ttk.Checkbutton(controls, text="Flip Y", variable=self.flip_y, command=self.refresh_grid).pack(side="left", padx=(8, 14))
        ttk.Checkbutton(controls, text="Demo data", variable=self.demo_mode).pack(side="left", padx=(0, 14))

        self.start_button = tk.Button(
            controls,
            text="start",
            command=self.start,
            bg="#111827",
            fg="#ffffff",
            activebackground="#1f2937",
            activeforeground="#ffffff",
            font=("Segoe UI", 11, "bold"),
            width=9,
            relief="solid",
            borderwidth=1,
        )
        self.start_button.pack(side="left", padx=(0, 8))

        self.stop_button = tk.Button(
            controls,
            text="stop",
            command=self.stop,
            bg="#111827",
            fg="#ffffff",
            activebackground="#1f2937",
            activeforeground="#ffffff",
            font=("Segoe UI", 11, "bold"),
            width=9,
            relief="solid",
            borderwidth=1,
            state="disabled",
        )
        self.stop_button.pack(side="left")

        info = tk.Frame(self, bg="#0f172a")
        info.pack(fill="x", padx=24, pady=(0, 12))

        self.status_label = tk.Label(
            info,
            text="Idle",
            bg="#0f172a",
            fg="#cbd5e1",
            font=("Segoe UI", 11, "bold"),
            anchor="w",
        )
        self.status_label.pack(side="left", fill="x", expand=True)

        self.frame_label = tk.Label(
            info,
            text="Frame --   Tick --   Resolution --",
            bg="#0f172a",
            fg="#ffffff",
            font=("Segoe UI", 11, "bold"),
            anchor="e",
        )
        self.frame_label.pack(side="right")

        self.grid = ZoneGrid(self)
        self.grid.pack(fill="both", expand=True, padx=24, pady=(0, 16))

        legend = tk.Frame(self, bg="#0f172a")
        legend.pack(fill="x", padx=24, pady=(0, 20))
        tk.Label(
            legend,
            text="Distance uses blue=far and red=close. Other fields use blue=low and red=high.",
            bg="#0f172a",
            fg="#cbd5e1",
            font=("Segoe UI", 10),
            anchor="w",
        ).pack(side="left")

    def start(self):
        if self.running:
            return

        try:
            baudrate = parse_int_var(self.baudrate, "Baud", minimum=1)
        except ValueError as exc:
            messagebox.showerror("Invalid settings", str(exc))
            self.status_label.configure(text=str(exc), fg="#dc2626")
            return

        self.running = True
        self.stop_event.clear()
        self.last_frame_time = None
        self.start_button.configure(state="disabled")
        self.stop_button.configure(state="normal")

        if self.demo_mode.get():
            self.status_label.configure(text="Demo data running", fg="#16a34a")
            self.after(100, self.emit_demo_frame)
            return

        if self.stream_port:
            self.reader = SocketLineReader("127.0.0.1", self.stream_port, self.input_queue, self.stop_event)
        else:
            self.reader = SerialReader(self.port.get().strip(), baudrate, self.input_queue, self.stop_event)
        self.reader.start()

    def stop(self):
        self.running = False
        self.stop_event.set()
        self.last_frame_time = None
        if self.reader:
            self.reader.close()
            self.reader = None
        self.start_button.configure(state="normal")
        self.stop_button.configure(state="disabled")
        self.status_label.configure(text="Stopped", fg="#cbd5e1")

    def emit_demo_frame(self):
        if not self.running or not self.demo_mode.get():
            return

        now = time.time()
        side = DEFAULT_GRID_SIDE
        resolution = side * side
        distances = []
        for row in range(side):
            for col in range(side):
                wave = 1000 + 650 * math.sin(now * 0.8 + row * 0.35 + col * 0.45)
                distances.append(max(0.0, min(4000.0, wave + random.random() * 90)))

        payload = {
            "frame": int(now * 10) % 100000,
            "tick_ms": int(now * 1000) % 1000000,
            "resolution": resolution,
            "distance_mm": distances,
            "target_status": [5 if value < 3500 else 255 for value in distances],
            "nb_target_detected": [1 if value < 3500 else 0 for value in distances],
            "signal_per_spad": [max(0.0, 1800 - value * 0.28 + random.random() * 120) for value in distances],
            "ambient_per_spad": [10 + random.random() * 25 for _ in distances],
            "range_sigma_mm": [5 + random.random() * 20 for _ in distances],
            "reflectance": [15 + random.random() * 55 for _ in distances],
        }
        self.update_frame(payload)
        self.after(250, self.emit_demo_frame)

    def process_queue(self):
        while True:
            try:
                message_type, payload = self.input_queue.get_nowait()
            except queue.Empty:
                break

            if message_type == "line":
                try:
                    frame = parse_calibration_line(payload)
                except ValueError as exc:
                    if str(exc) == "status line":
                        self.status_label.configure(text=payload, fg="#cbd5e1")
                        continue
                    self.status_label.configure(text=f"Bad frame: {exc}", fg="#dc2626")
                    continue
                self.last_frame_time = time.time()
                self.status_label.configure(text="Calibration frame detected", fg="#16a34a")
                self.update_frame(frame)
            elif message_type == "status":
                self.status_label.configure(text=payload, fg="#cbd5e1")
            elif message_type == "error":
                self.status_label.configure(text=payload, fg="#dc2626")
                messagebox.showerror("Serial error", payload)
                self.stop()

        self.update_status_from_timeout()
        self.after(50, self.process_queue)

    def update_status_from_timeout(self):
        if not self.running or self.demo_mode.get() or self.last_frame_time is None:
            return
        if time.time() - self.last_frame_time >= PRESSURE_LOST_TIMEOUT_SECONDS:
            self.status_label.configure(text="No calibration frame detected", fg="#dc2626")

    def update_frame(self, frame):
        self.frame_data = frame
        self.frame_label.configure(
            text=f"Frame {frame['frame']}   Tick {frame['tick_ms']} ms   Resolution {frame['resolution']}"
        )
        self.refresh_grid()

    def refresh_grid(self):
        if self.frame_data is None:
            return
        self.grid.update_values(self.frame_data, self.field.get(), self.flip_x.get(), self.flip_y.get())


def main():
    parser = argparse.ArgumentParser(description="VL53L5CX single sensor calibration GUI")
    parser.add_argument("--port", default=None, help="Serial port, for example COM13. Defaults to COM13 when available.")
    parser.add_argument("--baud", type=int, default=DEFAULT_BAUD, help="Serial baud rate")
    parser.add_argument("--demo", action="store_true", help="Run without hardware using generated data")
    parser.add_argument("--stream-port", type=int, help="Local shared stream port from the app switcher")
    parser.add_argument("--auto-start", action="store_true", help="Start immediately after opening")
    args = parser.parse_args()

    app = CalibrationGui(args.port, args.baud, args.demo, args.stream_port, args.auto_start)
    app.mainloop()


if __name__ == "__main__":
    main()
