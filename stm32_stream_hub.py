import socket
import threading
import time

try:
    import serial
except ImportError:
    serial = None


class SerialBroadcastHub:
    def __init__(self, port, baudrate, host="127.0.0.1"):
        self.port = port
        self.baudrate = baudrate
        self.host = host
        self.server = None
        self.server_port = 0
        self.clients = []
        self.lock = threading.Lock()
        self.stop_event = threading.Event()
        self.accept_thread = None
        self.serial_thread = None
        self.status = "Stopped"

    def start(self):
        if serial is None:
            raise RuntimeError("pyserial is not installed")

        self.stop()
        self.stop_event.clear()
        self.server = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.server.bind((self.host, 0))
        self.server.listen()
        self.server.settimeout(0.25)
        self.server_port = self.server.getsockname()[1]

        self.accept_thread = threading.Thread(target=self._accept_loop, daemon=True)
        self.serial_thread = threading.Thread(target=self._serial_loop, daemon=True)
        self.accept_thread.start()
        self.serial_thread.start()
        self.status = f"Hub running on {self.host}:{self.server_port}"
        return self.server_port

    def stop(self):
        self.stop_event.set()
        if self.server is not None:
            try:
                self.server.close()
            except OSError:
                pass
            self.server = None

        with self.lock:
            clients = self.clients
            self.clients = []

        for client in clients:
            try:
                client.close()
            except OSError:
                pass

        self.server_port = 0
        self.status = "Stopped"

    def _accept_loop(self):
        while not self.stop_event.is_set():
            try:
                client, _address = self.server.accept()
            except socket.timeout:
                continue
            except OSError:
                break

            client.settimeout(0.25)
            with self.lock:
                self.clients.append(client)

    def _serial_loop(self):
        try:
            with serial.Serial(self.port, self.baudrate, timeout=0.2) as connection:
                self.status = f"Reading {self.port} at {self.baudrate}"
                time.sleep(0.2)
                while not self.stop_event.is_set():
                    raw_line = connection.readline()
                    if raw_line:
                        self.broadcast(raw_line)
        except Exception as exc:
            self.status = f"Serial hub error: {exc}"
            self.broadcast(f"hub_error,{exc}\n".encode("utf-8", errors="replace"))

    def broadcast(self, raw_line):
        with self.lock:
            clients = list(self.clients)

        dead_clients = []
        for client in clients:
            try:
                client.sendall(raw_line if raw_line.endswith(b"\n") else raw_line + b"\n")
            except OSError:
                dead_clients.append(client)

        if dead_clients:
            with self.lock:
                self.clients = [client for client in self.clients if client not in dead_clients]
