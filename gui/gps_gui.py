"""Live display of the GPS / IMU logger's CSV stream over USB or Bluetooth.

Fails gracefully: no COM ports, a port that won't open, a port with no data, or a cable
pulled mid-stream all show a message and return to the main screen.
"""

import queue
import threading
import time
import tkinter as tk
from tkinter import messagebox, ttk

import serial
from serial.tools import list_ports

BAUD = 115200
OPEN_TIMEOUT_S = 6.0     # a dead Bluetooth port can block in open() for a long time
NO_DATA_TIMEOUT_S = 4.0  # port opened but no CSV rows arrive
POLL_MS = 50             # GUI refresh period

# Column names written by the firmware (logger.ino). Used until the header row is
# seen, because connecting mid-stream means the header that was sent at power-up is missed.
KNOWN_HEADER = [
    "Date", "Time", "Satellites", "Latitude", "Longitude", "Elevation MSL (m)",
    "X Accel (m/s^2)", "Y Accel (m/s^2)", "Z Accel (m/s^2)",
    "X Mag (uT)", "Y Mag (uT)", "Z Mag (uT)",
    "X Gyro (rad/s)", "Y Gyro (rad/s)", "Z Gyro (rad/s)",
    "Fix Quality", "HDOP", "Battery (V)", "Uptime (s)",
]

# (label, CSV column, decimals)
GPS_FIELDS = [
    ("Latitude (°)",        "Latitude",          6),
    ("Longitude (°)",       "Longitude",         6),
    ("Elevation, MSL (m)",  "Elevation MSL (m)", 1),
    ("Satellites",          "Satellites",        0),
]
IMU_ROWS = [
    ("Angular velocity (rad/s)", ["X Gyro (rad/s)", "Y Gyro (rad/s)", "Z Gyro (rad/s)"], 3),
    ("Acceleration (m/s²)",      ["X Accel (m/s^2)", "Y Accel (m/s^2)", "Z Accel (m/s^2)"], 3),
    ("Magnetic field (µT)",      ["X Mag (uT)", "Y Mag (uT)", "Z Mag (uT)"], 2),
]
EMPTY = "—"


class SerialReader(threading.Thread):
    """Background thread; talks to the GUI only through the `out` queue. Messages:
       ("opened",)            port is open
       ("error", text)        could not open the port
       ("row", dict)          one parsed CSV row (column name -> string)
       ("lost", text)         port failed after it was open (cable pulled, BT dropped)
    """

    def __init__(self, port, baud, out):
        super().__init__(daemon=True)
        self.port, self.baud, self.out = port, baud, out
        self.stop_event = threading.Event()
        self.header = list(KNOWN_HEADER)
        self.ser = None

    def stop(self):
        self.stop_event.set()

    def run(self):
        try:
            self.ser = serial.Serial(self.port, self.baud, timeout=0.5)
        except (serial.SerialException, OSError, ValueError) as e:
            self.out.put(("error", str(e)))
            return
        if self.stop_event.is_set():          # GUI gave up while open() was blocking
            self._close()
            return
        self.out.put(("opened",))

        buf = b""
        try:
            while not self.stop_event.is_set():
                chunk = self.ser.read(self.ser.in_waiting or 1)
                if not chunk:
                    continue
                buf += chunk
                while b"\n" in buf:
                    line, buf = buf.split(b"\n", 1)
                    self._handle(line.decode("ascii", errors="ignore").strip())
                if len(buf) > 4096:           # garbage with no newlines
                    buf = b""
        except (serial.SerialException, OSError) as e:
            if not self.stop_event.is_set():
                self.out.put(("lost", str(e) or "connection lost"))
        finally:
            self._close()

    def _handle(self, line):
        if not line or line.startswith("#"):  # blank or firmware event line
            return
        fields = line.split(",")
        if fields[0] == "Date":               # header row: use it from now on
            self.header = [f.strip() for f in fields]
            return
        if len(fields) != len(self.header):   # partial line from connecting mid-row
            return
        self.out.put(("row", dict(zip(self.header, fields))))

    def _close(self):
        try:
            if self.ser is not None:
                self.ser.close()
        except Exception:
            pass


class App(tk.Tk):
    def __init__(self):
        super().__init__()
        self.title("ECEN 4013 GPS / IMU Logger")
        self.minsize(700, 470)
        self.protocol("WM_DELETE_WINDOW", self.quit_app)

        style = ttk.Style(self)
        if "vista" in style.theme_names():
            style.theme_use("vista")
        style.configure("Value.TLabel", font=("Consolas", 16))
        style.configure("Title.TLabel", font=("Segoe UI", 18, "bold"))
        style.configure("Status.TLabel", foreground="#555")

        self.q = queue.Queue()
        self.reader = None
        self.state = "main"         # main | opening | streaming
        self.state_since = 0.0
        self.last_row_time = 0.0
        self.row_times = []
        self.port_map = {}

        container = ttk.Frame(self, padding=16)
        container.pack(fill="both", expand=True)
        self.main_frame = self._build_main(container)
        self.display_frame = self._build_display(container)
        self.show_main()
        self.after(POLL_MS, self.poll)

    def _build_main(self, parent):
        f = ttk.Frame(parent)
        ttk.Label(f, text="GPS / IMU Logger", style="Title.TLabel").pack(pady=(10, 4))
        ttk.Label(f, text="Connect the device by USB (or pair it over Bluetooth), "
                          "pick its COM port, then press Start Display.",
                  wraplength=520, justify="center").pack(pady=(0, 18))

        row = ttk.Frame(f)
        row.pack(pady=6)
        ttk.Label(row, text="COM port:").pack(side="left", padx=(0, 8))
        self.port_var = tk.StringVar()
        self.port_combo = ttk.Combobox(row, textvariable=self.port_var, width=46, state="readonly")
        self.port_combo.pack(side="left")
        ttk.Button(row, text="Refresh", command=self.refresh_ports).pack(side="left", padx=8)

        btns = ttk.Frame(f)
        btns.pack(pady=24)
        ttk.Button(btns, text="Start Display", width=18, command=self.start_display).pack(side="left", padx=8)
        ttk.Button(btns, text="Quit", width=12, command=self.quit_app).pack(side="left", padx=8)

        self.main_status = ttk.Label(f, text="", style="Status.TLabel")
        self.main_status.pack(pady=4)
        return f

    def _build_display(self, parent):
        f = ttk.Frame(parent)

        top = ttk.Frame(f)
        top.pack(fill="x")
        self.conn_label = ttk.Label(top, text="", style="Status.TLabel")
        self.conn_label.pack(side="left")
        self.fix_label = tk.Label(top, text="", font=("Segoe UI", 11, "bold"), padx=10, pady=2)
        self.fix_label.pack(side="right")

        gps = ttk.LabelFrame(f, text=" GPS ", padding=12)
        gps.pack(fill="x", pady=(10, 8))
        self.gps_vals = {}
        for r, (label, col, _) in enumerate(GPS_FIELDS):
            ttk.Label(gps, text=label).grid(row=r // 2, column=(r % 2) * 2, sticky="w", pady=4)
            v = ttk.Label(gps, text=EMPTY, style="Value.TLabel", width=11, anchor="e")
            v.grid(row=r // 2, column=(r % 2) * 2 + 1, sticky="e", padx=(8, 28), pady=4)
            self.gps_vals[col] = v
        for c in (0, 2):
            gps.columnconfigure(c, weight=1)
        ttk.Label(gps, text="Elevation is height above mean sea level (geoid model).",
                  style="Status.TLabel").grid(row=2, column=0, columnspan=4, sticky="w", pady=(6, 0))

        imu = ttk.LabelFrame(f, text=" IMU ", padding=12)
        imu.pack(fill="x", pady=8)
        for c, axis in enumerate(["X", "Y", "Z"]):
            ttk.Label(imu, text=axis, font=("Segoe UI", 11, "bold"), anchor="e", width=10).grid(
                row=0, column=c + 1, sticky="e", padx=6)
        self.imu_vals = {}
        for r, (label, cols, _) in enumerate(IMU_ROWS, start=1):
            ttk.Label(imu, text=label, width=24).grid(row=r, column=0, sticky="w", pady=4)
            for c, col in enumerate(cols):
                v = ttk.Label(imu, text=EMPTY, style="Value.TLabel", width=10, anchor="e")
                v.grid(row=r, column=c + 1, sticky="e", padx=6, pady=4)
                self.imu_vals[col] = v

        btns = ttk.Frame(f)
        btns.pack(pady=(14, 0))
        ttk.Button(btns, text="End Display", width=18, command=self.end_display).pack(side="left", padx=8)
        ttk.Button(btns, text="Quit", width=12, command=self.quit_app).pack(side="left", padx=8)
        return f

    def show_main(self):
        self.display_frame.pack_forget()
        self.main_frame.pack(fill="both", expand=True)
        self.state = "main"
        self.refresh_ports()

    def show_display(self):
        self.main_frame.pack_forget()
        self.display_frame.pack(fill="both", expand=True)
        for v in list(self.gps_vals.values()) + list(self.imu_vals.values()):
            v.config(text=EMPTY)
        self.fix_label.config(text="", bg=self.cget("bg"))

    def refresh_ports(self):
        ports = sorted(list_ports.comports(), key=lambda p: p.device)
        self.port_map = {f"{p.device} - {p.description}": p.device for p in ports}
        names = list(self.port_map)
        self.port_combo["values"] = names
        if self.port_var.get() not in names:
            # Prefer the Feather (USB serial) if it's there
            usb = [n for n in names if "usb" in n.lower() and "bluetooth" not in n.lower()]
            self.port_var.set(usb[0] if usb else (names[0] if names else ""))
        self.main_status.config(text="" if names else
                                "No COM ports found. Plug in the device and press Refresh.")

    def start_display(self):
        choice = self.port_var.get()
        port = self.port_map.get(choice, choice)
        if not port:
            messagebox.showerror("No COM port", "No COM port selected.\n\n"
                                 "Plug in the device (or pair it over Bluetooth) and press Refresh.")
            return
        self._drain_queue()
        self.reader = SerialReader(port, BAUD, self.q)
        self.reader.start()
        self.state = "opening"
        self.state_since = time.monotonic()
        self.last_row_time = 0.0
        self.row_times = []
        self.port_name = port
        self.show_display()
        self.conn_label.config(text=f"Opening {port}…")

    def end_display(self):
        self._stop_reader()
        self.show_main()

    def fail(self, title, text):
        """Stop streaming, explain what happened, go back to the main screen."""
        self._stop_reader()
        self.show_main()
        messagebox.showerror(title, text)

    def quit_app(self):
        self._stop_reader()
        self.destroy()

    def _stop_reader(self):
        if self.reader is not None:
            self.reader.stop()
            self.reader.join(timeout=1.0)   # daemon thread: never blocks app exit
            self.reader = None
        self._drain_queue()

    def _drain_queue(self):
        try:
            while True:
                self.q.get_nowait()
        except queue.Empty:
            pass

    def poll(self):
        try:
            self._poll_once()
        finally:
            if self.winfo_exists():
                self.after(POLL_MS, self.poll)

    def _poll_once(self):
        if self.state == "main":
            return
        latest = None
        now = time.monotonic()
        while True:
            try:
                msg = self.q.get_nowait()
            except queue.Empty:
                break
            kind = msg[0]
            if kind == "opened":
                self.state = "streaming"
                self.state_since = now
                self.conn_label.config(text=f"Connected to {self.port_name}. Waiting for data…")
            elif kind == "error":
                self.fail("Could not open port",
                          f"Could not open {self.port_name}.\n\n{msg[1]}\n\n"
                          "Check the device is connected and no other program "
                          "(Serial Monitor, PuTTY) is using the port.")
                return
            elif kind == "lost":
                self.fail("Connection lost",
                          f"The data stream from {self.port_name} stopped.\n\n{msg[1]}\n\n"
                          "Reconnect the device and press Start Display.")
                return
            elif kind == "row":
                latest = msg[1]
                self.last_row_time = now
                self.row_times.append(now)

        if self.state == "opening" and now - self.state_since > OPEN_TIMEOUT_S:
            self.fail("Could not open port",
                      f"{self.port_name} did not open within {OPEN_TIMEOUT_S:.0f} s.\n\n"
                      "For Bluetooth, use the 'Outgoing' COM port and make sure the "
                      "device is powered on.")
            return

        if self.state == "streaming":
            silent_for = now - (self.last_row_time or self.state_since)
            if silent_for > NO_DATA_TIMEOUT_S:
                what = "No data was received" if not self.last_row_time else "Data stopped arriving"
                self.fail("No data stream",
                          f"{what} from {self.port_name} for {NO_DATA_TIMEOUT_S:.0f} s.\n\n"
                          "Make sure this is the device's port and the device is powered on.")
                return

        if latest is not None:
            self._show_row(latest)
        if self.state == "streaming" and self.last_row_time:
            self.row_times = [t for t in self.row_times if now - t <= 2.0]
            rate = len(self.row_times) / 2.0
            self.conn_label.config(text=f"Connected to {self.port_name}  ·  {rate:.1f} updates/s")

    def _show_row(self, row):
        for _, col, dec in GPS_FIELDS:
            self.gps_vals[col].config(text=fmt(row.get(col), dec))
        for _, cols, dec in IMU_ROWS:
            for col in cols:
                self.imu_vals[col].config(text=fmt(row.get(col), dec))

        fixq = row.get("Fix Quality", "").strip()
        locked = (fixq not in ("", "0")) if "Fix Quality" in row else bool(row.get("Latitude", "").strip())
        if locked:
            self.fix_label.config(text="GPS LOCKED", bg="#2e7d32", fg="white")
        else:
            self.fix_label.config(text="GPS SEARCHING", bg="#f9a825", fg="black")


def fmt(value, decimals):
    """Format one CSV field with fixed decimals; empty or bad values show a dash."""
    if value is None or not value.strip():
        return EMPTY
    try:
        x = float(value)
    except ValueError:
        return EMPTY
    if decimals == 0:
        return str(int(round(x)))
    s = f"{x:.{decimals}f}"
    return "0." + "0" * decimals if s.lstrip("-") == "0." + "0" * decimals else s


if __name__ == "__main__":
    App().mainloop()
