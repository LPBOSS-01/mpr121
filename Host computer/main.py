import queue
import re
import threading
import time
import tkinter as tk
from collections import deque
from tkinter import messagebox, ttk

import serial
from serial.tools import list_ports

from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg, NavigationToolbar2Tk
from matplotlib.figure import Figure


CHANNEL_COUNT = 12
MAX_POINTS = 500
LINE_RE = re.compile(
    r"ELE(?P<ch>\d{2})\s+raw=\s*(?P<raw>-?\d+)\s+baseline=\s*(?P<baseline>-?\d+)\s+diff=\s*(?P<diff>-?\d+)"
)


class SerialReader(threading.Thread):
    def __init__(self, port, baudrate, out_queue, stop_event):
        super().__init__(daemon=True)
        self.port = port
        self.baudrate = baudrate
        self.out_queue = out_queue
        self.stop_event = stop_event
        self.ser = None
        self.frame = {}

    def run(self):
        try:
            self.ser = serial.Serial(self.port, self.baudrate, timeout=0.2)
            self.out_queue.put(("status", f"Connected: {self.port} @ {self.baudrate}"))
            while not self.stop_event.is_set():
                raw_line = self.ser.readline()
                if not raw_line:
                    continue
                line = raw_line.decode("utf-8", errors="ignore").strip()
                self._parse_line(line)
        except Exception as exc:
            self.out_queue.put(("error", str(exc)))
        finally:
            if self.ser and self.ser.is_open:
                self.ser.close()
            self.out_queue.put(("status", "Disconnected"))

    def _parse_line(self, line):
        if not line:
            self._emit_frame()
            return

        match = LINE_RE.search(line)
        if not match:
            return

        ch = int(match.group("ch"))
        if not 0 <= ch < CHANNEL_COUNT:
            return

        self.frame[ch] = {
            "raw": int(match.group("raw")),
            "baseline": int(match.group("baseline")),
            "diff": int(match.group("diff")),
        }

        if len(self.frame) == CHANNEL_COUNT:
            self._emit_frame()

    def _emit_frame(self):
        if not self.frame:
            return

        frame = {
            ch: self.frame.get(ch, {"raw": None, "baseline": None, "diff": None})
            for ch in range(CHANNEL_COUNT)
        }
        self.frame = {}
        self.out_queue.put(("frame", frame))


class Mpr121Viewer(tk.Tk):
    def __init__(self):
        super().__init__()
        self.title("MPR121 Raw Viewer")
        self.geometry("1280x820")

        self.msg_queue = queue.Queue()
        self.stop_event = threading.Event()
        self.reader = None
        self.sample_index = 0

        self.x_data = deque(maxlen=MAX_POINTS)
        self.data = {
            metric: [deque(maxlen=MAX_POINTS) for _ in range(CHANNEL_COUNT)]
            for metric in ("raw", "baseline", "diff")
        }
        self.latest = {
            ch: {"raw": "", "baseline": "", "diff": ""}
            for ch in range(CHANNEL_COUNT)
        }

        self.channel_vars = [tk.BooleanVar(value=True) for _ in range(CHANNEL_COUNT)]
        self.metric_vars = {
            "raw": tk.BooleanVar(value=True),
            "baseline": tk.BooleanVar(value=True),
            "diff": tk.BooleanVar(value=True),
        }
        self.scale_vars = {
            "raw_min": tk.StringVar(value="0"),
            "raw_max": tk.StringVar(value="1024"),
            "baseline_min": tk.StringVar(value="0"),
            "baseline_max": tk.StringVar(value="1024"),
            "diff_min": tk.StringVar(value="-100"),
            "diff_max": tk.StringVar(value="100"),
        }

        self._build_ui()
        self._refresh_ports()
        self._poll_queue()
        self.protocol("WM_DELETE_WINDOW", self._on_close)

    def _build_ui(self):
        root = ttk.Frame(self, padding=8)
        root.pack(fill=tk.BOTH, expand=True)

        left = ttk.Frame(root, width=260)
        left.pack(side=tk.LEFT, fill=tk.Y, padx=(0, 8))
        left.pack_propagate(False)

        right = ttk.Frame(root)
        right.pack(side=tk.RIGHT, fill=tk.BOTH, expand=True)

        self._build_serial_panel(left)
        self._build_channel_panel(left)
        self._build_metric_panel(left)
        self._build_scale_panel(left)
        self._build_table(left)
        self._build_plot(right)

    def _build_serial_panel(self, parent):
        box = ttk.LabelFrame(parent, text="Serial", padding=8)
        box.pack(fill=tk.X, pady=(0, 8))

        ttk.Label(box, text="Port").grid(row=0, column=0, sticky=tk.W)
        self.port_var = tk.StringVar()
        self.port_combo = ttk.Combobox(box, textvariable=self.port_var, width=16, state="readonly")
        self.port_combo.grid(row=0, column=1, sticky=tk.EW, padx=(6, 0))

        ttk.Label(box, text="Baud").grid(row=1, column=0, sticky=tk.W, pady=(6, 0))
        self.baud_var = tk.StringVar(value="115200")
        ttk.Entry(box, textvariable=self.baud_var, width=18).grid(row=1, column=1, sticky=tk.EW, padx=(6, 0), pady=(6, 0))

        btns = ttk.Frame(box)
        btns.grid(row=2, column=0, columnspan=2, sticky=tk.EW, pady=(8, 0))
        ttk.Button(btns, text="Refresh", command=self._refresh_ports).pack(side=tk.LEFT, fill=tk.X, expand=True)
        self.connect_btn = ttk.Button(btns, text="Connect", command=self._toggle_serial)
        self.connect_btn.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=(6, 0))

        self.status_var = tk.StringVar(value="Idle")
        ttk.Label(box, textvariable=self.status_var).grid(row=3, column=0, columnspan=2, sticky=tk.W, pady=(8, 0))
        box.columnconfigure(1, weight=1)

    def _build_channel_panel(self, parent):
        box = ttk.LabelFrame(parent, text="Channels", padding=8)
        box.pack(fill=tk.X, pady=(0, 8))

        actions = ttk.Frame(box)
        actions.grid(row=0, column=0, columnspan=3, sticky=tk.EW, pady=(0, 6))
        ttk.Button(actions, text="All", command=lambda: self._set_all_channels(True)).pack(side=tk.LEFT, fill=tk.X, expand=True)
        ttk.Button(actions, text="None", command=lambda: self._set_all_channels(False)).pack(side=tk.LEFT, fill=tk.X, expand=True, padx=(6, 0))

        for ch in range(CHANNEL_COUNT):
            row = ch // 3 + 1
            col = ch % 3
            ttk.Checkbutton(
                box,
                text=f"ELE{ch:02d}",
                variable=self.channel_vars[ch],
                command=self._apply_visibility,
            ).grid(row=row, column=col, sticky=tk.W, padx=(0, 6))

    def _build_metric_panel(self, parent):
        box = ttk.LabelFrame(parent, text="Metrics", padding=8)
        box.pack(fill=tk.X, pady=(0, 8))

        for col, metric in enumerate(("raw", "baseline", "diff")):
            ttk.Checkbutton(
                box,
                text=metric,
                variable=self.metric_vars[metric],
                command=self._apply_visibility,
            ).grid(row=0, column=col, sticky=tk.W, padx=(0, 8))

    def _build_scale_panel(self, parent):
        box = ttk.LabelFrame(parent, text="Scale", padding=8)
        box.pack(fill=tk.X, pady=(0, 8))

        for row, metric in enumerate(("raw", "baseline", "diff")):
            ttk.Label(box, text=metric).grid(row=row, column=0, sticky=tk.W)
            ttk.Entry(box, textvariable=self.scale_vars[f"{metric}_min"], width=7).grid(row=row, column=1, padx=(6, 2), pady=2)
            ttk.Entry(box, textvariable=self.scale_vars[f"{metric}_max"], width=7).grid(row=row, column=2, padx=(2, 0), pady=2)

        ttk.Button(box, text="Apply Scale", command=self._apply_scale).grid(row=3, column=0, columnspan=3, sticky=tk.EW, pady=(6, 0))

    def _build_table(self, parent):
        box = ttk.LabelFrame(parent, text="Latest", padding=8)
        box.pack(fill=tk.BOTH, expand=True)

        self.tree = ttk.Treeview(box, columns=("raw", "baseline", "diff"), show="headings", height=12)
        for col in ("raw", "baseline", "diff"):
            self.tree.heading(col, text=col)
            self.tree.column(col, width=70, anchor=tk.E)
        self.tree.pack(fill=tk.BOTH, expand=True)

        for ch in range(CHANNEL_COUNT):
            self.tree.insert("", tk.END, iid=str(ch), values=("", "", ""))

    def _build_plot(self, parent):
        self.fig = Figure(figsize=(9, 7), dpi=100)
        self.axes = {
            "raw": self.fig.add_subplot(311),
            "baseline": self.fig.add_subplot(312),
            "diff": self.fig.add_subplot(313),
        }
        self.lines = {metric: [] for metric in self.axes}

        for metric, ax in self.axes.items():
            ax.set_title(metric)
            ax.grid(True, alpha=0.25)
            for ch in range(CHANNEL_COUNT):
                line, = ax.plot([], [], linewidth=1.2, label=f"ELE{ch:02d}")
                self.lines[metric].append(line)

        self.axes["diff"].set_xlabel("frame")
        self.fig.tight_layout()
        self.canvas = FigureCanvasTkAgg(self.fig, master=parent)
        self.canvas.draw()
        self.canvas.get_tk_widget().pack(fill=tk.BOTH, expand=True)

        toolbar = NavigationToolbar2Tk(self.canvas, parent)
        toolbar.update()
        self._apply_scale()
        self._apply_visibility()

    def _refresh_ports(self):
        ports = [port.device for port in list_ports.comports()]
        self.port_combo["values"] = ports
        if ports and not self.port_var.get():
            self.port_var.set(ports[0])

    def _toggle_serial(self):
        if self.reader and self.reader.is_alive():
            self._disconnect()
        else:
            self._connect()

    def _connect(self):
        port = self.port_var.get().strip()
        if not port:
            messagebox.showwarning("Serial", "Select a serial port first.")
            return

        try:
            baudrate = int(self.baud_var.get())
        except ValueError:
            messagebox.showwarning("Serial", "Baudrate must be an integer.")
            return

        self.stop_event.clear()
        self.reader = SerialReader(port, baudrate, self.msg_queue, self.stop_event)
        self.reader.start()
        self.connect_btn.configure(text="Disconnect")

    def _disconnect(self):
        self.stop_event.set()
        self.connect_btn.configure(text="Connect")

    def _poll_queue(self):
        try:
            while True:
                kind, payload = self.msg_queue.get_nowait()
                if kind == "frame":
                    self._add_frame(payload)
                elif kind == "status":
                    self.status_var.set(payload)
                    if payload == "Disconnected":
                        self.connect_btn.configure(text="Connect")
                elif kind == "error":
                    self.status_var.set(payload)
                    self.connect_btn.configure(text="Connect")
        except queue.Empty:
            pass
        self.after(20, self._poll_queue)

    def _add_frame(self, frame):
        self.sample_index += 1
        self.x_data.append(self.sample_index)

        for ch in range(CHANNEL_COUNT):
            values = frame[ch]
            for metric in ("raw", "baseline", "diff"):
                self.data[metric][ch].append(values[metric])
                self.latest[ch][metric] = values[metric]

            self.tree.item(
                str(ch),
                values=(
                    self.latest[ch]["raw"],
                    self.latest[ch]["baseline"],
                    self.latest[ch]["diff"],
                ),
            )

        self._redraw()

    def _redraw(self):
        x = list(self.x_data)
        for metric, ax in self.axes.items():
            for ch in range(CHANNEL_COUNT):
                self.lines[metric][ch].set_data(x, list(self.data[metric][ch]))
            if x:
                ax.set_xlim(max(0, x[-1] - MAX_POINTS), x[-1] + 1)
        self.canvas.draw_idle()

    def _set_all_channels(self, value):
        for var in self.channel_vars:
            var.set(value)
        self._apply_visibility()

    def _apply_visibility(self):
        for metric in ("raw", "baseline", "diff"):
            metric_visible = self.metric_vars[metric].get()
            self.axes[metric].set_visible(metric_visible)
            for ch, line in enumerate(self.lines[metric]):
                line.set_visible(metric_visible and self.channel_vars[ch].get())
        self.canvas.draw_idle()

    def _apply_scale(self):
        try:
            for metric, ax in self.axes.items():
                y_min = float(self.scale_vars[f"{metric}_min"].get())
                y_max = float(self.scale_vars[f"{metric}_max"].get())
                if y_min >= y_max:
                    raise ValueError(f"{metric} min must be less than max")
                ax.set_ylim(y_min, y_max)
            self.canvas.draw_idle()
        except ValueError as exc:
            messagebox.showwarning("Scale", str(exc))

    def _on_close(self):
        self._disconnect()
        self.destroy()


if __name__ == "__main__":
    app = Mpr121Viewer()
    app.mainloop()
