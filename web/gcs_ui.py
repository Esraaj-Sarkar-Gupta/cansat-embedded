import os
import csv
import sys
import time
import math
import random
from datetime import datetime
from collections import deque
import serial
import serial.tools.list_ports

from PySide6.QtCore import Qt, QThread, Signal, QPointF, QMargins, QUrl
from PySide6.QtGui import QPainter, QColor, QFont, QDesktopServices
from PySide6.QtWidgets import (
    QApplication, QMainWindow, QWidget, QVBoxLayout, QHBoxLayout,
    QGridLayout, QLabel, QPushButton, QComboBox, QTextEdit, QFrame,
    QLineEdit, QGroupBox, QSizePolicy
)
from PySide6.QtCharts import QChart, QChartView, QLineSeries, QValueAxis


CSV_COLUMNS = [
    "PC_Time", "Elapsed_s", "Author", "Mode", "Packet", "Cmd_count",
    "Rel_alt_m", "GPS_rel_alt_m", "VSpeed_mps", "Pressure_hPa", "BMP_temp_C", "Temperature_C",
    "Battery_V", "Current_mA",
    "Ax_g", "Ay_g", "Az_g", "Atotal_g",
    "Gx_dps", "Gy_dps", "Gz_dps",
    "Roll_deg", "Pitch_deg", "Heading_deg",
    "Mx_uT", "My_uT", "Mz_uT",
    "Sats", "Lat", "Lon", "GPS_alt_m", "HDOP"
]


# ==========================================
# 1. SERIAL WORKER (MATCHES main_2.c UART)
# ==========================================
class SerialWorker(QThread):
    telemetry_received = Signal(float, dict)   # (elapsed_sec, parsed_dict)
    log_received = Signal(str, str)            # (level_color, message)
    status_changed = Signal(str)

    def __init__(self, port: str, baudrate: int = 115200, simulate: bool = False):
        super().__init__()
        self.port = port
        self.baudrate = baudrate
        self.simulate = simulate
        self._running = True
        self.ser = None
        self.start_time = time.time()

    def reset_clock(self):
        self.start_time = time.time()

    def stop(self):
        self._running = False
        self.wait()

    def send_command(self, author: int, cmd_text: str):
        """Formats command as <author>,<command>\n per process_serial_command() in main_2.c"""
        cmd_clean = cmd_text.strip()
        if not cmd_clean:
            return
        framed = f"{author},{cmd_clean}\n"
        if self.ser and self.ser.is_open:
            self.ser.write(framed.encode("utf-8"))
        else:
            self.log_received.emit("#38BDF8", f"[SIM TX] {framed.strip()}")

    def parse_kv_telemetry(self, line: str) -> dict | None:
        """Parses 'Key:Value,Key:Value,...' emitted by emit_telemetry() in main_2.c"""
        if not line.startswith("Rel_alt_m:"):
            return None
        data = {}
        try:
            for item in line.split(","):
                if ":" not in item:
                    continue
                k, v = item.split(":", 1)
                if k in ("Sats", "Packet", "Mode", "Cmd_count", "Author", "HDOP"):
                    data[k] = int(v)
                else:
                    data[k] = float(v)
            return data if "Author" in data and "Packet" in data else None
        except ValueError:
            return None

    def run(self):
        if self.simulate:
            self.status_changed.emit("Connected (SIM - 4 Hz)")
            pkt = 0
            while self._running:
                t = time.time() - self.start_time
                pkt += 1
                alt = max(0.0, 450.0 - t * 4.2 + random.uniform(-0.5, 0.5))
                roll = 12.0 * math.sin(t * 0.8)
                pitch = 8.0 * math.cos(t * 0.6)
                heading = (t * 18.0) % 360.0
                sim_data = {
                    "Rel_alt_m": alt,
                    "GPS_rel_alt_m": alt + 1.2,
                    "VSpeed_mps": -4.2 + random.uniform(-0.3, 0.3),
                    "Pressure_hPa": 1013.25 - alt * 0.118,
                    "BMP_temp_C": 23.4 + (450.0 - alt) * 0.006,
                    "Battery_V": 7.42 - t * 0.001,
                    "Current_mA": 325.0 + random.uniform(-12, 12),
                    "Ax_g": math.sin(math.radians(pitch)),
                    "Ay_g": math.sin(math.radians(roll)),
                    "Az_g": math.cos(math.radians(roll)),
                    "Atotal_g": 1.0 + random.uniform(-0.04, 0.04),
                    "Gx_dps": random.uniform(-4, 4),
                    "Gy_dps": random.uniform(-4, 4),
                    "Gz_dps": 18.0 + random.uniform(-2, 2),
                    "Roll_deg": roll,
                    "Pitch_deg": pitch,
                    "Heading_deg": heading,
                    "Mx_uT": 28.0 * math.cos(math.radians(heading)),
                    "My_uT": -28.0 * math.sin(math.radians(heading)),
                    "Mz_uT": 42.0,
                    "Sats": 9,
                    "Lat": 30.1234560 + t * 0.000008,
                    "Lon": 76.1234560 + t * 0.000008,
                    "GPS_alt_m": alt + 1.2,
                    "HDOP": 0,
                    "Temperature_C": 23.4,
                    "Packet": pkt,
                    "Mode": 0,
                    "Cmd_count": 1,
                    "Author": 1,
                }
                self.telemetry_received.emit(t, sim_data)
                time.sleep(0.25)
            return

        try:
            self.ser = serial.Serial(self.port, self.baudrate, timeout=0.1)
            self.status_changed.emit(f"Connected: {self.port}")
            while self._running:
                raw_bytes = self.ser.readline()
                if not raw_bytes:
                    continue
                line = raw_bytes.decode("utf-8", errors="replace").strip()
                if not line:
                    continue

                t = time.time() - self.start_time
                parsed = self.parse_kv_telemetry(line)
                if parsed is not None:
                    self.telemetry_received.emit(t, parsed)
                elif line.startswith("ERROR:"):
                    self.log_received.emit("#F87171", line)
                elif line.startswith("REPLY:"):
                    self.log_received.emit("#4ADE80", line)
                elif line.startswith("TX:"):
                    self.log_received.emit("#38BDF8", line)
                else:
                    self.log_received.emit("#94A3B8", line)
        except serial.SerialException as e:
            self.status_changed.emit(f"Serial Error: {e}")
        finally:
            if self.ser and self.ser.is_open:
                self.ser.close()


# ==========================================
# 2. COMPACT SINGLE-PAGE CHART WIDGET
# ==========================================
class MultiTelemetryChart(QChartView):
    def __init__(self, title: str, y_label: str, series_specs: list[tuple[str, str]], max_points: int = 120):
        super().__init__()
        self.buffers = {}
        self.series_map = {}

        self.chart = QChart()
        self.chart.setTitle(title)
        self.chart.setTitleFont(QFont("Segoe UI", 8, QFont.Bold))
        self.chart.setTitleBrush(QColor("#F1F5F9"))
        self.chart.setBackgroundBrush(QColor("#1E293B"))
        self.chart.setMargins(QMargins(2, 1, 4, 1))
        self.chart.setBackgroundRoundness(4)

        self.chart.legend().setVisible(len(series_specs) > 1)
        self.chart.legend().setAlignment(Qt.AlignTop)
        self.chart.legend().setFont(QFont("Segoe UI", 7))
        self.chart.legend().setLabelColor(QColor("#CBD5E1"))
        self.chart.legend().layout().setContentsMargins(0, 0, 0, 0)

        axis_font = QFont("Segoe UI", 7)

        self.axis_x = QValueAxis()
        self.axis_x.setLabelsFont(axis_font)
        self.axis_x.setLabelsColor(QColor("#94A3B8"))
        self.axis_x.setGridLineColor(QColor("#334155"))
        self.axis_x.setTickCount(4)
        self.axis_x.setLabelFormat("%.0f")

        self.axis_y = QValueAxis()
        self.axis_y.setTitleText(y_label)
        self.axis_y.setTitleFont(axis_font)
        self.axis_y.setLabelsFont(axis_font)
        self.axis_y.setLabelsColor(QColor("#94A3B8"))
        self.axis_y.setTitleBrush(QColor("#94A3B8"))
        self.axis_y.setGridLineColor(QColor("#334155"))
        self.axis_y.setTickCount(4)

        self.chart.addAxis(self.axis_x, Qt.AlignBottom)
        self.chart.addAxis(self.axis_y, Qt.AlignLeft)

        for name, color_hex in series_specs:
            series = QLineSeries()
            series.setName(name)
            pen = series.pen()
            pen.setWidth(2)
            pen.setColor(QColor(color_hex))
            series.setPen(pen)
            self.chart.addSeries(series)
            series.attachAxis(self.axis_x)
            series.attachAxis(self.axis_y)
            self.series_map[name] = series
            self.buffers[name] = deque(maxlen=max_points)

        self.setChart(self.chart)
        self.setRenderHint(QPainter.Antialiasing)
        self.setMinimumHeight(105)
        self.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)

    def add_values(self, t_sec: float, values: dict[str, float]):
        all_ys = []
        min_x, max_x = t_sec, t_sec

        for name, val in values.items():
            if name not in self.buffers:
                continue
            buf = self.buffers[name]
            buf.append(QPointF(t_sec, val))
            self.series_map[name].replace(list(buf))
            if buf:
                min_x = min(min_x, buf[0].x())
                max_x = max(max_x, buf[-1].x())
                all_ys.extend(pt.y() for pt in buf)

        if max_x > min_x:
            self.axis_x.setRange(min_x, max_x)
        if all_ys:
            lo, hi = min(all_ys), max(all_ys)
            pad = max((hi - lo) * 0.12, 0.15)
            self.axis_y.setRange(lo - pad, hi + pad)

    def clear_all(self):
        for name, buf in self.buffers.items():
            buf.clear()
            self.series_map[name].clear()
        self.axis_x.setRange(0.0, 10.0)
        self.axis_y.setRange(0.0, 1.0)


# ==========================================
# 3. SINGLE-PAGE GROUND STATION UI
# ==========================================
class GroundStationUI(QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("PocketQube & CanSat Ground Control Station")
        self.resize(1380, 780)
        self.setStyleSheet("""
            QMainWindow, QWidget { background-color: #0F172A; color: #F8FAFC; font-family: 'Segoe UI', sans-serif; font-size: 11px; }
            QPushButton { background-color: #2563EB; color: white; border-radius: 3px; padding: 3px 8px; font-weight: bold; font-size: 11px; }
            QPushButton:hover { background-color: #1D4ED8; }
            QPushButton#danger { background-color: #DC2626; }
            QPushButton#danger:hover { background-color: #B91C1C; }
            QPushButton#success { background-color: #16A34A; }
            QPushButton#success:hover { background-color: #15803D; }
            QPushButton#warn { background-color: #D97706; }
            QPushButton#warn:hover { background-color: #B45309; }
            QComboBox, QLineEdit { background-color: #1E293B; border: 1px solid #334155; padding: 3px 6px; border-radius: 3px; color: #F8FAFC; }
            QTextEdit { background-color: #020617; border: 1px solid #334155; font-family: 'Consolas', monospace; font-size: 11px; }
            QGroupBox { border: 1px solid #334155; border-radius: 4px; margin-top: 6px; padding: 4px; font-weight: bold; font-size: 11px; }
            QGroupBox::title { subcontrol-origin: margin; left: 8px; padding: 0 3px; color: #94A3B8; }
        """)
        self.worker = None
        self.log_dir = os.path.join(os.path.dirname(os.path.abspath(__file__)), "logs")
        os.makedirs(self.log_dir, exist_ok=True)
        self.csv_file = None
        self.csv_writer = None
        self.logged_rows = 0

        self.setup_ui()

    def setup_ui(self):
        central = QWidget()
        self.setCentralWidget(central)
        root = QVBoxLayout(central)
        root.setContentsMargins(6, 4, 6, 4)
        root.setSpacing(4)

        # --- 1. TOP TOOLBAR (Connection, Filter, Logging & Reset) ---
        top = QHBoxLayout()
        top.setSpacing(5)
        self.port_combo = QComboBox()
        self.refresh_ports()

        self.baud_combo = QComboBox()
        self.baud_combo.addItems(["115200", "921600", "57600"])

        btn_refresh = QPushButton("Refresh")
        btn_refresh.clicked.connect(self.refresh_ports)

        self.btn_connect = QPushButton("Connect")
        self.btn_connect.clicked.connect(self.toggle_connection)

        btn_sim = QPushButton("Sim 4Hz")
        btn_sim.clicked.connect(lambda: self.start_worker(simulate=True))

        self.plot_filter = QComboBox()
        self.plot_filter.addItems(["All Vehicles", "PocketQube (1)", "CanSat (2)"])
        self.plot_filter.currentIndexChanged.connect(self.clear_plots)

        # CSV Logging Controls
        self.btn_log = QPushButton("Start CSV Log")
        self.btn_log.setObjectName("success")
        self.btn_log.clicked.connect(self.toggle_csv_logging)

        btn_open_logs = QPushButton("Logs Folder")
        btn_open_logs.clicked.connect(lambda: QDesktopServices.openUrl(QUrl.fromLocalFile(self.log_dir)))

        # Session Reset Control
        btn_reset = QPushButton("Reset Session")
        btn_reset.setObjectName("warn")
        btn_reset.clicked.connect(self.reset_session)

        self.lbl_log_status = QLabel("Log: OFF")
        self.lbl_log_status.setStyleSheet("color: #94A3B8; font-weight: bold;")

        self.lbl_status = QLabel("Disconnected")
        self.lbl_status.setStyleSheet("color: #94A3B8; font-weight: bold;")

        for w in [
            QLabel("Port:"), self.port_combo, QLabel("Baud:"), self.baud_combo,
            btn_refresh, self.btn_connect, btn_sim,
            QLabel("Filter:"), self.plot_filter,
            self.btn_log, btn_open_logs, btn_reset
        ]:
            top.addWidget(w)
        top.addStretch()
        top.addWidget(self.lbl_log_status)
        top.addWidget(QLabel("|"))
        top.addWidget(self.lbl_status)
        root.addLayout(top)

        # --- 2. COMPACT KPI STRIP ---
        kpi_row = QHBoxLayout()
        kpi_row.setSpacing(4)
        self.kpis = {}
        kpi_defs = [
            ("author_mode", "VEHICLE / MODE"),
            ("packet", "PKT / CMDS"),
            ("alt_vspd", "ALT / VSPEED"),
            ("press_temp", "PRESS / TEMP"),
            ("power", "BATT (V / mA)"),
            ("attitude", "ROLL / PITCH / HDG"),
            ("gnss_fix", "GNSS (SATS / ALT)"),
            ("gnss_pos", "LAT / LON"),
        ]
        for key, title in kpi_defs:
            card = QFrame()
            card.setStyleSheet("background-color: #1E293B; border-radius: 4px; padding: 2px 6px;")
            vb = QVBoxLayout(card)
            vb.setContentsMargins(2, 1, 2, 1)
            vb.setSpacing(0)
            t_lbl = QLabel(title)
            t_lbl.setStyleSheet("color: #94A3B8; font-size: 9px; font-weight: bold;")
            v_lbl = QLabel("--")
            v_lbl.setStyleSheet("color: #38BDF8; font-size: 11px; font-weight: bold;")
            vb.addWidget(t_lbl)
            vb.addWidget(v_lbl)
            kpi_row.addWidget(card)
            self.kpis[key] = v_lbl
        root.addLayout(kpi_row)

        # --- 3. UNIFIED 3x4 REAL-TIME PLOT MATRIX (ALL 12 CHARTS ON 1 PAGE) ---
        grid = QGridLayout()
        grid.setSpacing(4)

        self.chart_alt = MultiTelemetryChart("Altitude (Baro vs GPS)", "m",
                                             [("Rel_alt_m", "#38BDF8"), ("GPS_rel_alt_m", "#F59E0B")])
        self.chart_vspd = MultiTelemetryChart("Vertical Speed", "m/s", [("VSpeed_mps", "#22C55E")])
        self.chart_press = MultiTelemetryChart("Pressure", "hPa", [("Pressure_hPa", "#A855F7")])
        self.chart_temp = MultiTelemetryChart("Temperature", "°C", [("BMP_temp_C", "#F97316")])

        self.chart_att = MultiTelemetryChart("Attitude (R / P / H)", "deg",
                                             [("Roll_deg", "#EF4444"), ("Pitch_deg", "#22C55E"), ("Heading_deg", "#38BDF8")])
        self.chart_gyro = MultiTelemetryChart("Gyroscope", "deg/s",
                                              [("Gx_dps", "#EF4444"), ("Gy_dps", "#22C55E"), ("Gz_dps", "#3B82F6")])
        self.chart_accel = MultiTelemetryChart("Acceleration", "g",
                                               [("Ax_g", "#EF4444"), ("Ay_g", "#22C55E"), ("Az_g", "#3B82F6"), ("Atotal_g", "#EAB308")])
        self.chart_mag = MultiTelemetryChart("Magnetometer", "µT",
                                             [("Mx_uT", "#F43F5E"), ("My_uT", "#10B981"), ("Mz_uT", "#6366F1")])

        self.chart_volt = MultiTelemetryChart("Battery Voltage", "V", [("Battery_V", "#22C55E")])
        self.chart_curr = MultiTelemetryChart("Battery Current", "mA", [("Current_mA", "#F59E0B")])
        self.chart_lat = MultiTelemetryChart("GNSS Latitude", "deg", [("Lat", "#38BDF8")])
        self.chart_lon = MultiTelemetryChart("GNSS Longitude", "deg", [("Lon", "#A855F7")])

        charts = [
            self.chart_alt, self.chart_vspd, self.chart_press, self.chart_temp,
            self.chart_att, self.chart_gyro, self.chart_accel, self.chart_mag,
            self.chart_volt, self.chart_curr, self.chart_lat, self.chart_lon,
        ]
        for idx, ch in enumerate(charts):
            grid.addWidget(ch, idx // 4, idx % 4)

        root.addLayout(grid, stretch=1)

        # --- 4. COMPACT BOTTOM DOCK: COMMAND UPLINK & LOGS ---
        bottom = QHBoxLayout()
        bottom.setSpacing(6)

        cmd_box = QGroupBox("Command Uplink (<recipient>,<command>)")
        cmd_layout = QVBoxLayout(cmd_box)
        cmd_layout.setContentsMargins(6, 4, 6, 4)
        cmd_layout.setSpacing(4)

        btn_grid = QGridLayout()
        btn_grid.setSpacing(3)
        self.cmd_target = QComboBox()
        self.cmd_target.addItems(["1 (PocketQube)", "2 (CanSat)"])
        btn_grid.addWidget(self.cmd_target, 0, 0)

        quick_cmds = [
            ("Ping", "ping"),
            ("Sim Enable", "sim enable"),
            ("Sim Activate", "sim activate"),
            ("Sim Disable", "sim disable"),
            ("Calibrate", "calibrate pocketcube"),
            ("Deploy SP1", "mec deploy solar_panel_1"),
            ("Deploy SP2", "mec deploy solar_panel_2"),
            ("Deploy Boom", "mec deploy boom"),
            ("Cam Start", "cam start"),
        ]
        for i, (label, cmd) in enumerate(quick_cmds, start=1):
            b = QPushButton(label)
            b.clicked.connect(lambda _, c=cmd: self.send_cmd(c))
            btn_grid.addWidget(b, i // 5, i % 5)
        cmd_layout.addLayout(btn_grid)

        custom_row = QHBoxLayout()
        custom_row.setSpacing(4)
        self.cmd_input = QLineEdit()
        self.cmd_input.setPlaceholderText("Command (e.g., simp 101325, cam rotate +90, calibrate all)...")
        self.cmd_input.returnPressed.connect(lambda: self.send_cmd(self.cmd_input.text()))
        btn_send = QPushButton("Send")
        btn_send.clicked.connect(lambda: self.send_cmd(self.cmd_input.text()))
        custom_row.addWidget(self.cmd_input)
        custom_row.addWidget(btn_send)
        cmd_layout.addLayout(custom_row)

        log_box = QGroupBox("Ground Station Console")
        log_layout = QVBoxLayout(log_box)
        log_layout.setContentsMargins(6, 4, 6, 4)
        self.console = QTextEdit()
        self.console.setReadOnly(True)
        self.console.setFixedHeight(78)
        log_layout.addWidget(self.console)

        bottom.addWidget(cmd_box, stretch=3)
        bottom.addWidget(log_box, stretch=2)
        root.addLayout(bottom)

    # ------------------------------------------
    # LOGGING & RESET METHODS
    # ------------------------------------------
    def toggle_csv_logging(self):
        if self.csv_file is not None:
            self.stop_csv_logging()
        else:
            self.start_csv_logging()

    def start_csv_logging(self):
        self.stop_csv_logging()
        stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        filepath = os.path.join(self.log_dir, f"telemetry_{stamp}.csv")
        self.csv_file = open(filepath, mode="w", newline="", encoding="utf-8")
        self.csv_writer = csv.DictWriter(self.csv_file, fieldnames=CSV_COLUMNS, extrasaction="ignore")
        self.csv_writer.writeheader()
        self.csv_file.flush()
        self.logged_rows = 0

        self.btn_log.setText("Stop CSV Log")
        self.btn_log.setObjectName("danger")
        self.btn_log.style().polish(self.btn_log)
        self.lbl_log_status.setText("Log: 0 rows")
        self.lbl_log_status.setStyleSheet("color: #4ADE80; font-weight: bold;")
        self.append_log("#4ADE80", f"INFO: CSV logging started -> {os.path.basename(filepath)}")

    def stop_csv_logging(self):
        if self.csv_file is not None:
            name = os.path.basename(self.csv_file.name)
            self.csv_file.flush()
            self.csv_file.close()
            self.csv_file = None
            self.csv_writer = None
            self.append_log("#94A3B8", f"INFO: CSV log saved ({self.logged_rows} rows) -> {name}")

        self.btn_log.setText("Start CSV Log")
        self.btn_log.setObjectName("success")
        self.btn_log.style().polish(self.btn_log)
        self.lbl_log_status.setText("Log: OFF")
        self.lbl_log_status.setStyleSheet("color: #94A3B8; font-weight: bold;")

    def reset_session(self):
        """Clears all charts, KPIs, console, resets timebase, and rotates CSV log if active."""
        was_logging = self.csv_file is not None
        if was_logging:
            self.stop_csv_logging()

        self.clear_plots()
        for v_lbl in self.kpis.values():
            v_lbl.setText("--")
        self.console.clear()

        if self.worker:
            self.worker.reset_clock()

        self.append_log("#FBBF24", "INFO: Session reset (plots, KPIs, and timebase cleared)")
        if was_logging:
            self.start_csv_logging()

    # ------------------------------------------
    # SERIAL & UI HANDLERS
    # ------------------------------------------
    def refresh_ports(self):
        self.port_combo.clear()
        ports = [p.device for p in serial.tools.list_ports.comports()]
        self.port_combo.addItems(ports if ports else ["No Ports"])

    def toggle_connection(self):
        if self.worker and self.worker.isRunning():
            self.stop_worker()
        else:
            self.start_worker(simulate=False)

    def start_worker(self, simulate: bool):
        self.stop_worker()
        self.clear_plots()
        self.worker = SerialWorker(self.port_combo.currentText(), int(self.baud_combo.currentText()), simulate)
        self.worker.telemetry_received.connect(self.on_telemetry)
        self.worker.log_received.connect(self.append_log)
        self.worker.status_changed.connect(self.lbl_status.setText)
        self.worker.start()
        self.btn_connect.setText("Disconnect")
        self.btn_connect.setObjectName("danger")
        self.btn_connect.style().polish(self.btn_connect)

        # Auto-start CSV log on live serial connection if not already logging
        if not simulate and self.csv_file is None:
            self.start_csv_logging()

    def stop_worker(self):
        if self.worker:
            self.worker.stop()
            self.worker = None
        self.btn_connect.setText("Connect")
        self.btn_connect.setObjectName("")
        self.btn_connect.style().polish(self.btn_connect)
        self.lbl_status.setText("Disconnected")

    def append_log(self, color: str, msg: str):
        self.console.append(f'<span style="color:{color};">{msg}</span>')

    def send_cmd(self, text: str):
        if not text.strip():
            return
        author = 1 if self.cmd_target.currentIndex() == 0 else 2
        if self.worker:
            self.worker.send_command(author, text)
        self.cmd_input.clear()

    def clear_plots(self):
        for c in [self.chart_alt, self.chart_vspd, self.chart_press, self.chart_temp,
                  self.chart_att, self.chart_gyro, self.chart_accel, self.chart_mag,
                  self.chart_volt, self.chart_curr, self.chart_lat, self.chart_lon]:
            c.clear_all()

    def on_telemetry(self, t: float, d: dict):
        # Write every valid telemetry packet to CSV regardless of visual plot filter
        if self.csv_writer is not None:
            row = {
                "PC_Time": datetime.now().isoformat(timespec="milliseconds"),
                "Elapsed_s": f"{t:.3f}",
                **d,
            }
            self.csv_writer.writerow(row)
            self.csv_file.flush()
            self.logged_rows += 1
            self.lbl_log_status.setText(f"Log: {self.logged_rows} rows")

        filt = self.plot_filter.currentIndex()
        if filt == 1 and d["Author"] != 1:
            return
        if filt == 2 and d["Author"] != 2:
            return

        veh = "PocketQube" if d["Author"] == 1 else "CanSat"
        mode = "SIM" if d["Mode"] == 1 else "FLIGHT"

        self.kpis["author_mode"].setText(f"{veh} | {mode}")
        self.kpis["packet"].setText(f"#{d['Packet']} | Cmds: {d['Cmd_count']}")
        self.kpis["alt_vspd"].setText(f"{d['Rel_alt_m']:.1f} m | {d['VSpeed_mps']:+.1f} m/s")
        self.kpis["press_temp"].setText(f"{d['Pressure_hPa']:.1f} hPa | {d['BMP_temp_C']:.1f} °C")
        self.kpis["power"].setText(f"{d['Battery_V']:.2f} V | {d['Current_mA']:.0f} mA")
        self.kpis["attitude"].setText(f"R:{d['Roll_deg']:.0f}° P:{d['Pitch_deg']:.0f}° H:{d['Heading_deg']:.0f}°")
        self.kpis["gnss_fix"].setText(f"{d['Sats']} sats | {d['GPS_alt_m']:.1f} m")
        self.kpis["gnss_pos"].setText(f"{d['Lat']:.5f}, {d['Lon']:.5f}")

        self.chart_alt.add_values(t, {"Rel_alt_m": d["Rel_alt_m"], "GPS_rel_alt_m": d["GPS_rel_alt_m"]})
        self.chart_vspd.add_values(t, {"VSpeed_mps": d["VSpeed_mps"]})
        self.chart_press.add_values(t, {"Pressure_hPa": d["Pressure_hPa"]})
        self.chart_temp.add_values(t, {"BMP_temp_C": d["BMP_temp_C"]})

        self.chart_att.add_values(t, {"Roll_deg": d["Roll_deg"], "Pitch_deg": d["Pitch_deg"], "Heading_deg": d["Heading_deg"]})
        self.chart_gyro.add_values(t, {"Gx_dps": d["Gx_dps"], "Gy_dps": d["Gy_dps"], "Gz_dps": d["Gz_dps"]})
        self.chart_accel.add_values(t, {"Ax_g": d["Ax_g"], "Ay_g": d["Ay_g"], "Az_g": d["Az_g"], "Atotal_g": d["Atotal_g"]})
        self.chart_mag.add_values(t, {"Mx_uT": d["Mx_uT"], "My_uT": d["My_uT"], "Mz_uT": d["Mz_uT"]})

        self.chart_volt.add_values(t, {"Battery_V": d["Battery_V"]})
        self.chart_curr.add_values(t, {"Current_mA": d["Current_mA"]})
        self.chart_lat.add_values(t, {"Lat": d["Lat"]})
        self.chart_lon.add_values(t, {"Lon": d["Lon"]})

    def closeEvent(self, event):
        self.stop_worker()
        self.stop_csv_logging()
        event.accept()


if __name__ == "__main__":
    app = QApplication(sys.argv)
    win = GroundStationUI()
    win.showMaximized()
    sys.exit(app.exec())