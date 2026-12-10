"""PySide6 desktop GUI. No hardware commands or sensor packet formats here."""
import queue
import sys
from concurrent.futures import ThreadPoolExecutor
from machine_settings import X_MIN, X_MAX, Z_MIN, Z_MAX, INITIAL_FEED, MAX_FEED

from PySide6.QtCore import QTimer, Qt
from PySide6.QtWidgets import (
    QApplication, QMainWindow, QWidget, QVBoxLayout, QHBoxLayout, QGridLayout,
    QGroupBox, QLabel, QPushButton, QComboBox, QLineEdit, QDoubleSpinBox,
    QSpinBox, QTabWidget, QCheckBox, QPlainTextEdit, QProgressBar, QTableWidget,
    QTableWidgetItem, QHeaderView, QFormLayout, QMessageBox, QToolButton, QSizePolicy,
)
import pyqtgraph as pg

from measurement_settings import BASELINE_DEFAULT_S, SE_TARGET_MS, READINGS_PER_NODE, MAX_READINGS_PER_NODE
from backend import WindTunnelController, ScanPlan, MachineLimits, GridSpec


STYLE = """
QWidget { background: #111827; color: #e5e7eb; font: 10pt 'Segoe UI'; }
QMainWindow { background: #0b1220; }
QGroupBox { border: 1px solid #374151; border-radius: 11px; margin-top: 12px;
            padding: 12px 10px 10px; font-weight: 600; background: #1f2937; }
QGroupBox::title { subcontrol-origin: margin; left: 13px; padding: 0 6px; }
QLineEdit, QComboBox, QSpinBox, QDoubleSpinBox {
    background: #0f172a; border: 1px solid #475569; border-radius: 6px; padding: 6px;
    selection-background-color: #2563eb; min-height: 22px;
}
QPushButton { background: #2563eb; border: none; border-radius: 7px; padding: 9px 13px;
              font-weight: 600; }
QPushButton:hover { background: #1d4ed8; }
QPushButton:disabled { background: #374151; color: #94a3b8; }
QPushButton#danger { background: #b91c1c; }
QPushButton#danger:hover { background: #991b1b; }
QPushButton#soft { background: #334155; }
QPushButton#soft:hover { background: #475569; }
QTabWidget::pane { border: 1px solid #334155; border-radius: 8px; }
QTabBar::tab { background: #1f2937; padding: 10px 18px; border-radius: 6px; margin-right: 4px; }
QTabBar::tab:selected { background: #2563eb; }
QPlainTextEdit, QTableWidget { background: #0f172a; border: 1px solid #374151;
                               border-radius: 6px; }
QHeaderView::section { background: #1f2937; border: 0; padding: 5px; }
QProgressBar { border: 1px solid #475569; border-radius: 5px; text-align: center; }
QProgressBar::chunk { background: #0d9488; }
QToolButton#section { background: #334155; border: none; border-radius: 7px;
                      padding: 8px 12px; font-weight: 600; text-align: left; }
QToolButton#section:hover { background: #475569; }
QWidget#sectionBody { background: transparent; }
"""


def spin(low, high, value, decimals=1, suffix=""):
    w = QDoubleSpinBox()
    w.setRange(low, high)
    w.setDecimals(decimals)
    w.setValue(value)
    w.setSuffix(suffix)
    return w


def button(text, callback, kind=""):
    b = QPushButton(text)
    if kind:
        b.setObjectName(kind)
    b.clicked.connect(callback)
    return b


class CollapsibleSection(QWidget):
    """A dropdown: a header button that shows or hides a body, closed by default.

    The widgets inside stay alive while the body is hidden, so their values are
    still used when the section is closed. Reused for the sweep settings now and
    for the refinement settings later."""

    def __init__(self, title, expanded=False):
        super().__init__()
        self.toggle = QToolButton()
        self.toggle.setObjectName("section")
        self.toggle.setText(title)
        self.toggle.setCheckable(True)
        self.toggle.setToolButtonStyle(Qt.ToolButtonTextBesideIcon)
        self.toggle.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Fixed)
        self.body = QWidget()
        self.body.setObjectName("sectionBody")
        self.body_layout = QVBoxLayout(self.body)
        self.body_layout.setContentsMargins(4, 8, 4, 4)
        outer = QVBoxLayout(self)
        outer.setContentsMargins(0, 0, 0, 0)
        outer.setSpacing(0)
        outer.addWidget(self.toggle)
        outer.addWidget(self.body)
        self.toggle.toggled.connect(self.set_expanded)
        self.toggle.setChecked(expanded)
        self.set_expanded(expanded)

    def set_expanded(self, expanded):
        self.toggle.setArrowType(Qt.DownArrow if expanded else Qt.RightArrow)
        self.body.setVisible(expanded)

    def is_expanded(self):
        return self.toggle.isChecked()


class MainWindow(QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("Wind Tunnel Control — Custom ESP32")
        self.resize(1150, 780)
        self.events = queue.Queue()
        self.controller = WindTunnelController(self.enqueue, limits=MachineLimits(X_MIN, X_MAX, Z_MIN, Z_MAX))
        self.executor = ThreadPoolExecutor(max_workers=1)
        self.busy = False
        self.connected = False
        self.homed = False
        self.sensor_active = False
        self.motion_enabled = False
        self.velocities = []
        self.times = []
        self.measurements = 0
        self._build()
        self.refresh_ports()
        self.change_mode()
        self.clock = QTimer(self)
        self.clock.timeout.connect(self.process_events)
        self.clock.start(100)
        self.log("Simulation mode is available without any hardware.")
        self.log("Hardware setup must be verified before arming movement.")

    def enqueue(self, kind, data):
        self.events.put((kind, data))

    def _build(self):
        root = QWidget()
        self.setCentralWidget(root)
        outer = QVBoxLayout(root)
        outer.setContentsMargins(18, 16, 18, 16)
        outer.setSpacing(12)

        top = QHBoxLayout()
        title = QLabel("WIND TUNNEL  /  CONTROL CENTER")
        title.setStyleSheet("font-size: 19pt; font-weight: 700; letter-spacing: 1px;")
        top.addWidget(title)
        top.addStretch()
        self.status = QLabel("● DISCONNECTED")
        self.status.setStyleSheet("color: #f59e0b; font-weight: 700;")
        top.addWidget(self.status)
        outer.addLayout(top)

        connection = QGroupBox("Connection and operating mode")
        controls = QGridLayout(connection)
        self.mode = QComboBox()
        self.mode.addItems(["Simulation", "Custom ESP32 movement only", "Custom ESP32 + sensors"])
        self.mode.currentIndexChanged.connect(self.change_mode)
        controls.addWidget(QLabel("Backend"), 0, 0)
        controls.addWidget(self.mode, 0, 1)
        self.motion_port = QComboBox()
        self.motion_port.setEditable(True)
        controls.addWidget(QLabel("ESP32 USB port"), 0, 2)
        controls.addWidget(self.motion_port, 0, 3)
        controls.addWidget(QLabel("One shared USB connection"), 1, 2, 1, 2)
        self.refresh = button("Refresh ports", self.refresh_ports, "soft")
        controls.addWidget(self.refresh, 0, 4)
        self.connect_btn = button("Connect", self.connect_backend)
        controls.addWidget(self.connect_btn, 1, 4)
        self.arm = QCheckBox("Hardware checked: wiring, homing switches, machine limits and physical stop verified")
        self.arm.setStyleSheet("color: #fdba74;")
        controls.addWidget(self.arm, 1, 0, 1, 2)
        outer.addWidget(connection)

        self.tabs = QTabWidget()
        self.tabs.addTab(self.make_motion_tab(), "Motion control")
        self.tabs.addTab(self.make_scan_tab(), "Automatic scan")
        self.tabs.addTab(self.make_results_tab(), "Live results")
        outer.addWidget(self.tabs, 1)

        bottom = QHBoxLayout()
        self.activity = QLabel("Ready")
        self.activity.setStyleSheet("color: #93c5fd;")
        bottom.addWidget(self.activity)
        bottom.addStretch()
        bottom.addWidget(QLabel("For physical emergencies, use the independent hardware stop."))
        outer.addLayout(bottom)

    def make_motion_tab(self):
        page = QWidget()
        layout = QVBoxLayout(page)
        position = QGroupBox("Current machine position (reported / simulated)")
        row = QHBoxLayout(position)
        self.current_x = QLabel("— mm")
        self.current_z = QLabel("— mm")
        for title, label in [("X", self.current_x), ("Z", self.current_z)]:
            col = QVBoxLayout()
            col.addWidget(QLabel(title + " position"))
            label.setStyleSheet("font-size: 24pt; font-weight: 700; color: #5eead4;")
            col.addWidget(label)
            row.addLayout(col)
        layout.addWidget(position)

        box = QGroupBox("Manual movement — physical X and Z coordinates")
        form = QFormLayout(box)
        self.target_x = spin(self.controller.limits.x_min, self.controller.limits.x_max, self.controller.limits.x_min, 1, " mm")
        self.target_z = spin(self.controller.limits.z_min, self.controller.limits.z_max, self.controller.limits.z_min, 1, " mm")
        self.feed = spin(1, MAX_FEED, INITIAL_FEED, 0, " mm/min")
        form.addRow("Target X", self.target_x)
        form.addRow("Target Z", self.target_z)
        form.addRow("Feed rate", self.feed)
        layout.addWidget(box)

        actions = QHBoxLayout()
        self.home_btn = button("HOME / reference", lambda: self.run_task("Home", self.controller.home))
        self.move_btn = button("Move to target", lambda: self.run_task("Move", self.controller.move_to,
                                                 self.target_x.value(), self.target_z.value(), self.feed.value()))
        self.measure_btn = button("Read sensor", lambda: self.run_task("Read", self.controller.read_once))
        self.status_btn = button("Refresh status", lambda: self.run_task("Status", self.controller.refresh_status), "soft")
        self.hold_btn = button("SOFTWARE HOLD / STOP SCAN", self.hold, "danger")
        for widget in (self.home_btn, self.move_btn, self.measure_btn, self.status_btn, self.hold_btn):
            actions.addWidget(widget)
        layout.addLayout(actions)
        note = QLabel("Custom ESP32 firmware uses physical X/Z coordinates and config.h for CoreXZ coupling.\n"
                      "Real movement remains locked until you connect, arm, and home. Software hold is NOT an emergency stop.")
        note.setWordWrap(True)
        note.setStyleSheet("color: #fbbf24;")
        layout.addWidget(note)
        layout.addStretch()
        return page

    def make_scan_tab(self):
        page = QWidget()
        layout = QVBoxLayout(page)
        base = QGroupBox("Baseline (probe stays at the current position; computes sigma and T_int)")
        bl = QGridLayout(base)
        self.baseline_s = spin(10, 600, BASELINE_DEFAULT_S, 0, " s")
        self.baseline_btn = button("START BASELINE", self.start_baseline)
        self.baseline_cancel_btn = button("Cancel baseline", self.cancel_baseline)
        self.baseline_progress = QProgressBar(); self.baseline_progress.setValue(0)
        self.baseline_result = QLabel("No baseline yet. Home first, then start the baseline.")
        self.baseline_result.setWordWrap(True)
        self.recommended_n = None
        bl.addWidget(QLabel("Duration"), 0, 0); bl.addWidget(self.baseline_s, 0, 1)
        bl.addWidget(self.baseline_btn, 0, 2); bl.addWidget(self.baseline_cancel_btn, 0, 3)
        bl.addWidget(self.baseline_progress, 1, 0, 1, 4); bl.addWidget(self.baseline_result, 2, 0, 1, 4)
        layout.addWidget(base)
        box = QGroupBox("Coarse sweep (serpentine order; the default settings run a full automatic scan)")
        box_layout = QVBoxLayout(box)
        self.sweep_summary = QLabel()
        self.sweep_summary.setWordWrap(True)
        box_layout.addWidget(self.sweep_summary)
        self.sweep_section = CollapsibleSection("Advanced coarse sweep settings")
        box_layout.addWidget(self.sweep_section)
        grid = QGridLayout()
        self.sweep_section.body_layout.addLayout(grid)
        lim = self.controller.limits
        coarse = GridSpec().to_scan_plan(lim)   # 14 x 13 coarse grid, centred in the travel
        self.x_start = spin(lim.x_min, lim.x_max, coarse.x_start, 1, " mm")
        self.x_end = spin(lim.x_min, lim.x_max, coarse.x_end, 1, " mm")
        self.z_start = spin(lim.z_min, lim.z_max, coarse.z_start, 1, " mm")
        self.z_end = spin(lim.z_min, lim.z_max, coarse.z_end, 1, " mm")
        self.nx = QSpinBox(); self.nx.setRange(2,51); self.nx.setValue(coarse.nx)
        self.nz = QSpinBox(); self.nz.setRange(2,51); self.nz.setValue(coarse.nz)
        self.settle = spin(0,120,coarse.settle_s,1," s")
        self.samples = QSpinBox(); self.samples.setRange(1, MAX_READINGS_PER_NODE); self.samples.setValue(coarse.samples_per_point)
        fields = [("X start", self.x_start), ("X end", self.x_end), ("Z start", self.z_start),
                  ("Z end", self.z_end), ("X points", self.nx), ("Z points", self.nz),
                  ("Settle", self.settle), ("Readings / point (N)", self.samples)]
        for index, (label, entry) in enumerate(fields):
            col = (index // 4) * 2
            row = index % 4
            grid.addWidget(QLabel(label), row, col)
            grid.addWidget(entry, row, col+1)
        self.use_recommendation_btn = button("Use recommendation", self.use_recommended_samples, "soft")
        self.reset_samples_btn = button(f"Reset to {READINGS_PER_NODE}", lambda: self.samples.setValue(READINGS_PER_NODE), "soft")
        self.sampling_note = QLabel("Exactly the selected N readings are taken at each point.")
        self.sampling_note.setWordWrap(True)
        grid.addWidget(self.use_recommendation_btn, 4, 0, 1, 2)
        grid.addWidget(self.reset_samples_btn, 4, 2, 1, 2)
        grid.addWidget(self.sampling_note, 5, 0, 1, 4)
        self.samples.valueChanged.connect(self.update_sampling_note)
        layout.addWidget(box)
        for ctrl in (self.x_start, self.x_end, self.z_start, self.z_end, self.settle):
            ctrl.valueChanged.connect(self.update_sweep_summary)
        for ctrl in (self.nx, self.nz, self.samples):
            ctrl.valueChanged.connect(self.update_sweep_summary)
        self.update_sweep_summary()
        self.progress = QProgressBar()
        self.progress.setValue(0)
        layout.addWidget(self.progress)
        buttons = QHBoxLayout()
        self.scan_btn = button("START AUTOMATIC SCAN", self.start_scan)
        buttons.addWidget(self.scan_btn)
        buttons.addWidget(button("SOFTWARE HOLD / STOP", self.hold, "danger"))
        layout.addLayout(buttons)
        self.output = QLabel("Results will be saved as timestamped CSV files under measurements/.")
        self.output.setWordWrap(True)
        layout.addWidget(self.output)
        layout.addStretch()
        return page

    def make_results_tab(self):
        page = QWidget()
        layout = QVBoxLayout(page)
        summary = QHBoxLayout()
        self.speed_label = QLabel("— m/s")
        self.pressure_label = QLabel("— Pa")
        self.temp_label = QLabel("— °C")
        for title, label in [("Air velocity", self.speed_label), ("Pressure", self.pressure_label),
                             ("Temperature", self.temp_label)]:
            box = QGroupBox(title)
            inner = QVBoxLayout(box)
            label.setStyleSheet("font-size: 21pt; color: #5eead4; font-weight: 700;")
            inner.addWidget(label)
            summary.addWidget(box)
        layout.addLayout(summary)
        pg.setConfigOptions(antialias=True)
        self.plot = pg.PlotWidget(background="#0f172a")
        self.plot.showGrid(x=True, y=True, alpha=0.18)
        self.plot.setLabel("left", "Velocity", units="m/s")
        self.plot.setLabel("bottom", "Measurement index")
        self.line = self.plot.plot([], [], pen=pg.mkPen("#2dd4bf", width=2), symbol="o", symbolSize=4)
        layout.addWidget(self.plot, 1)
        self.table = QTableWidget(0, 6)
        self.table.setHorizontalHeaderLabels(["Time (UTC)", "X (mm)", "Z (mm)", "Speed (m/s)", "Pressure (Pa)", "Temperature (°C)"])
        self.table.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
        layout.addWidget(self.table, 1)
        log_box = QGroupBox("Event log")
        inner = QVBoxLayout(log_box)
        self.logbox = QPlainTextEdit()
        self.logbox.setReadOnly(True)
        self.logbox.setMaximumHeight(120)
        inner.addWidget(self.logbox)
        layout.addWidget(log_box)
        return page

    def change_mode(self):
        if not hasattr(self, "motion_port"):
            return
        hardware = self.mode.currentText() != "Simulation"
        self.motion_port.setEnabled(hardware)
        self.arm.setEnabled(hardware)
        self.arm.setChecked(False)
        self.update_controls()

    def refresh_ports(self):
        try:
            from serial.tools import list_ports
            ports = [p.device for p in list_ports.comports()]
        except ImportError:
            ports = []
        for dropdown in (self.motion_port,):
            old = dropdown.currentText()
            dropdown.clear()
            dropdown.addItem("")
            dropdown.addItems(ports)
            dropdown.setCurrentText(old)

    def connect_backend(self):
        if self.connected:
            self.run_task("Disconnect", self.controller.disconnect)
        else:
            self.run_task("Connect", self.controller.connect, self.mode.currentText(),
                          self.motion_port.currentText().strip())

    def is_armed(self):
        if self.mode.currentText() == "Simulation":
            return True
        if not self.arm.isChecked():
            QMessageBox.warning(self, "Hardware not armed", "Verify electrical wiring, CoreXZ orientation, limit switches, travel limits, homing direction and physical stop before enabling movement.")
            return False
        return True

    def run_task(self, name, operation, *args):
        if self.busy:
            return
        if name in ("Home", "Move", "Scan") and not self.is_armed():
            return
        self.controller.prepare_operation()
        self.busy = True
        self.activity.setText(name + " ...")
        self.update_controls()

        def worker():
            try:
                operation(*args)
            except Exception as exc:
                self.enqueue("error", f"{name}: {exc}")
            finally:
                self.enqueue("task_done", name)

        self.executor.submit(worker)

    def use_recommended_samples(self):
        if not self.busy and self.recommended_n is not None and 1 <= self.recommended_n <= MAX_READINGS_PER_NODE:
            self.samples.setValue(self.recommended_n)

    def update_sweep_summary(self):
        """One line that shows what the scan will do while the settings are closed."""
        self.sweep_summary.setText(
            f"{self.nx.value()} × {self.nz.value()} = {self.nx.value() * self.nz.value()} points · "
            f"X {self.x_start.value():.1f}–{self.x_end.value():.1f} mm · "
            f"Z {self.z_start.value():.1f}–{self.z_end.value():.1f} mm · "
            f"settle {self.settle.value():.1f} s · N = {self.samples.value()} readings per point")

    def update_sampling_note(self):
        n = self.samples.value()
        message = f"Exactly {n} readings per point; no mandatory baseline averaging time."
        if self.recommended_n is not None:
            if n < self.recommended_n:
                message += " Below recommendation: target SE may not be met."
            if self.recommended_n > MAX_READINGS_PER_NODE:
                message += f" Recommendation exceeds the {MAX_READINGS_PER_NODE:,} reading limit."
        self.sampling_note.setText(message)

    def start_scan(self):
        plan = ScanPlan(self.x_start.value(), self.x_end.value(), self.z_start.value(),
                        self.z_end.value(), self.nx.value(), self.nz.value(),
                        self.settle.value(), self.samples.value(), self.feed.value())
        self.run_task("Scan", self.controller.run_scan, plan)

    def start_baseline(self):
        if not self.is_armed():
            return
        self.baseline_progress.setValue(0)
        self.run_task("Baseline", self.controller.run_baseline, self.baseline_s.value())

    def cancel_baseline(self):
        self.controller.request_cancel()
        self.log("Baseline cancel requested.")

    def hold(self):
        if not self.connected:
            return
        self.controller.request_hold()
        self.homed = False
        self.current_x.setText("— mm")
        self.current_z.setText("— mm")
        self.update_controls()
        self.log("Software HOLD requested. Verify machine state; use physical stop for emergencies.")

    def update_controls(self):
        if not hasattr(self, "home_btn"):
            return
        available = self.connected and not self.busy
        self.connect_btn.setText("Disconnect" if self.connected else "Connect")
        self.connect_btn.setEnabled(not self.busy)
        self.mode.setEnabled(not self.connected and not self.busy)
        self.motion_port.setEnabled(not self.connected and not self.busy and self.mode.currentText() != "Simulation")
        dry = self.mode.currentText() == "Custom ESP32 movement only"
        self.samples.setEnabled(not dry and not self.busy)
        self.reset_samples_btn.setEnabled(not dry and not self.busy)
        self.use_recommendation_btn.setEnabled(available and self.sensor_active and not dry
                                               and self.recommended_n is not None
                                               and 1 <= self.recommended_n <= MAX_READINGS_PER_NODE)
        self.scan_btn.setText("START MOVEMENT-ONLY GRID TEST" if dry else "START AUTOMATIC SCAN")
        self.arm.setEnabled(not self.busy and self.mode.currentText() != "Simulation")
        self.home_btn.setEnabled(available and self.motion_enabled)
        self.move_btn.setEnabled(available and self.homed and self.motion_enabled)
        self.scan_btn.setEnabled(available and self.homed and self.motion_enabled)
        self.baseline_btn.setEnabled(available and self.homed and self.sensor_active)
        self.baseline_s.setEnabled(not self.busy)
        self.baseline_cancel_btn.setEnabled(self.busy and self.activity.text().startswith("Baseline"))
        self.measure_btn.setEnabled(available and self.sensor_active)
        self.status_btn.setEnabled(available)
        self.hold_btn.setEnabled(self.connected)

    def process_events(self):
        while True:
            try:
                kind, data = self.events.get_nowait()
            except queue.Empty:
                break
            if kind == "connected":
                self.connected = True
                self.baseline_result.setText("No baseline yet. Home first, then start the baseline.")
                self.recommended_n = None
                self.update_sampling_note()
                self.homed = False
                self.sensor_active = data["sensor"]
                self.motion_enabled = data["motion_enabled"]
                self.source = data["source"]
                self.arm.setChecked(False)
                self.current_x.setText("— mm")
                self.current_z.setText("— mm")
                self.speed_label.setText("— m/s")
                self.pressure_label.setText("— Pa")
                self.temp_label.setText("— °C")
                self.measurements = 0
                self.times.clear(); self.velocities.clear()
                self.line.setData([], [])
                self.table.setRowCount(0)
                self.output.setText("Movement-only: no sensor data or CSV will be created." if not self.sensor_active else f"{self.source} data saved under measurements/{self.source.lower()}/.")
                self.status.setText("● CONNECTED / " + data["mode"] + " / " + self.source + (" / MOTION LOCKED" if not self.motion_enabled else ""))
                self.status.setStyleSheet("color: #34d399; font-weight: 700;")
                if not self.motion_enabled:
                    self.log("Motion locked by firmware config.h; bench-check first.")
                self.log("Connected to " + data["mode"] + (" (sensor active)" if data["sensor"] else " (no sensor)"))
            elif kind == "disconnected":
                self.recommended_n = None
                self.baseline_result.setText("No baseline yet. Home first, then start the baseline.")
                self.update_sampling_note()
                self.connected = False
                self.homed = False
                self.sensor_active = False
                self.motion_enabled = False
                self.arm.setChecked(False)
                self.status.setText("● DISCONNECTED")
                self.status.setStyleSheet("color: #f59e0b; font-weight: 700;")
            elif kind == "position":
                self.current_x.setText(f"{data.x_mm:.2f} mm")
                self.current_z.setText(f"{data.z_mm:.2f} mm")
            elif kind == "activity":
                self.activity.setText(str(data))
                if data == "Ready":
                    self.homed = bool(self.controller.homed)
            elif kind == "scan_progress":
                self.progress.setMaximum(data["total"])
                self.progress.setValue(data["done"])
            elif kind == "baseline_progress":
                self.baseline_progress.setMaximum(max(1, int(data["duration"] * 10)))
                self.baseline_progress.setValue(int(data["elapsed"] * 10))
            elif kind == "baseline_finished":
                r, rec = data["result"], data["recommendation"]
                self.recommended_n = rec.n_readings
                self.baseline_progress.setValue(self.baseline_progress.maximum())
                self.baseline_result.setText(
                    f"{r.n} readings in {r.duration_s:.0f} s ({r.fs_hz:.0f} Hz).  mean {r.mean_ms:.3f} m/s,  "
                    f"sigma {r.sigma_ms:.4f} m/s,  T_int {r.t_int_s*1000:.1f} ms.\n"
                    f"For SE = {rec.se_target_ms} m/s: N_eff required = {rec.n_eff_required:.2f}, "
                    f"recommended N = {rec.n_readings:,} raw readings (T_avg ~ {rec.t_avg_s:.2f} s). "
                    "Advisory only; your selected readings / point are unchanged "
                    "(apply it under 'Advanced coarse sweep settings' → Use recommendation). "
                    "This baseline stays valid for the whole coarse sweep; repeat it if the tunnel speed changes.")
                self.update_sampling_note()
                self.log("Baseline complete: " + data["path"])
            elif kind == "node_failed":
                self.log(f"Node ({data['i']}, {data['j']}) skipped: sensor timeout (flagged SENSOR_FAILED).")
            elif kind == "scan_finished":
                skipped = f" ({data['failed']} skipped, SENSOR_FAILED)" if data.get("failed") else ""
                self.output.setText(f"Saved {data['count']} points{skipped} to {data['path']}")
                self.log("Scan complete: " + data["path"])
            elif kind == "dry_scan_finished":
                self.output.setText(f"Completed {data['count']} movement-only points. No sensor data saved.")
                self.log("Movement-only grid test complete.")
            elif kind == "measurement":
                self.record_measurement(data["reading"], data["position"])
            elif kind == "machine_status":
                self.log("ESP32 / simulator status: " + data.state)
                if not self.controller.homed:
                    self.homed = False
                    self.current_x.setText("— mm")
                    self.current_z.setText("— mm")
            elif kind == "error":
                self.log("ERROR: " + str(data))
                self.activity.setText("ERROR — " + str(data))
                self.status.setStyleSheet("color: #fca5a5; font-weight: 700;")
            elif kind == "task_done":
                self.busy = False
                self.homed = bool(self.controller.homed)
                if not self.homed:
                    self.current_x.setText("— mm")
                    self.current_z.setText("— mm")
                self.update_controls()
            self.update_controls()

    def record_measurement(self, reading, position):
        self.measurements += 1
        self.speed_label.setText(f"{reading.speed_ms:.2f} m/s")
        self.pressure_label.setText("— Pa" if reading.pressure_pa is None else f"{reading.pressure_pa:.1f} Pa")
        self.temp_label.setText("— °C" if reading.temperature_c is None else f"{reading.temperature_c:.1f} °C")
        self.times.append(self.measurements)
        self.velocities.append(reading.speed_ms)
        self.line.setData(self.times[-250:], self.velocities[-250:])
        n = self.table.rowCount()
        self.table.insertRow(n)
        timestamp = reading.timestamp[11:19]
        row = [timestamp,
               "—" if position is None else f"{position.x_mm:.1f}",
               "—" if position is None else f"{position.z_mm:.1f}",
               f"{reading.speed_ms:.2f}",
               "—" if reading.pressure_pa is None else f"{reading.pressure_pa:.1f}",
               "—" if reading.temperature_c is None else f"{reading.temperature_c:.1f}"]
        for col, value in enumerate(row):
            self.table.setItem(n, col, QTableWidgetItem(value))
        self.table.scrollToBottom()

    def log(self, message):
        self.logbox.appendPlainText(str(message))

    def closeEvent(self, event):
        if self.busy:
            QMessageBox.warning(self, "Operation active", "Stop the scan or wait for the current operation to finish before closing.")
            event.ignore()
            return
        try:
            self.controller.disconnect()
        finally:
            self.executor.shutdown(wait=False, cancel_futures=True)
        event.accept()


def main():
    app = QApplication(sys.argv)
    app.setStyle("Fusion")
    app.setStyleSheet(STYLE)
    window = MainWindow()
    window.show()
    sys.exit(app.exec())


if __name__ == "__main__":
    main()
