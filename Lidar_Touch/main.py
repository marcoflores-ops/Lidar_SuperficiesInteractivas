import random
import sys
import time
import math
import ctypes
from dataclasses import dataclass

import pyqtgraph as pg
import serial
import serial.tools.list_ports
from PySide6 import QtCore, QtWidgets


@dataclass
class Foi:
    xmin: float
    xmax: float
    ymin: float
    ymax: float

    def contains(self, x: float, y: float) -> bool:
        return self.xmin <= x <= self.xmax and self.ymin <= y <= self.ymax


class MainWindow(QtWidgets.QMainWindow):
    def __init__(self) -> None:
        super().__init__()
        self.setWindowTitle("LiDAR MVP - Paso 3 (Touch MVP)")
        self.resize(1200, 760)

        self.foi = Foi(1000, 3000, -1000, 1000)
        self.raw_points: list[tuple[float, float]] = []

        self.serial_conn: serial.Serial | None = None
        self.rx_bytes_total = 0
        self.rx_bytes_window = 0
        self.rx_bps = 0.0
        self.last_rx_calc_ts = time.monotonic()
        self.last_rx_preview = b""
        self.rx_buffer = bytearray()
        self.scan_points_current: list[tuple[float, float]] = []
        self.scan_points_last: list[tuple[float, float]] = []
        self.scan_started = False
        self.first_scan_logged = False
        self.awaiting_scan_descriptor = False
        # Ajuste de orientacion para montaje actual del sensor (rotacion 180 deg).
        self.invert_x = False
        self.invert_y = True
        self.touch_active = False
        self.touch_presence_since: float | None = None
        self.touch_last_presence_ts = 0.0
        self.touch_start_xy: tuple[float, float] | None = None
        self.touch_last_xy: tuple[float, float] | None = None
        self.touch_last_click_ts = 0.0
        self.current_mode = "touch"
        self.current_zone: tuple[int, int] | None = None

        self._build_ui()
        self._apply_foi_to_inputs()
        self._update_foi_rect()
        self._refresh_ports()

        self.timer = QtCore.QTimer(self)
        self.timer.setInterval(50)  # 20 FPS aprox.
        self.timer.timeout.connect(self._on_tick)
        self.timer.start()

        self._log("Simulacion iniciada.")

    def _build_ui(self) -> None:
        root = QtWidgets.QWidget()
        self.setCentralWidget(root)
        main_layout = QtWidgets.QHBoxLayout(root)

        controls = QtWidgets.QWidget()
        controls_layout = QtWidgets.QVBoxLayout(controls)
        controls_layout.setAlignment(QtCore.Qt.AlignmentFlag.AlignTop)

        serial_group = QtWidgets.QGroupBox("Serial (COM)")
        serial_form = QtWidgets.QFormLayout(serial_group)
        self.com_combo = QtWidgets.QComboBox()
        self.baud_combo = QtWidgets.QComboBox()
        self.baud_combo.setEditable(True)
        self.baud_combo.addItems(["115200", "256000", "460800", "1000000"])
        self.baud_combo.setCurrentText("115200")

        self.refresh_ports_btn = QtWidgets.QPushButton("Refrescar")
        self.refresh_ports_btn.clicked.connect(self._refresh_ports)
        self.connect_btn = QtWidgets.QPushButton("Conectar")
        self.connect_btn.clicked.connect(self._toggle_serial_connection)
        self.start_scan_btn = QtWidgets.QPushButton("Start")
        self.start_scan_btn.clicked.connect(self._start_lidar_scan)
        self.stop_scan_btn = QtWidgets.QPushButton("Stop")
        self.stop_scan_btn.clicked.connect(self._stop_lidar_scan)
        self.start_scan_btn.setEnabled(False)
        self.stop_scan_btn.setEnabled(False)

        self.serial_state_label = QtWidgets.QLabel("Estado: DESCONECTADO")
        self.rx_state_label = QtWidgets.QLabel("RX: 0 B/s | total=0 B")

        serial_form.addRow("Puerto", self.com_combo)
        serial_form.addRow("Baudrate", self.baud_combo)
        serial_form.addRow(self.refresh_ports_btn, self.connect_btn)
        serial_form.addRow(self.start_scan_btn, self.stop_scan_btn)
        serial_form.addRow(self.serial_state_label)
        serial_form.addRow(self.rx_state_label)

        foi_group = QtWidgets.QGroupBox("FOI / ROI (pared)")
        foi_form = QtWidgets.QFormLayout(foi_group)
        self.xmin_input = QtWidgets.QDoubleSpinBox()
        self.xmax_input = QtWidgets.QDoubleSpinBox()
        self.ymin_input = QtWidgets.QDoubleSpinBox()
        self.ymax_input = QtWidgets.QDoubleSpinBox()

        for spin in (self.xmin_input, self.xmax_input, self.ymin_input, self.ymax_input):
            spin.setRange(-20000, 20000)
            spin.setSingleStep(100)
            spin.setDecimals(1)

        foi_form.addRow("xmin", self.xmin_input)
        foi_form.addRow("xmax", self.xmax_input)
        foi_form.addRow("ymin", self.ymin_input)
        foi_form.addRow("ymax", self.ymax_input)

        self.apply_foi_btn = QtWidgets.QPushButton("Aplicar FOI")
        self.apply_foi_btn.clicked.connect(self._on_apply_foi)
        foi_form.addRow(self.apply_foi_btn)

        mode_group = QtWidgets.QGroupBox("Modo de Interaccion")
        mode_form = QtWidgets.QFormLayout(mode_group)
        self.mode_combo = QtWidgets.QComboBox()
        self.mode_combo.addItems(["Superficie Touch", "Zonas"])
        self.mode_combo.currentIndexChanged.connect(self._on_mode_changed)
        mode_form.addRow("Activo", self.mode_combo)

        self.filtered_toggle = QtWidgets.QCheckBox("Mostrar solo FILTRADO (dentro FOI)")
        self.filtered_toggle.stateChanged.connect(self._refresh_plot)
        self.source_toggle = QtWidgets.QCheckBox("Usar puntos SERIAL (parseados)")
        self.source_toggle.setChecked(True)
        self.source_toggle.stateChanged.connect(self._refresh_plot)

        self.touch_group = QtWidgets.QGroupBox("Superficie TOUCH")
        touch_form = QtWidgets.QFormLayout(self.touch_group)
        self.touch_enable_toggle = QtWidgets.QCheckBox("Activar TOUCH")
        self.touch_enable_toggle.stateChanged.connect(self._on_touch_toggle_changed)
        self.touch_click_toggle = QtWidgets.QCheckBox("Click por tap rapido")
        self.touch_click_toggle.setChecked(True)
        self.touch_tap_max_ms = QtWidgets.QSpinBox()
        self.touch_tap_max_ms.setRange(20, 1000)
        self.touch_tap_max_ms.setSingleStep(10)
        self.touch_tap_max_ms.setValue(220)
        self.touch_tap_max_move_mm = QtWidgets.QSpinBox()
        self.touch_tap_max_move_mm.setRange(0, 2000)
        self.touch_tap_max_move_mm.setSingleStep(10)
        self.touch_tap_max_move_mm.setValue(250)
        self.touch_loss_ms = QtWidgets.QSpinBox()
        self.touch_loss_ms.setRange(0, 500)
        self.touch_loss_ms.setSingleStep(10)
        self.touch_loss_ms.setValue(80)

        self.touch_status_label = QtWidgets.QLabel("Touch: OFF")
        touch_form.addRow(self.touch_enable_toggle)
        touch_form.addRow(self.touch_click_toggle)
        touch_form.addRow("Tap max (ms)", self.touch_tap_max_ms)
        touch_form.addRow("Tap max movimiento (mm)", self.touch_tap_max_move_mm)
        touch_form.addRow("Perdida presencia (ms)", self.touch_loss_ms)
        touch_form.addRow(self.touch_status_label)

        self.zones_group = QtWidgets.QGroupBox("Modo ZONAS")
        zones_form = QtWidgets.QFormLayout(self.zones_group)
        self.zone_rows_input = QtWidgets.QSpinBox()
        self.zone_rows_input.setRange(1, 10)
        self.zone_rows_input.setValue(3)
        self.zone_rows_input.valueChanged.connect(self._on_zone_grid_changed)
        self.zone_cols_input = QtWidgets.QSpinBox()
        self.zone_cols_input.setRange(1, 10)
        self.zone_cols_input.setValue(3)
        self.zone_cols_input.valueChanged.connect(self._on_zone_grid_changed)
        self.zone_status_label = QtWidgets.QLabel("Zona actual: -")
        zones_form.addRow("Filas (N)", self.zone_rows_input)
        zones_form.addRow("Columnas (M)", self.zone_cols_input)
        zones_form.addRow(self.zone_status_label)

        log_group = QtWidgets.QGroupBox("Logs")
        log_layout = QtWidgets.QVBoxLayout(log_group)
        self.log_text = QtWidgets.QPlainTextEdit()
        self.log_text.setReadOnly(True)
        log_layout.addWidget(self.log_text)

        controls_layout.addWidget(serial_group)
        controls_layout.addWidget(foi_group)
        controls_layout.addWidget(mode_group)
        controls_layout.addWidget(self.filtered_toggle)
        controls_layout.addWidget(self.source_toggle)
        controls_layout.addWidget(self.touch_group)
        controls_layout.addWidget(self.zones_group)
        controls_layout.addWidget(log_group, stretch=1)

        plot_widget = pg.PlotWidget()
        plot_widget.setBackground("w")
        plot_widget.showGrid(x=True, y=True, alpha=0.35)
        plot_widget.setLabel("bottom", "X")
        plot_widget.setLabel("left", "Y")
        plot_widget.setAspectLocked(True)
        plot_widget.setXRange(-5000, 5000)
        plot_widget.setYRange(-5000, 5000)
        self.plot = plot_widget

        self.scatter = pg.ScatterPlotItem(size=8, brush=pg.mkBrush(30, 144, 255, 180), pen=None)
        self.foi_rect = pg.PlotDataItem(pen=pg.mkPen(220, 20, 60, width=2))
        self.zone_grid_item = pg.PlotDataItem(pen=pg.mkPen(0, 140, 0, width=1))
        self.plot.addItem(self.scatter)
        self.plot.addItem(self.foi_rect)
        self.plot.addItem(self.zone_grid_item)

        main_layout.addWidget(controls, stretch=0)
        main_layout.addWidget(plot_widget, stretch=1)
        self._sync_mode_ui()

    def _apply_foi_to_inputs(self) -> None:
        self.xmin_input.setValue(self.foi.xmin)
        self.xmax_input.setValue(self.foi.xmax)
        self.ymin_input.setValue(self.foi.ymin)
        self.ymax_input.setValue(self.foi.ymax)

    def _on_apply_foi(self) -> None:
        xmin = self.xmin_input.value()
        xmax = self.xmax_input.value()
        ymin = self.ymin_input.value()
        ymax = self.ymax_input.value()

        if xmin >= xmax or ymin >= ymax:
            self._log("FOI invalido: xmin < xmax y ymin < ymax son requeridos.")
            return

        self.foi = Foi(xmin, xmax, ymin, ymax)
        self._update_foi_rect()
        self._update_zone_grid_overlay()
        self._refresh_plot()
        self._log(f"FOI aplicado: x[{xmin:.1f}, {xmax:.1f}] y[{ymin:.1f}, {ymax:.1f}]")

    def _update_foi_rect(self) -> None:
        xs = [self.foi.xmin, self.foi.xmax, self.foi.xmax, self.foi.xmin, self.foi.xmin]
        ys = [self.foi.ymin, self.foi.ymin, self.foi.ymax, self.foi.ymax, self.foi.ymin]
        self.foi_rect.setData(xs, ys)

    def _on_tick(self) -> None:
        self._poll_serial()
        if self.source_toggle.isChecked() and self.scan_points_last:
            self.raw_points = self.scan_points_last
        else:
            self.raw_points = self._generate_simulated_points()
        if self.current_mode == "touch":
            self._update_touch_mode()
        else:
            self._update_zones_mode()
        self._update_rx_rate()
        self._refresh_plot()

    def _refresh_ports(self) -> None:
        self.com_combo.clear()
        ports = list(serial.tools.list_ports.comports())
        for p in ports:
            self.com_combo.addItem(p.device)
        if not ports:
            self.com_combo.addItem("No COM")
        self._log(f"Puertos detectados: {len(ports)}")

    def _toggle_serial_connection(self) -> None:
        if self.serial_conn and self.serial_conn.is_open:
            self._disconnect_serial()
            return
        self._connect_serial()

    def _connect_serial(self) -> None:
        com = self.com_combo.currentText().strip()
        if not com or com == "No COM":
            self._log("No hay puerto COM seleccionado.")
            return
        try:
            baud = int(self.baud_combo.currentText().strip())
        except ValueError:
            self._log("Baudrate invalido.")
            return

        try:
            self.serial_conn = serial.Serial(com, baudrate=baud, timeout=0)
            self.connect_btn.setText("Desconectar")
            self.start_scan_btn.setEnabled(True)
            self.stop_scan_btn.setEnabled(True)
            self.serial_state_label.setText(f"Estado: CONECTADO ({com} @ {baud})")
            self.rx_bytes_total = 0
            self.rx_bytes_window = 0
            self.rx_bps = 0.0
            self.last_rx_calc_ts = time.monotonic()
            self.last_rx_preview = b""
            self.rx_buffer.clear()
            self.scan_points_current.clear()
            self.scan_points_last.clear()
            self.scan_started = False
            self.first_scan_logged = False
            self.awaiting_scan_descriptor = False
            self._log(f"Serial conectado: {com} @ {baud}")
        except Exception as exc:
            self.serial_conn = None
            self._log(f"Error conectando serial: {exc}")

    def _disconnect_serial(self) -> None:
        if self.serial_conn:
            try:
                if self.serial_conn.is_open:
                    self.serial_conn.close()
            except Exception as exc:
                self._log(f"Error al desconectar serial: {exc}")
        self.serial_conn = None
        self.connect_btn.setText("Conectar")
        self.start_scan_btn.setEnabled(False)
        self.stop_scan_btn.setEnabled(False)
        self.serial_state_label.setText("Estado: DESCONECTADO")
        self.rx_buffer.clear()
        self.scan_points_current.clear()
        self.scan_points_last.clear()
        self.scan_started = False
        self.awaiting_scan_descriptor = False
        self._log("Serial desconectado.")

    def _write_cmd(self, payload: bytes) -> bool:
        if not self.serial_conn or not self.serial_conn.is_open:
            self._log("Serial no conectado.")
            return False
        try:
            self.serial_conn.write(payload)
            self.serial_conn.flush()
            return True
        except Exception as exc:
            self._log(f"Error enviando comando: {exc}")
            self._disconnect_serial()
            return False

    def _start_lidar_scan(self) -> None:
        # RPLIDAR A2: flujo estable en campo: STOP -> MOTOR PWM -> SCAN.
        if not self.serial_conn or not self.serial_conn.is_open:
            self._log("Conecta Serial antes de iniciar scan.")
            return
        try:
            self.serial_conn.dtr = False
        except Exception:
            pass

        self._write_cmd(b"\xA5\x25")  # STOP
        QtCore.QThread.msleep(30)
        # SET_MOTOR_PWM (0xF0): A5 F0 02 <pwm_l> <pwm_h> checksum
        pwm = 660
        pwm_l = pwm & 0xFF
        pwm_h = (pwm >> 8) & 0xFF
        checksum = 0xA5 ^ 0xF0 ^ 0x02 ^ pwm_l ^ pwm_h
        self._write_cmd(bytes([0xA5, 0xF0, 0x02, pwm_l, pwm_h, checksum]))
        QtCore.QThread.msleep(80)
        if self.serial_conn:
            self.serial_conn.reset_input_buffer()
        self.rx_buffer.clear()
        self.scan_points_current.clear()
        self.scan_points_last.clear()
        self.scan_started = False
        self.first_scan_logged = False
        self.awaiting_scan_descriptor = True
        self._write_cmd(b"\xA5\x20")  # SCAN
        self._log("Comandos enviados: MOTOR ON + SCAN (esperando descriptor).")

    def _stop_lidar_scan(self) -> None:
        if not self.serial_conn or not self.serial_conn.is_open:
            return
        self._write_cmd(b"\xA5\x25")  # STOP
        # MOTOR PWM = 0
        checksum = 0xA5 ^ 0xF0 ^ 0x02 ^ 0x00 ^ 0x00
        self._write_cmd(bytes([0xA5, 0xF0, 0x02, 0x00, 0x00, checksum]))
        try:
            self.serial_conn.dtr = True
        except Exception:
            pass
        self._log("Comandos enviados: STOP + MOTOR OFF.")
        self.awaiting_scan_descriptor = False

    def _poll_serial(self) -> None:
        if not self.serial_conn or not self.serial_conn.is_open:
            return
        try:
            waiting = self.serial_conn.in_waiting
            if waiting <= 0:
                return
            chunk = self.serial_conn.read(min(waiting, 4096))
            if not chunk:
                return

            self.rx_bytes_total += len(chunk)
            self.rx_bytes_window += len(chunk)
            self.last_rx_preview = chunk[-12:]
            self.rx_buffer.extend(chunk)
            self._parse_scan_stream()
        except Exception as exc:
            self._log(f"RX serial error: {exc}")
            self._disconnect_serial()

    def _parse_scan_stream(self) -> None:
        if self.awaiting_scan_descriptor:
            if len(self.rx_buffer) < 7:
                return
            if self.rx_buffer[0] == 0xA5 and self.rx_buffer[1] == 0x5A:
                descriptor = bytes(self.rx_buffer[:7])
                del self.rx_buffer[:7]
                dtype = descriptor[6]
                dlen_mode = int.from_bytes(descriptor[2:6], "little")
                dlen = dlen_mode & 0x3FFFFFFF
                mode = (dlen_mode >> 30) & 0x3
                if dtype == 0x81 and dlen == 5:
                    self.awaiting_scan_descriptor = False
                    self._log("Descriptor SCAN OK (tipo=0x81, len=5).")
                else:
                    self._log(
                        f"Descriptor inesperado: tipo=0x{dtype:02X}, len={dlen}, mode={mode}"
                    )
                    self.awaiting_scan_descriptor = False
            else:
                del self.rx_buffer[0]
            return

        # Parser de respuesta SCAN (nodo legacy de 5 bytes) con resincronizacion por validaciones de bits.
        max_buffer = 32768
        if len(self.rx_buffer) > max_buffer:
            del self.rx_buffer[:-max_buffer]

        while len(self.rx_buffer) >= 5:
            b0 = self.rx_buffer[0]
            b1 = self.rx_buffer[1]
            b2 = self.rx_buffer[2]
            b3 = self.rx_buffer[3]
            b4 = self.rx_buffer[4]

            sync = b0 & 0x1
            sync_inv = (b0 >> 1) & 0x1
            check_bit = b1 & 0x1

            if sync == sync_inv or check_bit != 1:
                del self.rx_buffer[0]
                continue

            quality = b0 >> 2
            angle_q6 = (b1 >> 1) | (b2 << 7)
            dist_q2 = b3 | (b4 << 8)
            angle_deg = angle_q6 / 64.0
            distance_mm = dist_q2 / 4.0
            del self.rx_buffer[:5]

            if sync == 1:
                if self.scan_points_current:
                    self.scan_points_last = self.scan_points_current.copy()
                    if not self.first_scan_logged:
                        self._log(f"Primer barrido parseado: {len(self.scan_points_last)} puntos")
                        self.first_scan_logged = True
                self.scan_points_current = []
                self.scan_started = True

            if not self.scan_started:
                continue
            if distance_mm <= 0.0 or quality == 0:
                continue

            angle_rad = math.radians(angle_deg)
            x = distance_mm * math.cos(angle_rad)
            y = distance_mm * math.sin(angle_rad)
            if self.invert_x:
                x = -x
            if self.invert_y:
                y = -y
            self.scan_points_current.append((x, y))

    def _update_rx_rate(self) -> None:
        now = time.monotonic()
        elapsed = now - self.last_rx_calc_ts
        if elapsed < 0.25:
            return

        self.rx_bps = self.rx_bytes_window / elapsed
        self.rx_bytes_window = 0
        self.last_rx_calc_ts = now

        preview = self.last_rx_preview.hex(" ").upper() if self.last_rx_preview else "--"
        self.rx_state_label.setText(
            f"RX: {self.rx_bps:,.0f} B/s | total={self.rx_bytes_total:,} B | last={preview}"
        )

    def _on_mode_changed(self) -> None:
        self.current_mode = "touch" if self.mode_combo.currentIndex() == 0 else "zones"
        self._sync_mode_ui()
        if self.current_mode == "touch":
            self.current_zone = None
            self.zone_status_label.setText("Zona actual: -")
            self._log("Modo activo: Superficie TOUCH")
        else:
            self._reset_touch_presence()
            self.touch_status_label.setText("Touch: OFF (modo ZONAS)")
            self._log("Modo activo: ZONAS")
        self._update_zone_grid_overlay()

    def _sync_mode_ui(self) -> None:
        touch_mode = self.current_mode == "touch"
        self.touch_group.setVisible(touch_mode)
        self.zones_group.setVisible(not touch_mode)
        if touch_mode:
            self.touch_enable_toggle.setChecked(True)
        else:
            self.touch_enable_toggle.setChecked(False)

    def _on_zone_grid_changed(self) -> None:
        self._update_zone_grid_overlay()
        self.current_zone = None
        self.zone_status_label.setText("Zona actual: -")

    def _update_zone_grid_overlay(self) -> None:
        if self.current_mode != "zones":
            self.zone_grid_item.setData([], [])
            return

        rows = self.zone_rows_input.value()
        cols = self.zone_cols_input.value()
        width = self.foi.xmax - self.foi.xmin
        height = self.foi.ymax - self.foi.ymin
        if rows <= 0 or cols <= 0 or width <= 0 or height <= 0:
            self.zone_grid_item.setData([], [])
            return

        xs: list[float] = []
        ys: list[float] = []

        for c in range(1, cols):
            x = self.foi.xmin + (width * c / cols)
            xs.extend([x, x, float("nan")])
            ys.extend([self.foi.ymin, self.foi.ymax, float("nan")])

        for r in range(1, rows):
            y = self.foi.ymin + (height * r / rows)
            xs.extend([self.foi.xmin, self.foi.xmax, float("nan")])
            ys.extend([y, y, float("nan")])

        self.zone_grid_item.setData(xs, ys)

    def _get_filtered_points(self) -> list[tuple[float, float]]:
        return [(x, y) for (x, y) in self.raw_points if self.foi.contains(x, y)]

    def _on_touch_toggle_changed(self) -> None:
        if self.current_mode != "touch":
            self.touch_active = False
            return
        self.touch_active = self.touch_enable_toggle.isChecked()
        if not self.touch_active:
            self._reset_touch_presence()
            self.touch_status_label.setText("Touch: OFF")
            return
        self._log("TOUCH activado.")
        self.touch_status_label.setText("Touch: ON (esperando presencia)")

    def _update_touch_mode(self) -> None:
        if self.current_mode != "touch" or not self.touch_enable_toggle.isChecked():
            return

        now = time.monotonic()
        points_in_foi = self._get_filtered_points()
        has_presence = len(points_in_foi) > 0

        if has_presence:
            cx = sum(p[0] for p in points_in_foi) / len(points_in_foi)
            cy = sum(p[1] for p in points_in_foi) / len(points_in_foi)
            if self.touch_presence_since is None:
                self.touch_presence_since = now
                self.touch_start_xy = (cx, cy)
                self.touch_last_xy = (cx, cy)
            self.touch_last_presence_ts = now
            self.touch_last_xy = (cx, cy)

            sx, sy = self._map_foi_point_to_screen(cx, cy)
            self._set_cursor_position(sx, sy)
            self.touch_status_label.setText(f"Touch: PRESENCIA ({len(points_in_foi)} pts)")
        else:
            if self.touch_presence_since is None:
                self.touch_status_label.setText("Touch: SIN presencia")
                return

            loss_ms = (now - self.touch_last_presence_ts) * 1000.0
            if loss_ms < float(self.touch_loss_ms.value()):
                return

            presence_ms = (self.touch_last_presence_ts - self.touch_presence_since) * 1000.0
            moved_mm = self._touch_movement_mm()
            self.touch_status_label.setText("Touch: SIN presencia")
            if (
                self.touch_click_toggle.isChecked()
                and presence_ms <= float(self.touch_tap_max_ms.value())
                and moved_mm <= float(self.touch_tap_max_move_mm.value())
                and (now - self.touch_last_click_ts) * 1000.0 >= 120.0
            ):
                self._mouse_left_click()
                self.touch_last_click_ts = now
                self._log(f"TOUCH CLICK (tap {presence_ms:.0f} ms, move {moved_mm:.0f} mm)")
            self._reset_touch_presence()

    def _update_zones_mode(self) -> None:
        if self.current_mode != "zones":
            return

        rows = self.zone_rows_input.value()
        cols = self.zone_cols_input.value()
        if rows <= 0 or cols <= 0:
            return

        points_in_foi = self._get_filtered_points()
        if not points_in_foi:
            if self.current_zone is not None:
                r, c = self.current_zone
                self._log(f"EXIT zona ({r},{c})")
                self.current_zone = None
            self.zone_status_label.setText("Zona actual: -")
            return

        cx = sum(p[0] for p in points_in_foi) / len(points_in_foi)
        cy = sum(p[1] for p in points_in_foi) / len(points_in_foi)
        zone = self._compute_zone_from_point(cx, cy, rows, cols)
        if zone is None:
            if self.current_zone is not None:
                r, c = self.current_zone
                self._log(f"EXIT zona ({r},{c})")
                self.current_zone = None
            self.zone_status_label.setText("Zona actual: -")
            return

        if zone != self.current_zone:
            if self.current_zone is not None:
                r0, c0 = self.current_zone
                self._log(f"EXIT zona ({r0},{c0})")
            r1, c1 = zone
            self._log(f"ENTER zona ({r1},{c1})")
            self.current_zone = zone
        r, c = self.current_zone
        self.zone_status_label.setText(f"Zona actual: ({r},{c})")

    def _compute_zone_from_point(
        self, x: float, y: float, rows: int, cols: int
    ) -> tuple[int, int] | None:
        width = self.foi.xmax - self.foi.xmin
        height = self.foi.ymax - self.foi.ymin
        if width <= 0 or height <= 0:
            return None
        if not self.foi.contains(x, y):
            return None

        nx = (x - self.foi.xmin) / width
        ny = (self.foi.ymax - y) / height
        nx = min(0.999999, max(0.0, nx))
        ny = min(0.999999, max(0.0, ny))
        col = int(nx * cols) + 1
        row = int(ny * rows) + 1
        return row, col

    def _reset_touch_presence(self) -> None:
        self.touch_presence_since = None
        self.touch_last_presence_ts = 0.0
        self.touch_start_xy = None
        self.touch_last_xy = None

    def _touch_movement_mm(self) -> float:
        if not self.touch_start_xy or not self.touch_last_xy:
            return 0.0
        dx = self.touch_last_xy[0] - self.touch_start_xy[0]
        dy = self.touch_last_xy[1] - self.touch_start_xy[1]
        return math.hypot(dx, dy)

    def _map_foi_point_to_screen(self, x: float, y: float) -> tuple[int, int]:
        width = max(1.0, self.foi.xmax - self.foi.xmin)
        height = max(1.0, self.foi.ymax - self.foi.ymin)
        nx = (x - self.foi.xmin) / width
        ny = (self.foi.ymax - y) / height
        nx = min(1.0, max(0.0, nx))
        ny = min(1.0, max(0.0, ny))

        screen = QtWidgets.QApplication.primaryScreen()
        if screen is None:
            return 0, 0
        geo = screen.geometry()
        sx = int(geo.left() + nx * (geo.width() - 1))
        sy = int(geo.top() + ny * (geo.height() - 1))
        return sx, sy

    def _set_cursor_position(self, x: int, y: int) -> None:
        try:
            ctypes.windll.user32.SetCursorPos(int(x), int(y))
        except Exception:
            pass

    def _mouse_left_down(self) -> None:
        try:
            ctypes.windll.user32.mouse_event(0x0002, 0, 0, 0, 0)
        except Exception:
            pass

    def _mouse_left_up(self) -> None:
        try:
            ctypes.windll.user32.mouse_event(0x0004, 0, 0, 0, 0)
        except Exception:
            pass

    def _mouse_left_click(self) -> None:
        self._mouse_left_down()
        self._mouse_left_up()

    def _generate_simulated_points(self) -> list[tuple[float, float]]:
        points: list[tuple[float, float]] = []

        for _ in range(90):
            x = random.uniform(-4500, 4500)
            y = random.uniform(-4500, 4500)
            points.append((x, y))

        for _ in range(30):
            x = random.uniform(self.foi.xmin - 500, self.foi.xmax + 500)
            y = random.uniform(self.foi.ymin - 500, self.foi.ymax + 500)
            points.append((x, y))

        return points

    def _refresh_plot(self) -> None:
        points = self.raw_points
        filtered = [(x, y) for (x, y) in points if self.foi.contains(x, y)]

        if self.filtered_toggle.isChecked():
            render = filtered
        else:
            render = points

        if render:
            xs = [p[0] for p in render]
            ys = [p[1] for p in render]
            self.scatter.setData(xs, ys)
        else:
            self.scatter.setData([], [])

        mode = "FILTRADO" if self.filtered_toggle.isChecked() else "RAW"
        self.statusBar().showMessage(
            f"Modo vista: {mode} | total={len(points)} | dentro_foi={len(filtered)}"
        )

    def _log(self, message: str) -> None:
        self.log_text.appendPlainText(message)

    def closeEvent(self, event) -> None:  # type: ignore[override]
        self._reset_touch_presence()
        self._disconnect_serial()
        super().closeEvent(event)


def main() -> None:
    app = QtWidgets.QApplication(sys.argv)
    pg.setConfigOptions(antialias=True)
    window = MainWindow()
    window.show()
    sys.exit(app.exec())


if __name__ == "__main__":
    main()
