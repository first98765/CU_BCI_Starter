"""
BCI Starter – EEG Monitor
Real-time 8/16-channel viewer for BCI-EEG-Device (ESP32 + ADS1299).
Supports single device (8ch) or dual device (16ch) via two serial ports.

Connection modes:
  • Serial (USB)  – 1 000 000 baud, CSV: timestamp,ch1,…,ch8
  • Bluetooth LE  – Nordic UART Service (NUS), same CSV format

Firmware outputs CSV lines:  <millis>,<raw_adc_ch1>,…,<raw_adc_ch8>
plus debug lines like [INFO], [WARN], [PERF], #CFG which are ignored.

Dependencies:
    pip install pyqt5 pyqtgraph pyserial numpy bleak
"""

import sys
import os
import re
import csv
import time
import asyncio
import threading
from collections import deque
from datetime import datetime, timedelta
from typing import Optional, List, Tuple

import numpy as np
import serial
import serial.tools.list_ports
from PyQt5 import QtWidgets, QtCore, QtGui
import pyqtgraph as pg

try:
    from bleak import BleakClient, BleakScanner
    HAS_BLEAK = True
except ImportError:
    HAS_BLEAK = False


# ─── Device-specific constants (BCI-EEG-Device-001) ──────────────────────────
MAX_CHANNELS = 16                      # maximum channels (dual-device: 2×8)
CHANNELS_PER_DEVICE = 8                # each ADS1299 has 8 channels
DEVICE_NAME  = "BCI-EEG-Device-001"    # BLE advertised name (define.h)
SERIAL_BAUD  = 1000000                 # firmware Serial.begin() baud rate
BLE_DECIMATION_DEFAULT = 10            # firmware BLE_OUTPUT_DECIMATION
ADS_SAMPLE_RATE = 500                  # firmware ADS_SAMPLE_RATE (SPS)

DEFAULT_WINDOW = 500                   # samples visible on screen
SERIAL_READ_INTERVAL_MS = 10           # how often we poll the serial port
PLOT_REFRESH_INTERVAL_MS = 30          # how often we repaint curves
CHANNEL_COLORS = [
    "#e6194b", "#3cb44b", "#4363d8", "#f58231",
    "#911eb4", "#42d4f4", "#f032e6", "#bfef45",
    "#fabebe", "#008080", "#e6beff", "#9a6324",
    "#fffac8", "#800000", "#aaffc3", "#808000",
]

# Nordic UART Service UUIDs (must match firmware — see BLE_CONFIGURATION_GUIDE.md)
NUS_SERVICE_UUID = "6E400001-B5A3-F393-E0A9-E50E24DCCA9E"
NUS_TX_UUID      = "6E400003-B5A3-F393-E0A9-E50E24DCCA9E"  # notifications from device
NUS_RX_UUID      = "6E400002-B5A3-F393-E0A9-E50E24DCCA9E"  # write commands to device

MODE_SERIAL = "Serial (USB)"
MODE_BLE    = "Bluetooth LE"


# ─── BLE Worker (runs in its own thread with asyncio loop) ────────────────────
class BLEWorker(QtCore.QObject):
    """Manages BLE scanning and streaming in a background thread."""

    # Signals back to GUI thread
    scan_finished = QtCore.pyqtSignal(list)      # [(name, address), …]
    connected = QtCore.pyqtSignal(str)            # address
    disconnected = QtCore.pyqtSignal()
    data_received = QtCore.pyqtSignal(str)        # raw text line(s)
    error = QtCore.pyqtSignal(str)
    status = QtCore.pyqtSignal(str)

    def __init__(self):
        super().__init__()
        self._loop: Optional[asyncio.AbstractEventLoop] = None
        self._thread: Optional[threading.Thread] = None
        self._client: Optional[BleakClient] = None
        self._loop_ready = threading.Event()  # signals when event loop is running

    # ── Thread lifecycle ──────────────────────────────────────────────────
    def start_thread(self):
        if self._thread and self._thread.is_alive():
            return
        self._loop_ready.clear()
        self._thread = threading.Thread(target=self._run_loop, daemon=True)
        self._thread.start()

    def _run_loop(self):
        self._loop = asyncio.new_event_loop()
        asyncio.set_event_loop(self._loop)
        self._loop.call_soon(self._loop_ready.set)  # signal ready once loop ticks
        self._loop.run_forever()

    def _submit(self, coro):
        """Schedule a coroutine on the BLE thread's loop."""
        # Wait up to 2s for the loop to be ready (handles cold start)
        if not self._loop_ready.wait(timeout=2.0):
            self.error.emit("BLE thread failed to start")
            return
        if self._loop and self._loop.is_running():
            asyncio.run_coroutine_threadsafe(coro, self._loop)

    # ── Public API (called from GUI thread) ───────────────────────────────
    def scan(self):
        self.start_thread()
        self._submit(self._scan())

    def connect_device(self, address: str):
        self.start_thread()
        self._submit(self._connect(address))

    def disconnect_device(self):
        self._submit(self._disconnect())

    def send_command(self, cmd: str):
        self._submit(self._send(cmd))

    def shutdown(self):
        self._submit(self._shutdown())

    # ── Async internals ───────────────────────────────────────────────────
    async def _scan(self):
        try:
            self.status.emit(f"Scanning for {DEVICE_NAME}…")
            devices = await BleakScanner.discover(timeout=8.0)
            results = []
            for d in devices:
                name = d.name or ""
                addr = d.address
                # Priority: exact name match > NUS UUID advertiser > other named
                if name == DEVICE_NAME:
                    results.append((name, addr, 0))  # top priority
                elif name and ("BCI" in name.upper() or "EEG" in name.upper()):
                    results.append((name, addr, 1))
                else:
                    # Fallback: check if the device advertises the NUS service UUID
                    meta = getattr(d, "metadata", None)
                    uuids = []
                    if isinstance(meta, dict):
                        uuids = [u.lower() for u in meta.get("uuids", [])]
                    if NUS_SERVICE_UUID.lower() in uuids:
                        results.append((name or f"NUS-{addr[-5:]}", addr, 2))
                    elif name:
                        results.append((name, addr, 3))
            results.sort(key=lambda r: (r[2], r[0]))
            out = [(name, addr) for name, addr, _ in results]
            self.scan_finished.emit(out)
            bci_count = sum(1 for _, _, p in results if p <= 1)
            self.status.emit(f"Scan complete – {bci_count} BCI device(s) / {len(results)} total")
        except Exception as exc:
            self.error.emit(f"BLE scan error: {exc}")

    async def _connect(self, address: str):
        try:
            self.status.emit(f"Connecting to {address}…")
            self._client = BleakClient(address, disconnected_callback=self._on_disconnect_cb)
            await self._client.connect()
            if not self._client.is_connected:
                self.error.emit("BLE connection failed")
                return
            await self._client.start_notify(NUS_TX_UUID, self._on_notify)
            self.connected.emit(address)
            self.status.emit(f"Connected to {address}")
        except Exception as exc:
            self.error.emit(f"BLE connect error: {exc}")

    def _on_disconnect_cb(self, _client):
        self.disconnected.emit()

    def _on_notify(self, _sender, data: bytearray):
        # Decode exactly like measure_ble_report.py
        text = bytes(data).decode("utf-8", errors="replace").strip()
        if text:
            self.data_received.emit(text)

    async def _disconnect(self):
        if self._client and self._client.is_connected:
            try:
                await self._client.stop_notify(NUS_TX_UUID)
            except Exception:
                pass
            await self._client.disconnect()
        self._client = None
        self.disconnected.emit()

    async def _send(self, cmd: str):
        if self._client and self._client.is_connected:
            try:
                await self._client.write_gatt_char(NUS_RX_UUID, (cmd + "\n").encode())
            except Exception as exc:
                self.error.emit(f"BLE write error: {exc}")

    async def _shutdown(self):
        await self._disconnect()
        if self._loop:
            self._loop.call_soon_threadsafe(self._loop.stop)


# ─── Helpers (parsing matches measure_ble_report.py / measure_ble_perf.py) ────

def parse_csv_row(raw: str) -> Optional[Tuple[int, int, int, List[int]]]:
    """Parse one firmware CSV line.
    New format (11 fields): deviceId,sampleCounter,timestamp,ch0,…,ch7
    Legacy format (9 fields): timestamp,ch0,…,ch7
    Returns (device_id, sample_counter, timestamp, [ch0..ch7]) or None.
    """
    parts = raw.strip().split(",")
    if len(parts) not in (9, 11):
        return None
    vals: List[int] = []
    for p in parts:
        p = p.strip()
        if not p:
            return None
        if p[0] in "+-":
            if not p[1:].isdigit():
                return None
        elif not p.isdigit():
            return None
        vals.append(int(p))
    if len(vals) == 11:
        return vals[0], vals[1], vals[2], vals[3:]
    else:
        return 0, 0, vals[0], vals[1:]


# ─── Main Window ──────────────────────────────────────────────────────────────
class EEGMonitor(QtWidgets.QMainWindow):
    """Main application window."""

    def __init__(self):
        super().__init__()
        self.setWindowTitle(f"BCI Starter – EEG Monitor  ({DEVICE_NAME})")
        self.resize(1200, 750)
        # Clamp window height to available screen space
        screen = QtWidgets.QApplication.primaryScreen()
        if screen:
            avail = screen.availableGeometry()
            if self.height() > avail.height() - 40:
                self.resize(self.width(), avail.height() - 40)

        # ── State ─────────────────────────────────────────────────────────
        self.serial_conn_a = None
        self.serial_conn_b = None
        self.num_active_channels = CHANNELS_PER_DEVICE
        self.recording = False
        self.csv_file = None
        self.csv_writer = None
        self._csv_merge_buf = {}  # sampleNum -> {0: (timestamp, [ch..]), 1: (timestamp, [ch..])}
        self._raw_log_enabled = False  # toggled by "Show Raw Data" checkbox
        self._sync_ack = {}  # tracks BLE SYNC OK responses: 'a'->timestamp, 'b'->timestamp
        self._sync_waiting = False  # True while waiting for BLE SYNC confirmations
        self._post_sync_samples = {}  # collects first few post-SYNC samples per device
        self._synced = False  # True after a successful SYNC in dual-device mode
        self.window_size = DEFAULT_WINDOW
        self.time_data = deque(maxlen=self.window_size)
        self.channel_data = [deque(maxlen=self.window_size) for _ in range(MAX_CHANNELS)]
        self.sample_count = 0
        self._connected = False  # True when serial or BLE is active
        self.markers = []  # marker dicts for current recording
        self._recording_start_time = None  # PC datetime when recording started
        self._marker_file_path = None  # .txt export path for markers
        self._marker_lines = []  # (plot, InfiniteLine) pairs on charts

        # ── BLE workers (one per device for dual-device 16ch support) ─────
        self.ble_worker_a: Optional[BLEWorker] = None
        self.ble_worker_b: Optional[BLEWorker] = None
        self._ble_connected_a = False
        self._ble_connected_b = False
        self._ble_dual_mode = False  # True when user selected a Device B
        if HAS_BLEAK:
            self.ble_worker_a = BLEWorker()
            self.ble_worker_a.scan_finished.connect(self._on_ble_scan_finished)
            self.ble_worker_a.connected.connect(self._on_ble_a_connected)
            self.ble_worker_a.disconnected.connect(self._on_ble_a_disconnected)
            self.ble_worker_a.data_received.connect(self._on_ble_data)
            self.ble_worker_a.error.connect(self._on_ble_error)
            self.ble_worker_a.status.connect(lambda msg: self.status_label.setText(msg))

            self.ble_worker_b = BLEWorker()
            self.ble_worker_b.connected.connect(self._on_ble_b_connected)
            self.ble_worker_b.disconnected.connect(self._on_ble_b_disconnected)
            self.ble_worker_b.data_received.connect(self._on_ble_data)
            self.ble_worker_b.error.connect(self._on_ble_error)
            self.ble_worker_b.status.connect(lambda msg: self.status_label.setText(msg))

        # ── Timers ────────────────────────────────────────────────────────
        self.serial_timer = QtCore.QTimer()
        self.serial_timer.timeout.connect(self._read_serial)

        self.plot_timer = QtCore.QTimer()
        self.plot_timer.timeout.connect(self._update_plots)

        self._build_ui()
        self._on_mode_changed()  # set initial widget visibility

    # ──────────────────────────────────────────────────────────────────────
    #  UI construction
    # ──────────────────────────────────────────────────────────────────────
    def _build_ui(self):
        central = QtWidgets.QWidget()
        self.setCentralWidget(central)
        main_layout = QtWidgets.QVBoxLayout(central)

        # ── Top toolbar ───────────────────────────────────────────────────
        toolbar = QtWidgets.QHBoxLayout()

        # Connection mode selector
        toolbar.addWidget(QtWidgets.QLabel("Source:"))
        self.mode_combo = QtWidgets.QComboBox()
        self.mode_combo.addItem(MODE_SERIAL)
        if HAS_BLEAK:
            self.mode_combo.addItem(MODE_BLE)
        self.mode_combo.currentTextChanged.connect(self._on_mode_changed)
        toolbar.addWidget(self.mode_combo)

        toolbar.addSpacing(10)

        # ── Serial widgets (shown when mode=Serial) ──────────────────────
        self.serial_widgets: List[QtWidgets.QWidget] = []

        lbl_port_a = QtWidgets.QLabel("Port A:")
        toolbar.addWidget(lbl_port_a)
        self.serial_widgets.append(lbl_port_a)

        self.port_combo_a = QtWidgets.QComboBox()
        self.port_combo_a.setMinimumWidth(150)
        toolbar.addWidget(self.port_combo_a)
        self.serial_widgets.append(self.port_combo_a)

        lbl_port_b = QtWidgets.QLabel("Port B:")
        toolbar.addWidget(lbl_port_b)
        self.serial_widgets.append(lbl_port_b)

        self.port_combo_b = QtWidgets.QComboBox()
        self.port_combo_b.setMinimumWidth(150)
        toolbar.addWidget(self.port_combo_b)
        self.serial_widgets.append(self.port_combo_b)

        self.btn_refresh_serial = QtWidgets.QPushButton("⟳")
        self.btn_refresh_serial.setFixedWidth(30)
        self.btn_refresh_serial.setToolTip("Refresh serial ports")
        self.btn_refresh_serial.clicked.connect(self._refresh_serial_ports)
        toolbar.addWidget(self.btn_refresh_serial)
        self.serial_widgets.append(self.btn_refresh_serial)

        lbl_baud = QtWidgets.QLabel(f"Baud: {SERIAL_BAUD:,}")
        toolbar.addWidget(lbl_baud)
        self.serial_widgets.append(lbl_baud)

        # ── BLE widgets (shown when mode=BLE) ────────────────────────────
        self.ble_widgets: List[QtWidgets.QWidget] = []

        lbl_dev_a = QtWidgets.QLabel("Device A:")
        toolbar.addWidget(lbl_dev_a)
        self.ble_widgets.append(lbl_dev_a)

        self.ble_device_combo_a = QtWidgets.QComboBox()
        self.ble_device_combo_a.setMinimumWidth(200)
        self.ble_device_combo_a.setEnabled(False)
        self.ble_device_combo_a.addItem("Press Scan to find devices…")
        toolbar.addWidget(self.ble_device_combo_a)
        self.ble_widgets.append(self.ble_device_combo_a)

        lbl_dev_b = QtWidgets.QLabel("Device B:")
        toolbar.addWidget(lbl_dev_b)
        self.ble_widgets.append(lbl_dev_b)

        self.ble_device_combo_b = QtWidgets.QComboBox()
        self.ble_device_combo_b.setMinimumWidth(200)
        self.ble_device_combo_b.setEnabled(False)
        self.ble_device_combo_b.addItem("Press Scan to find devices…")
        toolbar.addWidget(self.ble_device_combo_b)
        self.ble_widgets.append(self.ble_device_combo_b)

        self.btn_scan = QtWidgets.QPushButton("Scan")
        self.btn_scan.setToolTip("Scan for BLE devices")
        self.btn_scan.clicked.connect(self._start_ble_scan)
        toolbar.addWidget(self.btn_scan)
        self.ble_widgets.append(self.btn_scan)

        # ── Shared buttons ────────────────────────────────────────────────
        self.btn_connect = QtWidgets.QPushButton("Connect")
        self.btn_connect.clicked.connect(self._toggle_connection)
        toolbar.addWidget(self.btn_connect)

        toolbar.addSpacing(20)

        self.btn_record = QtWidgets.QPushButton("● Record CSV")
        self.btn_record.setEnabled(False)
        self.btn_record.clicked.connect(self._toggle_recording)
        toolbar.addWidget(self.btn_record)

        self.btn_sync = QtWidgets.QPushButton("⇄ Sync")
        self.btn_sync.setToolTip("Reset sample counters on both devices for time alignment")
        self.btn_sync.setVisible(False)
        self.btn_sync.clicked.connect(self._sync_devices)
        toolbar.addWidget(self.btn_sync)

        toolbar.addStretch()

        self.chk_raw_log = QtWidgets.QCheckBox("Show Raw Data")
        self.chk_raw_log.setToolTip("Show real-time raw serial/BLE lines (device ID, sampleCounter, timestamp, channels)")
        self.chk_raw_log.setChecked(False)
        self.chk_raw_log.toggled.connect(self._toggle_raw_log)
        toolbar.addWidget(self.chk_raw_log)

        toolbar.addSpacing(10)

        toolbar.addWidget(QtWidgets.QLabel("Window:"))
        self.window_spin = QtWidgets.QSpinBox()
        self.window_spin.setRange(50, 5000)
        self.window_spin.setSingleStep(50)
        self.window_spin.setValue(DEFAULT_WINDOW)
        self.window_spin.setSuffix(" pts")
        self.window_spin.valueChanged.connect(self._update_window_size)
        toolbar.addWidget(self.window_spin)

        main_layout.addLayout(toolbar)

        # ── BLE Configuration Panel (shown when BLE connected) ─────────
        self.ble_config_group = QtWidgets.QGroupBox("BLE Device Control")
        self.ble_config_group.setVisible(False)
        cfg_layout = QtWidgets.QVBoxLayout(self.ble_config_group)

        # -- Always-visible action buttons (START / STOP / RESTART) --
        action_row = QtWidgets.QHBoxLayout()

        self.btn_cfg_start = QtWidgets.QPushButton("▶ START")
        self.btn_cfg_start.setToolTip("Start acquisition (runtime only, not persisted)")
        self.btn_cfg_start.clicked.connect(lambda: self._ble_send("START"))
        action_row.addWidget(self.btn_cfg_start)

        self.btn_cfg_stop = QtWidgets.QPushButton("■ STOP")
        self.btn_cfg_stop.setToolTip("Stop acquisition and clear output queues")
        self.btn_cfg_stop.clicked.connect(lambda: self._ble_send("STOP"))
        action_row.addWidget(self.btn_cfg_stop)

        self.btn_cfg_restart = QtWidgets.QPushButton("↻ RESTART")
        self.btn_cfg_restart.setToolTip("Restart device (keeps current config)")
        self.btn_cfg_restart.clicked.connect(self._ble_restart)
        action_row.addWidget(self.btn_cfg_restart)

        action_row.addSpacing(20)

        # Config target selector (visible only in dual-device BLE mode)
        self.cfg_target_label = QtWidgets.QLabel("Target:")
        self.cfg_target_label.setVisible(False)
        action_row.addWidget(self.cfg_target_label)
        self.cfg_target_combo = QtWidgets.QComboBox()
        self.cfg_target_combo.addItem("Device A", "a")
        self.cfg_target_combo.addItem("Device B", "b")
        self.cfg_target_combo.addItem("Both", "both")
        self.cfg_target_combo.setToolTip("Select which device receives BLE commands")
        self.cfg_target_combo.setVisible(False)
        action_row.addWidget(self.cfg_target_combo)

        action_row.addSpacing(10)

        # Checkbox to expand/collapse advanced config
        self.cfg_expand_check = QtWidgets.QCheckBox("Show Advanced Configuration")
        self.cfg_expand_check.setChecked(False)
        self.cfg_expand_check.toggled.connect(self._toggle_cfg_detail)
        action_row.addWidget(self.cfg_expand_check)

        action_row.addStretch()
        cfg_layout.addLayout(action_row)

        # -- Detail section (hidden when checkbox unchecked) --
        self.cfg_detail_widget = QtWidgets.QWidget()
        self.cfg_detail_widget.setVisible(False)
        detail_layout = QtWidgets.QVBoxLayout(self.cfg_detail_widget)
        detail_layout.setContentsMargins(0, 4, 0, 0)

        # Extra action buttons
        detail_action_row = QtWidgets.QHBoxLayout()
        self.btn_cfg_get = QtWidgets.QPushButton("GET Status")
        self.btn_cfg_get.setToolTip("Query current device configuration")
        self.btn_cfg_get.clicked.connect(lambda: self._ble_send("GET"))
        detail_action_row.addWidget(self.btn_cfg_get)

        self.btn_cfg_reset = QtWidgets.QPushButton("⚠ RESET Defaults")
        self.btn_cfg_reset.setToolTip("Restore defaults, save to NVS, and restart")
        self.btn_cfg_reset.clicked.connect(self._ble_reset)
        detail_action_row.addWidget(self.btn_cfg_reset)

        self.btn_cfg_help = QtWidgets.QPushButton("HELP")
        self.btn_cfg_help.setToolTip("Show available commands from firmware")
        self.btn_cfg_help.clicked.connect(lambda: self._ble_send("HELP"))
        detail_action_row.addWidget(self.btn_cfg_help)

        detail_action_row.addStretch()
        detail_layout.addLayout(detail_action_row)

        # -- Settings grid --
        settings_grid = QtWidgets.QGridLayout()
        row = 0

        # Boolean toggles
        self.cfg_acquisition = QtWidgets.QCheckBox("Acquisition (run)")
        self.cfg_acquisition.setToolTip("Enable/disable data acquisition (SET acquisition=0|1)")
        settings_grid.addWidget(self.cfg_acquisition, row, 0)

        self.cfg_serial_output = QtWidgets.QCheckBox("Serial Output")
        self.cfg_serial_output.setToolTip("Enable/disable serial output (SET serial_output=0|1)")
        settings_grid.addWidget(self.cfg_serial_output, row, 1)

        self.cfg_bt_output = QtWidgets.QCheckBox("BT Classic Output")
        self.cfg_bt_output.setToolTip("Enable/disable Bluetooth Classic output (SET bt_output=0|1)")
        settings_grid.addWidget(self.cfg_bt_output, row, 2)

        self.cfg_ble_stream = QtWidgets.QCheckBox("BLE Stream")
        self.cfg_ble_stream.setToolTip("Enable/disable BLE streaming (SET ble_stream=0|1)")
        settings_grid.addWidget(self.cfg_ble_stream, row, 3)

        self.cfg_perf_log = QtWidgets.QCheckBox("Perf Log")
        self.cfg_perf_log.setToolTip("Enable/disable performance logging (SET perf_log=0|1)")
        settings_grid.addWidget(self.cfg_perf_log, row, 4)

        row += 1

        # ADS Sample Rate
        settings_grid.addWidget(QtWidgets.QLabel("ADS Sample Rate:"), row, 0)
        self.cfg_ads_sps = QtWidgets.QComboBox()
        self.cfg_ads_sps.addItems(["250", "500"])
        self.cfg_ads_sps.setToolTip("SET ads_sample_rate=250|500")
        settings_grid.addWidget(self.cfg_ads_sps, row, 1)

        # BLE TX Power
        settings_grid.addWidget(QtWidgets.QLabel("BLE TX Power (dBm):"), row, 2)
        self.cfg_tx_power = QtWidgets.QComboBox()
        self.cfg_tx_power.addItems(["-12", "-9", "-6", "-3", "0", "3", "6", "9"])
        self.cfg_tx_power.setToolTip("SET ble_tx_power_dbm=value")
        settings_grid.addWidget(self.cfg_tx_power, row, 3)

        row += 1

        # BLE Decimation
        settings_grid.addWidget(QtWidgets.QLabel("BLE Decimation:"), row, 0)
        self.cfg_decimation = QtWidgets.QSpinBox()
        self.cfg_decimation.setRange(1, 100)
        self.cfg_decimation.setToolTip("SET ble_decimation=1..100")
        settings_grid.addWidget(self.cfg_decimation, row, 1)

        # BLE Lines per Packet
        settings_grid.addWidget(QtWidgets.QLabel("BLE Lines/Packet:"), row, 2)
        self.cfg_ble_lines = QtWidgets.QSpinBox()
        self.cfg_ble_lines.setRange(1, 3)
        self.cfg_ble_lines.setToolTip("SET ble_lines=1..3")
        settings_grid.addWidget(self.cfg_ble_lines, row, 3)

        # BLE Notify Interval
        settings_grid.addWidget(QtWidgets.QLabel("BLE Notify (ms):"), row, 4)
        self.cfg_notify_ms = QtWidgets.QSpinBox()
        self.cfg_notify_ms.setRange(7, 200)
        self.cfg_notify_ms.setToolTip("SET ble_notify_ms=7..200")
        settings_grid.addWidget(self.cfg_notify_ms, row, 5)

        detail_layout.addLayout(settings_grid)

        # -- Apply button --
        apply_row = QtWidgets.QHBoxLayout()
        self.btn_cfg_apply = QtWidgets.QPushButton("Apply Settings")
        self.btn_cfg_apply.setToolTip("Send all changed settings to device via SET commands")
        self.btn_cfg_apply.clicked.connect(self._apply_ble_config)
        apply_row.addWidget(self.btn_cfg_apply)
        apply_row.addStretch()
        detail_layout.addLayout(apply_row)

        # -- Raw command bar --
        raw_row = QtWidgets.QHBoxLayout()
        raw_row.addWidget(QtWidgets.QLabel("Raw Cmd:"))
        self.ble_cmd_input = QtWidgets.QLineEdit()
        self.ble_cmd_input.setPlaceholderText("Type any command, e.g. GET / SET ads_sample_rate=250 / HELP")
        self.ble_cmd_input.returnPressed.connect(self._send_ble_command)
        raw_row.addWidget(self.ble_cmd_input)
        self.btn_send_cmd = QtWidgets.QPushButton("Send")
        self.btn_send_cmd.clicked.connect(self._send_ble_command)
        raw_row.addWidget(self.btn_send_cmd)
        detail_layout.addLayout(raw_row)

        # -- Response log --
        self.cfg_log = QtWidgets.QPlainTextEdit()
        self.cfg_log.setReadOnly(True)
        self.cfg_log.setMaximumHeight(100)
        self.cfg_log.setPlaceholderText("#CFG responses from device will appear here…")
        detail_layout.addWidget(self.cfg_log)

        cfg_layout.addWidget(self.cfg_detail_widget)

        main_layout.addWidget(self.ble_config_group)

        # Track last-known config to detect changes for Apply
        self._cfg_snapshot = {}

        # ── Marker panel (visible only during recording) ─────────────────
        self.marker_panel = QtWidgets.QGroupBox("Markers / Annotations")
        self.marker_panel.setVisible(False)
        marker_layout = QtWidgets.QHBoxLayout(self.marker_panel)

        marker_layout.addWidget(QtWidgets.QLabel("Code:"))
        self.marker_code_spin = QtWidgets.QSpinBox()
        self.marker_code_spin.setRange(1, 9999)
        self.marker_code_spin.setValue(1001)
        self.marker_code_spin.setToolTip("Marker event code (numeric)")
        marker_layout.addWidget(self.marker_code_spin)

        marker_layout.addWidget(QtWidgets.QLabel("Label:"))
        self.marker_label_input = QtWidgets.QLineEdit("BCI_N")
        self.marker_label_input.setPlaceholderText("Marker label")
        self.marker_label_input.setMaximumWidth(150)
        marker_layout.addWidget(self.marker_label_input)

        self.btn_add_marker = QtWidgets.QPushButton("Add Marker  (F5)")
        self.btn_add_marker.setShortcut(QtGui.QKeySequence(QtCore.Qt.Key_F5))
        self.btn_add_marker.clicked.connect(self._add_marker)
        marker_layout.addWidget(self.btn_add_marker)

        marker_layout.addSpacing(10)

        # Preset quick-buttons
        for preset_label, preset_code in [("Rest", 1000), ("BCI_N", 1001),
                                           ("Movement", 1002), ("Speech", 1003)]:
            btn = QtWidgets.QPushButton(preset_label)
            btn.setToolTip(f"Quick marker: {preset_label} (code {preset_code})")
            btn.clicked.connect(
                lambda checked, l=preset_label, c=preset_code: self._add_preset_marker(l, c)
            )
            marker_layout.addWidget(btn)

        marker_layout.addStretch()
        self.marker_count_label = QtWidgets.QLabel("Markers: 0")
        marker_layout.addWidget(self.marker_count_label)

        main_layout.addWidget(self.marker_panel)

        # ── Central area: stacked widget (empty-state vs. plot) ───────────
        self.central_stack = QtWidgets.QStackedWidget()
        main_layout.addWidget(self.central_stack, stretch=1)

        # Page 0: Empty-state welcome screen
        self.empty_state_page = QtWidgets.QWidget()
        empty_layout = QtWidgets.QVBoxLayout(self.empty_state_page)
        empty_layout.setAlignment(QtCore.Qt.AlignCenter)

        # Icon / title
        title_lbl = QtWidgets.QLabel("🧠")
        title_lbl.setStyleSheet("font-size: 64px;")
        title_lbl.setAlignment(QtCore.Qt.AlignCenter)
        empty_layout.addWidget(title_lbl)

        heading = QtWidgets.QLabel("BCI Starter — EEG Monitor")
        heading.setStyleSheet("font-size: 22px; font-weight: bold; color: #ccc;")
        heading.setAlignment(QtCore.Qt.AlignCenter)
        empty_layout.addWidget(heading)

        subtitle = QtWidgets.QLabel(
            "Real-time 8/16-channel EEG viewer for BCI-EEG-Device\n"
            "Connect one device (8ch) or two devices (16ch) via Serial or BLE."
        )
        subtitle.setStyleSheet("font-size: 14px; color: #888; margin-top: 8px;")
        subtitle.setAlignment(QtCore.Qt.AlignCenter)
        subtitle.setWordWrap(True)
        empty_layout.addWidget(subtitle)

        empty_layout.addSpacing(24)

        # Quick-start instructions
        steps = QtWidgets.QLabel(
            "<b style='color:#aaa;'>Quick Start:</b><br>"
            "<span style='color:#999;'>"
            "1. Select <b>Serial (USB)</b> or <b>Bluetooth LE</b> from the Source dropdown above<br>"
            "2. For BLE: click <b>Scan</b> → select your device → click <b>Connect</b><br>"
            "3. For Serial: select the port → click <b>Connect</b><br>"
            "4. EEG waveforms will appear here automatically"
            "</span>"
        )
        steps.setStyleSheet("font-size: 13px; line-height: 1.6;")
        steps.setAlignment(QtCore.Qt.AlignCenter)
        steps.setWordWrap(True)
        empty_layout.addWidget(steps)

        empty_layout.addSpacing(16)

        device_info = QtWidgets.QLabel(
            "<span style='color:#666; font-size:12px;'>"
            f"Device: {DEVICE_NAME}  ·  Baud: {SERIAL_BAUD:,}  ·  "
            f"Channels: {CHANNELS_PER_DEVICE}/device (up to {MAX_CHANNELS})  ·  Sample Rate: {ADS_SAMPLE_RATE} SPS"
            "</span>"
        )
        device_info.setAlignment(QtCore.Qt.AlignCenter)
        empty_layout.addWidget(device_info)

        self.empty_state_page.setStyleSheet("background-color: #1a1a2e;")
        self.central_stack.addWidget(self.empty_state_page)  # index 0

        # Page 1: Plot area
        self.plot_widget = pg.GraphicsLayoutWidget()
        self.plot_widget.setBackground("k")
        self.central_stack.addWidget(self.plot_widget)  # index 1

        self.plots = []
        self.curves = []
        for i in range(MAX_CHANNELS):
            p = self.plot_widget.addPlot(row=i, col=0)
            # Compact left axis: short title, no tick labels, fixed width
            ax_left = p.getAxis("left")
            ax_left.setLabel(f"Ch{i + 1}", units="")
            ax_left.enableAutoSIPrefix(False)
            ax_left.setStyle(tickLength=0, showValues=False)
            ax_left.setWidth(40)
            p.showGrid(x=True, y=True, alpha=0.3)
            p.setDownsampling(mode="peak")
            p.setClipToView(True)
            p.enableAutoRange(axis='x', enable=False)
            p.hideAxis("bottom")
            if i >= CHANNELS_PER_DEVICE:
                p.hide()  # initially in 8ch mode
            curve = p.plot(pen=pg.mkPen(CHANNEL_COLORS[i], width=1.5))
            self.plots.append(p)
            self.curves.append(curve)
        # Show bottom axis on last visible channel
        self.plots[CHANNELS_PER_DEVICE - 1].showAxis("bottom")
        self.plots[CHANNELS_PER_DEVICE - 1].setLabel("bottom", "Time", units="ms")

        # Start on empty-state page
        self.central_stack.setCurrentIndex(0)

        # ── Bottom status / channel toggles ───────────────────────────────
        bottom = QtWidgets.QHBoxLayout()

        self.ch_checks = []
        for i in range(MAX_CHANNELS):
            cb = QtWidgets.QCheckBox(f"Ch{i + 1}")
            cb.setChecked(True)
            cb.setStyleSheet(f"color: {CHANNEL_COLORS[i]};")
            cb.toggled.connect(self._update_channel_visibility)
            bottom.addWidget(cb)
            self.ch_checks.append(cb)
            if i >= CHANNELS_PER_DEVICE:
                cb.setVisible(False)  # shown when dual-device connected

        bottom.addStretch()

        self.status_label = QtWidgets.QLabel("Disconnected")
        self.status_label.setWordWrap(False)
        self.status_label.setSizePolicy(
            QtWidgets.QSizePolicy.Ignored, QtWidgets.QSizePolicy.Preferred
        )
        bottom.addWidget(self.status_label)

        main_layout.addLayout(bottom)

        # ── Raw data log panel (toggled by checkbox, bottom) ──────────────
        self.raw_log_group = QtWidgets.QGroupBox()
        self.raw_log_group.setVisible(False)
        self.raw_log_group.setStyleSheet(
            "QGroupBox { border: 1px solid #333; border-radius: 4px;"
            "  margin-top: 2px; padding: 4px; background: #0d1117; }"
        )
        raw_log_layout = QtWidgets.QVBoxLayout(self.raw_log_group)
        raw_log_layout.setContentsMargins(4, 4, 4, 4)
        raw_log_layout.setSpacing(2)
        _log_te_style = (
            "QPlainTextEdit {"
            "  font-family: 'SF Mono', 'Menlo', 'Consolas', monospace;"
            "  font-size: 10px; background: #0d1117; color: #7ee787;"
            "  border: none; selection-background-color: #264f78;"
            "}"
        )
        raw_col_layout = QtWidgets.QHBoxLayout()
        raw_col_layout.setSpacing(6)
        # -- Device A (left) --
        col_a = QtWidgets.QVBoxLayout()
        col_a.setSpacing(0)
        hdr_a = QtWidgets.QLabel("\u25b6 Device A")
        hdr_a.setStyleSheet(
            "font-size: 10px; font-weight: bold; color: #58a6ff; padding: 0 0 2px 2px;"
        )
        col_a.addWidget(hdr_a)
        self.raw_log_text_a = QtWidgets.QPlainTextEdit()
        self.raw_log_text_a.setReadOnly(True)
        self.raw_log_text_a.setFixedHeight(80)
        self.raw_log_text_a.setStyleSheet(_log_te_style)
        self.raw_log_text_a.setPlaceholderText("Waiting for data\u2026")
        self.raw_log_text_a.setMaximumBlockCount(150)
        col_a.addWidget(self.raw_log_text_a)
        raw_col_layout.addLayout(col_a)
        # -- Device B (right) --
        col_b = QtWidgets.QVBoxLayout()
        col_b.setSpacing(0)
        hdr_b = QtWidgets.QLabel("\u25b6 Device B")
        hdr_b.setStyleSheet(
            "font-size: 10px; font-weight: bold; color: #58a6ff; padding: 0 0 2px 2px;"
        )
        col_b.addWidget(hdr_b)
        self.raw_log_text_b = QtWidgets.QPlainTextEdit()
        self.raw_log_text_b.setReadOnly(True)
        self.raw_log_text_b.setFixedHeight(80)
        self.raw_log_text_b.setStyleSheet(_log_te_style)
        self.raw_log_text_b.setPlaceholderText("Waiting for data\u2026")
        self.raw_log_text_b.setMaximumBlockCount(150)
        col_b.addWidget(self.raw_log_text_b)
        raw_col_layout.addLayout(col_b)
        raw_log_layout.addLayout(raw_col_layout)
        main_layout.addWidget(self.raw_log_group)

    # ──────────────────────────────────────────────────────────────────────
    #  Mode switching
    # ──────────────────────────────────────────────────────────────────────
    def _current_mode(self) -> str:
        return self.mode_combo.currentText()

    def _on_mode_changed(self):
        is_serial = self._current_mode() == MODE_SERIAL
        for w in self.serial_widgets:
            w.setVisible(is_serial)
        for w in self.ble_widgets:
            w.setVisible(not is_serial)
        # Reset BLE dropdowns to disabled state when switching to BLE
        if not is_serial:
            for combo in (self.ble_device_combo_a, self.ble_device_combo_b):
                if combo.count() == 0 or (
                    combo.count() == 1
                    and "Press Scan" in (combo.itemText(0) or "")
                ):
                    combo.setEnabled(False)
            # Disable Connect until a scan is completed
            if not self._connected:
                self.btn_connect.setEnabled(False)
        self._update_ble_cmd_bar_visibility()
        if is_serial:
            self._refresh_serial_ports()

    def _update_ble_cmd_bar_visibility(self):
        show = self._current_mode() == MODE_BLE and self._connected
        self.ble_config_group.setVisible(show)

    def _toggle_cfg_detail(self, checked: bool):
        """Toggle the advanced configuration detail panel."""
        self.cfg_detail_widget.setVisible(checked)

    # ──────────────────────────────────────────────────────────────────────
    #  Serial helpers
    # ──────────────────────────────────────────────────────────────────────
    def _refresh_serial_ports(self):
        ports = sorted(serial.tools.list_ports.comports(), key=lambda x: x.device)
        for combo, has_none in [(self.port_combo_a, False), (self.port_combo_b, True)]:
            combo.clear()
            if has_none:
                combo.addItem("[none — single device 8ch]", "")
            select_idx = 0  # Port B defaults to [none]; Port A defaults to first port
            for i, p in enumerate(ports):
                combo.addItem(f"{p.device}  –  {p.description}", p.device)
                if not has_none and ("usbserial" in p.device or "SLAB" in (p.description or "") or "CP210" in (p.description or "")):
                    select_idx = i
            if combo.count() > (1 if has_none else 0):
                combo.setCurrentIndex(select_idx)

    def _toggle_connection(self):
        if self._connected:
            self._disconnect()
        else:
            if self._current_mode() == MODE_SERIAL:
                self._connect_serial()
            else:
                self._connect_ble()

    def _connect_serial(self):
        port_a = self.port_combo_a.currentData()
        if not port_a:
            self.status_label.setText("No Port A selected")
            return
        port_b = self.port_combo_b.currentData()  # "" if [none]

        try:
            self.serial_conn_a = serial.Serial(port_a, SERIAL_BAUD, timeout=0.01)
        except serial.SerialException as exc:
            self.status_label.setText(f"Error (Port A): {exc}")
            return

        if port_b:
            try:
                self.serial_conn_b = serial.Serial(port_b, SERIAL_BAUD, timeout=0.01)
            except serial.SerialException as exc:
                self.serial_conn_a.close()
                self.serial_conn_a = None
                self.status_label.setText(f"Error (Port B): {exc}")
                return

        self.num_active_channels = MAX_CHANNELS if port_b else CHANNELS_PER_DEVICE
        self._show_channels(self.num_active_channels)
        self._clear_data()
        self._set_connected(True)
        self.central_stack.setCurrentIndex(1)  # switch to plot view
        mode = f"16ch dual" if port_b else "8ch"
        self.status_label.setText(f"Connected {mode} @ {SERIAL_BAUD:,} baud")
        self.serial_timer.start(SERIAL_READ_INTERVAL_MS)
        self.plot_timer.start(PLOT_REFRESH_INTERVAL_MS)
        # Auto-sync when dual-device serial is connected
        if port_b:
            QtCore.QTimer.singleShot(1000, self._auto_sync_after_connect)

    def _disconnect(self):
        self.serial_timer.stop()
        self.plot_timer.stop()
        if self.recording:
            self._stop_recording()
        # Serial
        for conn_attr in ('serial_conn_a', 'serial_conn_b'):
            conn = getattr(self, conn_attr, None)
            if conn and conn.is_open:
                conn.close()
            setattr(self, conn_attr, None)
        # BLE
        for worker in (self.ble_worker_a, self.ble_worker_b):
            if worker:
                worker.disconnect_device()
        self._ble_connected_a = False
        self._ble_connected_b = False
        self._synced = False
        self.num_active_channels = CHANNELS_PER_DEVICE
        self._show_channels(CHANNELS_PER_DEVICE)
        self._set_connected(False)
        self.central_stack.setCurrentIndex(0)  # back to empty-state
        self.status_label.setText("Disconnected")

    def _set_connected(self, state: bool):
        self._connected = state
        self.btn_connect.setText("Disconnect" if state else "Connect")
        self.btn_record.setEnabled(state)
        self.mode_combo.setEnabled(not state)
        self._update_ble_cmd_bar_visibility()
        # Show SYNC button only when dual-device connected
        dual = state and self.num_active_channels > CHANNELS_PER_DEVICE
        self.btn_sync.setVisible(dual)
        # Lock all device selectors while connected
        self.port_combo_a.setEnabled(not state)
        self.port_combo_b.setEnabled(not state)
        self.btn_refresh_serial.setEnabled(not state)
        if hasattr(self, 'ble_device_combo_a'):
            self.ble_device_combo_a.setEnabled(not state)
            self.ble_device_combo_b.setEnabled(not state)
        if hasattr(self, 'btn_scan'):
            self.btn_scan.setEnabled(not state)

    def _auto_sync_after_connect(self):
        """Automatically sync devices after a dual-device connection is established."""
        if not self._connected or self.num_active_channels <= CHANNELS_PER_DEVICE:
            return
        self.status_label.setText("Auto-syncing devices…")
        self._sync_devices()

    # ──────────────────────────────────────────────────────────────────────
    #  BLE helpers
    # ──────────────────────────────────────────────────────────────────────
    def _start_ble_scan(self):
        if not self.ble_worker_a:
            self.status_label.setText("bleak not installed – pip install bleak")
            return
        self.btn_scan.setEnabled(False)
        self.btn_scan.setText("Scanning…")
        for combo in (self.ble_device_combo_a, self.ble_device_combo_b):
            combo.clear()
            combo.setEnabled(False)
            combo.addItem("Scanning\u2026")
        self.ble_worker_a.scan()

    def _on_ble_scan_finished(self, devices: list):
        self.btn_scan.setEnabled(True)
        self.btn_scan.setText("Scan")
        for combo in (self.ble_device_combo_a, self.ble_device_combo_b):
            combo.clear()
        if devices:
            # Populate Device A (required)
            self.ble_device_combo_a.setEnabled(True)
            self.btn_connect.setEnabled(True)
            for name, address in devices:
                prefix = "\u2605 " if ("BCI" in name.upper() or "EEG" in name.upper()) else "   "
                self.ble_device_combo_a.addItem(f"{prefix}{name}  \u2013  {address}", address)
            # Populate Device B with [none] option for single-device mode
            self.ble_device_combo_b.setEnabled(True)
            self.ble_device_combo_b.addItem("[none \u2014 single device 8ch]", "")
            for name, address in devices:
                prefix = "\u2605 " if ("BCI" in name.upper() or "EEG" in name.upper()) else "   "
                self.ble_device_combo_b.addItem(f"{prefix}{name}  \u2013  {address}", address)
        else:
            for combo in (self.ble_device_combo_a, self.ble_device_combo_b):
                combo.setEnabled(False)
                combo.addItem("No devices found \u2013 try Scan again")

    def _connect_ble(self):
        if not self.ble_worker_a:
            self.status_label.setText("bleak not installed – pip install bleak")
            return
        addr_a = self.ble_device_combo_a.currentData()
        if not addr_a:
            self.status_label.setText("No BLE Device A selected \u2013 scan first")
            return
        addr_b = self.ble_device_combo_b.currentData()  # "" if [none]
        if addr_b and addr_b == addr_a:
            self.status_label.setText("Device A and B cannot be the same device")
            return
        self._ble_dual_mode = bool(addr_b)
        self._ble_connected_a = False
        self._ble_connected_b = False
        self.btn_connect.setEnabled(False)
        self._clear_data()
        if self._ble_dual_mode:
            self.status_label.setText(f"Connecting to Device A + B\u2026")
            self.ble_worker_a.connect_device(addr_a)
            self.ble_worker_b.connect_device(addr_b)
        else:
            self.status_label.setText(f"Connecting to {addr_a}\u2026")
            self.ble_worker_a.connect_device(addr_a)

    def _on_ble_a_connected(self, address: str):
        self._ble_connected_a = True
        self._check_ble_ready()

    def _on_ble_b_connected(self, address: str):
        self._ble_connected_b = True
        self._check_ble_ready()

    def _check_ble_ready(self):
        """Finalize BLE connection once all expected devices are connected."""
        if not self._ble_connected_a:
            return
        if self._ble_dual_mode and not self._ble_connected_b:
            self.status_label.setText("Device A connected, waiting for Device B\u2026")
            return
        # All expected devices are now connected
        self.num_active_channels = MAX_CHANNELS if self._ble_dual_mode else CHANNELS_PER_DEVICE
        self._show_channels(self.num_active_channels)
        self.btn_connect.setEnabled(True)
        self._set_connected(True)
        self.central_stack.setCurrentIndex(1)
        mode = "16ch dual-BLE" if self._ble_dual_mode else "8ch BLE"
        self.status_label.setText(f"BLE connected ({mode})")
        self.plot_timer.start(PLOT_REFRESH_INTERVAL_MS)
        # Show/hide config target selector based on dual mode
        if hasattr(self, 'cfg_target_combo'):
            self.cfg_target_label.setVisible(self._ble_dual_mode)
            self.cfg_target_combo.setVisible(self._ble_dual_mode)
        # Auto-query device configuration so the panel reflects current state
        QtCore.QTimer.singleShot(500, lambda: self._ble_send_to("a", "GET"))
        if self._ble_dual_mode:
            QtCore.QTimer.singleShot(800, lambda: self._ble_send_to("b", "GET"))
            # Auto-sync when dual-device BLE is connected
            QtCore.QTimer.singleShot(1500, self._auto_sync_after_connect)

    def _on_ble_a_disconnected(self):
        self._ble_connected_a = False
        self._handle_ble_disconnect("Device A")

    def _on_ble_b_disconnected(self):
        self._ble_connected_b = False
        self._handle_ble_disconnect("Device B")

    def _handle_ble_disconnect(self, which: str):
        """Handle disconnection from either BLE device — tears down everything."""
        if not self._connected:
            return
        self.plot_timer.stop()
        self.btn_connect.setEnabled(True)
        # Disconnect the other device too for a clean state
        if self._ble_connected_a and self.ble_worker_a:
            self.ble_worker_a.disconnect_device()
        if self._ble_connected_b and self.ble_worker_b:
            self.ble_worker_b.disconnect_device()
        self._ble_connected_a = False
        self._ble_connected_b = False
        self.num_active_channels = CHANNELS_PER_DEVICE
        self._show_channels(CHANNELS_PER_DEVICE)
        self._set_connected(False)
        self.central_stack.setCurrentIndex(0)
        self.status_label.setText(f"BLE disconnected ({which})")

    def _on_ble_data(self, text: str):
        """Called from BLE worker signal – may contain multiple newline-separated rows."""
        for line in text.replace("\r", "\n").split("\n"):
            stripped = line.strip()
            if not stripped:
                continue
            # Log raw line if enabled
            if self._raw_log_enabled:
                # Route to A or B panel based on sender worker
                if self.sender() is self.ble_worker_b:
                    self.raw_log_text_b.appendPlainText(f"[BLE-B] {stripped}")
                else:
                    self.raw_log_text_a.appendPlainText(f"[BLE-A] {stripped}")
            # Track #SYNC OK responses from BLE
            if "#SYNC OK" in stripped:
                self._handle_ble_sync_ack()
            # Route #CFG responses to config panel log + parser
            if stripped.startswith("#CFG"):
                self.cfg_log.appendPlainText(stripped)
                self._parse_cfg_status(stripped)
            else:
                self._process_data_line(stripped)

    def _on_ble_error(self, msg: str):
        self.btn_connect.setEnabled(True)
        self.btn_scan.setEnabled(True)
        self.btn_scan.setText("Scan")
        self.status_label.setText(msg)

    def _send_ble_command(self):
        cmd = self.ble_cmd_input.text().strip()
        if cmd and self._connected:
            self._ble_send(cmd)
            self.ble_cmd_input.clear()

    def _ble_send_to(self, target: str, cmd: str):
        """Send a command to a specific BLE device ('a', 'b', or 'both') and log it."""
        if not self._connected:
            return
        if target in ("a", "both") and self.ble_worker_a and self._ble_connected_a:
            self.ble_worker_a.send_command(cmd)
        if target in ("b", "both") and self.ble_worker_b and self._ble_connected_b:
            self.ble_worker_b.send_command(cmd)
        suffix = f" [{target.upper()}]" if self._ble_dual_mode else ""
        self.cfg_log.appendPlainText(f"> {cmd}{suffix}")

    def _ble_send(self, cmd: str):
        """Send a command via BLE to the currently selected config target device."""
        target = self._get_ble_config_target()
        self._ble_send_to(target, cmd)

    def _get_ble_config_target(self) -> str:
        """Return 'a', 'b', or 'both' based on the config target selector."""
        if not self._ble_dual_mode:
            return "a"
        if hasattr(self, 'cfg_target_combo'):
            return self.cfg_target_combo.currentData() or "a"
        return "a"

    def _ble_restart(self):
        reply = QtWidgets.QMessageBox.question(
            self, "Restart Device",
            "RESTART will reboot the device (keeps current config).\n"
            "BLE connection will drop — you'll need to reconnect.\n\nContinue?",
            QtWidgets.QMessageBox.Yes | QtWidgets.QMessageBox.No,
        )
        if reply == QtWidgets.QMessageBox.Yes:
            self._ble_send("RESTART")

    def _ble_reset(self):
        reply = QtWidgets.QMessageBox.question(
            self, "Reset to Defaults",
            "RESET will restore all settings to factory defaults,\n"
            "save to NVS, and restart the device.\n\nContinue?",
            QtWidgets.QMessageBox.Yes | QtWidgets.QMessageBox.No,
        )
        if reply == QtWidgets.QMessageBox.Yes:
            self._ble_send("RESET")

    def _apply_ble_config(self):
        """Build and send SET commands for each setting."""
        commands = []
        commands.append(f"SET acquisition={1 if self.cfg_acquisition.isChecked() else 0}")
        commands.append(f"SET serial_output={1 if self.cfg_serial_output.isChecked() else 0}")
        commands.append(f"SET bt_output={1 if self.cfg_bt_output.isChecked() else 0}")
        commands.append(f"SET ble_stream={1 if self.cfg_ble_stream.isChecked() else 0}")
        commands.append(f"SET perf_log={1 if self.cfg_perf_log.isChecked() else 0}")
        commands.append(f"SET ads_sample_rate={self.cfg_ads_sps.currentText()}")
        commands.append(f"SET ble_tx_power_dbm={self.cfg_tx_power.currentText()}")
        commands.append(f"SET ble_decimation={self.cfg_decimation.value()}")
        commands.append(f"SET ble_lines={self.cfg_ble_lines.value()}")
        commands.append(f"SET ble_notify_ms={self.cfg_notify_ms.value()}")
        for cmd in commands:
            self._ble_send(cmd)
        # Follow up with GET to confirm
        self._ble_send("GET")

    def _parse_cfg_status(self, line: str):
        """Parse a #CFG status line and update config widgets.
        Format: #CFG run=1 serial=1 bt=1 ble=1 perf=0 ads_sps=500 decim=10 lines=2 notify_ms=25 tx_dbm=3
        """
        pairs = re.findall(r"(\w+)=(-?\d+)", line)
        cfg = {k: int(v) for k, v in pairs}
        if not cfg:
            return
        # Block signals while updating widgets to prevent feedback loops
        for widget in (self.cfg_acquisition, self.cfg_serial_output,
                       self.cfg_bt_output, self.cfg_ble_stream, self.cfg_perf_log,
                       self.cfg_ads_sps, self.cfg_tx_power,
                       self.cfg_decimation, self.cfg_ble_lines, self.cfg_notify_ms):
            widget.blockSignals(True)

        if "run" in cfg:
            self.cfg_acquisition.setChecked(bool(cfg["run"]))
        if "serial" in cfg:
            self.cfg_serial_output.setChecked(bool(cfg["serial"]))
        if "bt" in cfg:
            self.cfg_bt_output.setChecked(bool(cfg["bt"]))
        if "ble" in cfg:
            self.cfg_ble_stream.setChecked(bool(cfg["ble"]))
        if "perf" in cfg:
            self.cfg_perf_log.setChecked(bool(cfg["perf"]))
        if "ads_sps" in cfg:
            idx = self.cfg_ads_sps.findText(str(cfg["ads_sps"]))
            if idx >= 0:
                self.cfg_ads_sps.setCurrentIndex(idx)
        if "tx_dbm" in cfg:
            idx = self.cfg_tx_power.findText(str(cfg["tx_dbm"]))
            if idx >= 0:
                self.cfg_tx_power.setCurrentIndex(idx)
        if "decim" in cfg:
            self.cfg_decimation.setValue(cfg["decim"])
        if "lines" in cfg:
            self.cfg_ble_lines.setValue(cfg["lines"])
        if "notify_ms" in cfg:
            self.cfg_notify_ms.setValue(cfg["notify_ms"])

        for widget in (self.cfg_acquisition, self.cfg_serial_output,
                       self.cfg_bt_output, self.cfg_ble_stream, self.cfg_perf_log,
                       self.cfg_ads_sps, self.cfg_tx_power,
                       self.cfg_decimation, self.cfg_ble_lines, self.cfg_notify_ms):
            widget.blockSignals(False)

    # ──────────────────────────────────────────────────────────────────────
    #  Unified data processing
    # ──────────────────────────────────────────────────────────────────────
    def _process_data_line(self, line: str):
        """Parse and ingest one CSV line from the firmware."""
        parsed = parse_csv_row(line)
        if parsed is None:
            return
        device_id, sample_num, t, values = parsed
        # Collect post-SYNC samples for verification
        if self._post_sync_samples is not None and device_id in self._post_sync_samples:
            buf = self._post_sync_samples[device_id]
            if len(buf) < 5:
                buf.append((sample_num, t))
        ch_offset = device_id * CHANNELS_PER_DEVICE
        # In single-device mode, always route to channels 0-7
        if self.num_active_channels <= CHANNELS_PER_DEVICE:
            ch_offset = 0
        # Only the primary device (offset=0) drives the shared time axis;
        # in single-device mode any device qualifies.
        if ch_offset == 0:
            self.time_data.append(t)
        for ch in range(CHANNELS_PER_DEVICE):
            idx = ch_offset + ch
            if idx < MAX_CHANNELS:
                self.channel_data[idx].append(values[ch])
        self.sample_count += 1
        if self.recording and self.csv_writer:
            self._record_csv_row(device_id, sample_num, t, values)

    def _record_csv_row(self, device_id: int, sample_num: int, t: int, values: List[int]):
        """Write a CSV row, merging dual-device data by sampleCounter."""
        if self.num_active_channels <= CHANNELS_PER_DEVICE:
            # Single-device mode: write directly
            self.csv_writer.writerow([t] + values)
            return

        # Dual-device mode: buffer until both devices report the same sampleNum
        dev_key = device_id  # 0 or 1
        if sample_num not in self._csv_merge_buf:
            self._csv_merge_buf[sample_num] = {}
        self._csv_merge_buf[sample_num][dev_key] = (t, values)

        if len(self._csv_merge_buf[sample_num]) >= 2:
            # Both devices present — write merged row
            entry = self._csv_merge_buf.pop(sample_num)
            ts = entry[0][0]  # use Device 0's timestamp
            ch_all = list(entry[0][1]) + list(entry[1][1])
            self.csv_writer.writerow([ts] + ch_all)

            # Evict stale unmatched entries (older than 200 samples behind)
            stale = [k for k in self._csv_merge_buf if k < sample_num - 200]
            for k in stale:
                del self._csv_merge_buf[k]

    def _flush_csv_merge_buf(self):
        """Write any remaining unmatched buffered rows on recording stop."""
        if not self.csv_writer or not self._csv_merge_buf:
            return
        for sn in sorted(self._csv_merge_buf.keys()):
            entry = self._csv_merge_buf[sn]
            dev0 = entry.get(0, (0, [0] * CHANNELS_PER_DEVICE))
            dev1 = entry.get(1, (0, [0] * CHANNELS_PER_DEVICE))
            ts = dev0[0] or dev1[0]
            ch_all = list(dev0[1]) + list(dev1[1])
            self.csv_writer.writerow([ts] + ch_all)
        self._csv_merge_buf.clear()

    # ──────────────────────────────────────────────────────────────────────
    #  Serial data reading
    # ──────────────────────────────────────────────────────────────────────
    def _read_serial(self):
        lines_processed = 0
        for conn_idx, conn in enumerate((self.serial_conn_a, self.serial_conn_b)):
            if not conn or not conn.is_open:
                continue
            src = "A" if conn_idx == 0 else "B"
            try:
                while conn.in_waiting and lines_processed < 100:
                    raw = conn.readline()
                    line = raw.decode("utf-8", errors="ignore").strip()
                    if line:
                        if self._raw_log_enabled:
                            log_w = self.raw_log_text_a if src == "A" else self.raw_log_text_b
                            log_w.appendPlainText(f"[Serial-{src}] {line}")
                        self._process_data_line(line)
                        lines_processed += 1
            except (ValueError, serial.SerialException):
                pass

    # ──────────────────────────────────────────────────────────────────────
    #  Plot update (shared by serial & BLE)
    # ──────────────────────────────────────────────────────────────────────
    def _update_plots(self):
        if not self.time_data:
            return
        t_arr = np.array(self.time_data)
        n = len(t_arr)
        x_min, x_max = float(t_arr[0]), float(t_arr[-1])
        for ch in range(self.num_active_channels):
            ch_arr = np.array(self.channel_data[ch])
            m = min(n, len(ch_arr))
            if m > 0:
                self.curves[ch].setData(t_arr[-m:], ch_arr[-m:])
            self.plots[ch].setXRange(x_min, x_max, padding=0)

        # Remove marker lines that have scrolled out of the visible window
        if self._marker_lines and len(t_arr) > 0:
            t_min = t_arr[0]
            surviving = []
            for p, vline in self._marker_lines:
                if vline.value() < t_min:
                    p.removeItem(vline)
                else:
                    surviving.append((p, vline))
            self._marker_lines = surviving

        mode_tag = "USB" if self._current_mode() == MODE_SERIAL else "BLE"
        self.status_label.setText(
            f"[{mode_tag}]  Samples: {self.sample_count}  |  "
            f"Latest t: {self.time_data[-1]:.0f} ms"
            + ("  |  ● REC" if self.recording else "")
        )

    def _clear_data(self):
        self.time_data.clear()
        for ch in self.channel_data:
            ch.clear()
        self.sample_count = 0
        for c in self.curves:
            c.setData([], [])

    # ──────────────────────────────────────────────────────────────────────
    #  Recording
    # ──────────────────────────────────────────────────────────────────────
    def _toggle_recording(self):
        if self.recording:
            self._stop_recording()
        else:
            self._start_recording()

    def _start_recording(self):
        # In dual-device mode, sync first then open dialog after delay
        if self.num_active_channels > CHANNELS_PER_DEVICE:
            self.btn_record.setEnabled(False)
            self.btn_record.setText("Waiting\u2026")
            self._sync_devices()
            self.status_label.setText("SYNC done \u2014 preparing to record\u2026")
            QtCore.QTimer.singleShot(1000, self._open_record_dialog)
            return
        self._open_record_dialog()

    def _open_record_dialog(self):
        """Open save-file dialog and begin CSV recording."""
        if self.recording:
            return
        self.btn_record.setEnabled(True)
        self.btn_record.setText("\u25cf Record CSV")
        self.raise_()
        self.activateWindow()
        QtCore.QCoreApplication.processEvents()
        default_dir = "/Users/supakijbuasod/Documents/GitHub/BCI_Starter/Montitor_Software"
        default_path = os.path.join(default_dir, f"eeg_{int(time.time())}.csv")
        filename, _ = QtWidgets.QFileDialog.getSaveFileName(
            self, "Save CSV", default_path,
            "CSV Files (*.csv)", options=QtWidgets.QFileDialog.DontUseNativeDialog
        )
        if not filename:
            return
        # Append date-time stamp to CSV filenames
        base, ext = os.path.splitext(filename)
        stamp = datetime.now().strftime("_%Y-%m-%d_%H-%M-%S")
        filename = base + stamp + ext
        self.csv_file = open(filename, "w", newline="")
        self.csv_writer = csv.writer(self.csv_file)
        self._csv_merge_buf.clear()
        if self.num_active_channels > CHANNELS_PER_DEVICE:
            header = ["Timestamp"] + [f"Ch{i + 1}" for i in range(MAX_CHANNELS)]
        else:
            header = ["Timestamp"] + [f"Ch{i + 1}" for i in range(CHANNELS_PER_DEVICE)]
        self.csv_writer.writerow(header)
        self.recording = True
        self.btn_record.setText("\u25a0 Stop Recording")
        self.btn_connect.setEnabled(False)
        # Initialize marker state
        self._recording_start_time = datetime.now()
        self.markers = []
        self._marker_file_path = os.path.splitext(filename)[0] + '.txt'
        for p, line in self._marker_lines:
            p.removeItem(line)
        self._marker_lines.clear()
        self.marker_panel.setVisible(True)
        self.marker_count_label.setText("Markers: 0")

    def _stop_recording(self):
        self.recording = False
        if self.csv_file:
            self._flush_csv_merge_buf()
            self.csv_file.close()
            self.csv_file = None
            self.csv_writer = None
        # Export markers and clean up
        if self.markers:
            self._export_markers()
            self.status_label.setText(
                f"Recording stopped \u2014 {len(self.markers)} marker(s) saved to "
                f"{os.path.basename(self._marker_file_path)}"
            )
        self.marker_panel.setVisible(False)
        for p, line in self._marker_lines:
            p.removeItem(line)
        self._marker_lines.clear()
        self.markers.clear()
        self._recording_start_time = None
        self.btn_record.setText("\u25cf Record CSV")
        self.btn_connect.setEnabled(True)

    # ──────────────────────────────────────────────────────────────────────
    #  Markers / Annotations
    # ──────────────────────────────────────────────────────────────────────
    def _add_marker(self):
        """Add a marker at the current time point during recording."""
        if not self.recording or self._recording_start_time is None:
            return
        now = datetime.now()
        elapsed = now - self._recording_start_time
        code = self.marker_code_spin.value()
        label = self.marker_label_input.text().strip() or "Marker"

        self.markers.append({
            'datetime': now,
            'elapsed': elapsed,
            'scope': 'All',
            'code': code,
            'label': label,
            'description': '',
            'duration': timedelta(0),
            'duration2': timedelta(0),
        })
        self.marker_count_label.setText(f"Markers: {len(self.markers)}")

        # Draw vertical line on all visible plots at current device timestamp
        if self.time_data:
            t = self.time_data[-1]
            for p in self.plots:
                vline = pg.InfiniteLine(
                    pos=t, angle=90,
                    pen=pg.mkPen('#ff0', width=1.5, style=QtCore.Qt.DashLine),
                )
                vline.setZValue(10)
                p.addItem(vline)
                self._marker_lines.append((p, vline))

        self.status_label.setText(
            f"Marker #{len(self.markers)} added: [{code}] {label}"
        )

    def _add_preset_marker(self, label: str, code: int):
        """Add a marker with preset label and code."""
        self.marker_code_spin.setValue(code)
        self.marker_label_input.setText(label)
        self._add_marker()

    @staticmethod
    def _format_elapsed(td: timedelta) -> str:
        """Format timedelta as HH:MM:SS.ddddd for EEGO-compatible output."""
        total = td.total_seconds()
        h = int(total // 3600)
        m = int((total % 3600) // 60)
        s = total % 60
        return f"{h:02d}:{m:02d}:{s:08.5f}"

    def _export_markers(self):
        """Export markers to EEGO-compatible tab-separated .txt file."""
        if not self.markers or not self._marker_file_path:
            return
        with open(self._marker_file_path, 'w', newline='') as f:
            for m in self.markers:
                dt_str = m['datetime'].strftime('%Y-%m-%d %H:%M:%S.%f')
                elapsed_str = self._format_elapsed(m['elapsed'])
                dur_str = self._format_elapsed(m['duration'])
                dur2_str = self._format_elapsed(m['duration2'])
                row = '\t'.join([
                    dt_str, elapsed_str, m['scope'], str(m['code']),
                    m['label'], m['description'], dur_str, dur2_str,
                ])
                f.write(row + '\r\n')

    # ──────────────────────────────────────────────────────────────────────
    #  UI callbacks
    # ──────────────────────────────────────────────────────────────────────
    def _update_window_size(self, value):
        self.window_size = value
        self.time_data = deque(self.time_data, maxlen=value)
        self.channel_data = [deque(ch, maxlen=value) for ch in self.channel_data]

    def _update_channel_visibility(self):
        # Prevent unchecking the last remaining channel
        checked = [cb for cb in self.ch_checks if cb.isChecked() and cb.isVisible()]
        if len(checked) == 0:
            # Re-check the sender (the one just unchecked)
            sender = self.sender()
            if sender:
                sender.blockSignals(True)
                sender.setChecked(True)
                sender.blockSignals(False)
            return

        gl = self.plot_widget.ci.layout  # QGraphicsGridLayout
        visible_indices = []
        for i, cb in enumerate(self.ch_checks):
            if cb.isChecked() and cb.isVisible():
                gl.setRowStretchFactor(i, 1)
                gl.setRowMaximumHeight(i, 16777215)
                gl.setRowMinimumHeight(i, 0)
                self.plots[i].setMaximumHeight(16777215)
                self.plots[i].setMinimumHeight(0)
                self.plots[i].show()
                self.curves[i].setVisible(True)
                visible_indices.append(i)
            else:
                gl.setRowStretchFactor(i, 0)
                gl.setRowMaximumHeight(i, 0)
                gl.setRowMinimumHeight(i, 0)
                self.plots[i].setMaximumHeight(0)
                self.plots[i].setMinimumHeight(0)
                self.plots[i].hide()
                self.curves[i].setVisible(False)
        # Only the last visible plot shows the bottom time axis
        for i in range(MAX_CHANNELS):
            self.plots[i].hideAxis("bottom")
        if visible_indices:
            self.plots[visible_indices[-1]].showAxis("bottom")
            self.plots[visible_indices[-1]].setLabel("bottom", "Time", units="ms")

    def _show_channels(self, n):
        """Show first n channels, hide the rest."""
        for i in range(MAX_CHANNELS):
            visible = i < n
            self.ch_checks[i].setVisible(visible)
            if not visible:
                gl = self.plot_widget.ci.layout
                gl.setRowStretchFactor(i, 0)
                gl.setRowMaximumHeight(i, 0)
                gl.setRowMinimumHeight(i, 0)
                self.plots[i].setMaximumHeight(0)
                self.plots[i].setMinimumHeight(0)
                self.plots[i].hide()
                self.curves[i].setVisible(False)
        self._update_channel_visibility()

    def _toggle_raw_log(self, checked: bool):
        """Show or hide the raw data log panel."""
        self._raw_log_enabled = checked
        self.raw_log_group.setVisible(checked)
        if not checked:
            self.raw_log_text_a.clear()
            self.raw_log_text_b.clear()

    def _handle_ble_sync_ack(self):
        """Called when a #SYNC OK is received from a BLE device."""
        # Count how many ACKs we've received
        ack_count = self._sync_ack.get("_count", 0) + 1
        self._sync_ack["_count"] = ack_count
        self._sync_ack[f"ack_{ack_count}"] = time.time()

    def _sync_devices(self):
        """Send SYNC command to all connected devices and verify responses."""
        saved_size = self.size()  # prevent layout drift during sync
        self.btn_sync.setEnabled(False)
        self.btn_sync.setText("Syncing…")
        self.status_label.setText("Syncing devices…")
        QtCore.QCoreApplication.processEvents()
        results = {}  # "Device A" -> (ok: bool, detail: str)

        # Prepare post-SYNC sample collection for verification
        self._post_sync_samples = {0: [], 1: []}  # device_id -> [(sampleNum, ts), ...]

        if self._current_mode() == MODE_SERIAL:
            # Serial mode: send SYNC and read back confirmation
            for label, dev_id, conn in [("Device A", 0, self.serial_conn_a),
                                        ("Device B", 1, self.serial_conn_b)]:
                if not conn or not conn.is_open:
                    continue
                # Drain any pending data before sending SYNC
                try:
                    while conn.in_waiting:
                        conn.readline()
                except Exception:
                    pass
                conn.write(b"SYNC\n")
                send_time = time.time()
                # Wait up to 500ms for #SYNC OK response
                ok = False
                detail = "No response (timeout)"
                first_sample = None
                deadline = time.time() + 0.5
                while time.time() < deadline:
                    try:
                        if conn.in_waiting:
                            raw = conn.readline().decode("utf-8", errors="ignore").strip()
                            if self._raw_log_enabled:
                                src = "A" if dev_id == 0 else "B"
                                log_w = self.raw_log_text_a if src == "A" else self.raw_log_text_b
                                log_w.appendPlainText(f"[Serial-{src}] {raw}")
                            if "#SYNC OK" in raw:
                                elapsed_ms = (time.time() - send_time) * 1000
                                ok = True
                                detail = f"ACK in {elapsed_ms:.0f} ms"
                            elif ok and first_sample is None:
                                # Try to capture first data sample after SYNC OK
                                parsed = parse_csv_row(raw)
                                if parsed:
                                    first_sample = (parsed[1], parsed[2])  # (sampleNum, ts)
                                    detail += f" | 1st sample: #{parsed[1]}"
                                    break
                    except Exception:
                        detail = "Serial read error"
                        break
                    QtCore.QCoreApplication.processEvents()
                    time.sleep(0.005)
                results[label] = (ok, detail)

        elif self._connected and self._current_mode() == MODE_BLE:
            # BLE mode: send SYNC and wait for #SYNC OK via notify
            self._sync_ack = {"_count": 0}
            expected = 0
            if self.ble_worker_a and self._ble_connected_a:
                self.ble_worker_a.send_command("SYNC")
                expected += 1
            if self.ble_worker_b and self._ble_connected_b:
                self.ble_worker_b.send_command("SYNC")
                expected += 1
            # Wait up to 1.5s for all BLE SYNC ACKs
            send_time = time.time()
            deadline = time.time() + 1.5
            while time.time() < deadline and self._sync_ack.get("_count", 0) < expected:
                QtCore.QCoreApplication.processEvents()
                time.sleep(0.01)
            ack_count = self._sync_ack.get("_count", 0)
            elapsed_ms = (time.time() - send_time) * 1000
            if self.ble_worker_a and self._ble_connected_a:
                if ack_count >= 1:
                    results["Device A"] = (True, f"ACK in {elapsed_ms:.0f} ms (BLE)")
                else:
                    results["Device A"] = (False, "No #SYNC OK received (timeout)")
            if self.ble_worker_b and self._ble_connected_b:
                if ack_count >= 2:
                    results["Device B"] = (True, f"ACK in {elapsed_ms:.0f} ms (BLE)")
                elif ack_count >= 1 and not (self.ble_worker_a and self._ble_connected_a):
                    results["Device B"] = (True, f"ACK in {elapsed_ms:.0f} ms (BLE)")
                else:
                    results["Device B"] = (False, "No #SYNC OK received (timeout)")

        # Build summary
        self.btn_sync.setEnabled(True)
        self.btn_sync.setText("⇄ Sync")

        if not results:
            self.status_label.setText("SYNC: no devices connected")
            return

        all_ok = all(ok for ok, _ in results.values())
        parts = []
        for label, (ok, detail) in results.items():
            icon = "✓" if ok else "✗"
            parts.append(f"{label}: {icon} {detail}")
        summary = " │ ".join(parts)

        self._synced = all_ok
        if all_ok:
            n = len(results)
            self.status_label.setText(
                f"SYNC OK — {n} device(s) synced  ┃  {summary}"
            )
        else:
            self.status_label.setText(f"SYNC FAILED  ┃  {summary}")

        # Also log to BLE config panel if visible
        if self.ble_config_group.isVisible():
            self.cfg_log.appendPlainText(f"[SYNC] {summary}")

        # Restore window size to prevent layout drift
        self.resize(saved_size)

        # Schedule post-SYNC sample verification after 300ms
        if all_ok:
            QtCore.QTimer.singleShot(300, self._report_post_sync_samples)

    def _report_post_sync_samples(self):
        """Report the first few sampleCounter values after SYNC to prove reset worked."""
        if not self._post_sync_samples:
            return
        saved_size = self.size()
        lines = []
        for dev_id in sorted(self._post_sync_samples.keys()):
            samples = self._post_sync_samples[dev_id]
            if not samples:
                continue
            label = "Device A" if dev_id == 0 else "Device B"
            nums = [str(s[0]) for s in samples]
            lines.append(f"{label} (id={dev_id}): sampleNum=[{', '.join(nums)}]")
        if lines:
            detail = "  ·  ".join(lines)
            current = self.status_label.text()
            self.status_label.setText(f"{current}  ┃  Post-SYNC: {detail}")
            if self.ble_config_group.isVisible():
                self.cfg_log.appendPlainText(f"[SYNC-VERIFY] {detail}")
            if self._raw_log_enabled:
                self.raw_log_text_a.appendPlainText(f"--- SYNC VERIFY: {detail} ---")
                self.raw_log_text_b.appendPlainText(f"--- SYNC VERIFY: {detail} ---")
        self._post_sync_samples = {}
        self.resize(saved_size)

    def closeEvent(self, event: QtGui.QCloseEvent):
        self._disconnect()
        for worker in (self.ble_worker_a, self.ble_worker_b):
            if worker:
                worker.shutdown()
        event.accept()


# ─── Entry point ──────────────────────────────────────────────────────────────
def main():
    app = QtWidgets.QApplication(sys.argv)
    app.setStyle("Fusion")
    window = EEGMonitor()
    window.show()
    sys.exit(app.exec_())


if __name__ == "__main__":
    main()
