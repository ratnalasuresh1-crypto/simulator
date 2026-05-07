"""
gui_simulator.py  -  SPC Firmware Simulator  (Professional HMI GUI)
Target hardware: STM32F407VGT6  |  SRS v1.0  |  May 2026

Run:   python gui_simulator.py
Needs: pip install PyQt5 pyserial

Modes
-----
  SIM  mode  -  runs the firmware logic entirely in software (spc_core.py).
                No hardware needed. Geofence, state machine, watchdog all simulated.

  HW   mode  -  connects to a real STM32F407 via a USB-UART adapter or
                ST-LINK Virtual COM Port.
                Commands typed in the FC Console are sent as real NMEA packets.
                Responses from the MCU are parsed and update the status panels.
                Use this for live hardware debugging without a separate terminal.
"""

import sys
import time
import threading
from PyQt5.QtWidgets import (
    QApplication, QMainWindow, QWidget, QSplitter, QGroupBox,
    QVBoxLayout, QHBoxLayout, QGridLayout, QLabel, QPushButton,
    QTextEdit, QLineEdit, QSlider, QFrame, QScrollBar, QStatusBar,
    QSizePolicy, QSpacerItem, QComboBox,
)
from PyQt5.QtCore  import Qt, QTimer, pyqtSignal, pyqtSlot, QObject
from PyQt5.QtGui   import QPainter, QColor, QBrush, QPen, QRadialGradient, QPalette, QFont

from serial_bridge import SerialBridge, HardwareStateTracker, list_ports, PYSERIAL_OK

from spc_core import (
    SPCCore,
    IDLE, PAYLOAD_ARMED, GEOFENCE_CHECK, DELAY, TRIGGERING, TRIGGER_DONE, ERROR,
    STATUS_PWR_ON, STATUS_PAYLOAD_ARMED, STATUS_TRIGGERED,
    STATUS_GEOFENCE_FAIL, STATUS_SENSOR_ERR, STATUS_UART_TIMEOUT,
    STATUS_WATCHDOG_WARN, STATUS_ERROR,
    CMD_PAYLOAD_ARM, CMD_PAYLOAD_DISARM, CMD_TRIGGER_ACTIVATE,
    CMD_RESET_ERROR, CMD_POWER_OFF,
    SPC_MAX_HOME_DIST_M, SPC_MAX_SPEED_MS,
    SPC_MIN_ALTITUDE_M, SPC_MAX_ALTITUDE_M,
    SPC_MIN_TIMER_S, SPC_MAX_TIMER_S, SPC_TELEM_STALE_MS,
    SPC_I2C_PROX_THRESH,
)

# =============================================================================
#  Colour Palette
# =============================================================================
BG_MAIN   = "#0d0d1c"
BG_PANEL  = "#14142a"
BG_CARD   = "#1a1a35"
BG_INPUT  = "#1e1e3a"
BG_HEADER = "#0a0a18"
BORDER    = "#28285a"
BORDER_LT = "#3a3a6a"

C_CYAN    = "#00d4f5"
C_GREEN   = "#00e676"
C_YELLOW  = "#ffd060"
C_RED     = "#ff4444"
C_ORANGE  = "#ff8c00"
C_MAGENTA = "#da77ff"
C_TEXT    = "#dde0f0"
C_DIM     = "#5a5a8a"
C_WHITE   = "#ffffff"

STATE_PALETTE = {
    IDLE:           (BG_CARD,    C_DIM,     "#3a3a5a"),
    PAYLOAD_ARMED:  ("#0a2a0a",  C_GREEN,   "#00e676"),
    GEOFENCE_CHECK: ("#2a1a00",  C_YELLOW,  "#ffd060"),
    DELAY:          ("#0a1a2a",  C_CYAN,    "#00d4f5"),
    TRIGGERING:     ("#2a0a0a",  C_RED,     "#ff4444"),
    TRIGGER_DONE:   ("#0a2a0a",  C_GREEN,   "#00e676"),
    ERROR:          ("#2a0000",  C_RED,     "#ff4444"),
}

# =============================================================================
#  Master QSS stylesheet
# =============================================================================
QSS = f"""
* {{
    font-family: 'Segoe UI', 'Arial', sans-serif;
}}
QMainWindow, QWidget {{
    background-color: {BG_MAIN};
    color: {C_TEXT};
}}
QGroupBox {{
    background-color: {BG_PANEL};
    border: 1px solid {BORDER};
    border-radius: 8px;
    margin-top: 24px;
    padding-top: 6px;
}}
QGroupBox::title {{
    subcontrol-origin: margin;
    left: 12px;
    padding: 3px 10px 3px 10px;
    background-color: {BG_HEADER};
    border: 1px solid {BORDER_LT};
    border-radius: 5px;
    color: {C_CYAN};
    font-size: 10px;
    font-weight: bold;
    letter-spacing: 2px;
}}
QPushButton {{
    background-color: {BG_INPUT};
    color: {C_TEXT};
    border: 1px solid {BORDER_LT};
    border-radius: 6px;
    padding: 7px 14px;
    font-size: 12px;
    font-weight: 600;
}}
QPushButton:hover {{
    background-color: #26264a;
    border-color: {C_CYAN};
    color: {C_CYAN};
}}
QPushButton:pressed {{
    background-color: {BG_MAIN};
}}
QPushButton#p_arm {{
    background: #0d280d; border-color: {C_GREEN}; color: {C_GREEN};
}}
QPushButton#p_arm:hover {{ background: #1a3d1a; }}

QPushButton#p_disarm {{
    background: #28220a; border-color: {C_YELLOW}; color: {C_YELLOW};
}}
QPushButton#p_disarm:hover {{ background: #3d3310; }}

QPushButton#p_trigger {{
    background: #280d0d; border-color: {C_ORANGE}; color: {C_ORANGE};
}}
QPushButton#p_trigger:hover {{ background: #3d1414; }}

QPushButton#p_reset {{
    background: #280000; border-color: {C_RED}; color: {C_RED};
}}
QPushButton#p_reset:hover {{ background: #3d0000; }}

QPushButton#p_status {{
    background: #0d1428; border-color: {C_CYAN}; color: {C_CYAN};
}}
QPushButton#p_status:hover {{ background: #0d1e3d; }}

QPushButton#p_off {{
    background: {BG_INPUT}; border-color: {C_DIM}; color: {C_DIM};
}}
QPushButton#p_off:hover {{ color: {C_TEXT}; border-color: {C_TEXT}; }}

QPushButton#p_auto {{
    background: #0a1e3a; border: 2px solid {C_CYAN}; color: {C_CYAN};
    font-size: 13px; font-weight: bold; border-radius: 6px; padding: 10px;
    letter-spacing: 1px;
}}
QPushButton#p_auto:hover {{ background: #0a2a50; }}

QPushButton#p_send {{
    background: #0a1e28; border: 1px solid {C_CYAN}; color: {C_CYAN};
    border-radius: 5px; font-weight: bold;
}}
QPushButton#p_send:hover {{ background: #0a2a3a; }}

QLineEdit {{
    background-color: {BG_INPUT};
    color: {C_TEXT};
    border: 1px solid {BORDER_LT};
    border-radius: 4px;
    padding: 4px 8px;
    font-family: 'Consolas', monospace;
    font-size: 13px;
    selection-background-color: {C_CYAN};
}}
QLineEdit:focus {{
    border-color: {C_CYAN};
}}
QTextEdit {{
    background-color: #08081a;
    color: {C_TEXT};
    border: 1px solid {BORDER};
    border-radius: 4px;
    font-family: 'Consolas', 'Courier New', monospace;
    font-size: 12px;
    line-height: 1.5;
}}
QScrollBar:vertical {{
    background: {BG_PANEL}; width: 8px; border-radius: 4px; border: none;
}}
QScrollBar::handle:vertical {{
    background: {BORDER_LT}; border-radius: 4px; min-height: 30px;
}}
QScrollBar::handle:vertical:hover {{
    background: {C_CYAN};
}}
QScrollBar::add-line:vertical, QScrollBar::sub-line:vertical {{ height: 0; }}
QScrollBar::add-page:vertical, QScrollBar::sub-page:vertical {{ background: none; }}
QSlider::groove:horizontal {{
    background: {BG_INPUT}; height: 6px; border-radius: 3px;
    border: 1px solid {BORDER};
}}
QSlider::handle:horizontal {{
    background: {C_CYAN}; width: 16px; height: 16px;
    margin: -5px 0; border-radius: 8px;
    border: 2px solid {BG_MAIN};
}}
QSlider::sub-page:horizontal {{
    background: {C_CYAN}; border-radius: 3px;
}}
QStatusBar {{
    background-color: {BG_HEADER};
    border-top: 1px solid {BORDER};
    color: {C_DIM};
    font-size: 11px;
    padding: 2px 8px;
}}
QSplitter::handle {{
    background: {BORDER};
}}
"""

# =============================================================================
#  Re-usable atomic widgets
# =============================================================================

class LED(QWidget):
    """Hardware-style LED indicator with radial glow when on."""

    def __init__(self, diameter: int = 14, parent=None):
        super().__init__(parent)
        self._d   = diameter
        self._on  = False
        self._col = QColor(C_GREEN)
        self.setFixedSize(diameter + 4, diameter + 4)

    def set(self, on: bool, color: str = C_GREEN):
        self._on  = on
        self._col = QColor(color)
        self.update()

    def paintEvent(self, _event):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        cx, cy = self.width() // 2, self.height() // 2
        r = self._d // 2

        if self._on:
            # Soft outer glow
            glow = QRadialGradient(cx, cy, r + 3)
            glow_col = QColor(self._col)
            glow_col.setAlpha(50)
            glow.setColorAt(0.0, glow_col)
            glow.setColorAt(1.0, QColor(0, 0, 0, 0))
            p.setBrush(QBrush(glow))
            p.setPen(Qt.NoPen)
            p.drawEllipse(cx - r - 3, cy - r - 3, (r + 3) * 2, (r + 3) * 2)

            # Core gradient
            core = QRadialGradient(cx - r // 4, cy - r // 4, r)
            core.setColorAt(0.0, self._col.lighter(180))
            core.setColorAt(0.5, self._col)
            core.setColorAt(1.0, self._col.darker(200))
            p.setBrush(QBrush(core))
            p.setPen(QPen(self._col.lighter(130), 0.8))
        else:
            p.setBrush(QBrush(QColor("#1a1a32")))
            p.setPen(QPen(QColor("#2a2a44"), 0.8))

        p.drawEllipse(cx - r, cy - r, r * 2, r * 2)


class StatusBadge(QLabel):
    """Small coloured badge — PASS / FAIL / WARN / ----."""

    _STYLES = {
        "ok":   (f"background:#0a300a; color:{C_GREEN};  border:1px solid {C_GREEN};"),
        "fail": (f"background:#300a0a; color:{C_RED};    border:1px solid {C_RED};"),
        "warn": (f"background:#30220a; color:{C_YELLOW}; border:1px solid {C_YELLOW};"),
        "dim":  (f"background:{BG_INPUT}; color:{C_DIM}; border:1px solid {BORDER};"),
    }
    _BASE = "border-radius:4px; font-size:10px; font-weight:bold; padding:2px 6px;"

    def __init__(self, parent=None):
        super().__init__("----", parent)
        self.setAlignment(Qt.AlignCenter)
        self.setFixedWidth(56)
        self._apply("dim", "----")

    def _apply(self, kind: str, text: str):
        self.setText(text)
        self.setStyleSheet(self._STYLES[kind] + self._BASE)

    def ok(self, t="PASS"):   self._apply("ok",   t)
    def fail(self, t="FAIL"): self._apply("fail", t)
    def warn(self, t="WARN"): self._apply("warn", t)
    def reset(self):          self._apply("dim",  "----")


class SectionHeader(QLabel):
    def __init__(self, text: str, parent=None):
        super().__init__(text, parent)
        self.setStyleSheet(
            f"color:{C_DIM}; font-size:9px; font-weight:bold;"
            f"letter-spacing:2px; padding:4px 0 2px 0;"
        )

# =============================================================================
#  Left column panels
# =============================================================================

class StateMachinePanel(QGroupBox):
    """Vertical FSM display – active state glows, others are dim."""

    _STATES = [IDLE, PAYLOAD_ARMED, GEOFENCE_CHECK, DELAY, TRIGGERING, TRIGGER_DONE, ERROR]

    def __init__(self):
        super().__init__("STATE MACHINE")
        self._labels: dict[str, QLabel] = {}
        self._build()

    def _build(self):
        v = QVBoxLayout(self)
        v.setContentsMargins(10, 8, 10, 10)
        v.setSpacing(2)

        for i, s in enumerate(self._STATES):
            lbl = QLabel(s.replace("_", " "))
            lbl.setAlignment(Qt.AlignCenter)
            lbl.setFixedHeight(30)
            lbl.setStyleSheet(self._inactive_style())
            v.addWidget(lbl)
            self._labels[s] = lbl

            if i < len(self._STATES) - 1 and s != TRIGGER_DONE:
                arrow = QLabel("  |")
                arrow.setStyleSheet(f"color:{C_DIM}; font-size:10px;")
                v.addWidget(arrow)

        v.addStretch()

    @staticmethod
    def _inactive_style():
        return (f"background:{BG_MAIN}; color:{C_DIM}; border:1px solid #22224a;"
                f"border-radius:5px; font-size:11px; padding:2px;")

    def set_state(self, state: str):
        for name, lbl in self._labels.items():
            if name == state:
                bg, fg, brd = STATE_PALETTE.get(name, (BG_CARD, C_TEXT, BORDER_LT))
                lbl.setStyleSheet(
                    f"background:{bg}; color:{fg}; border:2px solid {brd};"
                    f"border-radius:5px; font-size:11px; font-weight:bold; padding:2px;"
                )
            else:
                lbl.setStyleSheet(self._inactive_style())


class GPIOPanel(QGroupBox):
    _PINS = [
        ("TRIG_ON",  "PC0", C_RED),
        ("TRIG_OFF", "PC1", C_ORANGE),
        ("PWR_EN",   "PC2", C_GREEN),
        ("FBK",      "PC3", C_CYAN),
        ("XSHUNT",   "PC4", C_YELLOW),
    ]

    def __init__(self):
        super().__init__("GPIO RAIL")
        self._leds:  dict[str, LED]    = {}
        self._vlabs: dict[str, QLabel] = {}
        self._build()

    def _build(self):
        g = QGridLayout(self)
        g.setContentsMargins(10, 6, 10, 10)
        g.setSpacing(5)
        g.setColumnStretch(1, 1)

        for row, (pin, addr, col) in enumerate(self._PINS):
            led  = LED(11)
            name = QLabel(f"{addr}  {pin}")
            name.setStyleSheet(
                f"color:{C_DIM}; font-family:'Consolas'; font-size:11px;"
            )
            val  = QLabel("LOW")
            val.setAlignment(Qt.AlignRight | Qt.AlignVCenter)
            val.setStyleSheet(
                f"color:{C_DIM}; font-family:'Consolas'; font-size:11px; min-width:36px;"
            )
            g.addWidget(led,  row, 0, Qt.AlignCenter)
            g.addWidget(name, row, 1)
            g.addWidget(val,  row, 2)
            self._leds[pin]  = led
            self._vlabs[pin] = val

    def update_gpio(self, gpio: dict):
        for pin, state in gpio.items():
            if pin not in self._leds:
                continue
            col = next((c for p, _, c in self._PINS if p == pin), C_GREEN)
            self._leds[pin].set(state, col)
            if state:
                self._vlabs[pin].setText("HIGH")
                self._vlabs[pin].setStyleSheet(
                    f"color:{col}; font-family:'Consolas'; font-size:11px;"
                    f"font-weight:bold; min-width:36px;"
                )
            else:
                self._vlabs[pin].setText("LOW")
                self._vlabs[pin].setStyleSheet(
                    f"color:{C_DIM}; font-family:'Consolas'; font-size:11px; min-width:36px;"
                )


class DiagnosticsPanel(QGroupBox):
    _FIELDS = [
        ("Packets RX",  "packets_rx",       C_CYAN),
        ("Packets TX",  "packets_tx",       C_CYAN),
        ("Chksum Err",  "checksum_errors",  C_RED),
        ("Timeouts",    "timeout_events",   C_YELLOW),
        ("Unknown Msg", "unknown_msg",      C_ORANGE),
        ("Uptime",      "uptime",           C_TEXT),
    ]

    def __init__(self):
        super().__init__("DIAGNOSTICS")
        self._vals: dict[str, QLabel] = {}
        self._build()

    def _build(self):
        g = QGridLayout(self)
        g.setContentsMargins(10, 6, 10, 10)
        g.setSpacing(4)

        for row, (label, key, col) in enumerate(self._FIELDS):
            lbl = QLabel(label)
            lbl.setStyleSheet(f"color:{C_DIM}; font-size:11px;")
            val = QLabel("0")
            val.setAlignment(Qt.AlignRight)
            val.setStyleSheet(
                f"color:{col}; font-family:'Consolas'; font-size:13px; font-weight:bold;"
            )
            g.addWidget(lbl, row, 0)
            g.addWidget(val, row, 1)
            self._vals[key] = val

    def update_diag(self, diag: dict, uptime: int):
        for key, lbl in self._vals.items():
            if key == "uptime":
                m, s = divmod(uptime, 60)
                h, m = divmod(m, 60)
                lbl.setText(f"{h:02d}:{m:02d}:{s:02d}")
                lbl.setStyleSheet(
                    f"color:{C_TEXT}; font-family:'Consolas'; font-size:13px; font-weight:bold;"
                )
            else:
                v = diag.get(key, 0)
                lbl.setText(str(v))
                col = C_RED if (v > 0 and key in ("checksum_errors", "timeout_events", "unknown_msg")) else C_CYAN
                lbl.setStyleSheet(
                    f"color:{col}; font-family:'Consolas'; font-size:13px; font-weight:bold;"
                )

# =============================================================================
#  Centre panels
# =============================================================================

class StatusRegPanel(QGroupBox):
    _BITS = [
        (STATUS_PWR_ON,        "PWR_ON",    C_GREEN),
        (STATUS_PAYLOAD_ARMED, "ARMED",     C_ORANGE),
        (STATUS_TRIGGERED,     "TRIGGERED", C_CYAN),
        (STATUS_GEOFENCE_FAIL, "GEO_FAIL",  C_RED),
        (STATUS_SENSOR_ERR,    "SENS_ERR",  C_RED),
        (STATUS_UART_TIMEOUT,  "UART_TMO",  C_YELLOW),
        (STATUS_WATCHDOG_WARN, "WDG_WARN",  C_ORANGE),
        (STATUS_ERROR,         "ERROR",     C_RED),
    ]

    def __init__(self):
        super().__init__("STATUS REGISTER")
        self._leds: dict[int, tuple] = {}
        self._build()

    def _build(self):
        root = QVBoxLayout(self)
        root.setContentsMargins(10, 6, 10, 10)
        root.setSpacing(6)

        self._hex = QLabel("0x00")
        self._hex.setAlignment(Qt.AlignCenter)
        self._hex.setStyleSheet(
            f"color:{C_CYAN}; font-family:'Consolas'; font-size:22px; font-weight:bold;"
            f"background:{BG_INPUT}; border:1px solid {BORDER_LT}; border-radius:5px; padding:4px;"
        )
        root.addWidget(self._hex)

        grid = QGridLayout()
        grid.setSpacing(6)
        for i, (bit, name, col) in enumerate(self._BITS):
            r, c = divmod(i, 2)
            led  = LED(9)
            lbl  = QLabel(name)
            lbl.setStyleSheet(
                f"color:{C_DIM}; font-size:11px; font-family:'Consolas';"
            )
            cell = QHBoxLayout()
            cell.setSpacing(4)
            cell.addWidget(led)
            cell.addWidget(lbl)
            grid.addLayout(cell, r, c)
            self._leds[bit] = (led, col)

        root.addLayout(grid)

    def update_status(self, status: int):
        self._hex.setText(f"0x{status:02X}")
        for bit, (led, col) in self._leds.items():
            led.set(bool(status & bit), col)


class GeofencePanel(QGroupBox):
    _ROWS = [
        ("Data Age",  "age_ms", "< 2 000 ms"),
        ("Home Dist", "dist",   "<= 500 m"),
        ("Speed",     "spd",    "<= 15 m/s"),
        ("Altitude",  "alt",    "10 – 120 m"),
        ("Timer",     "timer",  "10 – 600 s"),
    ]
    _UNITS = {"age_ms": "ms", "dist": "m", "spd": "m/s", "alt": "m", "timer": "s"}

    def __init__(self):
        super().__init__("GEOFENCE DASHBOARD")
        self._vals:   dict[str, QLabel]      = {}
        self._badges: dict[str, StatusBadge] = {}
        self._build()

    def _build(self):
        g = QGridLayout(self)
        g.setContentsMargins(10, 6, 10, 10)
        g.setSpacing(6)
        g.setColumnStretch(1, 1)

        for col, hdr in enumerate(["PARAMETER", "CURRENT", "LIMIT", "STATUS"]):
            h = QLabel(hdr)
            h.setStyleSheet(
                f"color:{C_DIM}; font-size:9px; font-weight:bold; letter-spacing:1px;"
            )
            h.setAlignment(Qt.AlignCenter)
            g.addWidget(h, 0, col)

        for row, (name, key, limit) in enumerate(self._ROWS, 1):
            name_lbl = QLabel(name)
            name_lbl.setStyleSheet(f"color:{C_TEXT}; font-size:12px;")

            val_lbl = QLabel("---")
            val_lbl.setAlignment(Qt.AlignCenter)
            val_lbl.setStyleSheet(
                f"color:{C_CYAN}; font-family:'Consolas'; font-weight:bold; font-size:13px;"
            )

            lim_lbl = QLabel(limit)
            lim_lbl.setAlignment(Qt.AlignCenter)
            lim_lbl.setStyleSheet(f"color:{C_DIM}; font-size:11px;")

            badge = StatusBadge()

            g.addWidget(name_lbl, row, 0)
            g.addWidget(val_lbl,  row, 1)
            g.addWidget(lim_lbl,  row, 2)
            g.addWidget(badge,    row, 3, Qt.AlignCenter)

            self._vals[key]   = val_lbl
            self._badges[key] = badge

    def update_geo(self, fc: dict):
        checks = {
            "age_ms": (fc["age_ms"], fc["age_ms"] < SPC_TELEM_STALE_MS),
            "dist":   (fc["dist"],   fc["dist"]   <= SPC_MAX_HOME_DIST_M),
            "spd":    (fc["spd"],    fc["spd"]    <= SPC_MAX_SPEED_MS),
            "alt":    (fc["alt"],    SPC_MIN_ALTITUDE_M <= fc["alt"] <= SPC_MAX_ALTITUDE_M),
            "timer":  (fc["timer"],  SPC_MIN_TIMER_S    <= fc["timer"] <= SPC_MAX_TIMER_S),
        }
        for key, (val, ok) in checks.items():
            unit = self._UNITS[key]
            self._vals[key].setText(f"{val} {unit}")
            self._badges[key].ok() if ok else self._badges[key].fail()

# =============================================================================
#  Right column  –  Flight Controller Console
# =============================================================================

class FCConsolePanel(QGroupBox):
    """All user interaction: commands, telemetry input, proximity slider."""

    command_ready = pyqtSignal(str)   # emits raw packet strings or special tokens

    def __init__(self):
        super().__init__("FLIGHT CONTROLLER CONSOLE")
        self._build()

    def _build(self):
        v = QVBoxLayout(self)
        v.setContentsMargins(12, 10, 12, 12)
        v.setSpacing(10)

        # ── Command buttons ───────────────────────────────────────────────────
        v.addWidget(SectionHeader("COMMANDS"))
        btn_grid = QGridLayout()
        btn_grid.setSpacing(6)

        btns = [
            ("ARM",       "p_arm",     CMD_PAYLOAD_ARM),
            ("DISARM",    "p_disarm",  CMD_PAYLOAD_DISARM),
            ("TRIGGER",   "p_trigger", CMD_TRIGGER_ACTIVATE),
            ("RESET ERR", "p_reset",   CMD_RESET_ERROR),
            ("STATUS",    "p_status",  None),
            ("POWER OFF", "p_off",     CMD_POWER_OFF),
        ]
        for i, (label, oid, cmd) in enumerate(btns):
            btn = QPushButton(label)
            btn.setObjectName(oid)
            r, c = divmod(i, 3)
            btn_grid.addWidget(btn, r, c)
            if cmd is not None:
                btn.clicked.connect(lambda _, c=cmd: self._emit_cmd(c))
            else:
                btn.clicked.connect(self._emit_status)

        v.addLayout(btn_grid)

        # ── Divider ───────────────────────────────────────────────────────────
        v.addWidget(self._hline())

        # ── Telemetry input ───────────────────────────────────────────────────
        v.addWidget(SectionHeader("FC TELEMETRY DATA"))
        form = QGridLayout()
        form.setSpacing(6)
        form.setColumnStretch(1, 1)

        self._inputs: dict[str, QLineEdit] = {}
        fields = [
            ("Timer (s)", "timer", "120"),
            ("Dist  (m)", "dist",  "45"),
            ("Alt   (m)", "alt",   "85"),
            ("Spd (m/s)", "spd",   "8"),
        ]
        for row, (lbl, key, val) in enumerate(fields):
            l = QLabel(lbl)
            l.setStyleSheet(f"color:{C_DIM}; font-size:12px;")
            e = QLineEdit(val)
            e.setFixedWidth(80)
            form.addWidget(l, row, 0)
            form.addWidget(e, row, 1)
            self._inputs[key] = e

        v.addLayout(form)

        send = QPushButton("SEND TELEMETRY")
        send.setObjectName("p_send")
        send.clicked.connect(self._emit_data)
        v.addWidget(send)

        # ── Divider ───────────────────────────────────────────────────────────
        v.addWidget(self._hline())

        # ── Proximity sensor ──────────────────────────────────────────────────
        v.addWidget(SectionHeader("I2C PROXIMITY SENSOR  (mm)"))

        prox_row = QHBoxLayout()
        self._prox_slider = QSlider(Qt.Horizontal)
        self._prox_slider.setRange(0, 500)
        self._prox_slider.setValue(500)

        self._prox_val = QLabel("500 mm")
        self._prox_val.setFixedWidth(64)
        self._prox_val.setAlignment(Qt.AlignRight | Qt.AlignVCenter)
        self._prox_val.setStyleSheet(
            f"color:{C_CYAN}; font-family:'Consolas'; font-weight:bold;"
        )
        self._prox_slider.valueChanged.connect(self._prox_changed)

        prox_row.addWidget(self._prox_slider)
        prox_row.addWidget(self._prox_val)
        v.addLayout(prox_row)

        self._prox_info = QLabel("No object detected")
        self._prox_info.setStyleSheet(f"color:{C_DIM}; font-size:11px;")
        v.addWidget(self._prox_info)

        # ── Divider ───────────────────────────────────────────────────────────
        v.addWidget(self._hline())

        # ── Auto sequence ─────────────────────────────────────────────────────
        auto = QPushButton("RUN AUTO SEQUENCE")
        auto.setObjectName("p_auto")
        auto.clicked.connect(lambda: self.command_ready.emit("AUTO"))
        v.addWidget(auto)

        v.addStretch()

    # ── Helpers ───────────────────────────────────────────────────────────────
    @staticmethod
    def _hline() -> QFrame:
        f = QFrame()
        f.setFrameShape(QFrame.HLine)
        f.setStyleSheet(f"color:{BORDER};")
        return f

    @staticmethod
    def _xor(msg: str) -> int:
        ck = 0
        for c in msg:
            ck ^= ord(c)
        return ck

    def _pkt(self, body: str) -> str:
        return f"${body}*{self._xor(body):02X}\r\n"

    def _emit_cmd(self, cmd: int):
        self.command_ready.emit(self._pkt(f"WSTA_REQ,{cmd:02X}"))

    def _emit_status(self):
        self.command_ready.emit(self._pkt("FCSTA_REQ"))

    def _emit_data(self):
        try:
            t = int(self._inputs["timer"].text())
            d = int(self._inputs["dist"].text())
            a = int(self._inputs["alt"].text())
            s = int(self._inputs["spd"].text())
            self.command_ready.emit(
                self._pkt(f"FC_DATA,timer={t},dist={d},alt={a},spd={s}")
            )
        except ValueError:
            pass

    def _prox_changed(self, mm: int):
        self._prox_val.setText(f"{mm} mm")
        self.command_ready.emit(f"__PROX:{mm}")
        if mm < SPC_I2C_PROX_THRESH:
            self._prox_info.setText(f"OBJECT DETECTED  ({mm} mm < {SPC_I2C_PROX_THRESH} mm)")
            self._prox_info.setStyleSheet(
                f"color:{C_RED}; font-size:11px; font-weight:bold;"
            )
        else:
            self._prox_info.setText("No object detected")
            self._prox_info.setStyleSheet(f"color:{C_DIM}; font-size:11px;")

# =============================================================================
#  Packet log
# =============================================================================

class PacketLogPanel(QGroupBox):
    _COLORS = {
        "rx":    C_CYAN,
        "tx":    C_GREEN,
        "state": C_YELLOW,
        "ok":    C_GREEN,
        "warn":  C_YELLOW,
        "error": C_RED,
        "boot":  C_GREEN,
        "info":  C_TEXT,
    }

    def __init__(self):
        super().__init__("EVENT & PACKET LOG")
        self._build()

    def _build(self):
        v = QVBoxLayout(self)
        v.setContentsMargins(6, 4, 6, 6)
        v.setSpacing(4)

        self._log = QTextEdit()
        self._log.setReadOnly(True)
        self._log.setLineWrapMode(QTextEdit.NoWrap)
        v.addWidget(self._log)

        row = QHBoxLayout()
        row.addStretch()
        clr_btn = QPushButton("CLEAR LOG")
        clr_btn.setFixedWidth(100)
        clr_btn.setStyleSheet(
            f"QPushButton {{ background:{BG_INPUT}; color:{C_DIM}; border:1px solid {BORDER};"
            f"border-radius:4px; font-size:11px; padding:3px; }}"
            f"QPushButton:hover {{ color:{C_TEXT}; border-color:{BORDER_LT}; }}"
        )
        clr_btn.clicked.connect(self._log.clear)
        row.addWidget(clr_btn)
        v.addLayout(row)

    def append(self, msg: str, level: str):
        color = self._COLORS.get(level, C_TEXT)
        safe  = (msg.replace("&", "&amp;")
                    .replace("<", "&lt;")
                    .replace(">", "&gt;"))
        self._log.append(
            f'<span style="color:{color};font-family:Consolas,monospace;">{safe}</span>'
        )
        sb = self._log.verticalScrollBar()
        sb.setValue(sb.maximum())

# =============================================================================
#  Main Application Window
# =============================================================================

class MainWindow(QMainWindow):

    _log_signal = pyqtSignal(str, str)   # (message, level)

    def __init__(self):
        super().__init__()

        # ── Simulator engine (SIM mode) ───────────────────────────────────────
        self._spc = SPCCore()
        self._log_signal.connect(self._do_append_log)
        self._spc.on_log = lambda msg, lvl: self._log_signal.emit(msg, lvl)
        self._spc.on_tx  = None

        # ── Hardware bridge (HW mode) ─────────────────────────────────────────
        self._bridge  = SerialBridge()
        self._hw_snap = HardwareStateTracker()

        self._bridge.on_log        = lambda m, l: self._log_signal.emit(m, l)
        self._bridge.on_packet     = self._on_hw_packet
        self._bridge.on_connect    = self._on_hw_connect
        self._bridge.on_disconnect = self._on_hw_disconnect

        # ── Mode flag: "SIM" or "HW" ──────────────────────────────────────────
        self._mode = "SIM"

        self.setWindowTitle("SPC Firmware Simulator  |  STM32F407VGT6  |  SRS v1.0")
        self.resize(1440, 900)
        self.setMinimumSize(1200, 720)
        self.setStyleSheet(QSS)

        self._build()
        self._start_timers()

    # ── Build UI ──────────────────────────────────────────────────────────────

    def _build(self):
        root_w = QWidget()
        self.setCentralWidget(root_w)
        root = QVBoxLayout(root_w)
        root.setContentsMargins(0, 0, 0, 0)
        root.setSpacing(0)

        root.addWidget(self._build_header())
        root.addWidget(self._build_connection_bar())
        root.addWidget(self._build_body(), stretch=1)
        self._build_statusbar()

    def _build_header(self) -> QWidget:
        bar = QWidget()
        bar.setFixedHeight(64)
        bar.setStyleSheet(
            f"background:{BG_HEADER}; border-bottom:2px solid {C_CYAN};"
        )
        h = QHBoxLayout(bar)
        h.setContentsMargins(18, 0, 18, 0)

        # Left: brand
        brand_col = QVBoxLayout()
        brand_col.setSpacing(1)

        title = QLabel("SPC FIRMWARE SIMULATOR")
        title.setStyleSheet(
            f"color:{C_WHITE}; font-size:17px; font-weight:bold; letter-spacing:3px;"
        )
        sub = QLabel(
            "STM32F407VGT6  |  ARM Cortex-M4  @  168 MHz  |  Smart Payload Controller  |  SRS v1.0"
        )
        sub.setStyleSheet(f"color:{C_CYAN}; font-size:10px; letter-spacing:1px;")
        brand_col.addWidget(title)
        brand_col.addWidget(sub)
        h.addLayout(brand_col)
        h.addStretch()

        # Right: current state badge + connection indicator
        self._hdr_state = QLabel("  STATE: IDLE  ")
        self._hdr_state.setStyleSheet(
            f"color:{C_DIM}; background:{BG_CARD}; border:1px solid {BORDER_LT};"
            f"border-radius:5px; font-family:'Consolas'; font-size:14px;"
            f"font-weight:bold; padding:4px 14px; letter-spacing:1px;"
        )

        conn_led = LED(10)
        conn_led.set(True, C_GREEN)
        conn_lbl = QLabel("SIMULATOR ONLINE")
        conn_lbl.setStyleSheet(f"color:{C_GREEN}; font-size:11px; font-weight:bold;")

        help_btn = QPushButton("?  HELP")
        help_btn.setFixedSize(76, 30)
        help_btn.setStyleSheet(
            f"QPushButton {{ background:{BG_INPUT}; color:{C_CYAN}; border:1px solid {C_CYAN};"
            f"border-radius:5px; font-size:12px; font-weight:bold; }}"
            f"QPushButton:hover {{ background:#0a2a3a; }}"
        )
        help_btn.clicked.connect(self._show_tutorial)

        h.addWidget(self._hdr_state)
        h.addSpacing(18)
        h.addWidget(conn_led)
        h.addWidget(conn_lbl)
        h.addSpacing(12)
        h.addWidget(help_btn)
        h.addSpacing(4)

        return bar

    def _build_connection_bar(self) -> QWidget:
        """
        Second toolbar row below the header.
        Left side  : mode toggle (SIM / HW)
        Right side : COM port selector, baud rate, scan & connect buttons
        """
        bar = QWidget()
        bar.setFixedHeight(46)
        bar.setStyleSheet(
            f"background:{BG_CARD}; border-bottom:1px solid {BORDER};"
        )
        h = QHBoxLayout(bar)
        h.setContentsMargins(16, 0, 16, 0)
        h.setSpacing(10)

        # ── Mode toggle ───────────────────────────────────────────────────────
        mode_lbl = QLabel("MODE:")
        mode_lbl.setStyleSheet(f"color:{C_DIM}; font-size:11px; font-weight:bold; letter-spacing:1px;")
        h.addWidget(mode_lbl)

        self._btn_sim = QPushButton("  SIMULATOR  ")
        self._btn_hw  = QPushButton("  HARDWARE   ")
        for btn in (self._btn_sim, self._btn_hw):
            btn.setFixedHeight(28)
            btn.setStyleSheet(
                f"QPushButton {{ background:{BG_INPUT}; color:{C_DIM}; border:1px solid {BORDER};"
                f"border-radius:4px; font-size:11px; font-weight:bold; padding:2px 10px; }}"
                f"QPushButton:hover {{ border-color:{C_CYAN}; color:{C_TEXT}; }}"
            )
        self._btn_sim.clicked.connect(lambda: self._set_mode("SIM"))
        self._btn_hw.clicked.connect( lambda: self._set_mode("HW"))
        h.addWidget(self._btn_sim)
        h.addWidget(self._btn_hw)
        self._apply_mode_style()

        # ── Separator ─────────────────────────────────────────────────────────
        sep = QFrame()
        sep.setFrameShape(QFrame.VLine)
        sep.setStyleSheet(f"color:{BORDER};")
        sep.setFixedWidth(2)
        h.addWidget(sep)

        # ── Port selector ─────────────────────────────────────────────────────
        port_lbl = QLabel("PORT:")
        port_lbl.setStyleSheet(f"color:{C_DIM}; font-size:11px; font-weight:bold; letter-spacing:1px;")
        h.addWidget(port_lbl)

        self._port_combo = QComboBox()
        self._port_combo.setFixedWidth(110)
        self._port_combo.setFixedHeight(28)
        self._port_combo.setStyleSheet(
            f"QComboBox {{ background:{BG_INPUT}; color:{C_TEXT}; border:1px solid {BORDER_LT};"
            f"border-radius:4px; padding:2px 6px; font-family:'Consolas'; font-size:12px; }}"
            f"QComboBox::drop-down {{ border:none; }}"
            f"QComboBox QAbstractItemView {{ background:{BG_CARD}; color:{C_TEXT}; "
            f"border:1px solid {BORDER_LT}; selection-background-color:{C_CYAN}; "
            f"selection-color:{BG_MAIN}; }}"
        )
        self._refresh_ports()
        h.addWidget(self._port_combo)

        baud_lbl = QLabel("BAUD:")
        baud_lbl.setStyleSheet(f"color:{C_DIM}; font-size:11px; font-weight:bold; letter-spacing:1px;")
        h.addWidget(baud_lbl)

        self._baud_combo = QComboBox()
        self._baud_combo.setFixedWidth(90)
        self._baud_combo.setFixedHeight(28)
        self._baud_combo.setStyleSheet(self._port_combo.styleSheet())
        for baud in ["115200", "9600", "57600", "230400", "460800"]:
            self._baud_combo.addItem(baud)
        h.addWidget(self._baud_combo)

        # Scan button
        scan_btn = QPushButton("SCAN")
        scan_btn.setFixedSize(60, 28)
        scan_btn.setStyleSheet(
            f"QPushButton {{ background:{BG_INPUT}; color:{C_DIM}; border:1px solid {BORDER};"
            f"border-radius:4px; font-size:11px; }}"
            f"QPushButton:hover {{ color:{C_TEXT}; border-color:{C_CYAN}; }}"
        )
        scan_btn.clicked.connect(self._refresh_ports)
        h.addWidget(scan_btn)

        # Connect / Disconnect button
        self._conn_btn = QPushButton("CONNECT")
        self._conn_btn.setFixedSize(100, 28)
        self._conn_btn.setStyleSheet(
            f"QPushButton {{ background:#0a2a0a; color:{C_GREEN}; border:1px solid {C_GREEN};"
            f"border-radius:4px; font-size:12px; font-weight:bold; }}"
            f"QPushButton:hover {{ background:#143a14; }}"
        )
        self._conn_btn.clicked.connect(self._toggle_connect)
        h.addWidget(self._conn_btn)

        # Connection status LED + label
        self._hw_led = LED(10)
        self._hw_led.set(False, C_GREEN)
        self._hw_status_lbl = QLabel("Not connected")
        self._hw_status_lbl.setStyleSheet(f"color:{C_DIM}; font-size:11px;")
        h.addWidget(self._hw_led)
        h.addWidget(self._hw_status_lbl)

        h.addStretch()

        # Hint text
        if not PYSERIAL_OK:
            hint = QLabel("  pyserial not found – run: pip install pyserial")
            hint.setStyleSheet(f"color:{C_RED}; font-size:11px;")
            h.addWidget(hint)

        return bar

    # ── Connection bar helpers ────────────────────────────────────────────────

    def _refresh_ports(self):
        self._port_combo.clear()
        ports = list_ports()
        if ports:
            for p in ports:
                self._port_combo.addItem(p)
        else:
            self._port_combo.addItem("(none found)")

    def _set_mode(self, mode: str):
        self._mode = mode
        self._apply_mode_style()
        self._log_signal.emit(
            f"Mode switched to  {mode}  "
            + ("(software simulation)" if mode == "SIM" else "(real hardware via serial port)"),
            "warn",
        )

    def _apply_mode_style(self):
        active   = f"background:#0a2a3a; color:{C_CYAN}; border:2px solid {C_CYAN};"  \
                   f"border-radius:4px; font-size:11px; font-weight:bold; padding:2px 10px;"
        inactive = f"background:{BG_INPUT}; color:{C_DIM}; border:1px solid {BORDER};"  \
                   f"border-radius:4px; font-size:11px; font-weight:bold; padding:2px 10px;"
        self._btn_sim.setStyleSheet(
            f"QPushButton {{ {active if self._mode == 'SIM' else inactive} }}"
            f"QPushButton:hover {{ border-color:{C_CYAN}; color:{C_TEXT}; }}"
        )
        self._btn_hw.setStyleSheet(
            f"QPushButton {{ {active if self._mode == 'HW' else inactive} }}"
            f"QPushButton:hover {{ border-color:{C_CYAN}; color:{C_TEXT}; }}"
        )

    def _toggle_connect(self):
        if self._bridge.connected:
            self._bridge.disconnect()
        else:
            port = self._port_combo.currentText()
            baud = int(self._baud_combo.currentText())
            ok   = self._bridge.connect(port, baud)
            if ok:
                self._set_mode("HW")

    def _on_hw_connect(self):
        self._hw_led.set(True, C_GREEN)
        self._hw_status_lbl.setText(
            f"  {self._port_combo.currentText()}  "
            f"{self._baud_combo.currentText()} baud  8N1"
        )
        self._hw_status_lbl.setStyleSheet(f"color:{C_GREEN}; font-size:11px; font-weight:bold;")
        self._conn_btn.setText("DISCONNECT")
        self._conn_btn.setStyleSheet(
            f"QPushButton {{ background:#2a0a0a; color:{C_RED}; border:1px solid {C_RED};"
            f"border-radius:4px; font-size:12px; font-weight:bold; }}"
            f"QPushButton:hover {{ background:#3d1010; }}"
        )
        self._hw_snap = HardwareStateTracker()

    def _on_hw_disconnect(self):
        self._hw_led.set(False, C_GREEN)
        self._hw_status_lbl.setText("Not connected")
        self._hw_status_lbl.setStyleSheet(f"color:{C_DIM}; font-size:11px;")
        self._conn_btn.setText("CONNECT")
        self._conn_btn.setStyleSheet(
            f"QPushButton {{ background:#0a2a0a; color:{C_GREEN}; border:1px solid {C_GREEN};"
            f"border-radius:4px; font-size:12px; font-weight:bold; }}"
            f"QPushButton:hover {{ background:#143a14; }}"
        )

    def _on_hw_packet(self, body: str):
        """Called from serial read thread – ingest into tracker (thread safe)."""
        self._hw_snap.ingest(body)

    def _build_body(self) -> QWidget:
        outer = QSplitter(Qt.Vertical)
        outer.setHandleWidth(4)

        # ── Top row ───────────────────────────────────────────────────────────
        top_w = QWidget()
        top   = QHBoxLayout(top_w)
        top.setContentsMargins(8, 8, 8, 4)
        top.setSpacing(8)

        # Col-1: State machine + GPIO + Diagnostics
        col1 = QWidget()
        c1   = QVBoxLayout(col1)
        c1.setSpacing(8)
        c1.setContentsMargins(0, 0, 0, 0)

        self._sm_panel   = StateMachinePanel()
        self._gpio_panel = GPIOPanel()
        self._diag_panel = DiagnosticsPanel()

        c1.addWidget(self._sm_panel)
        c1.addWidget(self._gpio_panel)
        c1.addWidget(self._diag_panel)
        col1.setFixedWidth(215)

        # Col-2: Status register + Geofence
        col2 = QWidget()
        c2   = QVBoxLayout(col2)
        c2.setSpacing(8)
        c2.setContentsMargins(0, 0, 0, 0)

        self._status_panel = StatusRegPanel()
        self._geo_panel    = GeofencePanel()

        c2.addWidget(self._status_panel)
        c2.addWidget(self._geo_panel)
        c2.addStretch()

        # Col-3: FC console
        self._fc_panel = FCConsolePanel()
        self._fc_panel.command_ready.connect(self._on_command)

        top.addWidget(col1)
        top.addWidget(col2, stretch=1)
        top.addWidget(self._fc_panel, stretch=1)

        # ── Bottom: Log ───────────────────────────────────────────────────────
        self._log_panel = PacketLogPanel()

        outer.addWidget(top_w)
        outer.addWidget(self._log_panel)
        outer.setStretchFactor(0, 3)
        outer.setStretchFactor(1, 1)
        outer.setSizes([580, 220])

        return outer

    def _build_statusbar(self):
        self._sb = self.statusBar()
        self._sb.showMessage(
            "Ready  |  SPC Firmware Simulator  |  STM32F407VGT6  |  SRS v1.0"
        )

    # ── Timers ────────────────────────────────────────────────────────────────

    def _start_timers(self):
        self._tick_timer = QTimer(self)
        self._tick_timer.timeout.connect(self._tick)
        self._tick_timer.start(50)       # SPC tick every 50 ms

        self._ui_timer = QTimer(self)
        self._ui_timer.timeout.connect(self._refresh)
        self._ui_timer.start(100)        # UI refresh every 100 ms

    def _tick(self):
        # Only tick the simulator in SIM mode (HW mode runs on the real MCU)
        if self._mode == "SIM":
            self._spc.tick()

    def _refresh(self):
        snap  = self._hw_snap.snapshot() if self._mode == "HW" else self._spc.snapshot()
        state = snap["state"]

        # Header badge
        _, fg, brd = STATE_PALETTE.get(state, (BG_CARD, C_DIM, BORDER_LT))
        self._hdr_state.setText(f"  STATE: {state}  ")
        self._hdr_state.setStyleSheet(
            f"color:{fg}; background:{BG_CARD}; border:2px solid {brd};"
            f"border-radius:5px; font-family:'Consolas'; font-size:14px;"
            f"font-weight:bold; padding:4px 14px; letter-spacing:1px;"
        )

        # Panels
        self._sm_panel.set_state(state)
        self._gpio_panel.update_gpio(snap["gpio"])
        self._geo_panel.update_geo(snap["fc_data"])
        self._status_panel.update_status(snap["status"])
        self._diag_panel.update_diag(snap["diag"], snap["uptime_s"])

        # Status bar
        d = snap["diag"]
        m, s = divmod(snap["uptime_s"], 60)
        self._sb.showMessage(
            f"{'[SIM]' if self._mode == 'SIM' else '[HW ' + self._port_combo.currentText() + ']'}   "
            f"State: {state}    "
            f"RX: {d['packets_rx']}   TX: {d['packets_tx']}   "
            f"Errors: {d['checksum_errors']}    "
            f"Uptime: {m:02d}:{s:02d}    "
            f"SPC Firmware Simulator  |  STM32F407VGT6"
        )

    # ── Command routing ───────────────────────────────────────────────────────

    def _on_command(self, cmd: str):
        if cmd.startswith("__PROX:"):
            # Proximity is only meaningful in SIM mode
            if self._mode == "SIM":
                self._spc.set_prox(int(cmd.split(":")[1]))
            else:
                self._log_signal.emit(
                    "[INFO]  Proximity slider is only used in SIM mode.", "warn"
                )
        elif cmd == "AUTO":
            threading.Thread(target=self._auto_sequence, daemon=True).start()
        else:
            if self._mode == "SIM":
                self._spc.receive_packet(cmd)
            else:
                # HW mode: send the real packet down the serial port
                if self._bridge.connected:
                    # Track FC_DATA locally so geofence panel still updates
                    if "FC_DATA," in cmd:
                        self._parse_fc_data_for_hw(cmd)
                    self._bridge.send(cmd)
                    self._hw_snap.tx_increment()
                else:
                    self._log_signal.emit(
                        "[HW]  Not connected – click CONNECT first.", "error"
                    )

    def _parse_fc_data_for_hw(self, pkt: str):
        """Extract FC_DATA values from packet so geofence panel shows them in HW mode."""
        try:
            body = pkt[1:pkt.index("*")]
            fields = body.split(",")[1:]
            kv = {}
            for f in fields:
                k, v = f.split("=")
                kv[k] = int(v)
            self._hw_snap.update_fc_data(
                kv.get("timer", 0), kv.get("dist", 0),
                kv.get("alt", 0),   kv.get("spd", 0),
            )
        except Exception:
            pass

    def _auto_sequence(self):
        def xor(m):
            c = 0
            for ch in m: c ^= ord(ch)
            return c
        def pkt(body): return f"${body}*{xor(body):02X}\r\n"

        steps = [
            pkt("FC_DATA,timer=120,dist=45,alt=85,spd=8"),
            pkt(f"WSTA_REQ,{CMD_PAYLOAD_ARM:02X}"),
            pkt(f"WSTA_REQ,{CMD_TRIGGER_ACTIVATE:02X}"),
        ]
        for p in steps:
            self._spc.receive_packet(p)
            time.sleep(0.8)

    # ── Log (thread-safe via signal) ──────────────────────────────────────────

    @pyqtSlot(str, str)
    def _do_append_log(self, msg: str, level: str):
        self._log_panel.append(msg, level)

    # ── Tutorial ──────────────────────────────────────────────────────────────

    def _show_tutorial(self):
        from tutorial import TutorialDialog
        dlg = TutorialDialog(self)
        dlg.exec_()


# =============================================================================
#  Entry point
# =============================================================================

def main():
    app = QApplication(sys.argv)
    app.setStyle("Fusion")

    # Base dark palette so native widgets inherit the dark background
    pal = QPalette()
    pal.setColor(QPalette.Window,          QColor(BG_MAIN))
    pal.setColor(QPalette.WindowText,      QColor(C_TEXT))
    pal.setColor(QPalette.Base,            QColor(BG_PANEL))
    pal.setColor(QPalette.AlternateBase,   QColor(BG_CARD))
    pal.setColor(QPalette.Text,            QColor(C_TEXT))
    pal.setColor(QPalette.Button,          QColor(BG_INPUT))
    pal.setColor(QPalette.ButtonText,      QColor(C_TEXT))
    pal.setColor(QPalette.Highlight,       QColor(C_CYAN))
    pal.setColor(QPalette.HighlightedText, QColor(BG_MAIN))
    app.setPalette(pal)

    win = MainWindow()
    win.show()
    sys.exit(app.exec_())


if __name__ == "__main__":
    main()
