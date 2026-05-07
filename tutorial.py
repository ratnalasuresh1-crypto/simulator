"""
tutorial.py  -  In-application Tutorial Dialog
Launched from the Help button or  python tutorial.py
"""

from PyQt5.QtWidgets import (
    QApplication, QDialog, QVBoxLayout, QHBoxLayout, QLabel,
    QPushButton, QScrollArea, QWidget, QFrame, QTextEdit,
)
from PyQt5.QtCore import Qt
import sys

# ── Theme colours (subset so this file is self-contained) ────────────────────
BG   = "#0d0d1c"
CARD = "#16162a"
HDR  = "#0a0a18"
BRD  = "#28285a"
CYAN = "#00d4f5"
GRN  = "#00e676"
YLW  = "#ffd060"
RED  = "#ff4444"
ORG  = "#ff8c00"
TXT  = "#dde0f0"
DIM  = "#5a5a8a"

SECTIONS = [
    # (heading, colour, body_html)
    (
        "1.  What is this tool?",
        CYAN,
        f"""
<p>The <b>SPC Firmware Simulator</b> is a Windows desktop application that lets you
test and debug the Smart Payload Controller (SPC) firmware for the
<b>STM32F407VGT6</b> microcontroller — either in <b>software simulation</b>
(no hardware needed) or connected live to the <b>real hardware</b> via a
USB-UART adapter.</p>

<p>It mirrors every module in the firmware:</p>
<table style='margin-left:16px; border-spacing:8px;'>
<tr><td style='color:{GRN};'>spc_core.py</td>
    <td>Simulation engine — state machine, geofence, packet parser</td></tr>
<tr><td style='color:{GRN};'>serial_bridge.py</td>
    <td>Real hardware connection via serial port (COM3, COM4 …)</td></tr>
<tr><td style='color:{GRN};'>gui_simulator.py</td>
    <td>The GUI you are looking at</td></tr>
<tr><td style='color:{GRN};'>test_runner.py</td>
    <td>43 automated regression tests (run from command line)</td></tr>
</table>
""",
    ),
    (
        "2.  Layout of the window",
        CYAN,
        f"""
<pre style='color:{TXT}; background:{HDR}; padding:10px; border-radius:6px;
border:1px solid {BRD}; font-family:Consolas; font-size:12px; line-height:1.6;'>
+========================================================================+
|  HEADER  –  title, current state badge, online indicator              |
+========================================================================+
|  CONNECTION BAR  –  SIM / HW toggle, COM port, BAUD, CONNECT          |
+============+===========================+================================+
| STATE      |  STATUS REGISTER         |  FLIGHT CONTROLLER CONSOLE     |
| MACHINE    |  (8 bit status byte)     |  Command buttons               |
| (7 states) +---------------------------+  Telemetry input form          |
|            |  GEOFENCE DASHBOARD      |  Proximity slider              |
+------------+  5 checks  PASS / FAIL   |  Auto-sequence button          |
| GPIO RAIL  |  with live values        |                                |
| 5 pins     +---------------------------+--------------------------------+
| LED + HIGH +                                                            |
| /LOW label |                                                            |
+------------+                                                            |
| DIAGNOSTICS|                                                            |
| RX/TX/ERR  |                                                            |
+============+============================================================+
|  EVENT &amp; PACKET LOG  –  colour-coded, scrollable, real-time           |
+========================================================================+
|  STATUS BAR  –  mode, state, RX/TX counters, uptime                   |
+========================================================================+
</pre>
""",
    ),
    (
        "3.  SIM mode  –  test without hardware",
        GRN,
        f"""
<p><b>SIM mode</b> (the default) runs the complete firmware logic in Python.
No STM32 board is required.</p>

<h4 style='color:{YLW};'>Step-by-step: fire the payload</h4>
<ol>
<li>Make sure the mode bar shows  <span style='color:{CYAN};'>SIMULATOR</span>  highlighted.</li>
<li>Fill in the <b>FC Telemetry Data</b> fields (defaults work fine):
    <ul><li>Timer = 120 s</li>
        <li>Dist  = 45 m</li>
        <li>Alt   = 85 m</li>
        <li>Spd   = 8 m/s</li></ul>
    Click  <b>SEND TELEMETRY</b>.</li>
<li>Click  <b style='color:{GRN};'>ARM</b>.
    Watch the State panel change to  <span style='color:{GRN};'>PAYLOAD ARMED</span>.</li>
<li>Click  <b style='color:{ORG};'>TRIGGER</b>.
    The state steps through  GEOFENCE CHECK → DELAY → TRIGGERING → IDLE.</li>
<li>The Packet Log shows every TX / RX packet with colour coding.</li>
</ol>

<h4 style='color:{YLW};'>Shortcuts</h4>
<ul>
<li>Click  <b style='color:{CYAN};'>RUN AUTO SEQUENCE</b>  to run steps 1-4 automatically.</li>
<li>Drag the <b>Proximity Sensor</b> slider below 200 mm while armed → auto-trigger fires.</li>
</ul>

<h4 style='color:{YLW};'>Testing geofence limits</h4>
<p>Change a telemetry value outside its limit before clicking TRIGGER:</p>
<table style='margin-left:16px; border-spacing:6px;'>
<tr><td style='color:{RED};'>Dist  = 501</td><td>→ FAIL: DIST_EXCEEDED  (ACK=02)</td></tr>
<tr><td style='color:{RED};'>Spd   = 16 </td><td>→ FAIL: SPEED_EXCEEDED (ACK=03)</td></tr>
<tr><td style='color:{RED};'>Alt   = 5  </td><td>→ FAIL: ALT_OUT_RANGE  (ACK=04)</td></tr>
<tr><td style='color:{RED};'>Timer = 5  </td><td>→ FAIL: TIMER_INVALID  (ACK=04)</td></tr>
<tr><td style='color:{RED};'>Send no data then wait 2s</td><td>→ FAIL: STALE_DATA (ACK=01)</td></tr>
</table>
""",
    ),
    (
        "4.  HW mode  –  debug real STM32 hardware",
        ORG,
        f"""
<h4 style='color:{YLW};'>What you need</h4>
<ul>
<li>STM32F407 board with SPC firmware flashed (SPC_Firmware.hex).</li>
<li>A <b>USB-UART adapter</b> (CP2102, CH340, FTDI) or the
    <b>ST-LINK Virtual COM Port</b>.</li>
<li>Wiring:  Adapter TX → PA3 (UART2 RX)  |  Adapter RX → PA2 (UART2 TX)  |  GND ↔ GND.</li>
</ul>

<h4 style='color:{YLW};'>Connecting</h4>
<ol>
<li>Plug the USB adapter into your PC.</li>
<li>Click  <b>SCAN</b>  — the COM port dropdown updates with available ports.</li>
<li>Select your port (e.g. COM4) and set baud to  <b>115200</b>.</li>
<li>Click  <b style='color:{ORG};'>HARDWARE</b>  to switch mode.</li>
<li>Click  <b style='color:{GRN};'>CONNECT</b>.
    The LED turns green and the status bar shows  [HW COM4].</li>
<li>Power on the STM32 board.  You should see in the log:
<pre style='background:{HDR}; padding:6px; border-radius:4px; font-size:12px;
border:1px solid {BRD}; color:{GRN};'>
HW RX &lt;&lt; $SPC,BOOT*00
HW RX &lt;&lt; $SPC,READY*00
</pre></li>
</ol>

<h4 style='color:{YLW};'>Using the FC Console in HW mode</h4>
<p>Every button and form in the FC Console works identically to SIM mode —
the difference is that packets are sent to the real UART instead of the
software engine.  Responses from the MCU appear in the Packet Log.</p>

<table style='margin-left:16px; border-spacing:6px;'>
<tr><th style='color:{DIM}; text-align:left;'>You click</th>
    <th style='color:{DIM}; text-align:left;'>Sent to hardware</th>
    <th style='color:{DIM}; text-align:left;'>Expected response</th></tr>
<tr><td style='color:{GRN};'>SEND TELEMETRY</td>
    <td style='font-family:Consolas;'>$FC_DATA,timer=120,...*XX</td>
    <td>Geofence cache updated (silent)</td></tr>
<tr><td style='color:{GRN};'>ARM</td>
    <td style='font-family:Consolas;'>$WSTA_REQ,01*XX</td>
    <td style='font-family:Consolas;'>$WSTA_RES,01,00*YY</td></tr>
<tr><td style='color:{ORG};'>TRIGGER</td>
    <td style='font-family:Consolas;'>$WSTA_REQ,03*XX</td>
    <td style='font-family:Consolas;'>$WSTA_RES,03,00*YY  then  $WSTA_REP,...*YY</td></tr>
<tr><td>STATUS</td>
    <td style='font-family:Consolas;'>$FCSTA_REQ*XX</td>
    <td style='font-family:Consolas;'>$WSTA_REP,&lt;status&gt;*YY</td></tr>
</table>

<h4 style='color:{YLW};'>What the status panel shows in HW mode</h4>
<p>Every <code>$WSTA_REP,XX</code> from the MCU updates the <b>Status Register</b>
panel in real time.  The <b>State Machine</b> and <b>GPIO Rail</b> panels are
inferred from the status byte — they are approximate because the MCU does not
send a dedicated state enum.</p>

<h4 style='color:{YLW};'>Disconnecting</h4>
<p>Click  <b style='color:{RED};'>DISCONNECT</b>  or simply close the window.
The serial port is released cleanly.</p>
""",
    ),
    (
        "5.  Packet format reference",
        CYAN,
        f"""
<p>All SPC packets use NMEA-style ASCII encoding:</p>
<pre style='background:{HDR}; padding:10px; border-radius:6px;
border:1px solid {BRD}; font-family:Consolas; font-size:12px; line-height:1.8;'>
$&lt;TYPE&gt;[,&lt;field&gt;...]*&lt;HEX_CHECKSUM&gt;\r\n

Checksum = XOR of all bytes between $ and * (exclusive).

FC  →  SPC   (you send these from the FC Console)
  $FCSTA_REQ*46                     Poll for status
  $FC_DATA,timer=120,dist=45,       Update geofence cache
           alt=85,spd=8*XX
  $WSTA_REQ,01*3F                   CMD: ARM
  $WSTA_REQ,02*3C                   CMD: DISARM
  $WSTA_REQ,03*3D                   CMD: TRIGGER
  $WSTA_REQ,04*3A                   CMD: RESET ERROR
  $WSTA_REQ,05*3B                   CMD: POWER OFF

SPC →  FC   (you receive these in the Packet Log)
  $WSTA_RES,&lt;CMD&gt;,&lt;ACK&gt;*XX         Command acknowledge
  $WSTA_REP,&lt;STATUS_HEX&gt;*XX        Status heartbeat (1 Hz) or poll reply

ACK codes:
  00 = OK          01 = wrong state    02 = dist exceeded
  03 = speed high  04 = alt/timer bad  05 = not armed
</pre>
""",
    ),
    (
        "6.  Running the automated tests",
        GRN,
        f"""
<p>The test suite verifies every SRS requirement in software:</p>
<pre style='background:{HDR}; padding:10px; border-radius:6px;
border:1px solid {BRD}; font-family:Consolas; font-size:12px; line-height:1.8;'>
# Command line
python test_runner.py

# Or double-click
run_tests.bat
</pre>
<p>Expected output:</p>
<pre style='background:{HDR}; padding:10px; border-radius:6px;
border:1px solid {BRD}; font-family:Consolas; font-size:12px; color:{GRN};'>
  [PASS]  Boot state is IDLE                      (FR-SM-01)
  [PASS]  IDLE -&gt; PAYLOAD_ARMED on CMD_ARM        (FR-SM-02)
  [PASS]  Trigger blocked: dist &gt; 500m            (FR-GEO-02)
  ...
  ALL 43 TESTS PASSED
</pre>
<p>These tests run against <b>spc_core.py</b> only — no GUI, no hardware,
no serial port needed.  Run them after every code change to catch regressions.</p>
""",
    ),
    (
        "7.  Colour legend for the Packet Log",
        DIM,
        f"""
<table style='margin-left:16px; border-spacing:8px;'>
<tr><td style='color:{CYAN}; font-family:Consolas;'>Cyan</td>
    <td>RX – packet received from FC (SIM) or hardware (HW)</td></tr>
<tr><td style='color:{GRN};  font-family:Consolas;'>Green</td>
    <td>TX – packet transmitted by SPC / boot messages / OK events</td></tr>
<tr><td style='color:{YLW}; font-family:Consolas;'>Yellow</td>
    <td>State transitions / geofence warnings</td></tr>
<tr><td style='color:{RED}; font-family:Consolas;'>Red</td>
    <td>Errors – bad checksum, UART timeout, connection lost</td></tr>
<tr><td style='color:{TXT}; font-family:Consolas;'>White</td>
    <td>Informational – cache updates, mode switches</td></tr>
</table>
""",
    ),
]


QSS = f"""
QDialog, QWidget {{ background:{BG}; color:{TXT}; font-family:'Segoe UI',Arial,sans-serif; }}
QScrollArea {{ border:none; }}
QPushButton {{
    background:{CARD}; color:{TXT}; border:1px solid {BRD};
    border-radius:5px; padding:6px 18px; font-size:13px;
}}
QPushButton:hover {{ border-color:{CYAN}; color:{CYAN}; }}
"""


class TutorialDialog(QDialog):
    def __init__(self, parent=None):
        super().__init__(parent)
        self.setWindowTitle("SPC Simulator  –  Tutorial & User Guide")
        self.resize(900, 720)
        self.setStyleSheet(QSS)
        self._build()

    def _build(self):
        root = QVBoxLayout(self)
        root.setContentsMargins(0, 0, 0, 0)
        root.setSpacing(0)

        # ── Title bar ─────────────────────────────────────────────────────────
        title_bar = QWidget()
        title_bar.setFixedHeight(54)
        title_bar.setStyleSheet(f"background:{HDR}; border-bottom:2px solid {CYAN};")
        tb = QHBoxLayout(title_bar)
        tb.setContentsMargins(20, 0, 20, 0)
        t = QLabel("SPC FIRMWARE SIMULATOR  –  TUTORIAL & USER GUIDE")
        t.setStyleSheet(f"color:{TXT}; font-size:15px; font-weight:bold; letter-spacing:2px;")
        tb.addWidget(t)
        tb.addStretch()
        root.addWidget(title_bar)

        # ── Scrollable content ────────────────────────────────────────────────
        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setStyleSheet(f"background:{BG};")

        content_w = QWidget()
        content_w.setStyleSheet(f"background:{BG};")
        cv = QVBoxLayout(content_w)
        cv.setContentsMargins(24, 16, 24, 24)
        cv.setSpacing(16)

        for heading, color, body_html in SECTIONS:
            card = QWidget()
            card.setStyleSheet(
                f"background:{CARD}; border:1px solid {BRD}; border-radius:8px;"
            )
            cl = QVBoxLayout(card)
            cl.setContentsMargins(16, 12, 16, 16)
            cl.setSpacing(8)

            h_lbl = QLabel(heading)
            h_lbl.setStyleSheet(
                f"color:{color}; font-size:14px; font-weight:bold; letter-spacing:0.5px;"
            )
            cl.addWidget(h_lbl)

            sep = QFrame()
            sep.setFrameShape(QFrame.HLine)
            sep.setStyleSheet(f"color:{BRD};")
            cl.addWidget(sep)

            body = QLabel()
            body.setWordWrap(True)
            body.setTextFormat(Qt.RichText)
            body.setStyleSheet(f"color:{TXT}; font-size:12px; line-height:1.6;")
            body.setText(body_html)
            cl.addWidget(body)

            cv.addWidget(card)

        cv.addStretch()
        scroll.setWidget(content_w)
        root.addWidget(scroll, stretch=1)

        # ── Close button ──────────────────────────────────────────────────────
        btn_row = QHBoxLayout()
        btn_row.setContentsMargins(16, 8, 16, 12)
        btn_row.addStretch()
        close_btn = QPushButton("Close")
        close_btn.setFixedWidth(120)
        close_btn.clicked.connect(self.accept)
        btn_row.addWidget(close_btn)
        root.addLayout(btn_row)


def main():
    app = QApplication.instance() or QApplication(sys.argv)
    dlg = TutorialDialog()
    dlg.exec_()


if __name__ == "__main__":
    main()
