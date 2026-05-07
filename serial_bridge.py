"""
serial_bridge.py  -  Serial Port Bridge for SPC Hardware Debugging
Connects the GUI to a real STM32F407 via UART (USB-UART adapter or ST-LINK VCP).

Architecture
------------
                 ┌──────────────────────┐
  GUI buttons ──>│   SerialBridge.send  │──> COM port ──> STM32 UART RX
                 │   _read_loop (thread)│<── COM port <── STM32 UART TX
                 └──────────────────────┘
                        │ callbacks
                    on_packet(body)   – fired for every valid SPC packet
                    on_raw(line)      – fired for every raw line (incl. bad)
                    on_connect()      – fired when port opens
                    on_disconnect()   – fired when port closes or lost

Thread safety
-------------
send() is safe to call from the Qt main thread.
All callbacks are invoked from the read thread; the GUI must route them
through a Qt signal before touching widgets (handled in gui_simulator.py).
"""

import threading
import time
import re

try:
    import serial
    import serial.tools.list_ports
    PYSERIAL_OK = True
except ImportError:
    PYSERIAL_OK = False


def list_ports() -> list[str]:
    """Return a list of available COM port names sorted numerically."""
    if not PYSERIAL_OK:
        return []
    ports = serial.tools.list_ports.comports()
    # Sort COM1, COM2 ... COM10, COM11 properly
    def _key(p):
        m = re.search(r'\d+', p.device)
        return int(m.group()) if m else 0
    return [p.device for p in sorted(ports, key=_key)]


class SerialBridge:
    """
    Manages one serial connection to the SPC hardware.

    Usage
    -----
        bridge = SerialBridge()
        bridge.on_packet     = lambda body: ...   # called per valid SPC packet
        bridge.on_raw        = lambda line: ...   # called per raw text line
        bridge.on_connect    = lambda: ...
        bridge.on_disconnect = lambda: ...
        bridge.on_log        = lambda msg, lvl: ...

        bridge.connect("COM3", 115200)
        bridge.send("$FCSTA_REQ*46\r\n")
        bridge.disconnect()
    """

    def __init__(self):
        self._port:   serial.Serial | None = None
        self._thread: threading.Thread | None = None
        self._stop    = threading.Event()
        self._tx_lock = threading.Lock()

        # Callbacks (all optional)
        self.on_packet:     callable | None = None   # (body: str)
        self.on_raw:        callable | None = None   # (line: str)
        self.on_connect:    callable | None = None   # ()
        self.on_disconnect: callable | None = None   # ()
        self.on_log:        callable | None = None   # (msg: str, level: str)

        # Statistics
        self.rx_count  = 0
        self.tx_count  = 0
        self.err_count = 0

    # ── Public API ────────────────────────────────────────────────────────────

    @property
    def connected(self) -> bool:
        return self._port is not None and self._port.is_open

    def connect(self, port: str, baud: int = 115200) -> bool:
        """
        Open serial port and start the read thread.
        Returns True on success, False on failure.
        """
        if not PYSERIAL_OK:
            self._log("pyserial not installed. Run: pip install pyserial", "error")
            return False

        if self.connected:
            self.disconnect()

        try:
            self._port = serial.Serial(
                port      = port,
                baudrate  = baud,
                bytesize  = serial.EIGHTBITS,
                parity    = serial.PARITY_NONE,
                stopbits  = serial.STOPBITS_ONE,
                timeout   = 0.1,       # non-blocking read with 100 ms window
                xonxoff   = False,
                rtscts    = False,
                dsrdtr    = False,
                write_timeout = 1.0,
            )
            self._stop.clear()
            self._thread = threading.Thread(
                target=self._read_loop, daemon=True, name="spc-serial-rx"
            )
            self._thread.start()
            self._log(f"Connected: {port}  @  {baud} baud  8N1", "ok")
            if self.on_connect:
                self.on_connect()
            return True

        except serial.SerialException as e:
            self._log(f"Cannot open {port}: {e}", "error")
            self._port = None
            return False

    def disconnect(self):
        """Close the port gracefully."""
        self._stop.set()
        if self._thread and self._thread.is_alive():
            self._thread.join(timeout=1.0)
        if self._port and self._port.is_open:
            try:
                self._port.close()
            except Exception:
                pass
        self._port = None
        self._log("Disconnected from hardware.", "warn")
        if self.on_disconnect:
            self.on_disconnect()

    def send(self, packet: str):
        """
        Transmit one ASCII packet to the hardware.
        Safe to call from any thread.
        packet should end with \\r\\n and start with $.
        """
        if not self.connected:
            self._log("TX failed – not connected.", "error")
            return
        try:
            with self._tx_lock:
                self._port.write(packet.encode("ascii", errors="replace"))
            self.tx_count += 1
            self._log(f"HW TX >> {packet.strip()}", "tx")
        except serial.SerialException as e:
            self._log(f"TX error: {e}", "error")
            self._handle_disconnect()

    # ── Internal ──────────────────────────────────────────────────────────────

    def _read_loop(self):
        """Background thread: read lines from serial, parse packets."""
        buf = b""
        while not self._stop.is_set():
            try:
                chunk = self._port.read(256)
            except serial.SerialException as e:
                if not self._stop.is_set():
                    self._log(f"Read error: {e}", "error")
                    self._handle_disconnect()
                return

            if not chunk:
                continue

            buf += chunk
            # Process complete lines (CR+LF delimited, as per SPC protocol)
            while b"\n" in buf:
                line, buf = buf.split(b"\n", 1)
                line = line.rstrip(b"\r").decode("ascii", errors="replace").strip()
                if not line:
                    continue

                self.rx_count += 1
                self._log(f"HW RX << {line}", "rx")

                if self.on_raw:
                    self.on_raw(line)

                ok, body = self._validate(line)
                if ok:
                    if self.on_packet:
                        self.on_packet(body)
                else:
                    self.err_count += 1

    def _handle_disconnect(self):
        """Called from read thread when port is lost unexpectedly."""
        self._stop.set()
        if self._port:
            try:
                self._port.close()
            except Exception:
                pass
        self._port = None
        self._log("Hardware connection lost.", "error")
        if self.on_disconnect:
            self.on_disconnect()

    @staticmethod
    def _xor(msg: str) -> int:
        ck = 0
        for c in msg:
            ck ^= ord(c)
        return ck

    def _validate(self, raw: str):
        """Return (ok, body). body = text between $ and *."""
        if not raw.startswith("$") or "*" not in raw:
            return False, None
        body    = raw[1 : raw.index("*")]
        chk_str = raw[raw.index("*") + 1 :].strip()
        try:
            chk = int(chk_str, 16)
        except ValueError:
            return False, None
        if self._xor(body) != chk:
            self._log(f"Checksum mismatch: {raw}", "warn")
            return False, None
        return True, body

    def _log(self, msg: str, level: str = "info"):
        if self.on_log:
            self.on_log(f"[SERIAL]  {msg}", level)


# ── Hardware state tracker ────────────────────────────────────────────────────

class HardwareStateTracker:
    """
    Parses WSTA_REP and WSTA_RES packets coming from real hardware
    and maintains a snapshot dict compatible with SPCCore.snapshot().

    The GUI uses snapshot() whether in SIM or HW mode – same interface,
    no conditional code needed anywhere else.
    """

    # Infer state from status register bits (best effort – hardware sends
    # WSTA_REP not a state enum, so we reconstruct it).
    _STATUS_ARMED    = 0x02
    _STATUS_TRIG     = 0x04
    _STATUS_GEO_FAIL = 0x08
    _STATUS_ERROR    = 0x80

    def __init__(self):
        self._lock   = threading.Lock()
        self._status = 0x01          # PWR_ON at boot
        self._state  = "IDLE"
        self._diag   = {
            "packets_rx":       0,
            "packets_tx":       0,
            "checksum_errors":  0,
            "timeout_events":   0,
            "unknown_msg":      0,
        }
        self._fc_data = {
            "timer": 0, "dist": 0, "alt": 0, "spd": 0, "age_ms": 99999
        }
        self._gpio = {
            "TRIG_ON": False, "TRIG_OFF": False,
            "PWR_EN":  False, "FBK":      False, "XSHUNT": False,
        }
        self._boot_time = time.time()
        self._last_pkt  = time.time()

    def ingest(self, body: str):
        """
        Feed one parsed packet body (the text between $ and *).
        Called from SerialBridge.on_packet callback.
        """
        with self._lock:
            self._diag["packets_rx"] += 1
            self._last_pkt = time.time()

            if body.startswith("WSTA_REP,"):
                # $WSTA_REP,XX*YY  – periodic status byte from SPC
                parts = body.split(",")
                if len(parts) >= 2:
                    try:
                        self._status = int(parts[1], 16)
                        self._update_state_from_status()
                        self._update_gpio_from_status()
                    except ValueError:
                        pass

            elif body.startswith("WSTA_RES,"):
                # $WSTA_RES,CMD,ACK*YY  – command acknowledgement
                pass   # logged by bridge; no state update needed here

            elif body.startswith("SPC,"):
                # Boot messages: $SPC,BOOT*XX  $SPC,READY*XX
                pass

    def tx_increment(self):
        with self._lock:
            self._diag["packets_tx"] += 1

    def snapshot(self) -> dict:
        """Same shape as SPCCore.snapshot() – GUI uses this in HW mode."""
        with self._lock:
            return {
                "state":    self._state,
                "status":   self._status,
                "gpio":     dict(self._gpio),
                "fc_data":  dict(self._fc_data),
                "prox_mm":  999,
                "diag":     dict(self._diag),
                "uptime_s": int(time.time() - self._boot_time),
            }

    def update_fc_data(self, timer, dist, alt, spd):
        """Called when the user sends FC_DATA so the UI reflects it."""
        with self._lock:
            self._fc_data = {
                "timer": timer, "dist": dist,
                "alt": alt,     "spd":  spd,
                "age_ms": 0,
            }

    # ── Private ───────────────────────────────────────────────────────────────

    def _update_state_from_status(self):
        """Must be called while holding self._lock."""
        s = self._status
        if s & self._STATUS_ERROR:
            self._state = "ERROR"
        elif s & self._STATUS_TRIG:
            self._state = "TRIGGER_DONE"
        elif s & self._STATUS_GEO_FAIL:
            self._state = "PAYLOAD_ARMED"   # geofence blocked
        elif s & self._STATUS_ARMED:
            self._state = "PAYLOAD_ARMED"
        else:
            self._state = "IDLE"

    def _update_gpio_from_status(self):
        """Infer GPIO state from status bits (approximate)."""
        s = self._status
        self._gpio["PWR_EN"]  = bool(s & self._STATUS_ARMED)
        self._gpio["TRIG_ON"] = bool(s & self._STATUS_TRIG)
