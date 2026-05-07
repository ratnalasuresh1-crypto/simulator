"""
spc_core.py  –  SPC Firmware Simulation Engine
Mirrors the exact logic in state_machine.c, geofence.c, packet_parser.c,
payload_ctrl.c, uart_handler.c and status_reporter.c running on STM32F407.
No UI here – pure logic so test_runner.py can import it without a screen.
"""

import time
import threading

# ── States ────────────────────────────────────────────────────────────────────
IDLE            = "IDLE"
PAYLOAD_ARMED   = "PAYLOAD_ARMED"
GEOFENCE_CHECK  = "GEOFENCE_CHECK"
DELAY           = "DELAY"
TRIGGERING      = "TRIGGERING"
TRIGGER_DONE    = "TRIGGER_DONE"
ERROR           = "ERROR"

# ── Status register bits (mirrors spc_config.h) ───────────────────────────────
STATUS_PWR_ON        = 0x01
STATUS_PAYLOAD_ARMED = 0x02
STATUS_TRIGGERED     = 0x04
STATUS_GEOFENCE_FAIL = 0x08
STATUS_SENSOR_ERR    = 0x10
STATUS_UART_TIMEOUT  = 0x20
STATUS_WATCHDOG_WARN = 0x40
STATUS_ERROR         = 0x80

# ── Command codes ─────────────────────────────────────────────────────────────
CMD_PAYLOAD_ARM      = 0x01
CMD_PAYLOAD_DISARM   = 0x02
CMD_TRIGGER_ACTIVATE = 0x03
CMD_RESET_ERROR      = 0x04
CMD_POWER_OFF        = 0x05

# ── Geofence limits ───────────────────────────────────────────────────────────
SPC_MAX_SPEED_MS     = 15      # m/s
SPC_MAX_HOME_DIST_M  = 500     # metres
SPC_MIN_ALTITUDE_M   = 10      # metres
SPC_MAX_ALTITUDE_M   = 120     # metres
SPC_MIN_TIMER_S      = 10      # seconds
SPC_MAX_TIMER_S      = 600     # seconds
SPC_TELEM_STALE_MS   = 2000    # ms

# ── Timing ────────────────────────────────────────────────────────────────────
SPC_TRIGGER_DELAY_MS = 100     # ms  (DELAY state duration)
SPC_FBK_TIMEOUT_MS   = 500     # ms  (wait for payload FBK)
SPC_UART_TIMEOUT_MS  = 5000    # ms
SPC_WATCHDOG_MS      = 2000    # ms  (IWDG period)
SPC_I2C_POLL_MS      = 100     # ms  (10 Hz)
SPC_I2C_PROX_THRESH  = 200     # mm  (auto-trigger distance)


# ─────────────────────────────────────────────────────────────────────────────
class FCData:
    """Mirrors the geofence cache – updated by FC_DATA packets."""
    def __init__(self):
        self.takeoff_timer = 0      # seconds since takeoff
        self.home_dist     = 0      # metres from home
        self.altitude      = 0      # metres AGL
        self.speed         = 0      # m/s ground speed
        self.timestamp     = 0.0    # time.time() when last updated


class Diagnostics:
    """Mirrors uart_diag struct."""
    def __init__(self):
        self.checksum_errors  = 0
        self.frame_errors     = 0
        self.timeout_events   = 0
        self.packets_rx       = 0
        self.packets_tx       = 0
        self.unknown_msg      = 0


class SPCCore:
    """
    Full software model of the SPC firmware.
    Thread-safe: all state mutations go through self._lock.
    """

    def __init__(self):
        self._lock          = threading.Lock()
        self.state          = IDLE
        self.status         = STATUS_PWR_ON
        self.fc_data        = FCData()
        self.diag           = Diagnostics()
        self.boot_time      = time.time()

        # Simulated GPIO rail (mirrors payload_ctrl.c)
        self.gpio = {
            "TRIG_ON":  False,   # PC0 – assert HIGH to fire
            "TRIG_OFF": False,   # PC1 – assert HIGH to disarm
            "PWR_EN":   False,   # PC2 – enable payload power
            "FBK":      False,   # PC3 – payload feedback input
            "XSHUNT":   False,   # PC4 – I2C sensor power
        }

        # Simulated I2C proximity sensor distance in mm
        self.prox_mm        = 999

        # Timing helpers
        self._state_ts      = time.time()   # when current state was entered
        self._last_uart_ts  = time.time()
        self._last_wdg_kick = time.time()
        self._last_i2c_ts   = time.time()
        self._last_hb_ts    = time.time()

        # Callback hooks – simulator.py installs these for logging / TX display
        self.on_tx    = None   # called with packet string when SPC "transmits"
        self.on_log   = None   # called with (msg, level) for display

        self._log("SPC booted – state=IDLE", "boot")

    # ─── Packet helpers ──────────────────────────────────────────────────────

    @staticmethod
    def _xor(msg: str) -> int:
        ck = 0
        for c in msg:
            ck ^= ord(c)
        return ck

    def _make_pkt(self, body: str) -> str:
        return f"${body}*{self._xor(body):02X}\r\n"

    def _validate(self, raw: str):
        """Return (ok, body) – body is the part between $ and *."""
        raw = raw.strip()
        if not raw.startswith("$") or "*" not in raw:
            return False, None
        body    = raw[1 : raw.index("*")]
        chk_str = raw[raw.index("*") + 1 :]
        try:
            chk = int(chk_str, 16)
        except ValueError:
            return False, None
        if self._xor(body) != chk:
            self.diag.checksum_errors += 1
            return False, None
        return True, body

    # ─── Public API (called by UI / test runner) ──────────────────────────────

    def receive_packet(self, raw: str):
        """Feed one raw ASCII packet from the FC into the SPC."""
        ok, body = self._validate(raw)
        if not ok:
            self._log(f"BAD packet (checksum/format): {raw.strip()}", "error")
            return
        with self._lock:
            self.diag.packets_rx += 1
            self._last_uart_ts = time.time()
            self.status &= ~STATUS_UART_TIMEOUT

        self._log(f"RX  << {raw.strip()}", "rx")
        self._dispatch(body)

    def tick(self):
        """
        Call periodically (e.g. every 50 ms) to advance timer-driven
        state transitions and periodic tasks – mirrors the main super-loop.
        """
        now = time.time()
        with self._lock:
            self._check_uart_timeout(now)
            self._check_i2c(now)
            self._check_state_timers(now)
            self._check_heartbeat(now)

    def set_prox(self, mm: int):
        """Simulate I2C proximity sensor reading."""
        with self._lock:
            self.prox_mm = mm

    def snapshot(self) -> dict:
        """Thread-safe read of all state for the UI display."""
        with self._lock:
            return {
                "state":       self.state,
                "status":      self.status,
                "gpio":        dict(self.gpio),
                "fc_data":     {
                    "timer": self.fc_data.takeoff_timer,
                    "dist":  self.fc_data.home_dist,
                    "alt":   self.fc_data.altitude,
                    "spd":   self.fc_data.speed,
                    "age_ms": int((time.time() - self.fc_data.timestamp) * 1000)
                              if self.fc_data.timestamp else 99999,
                },
                "prox_mm":     self.prox_mm,
                "diag":        self.diag.__dict__.copy(),
                "uptime_s":    int(time.time() - self.boot_time),
            }

    # ─── Internal dispatch ────────────────────────────────────────────────────

    def _dispatch(self, body: str):
        if body == "FCSTA_REQ":
            self._tx_status()

        elif body.startswith("FC_DATA,"):
            self._parse_fc_data(body)

        elif body.startswith("WSTA_REQ,"):
            parts = body.split(",")
            if len(parts) >= 2:
                try:
                    cmd = int(parts[1], 16)
                    self._process_cmd(cmd)
                except ValueError:
                    self.diag.unknown_msg += 1
        else:
            self.diag.unknown_msg += 1
            self._log(f"Unknown message type: {body[:20]}", "warn")

    def _parse_fc_data(self, body: str):
        # FC_DATA,timer=120,dist=45,alt=85,spd=8
        try:
            fields = body.split(",")[1:]
            with self._lock:
                for f in fields:
                    k, v = f.split("=")
                    v = int(v)
                    if   k == "timer": self.fc_data.takeoff_timer = v
                    elif k == "dist":  self.fc_data.home_dist     = v
                    elif k == "alt":   self.fc_data.altitude      = v
                    elif k == "spd":   self.fc_data.speed         = v
                self.fc_data.timestamp = time.time()
            d = self.fc_data
            self._log(
                f"     Cache updated -> timer={d.takeoff_timer}s "
                f"dist={d.home_dist}m alt={d.altitude}m spd={d.speed}m/s",
                "info",
            )
        except Exception as e:
            self._log(f"FC_DATA parse error: {e}", "error")

    def _process_cmd(self, cmd: int):
        with self._lock:
            old = self.state

            if cmd == CMD_PAYLOAD_ARM:
                if self.state == IDLE:
                    self.state  = PAYLOAD_ARMED
                    self.status |= STATUS_PAYLOAD_ARMED
                    self.gpio["PWR_EN"] = True
                    ack = 0x00
                else:
                    ack = 0x01  # wrong state
                self._tx(f"WSTA_RES,{cmd:02X},{ack:02X}")

            elif cmd == CMD_PAYLOAD_DISARM:
                if self.state in (PAYLOAD_ARMED, GEOFENCE_CHECK, DELAY):
                    self._do_disarm()
                    ack = 0x00
                else:
                    ack = 0x01
                self._tx(f"WSTA_RES,{cmd:02X},{ack:02X}")

            elif cmd == CMD_TRIGGER_ACTIVATE:
                if self.state == PAYLOAD_ARMED:
                    self.state = GEOFENCE_CHECK
                    ack, reason = self._geofence()
                    self._log(
                        f"     Geofence -> {reason}  (ACK={ack:02X})",
                        "ok" if ack == 0 else "warn",
                    )
                    if ack == 0x00:
                        self.state     = DELAY
                        self._state_ts = time.time()
                    else:
                        self.status   |= STATUS_GEOFENCE_FAIL
                        self.state     = PAYLOAD_ARMED
                    self._tx(f"WSTA_RES,{cmd:02X},{ack:02X}")
                else:
                    self._tx(f"WSTA_RES,{cmd:02X},05")  # not armed

            elif cmd == CMD_RESET_ERROR:
                self.state   = IDLE
                self.status &= ~(STATUS_ERROR | STATUS_GEOFENCE_FAIL)
                self._tx(f"WSTA_RES,{cmd:02X},00")

            elif cmd == CMD_POWER_OFF:
                self._do_power_off()
                self._tx(f"WSTA_RES,{cmd:02X},00")

            else:
                self._log(f"Unknown command: 0x{cmd:02X}", "warn")

            if self.state != old:
                self._log(f"     State  {old} -> {self.state}", "state")

    # ─── Geofence ─────────────────────────────────────────────────────────────

    def _geofence(self):
        """Must be called while holding self._lock."""
        now = time.time()
        d   = self.fc_data

        if d.timestamp == 0 or (now - d.timestamp) * 1000 > SPC_TELEM_STALE_MS:
            return 0x01, "STALE_DATA"
        if d.home_dist > SPC_MAX_HOME_DIST_M:
            return 0x02, "DIST_EXCEEDED"
        if d.speed > SPC_MAX_SPEED_MS:
            return 0x03, "SPEED_EXCEEDED"
        if not (SPC_MIN_ALTITUDE_M <= d.altitude <= SPC_MAX_ALTITUDE_M):
            return 0x04, "ALT_OUT_RANGE"
        if not (SPC_MIN_TIMER_S <= d.takeoff_timer <= SPC_MAX_TIMER_S):
            return 0x04, "TIMER_INVALID"
        return 0x00, "ALL_CLEAR"

    # ─── Timer-driven transitions ─────────────────────────────────────────────

    def _check_state_timers(self, now: float):
        """Must be called while holding self._lock."""
        elapsed_ms = (now - self._state_ts) * 1000

        if self.state == DELAY and elapsed_ms >= SPC_TRIGGER_DELAY_MS:
            self.state     = TRIGGERING
            self._state_ts = now
            self.gpio["TRIG_ON"] = True
            self._log("     PC0 (TRIG_ON) -> HIGH  |  State: DELAY -> TRIGGERING", "state")

        elif self.state == TRIGGERING:
            # Simulate payload feedback after 200 ms
            if elapsed_ms >= 200 and not self.gpio["FBK"]:
                self.gpio["FBK"] = True
                self._log("     PC3 (FBK) -> HIGH  (payload confirmed triggered)", "ok")

            if self.gpio["FBK"]:
                self.state           = TRIGGER_DONE
                self.status         |= STATUS_TRIGGERED
                self.gpio["TRIG_ON"] = False
                self.gpio["FBK"]     = False
                self._log("     PC0 (TRIG_ON) -> LOW  |  State: TRIGGERING -> TRIGGER_DONE", "state")
                self._tx_status()
                # Return to IDLE automatically after TRIGGER_DONE
                self.state           = IDLE
                self.status         &= ~STATUS_PAYLOAD_ARMED
                self.gpio["PWR_EN"]  = False
                self._log("     State: TRIGGER_DONE -> IDLE", "state")

    def _check_uart_timeout(self, now: float):
        """Must be called while holding self._lock."""
        if (now - self._last_uart_ts) * 1000 > SPC_UART_TIMEOUT_MS:
            if not (self.status & STATUS_UART_TIMEOUT):
                self.status |= STATUS_UART_TIMEOUT
                self.diag.timeout_events += 1
                self._log("UART timeout – no data for 5 s", "error")

    def _check_i2c(self, now: float):
        """Must be called while holding self._lock."""
        if (now - self._last_i2c_ts) * 1000 < SPC_I2C_POLL_MS:
            return
        self._last_i2c_ts = now
        if self.state == PAYLOAD_ARMED and self.prox_mm < SPC_I2C_PROX_THRESH:
            self._log(
                f"     I2C: {self.prox_mm} mm < {SPC_I2C_PROX_THRESH} mm -> AUTO-TRIGGER",
                "warn",
            )
            # release lock momentarily to call _process_cmd safely
            # (already inside lock, so call internal version directly)
            old = self.state
            self.state     = GEOFENCE_CHECK
            ack, reason    = self._geofence()
            self._log(f"     Geofence -> {reason}  (ACK={ack:02X})", "ok" if ack == 0 else "warn")
            if ack == 0x00:
                self.state     = DELAY
                self._state_ts = now
            else:
                self.state = PAYLOAD_ARMED
            if self.state != old:
                self._log(f"     State  {old} -> {self.state}", "state")

    def _check_heartbeat(self, now: float):
        """Must be called while holding self._lock."""
        if (now - self._last_hb_ts) >= 1.0:
            self._last_hb_ts = now
            self._tx_status()

    # ─── GPIO helpers ─────────────────────────────────────────────────────────

    def _do_disarm(self):
        """Must be called while holding self._lock."""
        self.gpio["TRIG_ON"]  = False
        self.gpio["TRIG_OFF"] = True
        self.gpio["TRIG_OFF"] = False   # pulse
        self.gpio["PWR_EN"]   = False
        self.status          &= ~STATUS_PAYLOAD_ARMED
        self.state            = IDLE

    def _do_power_off(self):
        """Safe shutdown – de-assert triggers BEFORE cutting power (FR-PWR-05)."""
        self.gpio["TRIG_ON"]  = False
        self.gpio["TRIG_OFF"] = True
        self.gpio["TRIG_OFF"] = False
        self.gpio["PWR_EN"]   = False
        self.status           = STATUS_PWR_ON
        self.state            = IDLE

    # ─── TX helpers ──────────────────────────────────────────────────────────

    def _tx(self, body: str):
        """Must be called while holding self._lock (or single-thread context)."""
        pkt = self._make_pkt(body)
        self.diag.packets_tx += 1
        self._log(f"TX  >> {pkt.strip()}", "tx")
        if self.on_tx:
            self.on_tx(pkt)

    def _tx_status(self):
        """Must be called while holding self._lock."""
        self._tx(f"WSTA_REP,{self.status:02X}")

    def _log(self, msg: str, level: str = "info"):
        ts = time.time() - self.boot_time
        if self.on_log:
            self.on_log(f"[{ts:8.3f}]  {msg}", level)
