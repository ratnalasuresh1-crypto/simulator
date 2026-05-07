"""
test_runner.py  -  Automated SPC Simulator Test Suite
Run:  python test_runner.py

Tests every SRS requirement that can be verified in software:
  - State machine transitions (FR-SM-*)
  - Geofence boundary conditions (FR-GEO-*)
  - Packet parsing + checksum (FR-PKT-*)
  - UART timeout detection (FR-UART-08)
  - I2C auto-trigger (FR-I2C-05)
  - Status reporting (FR-STA-*)
  - Safe power-off order (FR-PWR-05)
"""

import time
import sys
from spc_core import (
    SPCCore,
    IDLE, PAYLOAD_ARMED, GEOFENCE_CHECK, DELAY, TRIGGERING, TRIGGER_DONE, ERROR,
    STATUS_PWR_ON, STATUS_PAYLOAD_ARMED, STATUS_TRIGGERED,
    STATUS_GEOFENCE_FAIL, STATUS_UART_TIMEOUT,
    CMD_PAYLOAD_ARM, CMD_PAYLOAD_DISARM, CMD_TRIGGER_ACTIVATE,
    CMD_RESET_ERROR, CMD_POWER_OFF,
)

# --Colour helpers ------------------------------------------------------------
try:
    import colorama; colorama.init()
    def green(s): return f"\033[92m{s}\033[0m"
    def red(s):   return f"\033[91m{s}\033[0m"
    def yellow(s):return f"\033[93m{s}\033[0m"
    def cyan(s):  return f"\033[96m{s}\033[0m"
    def bold(s):  return f"\033[1m{s}\033[0m"
except ImportError:
    green = red = yellow = cyan = bold = lambda s: s

# --Test framework ------------------------------------------------------------
_results = []


def _xor(msg: str) -> int:
    ck = 0
    for c in msg: ck ^= ord(c)
    return ck


def make_pkt(body: str) -> str:
    return f"${body}*{_xor(body):02X}\r\n"


def fresh_spc() -> SPCCore:
    """Return a new SPC instance with logging silenced."""
    spc = SPCCore()
    spc.on_log = lambda msg, lvl: None
    spc.on_tx  = lambda pkt: None
    return spc


def tick_until(spc: SPCCore, target_state: str, timeout_s: float = 1.0) -> bool:
    """Tick the SPC until it reaches target_state or timeout."""
    deadline = time.time() + timeout_s
    while time.time() < deadline:
        spc.tick()
        if spc.snapshot()["state"] == target_state:
            return True
        time.sleep(0.02)
    return False


def arm_and_load(spc: SPCCore,
                 timer=120, dist=45, alt=85, spd=8):
    """Send telemetry then ARM - leaves SPC in PAYLOAD_ARMED."""
    spc.receive_packet(
        make_pkt(f"FC_DATA,timer={timer},dist={dist},alt={alt},spd={spd}")
    )
    spc.receive_packet(make_pkt(f"WSTA_REQ,{CMD_PAYLOAD_ARM:02X}"))


def check(name: str, req_id: str, condition: bool, detail: str = ""):
    tag  = green("PASS") if condition else red("FAIL")
    line = f"  [{tag}]  {name:<55}  ({req_id})"
    if detail and not condition:
        line += f"\n         Detail: {detail}"
    print(line)
    _results.append((name, condition))


# =============================================================================
# TEST GROUPS
# =============================================================================

def test_boot():
    print(cyan("\n--Boot & initial state -----------------------------------------------------"))
    spc = fresh_spc()
    snap = spc.snapshot()

    check("Boot state is IDLE",                       "FR-SM-01",  snap["state"] == IDLE)
    check("Status register has PWR_ON bit set",       "NFR-REL-04", snap["status"] & STATUS_PWR_ON)
    check("All GPIO pins LOW at boot",                "NFR-REL-04",
          not any(snap["gpio"].values()),
          f"gpio={snap['gpio']}")


def test_state_machine():
    print(cyan("\n--State machine transitions -------------------------------------------------"))

    # IDLE -> PAYLOAD_ARMED via ARM
    spc = fresh_spc()
    arm_and_load(spc)
    snap = spc.snapshot()
    check("IDLE -> PAYLOAD_ARMED on CMD_ARM",           "FR-SM-02", snap["state"] == PAYLOAD_ARMED)
    check("PWR_EN HIGH after ARM",                     "FR-PWR-02", snap["gpio"]["PWR_EN"])
    check("STATUS_PAYLOAD_ARMED bit set",              "FR-SM-02",  snap["status"] & STATUS_PAYLOAD_ARMED)

    # PAYLOAD_ARMED -> IDLE via DISARM
    spc.receive_packet(make_pkt(f"WSTA_REQ,{CMD_PAYLOAD_DISARM:02X}"))
    snap = spc.snapshot()
    check("PAYLOAD_ARMED -> IDLE on CMD_DISARM",        "FR-SM-04", snap["state"] == IDLE)
    check("PWR_EN LOW after DISARM",                   "FR-PWR-05", not snap["gpio"]["PWR_EN"])

    # IDLE -> ARM -> TRIGGER -> DELAY -> TRIGGERING -> IDLE
    spc = fresh_spc()
    arm_and_load(spc)
    spc.receive_packet(make_pkt(f"WSTA_REQ,{CMD_TRIGGER_ACTIVATE:02X}"))
    in_delay = tick_until(spc, DELAY, timeout_s=0.5)
    check("After TRIGGER command: enter DELAY state",  "FR-SM-05", in_delay)

    in_trig = tick_until(spc, TRIGGERING, timeout_s=0.5)
    check("DELAY -> TRIGGERING after 100 ms",           "FR-SM-06", in_trig)
    snap = spc.snapshot()
    check("TRIG_ON (PC0) HIGH during TRIGGERING",      "FR-PWR-03", snap["gpio"]["TRIG_ON"])

    back_idle = tick_until(spc, IDLE, timeout_s=1.0)
    check("TRIGGERING -> TRIGGER_DONE -> IDLE via FBK",  "FR-SM-07", back_idle)
    snap = spc.snapshot()
    check("STATUS_TRIGGERED bit set after fire",       "FR-SM-07", snap["status"] & STATUS_TRIGGERED)
    check("TRIG_ON LOW after trigger complete",        "FR-PWR-03", not snap["gpio"]["TRIG_ON"])

    # ARM command rejected when not in IDLE
    spc2 = fresh_spc()
    arm_and_load(spc2)
    tx_captured = []
    spc2.on_tx = lambda p: tx_captured.append(p)
    spc2.receive_packet(make_pkt(f"WSTA_REQ,{CMD_PAYLOAD_ARM:02X}"))
    ack_fail = any("01,01" in p for p in tx_captured)
    check("ARM rejected when already ARMED (ACK=01)",  "FR-SM-02", ack_fail)

    # ERROR state -> IDLE via RESET
    spc3 = fresh_spc()
    spc3.state  = ERROR
    spc3.status |= 0x80
    spc3.receive_packet(make_pkt(f"WSTA_REQ,{CMD_RESET_ERROR:02X}"))
    check("ERROR -> IDLE via CMD_RESET_ERROR",          "FR-SM-09", spc3.state == IDLE)


def test_geofence():
    print(cyan("\n--Geofence checks -----------------------------------------------------------"))

    def try_trigger(timer=120, dist=45, alt=85, spd=8, age_delay=0):
        spc = fresh_spc()
        spc.receive_packet(
            make_pkt(f"FC_DATA,timer={timer},dist={dist},alt={alt},spd={spd}")
        )
        if age_delay:
            time.sleep(age_delay)
        spc.receive_packet(make_pkt(f"WSTA_REQ,{CMD_PAYLOAD_ARM:02X}"))
        tx = []
        spc.on_tx = lambda p: tx.append(p)
        spc.receive_packet(make_pkt(f"WSTA_REQ,{CMD_TRIGGER_ACTIVATE:02X}"))
        return tx, spc.snapshot()

    # Stale data
    tx, snap = try_trigger(age_delay=2.1)
    check("Trigger blocked: stale FC data (>2000ms)",  "FR-GEO-01",
          any("03,01" in p for p in tx))

    # Home distance exceeded
    tx, snap = try_trigger(dist=501)
    check("Trigger blocked: dist > 500m",              "FR-GEO-02",
          any("03,02" in p for p in tx))

    # Speed exceeded
    tx, snap = try_trigger(spd=16)
    check("Trigger blocked: speed > 15 m/s",           "FR-GEO-03",
          any("03,03" in p for p in tx))

    # Altitude too low
    tx, snap = try_trigger(alt=5)
    check("Trigger blocked: alt < 10m",                "FR-GEO-04",
          any("03,04" in p for p in tx))

    # Altitude too high
    tx, snap = try_trigger(alt=130)
    check("Trigger blocked: alt > 120m",               "FR-GEO-04",
          any("03,04" in p for p in tx))

    # Timer too short
    tx, snap = try_trigger(timer=5)
    check("Trigger blocked: timer < 10s",              "FR-GEO-05",
          any("03,04" in p for p in tx))

    # Timer too long
    tx, snap = try_trigger(timer=700)
    check("Trigger blocked: timer > 600s",             "FR-GEO-05",
          any("03,04" in p for p in tx))

    # All clear (boundary values)
    tx, snap = try_trigger(timer=10, dist=500, alt=10, spd=15)
    check("Trigger allowed: exactly on boundary values","FR-GEO-01",
          any("03,00" in p for p in tx))

    # Happy path
    tx, snap = try_trigger(timer=120, dist=45, alt=85, spd=8)
    check("Trigger allowed: all conditions clear",     "FR-GEO-01",
          any("03,00" in p for p in tx))

    # STATUS_GEOFENCE_FAIL set on failure
    spc = fresh_spc()
    spc.receive_packet(make_pkt(f"FC_DATA,timer=120,dist=600,alt=85,spd=8"))
    spc.receive_packet(make_pkt(f"WSTA_REQ,{CMD_PAYLOAD_ARM:02X}"))
    spc.receive_packet(make_pkt(f"WSTA_REQ,{CMD_TRIGGER_ACTIVATE:02X}"))
    check("STATUS_GEOFENCE_FAIL bit set on fence fail","FR-GEO-02",
          spc.snapshot()["status"] & STATUS_GEOFENCE_FAIL)


def test_packet_parsing():
    print(cyan("\n--Packet parsing & checksums -----------------------------------------------"))
    spc = fresh_spc()

    # Corrupt checksum
    spc.diag.checksum_errors = 0
    spc.receive_packet("$FCSTA_REQ*FF\r\n")   # wrong checksum
    check("Bad checksum increments error counter",     "FR-PKT-02",
          spc.diag.checksum_errors == 1)

    # Missing $
    spc.diag.checksum_errors = 0
    spc.receive_packet("FCSTA_REQ*00\r\n")
    check("Packet without $ rejected",                 "FR-PKT-01",
          spc.diag.checksum_errors == 0 and spc.diag.packets_rx == 0)

    # FCSTA_REQ triggers WSTA_REP response
    tx = []
    spc.on_tx = lambda p: tx.append(p)
    spc.receive_packet(make_pkt("FCSTA_REQ"))
    check("FCSTA_REQ -> WSTA_REP response",             "FR-STA-03",
          any("WSTA_REP" in p for p in tx))

    # FC_DATA parsed correctly
    spc2 = fresh_spc()
    spc2.receive_packet(make_pkt("FC_DATA,timer=300,dist=100,alt=60,spd=5"))
    d = spc2.snapshot()["fc_data"]
    check("FC_DATA fields parsed correctly",           "FR-PKT-04",
          d["timer"] == 300 and d["dist"] == 100
          and d["alt"] == 60 and d["spd"] == 5,
          f"got {d}")

    # Unknown message type increments counter
    spc3 = fresh_spc()
    spc3.receive_packet(make_pkt("UNKNOWN_MSG"))
    check("Unknown message type increments counter",   "FR-PKT-05",
          spc3.diag.unknown_msg == 1)


def test_uart_timeout():
    print(cyan("\n--UART timeout --------------------------------------------------------------"))
    spc = fresh_spc()
    # Manually backdate last UART time
    spc._last_uart_ts = time.time() - 6.0   # 6 seconds ago
    spc.tick()
    snap = spc.snapshot()
    check("STATUS_UART_TIMEOUT set after 5s silence",  "FR-UART-08",
          snap["status"] & STATUS_UART_TIMEOUT)
    check("Timeout event counter incremented",          "FR-UART-08",
          snap["diag"]["timeout_events"] >= 1)

    # Timeout clears on new data
    spc.receive_packet(make_pkt("FCSTA_REQ"))
    spc.tick()
    check("UART timeout clears when data resumes",     "FR-UART-08",
          not (spc.snapshot()["status"] & STATUS_UART_TIMEOUT))


def test_i2c_auto_trigger():
    print(cyan("\n--I2C proximity auto-trigger ------------------------------------------------"))

    # Auto-trigger fires when distance < 200mm and drone in PAYLOAD_ARMED
    spc = fresh_spc()
    arm_and_load(spc)
    spc.set_prox(150)    # 150mm < 200mm threshold
    # Wait 10Hz poll (100ms)
    tx = []
    spc.on_tx = lambda p: tx.append(p)
    deadline = time.time() + 0.5
    while time.time() < deadline:
        spc.tick()
        time.sleep(0.02)
    check("I2C auto-trigger fires at < 200mm (ARMED)", "FR-I2C-05",
          any("WSTA_REP" in p for p in tx) or spc.snapshot()["state"] != PAYLOAD_ARMED)

    # Auto-trigger does NOT fire when NOT armed
    spc2 = fresh_spc()
    spc2.set_prox(50)    # very close but not armed
    for _ in range(10):
        spc2.tick()
        time.sleep(0.02)
    check("I2C auto-trigger ignored when IDLE",        "FR-I2C-05",
          spc2.snapshot()["state"] == IDLE)

    # Auto-trigger blocked by geofence (no FC data -> stale)
    spc3 = fresh_spc()
    # Arm but don't send FC_DATA -> stale
    spc3.receive_packet(make_pkt(f"WSTA_REQ,{CMD_PAYLOAD_ARM:02X}"))
    spc3.set_prox(50)
    for _ in range(10):
        spc3.tick()
        time.sleep(0.02)
    snap3 = spc3.snapshot()
    check("I2C auto-trigger blocked by stale geofence","FR-I2C-05,FR-GEO-01",
          snap3["status"] & STATUS_GEOFENCE_FAIL or snap3["state"] == PAYLOAD_ARMED)


def test_status_reporting():
    print(cyan("\n--Status reporting ----------------------------------------------------------"))
    spc = fresh_spc()
    tx = []
    spc.on_tx = lambda p: tx.append(p)

    # Force 1Hz heartbeat by backdating timestamp
    spc._last_hb_ts = time.time() - 1.1
    spc.tick()
    check("1Hz heartbeat WSTA_REP transmitted",        "FR-STA-02",
          any("WSTA_REP" in p for p in tx))

    # Status poll response
    tx2 = []
    spc.on_tx = lambda p: tx2.append(p)
    spc.receive_packet(make_pkt("FCSTA_REQ"))
    check("FCSTA_REQ generates immediate WSTA_REP",    "FR-STA-03",
          any("WSTA_REP" in p for p in tx2))

    # Status byte format: $WSTA_REP,XX*YY
    rep = next((p for p in tx2 if "WSTA_REP" in p), None)
    check("WSTA_REP format correct ($WSTA_REP,XX*YY)", "FR-STA-01",
          rep is not None and rep.startswith("$WSTA_REP,") and "*" in rep)


def test_safe_power_off():
    print(cyan("\n--Safe power-off sequence (FR-PWR-05) --------------------------------------"))
    events = []
    spc = fresh_spc()
    arm_and_load(spc)

    original_gpio = dict(spc.gpio)

    # Monkey-patch GPIO to capture order
    class GPIOWatcher(dict):
        def __setitem__(self, key, val):
            events.append((key, val))
            super().__setitem__(key, val)

    spc.gpio = GPIOWatcher(spc.gpio)
    spc.receive_packet(make_pkt(f"WSTA_REQ,{CMD_POWER_OFF:02X}"))

    # Find index of TRIG events vs PWR_EN LOW
    trig_off_idx = next(
        (i for i, (k, v) in enumerate(events) if k == "TRIG_OFF" and v), -1
    )
    pwr_en_off_idx = next(
        (i for i, (k, v) in enumerate(events) if k == "PWR_EN" and not v), -1
    )
    check("TRIG_OFF asserted BEFORE PWR_EN cut",       "FR-PWR-05",
          trig_off_idx != -1 and pwr_en_off_idx != -1
          and trig_off_idx < pwr_en_off_idx,
          f"events={events}")

    snap = spc.snapshot()
    check("All GPIO pins LOW after power-off",         "FR-PWR-05",
          not snap["gpio"]["PWR_EN"] and not snap["gpio"]["TRIG_ON"])
    check("State returns to IDLE after power-off",     "FR-SM-10",
          snap["state"] == IDLE)


# =============================================================================
# Entry point
# =============================================================================

def main():
    print(bold(cyan("=======================================================================")))
    print(bold(cyan("   SPC Firmware Simulator  -  Automated Test Suite")))
    print(bold(cyan("   STM32F407VGT6  |  SRS v1.0  |  May 2026")))
    print(bold(cyan("=======================================================================")))

    test_boot()
    test_state_machine()
    test_geofence()
    test_packet_parsing()
    test_uart_timeout()
    test_i2c_auto_trigger()
    test_status_reporting()
    test_safe_power_off()

    # --Summary ---------------------------------------------------------------
    passed = sum(1 for _, ok in _results if ok)
    failed = len(_results) - passed
    total  = len(_results)

    print()
    print(bold(cyan("=======================================================================")))
    if failed == 0:
        print(bold(green(f"   ALL {total} TESTS PASSED")))
    else:
        print(bold(red(f"   {failed}/{total} TESTS FAILED")))
        for name, ok in _results:
            if not ok:
                print(red(f"     FAIL: {name}"))
    print(bold(cyan("=======================================================================")))
    return 0 if failed == 0 else 1


if __name__ == "__main__":
    sys.exit(main())
