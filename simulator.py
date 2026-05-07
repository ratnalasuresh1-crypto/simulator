"""
simulator.py  -Interactive SPC Simulator for Windows
Run:  python simulator.py

Emulates the STM32F407 SPC firmware in your terminal.
You play the role of the Flight Controller - type commands, see SPC responses.
"""

import sys
import time
import threading
import os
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
)

# -- Terminal colours (Windows 10 ANSI) ---------------------------------------
try:
    import colorama
    colorama.init()
    HAS_COLOR = True
except ImportError:
    HAS_COLOR = False

COLORS = {
    "reset":   "\033[0m",
    "bold":    "\033[1m",
    "red":     "\033[91m",
    "green":   "\033[92m",
    "yellow":  "\033[93m",
    "blue":    "\033[94m",
    "magenta": "\033[95m",
    "cyan":    "\033[96m",
    "white":   "\033[97m",
    "grey":    "\033[90m",
    "bg_dark": "\033[40m",
}

LEVEL_COLOR = {
    "boot":  "green",
    "rx":    "cyan",
    "tx":    "green",
    "state": "yellow",
    "ok":    "green",
    "warn":  "yellow",
    "error": "red",
    "info":  "white",
}

STATE_COLOR = {
    IDLE:           "grey",
    PAYLOAD_ARMED:  "yellow",
    GEOFENCE_CHECK: "magenta",
    DELAY:          "magenta",
    TRIGGERING:     "red",
    TRIGGER_DONE:   "green",
    ERROR:          "red",
}


def clr(text: str, color: str) -> str:
    if not HAS_COLOR:
        return text
    c = COLORS.get(color, "")
    return f"{c}{text}{COLORS['reset']}"


def cls():
    os.system("cls" if os.name == "nt" else "clear")


# -- Log ring buffer -----------------------------------------------------------
LOG_LINES   = 18
_log_buf    = []
_log_lock   = threading.Lock()


def log_push(msg: str, level: str):
    color = LEVEL_COLOR.get(level, "white")
    with _log_lock:
        _log_buf.append(clr(msg, color))
        if len(_log_buf) > LOG_LINES:
            _log_buf.pop(0)


# -- Display -------------------------------------------------------------------
STATUS_BITS = [
    (STATUS_PWR_ON,        "PWR_ON"),
    (STATUS_PAYLOAD_ARMED, "ARMED"),
    (STATUS_TRIGGERED,     "TRIGGERED"),
    (STATUS_GEOFENCE_FAIL, "GEO_FAIL"),
    (STATUS_SENSOR_ERR,    "SENSOR_ERR"),
    (STATUS_UART_TIMEOUT,  "UART_TMO"),
    (STATUS_WATCHDOG_WARN, "WDG_WARN"),
    (STATUS_ERROR,         "ERROR"),
]


def _gpio_str(gpio: dict) -> str:
    parts = []
    for pin, val in gpio.items():
        c = "green" if val else "grey"
        v = "HIGH" if val else "LOW "
        parts.append(f"{clr(pin, c)}={clr(v, c)}")
    return "  ".join(parts)


def _status_str(status: int) -> str:
    parts = []
    for bit, name in STATUS_BITS:
        if status & bit:
            parts.append(clr(name, "green"))
    return " | ".join(parts) if parts else clr("none", "grey")


def _geo_str(fc: dict) -> str:
    age = fc["age_ms"]
    age_c = "green" if age < 2000 else "red"
    dist_c = "green" if fc["dist"] <= SPC_MAX_HOME_DIST_M else "red"
    spd_c  = "green" if fc["spd"]  <= SPC_MAX_SPEED_MS    else "red"
    alt_c  = "green" if SPC_MIN_ALTITUDE_M <= fc["alt"] <= SPC_MAX_ALTITUDE_M else "red"
    return (
        f"  timer={clr(str(fc['timer'])+'s', 'white')}  "
        f"dist={clr(str(fc['dist'])+'m', dist_c)}  "
        f"alt={clr(str(fc['alt'])+'m', alt_c)}  "
        f"spd={clr(str(fc['spd'])+'m/s', spd_c)}  "
        f"age={clr(str(age)+'ms', age_c)}"
    )


def draw_panel(snap: dict, prox: int):
    state     = snap["state"]
    state_col = STATE_COLOR.get(state, "white")
    up        = snap["uptime_s"]
    diag      = snap["diag"]

    print(clr("+========================================================================+", "blue"))
    print(clr("|          SPC FIRMWARE SIMULATOR  -  STM32F407VGT6  @ 168 MHz           |", "blue"))
    print(clr("+========================================================================+", "blue"))
    print()

    # State + uptime
    state_box = f"  STATE: {clr(f'[ {state:^16} ]', state_col)}   uptime={up}s"
    print(state_box)
    print()

    # Status register
    print(f"  STATUS REG (0x{snap['status']:02X}):  {_status_str(snap['status'])}")
    print()

    # GPIO rail
    print(f"  GPIO: {_gpio_str(snap['gpio'])}")
    print(f"  I2C  Proximity: {clr(str(prox)+' mm', 'cyan')} "
          f"{'  <- AUTO-TRIGGER ACTIVE' if prox < 200 else ''}")
    print()

    # Geofence cache
    print(f"  FC Data cache:{_geo_str(snap['fc_data'])}")
    print()

    # Diagnostics
    print(
        f"  Diag:  RX={diag['packets_rx']}  TX={diag['packets_tx']}  "
        f"chk_err={diag['checksum_errors']}  timeouts={diag['timeout_events']}  "
        f"unknown={diag['unknown_msg']}"
    )
    print()

    # Log window
    print(clr("  -- Packet / Event Log ----------------------------------------------------", "blue"))
    with _log_lock:
        for line in _log_buf[-LOG_LINES:]:
            print(f"  {line}")
    # pad to fixed height
    pad = LOG_LINES - min(len(_log_buf), LOG_LINES)
    for _ in range(pad):
        print()

    print(clr("  -------------------------------------------------------------------------", "blue"))


# -- FC packet helpers ---------------------------------------------------------
def _xor(msg: str) -> int:
    ck = 0
    for c in msg:
        ck ^= ord(c)
    return ck


def make_pkt(body: str) -> str:
    return f"${body}*{_xor(body):02X}\r\n"


# -- Command help --------------------------------------------------------------
HELP_TEXT = """
  +-------------------------------------------------------------------+
  |                   FC CONSOLE  -  COMMANDS                         |
  +-------------+-----------------------------------------------------+
  |  arm        |  Send CMD_PAYLOAD_ARM   (0x01)                      |
  |  disarm     |  Send CMD_PAYLOAD_DISARM (0x02)                     |
  |  trigger    |  Send CMD_TRIGGER_ACTIVATE (0x03)                   |
  |  reset      |  Send CMD_RESET_ERROR   (0x04)                      |
  |  off        |  Send CMD_POWER_OFF     (0x05)                      |
  |  status     |  Send FCSTA_REQ  (poll SPC status)                  |
  |  data t d a s  Send FC_DATA packet                                |
  |             |  e.g.  data 120 45 85 8                             |
  |             |       = timer=120s dist=45m alt=85m spd=8m/s        |
  |  prox <mm>  |  Set I2C proximity sensor distance (mm)             |
  |             |  e.g.  prox 150  (triggers auto-fire at <200mm)     |
  |  auto       |  Run the full happy-path sequence automatically     |
  |  help       |  Show this menu                                     |
  |  quit       |  Exit simulator                                     |
  +-------------+-----------------------------------------------------+
"""


# -- Auto-sequence -------------------------------------------------------------
def auto_sequence(spc: SPCCore, feed):
    """Runs the full operator -> payload-fired sequence automatically."""
    steps = [
        ("Sending telemetry (timer=120 dist=45 alt=85 spd=8)",
         lambda: feed("data 120 45 85 8")),
        ("Sending ARM command",
         lambda: feed("arm")),
        ("Sending TRIGGER command",
         lambda: feed("trigger")),
    ]
    for msg, fn in steps:
        log_push(f"AUTO &gt;&gt; {msg}", "warn")
        fn()
        time.sleep(0.6)


# -- Main ----------------------------------------------------------------------
def main():
    spc = SPCCore()
    spc.on_log = log_push
    spc.on_tx  = lambda pkt: log_push(f"SPC TX: {pkt.strip()}", "tx")

    prox_ref = [999]   # mutable ref so ticker thread can read it

    # -- Background ticker (mirrors super-loop timing) -------------------------
    def ticker():
        while True:
            spc.tick()
            time.sleep(0.05)

    t = threading.Thread(target=ticker, daemon=True)
    t.start()

    # -- FC console input handler -----------------------------------------------
    def feed(cmd_str: str):
        cmd_str = cmd_str.strip().lower()

        if cmd_str == "arm":
            spc.receive_packet(make_pkt(f"WSTA_REQ,{CMD_PAYLOAD_ARM:02X}"))

        elif cmd_str == "disarm":
            spc.receive_packet(make_pkt(f"WSTA_REQ,{CMD_PAYLOAD_DISARM:02X}"))

        elif cmd_str == "trigger":
            spc.receive_packet(make_pkt(f"WSTA_REQ,{CMD_TRIGGER_ACTIVATE:02X}"))

        elif cmd_str == "reset":
            spc.receive_packet(make_pkt(f"WSTA_REQ,{CMD_RESET_ERROR:02X}"))

        elif cmd_str == "off":
            spc.receive_packet(make_pkt(f"WSTA_REQ,{CMD_POWER_OFF:02X}"))

        elif cmd_str == "status":
            spc.receive_packet(make_pkt("FCSTA_REQ"))

        elif cmd_str.startswith("data"):
            parts = cmd_str.split()
            if len(parts) == 5:
                t_, d, a, s = parts[1], parts[2], parts[3], parts[4]
                body = f"FC_DATA,timer={t_},dist={d},alt={a},spd={s}"
                spc.receive_packet(make_pkt(body))
            else:
                log_push("Usage: data <timer> <dist> <alt> <spd>  e.g. data 120 45 85 8", "warn")

        elif cmd_str.startswith("prox"):
            parts = cmd_str.split()
            if len(parts) == 2:
                try:
                    mm = int(parts[1])
                    prox_ref[0] = mm
                    spc.set_prox(mm)
                    log_push(f"I2C sensor set to {mm} mm", "info")
                except ValueError:
                    log_push("Usage: prox <distance_mm>  e.g. prox 150", "warn")
            else:
                log_push("Usage: prox <distance_mm>  e.g. prox 150", "warn")

        elif cmd_str == "auto":
            threading.Thread(
                target=auto_sequence, args=(spc, feed), daemon=True
            ).start()

        elif cmd_str == "help":
            log_push("(See help panel below)", "info")
            cls()
            print(HELP_TEXT)
            input("  Press Enter to return to simulator...")

        elif cmd_str == "quit":
            return False

        return True

    # -- Main UI loop ----------------------------------------------------------
    log_push("SPC simulator ready.  Type 'help' for commands.", "boot")
    log_push("Quick start:  data 120 45 85 8  ->  arm  ->  trigger", "info")

    while True:
        snap = spc.snapshot()
        cls()
        draw_panel(snap, prox_ref[0])
        print()
        try:
            raw = input(clr("  FC> ", "cyan"))
        except (EOFError, KeyboardInterrupt):
            print("\n  Exiting simulator.")
            break
        if raw.strip().lower() == "quit":
            print("  Goodbye.")
            break
        result = feed(raw)
        if result is False:
            print("  Goodbye.")
            break
        time.sleep(0.1)   # let tick run before redraw


if __name__ == "__main__":
    main()
