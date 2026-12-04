#!/usr/bin/env python3
"""
CartMate - Ultrasonic Sensor Diagnostic Tool (Real-Time curses UI)

Uses ArduinoBridge (safe single-reader) — no port conflict with main.py.
stderr is redirected to a log file so bridge noise never corrupts the display.

PHYSICAL SENSOR MOUNTING ON THIS CART:
    Firmware key  →  Physical position on the cart
    ─────────────────────────────────────────────
    F  (FRONT)    →  LEFT FRONT corner
    B  (REAR)     →  LEFT CORNER (rear-left)
    L  (LEFT)     →  RIGHT FRONT corner
    R  (RIGHT)    →  RIGHT CORNER (rear-right)

Usage:
    python3 tests/test_arduino_sensors.py [/dev/ttyACM0]

Press Q or Ctrl-C to quit.
"""

import sys
import os
import time
import curses
from collections import deque

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

try:
    from hardware.arduino_bridge import ArduinoBridge, find_arduino_port
except ImportError as e:
    print(f"ERROR: Cannot import ArduinoBridge: {e}")
    sys.exit(1)


# ── Colour pairs ──────────────────────────────────────────────────────────────
C_TITLE  = 1
C_LABEL  = 2
C_OK     = 3   # Green  — CLEAR
C_WARN   = 4   # Yellow — NEARBY
C_CRIT   = 5   # Red    — VERY CLOSE / NO ECHO
C_DIM    = 6
C_BAR_OK = 7
C_BAR_WN = 8
C_BAR_CR = 9
C_CONN   = 10
C_DISC   = 11
C_HEAD   = 12  # Bright white header row

# ── Physical sensor mapping ───────────────────────────────────────────────────
# Tuple: (firmware_key,  physical_label,   position_note)
SENSORS = [
    ("F", "LEFT FRONT",    "front-left corner"),
    ("B", "LEFT CORNER",   "rear-left corner"),
    ("L", "RIGHT FRONT",   "front-right corner"),
    ("R", "RIGHT CORNER",  "rear-right corner"),
]

# ── Thresholds (cm) ───────────────────────────────────────────────────────────
THRESH_CRIT = 25     # ≤ 25 cm → VERY CLOSE (red)
THRESH_WARN = 60     # ≤ 60 cm → NEARBY     (yellow)
NO_ECHO     = 249.0  # ≥ this  → no valid echo
MAX_SCALE   = 150.0  # bar 100 %
BAR_W       = 25     # bar character width
SMOOTH_N    = 3      # rolling-average window (frames)


# ── Rolling average ────────────────────────────────────────────────────────────
class Smoother:
    def __init__(self, n=SMOOTH_N):
        self._q = deque(maxlen=n)

    def update(self, v):
        self._q.append(v)
        return sum(self._q) / len(self._q)


# ── Classify distance ──────────────────────────────────────────────────────────
def classify(dist):
    """Return (status_string, colour_pair)."""
    if dist >= NO_ECHO:
        return "NO ECHO       ", C_CRIT
    if dist <= THRESH_CRIT:
        return f"!! VERY CLOSE  ", C_CRIT
    if dist <= THRESH_WARN:
        return "NEARBY         ", C_WARN
    return     "CLEAR          ", C_OK


# ── Distance bar ───────────────────────────────────────────────────────────────
def draw_bar(win, row, col, dist):
    if dist >= NO_ECHO:
        filled, bar_col = 0, C_BAR_CR
    else:
        ratio  = min(dist / MAX_SCALE, 1.0)
        filled = int(ratio * BAR_W)
        bar_col = (C_BAR_CR if dist <= THRESH_CRIT
                   else C_BAR_WN if dist <= THRESH_WARN
                   else C_BAR_OK)
    filled_s = "█" * filled
    empty_s  = "░" * (BAR_W - filled)
    try:
        win.addstr(row, col,              "[",        curses.color_pair(C_DIM))
        win.addstr(row, col + 1,          filled_s,   curses.color_pair(bar_col) | curses.A_BOLD)
        win.addstr(row, col + 1 + filled, empty_s,    curses.color_pair(C_DIM))
        win.addstr(row, col + 1 + BAR_W,  "]",        curses.color_pair(C_DIM))
    except curses.error:
        pass


# ── Utility: safe addstr ───────────────────────────────────────────────────────
def safe_add(win, row, col, text, attr=0):
    try:
        win.addstr(row, col, text, attr)
    except curses.error:
        pass


# ── Main curses loop ───────────────────────────────────────────────────────────
def draw_ui(stdscr, bridge):
    curses.curs_set(0)
    stdscr.nodelay(True)
    stdscr.timeout(80)        # ~12 fps

    curses.start_color()
    curses.use_default_colors()
    curses.init_pair(C_TITLE,  curses.COLOR_CYAN,   -1)
    curses.init_pair(C_LABEL,  curses.COLOR_WHITE,  -1)
    curses.init_pair(C_OK,     curses.COLOR_GREEN,  -1)
    curses.init_pair(C_WARN,   curses.COLOR_YELLOW, -1)
    curses.init_pair(C_CRIT,   curses.COLOR_RED,    -1)
    curses.init_pair(C_DIM,    curses.COLOR_WHITE,  -1)
    curses.init_pair(C_BAR_OK, curses.COLOR_GREEN,  -1)
    curses.init_pair(C_BAR_WN, curses.COLOR_YELLOW, -1)
    curses.init_pair(C_BAR_CR, curses.COLOR_RED,    -1)
    curses.init_pair(C_CONN,   curses.COLOR_GREEN,  -1)
    curses.init_pair(C_DISC,   curses.COLOR_RED,    -1)
    curses.init_pair(C_HEAD,   curses.COLOR_WHITE,  -1)

    smoothers   = {k: Smoother() for k, _, _ in SENSORS}
    display     = {k: 250.0      for k, _, _ in SENSORS}
    raw_vals    = {k: 250.0      for k, _, _ in SENSORS}

    frame_count = 0
    fps_frames  = 0
    fps_ts      = time.time()
    fps         = 0.0
    last_age    = 0.0

    while True:
        key = stdscr.getch()
        if key in (ord('q'), ord('Q'), 27):
            break

        # ── Poll bridge ───────────────────────────────────────────────────
        us = bridge.get_ultrasonic_distances(max_age_s=1.0)
        if us["is_fresh"]:
            for k, _, _ in SENSORS:
                raw_vals[k] = us[k]
                display[k]  = smoothers[k].update(us[k])
            frame_count += 1
            fps_frames  += 1

        last_age = us.get("age_s", 0.0)
        now = time.time()
        if now - fps_ts >= 1.0:
            fps        = fps_frames / (now - fps_ts)
            fps_frames = 0
            fps_ts     = now

        # ── Render ────────────────────────────────────────────────────────
        h, w = stdscr.getmaxyx()
        stdscr.erase()

        # ── Row 0-1: Title ────────────────────────────────────────────────
        title = " CARTMATE — ULTRASONIC SENSOR MONITOR "
        safe_add(stdscr, 0, 0, "━" * w,                     curses.color_pair(C_TITLE))
        safe_add(stdscr, 1, max(0,(w-len(title))//2), title, curses.color_pair(C_TITLE) | curses.A_BOLD)
        safe_add(stdscr, 2, 0, "━" * w,                     curses.color_pair(C_TITLE))

        # ── Row 3: Status + frame counter ────────────────────────────────
        if us["is_fresh"]:
            st_s, st_c = "● CONNECTED", C_CONN
        elif last_age < 3.0:
            st_s, st_c = f"⚠  STALE ({last_age:.1f}s)", C_WARN
        else:
            st_s, st_c = "✖ NO DATA — check USB", C_DISC

        safe_add(stdscr, 3, 2,  "Status : ",  curses.color_pair(C_DIM))
        safe_add(stdscr, 3, 11, st_s,          curses.color_pair(st_c) | curses.A_BOLD)
        fps_str = f"Frames {frame_count:5d}   {fps:4.1f} fps"
        safe_add(stdscr, 3, w - len(fps_str) - 2, fps_str, curses.color_pair(C_DIM))

        # ── Row 4: Cart diagram ───────────────────────────────────────────
        # Simple ASCII top-view of cart corners
        diagram = "  [L-FRONT]──────────[R-FRONT]"
        safe_add(stdscr, 4, 2, diagram, curses.color_pair(C_DIM) | curses.A_DIM)

        # ── Row 5: Column header ──────────────────────────────────────────
        safe_add(stdscr, 5, 0, "─" * w, curses.color_pair(C_DIM) | curses.A_DIM)
        hdr = (f"  {'KEY':<4}  {'PHYSICAL POSITION':<16}  "
               f"{'RAW':>8}   {'AVG':>8}   {'STATUS':<16}  BAR")
        safe_add(stdscr, 6, 0, hdr, curses.color_pair(C_HEAD) | curses.A_BOLD)
        safe_add(stdscr, 7, 0, "─" * w, curses.color_pair(C_DIM) | curses.A_DIM)

        # ── Rows 8–11: One compact row per sensor ─────────────────────────
        for i, (key, label, _note) in enumerate(SENSORS):
            row = 8 + i     # ONE line per sensor — always fits
            if row >= h - 5:
                break

            dist   = display[key]
            rawv   = raw_vals[key]
            status, col = classify(dist)

            raw_s = "  --.-" if rawv >= NO_ECHO else f"{rawv:6.1f}"
            avg_s = "  --.-" if dist >= NO_ECHO else f"{dist:6.1f}"

            # Key tag
            safe_add(stdscr, row, 2,  f" {key} ",   curses.color_pair(C_LABEL) | curses.A_BOLD | curses.A_REVERSE)
            # Physical label
            safe_add(stdscr, row, 7,  f"  {label:<16}", curses.color_pair(C_LABEL) | curses.A_BOLD)
            # Raw
            safe_add(stdscr, row, 26, f"  {raw_s} cm", curses.color_pair(C_DIM))
            # Avg
            safe_add(stdscr, row, 38, f"  {avg_s} cm", curses.color_pair(col) | curses.A_BOLD)
            # Status word
            safe_add(stdscr, row, 50, f"  {status}", curses.color_pair(col) | curses.A_BOLD)
            # Bar
            draw_bar(stdscr, row, 67, dist)

        # ── Divider + legend ──────────────────────────────────────────────
        leg = 8 + len(SENSORS) + 1
        safe_add(stdscr, leg,     0, "─" * w,  curses.color_pair(C_DIM) | curses.A_DIM)
        safe_add(stdscr, leg + 1, 2,
                 f"THRESHOLDS:  RED ≤ {THRESH_CRIT}cm   YELLOW ≤ {THRESH_WARN}cm   GREEN > {THRESH_WARN}cm   250 = NO ECHO",
                 curses.color_pair(C_DIM))
        safe_add(stdscr, leg + 2, 2,
                 "AVG = 3-frame rolling average.   Press  Q  or  Ctrl-C  to quit.",
                 curses.color_pair(C_DIM) | curses.A_DIM)
        safe_add(stdscr, leg + 3, 0, "━" * w, curses.color_pair(C_DIM) | curses.A_DIM)

        stdscr.refresh()


# ── Entry point ───────────────────────────────────────────────────────────────
def main():
    port = sys.argv[1] if len(sys.argv) > 1 else find_arduino_port()
    if not port:
        print("ERROR: Arduino port not found. Check: ls -l /dev/serial/by-id/")
        sys.exit(1)

    print(f"Connecting to Arduino on {port} ...")
    bridge = ArduinoBridge(port=port, baudrate=115200)
    if not bridge.connect():
        print("ERROR: ArduinoBridge failed to connect. Check USB cable.")
        sys.exit(1)

    time.sleep(0.5)   # let reader thread receive first TELE frame

    # Silence ArduinoBridge stderr so garbled partial TELE lines
    # never bleed through and corrupt the curses display.
    log_path = "/tmp/cartmate_sensor_diag.log"
    _orig_stderr = sys.stderr
    try:
        _log = open(log_path, "w", buffering=1)
        sys.stderr = _log
        curses.wrapper(draw_ui, bridge)
    except KeyboardInterrupt:
        pass
    finally:
        sys.stderr = _orig_stderr
        try:
            _log.close()
        except Exception:
            pass
        bridge.close()
        print(f"Arduino bridge closed.  Bridge log → {log_path}")


if __name__ == "__main__":
    main()
