#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
SHG Angle Scan GUI (v16 - Holmarc Rotation Stage + SR830)

- Holmarc motorized rotation-stage motion is controlled directly over serial (MOVE + completion code).
- SR830 is read via NI-VISA (PyVISA) using SNAP? 1,2,3,4.
- Multi-trace overlay live plot (wrapped 0..360-step) with default Matplotlib color cycle.
- Robust stop handling, crash-safe streaming CSV (flush + fsync per point).

Author: Krishna lab workflow (frozen v15.3.1 lineage) -> v16 Holmarc serial rotation stage.
"""

from __future__ import annotations

import os
import sys
import csv
import math
import time
import queue
import traceback
import threading
from dataclasses import dataclass
from datetime import datetime
from pathlib import Path
from typing import Optional, Tuple, List, Dict

import tkinter as tk
from tkinter import ttk, filedialog, messagebox

# Matplotlib (TkAgg)
from matplotlib.figure import Figure
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg

# Optional deps
try:
    import serial  # pyserial
except Exception:
    serial = None  # handled in UI

try:
    import pyvisa
    from pyvisa import errors as visa_errors
except Exception:
    pyvisa = None
    visa_errors = None


# ------------------------------ Utilities ------------------------------

def now_str_ist() -> str:
    # Use local system time (your Windows is IST).
    return datetime.now().strftime("%Y-%m-%d %H:%M:%S")

def ts_compact() -> str:
    return datetime.now().strftime("%Y%m%d_%H%M%S")

def safe_name(s: str) -> str:
    s = (s or "").strip()
    if not s:
        return "sample"
    s = re_sub(r"[^\w\-\.]+", "_", s)
    return s[:80] if len(s) > 80 else s

def re_sub(pat: str, repl: str, text: str) -> str:
    import re
    return re.sub(pat, repl, text)

def clamp_int(x: int, lo: int, hi: int) -> int:
    return lo if x < lo else hi if x > hi else x

def float_close_to_int(x: float, tol: float = 1e-9) -> Optional[int]:
    r = int(round(x))
    return r if abs(x - r) < tol else None

def ensure_dir(p: Path) -> None:
    p.mkdir(parents=True, exist_ok=True)

def fsync_file(fh) -> None:
    try:
        fh.flush()
        os.fsync(fh.fileno())
    except Exception:
        # On some filesystems this may fail; ignore.
        pass


# ------------------------------ Stage (Serial) ------------------------------

@dataclass(frozen=True)
class StageSettings:
    com_port: str
    baudrate: int = 19200
    timeout_s: float = 0.5

    # Fixed vendor calibration (do not expose in GUI)
    deg_per_step: float = 0.000625  # deg per resolution unit

    # Stage speed (GUI is degrees-only; internally converted to steps/s)
    # Default: 8.0 deg/s -> 12800 steps/s at 0.000625 deg/step
    speed_steps_s: int = 12800

    # IMPORTANT: accel/decel are forced to 0 (bytes) to avoid the "motor vibrates but doesn't move" failure mode.
    accel_byte: int = 0
    decel_byte: int = 0

    # Direction conventions (fixed for your hardware)
    scan_dir_pos: bool = True   # +angle = CCW
    home_dir_pos: bool = False  # CW toward home limit

    # Smart-home wrap settings (not shown in GUI)
    home_wrap_threshold_deg: float = 180.0
    home_wrap_bump_deg: float = 1.0

    # Safety cap (internal; not shown in GUI)
    home_max_steps: int = 1_152_000  # ~2 rev at 0.000625 deg/step


class StageProtocolError(RuntimeError):
    pass


class SerialStageController:
    """
    Implements vendor protocol from 'Command codes NEW for 1 Axis' document.
    - Commands are single-byte values (0..255).
    - Most commands use ACK=10 per byte.
    - MOVE returns 170 on completion, 40/41 on limit.
    - STOP: 104 -> 105
    - PING: 100 -> 200
    """
    ACK = 10
    PING = 100
    PING_OK = 200

    CMD_SPEED = 34
    CMD_MOVE = 19
    DIR_POS = 125
    DIR_NEG = 175

    CMD_STOP = 104
    STOP_OK = 105

    CMD_FINALIZE = 163
    FINALIZE_OK = 164

    CODE_DONE = 170
    CODE_LIMIT_1 = 40
    CODE_LIMIT_2 = 41

    def __init__(self, settings: StageSettings, log_fn):
        if serial is None:
            raise RuntimeError("pyserial not installed. Run: pip install pyserial")
        self.s = settings
        self._log = log_fn
        self._ser = None
        self._lock = threading.RLock()
        self._is_open = False
        self._is_homed = False
        self._pos_known = False  # becomes True after a successful HOME
        self._pos_steps = 0      # signed steps in the +angle convention (DIR_POS)
        self._connected_port: Optional[str] = None  # actual opened port, set on connect
        self._speed_steps_s_effective = int(getattr(settings, 'speed_steps_s', 4000))

    @property
    def is_open(self) -> bool:
        return self._is_open

    @property
    def connected_port(self) -> Optional[str]:
        """Actual serial port used for current connection (set on connect)."""
        return self._connected_port


    @property
    def is_homed(self) -> bool:
        return self._is_homed

    @property
    def pos_known(self) -> bool:
        """True after a successful HOME; indicates the software has a meaningful angle reference."""
        return bool(getattr(self, "_pos_known", False))

    def get_unwrapped_angle_deg(self) -> Optional[float]:
        """Return the software-tracked unwrapped angle in degrees, or None if unknown."""
        if not self.pos_known:
            return None
        deg_per_step = float(getattr(self.s, "deg_per_step", 0.0))
        if deg_per_step <= 0:
            return None
        return float(getattr(self, "_pos_steps", 0)) * deg_per_step

    def get_angle_mod_deg(self) -> Optional[float]:
        """Return the software-tracked angle modulo 360°, or None if unknown."""
        u = self.get_unwrapped_angle_deg()
        if u is None:
            return None
        return float(u % 360.0)

    def mark_unhomed(self) -> None:
        self._is_homed = False
        # If we hit a limit unexpectedly or lose trust in position, also drop the software angle reference.
        self._pos_known = False

    def connect(self) -> None:
        with self._lock:
            if self._is_open and self._ser:
                return
            self._ser = serial.Serial(
                port=self.s.com_port,
                baudrate=self.s.baudrate,
                bytesize=serial.EIGHTBITS,
                parity=serial.PARITY_NONE,
                stopbits=serial.STOPBITS_ONE,
                timeout=self.s.timeout_s,
                write_timeout=self.s.timeout_s,
            )
            try:
                self._ser.reset_input_buffer()
                self._ser.reset_output_buffer()
            except Exception:
                pass
            self._is_open = True
            self._is_homed = False
            self._pos_known = False
            self._pos_steps = 0
            try:
                self._connected_port = str(getattr(self._ser, 'port', self.s.com_port))
            except Exception:
                self._connected_port = self.s.com_port
            self._log(f"Stage connected: {self.s.com_port} @ {self.s.baudrate} 8N1")

    def apply_timeouts(self) -> None:
        """Apply current settings timeouts to the open serial port (if any)."""
        with self._lock:
            if self._ser is None:
                return
            try:
                self._ser.timeout = float(self.s.timeout_s)
                self._ser.write_timeout = float(self.s.timeout_s)
            except Exception:
                # Non-fatal: keep going with existing timeouts.
                pass


    def disconnect(self) -> None:
        with self._lock:
            try:
                if self._ser:
                    self._ser.close()
            finally:
                self._ser = None
                self._is_open = False
                self._connected_port = None
                self._is_homed = False
                self._log("Stage disconnected. Homed state cleared.")

    def _drain_input(self, max_bytes: int = 512) -> int:
        """
        Best-effort input drain to remove stale bytes (ACK/DONE/limit) before issuing a new command.
        Safe to call when the stage is idle. If called during motion (e.g., as part of STOP), it will only drain already-arrived bytes.
        """
        if not self._ser:
            raise StageProtocolError("Stage not connected.")
        n = 0
        try:
            while n < max_bytes:
                waiting = getattr(self._ser, "in_waiting", 0)
                if not waiting:
                    break
                data = self._ser.read(min(int(waiting), max_bytes - n))
                if not data:
                    break
                n += len(data)
        except Exception:
            pass
        return n
    # --- low level IO ---
    def _write_byte(self, b: int) -> None:
        if not self._ser:
            raise StageProtocolError("Stage not connected.")
        self._ser.write(bytes([b & 0xFF]))

    def _read_byte_strict(self) -> int:
        if not self._ser:
            raise StageProtocolError("Stage not connected.")
        data = self._ser.read(1)
        if not data:
            raise StageProtocolError("Stage read timeout.")
        return data[0]

    def _read_byte_nonfatal(self) -> Optional[int]:
        """Return next byte, or None on timeout."""
        if not self._ser:
            raise StageProtocolError("Stage not connected.")
        data = self._ser.read(1)
        if not data:
            return None
        return data[0]

    def _expect(self, expected: int, context: str, max_skips: int = 6) -> None:
        """
        Read bytes until `expected` is seen (within a small skip window).
        This makes the protocol resilient to an occasional stale byte in the buffer.
        """
        last = None
        for _ in range(max_skips + 1):
            got = self._read_byte_strict()
            last = got
            if got == expected:
                return
        raise StageProtocolError(f"{context}: expected {expected}, got {last}")

    def ping(self) -> bool:
        with self._lock:
            try:
                self._drain_input()
            except Exception:
                pass
            self._write_byte(self.PING)
            got = self._read_byte_strict()
            ok = (got == self.PING_OK)
            self._log(f"Stage PING: sent {self.PING}, got {got} -> {'OK' if ok else 'FAIL'}")
            return ok

    def apply_speed_profile(self, speed_steps_s: int, accel_byte: int = 0, decel_byte: int = 0) -> None:
        """Apply SPEED (34) per vendor spec.

        - Bytes 4..9 (profile bytes) are always sent as 0.
        - accel_byte/decel_byte are intentionally ignored (forced 0) to avoid the known vibration/no-motion issue.
        """
        with self._lock:
            try:
                self._drain_input()
            except Exception:
                pass

            speed_steps_s = clamp_int(int(speed_steps_s), 15, 12800)
            self._speed_steps_s_effective = int(speed_steps_s)

            speed_msb = (speed_steps_s >> 8) & 0xFF
            speed_lsb = speed_steps_s & 0xFF

            # Profile bytes are forced to 0
            zeros = [0, 0, 0, 0, 0, 0]

            self._write_byte(self.CMD_SPEED)
            self._expect(self.ACK, "SPEED ack")

            seq = [
                (speed_msb, "SPEED MSB"),
                (speed_lsb, "SPEED LSB"),
                (zeros[0], "SPD MSB"),
                (zeros[1], "SPD LSB"),
                (zeros[2], "INCR MSB"),
                (zeros[3], "INCR LSB"),
                (zeros[4], "STPS MSB"),
                (zeros[5], "STPS LSB"),
            ]
            for val, label in seq:
                self._write_byte(val)
                self._expect(self.ACK, f"{label} ack")

            try:
                deg_per_step = float(getattr(self.s, "deg_per_step", 0.000625))
                speed_deg_s = float(speed_steps_s) * deg_per_step
                self._log(f"Stage SPEED applied: {speed_deg_s:.3f} deg/s")
            except Exception:
                self._log("Stage SPEED applied.")

    def stop(self) -> bool:
        with self._lock:
            try:
                # Clear any stale bytes first.
                try:
                    self._drain_input()
                except Exception:
                    pass

                self._write_byte(self.CMD_STOP)

                # STOP can race with move completion codes; read until STOP_OK is seen.
                deadline = time.time() + max(1.0, 4.0 * float(self.s.timeout_s))
                got_last = None
                ok = False
                while time.time() < deadline:
                    b = self._read_byte_nonfatal()
                    if b is None:
                        continue
                    got_last = b
                    if b == self.STOP_OK:
                        ok = True
                        break
                self._log(f"Stage STOP: sent {self.CMD_STOP}, got {got_last} -> {'OK' if ok else 'FAIL'}")

                # Drain any trailing bytes to leave a clean buffer.
                try:
                    self._drain_input()
                except Exception:
                    pass
                return ok
            except Exception as e:
                self._log(f"Stage STOP failed: {e}")
                return False
    def abort_motion(self, nonblocking: bool = False) -> bool:
        """Best-effort motion abort: STOP + FINALIZE, leaving the controller in a sane state.

        If nonblocking=True, returns False immediately if the internal lock can't be acquired.
        """
        if nonblocking:
            acquired = self._lock.acquire(blocking=False)
            if not acquired:
                return False
        else:
            self._lock.acquire()
        try:
            if not self._is_open or not self._ser:
                return False
            try:
                self.stop()
            except Exception:
                pass
            # Vendor protocol expects FINALIZE after a STOP to exit cleanly.
            try:
                self._finalize_and_read_remaining()
            except Exception:
                pass
            try:
                self._drain_input()
            except Exception:
                pass
            return True
        finally:
            try:
                self._lock.release()
            except Exception:
                pass

    def _finalize_and_read_remaining(self) -> Tuple[int, int, int]:
        # Clear any stale bytes before FINALIZE to avoid mis-parsing.
        try:
            self._drain_input()
        except Exception:
            pass
        # Clears post-move state and reads remaining-step bytes (if any).
        self._write_byte(self.CMD_FINALIZE)
        self._expect(self.FINALIZE_OK, "FINALIZE ack")
        rem = []
        for i in range(3):
            self._write_byte(self.ACK)     # doc: send 10 to read each remaining byte
            rem.append(self._read_byte_strict())  # read XByte0R, XByte1R, XByte2R (order per doc is 0,1,2)
        return (rem[0], rem[1], rem[2])

    def _rem_tuple_to_int(self, rem: Tuple[int, int, int]) -> int:
        # rem is (XByte0R, XByte1R, XByte2R) per vendor doc (LSB first).
        r0, r1, r2 = int(rem[0]) & 0xFF, int(rem[1]) & 0xFF, int(rem[2]) & 0xFF
        return (r2 << 16) | (r1 << 8) | r0

    def _apply_move_delta(self, commanded_steps: int, direction_pos: bool, rem: Tuple[int, int, int]) -> int:
        """Update software position using remaining-step bytes. Returns executed steps."""
        try:
            cmd = clamp_int(int(commanded_steps), 0, 0xFFFFFF)
            rem_i = max(0, min(int(self._rem_tuple_to_int(rem)), cmd))
            executed = max(0, cmd - rem_i)
        except Exception:
            executed = 0

        # Track position even if not yet homed; pos_known gates whether the angle is meaningful.
        sign = 1 if direction_pos else -1
        try:
            self._pos_steps = int(getattr(self, "_pos_steps", 0)) + sign * int(executed)
        except Exception:
            pass
        return executed

    def move_steps(
        self,
        steps: int,
        direction_pos: bool,
        accel_byte: int,
        decel_byte: int,
        stop_event: Optional[threading.Event] = None,
    ) -> Tuple[int, Tuple[int, int, int]]:
        """
        Returns (completion_code, (rem0, rem1, rem2)).
        completion_code: 170 done, 40/41 limit, or other if unexpected.
        """
        with self._lock:
            try:
                self._drain_input()
            except Exception:
                pass
            steps = clamp_int(int(steps), 0, 0xFFFFFF)
            accel_byte = 0  # forced (no accel)
            decel_byte = 0  # forced (no decel)

            b2 = (steps >> 16) & 0xFF
            b1 = (steps >> 8) & 0xFF
            b0 = steps & 0xFF

            self._write_byte(self.CMD_MOVE)
            self._expect(self.ACK, "MOVE ack")
            for val, label in [(b2, "XByte2"), (b1, "XByte1"), (b0, "XByte0")]:
                self._write_byte(val)
                self._expect(self.ACK, f"{label} ack")

            self._write_byte(self.DIR_POS if direction_pos else self.DIR_NEG)
            self._expect(self.ACK, "DIR ack")

            self._write_byte(accel_byte)
            self._expect(self.ACK, "ACC ack")

            self._write_byte(decel_byte)
            self._expect(self.ACK, "DEC ack")

            # Wait for completion code (with watchdog timeout)
            expected_move_s = steps / float(max(15, int(getattr(self, "_speed_steps_s_effective", 4000)))) if steps > 0 else 0.0
            timeout_s = max(5.0, 4.0 * expected_move_s + 1.0)
            deadline = time.time() + timeout_s

            while True:
                if stop_event is not None and stop_event.is_set():
                    # Stop wins: halt motion, finalize, drain pending bytes, and return immediately.
                    rem = (0, 0, 0)
                    try:
                        self.stop()
                    except Exception:
                        pass
                    # Vendor protocol expects FINALIZE (163) after STOP to exit cleanly.
                    try:
                        rem = self._finalize_and_read_remaining()
                    except Exception:
                        pass
                    try:
                        self._drain_input()
                    except Exception:
                        pass
                    self._apply_move_delta(steps, direction_pos, rem)
                    return 0, rem

                if time.time() > deadline:
                    raise StageProtocolError(f"MOVE timeout after {timeout_s:.1f}s waiting for completion code.")

                b = self._read_byte_nonfatal()
                if b is None:
                    # No byte yet (still moving). Keep waiting.
                    continue
                code = b
                if code in (self.CODE_DONE, self.CODE_LIMIT_1, self.CODE_LIMIT_2):
                    break
                # Ignore unexpected/intermediate bytes and keep waiting.

            try:
                rem = self._finalize_and_read_remaining()
            except Exception:
                rem = (0, 0, 0)
            self._apply_move_delta(steps, direction_pos, rem)

            return code, rem


    def home(self, accel_byte: int, decel_byte: int, stop_event: Optional[threading.Event] = None) -> None:
        """
        Software home with a safety cap and an optional "wrap bump" (after the stage has been homed once).

        Rules:
        - If we have NOT homed since connect (pos_known=False), do a normal home in the configured home direction.
        - If we HAVE a known angle and we're far from home (>= home_wrap_threshold_deg along the home direction),
          first "wrap bump" to just past a 360° boundary (e.g., 361°), then perform the normal home so the final
          home travel is short and consistent (matches the proprietary workflow at ~355°).
        - Hard-cap the home search to ~2 revolutions based on deg_per_step to avoid long hangs if the limit switch
          is miswired / broken / wrong direction.
        """
        # accel/decel are forced to 0 (vibration/no-motion fix)
        accel_byte = 0
        decel_byte = 0

        # Ensure SPEED is applied for homing (avoid redundant SPEED chatter if unchanged).
        try:
            eff = getattr(self, "_speed_steps_s_effective", None)
        except Exception:
            eff = None
        if eff != clamp_int(int(getattr(self.s, "speed_steps_s", 0)), 15, 12800):
            self.apply_speed_profile(self.s.speed_steps_s, accel_byte, decel_byte)

        home_dir_pos = bool(getattr(self.s, "home_dir_pos", False))

        # --- Compute meaningful caps based on calibration ---
        deg_per_step = float(getattr(self.s, "deg_per_step", 0.000625))
        if deg_per_step <= 0:
            raise StageProtocolError("Invalid deg_per_step for homing.")
        steps_per_rev = int(round(360.0 / deg_per_step))

        # Cap home search to ~2 revolutions to prevent long hangs on a bad limit switch.
        hard_cap = max(10_000, 2 * steps_per_rev)
        requested_max = int(getattr(self.s, "home_max_steps", hard_cap))
        home_max_steps = max(1000, min(requested_max, hard_cap))
        home_max_deg = home_max_steps * deg_per_step
        hard_cap_deg = hard_cap * deg_per_step

        # --- Optional wrap bump (only if we have a known angle reference) ---
        try:
            wrap_threshold = float(getattr(self.s, "home_wrap_threshold_deg", 180.0))
        except Exception:
            wrap_threshold = 180.0
        try:
            bump_deg = float(getattr(self.s, "home_wrap_bump_deg", 1.0))
        except Exception:
            bump_deg = 1.0
        bump_deg = max(0.0, min(float(bump_deg), 30.0))  # keep sane

        if self.pos_known and bump_deg > 0:
            u = self.get_unwrapped_angle_deg()
            if u is not None:
                angle_mod = float(u % 360.0)

                # "Distance to home" along the configured home direction:
                # - If home_dir_pos is False (DIR_NEG, CW in your setup), home travel is ~angle_mod.
                # - If home_dir_pos is True  (DIR_POS), home travel is ~(360-angle_mod).
                if not home_dir_pos:
                    dist_to_home = angle_mod
                    desired_mod = bump_deg  # e.g., 1° above 0 so home goes CW ~1°
                else:
                    dist_to_home = (360.0 - angle_mod) if angle_mod != 0.0 else 0.0
                    desired_mod = (360.0 - bump_deg) % 360.0  # e.g., 359° so home goes + ~1°

                if dist_to_home >= wrap_threshold:
                    bump_dir_pos = (not home_dir_pos)  # bump away from home direction
                    base = math.floor(u / 360.0) * 360.0
                    target = base + desired_mod

                    # Ensure the target is in the bump direction (strictly ahead/behind).
                    if bump_dir_pos:
                        if target <= u + 1e-9:
                            target += 360.0
                    else:
                        if target >= u - 1e-9:
                            target -= 360.0

                    delta_deg = float(target - u)
                    bump_steps = int(round(abs(delta_deg) / deg_per_step))

                    if bump_steps > 0:
                        self._log(
                            f"Stage HOME: wrap-bump active. angle≈{angle_mod:.2f}°, "
                            f"dist_to_home≈{dist_to_home:.2f}° (>= {wrap_threshold:.2f}°). "
                            f"Bumping {'POS' if bump_dir_pos else 'NEG'} by ~{abs(delta_deg):.2f}° "
                            f"to land near {desired_mod:.2f}° past a 360° boundary."
                        )
                        code, _rem = self.move_steps(
                            steps=bump_steps,
                            direction_pos=bump_dir_pos,
                            accel_byte=accel_byte,
                            decel_byte=decel_byte,
                            stop_event=stop_event,
                        )
                        if stop_event is not None and stop_event.is_set():
                            raise StageProtocolError("Home aborted by Stop.")
                        if code not in (self.CODE_DONE, self.CODE_LIMIT_1, self.CODE_LIMIT_2):
                            self._log(f"Stage HOME: wrap-bump returned code={code} (continuing).")

        # --- Normal home move until limit (cap-limited) ---
        self._log(
            f"Stage HOME: searching toward {'POS' if home_dir_pos else 'NEG'} up to {home_max_deg:.2f}° "
            f"(safety cap≈{hard_cap_deg:.2f}°)."
        )
        code, rem = self.move_steps(
            steps=home_max_steps,
            direction_pos=home_dir_pos,
            accel_byte=accel_byte,
            decel_byte=decel_byte,
            stop_event=stop_event,
        )
        if stop_event is not None and stop_event.is_set():
            raise StageProtocolError("Home aborted by Stop.")

        if code in (self.CODE_LIMIT_1, self.CODE_LIMIT_2):
            # Home found. Define this as angle=0 reference.
            self._is_homed = True
            self._pos_known = True
            self._pos_steps = 0
            self._log("Stage home complete (limit hit). Homed=True, angle set to 0.")
            return

        self._is_homed = False
        self._pos_known = False
        if code == self.CODE_DONE:
            raise StageProtocolError(
                "Home failed: did not hit limit within ~2 revolutions. "
                "Check home direction / limit wiring, or adjust the cap deliberately."
            )
        raise StageProtocolError(f"Home failed: unexpected completion code {code}.")

# ------------------------------ SR830 lookup tables ------------------------------
# SR830 command codes for common settings. These are stable, manual-defined maps.
# UI uses the *labels*; device gets the *codes*.

SENS_LIST = [
    ("2 nV", 0), ("5 nV", 1), ("10 nV", 2), ("20 nV", 3), ("50 nV", 4),
    ("100 nV", 5), ("200 nV", 6), ("500 nV", 7), ("1 uV", 8), ("2 uV", 9),
    ("5 uV", 10), ("10 uV", 11), ("20 uV", 12), ("50 uV", 13), ("100 uV", 14),
    ("200 uV", 15), ("500 uV", 16), ("1 mV", 17), ("2 mV", 18), ("5 mV", 19),
    ("10 mV", 20), ("20 mV", 21), ("50 mV", 22), ("100 mV", 23), ("200 mV", 24),
    ("500 mV", 25), ("1 V", 26),
]

# OFLT time constant codes: (label, code, seconds)
TC_LIST = [
    ("10 us", 0, 10e-6),
    ("30 us", 1, 30e-6),
    ("100 us", 2, 100e-6),
    ("300 us", 3, 300e-6),
    ("1 ms", 4, 1e-3),
    ("3 ms", 5, 3e-3),
    ("10 ms", 6, 10e-3),
    ("30 ms", 7, 30e-3),
    ("100 ms", 8, 100e-3),
    ("300 ms", 9, 300e-3),
    ("1 s", 10, 1.0),
    ("3 s", 11, 3.0),
    ("10 s", 12, 10.0),
    ("30 s", 13, 30.0),
    ("100 s", 14, 100.0),
    ("300 s", 15, 300.0),
    ("1 ks", 16, 1000.0),
    ("3 ks", 17, 3000.0),
    ("10 ks", 18, 10000.0),
    ("30 ks", 19, 30000.0),
]

# OFSL filter slope codes
SLOPE_LIST = [("6 dB/oct", 0), ("12 dB/oct", 1), ("18 dB/oct", 2), ("24 dB/oct", 3)]

# RMOD reserve codes
RESERVE_LIST = [("High Reserve", 0), ("Normal", 1), ("Low Noise", 2)]

# SYNC filter
SYNC_LIST = [("Off", 0), ("On", 1)]

class SR830Controller:
    def __init__(self, log_fn):
        self._log = log_fn
        self.rm = None
        self.inst = None
        self.resource_name = None

    def is_connected(self) -> bool:
        if self.inst is None:
            return False
        try:
            _ = self.inst.session
            return True
        except Exception:
            return False

    def list_resources(self) -> List[str]:
        if pyvisa is None:
            return []
        if self.rm is None:
            self.rm = pyvisa.ResourceManager()
        try:
            return list(self.rm.list_resources())
        except Exception:
            return []

    def connect(self, resource_name: str) -> None:
        if pyvisa is None:
            raise RuntimeError("pyvisa not installed. Run: pip install pyvisa (NI-VISA backend already installed).")
        if self.rm is None:
            self.rm = pyvisa.ResourceManager()
        if self.inst is not None:
            # if session invalid, drop it
            try:
                _ = self.inst.session
            except Exception:
                self.disconnect()
        if self.inst is not None:
            self._log("SR830 already connected.")
            return
        self.inst = self.rm.open_resource(resource_name)
        self.inst.timeout = 2000  # ms
        # SR830 usually uses LF terminated lines
        self.inst.write_termination = "\n"
        self.inst.read_termination = "\n"
        self.resource_name = resource_name
        self._log(f"SR830 connected: {resource_name}")

    def disconnect(self) -> None:
        try:
            if self.inst is not None:
                try:
                    self.inst.close()
                except Exception:
                    pass
        finally:
            self.inst = None
            self.resource_name = None
            self._log("SR830 disconnected.")

    def apply_settings(self, sens_code: int, tc_code: int, slope_code: int, reserve_code: int, sync_code: int) -> None:
        if not self.is_connected():
            raise RuntimeError("SR830 not connected.")
        # Keep this minimal and safe
        self.inst.write(f"SENS {int(sens_code)}")
        self.inst.write(f"OFLT {int(tc_code)}")
        self.inst.write(f"OFSL {int(slope_code)}")
        self.inst.write(f"RMOD {int(reserve_code)}")
        self.inst.write(f"SYNC {int(sync_code)}")
        self._log(f"Applied SR830: SENS={sens_label(sens_code)}, TC={tc_label(tc_code)}, "
                  f"Slope={slope_label(slope_code)}, Reserve={reserve_label(reserve_code)}, SYNC={sync_label(sync_code)}")

    def snap(self) -> Tuple[float, float, float, float]:
        if not self.is_connected():
            raise RuntimeError("SR830 not connected.")
        try:
            resp = self.inst.query("SNAP? 1,2,3,4")
        except Exception as e:
            # If NI-VISA session becomes invalid mid-run, surface a clear error.
            raise RuntimeError(f"SR830 SNAP failed (session may be invalid): {e}") from e
        parts = [p.strip() for p in resp.split(",")]
        if len(parts) < 4:
            raise RuntimeError(f"Bad SNAP response: {resp!r}")
        x, y, r, th = (float(parts[0]), float(parts[1]), float(parts[2]), float(parts[3]))
        return x, y, r, th


def sens_label(code: int) -> str:
    for lab, c in SENS_LIST:
        if c == code:
            return lab
    return str(code)

def tc_label(code: int) -> str:
    for lab, c, _ in TC_LIST:
        if c == code:
            return lab
    return str(code)

def tc_seconds(code: int) -> float:
    for _, c, sec in TC_LIST:
        if c == code:
            return float(sec)
    return 0.3

def slope_label(code: int) -> str:
    for lab, c in SLOPE_LIST:
        if c == code:
            return lab
    return str(code)

def reserve_label(code: int) -> str:
    for lab, c in RESERVE_LIST:
        if c == code:
            return lab
    return str(code)

def sync_label(code: int) -> str:
    for lab, c in SYNC_LIST:
        if c == code:
            return lab
    return str(code)


# ------------------------------ GUI App ------------------------------

@dataclass
class ScanPlan:
    sample_name: str
    out_base_dir: Path
    step_deg: float
    n_traces: int

    # SR830 timing
    tc_code: int
    settle_mult: float
    avg_count: int
    avg_spacing_mult: float

    # Stage serial + motion settings (snapshotted on Start Scan to avoid Tk access from worker threads)
    stage_com_port: str
    stage_baudrate: int
    stage_timeout_s: float

    deg_per_step: float
    steps_per_sec: int
    accel_byte: int
    decel_byte: int
    scan_dir_pos: bool
    home_dir_pos: bool
    home_max_steps: int



class StopRequested(Exception):
    pass


class SHGAngleScanGUI(tk.Tk):
    def __init__(self):
        super().__init__()
        self.title("SHG Angle Scan GUI v16 (Serial Stage + SR830)")
        self.geometry("1200x780")

        self._q = queue.Queue()
        self._stop_event = threading.Event()
        self._scan_thread: Optional[threading.Thread] = None
        self._home_thread: Optional[threading.Thread] = None  # stage homing worker

        self._sr = SR830Controller(self._log_from_worker)
        self._stage: Optional[SerialStageController] = None
        self._stage_settings = StageSettings(com_port="COM1")  # overwritten by UI
        self._stage_lock = threading.RLock()

        # UI vars
        self.var_sample = tk.StringVar(value="sample")
        self.var_out_dir = tk.StringVar(value=str(Path.home() / "Downloads"))
        self.var_step = tk.StringVar(value="5")
        self.var_traces = tk.StringVar(value="1")

        # SR830 vars
        self.var_sr_res = tk.StringVar(value="")
        self.var_sens = tk.IntVar(value=18)  # 2 mV
        self.var_tc = tk.IntVar(value=9)     # 300 ms
        self.var_slope = tk.IntVar(value=3)  # 24 dB
        self.var_reserve = tk.IntVar(value=1) # Normal
        self.var_sync = tk.IntVar(value=0)

        # Timing vars
        self.var_settle_mult = tk.DoubleVar(value=4.0)
        self.var_avg_count = tk.IntVar(value=5)
        self.var_avg_spacing_mult = tk.DoubleVar(value=1.0)

        # Stage vars (degrees-only UI)
        self.var_com = tk.StringVar(value="COM4")
        self.var_stage_speed_deg_s = tk.DoubleVar(value=8.0)  # default 8 deg/s

        # Plot controls
        self.var_plot_mode = tk.StringVar(value="xy")  # "xy" or "rt"
        self.var_plot_autoscale = tk.BooleanVar(value=True)

        self.var_stage_status = tk.StringVar(value="Stage: Disconnected | Homed: No")
        self.var_sr_status = tk.StringVar(value="SR830: Disconnected")

        self._build_ui()
        self._init_plot()

        self.protocol("WM_DELETE_WINDOW", self.on_close)
        self.after(60, self._poll_queue)
        self._update_derived()

    # ---------------- UI ----------------

    def _build_ui(self):
        # Top status bar
        top = ttk.Frame(self)
        top.pack(side=tk.TOP, fill=tk.X, padx=8, pady=6)

        ttk.Label(top, textvariable=self.var_stage_status).pack(side=tk.LEFT, padx=(0, 16))
        ttk.Label(top, textvariable=self.var_sr_status).pack(side=tk.LEFT)

        # Notebook
        nb = ttk.Notebook(self)
        nb.pack(side=tk.TOP, fill=tk.BOTH, expand=True, padx=8, pady=6)

        self.tab_console = ttk.Frame(nb)
        self.tab_plots = ttk.Frame(nb)

        nb.add(self.tab_console, text="Console")
        nb.add(self.tab_plots, text="Plots")

        self._build_console_tab()
        self._build_plots_tab()

    def _build_console_tab(self):
        # Left panel: scan plan + SR830
        root = self.tab_console
        root.columnconfigure(0, weight=1)
        root.columnconfigure(1, weight=1)
        root.rowconfigure(2, weight=1)

        scan_box = ttk.LabelFrame(root, text="Scan Plan")
        scan_box.grid(row=0, column=0, sticky="nsew", padx=6, pady=6)
        for i in range(4):
            scan_box.columnconfigure(i, weight=1)

        ttk.Label(scan_box, text="Sample").grid(row=0, column=0, sticky="w")
        self.ent_sample = ttk.Entry(scan_box, textvariable=self.var_sample)
        self.ent_sample.grid(row=0, column=1, columnspan=3, sticky="ew", padx=4)

        ttk.Label(scan_box, text="Output base dir").grid(row=1, column=0, sticky="w")
        self.ent_outdir = ttk.Entry(scan_box, textvariable=self.var_out_dir)
        self.ent_outdir.grid(row=1, column=1, columnspan=2, sticky="ew", padx=4)
        self.btn_browse_outdir = ttk.Button(scan_box, text="Browse", command=self.on_browse_outdir)
        self.btn_browse_outdir.grid(row=1, column=3, sticky="e", padx=4)

        ttk.Label(scan_box, text="Step (deg)").grid(row=2, column=0, sticky="w")
        self.ent_step = ttk.Entry(scan_box, textvariable=self.var_step, width=8)
        self.ent_step.grid(row=2, column=1, sticky="w", padx=4)
        self.ent_step.bind("<KeyRelease>", lambda _e: self._update_derived())

        ttk.Label(scan_box, text="Traces").grid(row=2, column=2, sticky="w")
        self.ent_traces = ttk.Entry(scan_box, textvariable=self.var_traces, width=8)
        self.ent_traces.grid(row=2, column=3, sticky="w", padx=4)
        self.ent_traces.bind("<KeyRelease>", lambda _e: self._update_derived())

        timing_box = ttk.LabelFrame(root, text="Acquisition Timing (SR830)")
        timing_box.grid(row=1, column=0, sticky="nsew", padx=6, pady=6)
        for i in range(4):
            timing_box.columnconfigure(i, weight=1)

        ttk.Label(timing_box, text="Settle =").grid(row=0, column=0, sticky="w")
        ttk.Entry(timing_box, textvariable=self.var_settle_mult, width=8).grid(row=0, column=1, sticky="w", padx=4)
        ttk.Label(timing_box, text="× TC").grid(row=0, column=2, sticky="w")

        ttk.Label(timing_box, text="Avg count").grid(row=1, column=0, sticky="w")
        ttk.Entry(timing_box, textvariable=self.var_avg_count, width=8).grid(row=1, column=1, sticky="w", padx=4)

        ttk.Label(timing_box, text="Avg spacing =").grid(row=1, column=2, sticky="w")
        ttk.Entry(timing_box, textvariable=self.var_avg_spacing_mult, width=8).grid(row=1, column=3, sticky="w", padx=4)

        derived_box = ttk.LabelFrame(root, text="Derived")
        derived_box.grid(row=2, column=0, sticky="nsew", padx=6, pady=6)
        derived_box.columnconfigure(0, weight=1)
        self.lbl_derived = ttk.Label(derived_box, text="", justify="left")
        self.lbl_derived.pack(side=tk.TOP, anchor="w", padx=6, pady=6)

        sr_box = ttk.LabelFrame(root, text="SR830 (NI-VISA)")
        sr_box.grid(row=0, column=1, rowspan=2, sticky="nsew", padx=6, pady=6)
        for i in range(4):
            sr_box.columnconfigure(i, weight=1)

        ttk.Label(sr_box, text="VISA resource").grid(row=0, column=0, sticky="w")
        self.cmb_sr = ttk.Combobox(sr_box, textvariable=self.var_sr_res, values=[], width=35)
        self.cmb_sr.grid(row=0, column=1, columnspan=2, sticky="ew", padx=4)
        self.btn_sr_refresh = ttk.Button(sr_box, text="Refresh", command=self.on_refresh_visa)
        self.btn_sr_refresh.grid(row=0, column=3, sticky="e", padx=4)

        self.btn_sr_connect = ttk.Button(sr_box, text="Connect", command=self.on_sr_connect)
        self.btn_sr_connect.grid(row=1, column=1, sticky="ew", padx=4, pady=4)
        self.btn_sr_disconnect = ttk.Button(sr_box, text="Disconnect", command=self.on_sr_disconnect)
        self.btn_sr_disconnect.grid(row=1, column=2, sticky="ew", padx=4, pady=4)

        ttk.Label(sr_box, text="Sensitivity").grid(row=2, column=0, sticky="w")
        self.cmb_sens = ttk.Combobox(sr_box, values=[lab for lab, _ in SENS_LIST], state="readonly", width=12)
        self.cmb_sens.grid(row=2, column=1, sticky="w", padx=4)
        self.cmb_sens.current([c for _, c in SENS_LIST].index(self.var_sens.get()) if self.var_sens.get() in [c for _, c in SENS_LIST] else 0)
        self.cmb_sens.bind("<<ComboboxSelected>>", self._on_sens_sel)

        ttk.Label(sr_box, text="Time Constant").grid(row=3, column=0, sticky="w")
        self.cmb_tc = ttk.Combobox(sr_box, values=[lab for lab, _, _ in TC_LIST], state="readonly", width=12)
        self.cmb_tc.grid(row=3, column=1, sticky="w", padx=4)
        self.cmb_tc.current([c for _, c, _ in TC_LIST].index(self.var_tc.get()) if self.var_tc.get() in [c for _, c, _ in TC_LIST] else 9)
        self.cmb_tc.bind("<<ComboboxSelected>>", self._on_tc_sel)

        ttk.Label(sr_box, text="Slope").grid(row=4, column=0, sticky="w")
        self.cmb_slope = ttk.Combobox(sr_box, values=[lab for lab, _ in SLOPE_LIST], state="readonly", width=12)
        self.cmb_slope.grid(row=4, column=1, sticky="w", padx=4)
        self.cmb_slope.current([c for _, c in SLOPE_LIST].index(self.var_slope.get()) if self.var_slope.get() in [c for _, c in SLOPE_LIST] else 3)
        self.cmb_slope.bind("<<ComboboxSelected>>", self._on_slope_sel)

        ttk.Label(sr_box, text="Reserve").grid(row=5, column=0, sticky="w")
        self.cmb_res = ttk.Combobox(sr_box, values=[lab for lab, _ in RESERVE_LIST], state="readonly", width=12)
        self.cmb_res.grid(row=5, column=1, sticky="w", padx=4)
        self.cmb_res.current([c for _, c in RESERVE_LIST].index(self.var_reserve.get()) if self.var_reserve.get() in [c for _, c in RESERVE_LIST] else 1)
        self.cmb_res.bind("<<ComboboxSelected>>", self._on_res_sel)

        ttk.Label(sr_box, text="SYNC").grid(row=6, column=0, sticky="w")
        self.cmb_sync = ttk.Combobox(sr_box, values=[lab for lab, _ in SYNC_LIST], state="readonly", width=12)
        self.cmb_sync.grid(row=6, column=1, sticky="w", padx=4)
        self.cmb_sync.current([c for _, c in SYNC_LIST].index(self.var_sync.get()) if self.var_sync.get() in [c for _, c in SYNC_LIST] else 0)
        self.cmb_sync.bind("<<ComboboxSelected>>", self._on_sync_sel)

        self.btn_sr_apply = ttk.Button(sr_box, text="Apply", command=self.on_sr_apply)
        self.btn_sr_apply.grid(row=7, column=1, sticky="ew", padx=4, pady=6)

        # Right bottom: stage + run + log
        run_box = ttk.LabelFrame(root, text="Stage + Run")
        run_box.grid(row=2, column=1, sticky="nsew", padx=6, pady=6)
        run_box.columnconfigure(0, weight=1)
        run_box.columnconfigure(1, weight=1)

        stage_row = ttk.Frame(run_box)
        stage_row.grid(row=0, column=0, columnspan=2, sticky="ew", padx=6, pady=(6, 2))

        ttk.Label(stage_row, text="COM").grid(row=0, column=0, sticky="w")
        ttk.Entry(stage_row, textvariable=self.var_com, width=10).grid(row=0, column=1, sticky="w", padx=(4, 12))

        ttk.Label(stage_row, text="Speed (deg/s)").grid(row=0, column=2, sticky="w")
        ttk.Entry(stage_row, textvariable=self.var_stage_speed_deg_s, width=8).grid(row=0, column=3, sticky="w", padx=(4, 0))

        btn_row = ttk.Frame(run_box)
        btn_row.grid(row=1, column=0, columnspan=2, sticky="ew", padx=6, pady=(4, 6))
        for i in range(4):
            btn_row.columnconfigure(i, weight=1)

        self.btn_stage_connect = ttk.Button(btn_row, text="Connect", command=self.on_stage_connect)
        self.btn_stage_connect.grid(row=0, column=0, sticky="ew", padx=4)
        self.btn_stage_disconnect = ttk.Button(btn_row, text="Disconnect", command=self.on_stage_disconnect)
        self.btn_stage_disconnect.grid(row=0, column=1, sticky="ew", padx=4)
        self.btn_stage_ping = ttk.Button(btn_row, text="Ping", command=self.on_stage_ping)
        self.btn_stage_ping.grid(row=0, column=2, sticky="ew", padx=4)
        self.btn_stage_home = ttk.Button(btn_row, text="Home", command=self.on_stage_home)
        self.btn_stage_home.grid(row=0, column=3, sticky="ew", padx=4)

        self.btn_start = ttk.Button(run_box, text="Start Scan", command=self.on_start_scan)
        self.btn_start.grid(row=2, column=0, sticky="ew", padx=6, pady=(0, 6))

        self.btn_stop = ttk.Button(run_box, text="Stop", command=self.on_stop_scan)
        self.btn_stop.grid(row=2, column=1, sticky="ew", padx=6, pady=(0, 6))

        log_box = ttk.LabelFrame(root, text="Log")
        log_box.grid(row=3, column=0, columnspan=2, sticky="nsew", padx=6, pady=6)
        root.rowconfigure(3, weight=1)
        self.txt_log = tk.Text(log_box, height=10, wrap="word")
        self.txt_log.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)
        sb = ttk.Scrollbar(log_box, command=self.txt_log.yview)
        sb.pack(side=tk.RIGHT, fill=tk.Y)
        self.txt_log.configure(yscrollcommand=sb.set)


    def _build_plots_tab(self):
        root = self.tab_plots
        root.columnconfigure(0, weight=1)
        root.rowconfigure(1, weight=1)

        ctrl = ttk.Frame(root)
        ctrl.grid(row=0, column=0, sticky="ew", padx=6, pady=(6, 2))

        ttk.Checkbutton(
            ctrl, text="A", variable=self.var_plot_autoscale, command=self._on_plot_ctrl_changed
        ).pack(side=tk.LEFT, padx=(0, 10))

        ttk.Radiobutton(
            ctrl, text="X & Y", value="xy", variable=self.var_plot_mode, command=self._on_plot_ctrl_changed
        ).pack(side=tk.LEFT, padx=(0, 10))

        ttk.Radiobutton(
            ctrl, text="R & Theta", value="rt", variable=self.var_plot_mode, command=self._on_plot_ctrl_changed
        ).pack(side=tk.LEFT, padx=(0, 10))

        self.plot_frame = ttk.Frame(root)
        self.plot_frame.grid(row=1, column=0, sticky="nsew", padx=6, pady=6)

    def _init_plot(self):
        self.fig = Figure(figsize=(7.6, 4.4), dpi=100)
        self.axL = self.fig.add_subplot(121)
        self.axR = self.fig.add_subplot(122)

        for ax in (self.axL, self.axR):
            ax.set_xlabel("HWP angle (deg)")
            ax.grid(True, alpha=0.25)

        self._set_plot_labels(self.var_plot_mode.get())

        self.canvas = FigureCanvasTkAgg(self.fig, master=self.plot_frame)
        self.canvas.get_tk_widget().pack(fill=tk.BOTH, expand=True)

        self._max_traces = 1
        self._linesL: List = []
        self._linesR: List = []

        # Buffers (per trace)
        self._buf_ang: List[List[float]] = []
        self._buf_x: List[List[float]] = []
        self._buf_y: List[List[float]] = []
        self._buf_r: List[List[float]] = []
        self._buf_th: List[List[float]] = []

    def _set_plot_labels(self, mode: str):
        mode = (mode or "").strip().lower()
        if mode not in ("xy", "rt"):
            mode = "xy"

        self.axL.set_xlabel("HWP angle (deg)")
        self.axR.set_xlabel("HWP angle (deg)")

        if mode == "xy":
            self.axL.set_ylabel("X (mV)")
            self.axR.set_ylabel("Y (mV)")
        else:
            self.axL.set_ylabel("R (mV)")
            self.axR.set_ylabel("Theta (deg)")

    def _on_plot_ctrl_changed(self):
        # Called when radio/checkbox changes
        try:
            self._refresh_plot_from_buffers()
        except Exception:
            pass

    def _refresh_plot_from_buffers(self):
        mode = (self.var_plot_mode.get() or "xy").strip().lower()
        self._set_plot_labels(mode)

        # Update all traces
        for i in range(len(self._linesL)):
            self._update_trace_lines(i, redraw=False)

        if bool(self.var_plot_autoscale.get()):
            self.axL.relim(); self.axL.autoscale_view()
            self.axR.relim(); self.axR.autoscale_view()

        self.canvas.draw_idle()

    def _update_trace_lines(self, trace_i: int, *, redraw: bool = True):
        if not (0 <= trace_i < len(self._buf_ang)):
            return
        mode = (self.var_plot_mode.get() or "xy").strip().lower()
        ang = self._buf_ang[trace_i]

        if mode == "xy":
            yL = self._buf_x[trace_i]
            yR = self._buf_y[trace_i]
        else:
            yL = self._buf_r[trace_i]
            yR = self._buf_th[trace_i]

        if 0 <= trace_i < len(self._linesL):
            self._linesL[trace_i].set_data(ang, yL)
        if 0 <= trace_i < len(self._linesR):
            self._linesR[trace_i].set_data(ang, yR)

        if redraw:
            if bool(self.var_plot_autoscale.get()):
                self.axL.relim(); self.axL.autoscale_view()
                self.axR.relim(); self.axR.autoscale_view()
            self.canvas.draw_idle()

    # ---------------- Derived info ----------------

    def _parse_step_traces(self) -> Tuple[float, int]:
        try:
            step = float(self.var_step.get())
        except Exception:
            raise ValueError("Step must be a number.")
        try:
            ntr = int(self.var_traces.get())
        except Exception:
            raise ValueError("Traces must be an integer.")
        if step <= 0:
            raise ValueError("Step must be > 0.")
        if ntr <= 0:
            raise ValueError("Traces must be >= 1.")
        ratio = 360.0 / step
        n = float_close_to_int(ratio, tol=1e-9)
        if n is None:
            raise ValueError(f"Step must divide 360 exactly. 360/step = {ratio:.6g} is not integer.")
        return step, ntr

    def _update_derived(self):
        try:
            step, ntr = self._parse_step_traces()
            pts_per_trace = float_close_to_int(360.0 / step, tol=1e-9)
            if pts_per_trace is None or pts_per_trace <= 0:
                raise ValueError(f"Step must divide 360 exactly. 360/step = {360.0/step:.6g} is not integer.")
            pts_per_trace = int(pts_per_trace)

            total_points = pts_per_trace * ntr
            total_moves = max(0, total_points - 1)
            last_unwrapped = (total_points - 1) * step if total_points > 0 else 0.0

            # Stage resolution (fixed; vendor-provided)
            deg_res = 0.000625
            ratio = step / deg_res
            ratio_int = float_close_to_int(ratio, tol=1e-6)
            ratio_disp = str(int(ratio_int)) if (ratio_int is not None and ratio_int > 0) else f"{ratio:.6g} (NOT integer)"

            try:
                spd = float(self.var_stage_speed_deg_s.get())
            except Exception:
                spd = float("nan")

            msg = (
                f"Step divides 360: yes\n"
                f"Points/trace: {pts_per_trace}\n"
                f"Total points: {total_points}\n"
                f"Total moves (between points): {total_moves}\n"
                f"Last unwrapped angle: {last_unwrapped:.3f}°\n"
                f"Stage resolution: {deg_res:g}°\n"
                f"Step / resolution: {ratio_disp}\n"
                f"Stage speed: {spd:g}°/s\n"
            )
            if ratio_int is None:
                msg += "WARNING: Step is not compatible with the stage resolution (choose a step that is an integer multiple of 0.000625°).\n"
        except Exception as e:
            msg = f"Derived: {e}"
        self.lbl_derived.configure(text=msg)

    # ---------------- Logging ----------------

    def _log(self, s: str):
        line = f"{s}\n"
        try:
            self.txt_log.insert(tk.END, line)
            self.txt_log.see(tk.END)
        except Exception:
            pass
        # also print to console
        try:
            print(s)
        except Exception:
            pass
    def _log_from_worker(self, s: str):
        """Thread-safe log: workers enqueue, UI thread renders."""
        try:
            self._q.put(("log", s))
        except Exception:
            pass


    # ---------------- SR830 handlers ----------------

    def on_refresh_visa(self):
        res = self._sr.list_resources()
        self.cmb_sr.configure(values=res)
        self._log(f"Found {len(res)} VISA resources.")

    def on_sr_connect(self):
        try:
            rn = self.var_sr_res.get().strip()
            if not rn:
                raise ValueError("Select a VISA resource.")
            self._sr.connect(rn)
            self.var_sr_status.set(f"SR830: Connected ({rn})")
        except Exception as e:
            self._log(f"SR830 connect failed: {e}")
            messagebox.showerror("SR830", str(e))
            self.var_sr_status.set("SR830: Disconnected")

    def on_sr_disconnect(self):
        self._sr.disconnect()
        self.var_sr_status.set("SR830: Disconnected")

    def _on_sens_sel(self, _e=None):
        self.var_sens.set(SENS_LIST[self.cmb_sens.current()][1])

    def _on_tc_sel(self, _e=None):
        self.var_tc.set(TC_LIST[self.cmb_tc.current()][1])

    def _on_slope_sel(self, _e=None):
        self.var_slope.set(SLOPE_LIST[self.cmb_slope.current()][1])

    def _on_res_sel(self, _e=None):
        self.var_reserve.set(RESERVE_LIST[self.cmb_res.current()][1])

    def _on_sync_sel(self, _e=None):
        self.var_sync.set(SYNC_LIST[self.cmb_sync.current()][1])

    def on_sr_apply(self):
        try:
            self._sr.apply_settings(
                sens_code=int(self.var_sens.get()),
                tc_code=int(self.var_tc.get()),
                slope_code=int(self.var_slope.get()),
                reserve_code=int(self.var_reserve.get()),
                sync_code=int(self.var_sync.get()),
            )
        except Exception as e:
            self._log(f"Apply failed: {e}")
            messagebox.showerror("SR830 Apply", str(e))

    # ---------------- Stage handlers ----------------

    def _make_stage_settings(self) -> StageSettings:
        com = self.var_com.get().strip()
        if not com:
            raise ValueError("Stage COM port is empty.")

        # Fixed vendor calibration (degrees-only UI)
        deg_per_step = 0.000625
        try:
            speed_deg_s = float(self.var_stage_speed_deg_s.get())
        except Exception:
            raise ValueError("Stage speed must be a number (deg/s).")
        if speed_deg_s <= 0:
            raise ValueError("Stage speed must be > 0 (deg/s).")

        # Internal conversion; do not expose steps in the UI.
        speed_steps_s = int(round(speed_deg_s / deg_per_step))
        speed_steps_s = clamp_int(speed_steps_s, 15, 12800)

        return StageSettings(
            com_port=com,
            baudrate=19200,
            timeout_s=0.5,
            deg_per_step=deg_per_step,
            speed_steps_s=speed_steps_s,
            accel_byte=0,
            decel_byte=0,
            scan_dir_pos=True,    # +angle = CCW
            home_dir_pos=False,   # CW toward home limit
            home_max_steps=1_152_000,
        )

    def _update_stage_status(self):
        with self._stage_lock:
            stage = self._stage
        homed = "Yes" if (stage and stage.is_homed) else "No"
        if stage and stage.is_open:
            port = (getattr(stage, 'connected_port', None) or self.var_com.get().strip())
            self.var_stage_status.set(f"Stage: Connected ({port}) | Homed: {homed}")
        else:
            self.var_stage_status.set("Stage: Disconnected | Homed: No")

    def on_stage_connect(self):
        try:
            st = self._make_stage_settings()
            with self._stage_lock:
                self._stage_settings = st
                if self._stage is not None:
                    self._stage.disconnect()
                self._stage = SerialStageController(st, self._log_from_worker)
                self._stage.connect()
                # optional ping
                self._stage.ping()
            self._update_stage_status()
        except Exception as e:
            self._log(f"Stage connect failed: {e}")
            messagebox.showerror("Stage", str(e))
            with self._stage_lock:
                if self._stage:
                    try:
                        self._stage.disconnect()
                    except Exception:
                        pass
                    self._stage = None
            self._update_stage_status()

    def on_stage_disconnect(self):
        with self._stage_lock:
            if self._stage:
                self._stage.disconnect()
            self._stage = None
        self._update_stage_status()

    def on_stage_ping(self):
        try:
            with self._stage_lock:
                if not self._stage or not self._stage.is_open:
                    raise RuntimeError("Stage not connected.")
                self._stage.ping()
        except Exception as e:
            self._log(f"Stage ping failed: {e}")
            messagebox.showerror("Stage", str(e))
            with self._stage_lock:
                if self._stage:
                    self._stage.mark_unhomed()
            self._update_stage_status()
    def on_stage_home(self):
        # Home in a small worker to keep UI responsive.
        if self._scan_thread and self._scan_thread.is_alive():
            messagebox.showwarning("Busy", "Cannot Home while scan is running.")
            return

        # Snapshot StageSettings in the UI thread (Tk vars are not thread-safe).
        try:
            with self._stage_lock:
                if not self._stage or not self._stage.is_open:
                    raise RuntimeError("Stage not connected.")
            st = self._make_stage_settings()
            connected = getattr(self._stage, 'connected_port', None)
            if connected and connected.strip().upper() != st.com_port.strip().upper():
                raise RuntimeError(
                    f"Stage is connected on {connected}, but COM field shows {st.com_port}. "
                    "Disconnect + Connect to change the COM port."
                )
        except Exception as e:
            self._log(f"Home blocked: {e}")
            messagebox.showerror("Stage Home", str(e))
            return

        # Block Scan/Disconnect while homing.
        if self._home_thread and self._home_thread.is_alive():
            self._log("Home already running.")
            return

        self._stop_event.clear()
        self._lock_ui_stage_busy(True)
        t = threading.Thread(target=self._home_worker, args=(st,), daemon=True)
        self._home_thread = t
        t.start()

    def _home_worker(self, st: StageSettings):
        try:
            # Get a stable stage reference and avoid holding _stage_lock during long moves.
            with self._stage_lock:
                stage = self._stage
            if not stage or not stage.is_open:
                raise RuntimeError("Stage not connected.")

            # Update controller settings used by homing
            with self._stage_lock:
                stage.s = st
                stage.apply_timeouts()

            self._q.put(("log", "Home requested."))

            stage.apply_speed_profile(st.speed_steps_s, st.accel_byte, st.decel_byte)
            stage.home(st.accel_byte, st.decel_byte, stop_event=self._stop_event)

            self._q.put(("stage_status",))
        except Exception as e:
            if self._stop_event.is_set():
                self._q.put(("log", "Home stopped (Stop pressed)."))
            else:
                self._q.put(("log", f"Home failed: {e}"))
                self._q.put(("log", traceback.format_exc()))
            self._q.put(("stage_unhomed",))
            # Avoid Tk messagebox from worker thread; logs are sufficient.

        finally:
            # Always release UI locks even if homing fails or is stopped.
            try:
                self._q.put(("home_finish",))
            except Exception:
                pass

    # ---------------- Scan control ----------------

    def on_browse_outdir(self):
        p = filedialog.askdirectory(initialdir=self.var_out_dir.get() or str(Path.home()))
        if p:
            self.var_out_dir.set(p)


    def _lock_ui_stage_busy(self, busy: bool):
        """Disable stage + scan-start controls while the stage is homing."""
        state = "disabled" if busy else "normal"
        # If a scan is running, never re-enable controls from a late Home-finish event.
        if (not busy) and self._scan_thread and self._scan_thread.is_alive():
            return
        try:
            # Do not allow starting a scan while homing.
            self.btn_start.configure(state=("disabled" if busy else "normal"))
            # Keep Stop enabled (works for homing too).
            self.btn_stop.configure(state="normal")

            # Stage buttons
            for attr in ["btn_stage_connect", "btn_stage_disconnect", "btn_stage_ping", "btn_stage_home"]:
                b = getattr(self, attr, None)
                if b is not None:
                    b.configure(state=state)

            # Freeze key scan-plan fields to avoid changing parameters while stage is moving.
            for attr in ["ent_step", "ent_traces"]:
                w = getattr(self, attr, None)
                if w is not None:
                    w.configure(state=state)
        except Exception:
            pass

    def _lock_ui_running(self, running: bool):
        # disable inputs during scan (Stop stays enabled)
        state = "disabled" if running else "normal"
        try:
            self.btn_start.configure(state=("disabled" if running else "normal"))
            self.btn_stop.configure(state="normal")

            # SR830 comboboxes
            for w in [self.cmb_sr, self.cmb_sens, self.cmb_tc, self.cmb_slope, self.cmb_res, self.cmb_sync]:
                w.configure(state=("disabled" if running else "readonly"))

            # SR830 buttons (if present)
            for attr in ["btn_sr_refresh", "btn_sr_connect", "btn_sr_disconnect", "btn_sr_apply"]:
                b = getattr(self, attr, None)
                if b is not None:
                    b.configure(state=state)

            # Stage buttons (if present)
            for attr in ["btn_stage_connect", "btn_stage_disconnect", "btn_stage_ping", "btn_stage_home"]:
                b = getattr(self, attr, None)
                if b is not None:
                    b.configure(state=state)

            # Scan plan fields (if present)
            for attr in ["ent_sample", "ent_outdir", "ent_step", "ent_traces", "btn_browse_outdir"]:
                w = getattr(self, attr, None)
                if w is not None:
                    w.configure(state=state)

        except Exception:
            pass


    def on_start_scan(self):
        if self._scan_thread and self._scan_thread.is_alive():
            self._log("Scan already running.")
            return

        if self._home_thread and self._home_thread.is_alive():
            self._log("Start blocked: Stage is homing. Wait for Home to finish or press Stop.")
            messagebox.showwarning("Busy", "Stage is homing. Wait for Home to finish or press Stop.")
            return

        try:
            step, ntr = self._parse_step_traces()
            # stage + sr checks
            with self._stage_lock:
                if not self._stage or not self._stage.is_open:
                    raise RuntimeError("Stage not connected. Connect in the Console tab first.")
                st = self._make_stage_settings()
                connected = getattr(self._stage, 'connected_port', None)
                if connected and connected.strip().upper() != st.com_port.strip().upper():
                    raise RuntimeError(
                        f"Stage is connected on {connected}, but COM field shows {st.com_port}. "
                        "Disconnect + Connect to change the COM port."
                    )
                # update controller settings snapshot
                self._stage.s = st
                self._stage.apply_timeouts()

            if not self._sr.is_connected():
                raise RuntimeError("SR830 not connected.")

            # Apply SR830 settings once at start (safe)
            self._sr.apply_settings(
                sens_code=int(self.var_sens.get()),
                tc_code=int(self.var_tc.get()),
                slope_code=int(self.var_slope.get()),
                reserve_code=int(self.var_reserve.get()),
                sync_code=int(self.var_sync.get()),
            )

            out_base = Path(self.var_out_dir.get()).expanduser()
            if not out_base.exists():
                raise RuntimeError("Output base directory does not exist.")

            plan = self._snapshot_plan()
            # Sanity check: scan step must be an integer number of stage resolution units.
            raw = float(plan.step_deg) / float(plan.deg_per_step)
            nsteps = float_close_to_int(raw, tol=1e-6)
            if nsteps is None or nsteps <= 0:
                raise RuntimeError(
                    f"Step is not compatible with the stage resolution. Choose a step that is an integer multiple of the stage resolution."
                )
        except Exception as e:
            self._log(f"Start blocked: {e}")
            messagebox.showerror("Start Scan", str(e))
            return

        # prepare plot buffers
        self._prepare_plot_buffers(plan)

        # start thread
        self._stop_event.clear()
        self._lock_ui_running(True)
        self._scan_thread = threading.Thread(target=self._scan_worker, args=(plan,), daemon=True)
        self._scan_thread.start()

    def _snapshot_plan(self) -> ScanPlan:
        step, ntr = self._parse_step_traces()

        deg_per_step = 0.000625
        try:
            speed_deg_s = float(self.var_stage_speed_deg_s.get())
        except Exception:
            speed_deg_s = 8.0
        steps_per_sec = int(round(speed_deg_s / deg_per_step))
        steps_per_sec = clamp_int(steps_per_sec, 15, 12800)

        return ScanPlan(
            sample_name=safe_name(self.var_sample.get()),
            out_base_dir=Path(self.var_out_dir.get()).expanduser(),
            step_deg=float(step),
            n_traces=int(ntr),

            tc_code=int(self.var_tc.get()),
            settle_mult=float(self.var_settle_mult.get()),
            avg_count=int(self.var_avg_count.get()),
            avg_spacing_mult=float(self.var_avg_spacing_mult.get()),

            stage_com_port=self.var_com.get().strip(),
            stage_baudrate=19200,
            stage_timeout_s=0.5,

            deg_per_step=deg_per_step,
            steps_per_sec=steps_per_sec,
            accel_byte=0,
            decel_byte=0,
            scan_dir_pos=True,
            home_dir_pos=False,
            home_max_steps=1_152_000,
        )

    def _prepare_plot_buffers(self, plan: ScanPlan):
        pts_per_trace = float_close_to_int(360.0 / plan.step_deg, tol=1e-9)
        if pts_per_trace is None or pts_per_trace <= 0:
            raise ValueError(f"Step must divide 360 exactly. 360/step = {360.0/plan.step_deg:.6g} is not integer.")
        pts_per_trace = int(pts_per_trace)
        self._max_traces = plan.n_traces

        # reset axes
        self.axL.cla()
        self.axR.cla()
        for ax in (self.axL, self.axR):
            ax.set_xlabel("HWP angle (deg)")
            ax.grid(True, alpha=0.25)

        self._set_plot_labels(self.var_plot_mode.get())

        self._linesL = []
        self._linesR = []

        self._buf_ang = []
        self._buf_x = []
        self._buf_y = []
        self._buf_r = []
        self._buf_th = []

        for _i in range(plan.n_traces):
            (lnL,) = self.axL.plot([], [], marker="o", markersize=3, linewidth=1.2)
            (lnR,) = self.axR.plot([], [], marker="o", markersize=3, linewidth=1.2)
            self._linesL.append(lnL)
            self._linesR.append(lnR)

            self._buf_ang.append([])
            self._buf_x.append([])
            self._buf_y.append([])
            self._buf_r.append([])
            self._buf_th.append([])

        self.canvas.draw_idle()

    def on_stop_scan(self):
        self._stop_event.set()
        self._log("Stop requested. Will stop ASAP (after any in-flight read/move returns).")

        # Attempt immediate stage STOP without blocking the UI thread.
        threading.Thread(target=self._try_stage_stop_bg, daemon=True).start()
    def _try_stage_stop_bg(self):
        try:
            with self._stage_lock:
                st = self._stage
            if st and st.is_open:
                st.abort_motion(nonblocking=True)
        except Exception as e:
            try:
                self._q.put(("log", f"Stage STOP background failed: {e}"))
            except Exception:
                pass


    # ---------------- Scan worker ----------------

    def _read_snap_mean(self, avg_n: int, spacing_s: float) -> Tuple[float, float, float, float]:
        # Averages SNAP reads, stop-aware.
        xs, ys, rs, ths = [], [], [], []
        for i in range(avg_n):
            if self._stop_event.is_set():
                raise StopRequested()
            x, y, r, th = self._sr.snap()
            xs.append(x); ys.append(y); rs.append(r); ths.append(th)
            # spacing (cancelable)
            self._sleep_cancelable(spacing_s)
        n = max(1, len(xs))
        return (sum(xs)/n, sum(ys)/n, sum(rs)/n, sum(ths)/n)

    def _sleep_cancelable(self, seconds: float):
        t0 = time.time()
        while True:
            if self._stop_event.is_set():
                raise StopRequested()
            dt = time.time() - t0
            if dt >= seconds:
                return
            time.sleep(min(0.05, seconds - dt))

    def _scan_worker(self, plan: ScanPlan):
        """Background scan thread.
        IMPORTANT: This function must NEVER leave the UI locked, even on unexpected exceptions.
        """
        out_dir: Optional[Path] = None
        csv_path: Optional[Path] = None
        plot_path: Optional[Path] = None

        finish_sent = False

        def _send_finish(status: str, *, save_plot: bool = True):
            nonlocal finish_sent, plot_path
            if finish_sent:
                return
            finish_sent = True
            if save_plot and plot_path is not None:
                try:
                    self._q.put(("save_plot", str(plot_path)))
                except Exception:
                    pass
            try:
                self._q.put(("finish", status))
            except Exception:
                pass

        try:
            # Output paths (saved directly under OutputDir)
            out_dir = plan.out_base_dir
            ensure_dir(out_dir)

            csv_path = out_dir / f"{plan.sample_name}_angle_snap.csv"
            plot_path = out_dir / f"{plan.sample_name}_plots.png"

            # Derived scan geometry (robust even if UI validation missed something)
            pts_per_trace = float_close_to_int(360.0 / plan.step_deg, tol=1e-9)
            if pts_per_trace is None or pts_per_trace <= 0:
                raise ValueError(
                    f"Step must divide 360 exactly. 360/step = {360.0/plan.step_deg:.6g} is not integer."
                )
            pts_per_trace = int(pts_per_trace)
            total_points = pts_per_trace * plan.n_traces
            total_moves = max(0, total_points - 1)
            last_unwrapped = (total_points - 1) * plan.step_deg if total_points > 0 else 0.0

            # Timing model (ETA only)
            tc_s = tc_seconds(plan.tc_code)
            settle_s = max(0.0, plan.settle_mult * tc_s)
            spacing_s = max(0.0, plan.avg_spacing_mult * tc_s)
            avg_n = max(1, int(plan.avg_count))

            # Stage move conversion
            deg_per_step = float(plan.deg_per_step)
            raw_spp = float(plan.step_deg) / float(deg_per_step)
            spp_int = float_close_to_int(raw_spp, tol=1e-6)
            if spp_int is None or spp_int <= 0:
                raise StageProtocolError(
                    f"Step not compatible with stage resolution: step={plan.step_deg}°, resolution={deg_per_step:g}° (step/resolution={raw_spp:.6g} is not integer)."
                )
            steps_per_point = int(spp_int)
            speed = clamp_int(int(plan.steps_per_sec), 15, 12800)
            move_s_est = abs(steps_per_point) / float(speed) if speed > 0 else 0.0
            per_point_est = settle_s + avg_n * max(0.0, spacing_s)
            est_total = total_points * per_point_est + total_moves * move_s_est
            start_dt = datetime.now()
            est_finish = start_dt + timedelta_seconds(est_total)

            # Log run header (UI thread)
            self._q.put(("log", "Scan thread started (Serial MOVE)."))
            self._q.put(("log", f"OutputDir: {out_dir}"))
            self._q.put(("log", f"CSV: {csv_path} (will overwrite if it already exists)"))
            self._q.put(("log", f"Plot PNG: {plot_path} (saved at end; will overwrite if it already exists)"))

            step_ratio = plan.step_deg / deg_per_step
            self._q.put(("log", f"Plan: step={plan.step_deg}°, traces={plan.n_traces}, points/trace={pts_per_trace}, total points={total_points}, moves={total_moves}."))
            self._q.put(("log", f"Stage: resolution={deg_per_step:g}°, step/resolution={step_ratio:.6g}, speed={speed*deg_per_step:.3f}°/s."))
            self._q.put(("log", f"Lock-in TC: {tc_label(plan.tc_code)} ({tc_s:g}s); settle={plan.settle_mult}×TC; avg={avg_n} reads; spacing={plan.avg_spacing_mult}×TC."))
            self._q.put(("log", f"Last unwrapped angle: {last_unwrapped:.3f}°"))
            self._q.put(("log", f"Start (IST): {now_str_ist()}"))
            self._q.put(("log", f"Estimated finish (IST): {est_finish.strftime('%Y-%m-%d %H:%M:%S')} (ETA ~{format_eta(est_total)})"))
            self._q.put(("log", "NOTE: ETA is approximate. It does not affect acquisition timing."))

            # Stage setup + optional home (thread-safe snapshot; never read Tk vars from this thread)
            try:
                st = StageSettings(
                    com_port=plan.stage_com_port,
                    baudrate=plan.stage_baudrate,
                    timeout_s=plan.stage_timeout_s,
                    deg_per_step=plan.deg_per_step,
                    speed_steps_s=plan.steps_per_sec,
                    accel_byte=plan.accel_byte,
                    decel_byte=plan.decel_byte,
                    scan_dir_pos=plan.scan_dir_pos,
                    home_dir_pos=plan.home_dir_pos,
                    home_max_steps=plan.home_max_steps,
                )

                with self._stage_lock:
                    stage = self._stage
                if not stage or not stage.is_open:
                    raise RuntimeError("Stage disconnected before scan start.")

                # Apply controller settings and serial timeouts (fast, should not block long).
                with self._stage_lock:
                    stage.s = st
                    stage.apply_timeouts()

                stage.apply_speed_profile(st.speed_steps_s, st.accel_byte, st.decel_byte)

                if not stage.is_homed:
                    self._q.put(("log", "Stage not homed. Homing now..."))
                    stage.home(st.accel_byte, st.decel_byte, stop_event=self._stop_event)
                    self._q.put(("log", "Home complete. Starting scan."))
                    self._q.put(("stage_status",))
                else:
                    self._q.put(("log", "Stage already homed. Starting scan."))
            except StopRequested:
                self._q.put(("log", "Stopped before scan began (Stop pressed during homing)."))
                # Best-effort abort to make sure the controller exits STOP state cleanly.
                try:
                    with self._stage_lock:
                        stage = self._stage
                    if stage and stage.is_open:
                        stage.abort_motion(nonblocking=True)
                except Exception:
                    pass
                _send_finish("stopped", save_plot=False)
                return
            except Exception as e:
                # Any stage setup/home failure => mark unhomed (safe default) and abort.
                if self._stop_event.is_set():
                    self._q.put(("log", "Stopped before scan began (Stop pressed during stage setup/homing)."))
                else:
                    self._q.put(("log", f"ERROR during stage setup/home: {e}"))
                    self._q.put(("log", traceback.format_exc()))
                with self._stage_lock:
                    if self._stage:
                        self._stage.mark_unhomed()
                self._q.put(("stage_unhomed",))
                if self._stop_event.is_set():
                    _send_finish("stopped", save_plot=False)
                else:
                    _send_finish("error", save_plot=False)
                return

            # CSV stream
            try:
                with open(csv_path, "w", newline="") as f:
                    w = csv.writer(f)
                    w.writerow(["timestamp_ist", "trace", "k_total", "angle_wrapped_deg", "angle_unwrapped_deg", "X", "Y", "R", "Theta"])
                    fsync_file(f)

                    for k in range(total_points):
                        if self._stop_event.is_set():
                            raise StopRequested()

                        trace_i = k // pts_per_trace
                        j = k % pts_per_trace
                        ang_wrapped = (j * plan.step_deg) % 360.0
                        ang_unwrapped = k * plan.step_deg

                        # settle (stop-aware)
                        self._sleep_cancelable(settle_s)

                        # read SR830 (avg; stop-aware)
                        x, y, r, th = self._read_snap_mean(avg_n=avg_n, spacing_s=spacing_s)

                        w.writerow([
                            now_str_ist(),
                            trace_i + 1,
                            k,
                            f"{ang_wrapped:.6f}",
                            f"{ang_unwrapped:.6f}",
                            f"{x:.10g}",
                            f"{y:.10g}",
                            f"{r:.10g}",
                            f"{th:.10g}",
                        ])
                        fsync_file(f)

                        # update plot (UI thread)
                        self._q.put(("point", trace_i, ang_wrapped, x, y, r, th))

                        # move to next point (except after last point)
                        if k < total_points - 1:
                            if self._stop_event.is_set():
                                self._q.put(("log", "Stop pressed before move; no further moves will be issued."))
                                raise StopRequested()

                            # command move and wait completion
                            with self._stage_lock:
                                stage = self._stage
                            if not stage or not stage.is_open:
                                raise RuntimeError("Stage disconnected mid-run.")

                            code, _rem = stage.move_steps(
                                steps=steps_per_point,
                                direction_pos=plan.scan_dir_pos,
                                accel_byte=plan.accel_byte,
                                decel_byte=plan.decel_byte,
                                stop_event=self._stop_event,
                            )

                            # Treat stop/abort consistently
                            if self._stop_event.is_set() or code == 0:
                                raise StopRequested()

                            if code in (SerialStageController.CODE_LIMIT_1, SerialStageController.CODE_LIMIT_2):
                                self._q.put(("log", f"Stage limit hit during scan at point k={k}. Stopping."))
                                with self._stage_lock:
                                    if self._stage:
                                        self._stage.mark_unhomed()
                                self._q.put(("stage_unhomed",))
                                raise StopRequested()

                            if code != SerialStageController.CODE_DONE:
                                self._q.put(("log", f"WARNING: unexpected move completion code={code} at k={k} (continuing)."))

            except StopRequested:
                self._q.put(("log", "Stopped early. Partial data saved."))
                # Best-effort abort to make sure the controller exits STOP state cleanly.
                try:
                    with self._stage_lock:
                        stage = self._stage
                    if stage and stage.is_open:
                        stage.abort_motion(nonblocking=True)
                except Exception:
                    pass
                _send_finish("stopped", save_plot=True)
                return
            except Exception as e:
                self._q.put(("log", f"ERROR in scan: {e}"))
                self._q.put(("log", traceback.format_exc()))

                # Best-effort: stop the stage so it doesn't continue moving.
                try:
                    with self._stage_lock:
                        stage = self._stage
                    if stage and stage.is_open:
                        stage.abort_motion(nonblocking=True)
                except Exception:
                    pass

                # If this looks like a stage/protocol error, mark unhomed (safe default).
                if isinstance(e, StageProtocolError):
                    with self._stage_lock:
                        if self._stage:
                            self._stage.mark_unhomed()
                    self._q.put(("stage_unhomed",))

                _send_finish("error", save_plot=True)
                return

            # success
            self._q.put(("log", "Scan completed successfully."))
            _send_finish("ok", save_plot=True)

        except StopRequested:
            # Should be rare (most StopRequested handled above), but keep UI safe.
            self._q.put(("log", "Stopped."))
            _send_finish("stopped", save_plot=plot_path is not None)
        except Exception as e:
            # Catch-all: never leave the UI locked due to an uncaught exception.
            try:
                self._q.put(("log", f"FATAL: scan worker crashed: {e}"))
                self._q.put(("log", traceback.format_exc()))
            except Exception:
                pass

            # Best-effort stop stage
            try:
                with self._stage_lock:
                    stage = self._stage
                if stage and stage.is_open:
                    stage.abort_motion(nonblocking=True)
            except Exception:
                pass

            _send_finish("error", save_plot=plot_path is not None)


    def _poll_queue(self):
        try:
            while True:
                item = self._q.get_nowait()
                if not item:
                    continue
                kind = item[0]

                if kind == "log":
                    self._log(item[1])

                elif kind == "point":
                    _, trace_i, ang_wrapped, x, y, r, th = item
                    if 0 <= trace_i < len(self._buf_ang):
                        self._buf_ang[trace_i].append(float(ang_wrapped))
                        self._buf_x[trace_i].append(float(x))
                        self._buf_y[trace_i].append(float(y))
                        self._buf_r[trace_i].append(float(r))
                        self._buf_th[trace_i].append(float(th))
                        self._update_trace_lines(trace_i, redraw=True)

                elif kind == "save_plot":
                    _, path = item
                    try:
                        self.fig.savefig(path, dpi=200)
                        self._log(f"Saved plot: {path}")
                    except Exception as e:
                        self._log(f"Plot save failed: {e}")

                elif kind == "finish":
                    _, status = item
                    self._lock_ui_running(False)
                    self._update_stage_status()
                    self.var_sr_status.set(f"SR830: {'Connected' if self._sr.is_connected() else 'Disconnected'}")
                    if status == "ok":
                        pass


                elif kind == "home_finish":
                    # Homing done -> release stage-busy locks.
                    self._home_thread = None
                    self._lock_ui_stage_busy(False)
                    self._update_stage_status()
                elif kind == "stage_status":
                    self._update_stage_status()

                elif kind == "stage_unhomed":
                    with self._stage_lock:
                        if self._stage:
                            self._stage.mark_unhomed()
                    self._update_stage_status()

        except queue.Empty:
            pass
        finally:
            try:
                if self.winfo_exists():
                    self.after(100, self._poll_queue)
            except Exception:
                pass


    def on_close(self):
        # Stop scan and shutdown connections
        self._stop_event.set()
        try:
            if self._scan_thread and self._scan_thread.is_alive():
                self._log("Closing: Stop requested. Waiting briefly for scan thread...")
                try:
                    self._scan_thread.join(timeout=2.0)
                except Exception:
                    pass
            if self._home_thread and self._home_thread.is_alive():
                self._log("Closing: Stop requested. Waiting briefly for home thread...")
                try:
                    self._home_thread.join(timeout=2.0)
                except Exception:
                    pass
        except Exception:
            pass

        try:
            with self._stage_lock:
                if self._stage and self._stage.is_open:
                    self._stage.abort_motion(nonblocking=False)
                    self._stage.disconnect()
        except Exception:
            pass

        try:
            self._sr.disconnect()
        except Exception:
            pass

        self.destroy()


# helpers for ETA
def timedelta_seconds(seconds: float):
    from datetime import timedelta
    return timedelta(seconds=float(max(0.0, seconds)))

def format_eta(seconds: float) -> str:
    seconds = max(0, int(round(seconds)))
    m, s = divmod(seconds, 60)
    h, m = divmod(m, 60)
    if h:
        return f"{h}:{m:02d}:{s:02d}"
    return f"{m}:{s:02d}"


def main():
    app = SHGAngleScanGUI()
    app.mainloop()


if __name__ == "__main__":
    main()