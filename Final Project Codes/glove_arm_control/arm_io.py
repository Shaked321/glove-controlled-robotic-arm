"""
File: arm_io.py
Project: Robotic Arm + Smart Glove
Authors: Shaked Ganah and Shahar Kanias

Description:
    Serial helper for the robotic arm controller.

    Responsibilities:
    - open and close the USB serial link
    - read @CUR feedback lines from the arm firmware
    - report connection health for the GUI
    - send START, PARK, STOP, and DIR commands

Notes:
    - ArmLink owns the background reader thread.
    - Health is based on the age of the last valid status line.
    - Commands are sent as simple ASCII lines to match the firmware.
"""

from __future__ import annotations

import time
import threading
from dataclasses import dataclass
from typing import Optional, Union

import serial
from serial.tools import list_ports

from config import ARM_PORT, ARM_BAUD, ARM_DEBUG_WRITES, SLOW_WRITE_WARN_MS


# ==============================
# Health thresholds
# ==============================

ARM_STATUS_FRESH_MS = 1200
ARM_DISCONNECT_MS = 2500


# ==============================
# Data classes
# ==============================

@dataclass
class ArmLastCommand:
    """Small record of the most recent command written to the arm."""
    ts: float = 0.0
    cmd_str: str = "<0,0,0,0,0,0>"
    write_dt_ms: Optional[float] = None


@dataclass
class ArmStatus:
    """Latest parsed status snapshot from an @CUR line."""
    ts: float = 0.0
    pitch: int = 0
    roll: int = 0
    j1: int = 0
    j2: int = 0
    grip: int = 0
    base: int = 0
    state: int = 0
    raw_line: str = ""


_last_command = ArmLastCommand()


# ==============================
# Port detection
# ==============================

def _auto_detect_arm_port() -> str:
    """
    Try to find the arm COM port by looking for common USB-serial identifiers.
    """
    candidates: list[str] = []

    for port_info in list_ports.comports():
        desc = (port_info.description or "").lower()
        manu = (port_info.manufacturer or "").lower()
        hwid = (port_info.hwid or "").lower()

        if (
            "arduino" in desc
            or "mega" in desc
            or "ch340" in desc
            or "cp210" in desc
            or "ftdi" in desc
            or "usb-serial" in desc
            or "usb serial" in desc
            or "wch" in manu
            or "silicon labs" in manu
            or "ftdi" in manu
            or "arduino" in manu
            or "vid:pid=2341" in hwid
            or "vid:pid=2a03" in hwid
            or "vid:pid=1a86" in hwid
            or "vid:pid=10c4" in hwid
        ):
            candidates.append(port_info.device)

    if len(candidates) == 1:
        return candidates[0]

    if len(candidates) > 1:
        return candidates[0]

    raise RuntimeError("ARM auto-detect failed: no suitable COM port was found.")


def _resolve_arm_port() -> str:
    """
    Return the configured port unless it is AUTO.
    In AUTO mode, try to detect the arm port automatically.
    """
    port = (ARM_PORT or "").strip()

    if port and port.upper() != "AUTO":
        return port

    return _auto_detect_arm_port()


# ==============================
# Arm link object
# ==============================

class ArmLink:
    """
    Wrapper around the serial object used by the robotic arm.

    The link owns a reader thread that keeps the latest valid arm status.
    """

    def __init__(self, ser: serial.Serial):
        self.ser = ser
        self._status: ArmStatus = ArmStatus()
        self._lock = threading.Lock()
        self._stop_evt = threading.Event()

        self._thread = threading.Thread(
            target=self._reader_loop,
            name="ArmSerialReader",
            daemon=True,
        )
        self._thread.start()

    def close(self) -> None:
        """
        Stop the reader thread and close the serial port.
        """
        self._stop_evt.set()

        try:
            if self.ser and self.ser.is_open:
                self.ser.close()
        except Exception:
            pass

        try:
            if self._thread.is_alive():
                self._thread.join(timeout=0.3)
        except Exception:
            pass

    def get_status(self) -> ArmStatus:
        """
        Return a copy of the last parsed arm status.
        """
        with self._lock:
            return ArmStatus(**self._status.__dict__)

    def last_status_age_ms(self) -> float:
        """
        Return the age of the latest valid status packet in milliseconds.
        """
        st = self.get_status()

        if st.ts <= 0:
            return float("inf")

        return (time.time() - st.ts) * 1000.0

    def is_stream_fresh(self) -> bool:
        return self.last_status_age_ms() < ARM_STATUS_FRESH_MS

    def is_arm_connected(self) -> bool:
        return self.last_status_age_ms() < ARM_DISCONNECT_MS

    def get_arm_health(self) -> dict:
        """
        Return a small health summary used by the GUI.
        """
        age = self.last_status_age_ms()
        st = self.get_status()

        return {
            "connected": age < ARM_DISCONNECT_MS,
            "fresh": age < ARM_STATUS_FRESH_MS,
            "age_ms": age,
            "state": st.state,
            "has_status": st.ts > 0,
        }

    def _reader_loop(self) -> None:
        """
        Background reader loop.

        It listens for lines from the controller and updates the internal status
        whenever a valid @CUR line is received.
        """
        while not self._stop_evt.is_set():
            try:
                line = self.ser.readline()

                if not line:
                    time.sleep(0.005)
                    continue

                try:
                    text = line.decode("ascii", errors="ignore").strip()
                except Exception:
                    continue

                if text.startswith("@CUR"):
                    parsed = _parse_cur_line(text)
                    if parsed is not None:
                        with self._lock:
                            self._status = parsed

            except Exception:
                with self._lock:
                    self._status = ArmStatus()
                time.sleep(0.05)


def _parse_cur_line(line: str) -> Optional[ArmStatus]:
    """
    Parse an incoming @CUR line from the arm controller.

    Expected format:
        @CUR,pitch,roll,j1,j2,grip,base,state
    """
    try:
        parts = line.split(",")

        if len(parts) < 8:
            return None

        values = [int(x) for x in parts[1:8]]

        return ArmStatus(
            ts=time.time(),
            pitch=values[0],
            roll=values[1],
            j1=values[2],
            j2=values[3],
            grip=values[4],
            base=values[5],
            state=values[6],
            raw_line=line,
        )

    except Exception:
        return None


# ==============================
# Open / close helpers
# ==============================

def open_arm_serial() -> ArmLink:
    """
    Open the arm serial port and return an ArmLink instance.
    """
    port = _resolve_arm_port()

    try:
        ser = serial.Serial(
            port=port,
            baudrate=ARM_BAUD,
            timeout=0.05,
            write_timeout=0.05,
        )
    except Exception as error:
        raise RuntimeError(
            f"Failed to open arm port {port} @ {ARM_BAUD}. Details: {error}"
        )

    try:
        ser.reset_input_buffer()
        ser.reset_output_buffer()
    except Exception:
        pass

    time.sleep(1.0)
    return ArmLink(ser)


def close_arm_serial(arm_link: Union["ArmLink", serial.Serial, None]) -> None:
    """
    Close an ArmLink or raw serial object.
    """
    if arm_link is None:
        return

    try:
        if isinstance(arm_link, ArmLink):
            arm_link.close()
        else:
            if arm_link.is_open:
                arm_link.close()
    except Exception:
        pass


# ==============================
# Helper functions
# ==============================

def _sign3(value: int) -> int:
    """
    Clamp any integer value into -1 / 0 / +1.
    """
    return 1 if value > 0 else -1 if value < 0 else 0


def get_last_arm_command() -> ArmLastCommand:
    """
    Return the most recent arm command metadata.
    """
    return _last_command


# ==============================
# Write helpers
# ==============================

def _write_line(arm: Union[ArmLink, serial.Serial], line: str):
    """
    Write a command line to the arm serial interface.
    """
    ser = arm.ser if isinstance(arm, ArmLink) else arm

    if ser is None or not getattr(ser, "is_open", False):
        raise RuntimeError("ARM serial is not open.")

    t0 = time.perf_counter()

    try:
        ser.write(line.encode("ascii"))

    except serial.SerialTimeoutException as error:
        if ARM_DEBUG_WRITES:
            print(f"[ARM] write timeout: {line.strip()}")
        raise RuntimeError(f"ARM write timeout: {line.strip()}") from error

    except Exception as error:
        if ARM_DEBUG_WRITES:
            print(f"[ARM] write error: {error}")
        raise RuntimeError(f"ARM write failed: {error}") from error

    t1 = time.perf_counter()
    write_dt_ms = (t1 - t0) * 1000.0

    _last_command.ts = time.time()
    _last_command.cmd_str = line.strip()
    _last_command.write_dt_ms = write_dt_ms

    if ARM_DEBUG_WRITES:
        if write_dt_ms > SLOW_WRITE_WARN_MS:
            print(f"[ARM] slow write: {write_dt_ms:.1f} ms")
        print(f"[ARM] cmd={line.strip()} | dt={write_dt_ms:.1f} ms")

    return write_dt_ms


# ==============================
# Arm commands
# ==============================

def send_dir(arm, base, pitch, roll, j1, j2, grip):
    """
    Send a DIR command to the arm.

    Each value is normalized to -1 / 0 / +1 before sending.
    """
    b = _sign3(int(base))
    p = _sign3(int(pitch))
    r = _sign3(int(roll))
    a1 = _sign3(int(j1))
    a2 = _sign3(int(j2))
    g = _sign3(int(grip))

    return _write_line(arm, f"<{b},{p},{r},{a1},{a2},{g}>\n")


def send_start(arm):
    """Send START to the arm."""
    return _write_line(arm, "<START>\n")


def send_park(arm):
    """Send PARK to the arm."""
    return _write_line(arm, "<PARK>\n")


def send_stop(arm):
    """
    Send STOP twice with a short gap for better reliability.
    """
    dt = _write_line(arm, "<STOP>\n")
    time.sleep(0.03)
    _write_line(arm, "<STOP>\n")
    return dt


# ==============================
# Legacy wrappers
# ==============================

def send_to_arm_v2(arm_serial, base, pitch, roll, f1, f2, f3):
    return send_dir(arm_serial, base, pitch, roll, f1, f2, f3)


def send_stop_v2(arm_serial):
    try:
        send_stop(arm_serial)
    except Exception:
        pass


def send_to_arm(arm_serial, base_cmd, pitch_cmd, roll_cmd, flex_state):
    f1, f2, f3 = flex_state

    return send_to_arm_v2(
        arm_serial,
        base_cmd,
        pitch_cmd,
        roll_cmd,
        f1,
        f2,
        f3,
    )
