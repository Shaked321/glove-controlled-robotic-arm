"""
File: glove_io.py
Project: Robotic Arm + Smart Glove
Authors: Shaked Ganah and Shahar Kanias

Description:
    Serial helper for the smart glove stream.

    Responsibilities:
    - open and monitor the glove serial port
    - read and validate binary packets
    - keep the latest good packet in shared state
    - report glove health to the GUI and processing code

Notes:
    - A background reader thread keeps the stream current.
    - Health is based on how old the last valid packet is.
    - The reader uses only the selected COM port.
"""

from __future__ import annotations

import time
import struct
import threading
from typing import Optional, Dict, Any, List

import serial
from serial.tools import list_ports

from config import (
    GLOVE_BAUD,
    GLOVE_PORT,
    GLOVE_PACKET_START_BYTE,
    GLOVE_PACKET_SIZE_BYTES,
)


# ==============================
# Module shared state
# ==============================

_glove_serial: Optional[serial.Serial] = None
_glove_port_name: Optional[str] = None

_latest_glove_packet: Optional[Dict[str, Any]] = None
_latest_glove_packet_ts: float = 0.0

_latest_packet_lock = threading.Lock()

_reader_thread: Optional[threading.Thread] = None
_stop_reader_flag: bool = False

_last_status_print_ts: float = 0.0


# ==============================
# Timing parameters
# ==============================

GLOVE_PACKET_FRESH_MS = 200
GLOVE_DISCONNECT_MS = 1000


# ==============================
# Low-level packet reading
# ==============================

def _read_one_packet_from(ser: serial.Serial) -> Optional[Dict[str, Any]]:
    """
    Read a single glove packet from the serial stream.

    Packet format:
        [start byte][payload][xor checksum]

    Returns:
        Parsed packet dictionary if the packet is valid.
        None if no full valid packet was received.
    """
    while True:
        raw = ser.read(1)
        if not raw:
            return None
        if raw[0] == GLOVE_PACKET_START_BYTE:
            break

    rest = ser.read(GLOVE_PACKET_SIZE_BYTES - 1)
    if len(rest) != (GLOVE_PACKET_SIZE_BYTES - 1):
        return None

    payload_bytes = rest[:-1]
    recv_checksum = rest[-1]

    checksum = 0
    for byte in payload_bytes:
        checksum ^= byte

    if checksum != recv_checksum:
        return None

    unpacked = struct.unpack("<B3H9h", payload_bytes)

    counter = unpacked[0]
    flex1, flex2, flex3 = unpacked[1:4]
    ax, ay, az, gx, gy, gz, mx, my, mz = unpacked[4:]

    return {
        "counter": counter,
        "flex": (flex1, flex2, flex3),
        "accel_raw": (ax, ay, az),
        "gyro_raw": (gx, gy, gz),
        "mag_raw": (mx, my, mz),
    }


# ==============================
# Port selection helpers
# ==============================

def _list_candidate_ports() -> List[str]:
    """
    Return serial ports sorted by how likely they are to be the glove port.
    """
    ports = list(list_ports.comports())
    if not ports:
        return []

    scored: list[tuple[int, str]] = []

    for port_info in ports:
        dev = port_info.device
        desc = (port_info.description or "").lower()

        score = 0

        if dev.upper() == str(GLOVE_PORT).upper():
            score += 1000

        if "serial over bluetooth" in desc:
            score += 80
        if "bluetooth" in desc:
            score += 60
        if "hc-06" in desc or "hc06" in desc:
            score += 90

        scored.append((score, dev))

    scored.sort(reverse=True, key=lambda x: x[0])
    return [dev for score, dev in scored]


def _try_open_and_detect(port: str, baud: int, detect_time_s: float = 1.2) -> Optional[serial.Serial]:
    """
    Try to open the selected port and verify that valid glove packets arrive.

    Returns:
        Open serial object if detection succeeds.
        None otherwise.
    """
    try:
        ser = serial.Serial(port, baud, timeout=0.05)
    except Exception:
        return None

    try:
        ser.reset_input_buffer()
        end_time = time.time() + detect_time_s

        while time.time() < end_time:
            pkt = _read_one_packet_from(ser)
            if pkt is not None:
                return ser

    except Exception:
        pass

    try:
        ser.close()
    except Exception:
        pass

    return None


def _connect_glove_blocking() -> None:
    """
    Blocking connection loop for the glove.

    The function tries only the currently selected COM port until a valid
    glove stream is detected or the reader is asked to stop.
    """
    global _glove_serial, _glove_port_name, _last_status_print_ts

    selected_port = str(GLOVE_PORT).strip()

    while not _stop_reader_flag:
        if not selected_port:
            now = time.time()
            if now - _last_status_print_ts > 2.5:
                _last_status_print_ts = now
                print("[WARN] GLOVE_PORT is empty.")
            time.sleep(0.4)
            continue

        if _stop_reader_flag:
            return

        ser = _try_open_and_detect(selected_port, GLOVE_BAUD)

        if ser is not None:
            _glove_serial = ser
            _glove_port_name = selected_port
            print(f"[INFO] Glove connected on {selected_port}")
            return

        now = time.time()
        if now - _last_status_print_ts > 2.5:
            _last_status_print_ts = now
            print(f"[WARN] Glove not detected on selected port {selected_port}")

        time.sleep(0.4)


# ==============================
# Reader thread
# ==============================

def _reader_loop() -> None:
    """
    Background reader loop for the glove serial stream.

    The loop keeps the latest valid packet in shared state.
    If the stream is lost or invalid for too long, the connection is cleared.
    """
    global _latest_glove_packet
    global _latest_glove_packet_ts
    global _glove_serial
    global _glove_port_name

    print("[GLV] reader started")

    no_valid_packet_timeout_s = 1.0
    last_valid_packet_ts = 0.0

    while not _stop_reader_flag:
        if _glove_serial is None or not getattr(_glove_serial, "is_open", False):
            _glove_serial = None
            _glove_port_name = None

            with _latest_packet_lock:
                _latest_glove_packet = None
                _latest_glove_packet_ts = 0.0

            _connect_glove_blocking()
            last_valid_packet_ts = time.time()

            time.sleep(0.05)
            continue

        try:
            pkt = _read_one_packet_from(_glove_serial)

            if pkt is not None:
                with _latest_packet_lock:
                    _latest_glove_packet = pkt
                    _latest_glove_packet_ts = time.time()

                last_valid_packet_ts = time.time()

            if (time.time() - last_valid_packet_ts) > no_valid_packet_timeout_s:
                print("[WARN] Glove stream timeout -> disconnected")

                try:
                    _glove_serial.close()
                except Exception:
                    pass

                _glove_serial = None
                _glove_port_name = None

                with _latest_packet_lock:
                    _latest_glove_packet = None
                    _latest_glove_packet_ts = 0.0

                time.sleep(0.05)
                continue

        except Exception:
            print("[WARN] Glove reader exception -> disconnected")

            try:
                if _glove_serial:
                    _glove_serial.close()
            except Exception:
                pass

            _glove_serial = None
            _glove_port_name = None

            with _latest_packet_lock:
                _latest_glove_packet = None
                _latest_glove_packet_ts = 0.0

            time.sleep(0.05)
            continue

        time.sleep(0.001)

    try:
        if _glove_serial and _glove_serial.is_open:
            _glove_serial.close()
    except Exception:
        pass

    _glove_serial = None
    _glove_port_name = None

    print("[GLV] reader stopped")


# ==============================
# Public API
# ==============================

def init_glove_serial_auto() -> None:
    """
    Reset glove serial state before starting a new connection attempt.
    """
    global _glove_serial, _glove_port_name
    global _latest_glove_packet, _latest_glove_packet_ts

    _glove_serial = None
    _glove_port_name = None

    with _latest_packet_lock:
        _latest_glove_packet = None
        _latest_glove_packet_ts = 0.0


def start_glove_reader() -> None:
    """
    Start the glove reader thread if it is not already running.
    """
    global _reader_thread, _stop_reader_flag

    if _reader_thread is not None and _reader_thread.is_alive():
        return

    _stop_reader_flag = False

    _reader_thread = threading.Thread(
        target=_reader_loop,
        name="GloveSerialReader",
        daemon=True,
    )
    _reader_thread.start()


def stop_glove_reader() -> None:
    """
    Stop the glove reader thread and clear the current glove connection state.
    """
    global _stop_reader_flag
    global _reader_thread
    global _glove_serial, _glove_port_name
    global _latest_glove_packet, _latest_glove_packet_ts

    _stop_reader_flag = True

    try:
        if _glove_serial and getattr(_glove_serial, "is_open", False):
            _glove_serial.close()
    except Exception:
        pass

    try:
        if _reader_thread is not None and _reader_thread.is_alive():
            _reader_thread.join(timeout=0.3)
    except Exception:
        pass

    _glove_serial = None
    _glove_port_name = None

    with _latest_packet_lock:
        _latest_glove_packet = None
        _latest_glove_packet_ts = 0.0


def get_latest_packet_now() -> Optional[Dict[str, Any]]:
    """
    Return a copy of the latest valid glove packet.
    """
    with _latest_packet_lock:
        if _latest_glove_packet is None:
            return None
        return dict(_latest_glove_packet)


def get_packet_age_ms() -> Optional[float]:
    """
    Return the age of the latest valid glove packet in milliseconds.
    """
    with _latest_packet_lock:
        if _latest_glove_packet_ts == 0:
            return None

        return (time.time() - _latest_glove_packet_ts) * 1000.0


def is_stream_fresh() -> bool:
    """
    Return True if the latest glove packet is considered fresh.
    """
    age = get_packet_age_ms()
    if age is None:
        return False
    return age < GLOVE_PACKET_FRESH_MS


def is_glove_connected() -> bool:
    """
    Return True if the glove is considered connected.
    """
    age = get_packet_age_ms()
    if age is None:
        return False
    return age < GLOVE_DISCONNECT_MS


def get_glove_health() -> Dict[str, Any]:
    """
    Return a small glove health summary for the GUI and control logic.
    """
    age = get_packet_age_ms()

    with _latest_packet_lock:
        has_packet = _latest_glove_packet is not None

    return {
        "connected": is_glove_connected(),
        "fresh": is_stream_fresh(),
        "age_ms": age,
        "port": _glove_port_name,
        "has_packet": has_packet,
    }
