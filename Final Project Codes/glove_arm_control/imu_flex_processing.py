"""
File: imu_flex_processing.py
Project: Robotic Arm + Smart Glove
Authors: Shaked Ganah and Shahar Kanias

Description:
    Processing and calibration logic for glove packets.
    This module turns raw flex and IMU values into stable control commands.

Included Features:
    - Gyro bias calibration
    - Yaw (magnetometer) calibration: RIGHT / CENTER / LEFT
    - Flex calibration for 3 flex sensors (STRAIGHT / RELAXED / CLOSED)
    - Steady detection using gyro magnitude (debounced)
    - Flex hysteresis classification (prevents jitter)
    - IMU-to-command mapping (base yaw + pitch/roll gestures)

Compatibility:
    - Keeps the earlier PC-side API shape so older code can still call it.
"""

from __future__ import annotations

import math
import time
from typing import Dict, Any, Tuple, List

from config import (
    ACC_SCALE_G_PER_LSB,
    GYRO_SCALE_DPS_PER_LSB,
    MAG_SCALE_GAUSS_PER_LSB,
    GYRO_STEADY_THRESHOLD_DPS,
    STEADY_SAMPLES_REQUIRED,
    FLEX_ACTIVE_RATIO,
    BASE_DEADZONE_RATIO,
)

from glove_io import get_latest_packet_now


# ==============================
# Helpers
# ==============================

def round_to_half(value: float) -> float:
    """Round to nearest 0.5 steps (used to stabilize accel-based gesture detection)."""
    return round(value * 2.0) / 2.0


def normalize3(x: float, y: float, z: float) -> Tuple[float, float, float]:
    """Normalize a 3D vector. Returns (0,0,0) if the norm is extremely small."""
    n = math.sqrt(x * x + y * y + z * z)
    if n < 1e-6:
        return 0.0, 0.0, 0.0
    return x / n, y / n, z / n


def normalize_angle(angle_rad: float) -> float:
    """Wrap angle to [-pi, pi] using atan2(sin, cos)."""
    return math.atan2(math.sin(angle_rad), math.cos(angle_rad))


def _wait_packet(timeout: float = 2.0):
    """
    Wait for a glove packet up to timeout seconds.
    Returns packet dict or None on timeout.
    """
    end_time = time.time() + timeout
    while time.time() < end_time:
        pkt = get_latest_packet_now()
        if pkt is not None:
            return pkt
        time.sleep(0.01)
    return None


# ==============================
# Steady Filter (Gyro Debounce)
# ==============================

class SteadyFilter:
    """
    Debounced "steady hand" detector.

    Logic:
        - raw steady if gyro magnitude < threshold
        - require min_samples consecutive identical raw readings
          before committing state (debounce)
    """

    def __init__(
        self,
        threshold_dps: float = GYRO_STEADY_THRESHOLD_DPS,
        min_samples: int = STEADY_SAMPLES_REQUIRED,
    ):
        self.threshold_dps = threshold_dps
        self.min_samples = min_samples

        self._counter = 0
        self._last_raw = False
        self.state = False

    def update(self, gyro_mag_dps: float) -> bool:
        raw = gyro_mag_dps < self.threshold_dps

        if raw == self._last_raw:
            self._counter += 1
        else:
            self._counter = 1
            self._last_raw = raw

        if self._counter >= self.min_samples:
            self.state = raw

        return self.state


# ==============================
# Gyro Calibration
# ==============================

def calibrate_gyro(samples: int = 200):
    """
    Estimate gyro bias (deg/s) while the glove is stationary.

    Returns:
        (bias_gx, bias_gy, bias_gz) in deg/s
    """
    print("\n=== GYRO CALIBRATION ===")
    print("Place the glove on the table and do not move it...")
    time.sleep(1.0)

    sum_x = 0.0
    sum_y = 0.0
    sum_z = 0.0
    count = 0

    while count < samples:
        pkt = _wait_packet(2.0)
        if not pkt:
            continue

        gx, gy, gz = pkt["gyro_raw"]
        sum_x += gx
        sum_y += gy
        sum_z += gz
        count += 1

    bias = (
        (sum_x / count) * GYRO_SCALE_DPS_PER_LSB,
        (sum_y / count) * GYRO_SCALE_DPS_PER_LSB,
        (sum_z / count) * GYRO_SCALE_DPS_PER_LSB,
    )

    print(f"Done. Gyro bias: gx={bias[0]:.3f}, gy={bias[1]:.3f}, gz={bias[2]:.3f}")
    return bias


# ==============================
# Yaw Calibration (Magnetometer)
# ==============================

def calibrate_yaw():
    """
    Collect average magnetometer vectors for RIGHT / CENTER / LEFT pointing directions.

    Returns:
        dict with keys: 'right', 'center', 'left' -> (mx, my, mz) in gauss
    """
    print("\n=== YAW CALIBRATION ===")
    print("Keep the hand flat (palm down) during this procedure.\n")

    def _avg_mag_vector(label: str):
        input(f"Point your hand to {label} and press Enter...\n")

        sum_x = 0.0
        sum_y = 0.0
        sum_z = 0.0
        count = 0
        samples = 50

        print(f"  Collecting {samples} magnetometer samples for {label}...")

        while count < samples:
            pkt = _wait_packet(2.0)
            if not pkt:
                continue

            mx, my, mz = pkt["mag_raw"]
            sum_x += mx
            sum_y += my
            sum_z += mz
            count += 1

        mx_avg = (sum_x / count) * MAG_SCALE_GAUSS_PER_LSB
        my_avg = (sum_y / count) * MAG_SCALE_GAUSS_PER_LSB
        mz_avg = (sum_z / count) * MAG_SCALE_GAUSS_PER_LSB

        print(f"    {label} avg: mx={mx_avg:.4f}, my={my_avg:.4f}, mz={mz_avg:.4f}")
        return (mx_avg, my_avg, mz_avg)

    calib = {
        "right": _avg_mag_vector("RIGHT"),
        "center": _avg_mag_vector("CENTER"),
        "left": _avg_mag_vector("LEFT"),
    }

    print("=== YAW CALIBRATION COMPLETE ===\n")
    return calib


# ==============================
# Flex Calibration
# ==============================

def calibrate_flex():
    """
    Calibrate 3 flex sensors using 3 poses:
        STRAIGHT / RELAXED / CLOSED

    Returns:
        List[dict] of length 3 (one per finger):
            {
              "dir": +1 or -1,   # direction from open->closed in ADC units
              "open": float,
              "mid": float,
              "closed": float
            }
    """
    print("\n=== FLEX CALIBRATION ===")
    print("We will calibrate 3 flex sensors together.")
    print("Poses:")
    print("  1) STRAIGHT  - fingers fully straight")
    print("  2) RELAXED   - middle position")
    print("  3) CLOSED    - fully bent / fist\n")

    def _avg_pose(label: str):
        input(f"Hold ALL fingers in pose: {label} and press Enter...\n")
        samples = 60
        print(f"  Collecting {samples} samples for {label}...")

        sums = [0.0, 0.0, 0.0]
        count = 0

        while count < samples:
            pkt = _wait_packet(2.0)
            if not pkt:
                continue

            f1, f2, f3 = pkt["flex"]
            sums[0] += f1
            sums[1] += f2
            sums[2] += f3
            count += 1

        avg_vals = [v / count for v in sums]
        print(f"  {label} avg: F1={avg_vals[0]:.1f}, F2={avg_vals[1]:.1f}, F3={avg_vals[2]:.1f}")
        return avg_vals

    straight = _avg_pose("STRAIGHT")
    relaxed = _avg_pose("RELAXED")
    closed = _avg_pose("CLOSED")

    per_finger_calib: List[Dict[str, float]] = []
    print("\n--- Per-finger calibration ---")

    for i in range(3):
        open_v = straight[i]
        mid_v = relaxed[i]
        closed_v = closed[i]

        direction = 1 if closed_v > open_v else -1

        per_finger_calib.append({
            "dir": direction,
            "open": open_v,
            "mid": mid_v,
            "closed": closed_v,
        })

        print(
            f"Finger {i + 1}: "
            f"dir={direction}, open={open_v:.1f}, mid={mid_v:.1f}, closed={closed_v:.1f}"
        )

    print("\n=== FLEX CALIBRATION COMPLETE ===\n")
    return per_finger_calib


# ==============================
# Flex Hysteresis (Anti-Jitter)
# ==============================

class FlexHysteresis:
    """
    Classifies a single finger flex sensor into:
        +1 (open), 0 (neutral), -1 (closed)

    Uses:
        - active band near extremes (FLEX_ACTIVE_RATIO)
        - hysteresis band to prevent jitter around thresholds
    """

    def __init__(self, calib: Dict[str, float]):
        self.calib = calib
        self.state = 0  # +1 open, 0 neutral, -1 closed

    def update(self, raw_value: float) -> int:
        span = abs(self.calib["closed"] - self.calib["open"])
        active_band = FLEX_ACTIVE_RATIO * span
        hysteresis_band = 0.15 * span

        direction = self.calib["dir"]

        if direction > 0:
            open_thr = self.calib["open"] + active_band
            close_thr = self.calib["closed"] - active_band
        else:
            open_thr = self.calib["open"] - active_band
            close_thr = self.calib["closed"] + active_band

        if self.state == 0:
            if (raw_value <= open_thr and direction > 0) or (raw_value >= open_thr and direction < 0):
                self.state = +1
            elif (raw_value >= close_thr and direction > 0) or (raw_value <= close_thr and direction < 0):
                self.state = -1

        elif self.state == +1:
            if (raw_value > open_thr + hysteresis_band and direction > 0) or (
                raw_value < open_thr - hysteresis_band and direction < 0
            ):
                self.state = 0

        elif self.state == -1:
            if (raw_value < close_thr - hysteresis_band and direction > 0) or (
                raw_value > close_thr + hysteresis_band and direction < 0
            ):
                self.state = 0

        return self.state


# Internal singletons
_flex_classifiers = None
_flex_calib_signature = None


def classify_flex(raw_flex_values, flex_calibration):
    """
    API-compatible flex classification using hysteresis.

    Args:
        raw_flex_values: iterable of length 3 (raw ADC values)
        flex_calibration: output of calibrate_flex()

    Returns:
        tuple(int,int,int) with values in {-1,0,+1}
    """
    global _flex_classifiers, _flex_calib_signature

    calib_signature = tuple(
        (c["dir"], c["open"], c["mid"], c["closed"])
        for c in flex_calibration
    )

    if _flex_classifiers is None or _flex_calib_signature != calib_signature:
        _flex_classifiers = [FlexHysteresis(c) for c in flex_calibration]
        _flex_calib_signature = calib_signature

    return tuple(
        _flex_classifiers[i].update(raw_flex_values[i])
        for i in range(3)
    )


# ==============================
# IMU -> Commands
# ==============================

def imu_to_commands(packet, gyro_bias, yaw_calib, steady):
    """
    Convert a decoded glove packet into discrete control commands.

    Returns dict:
        {
          "base": -1/0/+1,
          "pitch": -1/0/+1,
          "roll": -1/0/+1,
          "gyro_mag": float,
          "is_steady": bool,
          "az_norm": float,
          "az_norm_round": float,
          "ax_norm_round": float,
          "ay_norm_round": float,
        }
    """
    gx_raw, gy_raw, gz_raw = packet["gyro_raw"]

    gx = gx_raw * GYRO_SCALE_DPS_PER_LSB - gyro_bias[0]
    gy = gy_raw * GYRO_SCALE_DPS_PER_LSB - gyro_bias[1]
    gz = gz_raw * GYRO_SCALE_DPS_PER_LSB - gyro_bias[2]

    gyro_mag_dps = math.sqrt(gx * gx + gy * gy + gz * gz)
    is_steady = steady.update(gyro_mag_dps)

    ax_raw, ay_raw, az_raw = packet["accel_raw"]

    ax, ay, az = normalize3(
        ax_raw * ACC_SCALE_G_PER_LSB,
        ay_raw * ACC_SCALE_G_PER_LSB,
        az_raw * ACC_SCALE_G_PER_LSB,
    )

    axr = round_to_half(ax)
    ayr = round_to_half(ay)
    azr = round_to_half(az)

    is_base_pose = (abs(axr) <= 0.5 and abs(ayr) <= 0.5 and azr <= -0.5)

    mx_raw, my_raw, _mz_raw = packet["mag_raw"]
    mx = mx_raw * MAG_SCALE_GAUSS_PER_LSB
    my = my_raw * MAG_SCALE_GAUSS_PER_LSB

    current_yaw = math.atan2(my, mx)

    yaw_right = math.atan2(yaw_calib["right"][1], yaw_calib["right"][0])
    yaw_center = math.atan2(yaw_calib["center"][1], yaw_calib["center"][0])
    yaw_left = math.atan2(yaw_calib["left"][1], yaw_calib["left"][0])

    yaw_cur_rel = normalize_angle(current_yaw - yaw_center)
    yaw_right_rel = normalize_angle(yaw_right - yaw_center)
    yaw_left_rel = normalize_angle(yaw_left - yaw_center)

    base = 0
    pitch = 0
    roll = 0

    if is_steady:
        if is_base_pose:
            if yaw_right_rel * yaw_left_rel < 0:
                yaw_span = abs(yaw_right_rel - yaw_left_rel)
                dead_zone = BASE_DEADZONE_RATIO * yaw_span

                if yaw_cur_rel >= dead_zone / 2.0:
                    base = +1
                elif yaw_cur_rel <= -dead_zone / 2.0:
                    base = -1
                else:
                    base = 0

        if axr == 1 and ayr == 0:
            pitch = +1
        elif axr == -1 and ayr == 0:
            pitch = -1

        if ayr == 1 and axr == 0:
            roll = +1
        elif ayr == -1 and axr == 0:
            roll = -1

    return {
        "base": base,
        "pitch": pitch,
        "roll": roll,
        "gyro_mag": gyro_mag_dps,
        "is_steady": is_steady,
        "az_norm": az,
        "az_norm_round": azr,
        "ax_norm_round": axr,
        "ay_norm_round": ayr,
    }
