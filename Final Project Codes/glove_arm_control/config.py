"""
File: config.py
Project: Robotic Arm + Smart Glove
Authors: Shaked Ganah and Shahar Kanias

Description:
    Shared constants for the PC application.
    This file keeps ports, packet settings, sensor scales, and tuning values
    in one place so the GUI, serial helpers, and processing code stay aligned.

Notes:
    - This file should stay simple and contain no runtime logic.
    - Packet-related values must match the glove Arduino firmware.
"""

# ==============================
# Serial Ports
# ==============================

# Glove connection (HC-06 Bluetooth module -> PC COM port)
GLOVE_PORT: str = "COM7"
GLOVE_BAUD: int = 115200

# Arm connection (Arduino Mega -> USB Serial COM port)
ARM_PORT: str = "COM3"
ARM_BAUD: int = 115200


# ==============================
# Glove Packet Format
# ==============================

# Start marker byte for every glove packet
GLOVE_PACKET_START_BYTE: int = 0xAA

# Total packet size in bytes:
# 1(start) + 1(counter) + 3*2(flex) + 9*2(IMU) + 1(checksum) = 27
GLOVE_PACKET_SIZE_BYTES: int = 27


# ==============================
# IMU Conversion Scales
# ==============================

# These must match the sensor configuration on the glove Arduino firmware.

ACC_SCALE_G_PER_LSB: float = 0.000061
GYRO_SCALE_DPS_PER_LSB: float = 0.00875
MAG_SCALE_GAUSS_PER_LSB: float = 0.00014


# ==============================
# Glove "Steady" Detection
# ==============================

# If total gyro magnitude is below this threshold (deg/s),
# the glove is treated as "steady".
GYRO_STEADY_THRESHOLD_DPS: float = 8.0

# Number of consecutive steady samples required
# to confirm steady state.
STEADY_SAMPLES_REQUIRED: int = 5


# ==============================
# Flex Classification
# ==============================

# Ratio near each extreme considered "active"
# Example: 0.05 => ~5% near min and ~5% near max are treated as active zones.
FLEX_ACTIVE_RATIO: float = 0.05


# ==============================
# Base Yaw Dead-Zone
# ==============================

# Fraction of yaw span in the center where base does NOT move
# Example: 0.35 => ~35% center stop zone
BASE_DEADZONE_RATIO: float = 0.35


# ==============================
# Debug Flags (PC Side)
# ==============================

# If True, print runtime state every N loops
DEBUG_RUNTIME: bool = False

# If True, print every command we send to the arm
ARM_DEBUG_WRITES: bool = False


# ==============================
# Diagnostics Thresholds
# ==============================

# If writing to the arm takes more than this value (ms), warn in logs
SLOW_WRITE_WARN_MS: float = 50.0

# If the control loop stalls more than this value (ms) between iterations,
# warn in logs
LOOP_STALL_WARN_MS: float = 1000.0
