"""
CartMate System Configuration Module
Centralized parameters for physical robot geometry, serial protocols,
safety thresholds, and sensor configurations.
"""

import math
import os

# ==========================================
# 1. HARDWARE & SERIAL CONFIGURATION (Ruvindu)
# ==========================================
# USB Serial Port connecting Raspberry Pi 5 to Arduino Uno
SERIAL_PORT = os.getenv("CARTMATE_SERIAL_PORT", "/dev/ttyACM0")
SERIAL_BAUDRATE = 115200
SERIAL_TIMEOUT_SEC = 1.0

# ==========================================
# 2. PHYSICAL ROBOT GEOMETRY (Cart Dynamics)
# ==========================================
# All linear measurements in METERS
WHEEL_RADIUS = 0.04        # 4.0 cm drive-wheel radius — physically measured 2026-11-22
TRACK_WIDTH = 0.311        # 31.1 cm center-to-center track width between left and right rear drive wheels — physically measured 2026-11-22
ENCODER_TPR = 1920         # Ticks Per Revolution (Encoder CPR * Gearbox Ratio)

# Chassis Body Dimensions & Offsets (All measurements in METERS)
CART_WIDTH = 0.310         # 31.0 cm approximate outside width
FRONT_OVERHANG = 0.310     # 31.0 cm approximate front overhang from rear axle centerline
REAR_OVERHANG = 0.080      # 8.0 cm approximate rear overhang from rear axle centerline
LIDAR_X_OFFSET = 0.240     # +24.0 cm approximate forward offset from rear axle centerline
LIDAR_Y_OFFSET = 0.000     # 0.0 cm estimated lateral offset from cart longitudinal centerline

# RPLiDAR A1M8-R6 Scan Mode Configuration (verified 2026-11-25 on fw 1.29,
# logs/lidar_mode_diagnostic_20261125_092905):
# - 'boost': Mode 2, descriptor 0x84 (132-byte ultra-capsule, ~7.87 kHz, 676.9 pos pts/rev)
# - 'normal': Mode 0, descriptor 0x81 (legacy 5-byte standard, ~1.97 kHz)
LIDAR_SCAN_TYPE = os.getenv("CARTMATE_LIDAR_SCAN_TYPE", "boost").strip().lower()
# Provisional Boost (0x84) -> Standard (0x81) constant bearing alignment offset (degrees),
# measured at -6.5 deg (3.75 mm median wall alignment across 334 0.5-deg bins).
# PROVISIONAL ONLY: aligns Boost mode to the existing Standard coordinate convention;
# does NOT replace physical boresight calibration (CAL-01 through CAL-05).
LIDAR_BOOST_ANGLE_OFFSET_DEG = -6.5
# Physical SLAMTEC RPLiDAR A1M8 turret rotates CLOCKWISE when viewed from above
# (+90 deg raw = right -Y, 270 deg raw = left +Y). Convert raw hardware stream
# angles via `(360.0 - angle) % 360.0` so downstream CCW math (+90 deg = left +Y,
# +theta = left turn) matches physical left/right cart rotation (verified ORD_0127).
LIDAR_CLOCKWISE_ANGLES = os.getenv("CARTMATE_LIDAR_CLOCKWISE", "1").strip().lower() in (
    "1",
    "true",
    "yes",
)

# Speed limits for physical safety
MAX_LINEAR_VELOCITY = 0.8   # Maximum target linear speed (m/s)
MAX_ANGULAR_VELOCITY = 1.5  # Maximum target rotation speed (rad/s)

# ==========================================
# 3. SAFETY THRESHOLDS & SMART OBSTACLE RECOVERY
# ==========================================
ULTRASONIC_STOP_DIST_CM = 7.0    # Reflexive proximity stop threshold (matches Arduino firmware 7cm)
ULTRASONIC_SLOW_DIST_CM = 35.0   # Slow down threshold
COMMAND_TIMEOUT_SEC = 0.5        # Stop motors if no new command received within 500ms

# 3-Zone Ultrasonic + LiDAR Hybrid Obstacle Recovery
ULTRASONIC_AVOIDANCE_ENABLED = True          # Zone 2: Early turn-bypass using virtual obstacle memory
ULTRASONIC_AVOID_DIST_CM = 24.0              # Center-front (F, L) trigger (avoids stamping virtual walls at 25-32cm that block curved turns; LiDAR already avoids early at 72cm)
ULTRASONIC_CORNER_AVOID_DIST_CM = 15.0       # Outer-corner (B, R) trigger (ignores distant side walls)
ULTRASONIC_REVERSE_ESCAPE_ENABLED = True     # Zone 3: Controlled reverse escape when <= 7cm
ULTRASONIC_REVERSE_CLEAR_CM = 20.0           # Reverse until front ultrasonic clears >= 20cm
ULTRASONIC_MAX_REVERSE_M = 0.50              # Legacy/single-burst reverse cap (50cm)
ULTRASONIC_VIRTUAL_OBSTACLE_TTL_SEC = 3.0    # Short-term world-frame obstacle memory (clears quickly after passing)
AUTO_RESUME_ON_TOTAL_TRAP = True             # Safe pause & auto-resume instead of permanent fault when 4-way trapped
ENABLE_REVERSE_NAVIGATION = True             # Allow <=50cm LiDAR-validated reverse escape when walls/obstacles block turns
GENTLE_DRIFT_STEERING_ENABLED = True         # Pulse-modulated gentle drift correction (prevents over-cutting into side walls)
RUNTIME_STRAIGHT_MAX_COVERAGE_GAP_DEG = 18.0  # Prevents ORD_0190 startup STOP/GO motor stutter on 10.4-16.6 deg single-frame dark-surface/rod shadows; >18 deg still blocks
RUNTIME_TURN_MAX_COVERAGE_GAP_DEG = 18.0     # Accommodates ~11.8-17 deg vertical support-rod / single-frame shadow on turns/reverse; >18 deg still blocks
FILTER_CHASSIS_SELF_RETURN_PINS = True       # Excludes narrow in-footprint chassis bracket hits (~3 deg) from blocking rear/turn coverage

# M-Line / Parallel Lane-Shift Corridor Overtake (prevents ORD_0143 >90-180 deg wandering)
CORRIDOR_BYPASS_ENABLED = True               # Anchor bypass maneuvers to start->goal M-Line and return to path
CORRIDOR_LANE_OFFSET_M = 0.30                # Compact parallel overtake lane offset from M-Line (meters)
CORRIDOR_MAX_OFFSET_M = 0.55                 # Maximum lateral excursion allowed from M-Line (meters)
CORRIDOR_MAX_HEADING_DEG = 40.0              # Gentle heading limit relative to M-Line (compact side-step)
CORRIDOR_AVOID_COMMIT_SEC = 0.80             # Commit lock preventing TURN_RIGHT <-> TURN_LEFT flip-flop
RUNTIME_TURNING_RADIUS_M = 0.45              # Matches physical PWM 190/90 differential turn radius (~0.435m)
RUNTIME_TURN_ARC_LENGTH_M = 0.30             # Proactive turn lookahead arc (~38 deg; prevents cutting into beside chairs; tight gaps use verified 0.16m fallback!)
RUNTIME_STRAIGHT_LOOKAHEAD_M = 0.62          # Proactive straight lookahead (~0.96m ahead of rear axle; gives room to curve around obstacles BEFORE getting nose-to-nose!)
RUNTIME_COVERAGE_MARGIN_M = 0.035            # 3.5cm physical safety buffer on all 4 sides (7cm total width margin) for passable chair/aisle gaps
RUNTIME_NORMAL_REVERSE_MIN_M = 0.50          # Normal emergency reverse clearance minimum (50cm)
RUNTIME_NORMAL_REVERSE_MAX_M = 1.00          # Normal obstacle reverse target ceiling (50cm - 100cm)
RUNTIME_HARD_MAX_REVERSE_M = 2.00            # Absolute hard maximum reverse per escape (2m; never 10m!)

# Global LiDAR + Ultrasonic Occupancy-Grid A* Path Planner
GLOBAL_PATH_PLANNER_ENABLED = True           # Pre-motion LiDAR scan -> A* shortest path -> live replanning
GLOBAL_INITIAL_PLAN_MIN_SCANS = 2            # Collect 2 fresh 360-deg LiDAR scans before starting motors (~0.25s crisp launch)
GLOBAL_INITIAL_PLAN_TIMEOUT_S = 1.8          # Maximum wait for initial LiDAR map before planning
GLOBAL_PURE_PURSUIT_LOOKAHEAD_M = 0.44       # Crisp Pure-Pursuit carrot lookahead for prompt M-Line return
GLOBAL_REPLAN_INTERVAL_S = 1.2               # Periodic refinement as LiDAR sees deeper into the aisle
GLOBAL_OFF_PATH_REPLAN_M = 0.22              # Immediate replan after ultrasonic/reverse off-path displacement

# ==========================================
# 4. MQTT & BACKEND COMMUNICATION
# ==========================================
MQTT_BROKER_HOST = os.getenv("MQTT_HOST", "10.195.31.54")
MQTT_BROKER_PORT = int(os.getenv("MQTT_PORT", 1883))
MQTT_CLIENT_ID = "cartmate_pi5_core"

# Topics
TOPIC_NAVIGATION_TARGET = os.getenv("MQTT_TOPIC_TARGET", "cartmate/navigation/target")
TOPIC_TASK_ASSIGN = "cartmate/cart_01/task/assign"
TOPIC_TELEMETRY = "cartmate/cart_01/telemetry"
TOPIC_EMERGENCY = "cartmate/cart_01/emergency"

# ==========================================
# 5. I2C SENSOR CONFIGURATION
# ==========================================
IMU_I2C_BUS = 1
IMU_I2C_ADDRESS = 0x68    # Standard address for MPU6050 (0x28 for BNO055)

# ==========================================
# 6. SHADOW EVALUATION MODE (OPT-IN, NON-ACTUATING)
# ==========================================
# Disabled by default. Set CARTMATE_SHADOW_MODE=1 (or "true"/"yes") to opt in.
# Shadow evaluation is strictly observational and never authorizes movement.
SHADOW_MODE_ENABLED = os.getenv("CARTMATE_SHADOW_MODE", "0").strip().lower() in (
    "1",
    "true",
    "yes",
)
SHADOW_LOG_PATH = os.getenv("CARTMATE_SHADOW_LOG_PATH", "").strip() or None


def _parse_shadow_interval_sec(raw_value: str, default: float = 1.0) -> float:
    if isinstance(raw_value, bool):
        return default
    try:
        val = float(raw_value)
        return val if (math.isfinite(val) and val >= 1.0) else default
    except (TypeError, ValueError):
        return default


SHADOW_MIN_INTERVAL_SEC = _parse_shadow_interval_sec(
    os.getenv("CARTMATE_SHADOW_MIN_INTERVAL_SEC", "1.0"),
    default=1.0,
)
