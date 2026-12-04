# CartMate — Stage E: Controlled 1.0 Metre Motor Distance Validation Plan

> **Status:** PROCEDURE READY — **DO NOT EXECUTE PHYSICAL MOTOR MOVEMENT UNTIL AUTHORIZED AT CHECKPOINT**
> **Architecture Facts (Verified From Code & Hardware):**
> - [arduino_controller.ino](file:///home/ruvi/cartmate/hardware/arduino_controller/arduino_controller.ino) has **zero wheel encoder hardware or ISR support** (`ENCODER_TPR = 1920` in `config.py` is unused).
> - Motor PWM is fixed in firmware (`BASE_SPEED = 180`, `REVERSE_SPEED = 160`, `TURN_FAST_SPEED = 190`, `TURN_SLOW_SPEED = 90`, `INVERT_LEFT_MOTOR = false`, `INVERT_RIGHT_MOTOR = true`).
> - Firmware safety interlocks: `SAFETY_TIMEOUT_MS = 1500` (1.5 s auto-stop watchdog), `allSensorsMeasured()` startup gate, `PROXIMITY_STOP_THRESHOLD_CM = 20.0` across all 4 front-mounted ultrasonic sensors (`F`, `B`, `L`, `R`), and `emergencyStopActive` latch.
> - Confirmed chassis geometry: `WHEEL_RADIUS = 0.04 m`, `TRACK_WIDTH = 0.311 m`.
> - **Control Mode:** Motor actuation itself is **open-loop fixed-PWM** refreshed by the Raspberry Pi; closed-loop distance feedback relies on `LidarOdometryTracker` (`ScanMatcher2D` point-to-line ICP). Therefore, open-loop timed commands **must not** be claimed as precision encoder distance control.

---

## 1. Prerequisites Before Any Stage E Test

1. **Stage B (Phase 2.7 Stationary LiDAR Validation):** Must be complete and PASS (`P27-009`–`P27-038`).
2. **Physical Setup:**
   - **Phase E.1 (Steps 1–5 — Lifted Wheel-Off-Ground Checks):** Cart securely supported on rigid blocks with rear drive wheels completely off the floor (`>= 3 cm` clearance), stable under manual push test.
   - **Phase E.2 (Steps 6–12 — On-Floor 1.0 m Displacement Trial):** Straight indoor corridor/floor with `>= 3.0 m` clear forward path and `>= 1.0 m` lateral clearance; calibrated steel tape measure (`1 mm` graduation) and masking tape + fine marker to mark the rear drive-axle ground projection (`x = 0.000 m` start line and `x = 1.000 m` reference line).
   - Operator positioned with immediate access to **Terminal `SPACE` (Emergency Stop)** and the **common ON/OFF power switch**.

---

## 2. Step-by-Step Validation Sequence

### Step E-01 — Passive Serial Protocol & Ultrasonic/IMU Readiness Check (No Motion)
- **Safety Class:** `PASSIVE HARDWARE CHECK` (Cart lifted, wheels off ground)
- **Objective:** Connect `ArduinoBridge` to `/dev/serial/by-id/usb-FIREPHX_USB_SER_FX2348N-if00` (`/dev/ttyACM0`), wait `2.5 s` for Arduino boot + 4-channel ultrasonic initialization, query `GET_SENSOR_STATUS` and `get_ultrasonic_distances()`, and confirm `allSensorsMeasured()` (`F,B,L,R` all `!= 0` and `is_fresh == True`).
- **PASS Criteria:** `ACK:SENSOR_STATUS,F:...,B:...,L:...,R:...` with all states in `{1, 2}` (`VALID` or `NO_ECHO`), `us_data["is_fresh"] is True`, zero wheel rotation.

### Step E-02 — Stop (`STOP` / `REACHED`) & Emergency-Stop Latch Verification (No Motion)
- **Safety Class:** `PASSIVE HARDWARE CHECK` (Cart lifted, wheels off ground)
- **Objective:** Send `STOP` → verify `ACK:STOP`. Send `EMERGENCY_STOP` → verify `ACK:EMERGENCY_STOP_ACTIVE` and confirm a subsequent `MOVE_FORWARD` is rejected by both Pi (`ERROR:EMERGENCY_STOP_LOCKED`) and Arduino (`ERROR:EMERGENCY_STOP_ACTIVE`) with zero wheel motion. Send `RESET_EMERGENCY_STOP` → verify `ACK:EMERGENCY_STOP_RESET`.
- **PASS Criteria:** 100% deterministic ACK/ERROR responses; zero motor movement while E-stop is latched.

### Step E-03 — Lifted Single-Wheel & Dual-Wheel Direction Mapping + Watchdog Verification
- **Safety Class:** `ACTIVE PHYSICAL MOTOR TEST (LIFTED — WHEELS OFF GROUND)`
- **Objective:**
  1. Send `TEST_LEFT` (`1`) → verify left rear wheel rotates **forward** for `1.5 s` and auto-stops (`ACK: LEFT_MOTOR_TEST_COMPLETED`).
  2. Send `TEST_RIGHT` (`2`) → verify right rear wheel rotates **forward** (`INVERT_RIGHT_MOTOR = true` verified) for `1.5 s` and auto-stops (`ACK: RIGHT_MOTOR_TEST_COMPLETED`).
  3. Send a single `MOVE_FORWARD` without refresh → verify both wheels spin forward and the **Arduino 1.5 s hardware watchdog** automatically stops both motors at `1500 ms` (`SAFETY: COMMAND_TIMEOUT_MOTORS_STOPPED`).
  4. Send `MOVE_FORWARD` followed after `0.5 s` by `STOP` → verify immediate stop (`ACK:STOP`).
- **PASS Criteria:** Both wheels rotate in the true forward (+X) direction; 1.5 s watchdog auto-stop and explicit `STOP` halt both wheels cleanly.

### Step E-04 — Controlled On-Floor 1.0 m Forward Distance Validation (3 Repeatability Runs)
- **Safety Class:** `ACTIVE PHYSICAL MOTOR TEST (ON FLOOR)`
- **Control Mechanism Under Test:** Closed-loop `LidarOdometryTracker` (`ScanMatcher2D` ICP displacement tracking) driving `MOVE_FORWARD` at `10 Hz` until estimated `x >= 1.000 m` (or safety cutoff `max_duration_s = 8.0 s` / front obstacle `<= 0.20 m`), then immediately commanding `STOP` (`ACK:STOP`).
- **Procedure (Repeat 3 times: Run 1, Run 2, Run 3):**
  1. Align rear drive-axle centerline exactly over the `0.000 m` tape mark at heading `0.0°` along the tape measure.
  2. Start RPLiDAR A1 (`/dev/ttyUSB0`) and Arduino (`/dev/ttyACM0`), confirm `lidar_ready` and `us_ready`, reset `LidarOdometryTracker(0.0, 0.0, 0.0)`.
  3. Execute the 1.0 m forward step controller (`target_distance_m = 1.000`), recording at every `100 ms` tick: monotonic timestamp, `cmd`, `ack`, LiDAR odometry `(x, y, theta)`, `min_front_cm`, and LiDAR `min_dist_m`.
  4. Upon `STOP` at target reach, wait `1.0 s` for full mechanical settle, then independently measure with the steel tape measure:
     - **`D_measured_m`**: actual physical longitudinal distance from `0.000 m` start mark to rear drive-axle centerline (`mm` resolution).
     - **`Y_drift_m`**: actual lateral deviation from the centerline (`+` left, `-` right).
     - **`D_odom_m`**: final `LidarOdometryTracker` reported `x` displacement.
     - **`T_elapsed_s`**: elapsed motion time from first `ACK: EXECUTING_MOVE_FORWARD` to `ACK:STOP`.

---

## 3. Recording & Error Calculation Table (Stage E Evidence Template)

For each run $i \in \{1, 2, 3\}$, compute:
- **Physical Absolute Distance Error:** $E_{\text{abs}, i} = D_{\text{measured}, i} - 1.000\text{ m}$
- **Physical Percentage Error:** $E_{\%, i} = \frac{|D_{\text{measured}, i} - 1.000|}{1.000} \times 100\%$
- **Odometry vs Physical Error:** $E_{\text{odom}, i} = D_{\text{odom}, i} - D_{\text{measured}, i}$
- **Repeatability:** Mean $\mu(D_{\text{measured}})$, sample standard deviation $\sigma(D_{\text{measured}})$, and max-min spread across Runs 1–3.

| Run | Requested (m) | Odometry Reported $D_{\text{odom}}$ (m) | Physically Measured $D_{\text{measured}}$ (m) | Lateral Drift $Y_{\text{drift}}$ (m) | Elapsed Time $T$ (s) | Physical Abs Error $E_{\text{abs}}$ (m) | Physical % Error $E_{\%}$ (%) | Odom-vs-Physical Error $E_{\text{odom}}$ (m) | Stop ACK Verified? |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|:---:|
| **1** | `1.000` | _TBD_ | _TBD_ | _TBD_ | _TBD_ | _TBD_ | _TBD_ | _TBD_ | _TBD_ |
| **2** | `1.000` | _TBD_ | _TBD_ | _TBD_ | _TBD_ | _TBD_ | _TBD_ | _TBD_ | _TBD_ |
| **3** | `1.000` | _TBD_ | _TBD_ | _TBD_ | _TBD_ | _TBD_ | _TBD_ | _TBD_ | _TBD_ |
| **Mean / Spread** | `1.000` | _TBD_ | _TBD_ | _TBD_ | _TBD_ | _TBD_ | _TBD_ | _TBD_ | — |
