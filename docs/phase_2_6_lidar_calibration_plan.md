# CartMate — Phase 2.6 Stationary Physical LiDAR Calibration Plan

> **Status:** PREPARATION ONLY — **NO physical calibration tests have been executed or passed.**
> **Safety Mode:** Strictly **STATIONARY**. Do **NOT** move the cart, enable autonomous navigation, run `teleop_test.py`, or power motor drivers during any procedure below.

---

## 1. Mandatory Pre-Calibration Safety Checklist

Complete and confirm **every** item before powering or touching the LiDAR:

- [ ] Cart is placed on a level indoor floor with `>= 2.5 m` unobstructed clearance in all directions (except the placed calibration target).
- [ ] Drive wheels are physically chocked/immobilized.
- [ ] **BTS7960 motor-driver power isolation switch is verified OFF (open)** (Raspberry Pi 5, Arduino, and RPLiDAR A1 powered; motor power stage disconnected).
- [ ] No `main.py` or `teleop_test.py` process is running (`pgrep -af "main.py|teleop_test.py"` empty).
- [ ] Calibration target prepared: narrow, rigid, matte-light vertical board (`~10 cm` wide × `>= 40 cm` tall) with a vertical centerline mark, plus a calibrated tape measure (`mm` resolution) and plumb line/square.

---

## 2. Diagnostic Capture Commands (For Separate Authorized Execution Only)

> Do **not** run these until separately authorized.

### Step A — Raw Scan Quality Baseline (`normal` mode `0x20`, `>= 100` complete revolutions)
```bash
cd /home/ruvi/cartmate
python3 tools/lidar_diagnostic.py \
  --confirm-stationary-capture \
  --port /dev/ttyUSB0 \
  --mode normal \
  --target-revolutions 100 \
  --report-json logs/lidar_diag_normal.json \
  --raw-csv logs/lidar_diag_normal_raw.csv \
  --rev-csv logs/lidar_diag_normal_revs.csv
```

### Express Mode Status — DISABLED / UNSUPPORTED
Legacy Express mode (`0x82`) is **disabled and unsupported** in `tools/lidar_diagnostic.py` until driver compatibility is established in a separately authorized task. Do **not** use Express mode as a calibration comparison baseline with the installed `rplidar.py` driver because:
- `rplidar.py:_process_express_scan()` ignores the hardware `ExpressPacket.new_scan` flag and synthesizes `new_scan` from angle wrap on `trame == 1`, shifting revolution boundaries.
- `rplidar.py:_process_express_scan()` divides by `32 * trame` (`1..32`) instead of `(trame - 1) / 32`, introducing a 1-sample angular interpolation bias.
- `rplidar.py:_process_express_scan()` always yields `quality=None` and assumes legacy 84-byte `0x82` packets.

### Known Installed `rplidar.py` Driver Limitations (Not Modified in Phase 2.6.B)
- **No hard serial read timeout:** `rplidar.py:_read_response()` loops on `while self._serial.inWaiting() < dsize: time.sleep(0.001)` without a timeout. `tools/lidar_diagnostic.py` checks `--max-duration-s` on every yielded measurement iteration, but **cannot** enforce a hard wall-clock timeout while the driver is blocked waiting on a stalled or unplugged serial port (operator `Ctrl+C` or USB disconnect recovery may be required).
- **Silent buffer-overflow restart:** `rplidar.py:iter_measures()` executes `self.stop(); self.start()` when `inWaiting() > max_buf_meas` without notifying the caller, which can split a revolution mid-sweep. `tools/lidar_diagnostic.py` rejects resulting truncated revolutions via multi-criteria completeness validation.
- **A1 motor-stop ordering:** `rplidar.py:stop_motor()` sends A2-only `_set_pwm(0)` before A1 `setDTR(True)`. `tools/lidar_diagnostic.py` invokes an explicit `_serial.setDTR(True)` fallback if `stop_motor()` raises, and always attempts `disconnect()`.
- **Population separation in reports:** Measurements before the first observed `new_scan=True` are discarded and counted separately as `pre_sync_discarded_measurements`. The `5°` histogram, quality distribution, scan frequency, point variation, and angular gap summaries represent **complete revolutions only** (`population: "complete_revolutions_only"`), while incomplete/startup/trailing revolutions are tracked separately.

---

## 3. Stationary Calibration Procedures (CAL-01 through CAL-05)

### CAL-01: Forward Boresight (`0°` Alignment)
- **Objective:** Identify the raw LiDAR angle corresponding to the cart's true physical forward centerline (`+X`).
- **Procedure:**
  1. Extend a tape measure strictly along the cart's longitudinal centerline (bisecting the rear drive wheels and front bumper).
  2. Place the narrow vertical target centered at **`1.00 m` (`1000 mm`)** directly ahead of the LiDAR optical center.
  3. Capture a short stationary diagnostic sample (`--target-revolutions 20`, e.g., `logs/cal01_forward.csv`).
  4. Identify the cluster of returns near `1000 mm` and compute its median raw `angle_deg` (`theta_fwd_raw`) and median `distance_mm`.
  5. Compute angular offset relative to nominal `0.0°`.

### CAL-02: CW vs CCW Direction Verification (Left / Right Handedness)
- **Objective:** Determine empirically whether raw `angle_deg` increases **counter-clockwise (CCW)** or **clockwise (CW)** when viewed from above. **Do NOT assume CartMate's current CCW software convention (`+90° = Left`) is correct.**
- **Procedure:**
  1. Remove the forward target. Place the narrow vertical target at **`1.00 m`** strictly perpendicular to the cart's **LEFT** (`+Y` cart frame) from the LiDAR optical center. Capture `20` revolutions (`logs/cal02_left.csv`) and record the target's median raw `angle_deg` (`theta_left_raw`).
  2. Move the target to **`1.00 m`** strictly perpendicular to the cart's **RIGHT** (`-Y` cart frame). Capture `20` revolutions (`logs/cal02_right.csv`) and record `theta_right_raw`.
  3. **Decision rule:**
     - If `(theta_left_raw - theta_fwd_raw) % 360 ≈ 90°` and `(theta_right_raw - theta_fwd_raw) % 360 ≈ 270°` → sensor reports **CCW** (matches software).
     - If `(theta_left_raw - theta_fwd_raw) % 360 ≈ 270°` and `(theta_right_raw - theta_fwd_raw) % 360 ≈ 90°` → sensor reports **CW** (inverted relative to current CartMate software; requires explicit sign correction in a separately authorized engineering phase).

### CAL-03: Cardinal Reference Bearings (`0°`, `+90°`, `180°`, `-90°`)
- **Objective:** Verify angular orthogonality and range accuracy at all four cardinal directions (`0°` forward, `+90°` left, `180°` rear, `-90°` right).
- **Procedure:**
  1. Place the vertical target sequentially at `1.00 m` along Forward (`0°`), Left (`+90°`), Rear (`180°`), and Right (`-90°`) relative to the LiDAR optical center.
  2. For each placement, capture `20` revolutions and record median raw angle, angular error vs expected cardinal bearing, median distance (`mm`), and range error vs `1000 mm` (pass criterion for calibration sanity: range error within `±30 mm`, orthogonality within `±2°`).
  3. For Rear (`180°`), explicitly note whether the cart structure/Raspberry Pi blocks the target at `1.00 m`.

### CAL-04: Physical Mounting Offset Measurement (X and Y)
- **Objective:** Replace the approximate `LIDAR_X_OFFSET (+0.240 m)` and estimated `LIDAR_Y_OFFSET (0.000 m)` with verified physical measurements.
- **Procedure:**
  1. Mark the projection of the **rear drive-wheel axle centerline** onto the floor/frame using a square and plumb line.
  2. Mark the projection of the **RPLiDAR A1 optical spindle center** onto the same plane.
  3. Measure with ruler/caliper (3 repeated readings, record mean in mm and m):
     - **X offset:** perpendicular longitudinal distance from rear axle centerline to LiDAR optical center (`+` forward).
     - **Y offset:** perpendicular lateral distance from rear-axle midpoint (halfway between drive-wheel contact centers) to LiDAR optical center (`+` left, `-` right).
  4. Also re-verify outside chassis width, front overhang, and rear overhang from the rear axle centerline.

### CAL-05: Physical Blind-Spot & Occlusion Mapping
- **Objective:** Map exact bearing ranges (`[start_deg, end_deg]`) blocked by physical cart components and distinguish physical obstruction from optical/range no-returns.
- **Procedure:**
  1. Inspect the `5°` angular histogram (`angular_histogram_5deg`) from the 100-revolution open-room capture (`logs/lidar_diag_normal.json`).
  2. List every `5°` bin with `positive_count == 0` or `zero_distance_count / total_in_bin > 0.25`.
  3. Physically inspect the LiDAR laser plane (horizontal slice at the rotating turret height) around the cart to identify the exact physical obstruction corresponding to each shadowed bin:
     - Cart frame / uprights / basket rails
     - Raspberry Pi 5 enclosure / heatsink / standoffs
     - USB / power cables or mounting brackets
     - Rear handle / arm mount / other structures
  4. Record whether any physical occlusion intrudes into the Shadow candidate envelope (`[-153.2°, +153.2°]` in cart frame).

---

## 4. Physical Measurement Recording Tables (Blank — Fill During Authorized Session)

### Table 1 — Raw Scan Quality Baseline (`tools/lidar_diagnostic.py`, `normal` `0x20` only)

| Metric | `normal` (`0x20`) Observed | Notes |
|---|---:|---|
| Date / Operator / Environment | _TBD_ | |
| Firmware / Hardware Info | _TBD_ | |
| Pre-Sync Discarded Measurements | _TBD_ | Before first `new_scan=True` |
| Complete Revolutions Captured (`>= 100`?) | _TBD_ | Validated by sync, count, span, gap, duration |
| Incomplete / Startup Partial Revolutions | _TBD_ | Excluded from complete-rev stats & histogram |
| Scan Frequency (Hz, complete revs: mean / min / max) | _TBD_ | |
| Complete-Rev Raw Measurements / Rev (mean) | _TBD_ | |
| Complete-Rev Positive (`dist > 0`) / Rev (mean, %) | _TBD_ | |
| Complete-Rev No-Return (`dist == 0`) / Rev (mean, %) | _TBD_ | |
| All-Observed Invalid Measurements (count, %) | _TBD_ | |
| Positive Angular Gaps (complete revs): Max / Mean / Median (°) | _TBD_ | |
| Positive Angular Gaps (complete revs): P90 / P95 (°) | _TBD_ | |
| Duplicate Angles Total (complete revs) | _TBD_ | |
| Empty `5°` Bins (complete revs: count / 72 & bearing ranges) | _TBD_ | |

### Table 2 — Directional & Reference Bearing Calibration (`CAL-01`, `CAL-02`, `CAL-03`)

| Test | Target Physical Position | True Distance (mm) | Median Raw Angle (°) | Median Measured Distance (mm) | Range Error (mm) | Observed Visibility / Notes |
|---|---|---:|---:|---:|---:|---|
| `CAL-01` | Forward (`0°` centerline) | `1000` | _TBD_ | _TBD_ | _TBD_ | |
| `CAL-02L` | Left (`+90°` cart `+Y`) | `1000` | _TBD_ | _TBD_ | _TBD_ | |
| `CAL-02R` | Right (`-90°` cart `-Y`) | `1000` | _TBD_ | _TBD_ | _TBD_ | |
| `CAL-03R` | Rear (`180°` cart `-X`) | `1000` | _TBD_ | _TBD_ | _TBD_ | Check Pi/frame occlusion |

- **Derived Physical Rotation Direction (`CAL-02`):** `[ ] CCW` / `[ ] CW` *(Unverified)*
- **Derived Physical Zero-Angle Offset (`CAL-01`):** `_TBD_ deg` *(Unverified)*

### Table 3 — Physical Chassis & Mounting Offsets (`CAL-04`)

| Parameter | Current Code Value | Reading 1 (mm) | Reading 2 (mm) | Reading 3 (mm) | Verified Mean (m) | Status |
|---|---:|---:|---:|---:|---:|---|
| `LIDAR_X_OFFSET` (+forward from rear axle) | `0.240 m` (approx) | _TBD_ | _TBD_ | _TBD_ | _TBD_ | Unverified |
| `LIDAR_Y_OFFSET` (+left of centerline) | `0.000 m` (est) | _TBD_ | _TBD_ | _TBD_ | _TBD_ | Unverified |
| `CART_WIDTH` (outside frame) | `0.310 m` (approx) | _TBD_ | _TBD_ | _TBD_ | _TBD_ | Unverified |
| `FRONT_OVERHANG` (axle to front bumper) | `0.310 m` (approx) | _TBD_ | _TBD_ | _TBD_ | _TBD_ | Unverified |
| `REAR_OVERHANG` (axle to rear edge) | `0.080 m` (approx) | _TBD_ | _TBD_ | _TBD_ | _TBD_ | Unverified |
| LiDAR laser-plane height above floor | _N/A_ | _TBD_ | _TBD_ | _TBD_ | _TBD_ | Unverified |

### Table 4 — Physical Blind-Spot & Occlusion Map (`CAL-05`)

| Shadowed Raw Bearing Range (°) | Positive Pts in Bin | Zero-Distance Ratio | Confirmed Physical Cause (Frame / Pi / Cable / Bracket / Other) | Overlaps `[-153.2°, +153.2°]`? |
|---|---:|---:|---|---|
| _TBD_ | _TBD_ | _TBD_ | _TBD_ | _TBD_ |
| _TBD_ | _TBD_ | _TBD_ | _TBD_ | _TBD_ |
| _TBD_ | _TBD_ | _TBD_ | _TBD_ | _TBD_ |

---

## 5. Sign-Off Gate

- **Physical Calibration Status:** **NOT EXECUTED / UNVERIFIED**
- Do **not** update `config.py`, `geometry.py`, or mark `is_provisional=False` until Tables 1–4 are populated from authorized physical measurements and reviewed.
