# CartMate — Phase 2.7: Complete Stationary LiDAR Hardware Test Plan

> **Document Status:** PLAN ONLY — **NO hardware tests have been executed. NO serial port, LiDAR, or motor has been accessed or operated.**
> **Operational Mode:** Strictly **STATIONARY**. Separate explicit authorization is required before executing any Passive Hardware Check (`P27-015`–`P27-016`) or Active LiDAR Test (`P27-017`, `P27-018`, `P27-020`, `P27-021`, `P27-032`, `P27-035`, `P27-036`).
> **Scope Boundary:** Phase 2.7 verifies RPLiDAR A1 hardware readiness, serial communication, stationary scan acquisition, diagnostic report integrity, cleanup reliability, and stationary repeatability. **Passing Phase 2.7 does NOT mean the LiDAR is calibrated and does NOT complete Phase 2.8 physical calibration.**

---

## 1. Introduction, Purpose, and Scope

### 1.1 Purpose
This document defines the complete, sequential engineering test plan for **CartMate Phase 2.7 — Stationary LiDAR Diagnostic Capture**. Its objective is to verify the Slamtec RPLiDAR A1 hardware, Raspberry Pi 5 USB-serial communication, `tools/lidar_diagnostic.py` scan acquisition, measurement quality, output artifact integrity, cleanup/fault handling, and multi-run repeatability while the CartMate platform remains completely stationary and physically immobilized.

### 1.2 Baseline Context
Phase 2.6.B.1 (`tools/lidar_diagnostic.py`, `tests/test_lidar_diagnostic.py`, and `docs/phase_2_6_lidar_calibration_plan.md`) passed an independent read-only safety audit with the verdict **`PASS — READY FOR SEPARATE STATIONARY HARDWARE-CAPTURE AUTHORIZATION`**.

Verified characteristics of `tools/lidar_diagnostic.py`:
- Supports **`normal` scan mode (`0x20`) ONLY**; legacy `express` mode (`0x82`) is disabled and refused before device or file access.
- Requires explicit CLI opt-in (`--confirm-stationary-capture`) before opening any serial port.
- Discards all measurements arriving before the first observed `new_scan=True` boundary and accounts for them separately as `pre_sync_discarded_measurements`.
- Validates every synchronized revolution using explicit multi-criteria completeness thresholds (synchronization boundaries, raw measurement count, valid-angle count, positive-return count, circular angular span, circular maximum gap, and plausible duration).
- Computes the 5-degree angular histogram, quality distribution, scan frequency, point variation, and positive angular gap summary strictly over **complete revolutions only** (`population: "complete_revolutions_only"`), while reconciling `all_observed_measurements == pre_sync_measurements + complete_revolutions_measurements + incomplete_revolutions_measurements`.
- Executes nested `try/finally` cleanup (`stop()` → `stop_motor()` → explicit A1 `_serial.setDTR(True)` fallback if `stop_motor()` raises → `disconnect()`), records cleanup errors in `cleanup_status.errors`, preserves `capture_exception` in JSON, and re-raises the original capture exception.

### 1.3 Explicitly Out of Scope (Prohibited in Phase 2.7)
The following activities are **strictly prohibited** during Phase 2.7 unless authorized under a separate future phase:
- Powering or driving the rear differential-drive motors or BTS7960 H-bridge motor power stage.
- Running `main.py`, Shadow Mode (`CARTMATE_SHADOW_MODE=1`), `hardware/teleop_test.py`, or any autonomous navigation/path-following controller.
- Modifying `rplidar.py`, `tools/lidar_diagnostic.py`, `config.py`, navigation modules, or uploading Arduino/ESP32 firmware.
- Executing physical boresight/coordinate-frame calibration (`CAL-01`–`CAL-05` in `docs/phase_2_6_lidar_calibration_plan.md`) or updating `LIDAR_X_OFFSET`, `LIDAR_Y_OFFSET`, or `lidar_yaw_offset`.

---

## 2. Relevant Hardware & Software Architecture

### 2.1 Hardware Components Relevant to Phase 2.7

| Component | Role in CartMate | Expected Interface / Notes (from Repository) | Physical Confirmation Required Before Live Testing |
|---|---|---|---|
| **Raspberry Pi 5 (4GB)** | Host compute node running Linux & Python 3 | USB host ports for serial peripherals; powered by dedicated Pi supply | Confirm Pi power rail is independent of BTS7960 motor supply and maintains stable voltage under USB load |
| **Slamtec RPLiDAR A1** | 2D 360° planar laser rangefinder | Connected via USB-to-UART adapter (default `/dev/ttyUSB0`, `115200` baud in `tools/lidar_diagnostic.py` & `rplidar.py`) | Confirm exact USB-UART bridge chip/VID:PID, `/dev/serial/by-id/` symlink, adapter voltage rating, and motor power source (USB vs external 5 V) from hardware labels/datasheet |
| **Arduino Uno Controller** | Low-level motor PWM & 4× front ultrasonic telemetry | USB serial default `/dev/ttyACM0` (`115200` baud in `config.py`) | Confirm whether Arduino is powered via Pi USB or separate supply; confirm it is NOT on `/dev/ttyUSB0` |
| **BTS7960 Motor Drivers (×2)** | High-current H-bridge drivers for rear DC motors | PWM logic from Arduino (documented in `README.md` as pins 3, 5, 6, 11); high-current motor power stage | **Confirm exact motor battery/supply terminals (`B+`/`B-`) and verify 0 V when isolation switch is OPEN** |
| **Motor-Power Isolation Switch** | Physical disconnect intended to isolate BTS7960 motor power | User-reported separate switch for BTS7960 motor drivers | **MUST BE PHYSICALLY TRACED AND ELECTRICALLY VERIFIED (Stage 0) — never assume OFF guarantees isolation** |
| **Rear Differential-Drive Motors (×2)** | Cart locomotion | Rear axle (`TRACK_WIDTH = 0.311 m`, `WHEEL_RADIUS = 0.04 m` confirmed in `config.py`) | Must remain unpowered, chocked/elevated, and mechanically immobilized throughout Phase 2.7 |
| **Front Ultrasonic Sensors (×4)** | HC-SR04 front obstacle sensors | Connected to Arduino; unused in Phase 2.7 | Confirm wiring does not interfere with LiDAR turret plane or cables |
| **ESP32 Robotic Arm (if connected)** | Manipulator controller | Documented in `README.md` as `/dev/ttyUSB1` | **Critical disambiguation:** If connected, both RPLiDAR A1 and ESP32 may enumerate as `/dev/ttyUSB*`; port identity MUST be verified via `/dev/serial/by-id/` |

### 2.2 Software Components Referenced (Read-Only in Plan)
- `tools/lidar_diagnostic.py` — Standalone stationary diagnostic utility (`normal` mode `0x20`).
- `rplidar.py` — Workspace-local RPLiDAR Python driver (unmodified).
- `tests/test_lidar_diagnostic.py` — Offline unit and fault-injection regression suite (12 mocked tests).
- `docs/phase_2_6_lidar_calibration_plan.md` — Future Phase 2.8 calibration procedures (not executed in Phase 2.7).
- `config.py` — Centralized serial and physical geometry configuration.

---

## 3. Command Safety Classification & Authorization Boundaries

### 3.1 Mandatory Command Safety Classifications
Every proposed terminal command in this test plan carries exactly one safety classification:

| Classification | Definition | Authorization Required |
|---|---|---|
| **`READ-ONLY`** | Inspects OS state, USB enumeration, files, permissions, Python imports, or saved logs without opening serial devices or operating hardware. | **No** (safe preflight/offline analysis) |
| **`PASSIVE HARDWARE CHECK`** | Opens the LiDAR serial device to query read-only device metadata (`get_info()`, `get_health()`) without invoking `start_motor()` or scanning commands. | **Yes** (separate hardware-access authorization) |
| **`ACTIVE LiDAR TEST`** | Commands the RPLiDAR A1 motor to spin and/or laser scanning to start (`start_motor()`, `iter_measures()`, `tools/lidar_diagnostic.py --confirm-stationary-capture`). | **Yes** (separate stationary LiDAR capture authorization + completed Stages 0–2) |
| **`PROHIBITED WITHOUT SEPARATE AUTHORIZATION`** | Commands capable of operating cart drive motors, Arduino actuation, teleoperation, or autonomous navigation (`main.py`, `teleop_test.py`, motor serial commands). | **PROHIBITED in Phase 2.7** |

> **Rule:** Never chain commands of different safety classifications in a single shell pipeline.

### 3.2 Hard Stop Conditions (Immediate Abort Criteria)
Stop testing immediately and power down the affected subsystem if **any** of the following occurs:
1. Multimeter measurement shows residual voltage (`> 0.5 V DC` or unexpected continuity) on BTS7960 motor power terminals (`B+`/`B-` or `M+`/`M-`) when the motor isolation switch is OFF.
2. Any cart drive wheel twitches, hums, resists free rotation inconsistently with unpowered gear friction, or moves.
3. Burning odor, smoke, excessive heat on any regulator/driver/USB adapter/LiDAR base, or abnormal grinding/scraping noise from the RPLiDAR A1 turret.
4. Raspberry Pi 5 exhibits under-voltage warnings (`vcgencmd get_throttled` non-zero under-voltage bits), sudden reboots, or USB disconnects when the LiDAR motor starts.
5. Serial port identity is ambiguous (cannot distinguish RPLiDAR A1 from Arduino or ESP32).
6. RPLiDAR A1 fails to stop spinning after `stop_motor()` / `disconnect()` (requires immediate safe USB unplug after verifying Pi stability).

---

## 4. Known Driver Limitations (`rplidar.py`, Unmodified)

The following installed driver behaviors **must** be respected during Phase 2.7 planning and execution:

1. **No Hard Serial Read Timeout (`rplidar.py:_read_response()`):**
   - `rplidar.py` spins in `while self._serial.inWaiting() < dsize: time.sleep(0.001)` with **no timeout**.
   - `tools/lidar_diagnostic.py` checks `--max-duration-s` on every yielded measurement iteration, but **cannot interrupt a blocked serial read inside `rplidar.py`** if the LiDAR stops transmitting or the USB link stalls.
2. **Silent Buffer-Overflow Scan Restart (`rplidar.py:iter_measures()`):**
   - When `self._serial.inWaiting() > max_buf_meas`, the driver logs a warning and silently executes `self.stop(); self.start(self.scanning[2])` without notifying callers.
   - This can truncate an active revolution mid-sweep. `tools/lidar_diagnostic.py` rejects resulting truncated revolutions via completeness validation rather than counting them as complete.
3. **A2 PWM Command Sent Before A1 DTR Stop (`rplidar.py:stop_motor()`):**
   - `rplidar.py` sends A2-only `_set_pwm(0)` before A1 `self._serial.setDTR(True)`. If `_set_pwm(0)` raises, `setDTR(True)` is skipped by the driver; `tools/lidar_diagnostic.py` mitigates this with an explicit `_serial.setDTR(True)` fallback inside `_cleanup_lidar()`.
4. **No Built-In Motor Spin-Up Settling Delay (`rplidar.py:start_motor()`):**
   - `iter_measures()` invokes `start_motor()` and immediately calls `start(scan_type)` with zero settling delay. Initial spin-up measurements and early startup revolutions are expected to be partial/unstable and are handled via pre-sync discard and completeness rejection (`startup_partial`).
5. **Legacy Express Mode (`0x82`) Unsupported:**
   - Disabled in `tools/lidar_diagnostic.py` because `rplidar.py:_process_express_scan()` ignores the hardware `ExpressPacket.new_scan` flag, applies a 1-sample angle shift (`trame` vs `trame - 1`), omits quality (`quality=None`), and assumes legacy 84-byte express packets.

---

## 5. Detailed Test Plan — Stages 0 through 9

---

### Stage 0 — Hardware Safety and Isolation Verification

**Stage Objective:** Physically trace and electrically verify that the BTS7960 motor power stage is genuinely isolated from all power sources while the Raspberry Pi 5, Arduino, and RPLiDAR A1 power arrangements are safe, and that the cart cannot move unexpectedly.

**Required Tools:**
- Calibrated Digital Multimeter (DMM) rated for DC voltage and continuity testing, with insulated probes.
- Heavy rubber wheel chocks and/or rigid non-conductive chassis support blocks capable of holding the cart securely with rear drive wheels clear of the floor (or rigidly blocked).
- Flashlight / inspection lamp and non-conductive probe/pointer.
- Printed label tape (to mark verified USB cables and power switch states).

**Stage 0 Inspection Checklist:**
- [ ] All main batteries / DC power supplies identified and labeled.
- [ ] BTS7960 `B+`/`B-` power input terminals and `M+`/`M-` motor output terminals physically located.
- [ ] Motor-power isolation switch physically traced end-to-end (both switch terminals identified).
- [ ] Independent DMM continuity (power OFF) and DC voltage (Pi ON, switch OFF) verification completed on BTS7960 `B+`/`B-`.
- [ ] Raspberry Pi 5 power supply confirmed independent of motor isolation switch.
- [ ] Arduino and RPLiDAR A1 power paths traced and confirmed safe.
- [ ] Drive wheels physically chocked/immobilized on level ground with `>= 2.5 m` unobstructed clearance around the LiDAR plane.

---

#### Test ID: `P27-001`
- **Test name:** Power Architecture & Component Physical Identification
- **Test objective:** Physically identify the RPLiDAR A1 power/data path, BTS7960 motor drivers, motor power source, motor isolation switch, Arduino, and Raspberry Pi 5 power source before applying power.
- **Why the test is necessary:** Hardware documentation in the repository (`README.md`) specifies high-level interconnections (12 V DC motors via BTS7960, Pi 5, Arduino, RPLiDAR A1) but does not include an as-built wiring schematic for the motor isolation switch or exact power distribution rails. Assumptions about wiring can cause accidental motor energization or back-feeding.
- **Required hardware:** CartMate chassis (completely powered OFF), flashlight, labeling tape.
- **Required software:** None.
- **Preconditions:** All battery packs and external power adapters are disconnected/OFF.
- **Safety precautions:** Do not probe energized terminals; keep conductive tools away from battery packs and exposed PCBs.
- **Step-by-step procedure:**
  1. Confirm all power sources (motor battery, Pi power supply/battery) are physically switched OFF or unplugged.
  2. Locate both BTS7960 H-bridge driver boards and identify their high-current power input terminals (`B+`, `B-`), motor output terminals (`M+`, `M-`), and low-voltage logic pins (`VCC`, `GND`, `RPWM`, `LPWM`, `R_EN`, `L_EN`) from the silkscreen printed on the actual boards.
  3. Trace the positive and negative conductors from the motor battery/supply to the motor isolation switch and from the switch to both BTS7960 boards. Record whether the switch is single-pole (positive leg only) or double-pole (positive and negative).
  4. Locate the Raspberry Pi 5 power input (USB-C PD / buck converter / power bank) and verify whether it shares a battery with the motors or uses a separate power source.
  5. Locate the Arduino Uno and RPLiDAR A1 USB-to-UART adapter; trace where each receives power (Pi USB port, powered USB hub, or external 5 V supply).
  6. Document the observed as-built power tree in the Phase 2.7 test log and attach clear photos.
- **Proposed command (if applicable):** N/A (`READ-ONLY` — physical inspection only).
- **Expected result:** Every power source, switch conductor, BTS7960 power terminal, Pi power feed, Arduino feed, and LiDAR feed is unambiguously traced and documented with zero unknown wires.
- **PASS criteria:** Complete as-built wiring trace recorded with photographic evidence; motor supply path clearly passes through the motor isolation switch to BOTH BTS7960 drivers.
- **FAIL criteria:** Any BTS7960 driver bypasses the isolation switch, switch wiring cannot be visually traced, or undocumented parallel power paths exist to the motor stage.
- **Evidence to save:** Dated photographs of the isolation switch, BTS7960 power terminals, Pi power input, and LiDAR USB adapter; hand-drawn or tabular as-built power-rail diagram.
- **Recovery action:** Stop immediately; correct or trace wiring with hardware teammate/supervisor before applying any power.
- **Authorization required (Yes/No):** No.
- **Whether it can be performed without powering the LiDAR motor:** Yes.

---

#### Test ID: `P27-002`
- **Test name:** Independent Electrical Verification of Motor-Power Isolation Switch
- **Test objective:** Independently verify with a calibrated digital multimeter that placing the motor isolation switch in the OFF (open) position physically disconnects the motor power supply from BOTH BTS7960 motor power stages.
- **Why the test is necessary:** A switch label ("OFF") can be mislabeled, wired in reverse, failed closed, or wired to disconnect only one driver or only a logic rail while leaving high-current motor power live. Never assume a switch position guarantees electrical isolation.
- **Required hardware:** CartMate chassis, calibrated DMM (continuity + DC voltage modes).
- **Required software:** None.
- **Preconditions:** `P27-001` passed; motor battery physically disconnected during continuity test.
- **Safety precautions:** Perform continuity testing **only** with batteries completely disconnected; use insulated probes and avoid bridging adjacent terminals (`B+` to `B-`).
- **Step-by-step procedure:**
  1. **Unpowered continuity check:** With the motor battery unplugged/disconnected and the isolation switch set to **OFF**, measure continuity/resistance across the switch terminals and between the battery-side `B+` connector and each BTS7960 `B+` terminal. Expect open circuit (`OL` / `> 1 MΩ`).
  2. Toggle the switch to **ON** (battery still disconnected) and verify continuity (`< 1 Ω`) across the switch to confirm the meter and probe contact are working and to confirm the switch's actual ON vs OFF orientation.
  3. Return the switch to **OFF** and re-confirm open circuit (`OL`) to **both** BTS7960 `B+` terminals.
  4. **Energized upstream voltage check:** Keeping the isolation switch strictly **OFF**, reconnect the motor power source (or leave disconnected if the Pi runs independently — disconnecting the motor battery completely is an even stronger safety barrier).
  5. Set DMM to DC Volts (`20 V` or auto-range). Measure voltage across `B+` and `B-` on **BTS7960 #1 (Left)** and **BTS7960 #2 (Right)**, and across `M+` and `M-` on both drivers.
  6. Confirm `0.0 V` (`< 0.1 V` stray capacitance after bleed) on both BTS7960 power inputs and motor outputs.
  7. Verify whether any BTS7960 power LEDs are OFF. (Note: Logic-side 5 V from Arduino may exist on logic pins if Arduino is powered; verify `B+` to `B-` power stage remains `0.0 V`.)
- **Proposed command (if applicable):** N/A (`READ-ONLY` — physical DMM verification only).
- **Expected result:** Continuity test proves open circuit in OFF position and closed circuit in ON position; voltage across both BTS7960 `B+`/`B-` and `M+`/`M-` terminals reads `0.0 V DC` with switch OFF.
- **PASS criteria:** Switch orientation empirically confirmed; open circuit (`OL`) in OFF position; `<= 0.1 V DC` across `B+`/`B-` and `M+`/`M-` on both BTS7960 drivers while switch is OFF.
- **FAIL criteria:** Continuity detected in OFF position, switch fails to open both BTS7960 power feeds, or voltage `> 0.5 V DC` present on either BTS7960 `B+`/`B-` when switch is OFF.
- **Evidence to save:** Recorded DMM resistance/continuity readings (OFF & ON) and DC voltage readings on both BTS7960 drivers; photo of DMM reading `0.0 V` across BTS7960 `B+`/`B-` with switch OFF.
- **Recovery action:** **HARD STOP.** Do not rely on the isolation switch; physically disconnect the motor battery pack AND/OR physically disconnect motor leads (`M+`/`M-`) before proceeding, and log a hardware defect for wiring remediation.
- **Authorization required (Yes/No):** No.
- **Whether it can be performed without powering the LiDAR motor:** Yes.

---

#### Test ID: `P27-003`
- **Test name:** Raspberry Pi 5, Arduino, and LiDAR Power-Rail Independence Check
- **Test objective:** Confirm that the Raspberry Pi 5 boots cleanly and maintains stable power while BTS7960 motor power remains isolated (`0.0 V DC`), and verify how the Arduino and RPLiDAR A1 are powered in this state.
- **Why the test is necessary:** If the Pi 5 shares a buck converter downstream of the motor switch, it cannot run with motor power isolated; conversely, if the Arduino or Pi back-feeds voltage into the BTS7960 motor power rail, motor isolation is compromised.
- **Required hardware:** CartMate chassis, DMM, Raspberry Pi 5 power source, monitor/SSH access.
- **Required software:** Raspberry Pi OS.
- **Preconditions:** `P27-001` and `P27-002` passed; motor isolation switch verified **OFF** (and motor battery physically unplugged if independent).
- **Safety precautions:** Keep hands clear of drive wheels while powering on the Pi 5; do not start any navigation or motor scripts; re-measure BTS7960 `B+`/`B-` immediately after Pi 5 power-on.
- **Step-by-step procedure:**
  1. Confirm motor isolation switch is **OFF** and wheels are immobilized (or proceed jointly with `P27-004`).
  2. Power ON the Raspberry Pi 5 only.
  3. Observe whether the Arduino Uno and RPLiDAR A1 USB adapter receive standby power (note LED indicators without running any software).
  4. Immediately re-measure DC voltage across `B+`/`B-` and `M+`/`M-` on BOTH BTS7960 drivers using the DMM to confirm zero back-feeding from Pi/Arduino 5 V rails into the motor power stage.
  5. Confirm the RPLiDAR A1 turret does **NOT** spin autonomously on power-up (or, if DTR defaults low on boot and causes brief spin, document this hardware behavior immediately and note whether a separate LiDAR power switch/unplug is needed before Stage 2).
- **Proposed command (if applicable):** N/A (`READ-ONLY` — physical power-on & DMM check only).
- **Expected result:** Pi 5 boots normally; both BTS7960 `B+`/`B-` and `M+`/`M-` remain `0.0 V DC`; Arduino/LiDAR standby power behavior is observed and documented; zero wheel movement occurs.
- **PASS criteria:** Pi 5 powers on cleanly; BTS7960 `B+`/`B-` and `M+`/`M-` stay `<= 0.1 V DC`; zero wheel movement; LiDAR power state clearly documented.
- **FAIL criteria:** Pi 5 fails to power on with motor switch OFF, any voltage `> 0.5 V DC` appears on BTS7960 motor terminals, Pi brown-outs occur, or any wheel moves.
- **Evidence to save:** DMM voltage log after Pi power-on; notes on Arduino/LiDAR LED status and turret state at boot.
- **Recovery action:** Power off immediately; resolve power-rail coupling or back-feeding before continuing.
- **Authorization required (Yes/No):** No.
- **Whether it can be performed without powering the LiDAR motor:** Yes (unplug LiDAR USB before Pi boot if prior experience indicates default DTR spin on boot, then reconnect only when authorized).

---

#### Test ID: `P27-004`
- **Test name:** Mechanical Immobilization & Stationary Workspace Safety Verification
- **Test objective:** Verify that the cart is physically stable, rear drive wheels are mechanically prevented from propelling the cart, and the indoor workspace is clear and safe for stationary LiDAR testing.
- **Why the test is necessary:** Defense-in-depth requires mechanical immobilization in addition to electrical isolation so that even a wiring fault cannot cause runaway cart motion. A clear `>= 2.5 m` perimeter also ensures meaningful open-space stationary LiDAR diagnostics.
- **Required hardware:** CartMate chassis, wheel chocks and/or chassis lift blocks, tape measure.
- **Required software:** None.
- **Preconditions:** `P27-001` through `P27-003` passed.
- **Safety precautions:** Ensure support blocks sit strictly under solid structural frame members (not wiring, battery packs, or motor housings); keep personnel outside any pinch points.
- **Step-by-step procedure:**
  1. Place CartMate on a flat, level indoor floor with `>= 2.5 m` unobstructed clearance around the LiDAR plane (or document actual room wall distances).
  2. Install rigid wheel chocks tightly fore and aft of both rear drive wheels (and front casters), OR support the rear frame securely on rigid blocks so drive wheels cannot grip the floor while chassis remains rock-steady and level.
  3. Apply a firm manual push test (gentle lateral and longitudinal force) to confirm the cart does not rock, slide, or tip.
  4. Verify the RPLiDAR A1 mount is rigidly fastened, horizontal/level, and free of wobble.
  5. Confirm clear line-of-sight around the rotating laser turret (note any fixed cart structures in the laser plane such as uprights, handles, or Raspberry Pi enclosure).
- **Proposed command (if applicable):** N/A (`READ-ONLY` — physical inspection only).
- **Expected result:** Cart is immovable, level, and mechanically stable; LiDAR turret is level and secure; workspace clearances are measured and logged.
- **PASS criteria:** Zero cart movement under manual push test; wheels chocked/immobilized; LiDAR mount rigid; workspace conditions documented.
- **FAIL criteria:** Cart rocks, slips, or tilts; LiDAR mount is loose; unsecured cables or objects intrude into the rotating turret path.
- **Evidence to save:** Photo of chocked/immobilized cart in test area; recorded approximate distances to surrounding room walls.
- **Recovery action:** Re-chock/re-level chassis and tighten mechanical fasteners before proceeding.
- **Authorization required (Yes/No):** No.
- **Whether it can be performed without powering the LiDAR motor:** Yes.

---

### Stage 1 — Physical Wiring Inspection

**Stage Objective:** Visually and mechanically inspect all LiDAR power, serial, USB, grounding, and routing connections before opening software communication.

> **Important Rule:** Do **not** assume pinouts or supply voltages from memory. Confirm exact pin labels (`TX`, `RX`, `GND`, `5V`, `MOTOCTL`) and voltage/current ratings directly from the physical RPLiDAR A1 silkscreen, USB adapter markings, and official Slamtec RPLiDAR A1 datasheet.

---

#### Test ID: `P27-005`
- **Test name:** LiDAR Power, USB-Serial Adapter, & Voltage Compatibility Inspection
- **Test objective:** Inspect the RPLiDAR A1 harness, USB-to-UART adapter board, and power supply voltage compatibility against actual hardware labels and datasheets.
- **Why the test is necessary:** Loose JST/header pins, reversed TX/RX, wrong supply voltage, or an under-current 5 V supply cause packet corruption, descriptor desynchronization, motor brown-outs, or permanent sensor damage.
- **Required hardware:** CartMate with power OFF, flashlight, official RPLiDAR A1 datasheet/label reference.
- **Required software:** None.
- **Preconditions:** Stage 0 complete; power OFF during connector inspection.
- **Safety precautions:** Discharge static electricity before touching exposed PCBs; never force keyed connectors; verify power polarity before reconnecting any harness.
- **Step-by-step procedure:**
  1. **What to inspect:** Inspect the multi-pin cable connecting the RPLiDAR A1 base to its USB-to-UART adapter board (and any external 5 V motor power lead if used).
  2. Read the actual silkscreen/labels on the RPLiDAR A1 unit, USB-to-UART adapter, and power regulator. Confirm voltage compatibility (e.g., verify whether the unit and adapter specify 5 V regulated supply and verify the USB host port or external 5 V supply current rating against the hardware datasheet — **confirm actual ratings from the physical hardware labels**).
  3. Check every pin crimp and plastic connector housing for bent pins, backed-out terminals, loose seating, or melted insulation.
  4. Verify whether TX/RX/GND/VCC/MOTOCTL pins match the adapter's documented pinout (do not invent or assume pin numbers; confirm against printed silkscreen).
- **Proposed command (if applicable):** N/A (`READ-ONLY` — physical inspection only).
- **Expected result:** All connectors are fully seated, undamaged, and verified voltage-compatible per hardware labels/datasheet.
- **PASS criteria:** Zero damaged pins/insulation; connectors firmly latched; power supply voltage and current source confirmed compatible with physical labels/datasheet.
- **FAIL criteria:** Loose/backed-out pins, nicked wires, unverified voltage source, or mismatch between supply voltage and hardware specification.
- **Evidence to save:** Close-up photos of the RPLiDAR A1 base connector, USB-UART adapter silkscreen, and power source label; checklist notes.
- **Recovery action:** Re-seat/replace faulty harness or obtain verified compatible power source before powering the LiDAR.
- **Authorization required (Yes/No):** No.
- **Whether it can be performed without powering the LiDAR motor:** Yes.

---

#### Test ID: `P27-006`
- **Test name:** Raspberry Pi 5 USB Host Connection & Cable Condition Inspection
- **Test objective:** Inspect the USB cable and Raspberry Pi 5 USB port connecting the RPLiDAR A1 adapter (and adjacent USB peripherals).
- **Why the test is necessary:** Degraded micro-USB/USB-C cables or loose USB-A ports cause intermittent disconnects, serial I/O errors, or `rplidar.py` `_read_response()` infinite hangs.
- **Required hardware:** CartMate with power OFF, flashlight.
- **Required software:** None.
- **Preconditions:** `P27-005` passed.
- **Safety precautions:** Avoid bending USB connectors sideways against the Pi 5 enclosure.
- **Step-by-step procedure:**
  1. **What to inspect:** Inspect the entire length of the USB cable from the RPLiDAR A1 adapter to the Raspberry Pi 5 USB host port for kinks, jacket abrasions, crushed sections, or loose plug housings.
  2. Verify the USB plug seats firmly into the Pi 5 USB port (and record which physical port is used: USB 2.0 vs USB 3.0).
  3. Inspect USB connections for Arduino Uno and ESP32 (if attached) so all three cables are physically labeled to avoid port confusion.
- **Proposed command (if applicable):** N/A (`READ-ONLY` — physical inspection only).
- **Expected result:** Cable is physically intact with firm, wobble-free seating at both ends; LiDAR USB cable is clearly labeled.
- **PASS criteria:** Intact insulation, snug connector engagement, zero intermittent mechanical play, labeled cable/port.
- **FAIL criteria:** Damaged cable jacket, loose/wobbly USB connector, or excessive mechanical torque on the Pi USB socket.
- **Evidence to save:** Photo of labeled USB connections at the Raspberry Pi 5 and LiDAR adapter.
- **Recovery action:** Replace suspect USB cable with a known-good shielded data cable before proceeding.
- **Authorization required (Yes/No):** No.
- **Whether it can be performed without powering the LiDAR motor:** Yes.

---

#### Test ID: `P27-007`
- **Test name:** Grounding Continuity & Power Interference Inspection
- **Test objective:** Inspect ground return paths and physical separation between signal cables (LiDAR USB/serial, Arduino USB) and high-current motor wiring/drivers.
- **Why the test is necessary:** Missing/high-resistance ground references or USB cables bundled directly against BTS7960 power leads can induce serial noise, framing errors (`Check bit not equal to 1`), or ground loops.
- **Required hardware:** CartMate (power OFF), calibrated DMM.
- **Required software:** None.
- **Preconditions:** `P27-005` and `P27-006` passed; all power OFF.
- **Safety precautions:** Perform continuity checks strictly unpowered.
- **Step-by-step procedure:**
  1. **What to inspect:** Visually trace the LiDAR USB/serial cable routing relative to BTS7960 power cables, DC motor leads, and switching buck converters.
  2. Verify the LiDAR USB/serial cable is physically separated from high-current motor leads and switching power stages where practical.
  3. With power OFF, verify low-resistance ground continuity (`< 1 Ω`) between the RPLiDAR adapter `GND` reference and the Raspberry Pi 5 USB ground shell (if accessible without risking shorting pins; otherwise confirm visually via unbroken USB cable shield/ground path).
  4. Verify no exposed conductor or stray wire whisker bridges power and ground near the LiDAR, Pi, or Arduino.
- **Proposed command (if applicable):** N/A (`READ-ONLY` — physical inspection only).
- **Expected result:** Clean ground reference, physically separated signal routing, and zero exposed/frayed conductors near power rails.
- **PASS criteria:** No stray wire whiskers or potential shorts; LiDAR signal cable routed cleanly away from motor power wires; intact ground path confirmed.
- **FAIL criteria:** Exposed/frayed conductors, compromised ground connection, or LiDAR signal harness tightly zip-tied to high-current motor leads.
- **Evidence to save:** Photos of cable routing and grounding notes.
- **Recovery action:** Re-route signal cables away from power wiring and insulate/terminate any exposed strands before applying power.
- **Authorization required (Yes/No):** No.
- **Whether it can be performed without powering the LiDAR motor:** Yes.

---

#### Test ID: `P27-008`
- **Test name:** Cable Strain Relief & Mechanical Turret Clearance Inspection
- **Test objective:** Verify cable strain relief and confirm zero mechanical obstruction to the RPLiDAR A1 rotating turret and optical window.
- **Why the test is necessary:** Unsecured cables can snag the spinning turret or pull loose during testing; dust, fingerprints, or nearby brackets on the optical window degrade laser pulse quality and create artificial blind spots.
- **Required hardware:** CartMate (power OFF), lint-free lens tissue (if window cleaning is needed).
- **Required software:** None.
- **Preconditions:** `P27-005`–`P27-007` passed.
- **Safety precautions:** Never touch the rotating optical lens with bare fingers or abrasive cloth; do not apply force to the turret bearing.
- **Step-by-step procedure:**
  1. **What to inspect:** Verify cables leaving the RPLiDAR A1 adapter and Pi 5 have proper slack and strain relief (clips/ties) without pulling on connectors.
  2. Visually inspect the 360° perimeter of the rotating turret to ensure no zip ties, jumper wires, ultrasonic leads, or brackets can contact the rotating turret.
  3. Inspect the transparent optical window of the RPLiDAR A1 for dust, smudges, or scratches (clean gently with dry lint-free tissue if needed).
  4. Gently verify the turret rotates freely by a tiny light touch only if permitted by datasheet, or visually confirm zero physical interference around the turret gap.
- **Proposed command (if applicable):** N/A (`READ-ONLY` — physical inspection only).
- **Expected result:** Cables are strain-relieved; optical window is clean; 360° mechanical clearance around turret is unobstructed.
- **PASS criteria:** Zero mechanical drag/interference; strain relief secure; optical window clean and undamaged.
- **FAIL criteria:** Any cable capable of contacting the turret, strained connector, cracked optical window, or loose LiDAR mount.
- **Evidence to save:** Photo of LiDAR mount, optical window, and cable strain relief.
- **Recovery action:** Secure cables with strain relief, re-tighten mount, or clean window before powering on.
- **Authorization required (Yes/No):** No.
- **Whether it can be performed without powering the LiDAR motor:** Yes.

---

### Stage 2 — Raspberry Pi Preflight (Read-Only OS & Software Readiness)

**Stage Objective:** Verify Raspberry Pi 5 system health, USB/serial device enumeration, port permissions, absence of conflicting processes, Python/driver environment, and writable storage — **strictly via `READ-ONLY` commands** before any serial port is opened.

> **Important:** All commands below are **PROPOSED ONLY** and were NOT executed in preparing this plan.

---

#### Test ID: `P27-009`
- **Test name:** Raspberry Pi 5 Boot Stability, CPU Load, Memory, & Thermal Check
- **Test objective:** Verify the Raspberry Pi 5 booted cleanly with adequate free RAM, low idle CPU load, healthy temperature, and zero power under-voltage flags.
- **Why the test is necessary:** High CPU load or under-voltage throttling causes serial buffer overflows in `rplidar.py:iter_measures()` (`> max_buf_meas`), triggering silent scan restarts and corrupted captures.
- **Required hardware:** Raspberry Pi 5 (powered ON, motor isolation switch OFF).
- **Required software:** Raspberry Pi OS standard utilities (`uptime`, `free`, `vcgencmd` if available).
- **Preconditions:** Stage 0 & Stage 1 passed; SSH or local terminal session open on Pi 5.
- **Safety precautions:** Do not start any CartMate runtime service; motor isolation switch remains OFF.
- **Step-by-step procedure:**
  1. **Purpose:** Inspect uptime, load average, free RAM, CPU temperature, and Pi power throttling flags.
  2. Run the proposed `READ-ONLY` diagnostic commands individually.
  3. Record outputs in the preflight log.
- **Proposed command (if applicable):**
  - Classification: **`READ-ONLY`**
  ```bash
  uptime
  free -h
  vcgencmd get_throttled 2>/dev/null || echo "vcgencmd unavailable"
  vcgencmd measure_temp 2>/dev/null || cat /sys/class/thermal/thermal_zone0/temp
  ```
- **Expected result:** Idle 1-min load average `< 1.0`, ample free RAM (`>= 1 GiB` available on 4 GB Pi 5), `throttled=0x0` (no under-voltage or thermal throttling), CPU temperature `< 70 °C`.
- **PASS criteria:** System stable, `available` memory `>= 1 GiB`, idle load `< 1.5`, zero under-voltage bits (`0x0` if `vcgencmd` is installed).
- **FAIL criteria:** Under-voltage bits set (`0x50000` / `0x50005` etc.), runaway CPU load, critically low RAM, or thermal throttling.
- **Evidence to save:** Terminal transcript of command outputs.
- **Recovery action:** Stop unrelated background services or correct the Raspberry Pi 5 power supply before testing the LiDAR (note: LiDAR motor start increases USB current draw if USB-powered).
- **Authorization required (Yes/No):** No.
- **Whether it can be performed without powering the LiDAR motor:** Yes.

---

#### Test ID: `P27-010`
- **Test name:** USB Enumeration & LiDAR Serial Device Disambiguation
- **Test objective:** Confirm the RPLiDAR A1 USB-to-UART adapter enumerates on Linux and unambiguously identify its `/dev/ttyUSB*` and `/dev/serial/by-id/*` device paths (distinct from Arduino and ESP32).
- **Why the test is necessary:** CartMate may connect Arduino (`/dev/ttyACM0`), RPLiDAR A1 (`/dev/ttyUSB0`), and ESP32 (`/dev/ttyUSB1`). Opening the wrong serial device can fail communication or send unintended bytes to another microcontroller. Note: **USB enumeration alone does NOT prove the LiDAR sensor core is communicating.**
- **Required hardware:** Raspberry Pi 5 with RPLiDAR A1 USB adapter connected (motor isolation switch OFF).
- **Required software:** `lsusb`, `ls`, `dmesg` / `udevadm`.
- **Preconditions:** `P27-009` passed.
- **Safety precautions:** Do not open or write to any serial port in this test.
- **Step-by-step procedure:**
  1. **Purpose:** Enumerate USB devices, list `/dev/ttyUSB*`, `/dev/ttyACM*`, and `/dev/serial/by-id/*`, and inspect kernel driver attachment (`cp210x` / `ch341` / `ftdi_sio` — confirm actual chip on your unit).
  2. Execute the proposed `READ-ONLY` commands.
  3. Record the exact `/dev/serial/by-id/...` symlink and target `/dev/ttyUSBx` corresponding to the RPLiDAR A1 USB-UART adapter. (If multiple `/dev/ttyUSB*` devices exist and cannot be distinguished by VID:PID/product string, unplug only the non-LiDAR USB device or check `udevadm info` while tracking the labeled physical port from `P27-006`.)
- **Proposed command (if applicable):**
  - Classification: **`READ-ONLY`**
  ```bash
  lsusb
  ls -la /dev/ttyUSB* /dev/ttyACM* 2>/dev/null || true
  ls -la /dev/serial/by-id/ 2>/dev/null || true
  dmesg | grep -iE "ttyUSB|ttyACM|cp210|ch341|ftdi|usb.*disconnect|over-current" | tail -n 30
  ```
- **Expected result:** RPLiDAR A1 USB-UART bridge appears in `lsusb` (commonly Silicon Labs CP210x on genuine Slamtec A1 USB adapters — **confirm actual VID:PID on your hardware**), maps cleanly to a deterministic `/dev/serial/by-id/...` symlink pointing to e.g. `/dev/ttyUSB0`, with zero USB disconnect or over-current messages in `dmesg`.
- **PASS criteria:** Unique, unambiguous `/dev/ttyUSB*` and `/dev/serial/by-id/*` path identified for the RPLiDAR A1; zero USB over-current or repeated disconnect errors in `dmesg`.
- **FAIL criteria:** No USB-UART device detected, ambiguous port mapping between LiDAR and ESP32/Arduino, or USB over-current/disconnect errors in `dmesg`.
- **Evidence to save:** Full output of `lsusb`, `/dev/serial/by-id/`, and `dmesg` excerpt; recorded verified LiDAR device path.
- **Recovery action:** Re-check `P27-005`–`P27-006` (cable/port), verify kernel driver module availability (`cp210x`), or resolve USB port power before proceeding.
- **Authorization required (Yes/No):** No.
- **Whether it can be performed without powering the LiDAR motor:** Yes.

---

#### Test ID: `P27-011`
- **Test name:** Serial Device Permissions & Group Membership Check
- **Test objective:** Confirm the current Linux user has read/write permission on the verified LiDAR serial device node without needing `sudo`.
- **Why the test is necessary:** Missing `dialout` group membership causes `PermissionError` when opening `/dev/ttyUSB0`; running diagnostic tools under `sudo` is unnecessary and creates root-owned log files.
- **Required hardware:** Raspberry Pi 5 with verified LiDAR serial node from `P27-010`.
- **Required software:** Standard Linux `id`, `stat` / `ls`.
- **Preconditions:** `P27-010` passed and exact device path (e.g., `/dev/ttyUSB0`) identified.
- **Safety precautions:** Do not open the serial port yet.
- **Step-by-step procedure:**
  1. **Purpose:** Verify user group memberships (`dialout`) and device node permissions (`crw-rw----`).
  2. Run the proposed `READ-ONLY` commands (substituting the verified port from `P27-010`).
- **Proposed command (if applicable):**
  - Classification: **`READ-ONLY`**
  ```bash
  id
  ls -la /dev/ttyUSB0
  ```
- **Expected result:** Current user belongs to the group owning `/dev/ttyUSB0` (typically `dialout`) and the device has `rw` group permissions (`crw-rw----`).
- **PASS criteria:** User has direct read/write permissions to the verified LiDAR device node.
- **FAIL criteria:** User is not in `dialout` (or owning group) or device lacks `rw` permission.
- **Evidence to save:** Output of `id` and `ls -la` on the device node.
- **Recovery action:** Add user to `dialout` (`sudo usermod -aG dialout "$USER"` followed by re-login) and re-run `P27-011` before continuing.
- **Authorization required (Yes/No):** No.
- **Whether it can be performed without powering the LiDAR motor:** Yes.

---

#### Test ID: `P27-012`
- **Test name:** Active Process & Serial Port Lock Conflict Check
- **Test objective:** Confirm no CartMate process (`main.py`, `teleop_test.py`, `obstacle_detector`, `lidar_diagnostic.py`) or other program holds the LiDAR or Arduino serial ports open.
- **Why the test is necessary:** Concurrent readers on `/dev/ttyUSB0` corrupt 5-byte RPLiDAR packets (`New scan flags mismatch`, `Check bit not equal to 1`), and an active `main.py` or `teleop_test.py` process poses an unintended-control hazard.
- **Required hardware:** Raspberry Pi 5.
- **Required software:** `pgrep`, `fuser` or `lsof`.
- **Preconditions:** `P27-010` passed.
- **Safety precautions:** Do not start any CartMate services.
- **Step-by-step procedure:**
  1. **Purpose:** Verify zero conflicting CartMate processes and zero open file descriptors on `/dev/ttyUSB0` (and `/dev/ttyACM0` if present).
  2. Execute the proposed `READ-ONLY` commands.
- **Proposed command (if applicable):**
  - Classification: **`READ-ONLY`**
  ```bash
  pgrep -af "main\.py|teleop_test\.py|lidar_diagnostic\.py|obstacle_detector|rplidar" || echo "No conflicting CartMate processes"
  fuser -v /dev/ttyUSB0 2>&1 || true
  ```
- **Expected result:** Zero matching CartMate processes; zero processes holding `/dev/ttyUSB0`.
- **PASS criteria:** Both checks show no active conflicting process or port lock.
- **FAIL criteria:** Any CartMate control script is running or any process holds `/dev/ttyUSB0`.
- **Evidence to save:** Terminal transcript of both commands.
- **Recovery action:** Cleanly terminate the conflicting process (and verify why it was running, e.g. systemd auto-start) and re-run `P27-012`.
- **Authorization required (Yes/No):** No.
- **Whether it can be performed without powering the LiDAR motor:** Yes.

---

#### Test ID: `P27-013`
- **Test name:** Python Environment, Driver Import, & Diagnostic Utility Verification
- **Test objective:** Verify Python 3, `pyserial`, workspace-local `rplidar.py` import resolution, `tools/lidar_diagnostic.py` syntax/offline unit tests, and absence of unintended local modifications.
- **Why the test is necessary:** Ensures the Raspberry Pi uses the exact audited workspace `rplidar.py` (not an outdated site-packages copy) and that `tools/lidar_diagnostic.py` and its offline unit tests pass in the target Pi environment before live capture.
- **Required hardware:** Raspberry Pi 5.
- **Required software:** Python 3, `pyserial`, `/home/ruvi/cartmate/rplidar.py`, `/home/ruvi/cartmate/tools/lidar_diagnostic.py`, `/home/ruvi/cartmate/tests/test_lidar_diagnostic.py`.
- **Preconditions:** `P27-009` passed; working directory is `/home/ruvi/cartmate` (verify actual repo path on Pi).
- **Safety precautions:** Do not open any serial port or pass `--confirm-stationary-capture`.
- **Step-by-step procedure:**
  1. **Purpose:** Verify Python version, `serial` (`pyserial`) availability, `rplidar` module file path (must resolve to the CartMate workspace `rplidar.py`), `py_compile`, and offline unit tests.
  2. Run the proposed `READ-ONLY` commands.
- **Proposed command (if applicable):**
  - Classification: **`READ-ONLY`**
  ```bash
  cd /home/ruvi/cartmate
  python3 --version
  python3 -c "import serial, rplidar; print('pyserial:', serial.__version__); print('rplidar:', rplidar.__file__)"
  python3 -m py_compile tools/lidar_diagnostic.py tests/test_lidar_diagnostic.py
  python3 -m unittest tests/test_lidar_diagnostic.py -v
  ```
- **Expected result:** Python 3.10+ (or 3.11+ on Pi 5), `pyserial` imports cleanly, `rplidar.__file__` resolves to `<repo>/rplidar.py`, `py_compile` exits 0, and `tests/test_lidar_diagnostic.py` passes **12/12** offline mocked tests.
- **PASS criteria:** All imports resolve to the expected workspace driver; syntax check exits 0; 12/12 offline tests pass.
- **FAIL criteria:** Missing `pyserial`, `rplidar` resolves to a conflicting external package instead of workspace `rplidar.py`, or any offline test fails.
- **Evidence to save:** Full output of Python version, import paths, and `unittest` summary.
- **Recovery action:** Activate the correct Python virtual environment or install `pyserial` and verify `PYTHONPATH`/working directory before proceeding.
- **Authorization required (Yes/No):** No.
- **Whether it can be performed without powering the LiDAR motor:** Yes.

---

#### Test ID: `P27-014`
- **Test name:** Output Directory Permissions & Free Storage Verification
- **Test objective:** Confirm the `logs/` output directory is writable by the current user and sufficient free disk space exists for JSON reports, raw CSVs, and revolution CSVs across multiple captures.
- **Why the test is necessary:** Insufficient disk space or root-owned permissions in `logs/` causes report-write failures after capture completes (which, per Stage 7, could also mask a capture exception).
- **Required hardware:** Raspberry Pi 5.
- **Required software:** `df`, `ls`, `test`.
- **Preconditions:** `P27-013` passed.
- **Safety precautions:** Read-only check; do not delete existing shadow or diagnostic logs.
- **Step-by-step procedure:**
  1. **Purpose:** Check free disk space on the workspace filesystem and verify `logs/` directory ownership and writability.
  2. Run the proposed `READ-ONLY` commands.
- **Proposed command (if applicable):**
  - Classification: **`READ-ONLY`**
  ```bash
  cd /home/ruvi/cartmate
  df -h .
  ls -ld logs 2>/dev/null || echo "logs/ does not exist yet (will be created if parent is writable)"
  test -w . && echo "Workspace writable" || echo "Workspace NOT writable"
  ```
- **Expected result:** At least `>= 500 MiB` free storage (100-rev normal capture raw CSV is ~1–2 MiB; multi-run suite requires `< 20 MiB`), and `logs/` (or workspace root) is writable by the current user.
- **PASS criteria:** `>= 500 MiB` available space and verified write permission on `logs/` (or workspace root).
- **FAIL criteria:** `< 100 MiB` free space or non-writable directory permissions.
- **Evidence to save:** Output of `df -h` and `ls -ld`.
- **Recovery action:** Free disk space or fix directory ownership/permissions before starting hardware capture.
- **Authorization required (Yes/No):** No.
- **Whether it can be performed without powering the LiDAR motor:** Yes.

---

### Stage 3 — LiDAR Communication Test (Passive vs Active Separation)

**Stage Objective:** Progressively validate serial communication with the RPLiDAR A1:
1. **Passive Hardware Checks (`P27-015`, `P27-016`):** Read device info (`0x50`) and health status (`0x52`) **without starting the scan motor or laser**.
2. **Active LiDAR Motor Checks (`P27-017`, `P27-018`):** Verify controlled motor spin-up, normal motor stop, and A1 DTR idle-stop behavior.

> **Critical Engineering Note:** Successful USB enumeration in Stage 2 (`P27-010`) proves ONLY that the USB-to-UART bridge chip responded to the Linux kernel — it does **NOT** prove that the RPLiDAR A1 core is powered, wired properly on TX/RX, or communicating at `115200` baud.
> **Authorization Gate:** All tests in Stage 3 require **separate explicit hardware authorization** AND passing completion of Stages 0, 1, and 2.

---

#### Test ID: `P27-015`
- **Test name:** Passive LiDAR Serial Communication & Device Info Query (`get_info()`)
- **Test objective:** Open the verified LiDAR serial port and read RPLiDAR A1 model, firmware, hardware revision, and serial number via `get_info()` **without starting the scan motor**.
- **Why the test is necessary:** Establishes two-way UART communication (`TX`/`RX` at `115200` baud) with the RPLiDAR A1 core safely before energizing the rotating turret or laser diode.
- **Required hardware:** CartMate with Stage 0–2 verified; motor isolation switch OFF; wheels immobilized.
- **Required software:** Workspace `rplidar.py`, Python 3.
- **Preconditions:** Stages 0, 1, and 2 all PASS; separate hardware authorization granted; verified device path from `P27-010` (replace `/dev/ttyUSB0` if different).
- **Safety precautions:** Do NOT call `start_motor()`, `start()`, `iter_measures()`, or `iter_scans()`. Immediately `disconnect()` in `finally:`. Note that `rplidar.py:RPLidar.__init__()` opens `serial.Serial(...)` without calling `start_motor()`, and `rplidar.py:get_info()` calls `_read_response(20)` which has no timeout if the sensor hangs — be ready to press `Ctrl+C` if it does not return within 3 seconds.
- **Step-by-step procedure:**
  1. Confirm motor isolation switch is OFF and cart is immobilized.
  2. Run the proposed `PASSIVE HARDWARE CHECK` Python one-liner using the verified port from `P27-010`.
  3. Confirm the turret does NOT spin (or note immediately if opening the serial port toggles DTR low on the OS and causes brief spin — if so, immediately call `setDTR(True)` before disconnecting and document).
  4. Record returned `model`, `firmware`, `hardware`, and `serialnumber`.
- **Proposed command (if applicable):**
  - Classification: **`PASSIVE HARDWARE CHECK`** *(Requires separate hardware authorization; verify port path from `P27-010`)*
  ```bash
  cd /home/ruvi/cartmate && python3 -c "
  from rplidar import RPLidar
  lidar = RPLidar('/dev/ttyUSB0', baudrate=115200, timeout=1)
  try:
      if lidar._serial:
          lidar._serial.setDTR(True)
          lidar._serial.flushInput()
      print('INFO:', lidar.get_info())
  finally:
      lidar.disconnect()
  "
  ```
- **Expected result:** Command returns within `< 2 s` and prints a Python `dict` containing `'model'`, `'firmware'` tuple, `'hardware'`, and hex `'serialnumber'`, with the turret remaining stationary.
- **PASS criteria:** Valid `dict` returned by `get_info()` with non-empty fields; clean disconnect; zero exceptions; motor remains stopped.
- **FAIL criteria:** `RPLidarException` (`Descriptor length mismatch`, `Incorrect descriptor starting bytes`), serial permission/open error, hang requiring `Ctrl+C` (`> 5 s`), or string error returned instead of `dict`.
- **Evidence to save:** Full terminal output with `model`, `firmware`, `hardware`, and `serialnumber`.
- **Recovery action:** Verify `P27-010` port identity (confirm not connected to ESP32/Arduino), inspect TX/RX wiring (`P27-005`), and verify LiDAR core power before retrying.
- **Authorization required (Yes/No):** Yes.
- **Whether it can be performed without powering the LiDAR motor:** Yes (`setDTR(True)` explicitly holds the A1 motor OFF).

---

#### Test ID: `P27-016`
- **Test name:** Passive LiDAR Health Status Query (`get_health()`)
- **Test objective:** Query the RPLiDAR A1 internal self-diagnostic health state (`Good`, `Warning`, or `Error` + `error_code`) via `get_health()` without starting the scan motor.
- **Why the test is necessary:** Detects hardware Protection Stop (`Error`) or internal sensor warnings before attempting to spin the motor or emit laser pulses.
- **Required hardware:** CartMate with Stage 0–2 & `P27-015` verified; motor isolation switch OFF.
- **Required software:** Workspace `rplidar.py`, Python 3.
- **Preconditions:** `P27-015` passed; separate hardware authorization granted.
- **Safety precautions:** Hold `setDTR(True)` to prevent motor spin; disconnect cleanly in `finally:`; ready with `Ctrl+C` if `_read_response()` stalls.
- **Step-by-step procedure:**
  1. Execute the proposed `PASSIVE HARDWARE CHECK` command on the verified port.
  2. Inspect the returned `(status, error_code)` tuple.
- **Proposed command (if applicable):**
  - Classification: **`PASSIVE HARDWARE CHECK`** *(Requires separate hardware authorization; verify port path from `P27-010`)*
  ```bash
  cd /home/ruvi/cartmate && python3 -c "
  from rplidar import RPLidar
  lidar = RPLidar('/dev/ttyUSB0', baudrate=115200, timeout=1)
  try:
      if lidar._serial:
          lidar._serial.setDTR(True)
          lidar._serial.flushInput()
      print('HEALTH:', lidar.get_health())
  finally:
      lidar.disconnect()
  "
  ```
- **Expected result:** Prints `HEALTH: ('Good', 0)` within `< 2 s` while turret stays stopped.
- **PASS criteria:** `get_health()` returns `('Good', 0)` cleanly with zero exceptions.
- **FAIL criteria:** Returns `('Error', non-zero)` (Protection Stop), `('Warning', ...)` without investigation, raises `RPLidarException`, or hangs `> 5 s`.
- **Evidence to save:** Full terminal output showing `HEALTH: ('Good', 0)`.
- **Recovery action:** If `Error` is returned, inspect power supply voltage/current (`P27-005`) and mechanical turret freedom (`P27-008`); do NOT proceed to active motor start until health returns `('Good', 0)`.
- **Authorization required (Yes/No):** Yes.
- **Whether it can be performed without powering the LiDAR motor:** Yes.

---

#### Test ID: `P27-017`
- **Test name:** Active LiDAR Motor Start & Normal Stop Functional Check
- **Test objective:** Verify that `start_motor()` spins the RPLiDAR A1 turret smoothly without electrical brown-out or mechanical noise, and `stop_motor()` brings the turret to a complete stop.
- **Why the test is necessary:** Confirms the A1 motor drive circuit (`DTR` control), 5 V power budget under motor spin-up current, and mechanical bearings operate safely before running multi-revolution captures.
- **Required hardware:** CartMate (Stage 0–2 & `P27-015`–`P27-016` passed; motor isolation switch OFF; wheels immobilized).
- **Required software:** Workspace `rplidar.py`, Python 3.
- **Preconditions:** `P27-015` and `P27-016` PASS; separate **Active LiDAR Test authorization** granted.
- **Safety precautions:** Keep hands/face/cables clear of the rotating turret; do not stare directly into the laser emitter (Class 1 eye-safe per Slamtec A1 spec, still follow good laser hygiene); monitor Pi 5 stability and listen for abnormal scraping/grinding.
- **Step-by-step procedure:**
  1. Re-verify motor isolation switch is OFF and cart wheels are immobilized.
  2. Run the proposed `ACTIVE LiDAR TEST` command (spins motor for ~3 seconds, then executes `stop_motor()` + explicit `setDTR(True)` fallback + `disconnect()`).
  3. Visually and audibly confirm smooth spin-up, steady quiet rotation, and prompt deceleration to full stop on `stop_motor()`.
  4. Re-check `vcgencmd get_throttled` (`READ-ONLY`, separate step) to verify spin-up caused no Pi 5 under-voltage.
- **Proposed command (if applicable):**
  - Classification: **`ACTIVE LiDAR TEST`** *(Requires separate Active LiDAR authorization)*
  ```bash
  cd /home/ruvi/cartmate && python3 -c "
  import time
  from rplidar import RPLidar
  lidar = RPLidar('/dev/ttyUSB0', baudrate=115200, timeout=1)
  try:
      lidar.start_motor()
      print('Motor started; observing for 3.0 s...')
      time.sleep(3.0)
  finally:
      try:
          lidar.stop_motor()
          print('stop_motor() succeeded')
      except Exception as e:
          print('stop_motor() raised:', repr(e))
          if lidar._serial:
              lidar._serial.setDTR(True)
              print('A1 DTR fallback executed')
      finally:
          lidar.disconnect()
          print('Disconnected')
  "
  ```
- **Expected result:** Turret accelerates smoothly, rotates quietly for ~3 s, and decelerates to a complete stop immediately after `stop_motor()` and `disconnect()`. Pi 5 experiences zero under-voltage or USB resets.
- **PASS criteria:** Smooth rotation, clean `stop_motor()` and `disconnect()`, turret completely stationary after exit, zero Pi under-voltage/USB disconnect events.
- **FAIL criteria:** Turret fails to spin, wobbles/grinds, causes Pi 5 reboot/under-voltage, or continues spinning after script exits.
- **Evidence to save:** Terminal output, observation notes (acoustic/visual smoothness), and post-test `vcgencmd get_throttled` / `dmesg` check.
- **Recovery action:** If motor fails to stop, safely unplug LiDAR USB cable; investigate power supply or DTR wiring before running Stage 4.
- **Authorization required (Yes/No):** Yes.
- **Whether it can be performed without powering the LiDAR motor:** No (active LiDAR motor test).

---

#### Test ID: `P27-018`
- **Test name:** Active Motor Stop & Post-Disconnect A1 DTR Idle-State Verification
- **Test objective:** Verify that after `stop_motor()` + `disconnect()`, the RPLiDAR A1 remains stopped (does not auto-restart when the serial file descriptor closes on Linux) and that `get_health()` remains `('Good', 0)`.
- **Why the test is necessary:** On some Linux USB-UART drivers (`cp210x`/`HUPCL`), closing `/dev/ttyUSB0` can toggle DTR low and accidentally re-start an RPLiDAR A1 motor after `disconnect()`. This must be observed empirically on the actual Raspberry Pi 5 kernel.
- **Required hardware:** CartMate with `P27-017` passed.
- **Required software:** Workspace `rplidar.py`, Python 3.
- **Preconditions:** `P27-017` passed; separate **Active LiDAR Test authorization** granted.
- **Safety precautions:** Observe turret for 10 seconds after script exit; be ready to unplug USB if turret restarts unexpectedly.
- **Step-by-step procedure:**
  1. Immediately following `P27-017` (or after a short 2-second spin + `stop()` + `stop_motor()` + `disconnect()`), observe the turret physically for 10 full seconds after the Python process terminates.
  2. Confirm whether the turret remains completely stopped once `/dev/ttyUSB0` is closed.
  3. Run a follow-up passive `get_health()` check (`P27-016` command) to confirm the sensor remains `('Good', 0)` after a spin/stop cycle.
- **Proposed command (if applicable):**
  - Classification: **`ACTIVE LiDAR TEST`** *(Requires separate Active LiDAR authorization)*
  ```bash
  cd /home/ruvi/cartmate && python3 -c "
  import time
  from rplidar import RPLidar
  lidar = RPLidar('/dev/ttyUSB0', baudrate=115200, timeout=1)
  try:
      lidar.start_motor()
      time.sleep(2.0)
      lidar.stop()
      lidar.stop_motor()
  finally:
      lidar.disconnect()
  print('Exited; observe turret stationary for 10 s')
  "
  ```
- **Expected result:** Turret stops cleanly and remains stationary for the entire 10-second observation window after process exit; follow-up passive `get_health()` returns `('Good', 0)`.
- **PASS criteria:** Turret remains fully stopped after `disconnect()` (or any Linux HUPCL DTR-on-close behavior is explicitly documented with safe handling), and post-cycle health is `('Good', 0)`.
- **FAIL criteria:** Motor restarts uncontrollably on port close without documented mitigation, or post-cycle health reports `Error`.
- **Evidence to save:** Terminal transcript and 10-second post-disconnect physical observation log.
- **Recovery action:** If Linux `HUPCL` causes DTR to drop on `close()`, document the exact kernel/adapter behavior and verify `stty -F /dev/ttyUSB0 -hupcl` mitigation with supervisor review before extended testing.
- **Authorization required (Yes/No):** Yes.
- **Whether it can be performed without powering the LiDAR motor:** No.

---

### Stage 4 — Stationary Capture Test (`tools/lidar_diagnostic.py`)

**Stage Objective:** Verify CLI safety guardrails offline, execute a short 10-revolution smoke capture, and execute the full 100-revolution stationary baseline capture using `tools/lidar_diagnostic.py`.

#### 4.1 Verified CLI Arguments of `tools/lidar_diagnostic.py`
All arguments below are verified directly from `build_arg_parser()` in `tools/lidar_diagnostic.py` (lines 1024–1082):

| CLI Argument | Type / Default | Purpose |
|---|---|---|
| `--confirm-stationary-capture` | Flag (`store_true`, default `False`) | Mandatory explicit opt-in confirming cart is stationary and motor drivers are isolated; without it, utility exits with code `2` before opening any device. |
| `--port` | `str`, default `/dev/ttyUSB0` | RPLiDAR serial device path (use verified path from `P27-010`, e.g., `/dev/ttyUSB0` or `/dev/serial/by-id/...`). |
| `--baudrate` | `int`, default `115200` | UART baud rate passed to `RPLidar(...)`. |
| `--mode` | `str`, default `normal` | Scan mode. **Only `normal` (`0x20`) is supported.** Any other value (including `express`) is refused with exit code `2` in `main()` and `ValueError` in `run_stationary_capture()` before device/file access. |
| `--target-revolutions` | `int`, default `100` | Target count of **complete** revolutions to capture (must be `>= 1`). |
| `--max-duration-s` | `float`, default `45.0` | Maximum capture wall duration in seconds checked on every yielded measurement iteration (must be finite and `>= 0.0`; `0` disables duration cap). Cannot interrupt a blocked `rplidar.py:_read_response()` call. |
| `--max-buf-bytes` | `int`, default `6000` | Serial input buffer ceiling passed as `max_buf_meas` to `lidar.iter_measures(...)`. |
| `--report-json` | `str`, default `logs/lidar_diagnostic_report.json` | Output file path for structured JSON diagnostic report. |
| `--raw-csv` | `str`, default `logs/lidar_diagnostic_raw.csv` | Output file path for raw per-measurement CSV (empty string `""` disables). |
| `--rev-csv` | `str`, default `logs/lidar_diagnostic_revolutions.csv` | Output file path for per-revolution summary CSV (empty string `""` disables). |

#### 4.2 Complete 10-Step Capture Sequence & Hardware Authorization Boundary

| Step | Phase in `tools/lidar_diagnostic.py` | LiDAR Motor Active? | Separate Hardware Auth Required? |
|---:|---|:---:|:---:|
| 1 | **Preflight & CLI validation** (`main()` checks `--confirm-stationary-capture`, `--mode == "normal"`, `--target-revolutions >= 1`, finite `--max-duration-s >= 0`) | No | No |
| 2 | **Directory & CSV initialization + LiDAR open** (`os.makedirs`, open `raw_csv`, `RPLidar(port, baudrate, timeout=1)`, `flushInput()`) | No (serial open only) | Yes |
| 3 | **Motor start & scan start** (`lidar.iter_measures(scan_type="normal", max_buf_meas=...)` calls `start_motor()` then `start('normal')`) | **YES** | **YES** |
| 4 | **Measurement synchronization** (waits for first `new_scan=True` boundary; checks `max_duration_s` on every yielded sample) | **YES** | **YES** |
| 5 | **Pre-sync discard** (all samples with `new_scan=False` prior to first sync are logged with `phase="pre_sync", revolution_index=0` and counted in `pre_sync_discarded_measurements`) | **YES** | **YES** |
| 6 | **Revolution collection** (starts revolution timing at first `new_scan=True`, collects `POSITIVE`/`NO_RETURN_ZERO`/`INVALID` records until next `new_scan=True`) | **YES** | **YES** |
| 7 | **Completeness validation** (`_finalize_revolution()` → `summarize_revolution()` checks all 5 criteria; routes records strictly into complete vs incomplete populations) | **YES** | **YES** |
| 8 | **Capture termination** (stops on `complete_count >= target_revolutions`, `max_duration_s` exceeded, stream EOF, `KeyboardInterrupt`, or runtime exception) | **YES** | **YES** |
| 9 | **Cleanup (`finally:`)** (`_cleanup_lidar()`: `stop()` → `stop_motor()` → A1 `setDTR(True)` fallback if needed → `disconnect()`, then flush/close `raw_csv`) | **De-energizing** | **YES** |
| 10 | **Trailing finalization & report writing** (finalizes any partial `current_rev` as `trailing_incomplete`/`interrupted_incomplete`, builds report, writes JSON & rev CSV, prints summary, re-raises `original_exc` if any) | No (stopped) | No (post-stop) |

---

#### Test ID: `P27-019`
- **Test name:** Diagnostic Utility CLI Guardrails & Express-Mode Refusal Check
- **Test objective:** Verify on the Raspberry Pi 5 that invoking `tools/lidar_diagnostic.py` without `--confirm-stationary-capture` or with `--mode express` exits cleanly with code `2` without opening any serial port or creating output files.
- **Why the test is necessary:** Confirms the safety opt-in gate and Express-mode disablement work on the live target OS before any authorized capture is attempted.
- **Required hardware:** Raspberry Pi 5 (no LiDAR operation occurs).
- **Required software:** `tools/lidar_diagnostic.py`, Python 3.
- **Preconditions:** Stage 2 (`P27-013`) passed.
- **Safety precautions:** Do NOT include `--confirm-stationary-capture` with `--mode normal` in this test.
- **Step-by-step procedure:**
  1. Run `tools/lidar_diagnostic.py` with no arguments (expect exit code `2` and `REFUSED` message).
  2. Run `tools/lidar_diagnostic.py --confirm-stationary-capture --mode express --report-json /tmp/p27_express_should_not_exist.json` (expect exit code `2` and `REFUSED` message).
  3. Confirm `/tmp/p27_express_should_not_exist.json` was NOT created.
- **Proposed command (if applicable):**
  - Classification: **`READ-ONLY`** *(Verifies CLI refusal gates without opening hardware or creating files)*
  ```bash
  cd /home/ruvi/cartmate
  python3 tools/lidar_diagnostic.py; echo "exit_no_confirm=$?"
  python3 tools/lidar_diagnostic.py --confirm-stationary-capture --mode express --report-json /tmp/p27_express_should_not_exist.json; echo "exit_express=$?"
  test ! -e /tmp/p27_express_should_not_exist.json && echo "PASS: no file created"
  ```
- **Expected result:** Both invocations print `REFUSED:` and exit with code `2`; `/tmp/p27_express_should_not_exist.json` does not exist; LiDAR turret does not move.
- **PASS criteria:** `exit_no_confirm=2`, `exit_express=2`, zero files created, zero hardware activity.
- **FAIL criteria:** Either invocation exits `0`, attempts to open `/dev/ttyUSB0`, starts the LiDAR motor, or creates an output file.
- **Evidence to save:** Full terminal transcript.
- **Recovery action:** Stop immediately and audit `tools/lidar_diagnostic.py` before any hardware test.
- **Authorization required (Yes/No):** No.
- **Whether it can be performed without powering the LiDAR motor:** Yes.

---

#### Test ID: `P27-020`
- **Test name:** Short Stationary Smoke Capture (`10` Complete Revolutions, `normal` Mode)
- **Test objective:** Execute a brief (~3–5 s) stationary capture targeting 10 complete revolutions to verify end-to-end streaming, synchronization, completeness acceptance, cleanup, and file generation before the full 100-revolution baseline.
- **Why the test is necessary:** Catches port, baudrate, spin-up, or buffer issues rapidly with minimal runtime exposure before committing to a 100-revolution capture.
- **Required hardware:** CartMate (Stages 0–3 & `P27-019` passed; motor isolation switch OFF; wheels immobilized).
- **Required software:** `tools/lidar_diagnostic.py`, `rplidar.py`.
- **Preconditions:** Stages 0–3 & `P27-019` PASS; separate **Active LiDAR Test authorization** granted; verified port from `P27-010`.
- **Safety precautions:** Keep cart completely stationary and people clear of the LiDAR plane during capture; verify turret stops completely upon exit; be ready with `Ctrl+C` if capture stalls.
- **Step-by-step procedure:**
  1. Re-verify motor isolation switch is OFF and cart is stationary.
  2. Run the proposed `ACTIVE LiDAR TEST` command (replace `/dev/ttyUSB0` with verified port if different).
  3. Observe smooth turret spin, prompt completion (~2–6 seconds), clean human summary printout, and complete turret stop upon exit.
  4. Verify all three output files (`logs/p27_smoke_report.json`, `logs/p27_smoke_raw.csv`, `logs/p27_smoke_revs.csv`) exist.
- **Proposed command (if applicable):**
  - Classification: **`ACTIVE LiDAR TEST`** *(Requires separate Active LiDAR authorization)*
  ```bash
  cd /home/ruvi/cartmate && python3 tools/lidar_diagnostic.py \
    --confirm-stationary-capture \
    --port /dev/ttyUSB0 \
    --baudrate 115200 \
    --mode normal \
    --target-revolutions 10 \
    --max-duration-s 20.0 \
    --max-buf-bytes 6000 \
    --report-json logs/p27_smoke_report.json \
    --raw-csv logs/p27_smoke_raw.csv \
    --rev-csv logs/p27_smoke_revs.csv
  ```
- **Expected result:** Command exits `0`, prints summary with `stop_reason=target_revolutions_reached`, `captured_complete_revolutions=10`, `capture_exception=None`, zero cleanup errors, and turret comes to a full stop.
- **PASS criteria:** Exit code `0`; `captured_complete_revolutions == 10`; `stop_reason == "target_revolutions_reached"`; `cleanup_status.errors == []`; turret stopped on exit; all 3 output files written.
- **FAIL criteria:** Non-zero exit, timeout (`max_duration_reached`) with `< 10` complete revolutions, capture exception, cleanup failure, or turret remains spinning.
- **Evidence to save:** Terminal transcript plus `logs/p27_smoke_report.json`, `logs/p27_smoke_raw.csv`, and `logs/p27_smoke_revs.csv`.
- **Recovery action:** Inspect JSON `stop_reason`, `capture_exception`, `cleanup_status`, and `revolutions[].rejection_reasons`; do not proceed to `P27-021` until root cause is understood.
- **Authorization required (Yes/No):** Yes.
- **Whether it can be performed without powering the LiDAR motor:** No.

---

#### Test ID: `P27-021`
- **Test name:** Full 100-Revolution Stationary Baseline Capture (`normal` Mode `0x20`)
- **Test objective:** Capture `>= 100` validated complete revolutions in `normal` mode (`0x20`) while CartMate remains stationary in a clear indoor environment to establish the Phase 2.7 hardware diagnostic baseline.
- **Why the test is necessary:** Provides statistically significant sample size (`>= 100` complete revolutions, typically ~13–20 seconds at ~5.5–8 Hz) to evaluate scan frequency stability, angular gap statistics, 5-degree histogram coverage, optical return quality, and buffer stability.
- **Required hardware:** CartMate (Stages 0–3 & `P27-020` passed; motor isolation switch OFF; wheels immobilized).
- **Required software:** `tools/lidar_diagnostic.py`, `rplidar.py`.
- **Preconditions:** `P27-020` PASS; separate **Active LiDAR Test authorization** granted; room environment static (no people walking through the LiDAR plane during capture).
- **Safety precautions:** Keep cart stationary and personnel outside the LiDAR scan plane throughout the ~15–25 s capture; confirm turret stops completely upon exit.
- **Step-by-step procedure:**
  1. Confirm environment is static (no moving people/doors in scan plane), cart is chocked/stationary, and motor isolation switch is OFF.
  2. Execute the proposed `ACTIVE LiDAR TEST` command.
  3. Observe steady spin and clean termination with exit code `0`.
  4. Verify turret is completely stopped and save terminal output plus all 3 artifacts for Stages 5 and 6 offline validation.
- **Proposed command (if applicable):**
  - Classification: **`ACTIVE LiDAR TEST`** *(Requires separate Active LiDAR authorization)*
  ```bash
  cd /home/ruvi/cartmate && python3 tools/lidar_diagnostic.py \
    --confirm-stationary-capture \
    --port /dev/ttyUSB0 \
    --baudrate 115200 \
    --mode normal \
    --target-revolutions 100 \
    --max-duration-s 45.0 \
    --max-buf-bytes 6000 \
    --report-json logs/p27_baseline_report.json \
    --raw-csv logs/p27_baseline_raw.csv \
    --rev-csv logs/p27_baseline_revs.csv
  ```
- **Expected result:** Exits `0` in ~12–25 s with `captured_complete_revolutions == 100`, `captured_100_complete_revolutions == True`, `target_complete_revolutions_met == True`, `stop_reason == "target_revolutions_reached"`, `capture_exception == None`, `cleanup_status.errors == []`, and turret fully stopped.
- **PASS criteria:** Exit code `0`; `captured_100_complete_revolutions is True`; `stop_reason == "target_revolutions_reached"`; clean teardown (`cleanup_status.errors == []`); all 3 output files saved.
- **FAIL criteria:** Fails to reach 100 complete revolutions within 45 s, raises capture exception, cleanup errors occur, or turret does not stop.
- **Evidence to save:** Terminal transcript, `logs/p27_baseline_report.json`, `logs/p27_baseline_raw.csv`, `logs/p27_baseline_revs.csv`, and timestamped room-layout photo/notes.
- **Recovery action:** Inspect report `revolutions` and `rejection_reasons` (e.g., check if buffer overflows or spin-up instability caused excessive incomplete revolutions); resolve before proceeding to Stage 8.
- **Authorization required (Yes/No):** Yes.
- **Whether it can be performed without powering the LiDAR motor:** No.

---

### Stage 5 — Diagnostic Measurement Validation (Offline Analysis of Stage 4 Baseline)

**Stage Objective:** Rigorously validate the measurement populations, synchronization behavior, completeness classifications, angular coverage, and signal quality recorded in `logs/p27_baseline_report.json`, `logs/p27_baseline_raw.csv`, and `logs/p27_baseline_revs.csv` against the documented thresholds in `tools/lidar_diagnostic.py`.

> **Engineering Rule:** Do **NOT** relax or modify thresholds in `tools/lidar_diagnostic.py` merely to make a hardware test pass. If observed hardware measurements fail a completeness threshold, diagnose the physical/driver cause honestly.

#### 5.1 Actual Documented Thresholds in `tools/lidar_diagnostic.py` (Lines 66–98)

| Constant | Value | Meaning / Evaluation Basis |
|---|---:|---|
| `MIN_COMPLETE_REV_MEASUREMENTS` | `120` | Minimum raw measurements per revolution |
| `MIN_COMPLETE_REV_VALID_ANGLES` | `120` | Minimum valid-angle slots (`POSITIVE` + `NO_RETURN_ZERO`) per revolution |
| `MIN_COMPLETE_REV_POSITIVE_COUNT` | `1` | Minimum positive-distance (`d > 0`) returns per revolution |
| `MIN_COMPLETE_REV_ANGULAR_SPAN_DEG` | `300.0°` | Minimum circular span `360.0 - all_valid_max_angular_gap_deg` across all valid-angle slots |
| `MAX_COMPLETE_REV_CIRCULAR_GAP_DEG` | `60.0°` | Maximum allowable circular gap across all valid-angle slots |
| `MIN_COMPLETE_REV_DURATION_S` | `0.05 s` | Minimum revolution duration (`20.0 Hz` upper bound) |
| `MAX_COMPLETE_REV_DURATION_S` | `0.50 s` | Maximum revolution duration (`2.0 Hz` lower bound) |
| `STARTUP_REVOLUTION_WINDOW` | `2` | Synchronized revolutions `1..2` failing completeness are classified `startup_partial` |
| `HISTOGRAM_BIN_DEG` / `HISTOGRAM_BIN_COUNT` | `5.0°` / `72` | 72 contiguous 5-degree bins spanning `[0°, 360°)` |

---

#### Test ID: `P27-022`
- **Test name:** Stage 5A — Synchronization & Pre-Sync Discard Validation
- **Test objective:** Verify from `logs/p27_baseline_raw.csv` and `logs/p27_baseline_report.json` that all measurements preceding the first `new_scan=1` were discarded into `pre_sync`, revolution 1 started exactly at the first `new_scan=1`, and every complete revolution has valid opening and closing synchronization boundaries.
- **Why the test is necessary:** Ensures initial mid-revolution fragments and motor spin-up latency never distort revolution 1 duration, scan frequency, or complete-revolution counts.
- **Required hardware:** None (offline analysis of Stage 4 files).
- **Required software:** Python 3, saved artifacts from `P27-021`.
- **Preconditions:** `P27-021` completed and `logs/p27_baseline_report.json` + `logs/p27_baseline_raw.csv` exist.
- **Safety precautions:** Read-only file inspection only.
- **Step-by-step procedure:**
  1. Run the proposed `READ-ONLY` Python validation script over `logs/p27_baseline_raw.csv` and `logs/p27_baseline_report.json`.
  2. Verify every row before the first `new_scan == 1` has `phase == "pre_sync"` and `revolution_index == 0`.
  3. Verify the count of `pre_sync` rows equals `report["pre_sync_discarded_measurements"]`.
  4. Verify the first `phase == "synced"` row has `new_scan == 1`, `revolution_index == 1`, and its timestamp matches `revolutions[0]["timestamp_start_monotonic"]` (within `0.0005 s` rounding).
  5. Verify every revolution where `is_complete_revolution == True` has `started_at_sync == True` and `ended_at_sync == True`.
- **Proposed command (if applicable):**
  - Classification: **`READ-ONLY`**
  ```bash
  cd /home/ruvi/cartmate && python3 -c "
  import csv, json
  report = json.load(open('logs/p27_baseline_report.json'))
  with open('logs/p27_baseline_raw.csv', newline='') as f:
      rows = list(csv.DictReader(f))
  pre = [r for r in rows if r['phase'] == 'pre_sync']
  synced = [r for r in rows if r['phase'] == 'synced']
  assert all(r['new_scan'] == '0' and r['revolution_index'] == '0' for r in pre)
  assert len(pre) == report['pre_sync_discarded_measurements']
  assert synced and synced[0]['new_scan'] == '1' and synced[0]['revolution_index'] == '1'
  first_sync_t = float(synced[0]['timestamp_monotonic'])
  assert abs(first_sync_t - report['revolutions'][0]['timestamp_start_monotonic']) < 1e-3
  for rev in report['revolutions']:
      if rev['is_complete_revolution']:
          assert rev['started_at_sync'] and rev['ended_at_sync']
  print(f'PASS 5A: pre_sync={len(pre)}, first_sync_t={first_sync_t:.4f}, complete={report[\"captured_complete_revolutions\"]}')
  "
  ```
- **Expected result:** Script prints `PASS 5A:` with exact match between CSV pre-sync rows, JSON `pre_sync_discarded_measurements`, first sync timestamp, and complete-revolution boundary flags.
- **PASS criteria:** All assertions pass cleanly.
- **FAIL criteria:** Any `pre_sync` row carries `new_scan=1`, count mismatch between CSV and JSON, first synced row lacks `new_scan=1`, or any complete revolution lacks opening/closing sync.
- **Evidence to save:** Terminal verification transcript.
- **Recovery action:** Investigate raw CSV rows around the first `new_scan=1` transition and report anomaly before continuing.
- **Authorization required (Yes/No):** No.
- **Whether it can be performed without powering the LiDAR motor:** Yes.

---

#### Test ID: `P27-023`
- **Test name:** Stage 5B — Measurement Counts & 4-Population Reconciliation Validation
- **Test objective:** Verify exact arithmetic reconciliation across all four measurement populations (`all_observed_measurements`, `pre_sync_measurements`, `complete_revolutions_measurements`, `incomplete_revolutions_measurements`) and all four sub-categories (`total_raw_measurements`, `positive_distance_measurements`, `zero_distance_no_return_measurements`, `invalid_measurements`).
- **Why the test is necessary:** Proves zero dropped, double-counted, or silently leaked measurements between populations.
- **Required hardware:** None.
- **Required software:** Python 3, `logs/p27_baseline_report.json`, `logs/p27_baseline_raw.csv`.
- **Preconditions:** `P27-021` completed.
- **Safety precautions:** Read-only file inspection.
- **Step-by-step procedure:**
  1. Inspect `measurement_populations` in `logs/p27_baseline_report.json`.
  2. Verify `all_observed[k] == pre_sync[k] + complete[k] + incomplete[k]` for every category `k` (`total_raw`, `positive`, `zero`, `invalid`).
  3. Verify `total_raw == positive + zero + invalid` inside each population.
  4. Verify `all_observed.total_raw_measurements` equals the exact data-row count of `logs/p27_baseline_raw.csv`.
  5. Verify `complete_revolutions_measurements.total_raw_measurements` equals the sum of `total_measurements` over all complete revolutions in `revolutions[]`.
- **Proposed command (if applicable):**
  - Classification: **`READ-ONLY`**
  ```bash
  cd /home/ruvi/cartmate && python3 -c "
  import csv, json
  r = json.load(open('logs/p27_baseline_report.json'))
  p = r['measurement_populations']
  keys = ('total_raw_measurements', 'positive_distance_measurements', 'zero_distance_no_return_measurements', 'invalid_measurements')
  for k in keys:
      lhs = p['all_observed_measurements'][k]
      rhs = p['pre_sync_measurements'][k] + p['complete_revolutions_measurements'][k] + p['incomplete_revolutions_measurements'][k]
      assert lhs == rhs, f'Mismatch on {k}: {lhs} != {rhs}'
  for name, pop in p.items():
      assert pop['total_raw_measurements'] == pop['positive_distance_measurements'] + pop['zero_distance_no_return_measurements'] + pop['invalid_measurements'], name
  with open('logs/p27_baseline_raw.csv', newline='') as f:
      csv_rows = sum(1 for _ in csv.DictReader(f))
  assert csv_rows == p['all_observed_measurements']['total_raw_measurements']
  cmp_sum = sum(rev['total_measurements'] for rev in r['revolutions'] if rev['is_complete_revolution'])
  inc_sum = sum(rev['total_measurements'] for rev in r['revolutions'] if not rev['is_complete_revolution'])
  assert cmp_sum == p['complete_revolutions_measurements']['total_raw_measurements']
  assert inc_sum == p['incomplete_revolutions_measurements']['total_raw_measurements']
  print('PASS 5B: All 4 populations & CSV rows reconcile exactly:', p['all_observed_measurements']['total_raw_measurements'])
  "
  ```
- **Expected result:** All assertions pass with zero discrepancies.
- **PASS criteria:** Exact equality on every sub-category, population sum, revolution sum, and raw CSV row count.
- **FAIL criteria:** Any off-by-one or arithmetic mismatch.
- **Evidence to save:** Printed population breakdown and verification output.
- **Recovery action:** Flag software accounting defect immediately and halt progression until resolved.
- **Authorization required (Yes/No):** No.
- **Whether it can be performed without powering the LiDAR motor:** Yes.

---

#### Test ID: `P27-024`
- **Test name:** Stage 5C — Multi-Criteria Revolution Completeness Validation
- **Test objective:** Independently verify every revolution in `logs/p27_baseline_report.json` against all completeness criteria (`total >= 120`, `valid_angle_count >= 120`, `positive >= 1`, `angular_span_deg >= 300.0`, `all_valid_max_angular_gap_deg <= 60.0`, `0.05 <= duration_s <= 0.50`, `started_at_sync`, `ended_at_sync`, not interrupted) and inspect any incomplete/startup/trailing classifications.
- **Why the test is necessary:** Confirms that accepted complete revolutions truly satisfy every documented criterion and reveals whether hardware/driver issues (spin-up stalls, buffer-overflow truncations, packet drops) caused high rejection rates.
- **Required hardware:** None.
- **Required software:** Python 3, `logs/p27_baseline_report.json`.
- **Preconditions:** `P27-021` completed.
- **Safety precautions:** Read-only inspection.
- **Step-by-step procedure:**
  1. Run the proposed `READ-ONLY` verification script over `report["revolutions"]`.
  2. Confirm every `is_complete_revolution == True` entry has `rejection_reasons == []`, `classification == "complete"`, and meets all 8 threshold bounds recorded in `report["completeness_criteria"]`.
  3. Confirm every `is_complete_revolution == False` entry has non-empty `rejection_reasons` and valid classification (`startup_partial`, `incomplete`, `trailing_incomplete`, or `interrupted_incomplete`).
  4. Review the ratio of complete to total synchronized revolutions and document the cause of every incomplete revolution (e.g., expected spin-up `startup_partial` on rev 1 vs unexpected mid-capture `incomplete` splits from buffer overflow).
- **Proposed command (if applicable):**
  - Classification: **`READ-ONLY`**
  ```bash
  cd /home/ruvi/cartmate && python3 -c "
  import json
  r = json.load(open('logs/p27_baseline_report.json'))
  c = r['completeness_criteria']
  for rev in r['revolutions']:
      if rev['is_complete_revolution']:
          assert rev['classification'] == 'complete' and rev['rejection_reasons'] == []
          assert rev['started_at_sync'] and rev['ended_at_sync']
          assert rev['total_measurements'] >= c['min_measurements']
          assert rev['valid_angle_count'] >= c['min_valid_angles']
          assert rev['positive_distance_count'] >= c['min_positive_returns']
          assert rev['angular_span_deg'] >= c['min_angular_span_deg']
          assert rev['all_valid_max_angular_gap_deg'] <= c['max_all_valid_circular_gap_deg']
          assert c['min_duration_s'] <= rev['duration_s'] <= c['max_duration_s']
      else:
          assert len(rev['rejection_reasons']) > 0
          assert rev['classification'] in ('startup_partial', 'incomplete', 'trailing_incomplete', 'interrupted_incomplete')
  print('PASS 5C: complete=', r['captured_complete_revolutions'], 'incomplete=', r['captured_incomplete_revolutions'], 'breakdown=', r['incomplete_revolution_breakdown'])
  for rev in r['revolutions']:
      if not rev['is_complete_revolution']:
          print('  Incomplete rev', rev['revolution_index'], rev['classification'], rev['rejection_reasons'])
  "
  ```
- **Expected result:** All assertions pass; `captured_complete_revolutions == 100`; at most a few `startup_partial` revolutions at startup (rev 1–2) and minimal or zero mid-capture `incomplete` revolutions.
- **PASS criteria:** 100% agreement between `is_complete_revolution` and `completeness_criteria`; `captured_100_complete_revolutions is True`; every incomplete revolution's `rejection_reasons` is documented and physically/driver-explained (excessive mid-capture truncation rate must be investigated rather than ignored).
- **FAIL criteria:** Any complete revolution violates a documented threshold, an incomplete revolution has empty `rejection_reasons`, or persistent mid-capture incomplete revolutions prevent reliable 100-rev acquisition.
- **Evidence to save:** Verification output and list of any incomplete revolutions with their `rejection_reasons`.
- **Recovery action:** If frequent mid-capture `incomplete` revolutions occur, check Pi CPU load (`P27-009`), USB cable (`P27-006`), `dmesg` errors, and buffer overflow warnings; do NOT lower thresholds.
- **Authorization required (Yes/No):** No.
- **Whether it can be performed without powering the LiDAR motor:** Yes.

---

#### Test ID: `P27-025`
- **Test name:** Stage 5D — Angular Distribution, 5-Degree Histogram, & Gap Validation
- **Test objective:** Evaluate the 72-bin `angular_histogram_5deg` (complete revolutions only), angular coverage, empty positive bins / missing sectors, uneven point distribution, and circular angular gaps (`angular_gap_summary_deg`).
- **Why the test is necessary:** Distinguishes true physical cart obstructions (frame uprights, Raspberry Pi enclosure, cables) or open-space range dropouts (`distance == 0`) from optical/sensor defects or uneven angular sampling, and establishes baseline gap statistics relevant to CartMate's downstream 10° coverage validator.
- **Required hardware:** None.
- **Required software:** Python 3, `logs/p27_baseline_report.json`.
- **Preconditions:** `P27-021` completed.
- **Safety precautions:** Read-only inspection.
- **Step-by-step procedure:**
  1. Run the proposed `READ-ONLY` analysis script on `logs/p27_baseline_report.json`.
  2. Verify `angular_histogram_5deg_population == "complete_revolutions_only"`, exactly 72 bins covering `[0°, 360°)` in `5.0°` increments, and histogram positive + zero totals equal `complete_revolutions_measurements` positive + zero totals.
  3. List all bins with `positive_count == 0` (completely shadowed or out-of-range positive sectors) and bins with high zero-distance fraction (`zero_distance_count / total_in_bin > 0.25`) or anomalously low `total_in_bin` (potential sampling dropout).
  4. Record `angular_gap_summary_deg` (`max`, `mean`, `median`, `p90`, `p95`) and compare against physical room layout and cart hardware around the turret plane.
- **Proposed command (if applicable):**
  - Classification: **`READ-ONLY`**
  ```bash
  cd /home/ruvi/cartmate && python3 -c "
  import json
  r = json.load(open('logs/p27_baseline_report.json'))
  assert r['angular_histogram_5deg_population'] == 'complete_revolutions_only'
  bins = r['angular_histogram_5deg']
  assert len(bins) == 72
  cmp_m = r['measurement_populations']['complete_revolutions_measurements']
  assert sum(b['positive_count'] for b in bins) == cmp_m['positive_distance_measurements']
  assert sum(b['zero_distance_count'] for b in bins) == cmp_m['zero_distance_no_return_measurements']
  empty_pos = [b for b in bins if b['positive_count'] == 0]
  empty_all = [b for b in bins if b['total_in_bin'] == 0]
  print('PASS 5D: 72 bins reconciled; empty_pos_bins=', len(empty_pos), 'empty_total_bins=', len(empty_all))
  print('Gaps (complete):', r['angular_gap_summary_deg'])
  for b in empty_pos:
      print(f\"  Empty pos bin [{b['bin_start_deg']:.0f}-{b['bin_end_deg']:.0f} deg]: zero={b['zero_distance_count']}\")
  "
  ```
- **Expected result:** Histogram reconciles cleanly with complete-revolution counts; `empty_total_bins` is 0 (or corresponds strictly to physical obstructions/known dropouts); `empty_pos_bins` and `angular_gap_summary_deg` are physically consistent with the cart structure and test room.
- **PASS criteria:** Exact 72-bin reconciliation with `complete_revolutions_only`; all missing positive sectors and large angular gaps are documented and physically accounted for (note: physical blind-spot mapping/offset calibration is deferred to Phase 2.8, NOT resolved here).
- **FAIL criteria:** Histogram fails to reconcile with `complete_revolutions_measurements`, unexplained 360° sampling dead zones (`total_in_bin == 0`) appear without physical explanation, or sensor fails to cover all unobstructed room walls.
- **Evidence to save:** Histogram summary, list of empty/high-zero bins, and `angular_gap_summary_deg` table.
- **Recovery action:** Inspect optical window (`P27-008`) and room obstructions if unexplained dead sectors exist.
- **Authorization required (Yes/No):** No.
- **Whether it can be performed without powering the LiDAR motor:** Yes.

---

#### Test ID: `P27-026`
- **Test name:** Stage 5E — Measurement Quality, Proportions, & Inter-Revolution Repeatability Validation
- **Test objective:** Evaluate `quality_distribution`, positive vs zero-distance vs invalid proportions, `scan_frequency_hz`, and `complete_revolution_point_variation` (min/max/mean/stdev and duplicate angles) across the 100 complete revolutions.
- **Why the test is necessary:** Verifies healthy laser pulse return strength (`quality`), acceptable optical return fraction, zero unexplained invalid/corrupt measurements, and stable per-revolution point counts and spin rate.
- **Required hardware:** None.
- **Required software:** Python 3, `logs/p27_baseline_report.json`.
- **Preconditions:** `P27-021` completed.
- **Safety precautions:** Read-only inspection.
- **Step-by-step procedure:**
  1. Run the proposed `READ-ONLY` summary inspection script.
  2. Verify `quality_distribution` is non-null (expected in `normal` mode `0x20`), has `population == "complete_revolutions_only"`, and `count == complete_revolutions_measurements.positive_distance_measurements`.
  3. Record `quality` `min`/`max`/`mean`/`median`, `below_10_count`, and `ge_10_count` (relevant because `LidarScanSnapshot` uses `DEFAULT_LIDAR_MIN_QUALITY = 10` downstream).
  4. Record `positive_fraction`, `zero_distance_fraction`, `invalid_measurements`, `scan_frequency_hz`, and `complete_revolution_point_variation` (`total_stdev`, `positive_stdev`, `total_duplicate_angles`).
- **Proposed command (if applicable):**
  - Classification: **`READ-ONLY`**
  ```bash
  cd /home/ruvi/cartmate && python3 -c "
  import json
  r = json.load(open('logs/p27_baseline_report.json'))
  q = r['quality_distribution']
  cmp_m = r['measurement_populations']['complete_revolutions_measurements']
  assert q is not None and q['population'] == 'complete_revolutions_only'
  assert q['count'] == cmp_m['positive_distance_measurements']
  assert r['scan_frequency_hz']['population'] == 'complete_revolutions_only'
  assert r['complete_revolution_point_variation']['population'] == 'complete_revolutions_only'
  print('PASS 5E:')
  print('  Quality:', q)
  print('  Complete pops:', cmp_m)
  print('  Frequency (Hz):', r['scan_frequency_hz'])
  print('  Point variation:', r['complete_revolution_point_variation'])
  "
  ```
- **Expected result:** `quality_distribution` is populated (in `normal` mode, RPLiDAR A1 6-bit pulse quality values are integers in `0..63`, typically mostly `>= 10` on matte indoor walls), `invalid_measurements == 0`, and scan frequency + point counts show tight, steady variation across the 100 revolutions.
- **PASS criteria:** `quality_distribution` present and reconciled with complete-revolution positive counts; `invalid_measurements == 0` (or any non-zero invalid count fully diagnosed); steady spin frequency and positive return rates consistent with indoor environment.
- **FAIL criteria:** `quality_distribution` is `None` in `normal` mode, high `invalid_measurements`, predominantly zero-quality/zero-distance returns in an enclosed room, or erratic spin frequency instability.
- **Evidence to save:** Printed Stage 5E metrics table for inclusion in the Phase 2.7 test report.
- **Recovery action:** Clean optical window (`P27-008`), verify ambient sunlight/reflective glass interference, and check 5 V power stability (`P27-005`, `P27-009`).
- **Authorization required (Yes/No):** No.
- **Whether it can be performed without powering the LiDAR motor:** Yes.

---

### Stage 6 — Output File Validation (JSON & CSV Schema Verification)

**Stage Objective:** Validate that every generated file (`report_json`, `raw_csv`, `rev_csv`) conforms exactly to the real schemas implemented in `tools/lidar_diagnostic.py`, contains valid monotonic timestamps, and shows zero contamination of complete-only statistics by incomplete or pre-sync data.

#### 6.1 Exact Expected JSON Schema (Verified from `tools/lidar_diagnostic.py:538-634`)
```json
{
  "tool": "CartMate Phase 2.6.B Stationary Raw LiDAR Diagnostic",
  "observational_only": true,
  "authorizes_movement": false,
  "port": "/dev/ttyUSB0",
  "scan_mode": "normal",
  "supported_scan_modes": ["normal"],
  "express_mode_supported": false,
  "capture_duration_s": 14.8231,
  "stop_reason": "target_revolutions_reached",
  "capture_exception": null,
  "cleanup_status": {
    "scan_stop_attempted": true,
    "scan_stop_ok": true,
    "motor_stop_attempted": true,
    "motor_stop_ok": true,
    "a1_dtr_fallback_attempted": false,
    "a1_dtr_fallback_ok": false,
    "disconnect_attempted": true,
    "disconnect_ok": true,
    "errors": []
  },
  "driver_limitations": ["... (4 documented strings) ..."],
  "completeness_criteria": {
    "require_opening_and_closing_sync": true,
    "min_measurements": 120,
    "min_valid_angles": 120,
    "min_positive_returns": 1,
    "min_angular_span_deg": 300.0,
    "max_all_valid_circular_gap_deg": 60.0,
    "min_duration_s": 0.05,
    "max_duration_s": 0.5,
    "startup_revolution_window": 2,
    "notes": "..."
  },
  "target_complete_revolutions": 100,
  "pre_sync_discarded_measurements": 42,
  "captured_total_revolutions": 101,
  "captured_complete_revolutions": 100,
  "captured_incomplete_revolutions": 1,
  "captured_100_complete_revolutions": true,
  "target_complete_revolutions_met": true,
  "startup_partial_revolutions": [1],
  "incomplete_revolution_breakdown": {
    "startup_partial": 1,
    "incomplete": 0,
    "trailing_incomplete": 0,
    "interrupted_incomplete": 0
  },
  "measurement_populations": {
    "all_observed_measurements": {"population": "all_observed_measurements", "total_raw_measurements": 0, "positive_distance_measurements": 0, "zero_distance_no_return_measurements": 0, "invalid_measurements": 0, "positive_fraction": 0.0, "zero_distance_fraction": 0.0, "invalid_fraction": 0.0},
    "pre_sync_measurements": {"population": "pre_sync_discarded_before_first_new_scan", "...": "..."},
    "complete_revolutions_measurements": {"population": "complete_revolutions_only", "revolution_count": 100, "...": "..."},
    "incomplete_revolutions_measurements": {"population": "incomplete_revolutions_only", "revolution_count": 1, "breakdown_by_classification": {"...": 0}, "...": "..."}
  },
  "scan_frequency_hz": {"population": "complete_revolutions_only", "mean": 0.0, "median": 0.0, "min": 0.0, "max": 0.0},
  "complete_revolution_point_variation": {"population": "complete_revolutions_only", "total_min": 0, "total_max": 0, "total_mean": 0.0, "total_stdev": 0.0, "positive_min": 0, "positive_max": 0, "positive_mean": 0.0, "positive_stdev": 0.0, "total_duplicate_angles": 0},
  "angular_gap_summary_deg": {"population": "complete_revolutions_only", "max": 0.0, "mean": 0.0, "median": 0.0, "p90": 0.0, "p95": 0.0},
  "quality_distribution": {"population": "complete_revolutions_only", "count": 0, "min": 0, "max": 0, "mean": 0.0, "median": 0.0, "below_10_count": 0, "ge_10_count": 0},
  "angular_histogram_5deg_population": "complete_revolutions_only",
  "angular_histogram_5deg": [{"bin_start_deg": 0.0, "bin_end_deg": 5.0, "positive_count": 0, "zero_distance_count": 0, "total_in_bin": 0}],
  "revolutions": ["... per-revolution summaries matching summarize_revolution() ..."]
}
```

#### 6.2 Exact Expected CSV Headers (Verified from `tools/lidar_diagnostic.py:335-369, 828-837`)
- **Raw CSV (`--raw-csv`):** `phase,revolution_index,timestamp_monotonic,new_scan,quality,angle_deg,distance_mm,category`
- **Revolution CSV (`--rev-csv`):** `revolution_index,started_at_sync,ended_at_sync,timestamp_start_monotonic,timestamp_end_monotonic,duration_s,instant_hz,total_measurements,valid_angle_count,positive_distance_count,zero_distance_count,invalid_count,positive_ratio,duplicate_angle_count,angular_span_deg,all_valid_max_angular_gap_deg,all_valid_max_gap_endpoints_deg,max_angular_gap_deg,max_gap_endpoints_deg,mean_angular_gap_deg,median_angular_gap_deg,p90_angular_gap_deg,p95_angular_gap_deg,min_distance_mm,max_distance_mm,quality_supported,quality_min,quality_max,quality_mean,classification,is_startup_partial,is_complete_revolution,rejection_reasons` (33 columns; `rejection_reasons` joined by `;`).

---

#### Test ID: `P27-027`
- **Test name:** JSON Validity, Capture Metadata, Completeness Criteria, & Driver Limitations Check
- **Test objective:** Verify `logs/p27_baseline_report.json` exists, parses as valid UTF-8 JSON, contains all required top-level metadata keys, safety flags (`observational_only=True`, `authorizes_movement=False`, `express_mode_supported=False`), `completeness_criteria`, and `driver_limitations`.
- **Why the test is necessary:** Ensures machine-readable report integrity for downstream research analysis and auditability.
- **Required hardware:** None.
- **Required software:** Python 3, `logs/p27_baseline_report.json`.
- **Preconditions:** `P27-021` completed.
- **Safety precautions:** Read-only inspection.
- **Step-by-step procedure:**
  1. Run the proposed `READ-ONLY` schema check script on `logs/p27_baseline_report.json`.
  2. Verify every required top-level key and metadata invariant is present.
- **Proposed command (if applicable):**
  - Classification: **`READ-ONLY`**
  ```bash
  cd /home/ruvi/cartmate && python3 -c "
  import json
  r = json.load(open('logs/p27_baseline_report.json'))
  required = {
      'tool', 'observational_only', 'authorizes_movement', 'port', 'scan_mode',
      'supported_scan_modes', 'express_mode_supported', 'capture_duration_s',
      'stop_reason', 'capture_exception', 'cleanup_status', 'driver_limitations',
      'completeness_criteria', 'target_complete_revolutions', 'pre_sync_discarded_measurements',
      'captured_total_revolutions', 'captured_complete_revolutions', 'captured_incomplete_revolutions',
      'captured_100_complete_revolutions', 'target_complete_revolutions_met',
      'startup_partial_revolutions', 'incomplete_revolution_breakdown', 'measurement_populations',
      'scan_frequency_hz', 'complete_revolution_point_variation', 'angular_gap_summary_deg',
      'quality_distribution', 'angular_histogram_5deg_population', 'angular_histogram_5deg', 'revolutions'
  }
  missing = required - set(r.keys())
  assert not missing, f'Missing keys: {missing}'
  assert r['observational_only'] is True
  assert r['authorizes_movement'] is False
  assert r['scan_mode'] == 'normal' and r['supported_scan_modes'] == ['normal']
  assert r['express_mode_supported'] is False
  assert len(r['driver_limitations']) == 4
  assert r['capture_duration_s'] > 0.0
  print('PASS 6A: JSON schema & metadata valid')
  "
  ```
- **Expected result:** Prints `PASS 6A: JSON schema & metadata valid`.
- **PASS criteria:** Valid JSON, zero missing required keys, all observational/mode safety invariants match.
- **FAIL criteria:** Corrupted/truncated JSON, missing keys, or incorrect safety/mode flags.
- **Evidence to save:** Verification output and archived `logs/p27_baseline_report.json`.
- **Recovery action:** Inspect file truncation or serialization errors before accepting capture.
- **Authorization required (Yes/No):** No.
- **Whether it can be performed without powering the LiDAR motor:** Yes.

---

#### Test ID: `P27-028`
- **Test name:** JSON Cleanup Status, Capture Exception Field, & Complete-Only Non-Contamination Check
- **Test objective:** Verify `cleanup_status` schema and success flags, `capture_exception` field accuracy, and recompute the 5-degree histogram directly from complete-revolution rows in `logs/p27_baseline_raw.csv` to prove zero contamination from incomplete/pre-sync measurements.
- **Why the test is necessary:** Independently cross-checks the JSON report against the raw CSV from scratch so hidden aggregation bugs cannot go undetected.
- **Required hardware:** None.
- **Required software:** Python 3, `logs/p27_baseline_report.json`, `logs/p27_baseline_raw.csv`.
- **Preconditions:** `P27-021` completed.
- **Safety precautions:** Read-only inspection.
- **Step-by-step procedure:**
  1. Verify all `cleanup_status` keys (`scan_stop_attempted`, `scan_stop_ok`, `motor_stop_attempted`, `motor_stop_ok`, `a1_dtr_fallback_attempted`, `a1_dtr_fallback_ok`, `disconnect_attempted`, `disconnect_ok`, `errors`) and confirm `capture_exception is None` for normal baseline capture.
  2. Identify complete `revolution_index` values from `report["revolutions"]`.
  3. Rebuild the 72-bin positive/zero histogram directly from `logs/p27_baseline_raw.csv` restricted to `phase == "synced"` AND `int(revolution_index) in complete_ids`.
  4. Assert bin-for-bin equality with `report["angular_histogram_5deg"]`.
- **Proposed command (if applicable):**
  - Classification: **`READ-ONLY`**
  ```bash
  cd /home/ruvi/cartmate && python3 -c "
  import csv, json
  r = json.load(open('logs/p27_baseline_report.json'))
  cs = r['cleanup_status']
  for k in ('scan_stop_attempted','scan_stop_ok','motor_stop_attempted','motor_stop_ok','a1_dtr_fallback_attempted','a1_dtr_fallback_ok','disconnect_attempted','disconnect_ok','errors'):
      assert k in cs, k
  assert r['capture_exception'] is None
  complete_ids = {rev['revolution_index'] for rev in r['revolutions'] if rev['is_complete_revolution']}
  h_pos, h_zero = [0]*72, [0]*72
  with open('logs/p27_baseline_raw.csv', newline='') as f:
      for row in csv.DictReader(f):
          if row['phase'] != 'synced' or int(row['revolution_index']) not in complete_ids:
              continue
          if row['angle_deg'] == '':
              continue
          b = min(71, int(float(row['angle_deg']) // 5.0))
          if row['category'] == 'POSITIVE':
              h_pos[b] += 1
          elif row['category'] == 'NO_RETURN_ZERO':
              h_zero[b] += 1
  for i, b in enumerate(r['angular_histogram_5deg']):
      assert b['positive_count'] == h_pos[i] and b['zero_distance_count'] == h_zero[i], f'Bin {i} mismatch'
  print('PASS 6B: Cleanup schema valid & 72-bin histogram independently verified with zero contamination')
  "
  ```
- **Expected result:** Exact bin-for-bin match across all 72 histogram bins and valid `cleanup_status`.
- **PASS criteria:** Zero bin mismatches; all `cleanup_status` fields present and `capture_exception is None`.
- **FAIL criteria:** Any bin discrepancy (indicates leakage of pre-sync/incomplete samples) or missing cleanup status fields.
- **Evidence to save:** Verification output.
- **Recovery action:** Investigate mismatch between raw CSV and report aggregation immediately.
- **Authorization required (Yes/No):** No.
- **Whether it can be performed without powering the LiDAR motor:** Yes.

---

#### Test ID: `P27-029`
- **Test name:** Raw Measurements CSV Schema, Phases, Categories, & Monotonic Timestamp Validation
- **Test objective:** Verify `logs/p27_baseline_raw.csv` has the exact 8 expected header columns, valid `phase` (`pre_sync`/`synced`), valid `category` (`POSITIVE`/`NO_RETURN_ZERO`/`INVALID`), and non-decreasing monotonic timestamps.
- **Why the test is necessary:** Ensures the raw per-measurement dataset is clean and trustworthy for offline plots and future Phase 2.8 calibration analysis.
- **Required hardware:** None.
- **Required software:** Python 3, `logs/p27_baseline_raw.csv`.
- **Preconditions:** `P27-021` completed.
- **Safety precautions:** Read-only inspection.
- **Step-by-step procedure:**
  1. Run the proposed `READ-ONLY` CSV validation script.
  2. Verify exact header list, valid values per column, monotonic non-decreasing timestamps, and non-negative angles (`[0, 360)`) and distances (`>= 0`) for non-invalid rows.
- **Proposed command (if applicable):**
  - Classification: **`READ-ONLY`**
  ```bash
  cd /home/ruvi/cartmate && python3 -c "
  import csv
  expected = ['phase','revolution_index','timestamp_monotonic','new_scan','quality','angle_deg','distance_mm','category']
  prev_t = -1.0
  n = 0
  with open('logs/p27_baseline_raw.csv', newline='') as f:
      rd = csv.DictReader(f)
      assert rd.fieldnames == expected, f'Header mismatch: {rd.fieldnames}'
      for row in rd:
          n += 1
          t = float(row['timestamp_monotonic'])
          assert t >= prev_t, f'Non-monotonic timestamp at row {n}: {t} < {prev_t}'
          prev_t = t
          assert row['phase'] in ('pre_sync', 'synced')
          assert row['new_scan'] in ('0', '1')
          assert row['category'] in ('POSITIVE', 'NO_RETURN_ZERO', 'INVALID')
          if row['category'] != 'INVALID':
              a = float(row['angle_deg']); d = float(row['distance_mm'])
              assert 0.0 <= a < 360.0 and d >= 0.0
  print(f'PASS 6C: raw CSV valid ({n} rows, monotonic timestamps verified)')
  "
  ```
- **Expected result:** Prints `PASS 6C: raw CSV valid (...)`.
- **PASS criteria:** Exact 8-column header, valid domains on all rows, strictly non-decreasing monotonic timestamps.
- **FAIL criteria:** Header mismatch, non-monotonic timestamp, invalid enum value, or malformed numeric field.
- **Evidence to save:** Verification output.
- **Recovery action:** Inspect offending CSV row number and trace back to `tools/lidar_diagnostic.py`.
- **Authorization required (Yes/No):** No.
- **Whether it can be performed without powering the LiDAR motor:** Yes.

---

#### Test ID: `P27-030`
- **Test name:** Per-Revolution Summary CSV Schema & JSON Parity Validation
- **Test objective:** Verify `logs/p27_baseline_revs.csv` contains all 33 expected columns, sequential `revolution_index` (`1..N`), non-decreasing timestamps (`timestamp_end_monotonic >= timestamp_start_monotonic`), and exact row-count parity with `report["revolutions"]`.
- **Why the test is necessary:** Ensures the tabular revolution summary CSV matches the structured JSON report for spreadsheet/statistical analysis.
- **Required hardware:** None.
- **Required software:** Python 3, `logs/p27_baseline_revs.csv`, `logs/p27_baseline_report.json`.
- **Preconditions:** `P27-021` completed.
- **Safety precautions:** Read-only inspection.
- **Step-by-step procedure:**
  1. Run the proposed `READ-ONLY` parity script comparing `logs/p27_baseline_revs.csv` against `logs/p27_baseline_report.json`.
- **Proposed command (if applicable):**
  - Classification: **`READ-ONLY`**
  ```bash
  cd /home/ruvi/cartmate && python3 -c "
  import csv, json
  r = json.load(open('logs/p27_baseline_report.json'))
  with open('logs/p27_baseline_revs.csv', newline='') as f:
      rd = csv.DictReader(f)
      rows = list(rd)
  assert len(rows) == len(r['revolutions'])
  assert rd.fieldnames == list(r['revolutions'][0].keys())
  prev_end = -1.0
  for idx, (csv_row, j_rev) in enumerate(zip(rows, r['revolutions']), start=1):
      assert int(csv_row['revolution_index']) == idx == j_rev['revolution_index']
      t0 = float(csv_row['timestamp_start_monotonic'])
      t1 = float(csv_row['timestamp_end_monotonic'])
      assert t1 >= t0 and t0 >= prev_end - 1e-3
      prev_end = t1
      assert csv_row['classification'] == j_rev['classification']
      assert csv_row['rejection_reasons'] == ';'.join(j_rev['rejection_reasons'])
  print(f'PASS 6D: rev CSV valid ({len(rows)} revolutions, 33 columns, exact JSON parity)')
  "
  ```
- **Expected result:** Prints `PASS 6D: rev CSV valid (...)`.
- **PASS criteria:** Exact column match (33 columns), exact row count, sequential IDs, sensible monotonic timestamps, and identical classifications/rejection reasons.
- **FAIL criteria:** Column mismatch, row count divergence, or timestamp inversion.
- **Evidence to save:** Verification output.
- **Recovery action:** Inspect CSV serialization in `tools/lidar_diagnostic.py`.
- **Authorization required (Yes/No):** No.
- **Whether it can be performed without powering the LiDAR motor:** Yes.

---

### Stage 7 — Cleanup and Fault Handling

**Stage Objective:** Verify safe LiDAR shutdown, A1 DTR fallback, exception preservation, and clear operational recovery boundaries across all 11 fault scenarios — explicitly distinguishing faults recoverable by software from driver blocking-read faults that **cannot** guarantee software timeout recovery.

#### 7.1 Complete 11-Scenario Cleanup & Fault Handling Matrix

| # | Fault / Lifecycle Scenario | Driver Recoverable Automatically? | Expected Software Behavior (`tools/lidar_diagnostic.py`) | Expected Hardware State | Expected Report Status (`stop_reason`, `capture_exception`, `cleanup_status`) | Manual Inspection Required? | Another Capture Permitted? |
|---:|---|:---:|---|---|---|---|---|
| 1 | **Normal capture completion** | Yes | Exits loop at `target_revolutions`; runs `stop()`, `stop_motor()`, `disconnect()`; writes JSON/CSVs; exits `0`. | Laser OFF; turret fully stopped; serial port closed. | `stop_reason="target_revolutions_reached"`, `capture_exception=null`, `cleanup_status.errors=[]`. | Routine visual stop check | Yes |
| 2 | **Keyboard interruption (`Ctrl+C`)** | Yes *(when driver is yielding samples; see #11 if blocked)* | Catches `KeyboardInterrupt`; runs `_cleanup_lidar()`; finalizes partial `current_rev` as `interrupted_incomplete`; writes JSON/CSVs; exits `0`. | Laser OFF; turret fully stopped; serial closed. | `stop_reason="keyboard_interrupt"`, `capture_exception=null`, `cleanup_status.errors=[]`, trailing rev `interrupted_incomplete`. | Visual stop check | Yes |
| 3 | **Capture exception** (e.g., `RPLidarException`: bad check bit / descriptor mismatch) | Yes | Catches `Exception`, stores `original_exc`; runs full `_cleanup_lidar()`; finalizes partial `current_rev` as `interrupted_incomplete`; writes JSON/CSVs; **re-raises exact `original_exc`**. | Laser OFF; turret stopped; serial closed. | `stop_reason="capture_exception"`, `capture_exception={"type": ..., "message": ...}`, `cleanup_status` recorded. | **Yes** (diagnose framing/cable/noise cause) | Only after cause checked & health `('Good', 0)` |
| 4 | **Scan stop (`stop()`) failure** | Yes | Catches exception, records `step="stop"` in `cleanup_status.errors`; inner `finally` STILL runs `stop_motor()` and outer `finally` STILL runs `disconnect()`. | Motor stopped via `stop_motor()`; serial closed. | `scan_stop_ok=false`, `motor_stop_ok=true`, `disconnect_ok=true`, `"stop"` in `errors`. | **Yes** (verify laser/turret stopped & check port) | Only after health `('Good', 0)` verified |
| 5 | **Motor stop (`stop_motor()`) failure** (e.g., A2 `_set_pwm(0)` write error) | Yes *(via A1 DTR fallback)* | Catches exception, records `step="stop_motor"` in `errors`; immediately attempts A1 `_serial.setDTR(True)` fallback; outer `finally` still runs `disconnect()`. | Turret stopped via A1 `setDTR(True)` (if serial handle functional); serial closed. | `motor_stop_ok=false`, `a1_dtr_fallback_attempted=true`, `a1_dtr_fallback_ok=true`, `disconnect_ok=true`. | **Yes** (visually confirm turret stopped!) | Only after cause investigated |
| 6 | **A1 DTR fallback (`setDTR(True)`) failure** (or no `_serial`) | **NO** | Records `step="a1_dtr_fallback"` (or `Unavailable`) in `errors`; outer `finally` STILL attempts `disconnect()`. | **Motor MAY still be spinning** while USB power remains attached! | `a1_dtr_fallback_ok=false`, `"a1_dtr_fallback"` in `errors`, `disconnect_attempted=true`. | **MANDATORY IMMEDIATE** (safely unplug USB if spinning) | **NO** until hardware/USB fault resolved |
| 7 | **Disconnect (`disconnect()`) failure** | Partial | Records `step="disconnect"` in `errors`; does NOT mask `original_exc`; process exit lets OS reclaim FD. | Motor already commanded OFF by prior steps; OS releases serial FD on exit. | `disconnect_attempted=true`, `disconnect_ok=false`, `"disconnect"` in `errors`. | **Yes** (check `fuser /dev/ttyUSB0` & `dmesg`) | Only after port verified clean |
| 8 | **Report writing failure** (read-only path / disk full) | Cleanup already complete | `_cleanup_lidar()` has ALREADY run before JSON/CSV write; write raises `OSError` (Note: if `original_exc` also existed, write `OSError` would mask it — Stage 2 `P27-014` mitigates). | Hardware already cleanly stopped & disconnected. | Report missing/partial on disk. | **Yes** (check disk space/permissions) | Yes, after fixing storage/permissions |
| 9 | **USB disconnection mid-capture** | **NOT GUARANTEED** | If `serial.SerialException`/`OSError` is raised, enters #3 + #4–#7 (`stop`/`stop_motor`/`DTR` fail and are logged); **HOWEVER**, if `inWaiting()` returns `0` or hangs in `_read_response()`, process stalls until `Ctrl+C`. | LiDAR unpowered (if USB-powered) or spinning uncontrolled (if externally powered!). | Either `capture_exception` with cleanup errors OR process hung until operator `Ctrl+C`. | **MANDATORY** (check `dmesg`, re-enumerate `/dev/ttyUSB*`, check external power) | **NO** until cable/port fault fixed & `P27-010`–`P27-016` re-passed |
| 10 | **LiDAR communication interruption** (e.g., TX wire break / sensor core stall while USB stays connected) | **NO (driver blocks)** | `rplidar.py:_read_response()` loops forever on `while inWaiting() < dsize: time.sleep(0.001)` with **NO timeout**; `--max-duration-s` CANNOT fire while blocked. | **Turret stays spinning** until operator sends `Ctrl+C` (which triggers `KeyboardInterrupt` → `_cleanup_lidar()`). | No report written until `Ctrl+C` breaks `_read_response()` loop; then `stop_reason="keyboard_interrupt"`. | **MANDATORY** (verify turret stop & inspect TX/RX wiring) | **NO** until comm cause resolved |
| 11 | **Driver blocking read (`_read_response()` hang)** | **NO (known unmodified driver limitation)** | Same root cause as #10: Python stays blocked inside `rplidar.py:223-224` (`time.sleep(0.001)`), so `--max-duration-s` cannot trigger. Only `Ctrl+C` (`SIGINT`) interrupts `time.sleep(0.001)` and invokes `finally: _cleanup_lidar()`. | Turret remains in last commanded state until `SIGINT` triggers cleanup (or manual USB unplug if `SIGINT` fails). | After `Ctrl+C`: `stop_reason="keyboard_interrupt"`, cleanup status recorded. If `SIGKILL` (`kill -9`) used: **NO cleanup runs and NO report written**. | **MANDATORY** (verify motor stopped; never use `kill -9` before trying `Ctrl+C`) | Only after root cause identified |

---

#### Test ID: `P27-031`
- **Test name:** Normal Capture Completion Cleanup Verification
- **Test objective:** Confirm from `P27-021` evidence (`logs/p27_baseline_report.json`, physical observation, and `fuser`) that normal capture completion executes `stop()`, `stop_motor()`, and `disconnect()` cleanly with zero cleanup errors and releases `/dev/ttyUSB0`.
- **Why the test is necessary:** Verifies nominal hardware teardown reliability and confirms no stale port lock remains after exit.
- **Required hardware:** Raspberry Pi 5 (post-`P27-021`, LiDAR stationary/stopped).
- **Required software:** Python 3, `fuser`, `logs/p27_baseline_report.json`.
- **Preconditions:** `P27-021` completed.
- **Safety precautions:** Read-only post-capture check.
- **Step-by-step procedure:**
  1. Visually confirm RPLiDAR A1 turret is completely stopped.
  2. Run the proposed `READ-ONLY` verification script checking `cleanup_status` in `logs/p27_baseline_report.json` and verifying zero open file handles on `/dev/ttyUSB0`.
- **Proposed command (if applicable):**
  - Classification: **`READ-ONLY`**
  ```bash
  cd /home/ruvi/cartmate && python3 -c "
  import json
  cs = json.load(open('logs/p27_baseline_report.json'))['cleanup_status']
  assert cs['scan_stop_attempted'] and cs['scan_stop_ok']
  assert cs['motor_stop_attempted'] and cs['motor_stop_ok']
  assert cs['disconnect_attempted'] and cs['disconnect_ok']
  assert cs['errors'] == []
  print('PASS 7A: Normal cleanup verified:', cs)
  "
  fuser -v /dev/ttyUSB0 2>&1 || true
  ```
- **Expected result:** All cleanup flags `True`, `errors == []`, zero processes holding `/dev/ttyUSB0`, turret stationary.
- **PASS criteria:** Exact match on all cleanup flags, empty error list, released serial port, stopped turret.
- **FAIL criteria:** Any cleanup error recorded, port remains locked, or turret still spinning.
- **Evidence to save:** Verification transcript.
- **Recovery action:** Inspect recorded `cleanup_status.errors` and re-check `P27-018`.
- **Authorization required (Yes/No):** No.
- **Whether it can be performed without powering the LiDAR motor:** Yes (post-capture read-only verification).

---

#### Test ID: `P27-032`
- **Test name:** Controlled Operator Keyboard Interruption (`Ctrl+C`) & Cleanup Test
- **Test objective:** Verify on live stationary hardware that pressing `Ctrl+C` mid-capture stops the RPLiDAR A1 motor cleanly, releases `/dev/ttyUSB0`, finalizes the active revolution as `interrupted_incomplete`, and writes a valid JSON report with `stop_reason == "keyboard_interrupt"`.
- **Why the test is necessary:** Confirms that manual operator abort works reliably on the real Raspberry Pi 5 and RPLiDAR A1 without leaving the laser/motor running.
- **Required hardware:** CartMate (Stages 0–4 passed; motor isolation switch OFF; wheels immobilized).
- **Required software:** `tools/lidar_diagnostic.py`, `rplidar.py`.
- **Preconditions:** `P27-021` & `P27-031` PASS; separate **Active LiDAR Test authorization** granted.
- **Safety precautions:** Keep cart immobilized; press `Ctrl+C` ONCE cleanly after ~4–5 seconds of spinning (do NOT spam `Ctrl+C` repeatedly during `finally:` cleanup, which could interrupt `_cleanup_lidar()`).
- **Step-by-step procedure:**
  1. Start the proposed `ACTIVE LiDAR TEST` capture targeting 100 revolutions with output paths `logs/p27_ctrlc_*`.
  2. Wait ~4–5 seconds after motor spin-up begins, then press `Ctrl+C` **once**.
  3. Observe cleanup message, printed summary, clean process exit (`0`), and immediate turret deceleration to full stop.
  4. Verify via a separate `READ-ONLY` check that `logs/p27_ctrlc_report.json` shows `stop_reason == "keyboard_interrupt"`, `capture_exception is None`, `cleanup_status.errors == []`, and population reconciliation holds.
- **Proposed command (if applicable):**
  - Classification: **`ACTIVE LiDAR TEST`** *(Requires separate Active LiDAR authorization)*
  ```bash
  cd /home/ruvi/cartmate && python3 tools/lidar_diagnostic.py \
    --confirm-stationary-capture \
    --port /dev/ttyUSB0 \
    --mode normal \
    --target-revolutions 100 \
    --max-duration-s 45.0 \
    --report-json logs/p27_ctrlc_report.json \
    --raw-csv logs/p27_ctrlc_raw.csv \
    --rev-csv logs/p27_ctrlc_revs.csv
  ```
- **Expected result:** Process catches `KeyboardInterrupt`, stops scan & motor, disconnects, prints summary with `stop_reason=keyboard_interrupt`, writes JSON/CSVs, exits `0`, and turret stops completely.
- **PASS criteria:** Turret stops cleanly; `stop_reason == "keyboard_interrupt"`; `capture_exception is None`; `cleanup_status.errors == []`; `all_observed == pre_sync + complete + incomplete`; zero contamination of complete-rev histogram.
- **FAIL criteria:** Turret remains spinning after `Ctrl+C`, process hangs/crashes without cleanup, or JSON report fails to write/reconcile.
- **Evidence to save:** Terminal transcript and `logs/p27_ctrlc_report.json`.
- **Recovery action:** If turret fails to stop, safely unplug LiDAR USB cable and diagnose DTR/cleanup behavior before further active tests.
- **Authorization required (Yes/No):** Yes.
- **Whether it can be performed without powering the LiDAR motor:** No.

---

#### Test ID: `P27-033`
- **Test name:** Offline Fault-Injection Matrix Verification (`stop`, `stop_motor`, A1 DTR Fallback, `disconnect`, & Capture Exception Preservation)
- **Test objective:** Verify all software fault-injection paths (capture exception, `stop()` failure, `stop_motor()` failure, A1 `setDTR(True)` fallback success & failure, `disconnect()` failure, and preservation of original capture exception) safely offline without physically damaging or sabotaging hardware.
- **Why the test is necessary:** Hardware failures such as `stop_motor()` raising mid-cleanup or simultaneous `stop`/`stop_motor`/`disconnect` failures cannot be safely induced on real hardware without risking electrical/mechanical damage; mocked fault injection validates the exact production code paths in `tools/lidar_diagnostic.py`.
- **Required hardware:** Raspberry Pi 5 (no serial/hardware access).
- **Required software:** `tests/test_lidar_diagnostic.py`, `tools/lidar_diagnostic.py`, Python 3.
- **Preconditions:** `P27-013` passed.
- **Safety precautions:** Strictly offline mocked execution.
- **Step-by-step procedure:**
  1. Run the targeted fault-handling tests in `tests/test_lidar_diagnostic.py` on the Raspberry Pi 5.
  2. Confirm all 4 cleanup & exception-preservation test cases pass.
- **Proposed command (if applicable):**
  - Classification: **`READ-ONLY`** *(Offline mocked unit tests — zero hardware access)*
  ```bash
  cd /home/ruvi/cartmate && python3 -m unittest \
    tests.test_lidar_diagnostic.TestLidarDiagnosticUtility.test_cleanup_after_scan_stop_failure_still_stops_motor_and_disconnects \
    tests.test_lidar_diagnostic.TestLidarDiagnosticUtility.test_cleanup_after_motor_stop_failure_attempts_a1_dtr_fallback_and_disconnects \
    tests.test_lidar_diagnostic.TestLidarDiagnosticUtility.test_disconnect_still_attempted_when_all_prior_cleanup_steps_fail \
    tests.test_lidar_diagnostic.TestLidarDiagnosticUtility.test_original_capture_exception_preserved_despite_cleanup_failures -v
  ```
- **Expected result:** 4/4 fault-injection tests PASS.
- **PASS criteria:** Every mocked fault case passes with verified call order (`stop` → `stop_motor` → A1 `setDTR(True)` → `disconnect`), recorded `cleanup_status.errors`, and preserved original capture exception.
- **FAIL criteria:** Any fault-injection test fails.
- **Evidence to save:** Terminal test transcript.
- **Recovery action:** Stop and investigate before running any further hardware captures.
- **Authorization required (Yes/No):** No.
- **Whether it can be performed without powering the LiDAR motor:** Yes.

---

#### Test ID: `P27-034`
- **Test name:** Report Write Failure Behavior Assessment (Offline Mocked Read-Only Path)
- **Test objective:** Verify offline (with a mocked `RPLidar`) that if `--report-json` targets an unwritable directory, LiDAR cleanup STILL executes before the write error is raised, and document the known Stage 7 limitation.
- **Why the test is necessary:** Confirms that a filesystem permission or disk-full error cannot prevent LiDAR `stop()` / `stop_motor()` / `disconnect()` from executing.
- **Required hardware:** Raspberry Pi 5 (offline mocked only; zero hardware access).
- **Required software:** `tools/lidar_diagnostic.py`, Python 3.
- **Preconditions:** `P27-013` passed.
- **Safety precautions:** Strictly offline mocked test using a temporary read-only directory under `/tmp` (never run as root, and restore permissions in `finally:` before removing temp dir).
- **Step-by-step procedure:**
  1. Create a temporary directory `/tmp/p27_ro_test`, make it read-only (`chmod 0555`), invoke `run_stationary_capture()` with a mocked `FakeRPLidar` and `report_json` inside that directory (with `raw_csv=""` and `rev_csv=""`), confirm `PermissionError` is raised AFTER `FakeRPLidar.call_order == ["stop", "stop_motor", "disconnect"]`, then restore `chmod 0755` and delete temp dir.
- **Proposed command (if applicable):**
  - Classification: **`READ-ONLY`** *(Offline mocked test in `/tmp` — zero hardware access)*
  ```bash
  cd /home/ruvi/cartmate && python3 -c "
  import argparse, os, shutil, tempfile
  from tools import lidar_diagnostic as diag
  from tests.test_lidar_diagnostic import FakeRPLidar
  d = tempfile.mkdtemp(prefix='p27_ro_')
  try:
      os.chmod(d, 0o555)
      fake = FakeRPLidar([])
      args = argparse.Namespace(confirm_stationary_capture=True, port='/dev/null-mock', baudrate=115200,
          mode='normal', target_revolutions=1, max_duration_s=5.0, max_buf_bytes=6000,
          report_json=os.path.join(d, 'report.json'), raw_csv='', rev_csv='')
      try:
          diag.run_stationary_capture(args, lidar_factory=lambda *a, **kw: fake)
          raise AssertionError('Expected PermissionError')
      except PermissionError:
          assert fake.call_order == ['stop', 'stop_motor', 'disconnect'], fake.call_order
          print('PASS 7D: Hardware cleanup completed BEFORE report write failure:', fake.call_order)
  finally:
      os.chmod(d, 0o755)
      shutil.rmtree(d, ignore_errors=True)
  "
  ```
- **Expected result:** Prints `PASS 7D: Hardware cleanup completed BEFORE report write failure: ['stop', 'stop_motor', 'disconnect']`.
- **PASS criteria:** `PermissionError` raised AND mocked cleanup order `['stop', 'stop_motor', 'disconnect']` completed beforehand.
- **FAIL criteria:** Cleanup skipped on write failure (or test run as `root` bypassing `0555` permissions).
- **Evidence to save:** Terminal transcript.
- **Recovery action:** Ensure `P27-014` verifies writable output paths before every live capture.
- **Authorization required (Yes/No):** No.
- **Whether it can be performed without powering the LiDAR motor:** Yes.

---

#### Test ID: `P27-035`
- **Test name:** Communication-Loss, USB Disconnect, & Driver Blocking-Read Limitation Verification (**RESTRICTED / DO NOT HOT-UNPLUG LIVE**)
- **Test objective:** Document and verify the operational recovery boundary for USB disconnect, LiDAR TX communication loss, and `rplidar.py:_read_response()` blocking hangs without damaging hardware.
- **Why the test is necessary:** Because unmodified `rplidar.py:_read_response()` has **no read timeout**, a live communication stall or USB disconnect can hang `tools/lidar_diagnostic.py` indefinitely beyond `--max-duration-s` until operator `Ctrl+C`. Operators must know the exact recovery protocol and why **intentional live USB hot-unplugging while the motor is spinning is NOT recommended**.
- **Required hardware:** CartMate (ONLY if supervisor explicitly authorizes a controlled fault drill; default recommendation is **NOT TESTED LIVE / DOCUMENTED LIMITATION**).
- **Required software:** `tools/lidar_diagnostic.py`, `rplidar.py`.
- **Preconditions:** Explicit supervisor sign-off if a live drill is ever authorized; otherwise mark **NOT TESTED (Unsafe / Unrecoverable Driver Blocking Limitation)** in Stage 9.
- **Safety precautions:** **DO NOT intentionally yank the USB cable while the RPLiDAR A1 motor is spinning** (risks inductive voltage transients, port corruption, or spinning turret if externally powered). Never use `kill -9` before attempting `Ctrl+C`.
- **Step-by-step procedure:**
  1. **Offline verification (safe):** Verify `test_max_duration_checked_on_every_iteration_without_new_scan` proves `--max-duration-s` stops cleanly whenever the driver *is* yielding packets.
  2. **Operational protocol if a live stall occurs accidentally during any Stage 4/8 run:**
     - Wait 5 seconds past expected completion; if terminal produces no output and `--max-duration-s` has elapsed, assume driver is blocked in `rplidar.py:_read_response()`.
     - Press `Ctrl+C` **once** to interrupt `time.sleep(0.001)` inside `_read_response()` and let `finally: _cleanup_lidar()` execute.
     - Visually confirm whether turret stops. If turret remains spinning after process exits (or if process ignores `Ctrl+C`), disconnect LiDAR power/USB cleanly, inspect `dmesg`, and re-verify `P27-010`–`P27-016` before any new run.
- **Proposed command (if applicable):**
  - Classification: **`ACTIVE LiDAR TEST`** *(GATED / NOT RECOMMENDED FOR LIVE INJECTION — offline duration-check command below is **`READ-ONLY`**)*
  ```bash
  # READ-ONLY offline verification of per-iteration duration check:
  cd /home/ruvi/cartmate && python3 -m unittest \
    tests.test_lidar_diagnostic.TestLidarDiagnosticUtility.test_max_duration_checked_on_every_iteration_without_new_scan -v
  ```
- **Expected result:** Offline per-iteration duration check passes; live USB hot-unplug / blocking-read injection is explicitly recorded as **NOT TESTED LIVE** due to unmodified `rplidar.py:_read_response()` lacking a read timeout, with operator `Ctrl+C` recovery procedure documented.
- **PASS criteria:** Offline duration test passes AND operator acknowledges documented blocking-read limitation and `Ctrl+C` recovery protocol (if a supervisor separately authorizes a live fault drill, pass requires clean `Ctrl+C` recovery and verified post-fault `get_health() == ('Good', 0)`).
- **FAIL criteria:** Operator assumes `--max-duration-s` provides a hard timeout over blocked serial reads, or an accidental live hang leaves turret spinning without recovery.
- **Evidence to save:** Offline test output and signed acknowledgment of the Stage 7.1 fault matrix.
- **Recovery action:** Follow Step 2 recovery protocol; if reliable hard timeouts are required for future autonomous operation, schedule a separately authorized driver-hardening phase to add a read timeout to `rplidar.py:_read_response()`.
- **Authorization required (Yes/No):** Yes (for any live fault drill; offline portion requires No).
- **Whether it can be performed without powering the LiDAR motor:** No (live fault drill requires active LiDAR; offline verification portion can run without motor).

---

### Stage 8 — Repeatability Tests

**Stage Objective:** Execute three consecutive 100-revolution stationary captures under identical physical conditions and quantitatively evaluate cross-run repeatability across revolution counts, scan frequency, angular coverage, maximum gaps, positive-return proportions, quality distributions, and missing-sector persistence.

> **Important Tolerance Policy:** Do **NOT** invent arbitrary passing tolerances and present them as hard engineering standards. All consistency criteria below are explicitly labeled **`PROPOSED — REQUIRES JUSTIFICATION / SUPERVISOR APPROVAL`** and must be reviewed against actual empirical hardware dispersion during the Phase 2.7 report review.

---

#### Test ID: `P27-036`
- **Test name:** Multi-Run Stationary Repeatability Capture Execution (Runs A, B, and C)
- **Test objective:** Collect 3 consecutive, independent 100-revolution stationary captures (`run_a`, `run_b`, `run_c`) with ~10 seconds idle pause between runs while keeping the cart, room layout, and lighting completely unchanged.
- **Why the test is necessary:** A single clean capture can mask intermittent spin-up failures, thermal drift, USB packet-loss bursts, or flaky motor stop/restart cycles.
- **Required hardware:** CartMate (Stages 0–7 passed; motor isolation switch OFF; wheels immobilized; completely static indoor room).
- **Required software:** `tools/lidar_diagnostic.py`, `rplidar.py`.
- **Preconditions:** Stages 0–7 PASS; separate **Active LiDAR Test authorization** granted; cart untouched between runs.
- **Safety precautions:** Do not move the cart or walk through the scan plane during Runs A, B, or C; visually verify turret stops completely during each 10-second pause between runs.
- **Step-by-step procedure:**
  1. Execute **Run A** (100 complete revolutions) → wait ~10 s and confirm full turret stop.
  2. Execute **Run B** (100 complete revolutions) → wait ~10 s and confirm full turret stop.
  3. Execute **Run C** (100 complete revolutions) → confirm full turret stop.
  4. Verify all 3 runs exit `0` with `stop_reason == "target_revolutions_reached"` and zero cleanup errors.
- **Proposed command (if applicable):**
  - Classification: **`ACTIVE LiDAR TEST`** *(Requires separate Active LiDAR authorization; run sequentially with ~10 s pause & turret-stop verification between runs)*
  ```bash
  # Run A
  cd /home/ruvi/cartmate && python3 tools/lidar_diagnostic.py \
    --confirm-stationary-capture --port /dev/ttyUSB0 --mode normal \
    --target-revolutions 100 --max-duration-s 45.0 \
    --report-json logs/p27_rep_a_report.json \
    --raw-csv logs/p27_rep_a_raw.csv \
    --rev-csv logs/p27_rep_a_revs.csv

  # Pause ~10 s; confirm turret fully stopped before Run B
  cd /home/ruvi/cartmate && python3 tools/lidar_diagnostic.py \
    --confirm-stationary-capture --port /dev/ttyUSB0 --mode normal \
    --target-revolutions 100 --max-duration-s 45.0 \
    --report-json logs/p27_rep_b_report.json \
    --raw-csv logs/p27_rep_b_raw.csv \
    --rev-csv logs/p27_rep_b_revs.csv

  # Pause ~10 s; confirm turret fully stopped before Run C
  cd /home/ruvi/cartmate && python3 tools/lidar_diagnostic.py \
    --confirm-stationary-capture --port /dev/ttyUSB0 --mode normal \
    --target-revolutions 100 --max-duration-s 45.0 \
    --report-json logs/p27_rep_c_report.json \
    --raw-csv logs/p27_rep_c_raw.csv \
    --rev-csv logs/p27_rep_c_revs.csv
  ```
- **Expected result:** All 3 consecutive runs exit `0`, reach 100 complete revolutions cleanly, produce 0 cleanup errors, and bring the turret to a full stop after every run.
- **PASS criteria:** 3/3 runs exit `0`, `captured_complete_revolutions == 100`, `stop_reason == "target_revolutions_reached"`, `capture_exception is None`, `cleanup_status.errors == []`, and clean motor stop between every run.
- **FAIL criteria:** Any run fails to reach 100 complete revolutions, throws an exception, fails cleanup, or requires manual USB replug between consecutive runs.
- **Evidence to save:** All 9 output files (`p27_rep_{a,b,c}_{report.json,raw.csv,revs.csv}`) plus terminal transcripts.
- **Recovery action:** Diagnose any inter-run startup/cleanup failure (e.g., stale serial buffer or motor spin-up failure on Run B/C) before accepting Phase 2.7.
- **Authorization required (Yes/No):** Yes.
- **Whether it can be performed without powering the LiDAR motor:** No.

---

#### Test ID: `P27-037`
- **Test name:** Cross-Run Quantitative Repeatability Comparison
- **Test objective:** Compare Runs A, B, and C across complete revolution count, incomplete count, scan frequency (`mean`/`median`), complete-revolution total & positive point counts, positive-return fraction, `angular_gap_summary_deg` (`max`, `median`, `p95`), and `quality_distribution` (`mean`, `median`, `ge_10_count`).
- **Why the test is necessary:** Quantifies sensor and driver stability across repeated power/start/stop cycles on the Raspberry Pi 5.
- **Required hardware:** None.
- **Required software:** Python 3, `logs/p27_rep_{a,b,c}_report.json`.
- **Preconditions:** `P27-036` completed.
- **Safety precautions:** Read-only offline analysis.
- **Step-by-step procedure:**
  1. Run the proposed `READ-ONLY` comparison script to generate a side-by-side summary table and cross-run range (`max - min`) for every metric.
  2. Evaluate consistency using the proposed decision framework below (all numeric tolerances explicitly require supervisor justification/approval):
     - **Complete revolution count:** Exact `100` in all 3 runs (deterministic target).
     - **Scan frequency mean spread:** *Proposed — requires justification/supervisor approval:* review whether `max - min` across Runs A–C is small relative to mean Hz (e.g., evaluate empirically and document justification).
     - **Positive-return fraction & mean positive points/rev spread:** *Proposed — requires justification/supervisor approval:* review cross-run stability against stationary noise floor.
     - **Angular gap (`median`, `p95`, `max`) & mean angular span:** *Proposed — requires justification/supervisor approval:* confirm no sudden run-to-run gap jumps indicative of intermittent packet loss.
     - **Quality mean/median:** *Proposed — requires justification/supervisor approval:* confirm consistent optical return strength across runs.
- **Proposed command (if applicable):**
  - Classification: **`READ-ONLY`**
  ```bash
  cd /home/ruvi/cartmate && python3 -c "
  import json
  runs = {k: json.load(open(f'logs/p27_rep_{k}_report.json')) for k in ('a','b','c')}
  for k, r in runs.items():
      c = r['measurement_populations']['complete_revolutions_measurements']
      f = r['scan_frequency_hz']; v = r['complete_revolution_point_variation']
      g = r['angular_gap_summary_deg']; q = r['quality_distribution']
      print(f'Run {k.upper()}: complete={r[\"captured_complete_revolutions\"]}, inc={r[\"captured_incomplete_revolutions\"]}, '
            f'hz_mean={f[\"mean\"]}, pts_mean={v[\"total_mean\"]}, pos_frac={c[\"positive_fraction\"]}, '
            f'gap_max={g[\"max\"]}, gap_p95={g[\"p95\"]}, q_mean={q[\"mean\"] if q else None}')
  "
  ```
- **Expected result:** Side-by-side table shows closely consistent frequency, point counts, positive-return fraction, gap percentiles, and quality across Runs A, B, and C with zero unexplained outlier run.
- **PASS criteria:** Complete comparative table recorded; all 3 runs achieve 100 complete revolutions; cross-run dispersion is documented and accepted under supervisor-approved tolerances.
- **FAIL criteria:** One or more runs show severe unexplained drift, sudden drop in positive returns/quality, or major spike in incomplete revolutions/gaps.
- **Evidence to save:** Side-by-side comparison table and calculated cross-run spreads.
- **Recovery action:** Investigate environmental changes (e.g., moving people, sunlight shift) or hardware instability (power rail / USB port) and repeat `P27-036` if an external disturbance occurred.
- **Authorization required (Yes/No):** No.
- **Whether it can be performed without powering the LiDAR motor:** Yes.

---

#### Test ID: `P27-038`
- **Test name:** Cross-Run Missing-Sector & 5-Degree Histogram Persistence Comparison
- **Test objective:** Compare the 72-bin `angular_histogram_5deg` across Runs A, B, and C to verify whether empty positive bins (`positive_count == 0`) and low-return sectors persist at the same bearing ranges across all three captures.
- **Why the test is necessary:** Persistent empty bins at identical bearings indicate fixed physical geometry (cart structure or distant open doorways), whereas randomly shifting empty bins across identical stationary runs indicate intermittent sensor, optical, or serial packet-loss defects.
- **Required hardware:** None.
- **Required software:** Python 3, `logs/p27_rep_{a,b,c}_report.json`.
- **Preconditions:** `P27-036` completed.
- **Safety precautions:** Read-only offline analysis.
- **Step-by-step procedure:**
  1. Run the proposed `READ-ONLY` bin-persistence comparison script across Runs A, B, and C.
  2. Compute the intersection (always-empty bins across all 3 runs) vs symmetric difference (bins empty in only 1 or 2 runs).
  3. Record per-bin positive-count correlation/difference across Runs A, B, and C and present for supervisor tolerance review (*proposed consistency criterion — requires justification/supervisor approval: zero unexplained transient empty-bin sectors appearing in only one run*).
- **Proposed command (if applicable):**
  - Classification: **`READ-ONLY`**
  ```bash
  cd /home/ruvi/cartmate && python3 -c "
  import json
  runs = {k: json.load(open(f'logs/p27_rep_{k}_report.json')) for k in ('a','b','c')}
  empty_sets = {
      k: {b['bin_start_deg'] for b in r['angular_histogram_5deg'] if b['positive_count'] == 0}
      for k, r in runs.items()
  }
  always_empty = empty_sets['a'] & empty_sets['b'] & empty_sets['c']
  any_empty = empty_sets['a'] | empty_sets['b'] | empty_sets['c']
  transient = any_empty - always_empty
  print('Always-empty positive bins (all 3 runs):', sorted(always_empty))
  print('Transient empty positive bins (not all 3 runs):', sorted(transient))
  "
  ```
- **Expected result:** `always_empty` matches fixed physical blind spots/open doorways; `transient` is empty (or restricted to borderline edge bins with documented low return counts near range limits).
- **PASS criteria:** Sector persistence report generated; any transient missing sectors are documented, physically explained, and approved under supervisor-reviewed criteria.
- **FAIL criteria:** Large unexplained missing sectors appear randomly in different angular zones across identical stationary runs.
- **Evidence to save:** Script output listing persistent vs transient empty bins across Runs A, B, and C.
- **Recovery action:** Investigate serial packet loss, USB bus contention, or optical/ambient interference before signing off Phase 2.7.
- **Authorization required (Yes/No):** No.
- **Whether it can be performed without powering the LiDAR motor:** Yes.

---

### Stage 9 — Final Phase 2.7 Acceptance Criteria

> **Explicit Scope Boundary:**
> - **A successful Phase 2.7 stationary capture proves ONLY hardware readiness, serial communication, diagnostic capture/report integrity, cleanup reliability, and stationary repeatability.**
> - **Passing Phase 2.7 does NOT prove the RPLiDAR A1 is geometrically calibrated (boresight `0°`, CW vs CCW handedness, X/Y offsets, or blind-spot envelope clearance).**
> - **Phase 2.8 physical calibration (`CAL-01`–`CAL-05` in `docs/phase_2_6_lidar_calibration_plan.md`) remains NOT EXECUTED / UNVERIFIED and requires separate authorization.**

#### Phase 2.7 Final Sign-Off Checklist (`PASS` / `FAIL` / `NOT TESTED`)

| Domain | Verification Criterion | Related Tests | Status (`[ ] PASS` / `[ ] FAIL` / `[ ] NOT TESTED`) | Evidence Ref |
|---|---|---|---|---|
| **1. Hardware Readiness** | Motor isolation switch physically traced & electrically verified (`0.0 V DC` on both BTS7960 `B+`/`B-` & `M+`/`M-` with switch OFF, Pi ON) | `P27-001`–`P27-003` | `[ ] PASS  [ ] FAIL  [ ] NOT TESTED` | |
| **1. Hardware Readiness** | Cart mechanically immobilized; all LiDAR power/USB/ground/turret-clearance wiring checks passed | `P27-004`–`P27-008` | `[ ] PASS  [ ] FAIL  [ ] NOT TESTED` | |
| **2. Communication Readiness** | Pi 5 healthy (no under-voltage/throttling), LiDAR serial port unambiguously identified vs Arduino/ESP32, permissions & no port conflicts | `P27-009`–`P27-014` | `[ ] PASS  [ ] FAIL  [ ] NOT TESTED` | |
| **2. Communication Readiness** | Passive `get_info()` and `get_health() == ('Good', 0)` succeeded without motor start; active motor start/stop & post-disconnect idle verified | `P27-015`–`P27-018` | `[ ] PASS  [ ] FAIL  [ ] NOT TESTED` | |
| **3. Capture Functionality** | CLI guardrails reject missing `--confirm-stationary-capture` and `--mode express` (exit `2`, zero files/device access) | `P27-019` | `[ ] PASS  [ ] FAIL  [ ] NOT TESTED` | |
| **3. Capture Functionality** | 10-rev smoke capture and 100-rev baseline capture completed (`normal` mode `0x20`, `target_revolutions_reached`, exit `0`) | `P27-020`–`P27-021` | `[ ] PASS  [ ] FAIL  [ ] NOT TESTED` | |
| **4. Measurement Quality** | Pre-sync discarded cleanly; all 4 populations reconcile; all complete revs satisfy documented thresholds without threshold relaxation | `P27-022`–`P27-024` | `[ ] PASS  [ ] FAIL  [ ] NOT TESTED` | |
| **4. Measurement Quality** | 5-degree histogram coverage, gaps, quality distribution (`normal` mode), and zero/invalid proportions evaluated & physically explained | `P27-025`–`P27-026` | `[ ] PASS  [ ] FAIL  [ ] NOT TESTED` | |
| **5. Report Integrity** | JSON metadata, safety flags (`observational_only=True`, `authorizes_movement=False`), `raw_csv` (8 cols), `rev_csv` (33 cols) valid; zero contamination of complete-only metrics | `P27-027`–`P27-030` | `[ ] PASS  [ ] FAIL  [ ] NOT TESTED` | |
| **6. Cleanup Reliability** | Normal completion cleanup & live `Ctrl+C` cleanup stop turret cleanly with `errors == []`; offline fault-injection tests (scan stop, motor stop, A1 DTR fallback, disconnect, exception preservation, read-only path) pass | `P27-031`–`P27-034` | `[ ] PASS  [ ] FAIL  [ ] NOT TESTED` | |
| **7. Repeatability** | 3 consecutive 100-rev captures (Runs A, B, C) completed cleanly; quantitative metrics & missing-sector persistence reviewed against supervisor-approved criteria | `P27-036`–`P27-038` | `[ ] PASS  [ ] FAIL  [ ] NOT TESTED` | |
| **8. Remaining Driver Limitations** | Unmodified `rplidar.py` blocking `_read_response()` (no timeout), silent buffer-overflow restart, A2-before-A1 `stop_motor()`, no spin-up delay, and disabled Express mode documented & acknowledged; live USB hot-unplug marked `NOT TESTED` unless separately authorized | `P27-035` | `[ ] PASS  [ ] FAIL  [ ] NOT TESTED` | |
| **9. Phase Boundary Gate** | Confirmed: Phase 2.7 did NOT perform physical calibration (`CAL-01`–`CAL-05`), did NOT modify `config.py`/`geometry.py`, and did NOT operate cart drive motors | All | `[ ] PASS  [ ] FAIL  [ ] NOT TESTED` | |

---

## 6. Master Test-Case Matrix (`P27-001` – `P27-038`)

| Test ID | Stage | Test Name | Command Safety Classification | LiDAR Motor Required? | Separate Auth Required? |
|---|---|---|---| :---: | :---: |
| `P27-001` | 0 | Power Architecture & Component Physical Identification | `READ-ONLY` (Physical) | No | No |
| `P27-002` | 0 | Independent Electrical Verification of Motor-Power Isolation Switch | `READ-ONLY` (Physical DMM) | No | No |
| `P27-003` | 0 | Raspberry Pi 5, Arduino, and LiDAR Power-Rail Independence Check | `READ-ONLY` (Physical DMM) | No | No |
| `P27-004` | 0 | Mechanical Immobilization & Stationary Workspace Safety Verification | `READ-ONLY` (Physical) | No | No |
| `P27-005` | 1 | LiDAR Power, USB-Serial Adapter, & Voltage Compatibility Inspection | `READ-ONLY` (Physical) | No | No |
| `P27-006` | 1 | Raspberry Pi 5 USB Host Connection & Cable Condition Inspection | `READ-ONLY` (Physical) | No | No |
| `P27-007` | 1 | Grounding Continuity & Power Interference Inspection | `READ-ONLY` (Physical) | No | No |
| `P27-008` | 1 | Cable Strain Relief & Mechanical Turret Clearance Inspection | `READ-ONLY` (Physical) | No | No |
| `P27-009` | 2 | Raspberry Pi 5 Boot Stability, CPU Load, Memory, & Thermal Check | `READ-ONLY` | No | No |
| `P27-010` | 2 | USB Enumeration & LiDAR Serial Device Disambiguation | `READ-ONLY` | No | No |
| `P27-011` | 2 | Serial Device Permissions & Group Membership Check | `READ-ONLY` | No | No |
| `P27-012` | 2 | Active Process & Serial Port Lock Conflict Check | `READ-ONLY` | No | No |
| `P27-013` | 2 | Python Environment, Driver Import, & Diagnostic Utility Verification | `READ-ONLY` | No | No |
| `P27-014` | 2 | Output Directory Permissions & Free Storage Verification | `READ-ONLY` | No | No |
| `P27-015` | 3 | Passive LiDAR Serial Communication & Device Info Query (`get_info()`) | `PASSIVE HARDWARE CHECK` | No | **Yes** |
| `P27-016` | 3 | Passive LiDAR Health Status Query (`get_health()`) | `PASSIVE HARDWARE CHECK` | No | **Yes** |
| `P27-017` | 3 | Active LiDAR Motor Start & Normal Stop Functional Check | `ACTIVE LiDAR TEST` | **Yes** | **Yes** |
| `P27-018` | 3 | Active Motor Stop & Post-Disconnect A1 DTR Idle-State Verification | `ACTIVE LiDAR TEST` | **Yes** | **Yes** |
| `P27-019` | 4 | Diagnostic Utility CLI Guardrails & Express-Mode Refusal Check | `READ-ONLY` | No | No |
| `P27-020` | 4 | Short Stationary Smoke Capture (`10` Complete Revolutions) | `ACTIVE LiDAR TEST` | **Yes** | **Yes** |
| `P27-021` | 4 | Full 100-Revolution Stationary Baseline Capture (`normal` Mode) | `ACTIVE LiDAR TEST` | **Yes** | **Yes** |
| `P27-022` | 5A | Synchronization & Pre-Sync Discard Validation | `READ-ONLY` | No | No |
| `P27-023` | 5B | Measurement Counts & 4-Population Reconciliation Validation | `READ-ONLY` | No | No |
| `P27-024` | 5C | Multi-Criteria Revolution Completeness Validation | `READ-ONLY` | No | No |
| `P27-025` | 5D | Angular Distribution, 5-Degree Histogram, & Gap Validation | `READ-ONLY` | No | No |
| `P27-026` | 5E | Measurement Quality, Proportions, & Inter-Revolution Consistency | `READ-ONLY` | No | No |
| `P27-027` | 6 | JSON Validity, Metadata, Completeness Criteria, & Driver Limitations | `READ-ONLY` | No | No |
| `P27-028` | 6 | JSON Cleanup Status, Exception Field, & Complete-Only Isolation | `READ-ONLY` | No | No |
| `P27-029` | 6 | Raw Measurements CSV Schema, Phases, & Monotonic Timestamps | `READ-ONLY` | No | No |
| `P27-030` | 6 | Per-Revolution Summary CSV Schema & JSON Parity Validation | `READ-ONLY` | No | No |
| `P27-031` | 7 | Normal Capture Completion Cleanup Verification | `READ-ONLY` (Post-check) | No | No |
| `P27-032` | 7 | Controlled Operator Keyboard Interruption (`Ctrl+C`) & Cleanup Test | `ACTIVE LiDAR TEST` | **Yes** | **Yes** |
| `P27-033` | 7 | Offline Fault-Injection Matrix Verification (`tests/test_lidar_diagnostic.py`) | `READ-ONLY` | No | No |
| `P27-034` | 7 | Report Write Failure Behavior Assessment (Offline Mocked Path) | `READ-ONLY` | No | No |
| `P27-035` | 7 | Comm-Loss, USB Disconnect, & Blocking-Read Limitation *(Gated)* | `ACTIVE LiDAR TEST` (Gated) / `READ-ONLY` (Offline) | **Yes** *(if live)* | **Yes** *(if live)* |
| `P27-036` | 8 | Multi-Run Stationary Repeatability Capture Execution (Runs A, B, C) | `ACTIVE LiDAR TEST` | **Yes** | **Yes** |
| `P27-037` | 8 | Cross-Run Quantitative Repeatability Comparison | `READ-ONLY` | No | No |
| `P27-038` | 8 | Cross-Run Missing-Sector & 5-Degree Histogram Persistence Comparison | `READ-ONLY` | No | No |

**Summary Counts:**
- **Total test cases:** `38` (`P27-001`–`P27-038`)
- **Tests requiring LiDAR motor operation:** `7` (`P27-017`, `P27-018`, `P27-020`, `P27-021`, `P27-032`, `P27-035` [live drill], `P27-036`)
- **Passive / read-only tests (no LiDAR motor power required):** `31` (`8` physical Stage 0–1 inspections + `21` `READ-ONLY` OS/offline tests + `2` `PASSIVE HARDWARE CHECK` serial queries `P27-015`–`P27-016`)
- **Tests requiring separate hardware authorization:** `9` (`P27-015`, `P27-016`, `P27-017`, `P27-018`, `P27-020`, `P27-021`, `P27-032`, `P27-035` [live drill], `P27-036`)

---

## 7. Evidence Retention Checklist

Archive all items below in a dated folder (e.g., `logs/phase_2_7_evidence_YYYYMMDD/`) for final-year research project evaluation and audit traceability:

- [ ] Stage 0 photographs: motor isolation switch, BTS7960 `B+`/`B-` with DMM reading `0.0 V DC`, chocked/immobilized cart in test room, and as-built power-rail diagram.
- [ ] Stage 1 photographs: RPLiDAR A1 connector, USB-UART adapter labels, labeled USB cables at Pi 5, cable routing, and optical window.
- [ ] Stage 2 preflight transcript: `uptime`, `free -h`, `vcgencmd`, `lsusb`, `/dev/serial/by-id/`, `dmesg`, `id`, `pgrep`, `fuser`, `py_compile`, `unittest` (12/12), `df -h`.
- [ ] Stage 3 communication transcript: `get_info()` dict, `get_health()` tuple, motor start/stop & 10-second post-disconnect observation notes.
- [ ] Stage 4 artifacts: CLI guardrail transcript (`P27-019`), `p27_smoke_{report.json,raw.csv,revs.csv}`, `p27_baseline_{report.json,raw.csv,revs.csv}`.
- [ ] Stage 5 & 6 validation transcripts (`P27-022`–`P27-030`).
- [ ] Stage 7 transcripts & `p27_ctrlc_{report.json,raw.csv,revs.csv}`.
- [ ] Stage 8 artifacts: `p27_rep_{a,b,c}_{report.json,raw.csv,revs.csv}` and cross-run comparison tables (`P27-037`–`P27-038`).
- [ ] Completed Stage 9 Acceptance Checklist with operator & supervisor signatures and explicit acknowledgment of `rplidar.py` limitations.

---

## 8. Prohibited Commands Reference (`PROHIBITED WITHOUT SEPARATE AUTHORIZATION`)

The following commands are **explicitly prohibited** during Phase 2.7:
- **`PROHIBITED WITHOUT SEPARATE AUTHORIZATION`:** `python3 main.py` (launches full navigation/control stack)
- **`PROHIBITED WITHOUT SEPARATE AUTHORIZATION`:** `CARTMATE_SHADOW_MODE=1 python3 main.py` (Shadow Mode live runtime)
- **`PROHIBITED WITHOUT SEPARATE AUTHORIZATION`:** `python3 hardware/teleop_test.py` (manual motor teleoperation)
- **`PROHIBITED WITHOUT SEPARATE AUTHORIZATION`:** Any direct serial write of `MOVE_FORWARD`, `MOVE_BACKWARD`, `TURN_LEFT`, `TURN_RIGHT`, or `RESET_ESTOP` to `/dev/ttyACM0`, or any `arduino-cli` / `avrdude` firmware upload.
