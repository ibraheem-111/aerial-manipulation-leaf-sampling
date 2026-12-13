# Hardware: F450 + Cube Black

The real drone. This file is the **single source for the hardware's current state**: what is on the drone,
how it is connected and configured, and what is known to go wrong. The step-by-step procedure is in
[`docs/f450_cube_black_setup.md`](docs/f450_cube_black_setup.md). The controller is shared with the
simulation: `src/uam_quad/scripts/mpc_px4_node.py` talks to PX4 over uXRCE-DDS, so on hardware the same node
runs against the real flight controller instead of SITL.

| Path | What |
|---|---|
| [`docs/f450_cube_black_setup.md`](docs/f450_cube_black_setup.md) | Setup procedure: wiring, RC, PX4 setup in QGroundControl, props-off motor test, battery handling, first hover |
| `docs/f450_cube_black_wiring.drawio`, `docs/f450_cube_black_wiring_detailed.drawio` | Wiring diagrams (open in draw.io / diagrams.net) |
| `scripts/pixhawk_check.py` | Read-only MAVLink check: identity, firmware, key parameters, live attitude and IMU. Never arms. |
| `scripts/motor_test.py` | Props-off motor test, one motor at a time at low throttle |
| `scripts/sik_radio.py` | SiK telemetry radio: read settings and link stats (read-only unless `--set`) |
| `px4_firmware/build_px4_fmu_v3_trimmed.sh`, `px4_firmware/px4_fmu_v3_trim.diff` | PX4 v1.16.2 for the Cube Black (FMUv3) with unused modules switched off; output in `firmware/` (not in git) |

Run the scripts from the repo root, in an environment with pymavlink and pyserial (`.venv-ros`). Close
QGroundControl first: only one program can hold a serial port.

```bash
source setup/env_ros.sh
python hardware/scripts/pixhawk_check.py --no-stream
python hardware/scripts/sik_radio.py /dev/ttyUSB0
```

## Current state (bench, Dec 2026; not flown)

### Airframe and power
- DJI F450 frame (the bottom plate is the power board), DJI 2312 motors, DJI 420-series ESCs (2S–4S,
  **17.4 V max: never 6S**), 4S LiPo packs (Turnigy MultiStar 5200 mAh, HRB 4000 mAh).
- Hex Power Brick Mini on POWER1: cable fitted. The battery parameters on the Cube (`BAT1_V_DIV 12.11`,
  `BAT1_A_PER_V 15.39`) were inherited from the lab and are **not yet checked** against a multimeter.
- Not on the drone yet: the arm, the companion computer (ODROID), a GPS.

### Flight controller
- Hex Cube Black on the standard carrier. FMUv3, STM32F427, 256 KB RAM. Verified identity: bootloader
  USB `2dae:1001 CubeBlack-BL`; PX4 app `26ac:0011` (named "PX4 FMU v2.x" by every PX4 version);
  `board_id 9`, `PX4_FMU_V3`.
- **Runs the trimmed PX4 v1.16.2** from `px4_firmware/`, flashed through QGC → Firmware → Advanced →
  Custom firmware file. **Do not flash "PX4 Pro Stable" from QGC**: 1.17 ran out of RAM even with no
  SD card, and stock 1.16.2 with any SD card mounted stops reading USB (no parameters, no command ACKs).
  Trim result: flash 2,010,920 → 1,478,240 B, static RAM 29,292 → 24,700 B.
- **No SD card**, to save RAM: `SDLOG_MODE=-1` (logging off) and `SYS_DM_BACKEND=-1` (mission storage
  off). So there are **no flight logs**. Decide before the first flight whether to fit a card for logging.
- Free heap (PX4 shell `free`): 23,968 B idle, 18,896 B with the uXRCE-DDS client running.
- The card that came with the Cube was backed up to `~/px4_sd_card_backup/2026-11-16_cube_black/` on the
  laptop (lab logs from PX4 1.15.2, 2024–2025) and wiped.

### Ports

| Carrier port | Connected | Protocol | Status |
|---|---|---|---|
| USB | laptop (bench only) | MAVLink | works |
| TELEM1 | SiK radio B | MAVLink 57600 (`MAV_0_CONFIG=101`) | **works**: QGC connects wirelessly |
| TELEM2 | FTDI TTL232R-3V3 cable to the laptop | uXRCE-DDS (`UXRCE_DDS_CFG=102`, `SER_TEL2_BAUD=921600`) | **worked**: agent session up, 51 topics |
| SPKT/DSM | DSM2/DSMX autobind satellite receiver, 3.3 V | DSM | **works**: bound and calibrated |
| POWER1 | Power Brick Mini | power + V/I sensing | fitted |
| MAIN OUT 1–4 | ESC signals | PWM 1100–1900 µs, 400 Hz | motors spin |
| GPS1 | nothing (`GPS_1_CONFIG=0`) | | needs a **serial** GPS (Here2-style); CAN-only Here3 is not in the trimmed build |

### Telemetry radios
RFD SiK 2.0 on HM-TRP, 915 MHz. Radio A (FTDI FT231X, serial `D30IJL36`) is on the laptop, radio B (FT230X,
`DN04S98S`) on the drone. They are **paired**, with identical settings:
`SERIAL_SPEED=57 AIR_SPEED=64 NETID=25 TXPOWER=20 ECC=0 MAVLINK=1 MIN_FREQ=915000 MAX_FREQ=928000
NUM_CHANNELS=50 DUTY_CYCLE=100 LBT_RSSI=0 MANCHESTER=0 RTSCTS=0 MAX_WINDOW=131`.
A third radio has a broken USB port.

### RC
- DSM satellite on SPKT. Throttle ch 3, **kill switch ch 5**, flight-mode switch ch 6, **arm switch ch 7**.
- `COM_RC_IN_MODE` was changed from "Joystick only" so PX4 uses the receiver.
- Mode slots at last check: 1 Offboard, 4 Position, 6 Manual. Position needs GPS or mocap and Offboard
  needs the ROS node, so put **Stabilized / Altitude** on the switch for first flights.
- Armed from the transmitter with the motors spinning, **props off**.

### Not done before a first hover
Battery settings checked against a multimeter (4S, `BAT1_V_DIV`); airframe preset (DJI F450); sensor
calibration with the board orientation; motor order and direction check; props fitted to match; failsafes
(RC loss → Land, low battery) tested props off; kill-switch test; battery strapped and centre of gravity
checked; Stabilized/Altitude on the mode switch; a decision on logging (no SD card = no logs).
Procedure: [`docs/f450_cube_black_setup.md`](docs/f450_cube_black_setup.md).

### Other parameters seen on the Cube (inherited from the lab)
`SYS_AUTOSTART 4001` (generic quad X), `CBRK_IO_SAFETY 22027` (safety switch bypassed), `COM_MOT_TEST_EN 1`,
`EKF2_GPS_CTRL 7`, `EKF2_EV_CTRL 0` with `EKF2_HGT_REF 3` (half-configured mocap: clean up before using
mocap), `MNT_MODE_IN 3` (no gimbal; the module is compiled out).

### Wiring notes
- Power Brick Mini → POWER1 cable is hand-made: Molex CLIK-Mate (brick end) to JST-GH 1.25 mm 6-pin.
  Pins: 5 V on 1–2, current sense on 3, voltage sense on 4, GND on 5–6. JST-GH terminals take 26–30 AWG.
- DShot on the Cube Black works only on AUX 1–6; the ESCs here use PWM on MAIN 1–4.
- CRSF/ELRS receivers did not work on RCIN with this board and build; use DSM (SPKT) or SBUS/PPM (RCIN).
- Servo outputs and `/fmu/in/actuator_servos` remain available for an arm or gripper.
- The old "power but no USB data" fault was cables pressing on the micro-USB socket.

### Known hardware concerns
- **Motors may be undersized.** The E310 set is rated 800 g thrust per rotor at 12 V and designed for
  330–350 mm frames; the F450 is 450 mm, and the realistic simulated 4 N push saturates the motors
  23–25% of the time. Measure 4S thrust before the arm goes on.
- **RAM is tight** on the FMUv3. A Cube Orange on the same carrier would remove the problem.
- Planned companion computer: ODROID-H5 (11–20 V input); the arm will need its own 12 V regulator.

## Gotchas

- **Serial port busy:** QGC (SiK auto-connect, `/dev/ttyACM*`), `screen`, MicroXRCEAgent and the scripts
  all compete for ports. Check with `fuser /dev/ttyUSB0`.
- **Find devices by serial, not number:** `ls -l /dev/serial/by-id/`. `ttyUSB0/1` change on replug.
- **JST-GH plugs on the Cube must click in fully.** A half-seated TELEM1 plug looked like a dead port.
- **SiK command mode:** `+++` with 1 s of silence before and after, no Enter. A radio in command mode stops
  transmitting, so the pair loses its link. Leave with `ATO` (letter O, not zero). `RT…` commands reach
  the paired radio over the air.
- **Baud must match on both sides of every serial link:** PX4 `SER_TELx_BAUD` = radio `SERIAL_SPEED` =
  agent `-b`. Garbage characters in a terminal mean a mismatch, or binary MAVLink.
- **QGC's Firmware page** will reflash a plugged-in SiK radio if you replug it. Cancel unless you mean it.
- **QGC Daily (v5.2) menu names:** "Vehicle Setup" is "Configure"; the motor test page is "Motors".
- **"Not Ready" in QGC:** open the Overall Status list. A kill switch that is on also blocks arming.
  "Operation timeout, aborting transfer" means QGC tried to download files without an SD card: harmless.
- **`MAV_CMD_ACTUATOR_TEST`:** param5 uses MAVLink numbering (Motor1 = 1), not PX4's 101. PX4 sends no
  ACK for an unsupported value, so a wrong number looks like silence.
- **px4_msgs build fails with an `em` / Python error:** CMake found a uv-managed `~/.local/bin/python3.11`.
  Build with `-DPython3_EXECUTABLE=/usr/bin/python3`.
- **MicroXRCEAgent "library not found"** after an install to `/usr/local`: run `sudo ldconfig`.
