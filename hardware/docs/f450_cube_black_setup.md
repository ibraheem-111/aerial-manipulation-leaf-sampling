# F450 + Cube Black setup guide (PX4 v1.16)

Adapted from the [Hawks-Work F450 guide book](https://www.hawks-work.com/pages/f450_guide_book), which
assumes a Pixhawk 2.4.8 running ArduPilot, Mission Planner and a FlySky FS-i6X. This version is for
**our** drone: Hex Cube Black on the standard carrier, **PX4 v1.16** (to match the simulation),
**QGroundControl**, DJI E310 propulsion (2312 motors, 420-series ESCs).

Marked **[verify]**: from memory or not yet checked on this drone. Everything else is either from the
manufacturer's spec or seen on the hardware.

## What we have / what is missing

| Part | Status |
|---|---|
| F450 frame (bottom plate = power distribution board, **no regulator, no current sensing**) | have |
| Cube Black + standard carrier, PX4 running, USB works | have |
| 4 × DJI 2312 motors + DJI 420-series ESCs (2S–4S, **17.4 V max**, 20 A cont., per DJI spec) | have |
| 4S LiPo (Turnigy MultiStar 4S 5200 mAh 12C; HRB 4000 mAh 60C — confirm 4S by 5-wire balance lead) | have |
| LiPo balance charger, LiPo bags | bags seen; charger **find** |
| Power module for POWER1 (5 V to the Cube + V/I sensing) | **missing** — required to fly |
| RC transmitter + receiver | **missing** — required to fly |
| GPS + compass (+ safety switch, usually on the GPS) | **missing** — required outdoors |
| Props (DJI 9450, matched CW/CCW) | **check** |
| Telemetry radio | optional |

## Differences from the Hawks-Work guide

| Hawks-Work (Pixhawk 2.4.8, ArduPilot) | Ours (Cube Black, PX4 v1.16) |
|---|---|
| Mission Planner | **QGroundControl**. PX4 is configured from QGC. |
| ArduPilot firmware | **PX4 v1.16** (QGC → Vehicle Setup → Firmware). Cube Black is PX4's `px4_fmu-v3` target **[verify]**. |
| Reverse Ch 2 on the transmitter | **Don't.** QGC's radio calibration detects and stores reversed channels itself **[verify]**. |
| RC failsafe: Ch 3 end point 120 % trick, radio 3 < 975 | Same idea in PX4: receiver failsafe drives throttle below `RC_FAILS_THR`, or use a receiver that stops sending on signal loss (SBUS/PPM receivers usually can) **[verify]**. |
| CH7 = RTL | **No RTL yet** (no GPS). Put a **kill switch** on a switch instead (`RC_MAP_KILL_SW`). |
| ESC calibration (throttle high, plug battery...) | **Skip.** DJI 420 ESCs use a fixed throttle range and don't do the stick calibration **[verify]**. Check the start-up point on the Actuators page instead. |
| Safety switch hold 2 s | No safety switch without a GPS module. Either fit one or set `CBRK_IO_SAFETY = 22027` (bypasses it) **[verify]**. |
| Arm: left stick bottom-right 3 s | PX4: throttle low + yaw right ≈ 1 s; disarm throttle low + yaw left. Or an arm switch. |
| Loiter mode for beginners | PX4 **Position** mode needs GPS or mocap. Without either: **Stabilized** / **Altitude**. |
| Battery charged over USB | Our packs: **LiPo balance charger only**, in a LiPo bag. |
| Max takeoff ≈ 1.8 kg (their motors) | E310: DJI recommends **≤ 400 g per rotor on 4S → ≈ 1.6 kg total**. Weigh the drone. |

## Part 1 — Frame

1. **Red arms = front, white arms = back** (same as the guide). Cube on top, battery in the middle, arm/payload underneath.
2. **Cube orientation:** arrow on the Cube points to the front (between the red arms). If it can't, set `SENS_BOARD_ROT` to match.
3. Mount the carrier on its foam / double-sided tape; keep the micro-USB socket reachable (cables in front of it caused the earlier "power but no data" fault).
4. Motor positions and spin, looking down, nose forward — PX4 quad-X (same numbering as the guide):

   | Output | Position | Spin |
   |---|---|---|
   | MAIN 1 | front-right | CCW |
   | MAIN 2 | rear-left | CCW |
   | MAIN 3 | front-left | CW |
   | MAIN 4 | rear-right | CW |

## Part 2 — Wiring

**High current (thick wires):** battery XT60 → *(power module)* → bottom-plate battery lead → bottom plate → 4 ESCs → motors.
The ESC power wires are already soldered to the bottom plate. **Never** connect battery voltage to the Cube, POWER1 or the servo rail.

**Low current:**
- **ESC signal leads** (thin orange/red/brown) → carrier **MAIN OUT 1–4** in the order above. Dark wire on the ground (−) row, light wire on signal (S). Check the row labels on the carrier.
- **Power module** 6-pin cable → carrier **POWER1** (when we have one; Hex Power Brick / Brick Mini fit directly, generic modules may need an adapter cable **[verify]**).
- **RC receiver** → carrier **RCIN** (PPM or SBUS) **[verify which the lab's receiver outputs]**.
- **GPS** → carrier **GPS1** (when we have one).
- **Companion computer (ODROID)** → carrier **TELEM2** via a 3.3 V USB–serial adapter (uXRCE-DDS). Later step.

## Part 3 — RC transmitter

Whatever transmitter the lab has:
1. Bind transmitter and receiver.
2. Output mode PPM or SBUS to match RCIN.
3. Assign: one 3-position switch = **flight mode**, one 2-position switch = **kill switch**.
4. Receiver failsafe: on signal loss, throttle goes **below** the normal minimum (or output stops). Set `RC_FAILS_THR` accordingly after calibration.
5. Don't reverse channels on the transmitter; let QGC's calibration handle it.

## Part 4 — PX4 setup in QGroundControl

USB only, **no battery**, unless the step says otherwise. Close any other program that has the serial port open.

1. **Firmware:** Vehicle Setup → Firmware → PX4 Pro stable (v1.16.x). Unplug USB when asked, replug.
2. **Airframe:** Generic Quadcopter (quad X). Apply and reboot.
3. **Sensors:** Accelerometer, Gyroscope, Level Horizon, Compass (do the compass again once the GPS is mounted, in its final position).
4. **Radio:** calibrate (needs the receiver).
5. **Flight modes:** mode switch → Stabilized / Altitude / (Position once GPS or mocap works). Kill switch.
6. **Safety / failsafes:** RC loss → Land (or Disarm while tethered); low battery (needs power module).
7. **Battery:** `BAT1_N_CELLS = 4`; voltage/current scaling for the power module once fitted.

## Part 5 — Props-off motor test

**Props off.** (Ask Claude to confirm before any motor test.)

1. Battery → bottom-plate lead. Cube on USB. ESCs beep — normal.
2. QGC → Vehicle Setup → **Actuators** → enable sliders.
3. One motor at a time, **5–10 % for ~2 s**. Tape flag on each bell to see direction.
4. Wrong motor spins → move signal leads on MAIN OUT. Wrong direction → swap any two of the three motor wires on that ESC.
5. Unplug battery before USB.

## Part 6 — Battery handling (from the guide, adapted)

- Cell range 4.2 V (full) … 3.5 V (stop using; PX4 low-battery thresholds go here). Below ~3.0 V the pack is likely ruined.
- Storage: 3.8–3.9 V per cell.
- Check cells on the balance lead before every session; reject any puffy or damaged pack.
- Charge only on a balance charger, in a LiPo bag, attended.
- Velcro strap the pack to the frame.
- **Not for this drone:** 6S packs (exceed the 420 ESCs' 17.4 V), LiFePO4 "12.8 V" packs, lead-acid, camera batteries.

## Part 7 — Props and first hover

- Props: match each prop's hub/cap colour to its motor (CW vs CCW) — the guide's "silver caps on 1 and 2" convention **[verify on our props and motors]**.
- First hover only with: power module, RC with a working kill switch, failsafes set, tethered or in the mocap lab.
- Order: transmitter on → battery in → wait for PX4 ready → arm → Stabilized hover → land → disarm → battery out → transmitter off.
- Offboard (MPC) control only after manual hovers are solid.
