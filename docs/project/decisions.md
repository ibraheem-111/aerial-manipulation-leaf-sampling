# Decision log

Every significant project decision: what was decided, why, and what came of it. Newest decisions go at the
bottom of their section. Results quoted here are pointers; the full numbers live in the files linked.
Sim = simulation, HW = the real drone.

## Scope and platform

**2026-09-24: Re-scope from the aerial_contact bench to a quadrotor with a 3-DoF arm.**
Agreed with Prof. Das (handoff written 2026-10-01): the project was redefined around a quadrotor carrying an arm on top, inspired by UMI-on-Air
(arXiv 2510.02614) but not a reproduction of it: an underactuated quad (or upright hexarotor), simulation
first, hardware if time allows. The pinned-drone downwash bench was superseded (see
[history.md](history.md)). On 2026-10-15 the focus was named: aerial manipulation for leaf sample return.
Rule: the paper's name is not used in repo or product names.

**2026-10-08: UMI-on-Air code evaluated, not adopted as the base.** Its sim was run to learn the pipeline
(diffusion policy + whole-body MPC + guidance). Kept lessons: pin acados to the commit the code was tested
with (newer master silently broke an MPC cost), and use `pgrep -x` rather than `pkill -f`.

**2026-10-08: Airframe DJI F450 with DJI E310 propulsion** (2312 960 KV motors, 9450 props, 7.85 N per
rotor at 12 V). Why: it is the lab's airframe. Masses beyond the frame and motors are estimates.

**~2026-10-15: Arm ROBOTIS OpenMANIPULATOR-X, reduced to its 3 pitch joints** (OMX joints 2–4). Why:
published URDF masses and inertias (Apache-2.0), Dynamixel XM430 servos. The arm works in the vertical
plane and the drone yaws to point it. Reviewed 2026-11-13 and kept: the shoulder needs about 2 N·m (arm
plus a 4 N push), more than an XL430's 1.5 N·m stall torque. XL430s could replace only the elbow and wrist
(about 50 g saved).

## Simulation and control

**2026-10: Simulator MuJoCo** (Isaac Lab later only if RL comes in). On 2026-10-15 MuJoCo was kept as the
physics behind PX4 SITL through a custom lockstep bridge, instead of moving to Gazebo. Why: keep the tuned
model, contact and results, and the exact model check (the MPC's CasADi model matches MuJoCo's
accelerations to about 1e-9).

**~2026-10-15: MPC stack CasADi + acados**, SQP-RTI, Gauss–Newton, HPIPM, N = 25 × 40 ms (1 s horizon) at
50 Hz. Why: generated C code from the coupled Newton–Euler model solves in about 3 ms, so 50 Hz is
real-time feasible. The arm-coupling terms stay in: without them the drone flips on fast arm motion.

**2026-10-15: Flight goes through PX4 + ROS 2 over uXRCE-DDS**, not scripts stepping MuJoCo. Why: Prof.
Das's requirement, and it carries over to the real drone. PX4 v1.16.2 SITL, unmodified: F450 parameters
are passed as `PX4_PARAM_*` on the `none_iris` airframe, matching `px4_msgs` release/1.16. The desktop uses
ROS 2 Kilted (switched from Jazzy; the reason was not recorded); the laptop stays on Jazzy.

**2026-10-15: Command level is collective thrust + body rates** (`/fmu/in/vehicle_rates_setpoint`), with
arm joint targets on a separate ROS 2 topic. Why: Prof. Das expects attitude-rate setpoints on a real
drone, and PX4 keeps its rate loop and mixer, so no firmware change and a direct port to the Cube Black.
Consequence: PX4's rate loop is modelled inside the MPC as a torque source.

**~2026-10-15: Force control = admittance outer loop + force feedforward into the MPC.** Why: through PX4
only motion can be commanded, and an underactuated quad pushes by tilting. Admittance is a pure damper on
the reference, δ̇ = k_a (F_des − F̄), k_a = 0.006 m/(s·N), clamped to [−10, 50] mm, along n̂ only (hybrid
force/position). The feedforward f_ext = −n̂ F_des lets the MPC plan the lean. Consistent with Hogan 1985
and the aerial impedance work of Ryll et al. 2019 and Bodie et al. 2019.

**~2026-10-15: Contact hysteresis**: enter above 0.3 N, leave below 0.1 N for 0.1 s. Why: the feedforward
toggled on a noisy force signal and lost contact. Contact lost under realistic conditions: 45% → 6.6%.

**~2026-10-15: Kalman disturbance estimator in free flight only.** It halves base drift in free flight but
made every in-contact run worse (likely friction and torque at the board that a hub-force estimate cannot
represent).

**2026-10-23: Identify PX4's rate loop from data instead of guessing τ.** Excitation flights (seeds 0–1
fit, seed 2 held out): roll 0.034 s, pitch 0.066 s, first order. Yaw stayed at 0.05 s at first because the
identified first-order yaw crashed 2 of 4 pushes; on 2026-11-06 it got a full model (τ 0.393 s, K 1.352,
0.104 s delay as a Padé state, VAF 99.2%) behind `--yaw-model`.

**2026-11-05/06: The 4 N push undershoot through PX4 is an actuator limit.** Truth-state test 3.50 vs
3.42 N (not the estimator); `--cancel-contact-moment` + `--yaw-model` reach 4.06 N in ideal conditions;
realistic stays about 3.5 N with motors saturated 23–25% of the push. Supports more thrust (4S, bigger
motors).

**2026-11-06: Per-rotor thrust bounds in the MPC: built, left off.** They destabilized contact (one flip).

**2026-11-06: Contact model inside the MPC: kept on branch `exp/contact-model-mpc`, not merged.** Mean
force fixed (4.07 N) but integral overshoot made the RMS error worse. Its commit 7f0b6c1 duplicates a fix
on main and would conflict.

**2026-11-06: Simulated motion capture as PX4 external vision.** Why: GPS put 1–3 cm of error on the end
effector, and a mocap lab is the plan for real flights. End-effector RMS 29.8 → 10.6 mm.

**2026-11-13: Battery 4S.** DJI rates the E310 at 350 g per rotor on 3S and 400 g on 4S; the 1.62 kg build
is about 405 g per rotor. The lab's packs turned out to be 4S. 4S thrust is not in DJI's spec: measure it
before rerunning the sim with it.

**2026-11-13: Not done: forward-predicting the state by the solve time.** The unmodelled 3 ms solve +
20 ms command hold are small next to the 34–66 ms rate lags. Revisit if hardware shows problems.

## Hardware

**2026-11-16: Run a trimmed PX4 v1.16.2 on the Cube Black, never stock or "PX4 Pro Stable".** Stock 1.16.2
with an SD card mounted, and 1.17 even without one, exhausted the FMUv3's 256 KB RAM (USB input stopped,
commands unacknowledged). 40 unused modules removed; flash 2.01 → 1.48 MB, static RAM 29.3 → 24.7 KB. Kept
v1.16.2 to match the simulation and `px4_msgs`. A Cube Orange on the same carrier would be the real fix.

**2026-11-16: Original SD card backed up, then wiped.** Backup on the laptop at
`~/px4_sd_card_backup/2026-11-16_cube_black/` (lab logs, PX4 1.15.2, 2024–2025).

**2026-11/12: Free RAM by turning things off:** `GPS_1_CONFIG=0` (no GPS fitted), then no SD card with
`SDLOG_MODE=-1` and `SYS_DM_BACKEND=-1`. Free heap 10,416 → 23,968 B; 18,896 B with uXRCE-DDS running.
Cost: no flight logs. Revisit before the first flight.

**2026-12-03: Hardware bring-up lives in `hardware/`**, separate from the sim (commit c55c033).

**2026-12-03: Companion link on TELEM2 at 921,600 baud over a 3.3 V FTDI cable**, uXRCE-DDS. Verified:
agent session, 51 topics.

**2026-12-12: The SiK radio pair carries MAVLink on TELEM1** so QGroundControl works wirelessly. DDS stays
on TELEM2 by cable. DDS over a radio needs a second pair, 57600 baud, `MAVLINK=0` on the radios and a trimmed
topic list.

**2026-12-12: RC is a DSM autobind satellite on the carrier's SPKT/DSM port** (3.3 V), and
`COM_RC_IN_MODE` was switched from joystick to RC.

**2026-11-16: PX4, not ArduPilot, on the real drone.** Why: the same version as the simulation (v1.16.2),
so the same ROS 2 node and uXRCE-DDS topics run on hardware. The Hawks-Work guide's ArduPilot/Mission
Planner steps were adapted to PX4/QGC instead.

**2026-11-16: Companion computer: ODROID-H5** (Prof. Das), starting with an older ODROID in the lab. The
H5 takes 11–20 V, so a 4S pack can feed it directly; a 6S upgrade would need a step-down regulator.

**Standing: 4S only (DJI 420 ESCs max 17.4 V); a serial GPS** (Here2-style) because the trimmed build has no
CAN GPS support.

## Project organisation

**2026-12-12: All project knowledge consolidated in this repo**, indexed by [`AGENTS.md`](../../AGENTS.md),
one owner file per topic. The Sep 2026 aerial_contact code and docs were imported into `legacy/`.
