# Project history

How the project got to where it is, in order. Decisions and their reasons are in [decisions.md](decisions.md);
current hardware state is in [`hardware/README.md`](../../hardware/README.md); simulation results are in the
[README](../../README.md) and [`src/uam_quad/docs/wbmpc.md`](../../src/uam_quad/docs/wbmpc.md).

## Course frame

RAS 593 Applied Project (3 credits), Arizona State University, Fall 2026, supervised by Prof. Jnaneshwar
Das (DREAMS Lab). Enrolled 2026-08-26 under the title "Aerial contact with flexible targets". The final
deliverables for the fall (paper, presentation, simulation code, data and plots) were due 2026-12-04. The
project can continue into Spring 2027.

## Phase 0: choosing a topic (Jun–Aug 2026)

- Prof. Das's suggested directions included active perception for semantic mapping and, as an open
  problem, **autonomous leaf sample return**.
- 2026-08-21: the topic became **holding contact with a flexible target (a leaf) from a drone**. The hard
  part is the drone's own rotor airflow. Plan: a probe first, then a 2-DoF linkage and a gripper. Prof.
  Das preferred starting in simulation.
- Key physics argument: a probe **on top** of the drone puts the target in the weak rotor **inflow** (about
  0.29 v_i at one rotor radius) rather than the wake below, so the target is drawn toward the drone, and the
  disturbance moves onto the vehicle as ceiling effect.
- Background reading assigned: D. Cohen, MS thesis, ASU, 2022 (Iris quadrotor with a 3-DoF arm, simulation
  only, tree modelled as a torsional spring of 7.0 / 0.7 / 0.07 for stiffness / damping / inertia; no
  aerodynamics).

## Phase 1: the aerial_contact Gazebo bench (Sep 2026) → `legacy/`

- ROS 2 Jazzy + Gazebo Harmonic on the laptop. A PX4 x500 **pinned in place** under a 15 × 3 cm, 10 g strip
  on a spring-damper hinge; a C++ Gazebo plugin adds actuator-disc inflow torque on the strip (Gazebo has
  no rotor airflow); a Python ODE predicts the same motion as a reference.
- 2026-09-12: **8/8 validation checks passed** (run `baseline-20260912`). Extra deflection from airflow:
  0.81° at 0.20 m standoff, 0.01° at 0.65 m. These magnitudes are synthetic, never calibrated.
- Lessons: Gazebo needs the airflow added explicitly; a free ringdown only identifies the ratios of
  stiffness, damping and inertia; nothing here flew PX4 or modelled contact.
- 2026-09-24: **re-scoped** to a quadrotor carrying a 3-DoF arm on top (inspired by UMI-on-Air). Prof.
  Das asked for attitude control and dynamics modelling first. The bench was superseded; its code and
  docs are kept in [`legacy/`](../../legacy/README.md).

## Phase 2: simulation of the arm-carrying quadrotor (Oct–Nov 2026, desktop)

- 2026-10-15: the repo starts. MuJoCo model of the F450 + OpenMANIPULATOR-X (3 pitch joints, 1.62 kg),
  coupled equations of motion checked against MuJoCo, geometric PID, LQR/LQI, whole-body MPC
  (CasADi + acados), admittance force control, Kalman disturbance estimator.
- Same day: MuJoCo becomes the physics behind **unmodified PX4 v1.16.2 SITL**, and the MPC flies as a
  ROS 2 node sending collective thrust + body rates over uXRCE-DDS. Simulation demo for Prof. Das due
  that week (Linear IBR-42).
- 2026-10-23: PX4's rate loop identified from excitation flights; touch-and-push flown through PX4.
- 2026-11-05/06: the 4 N push undershoot traced to motor saturation; yaw-loop model, motion capture as
  external vision (end-effector RMS 29.8 → 10.6 mm), contact-model experiment (branch
  `exp/contact-model-mpc`).
- 2026-11-10: simulation prepared for a presentation (IBR-52).

## Phase 3: hardware bring-up (Nov–Dec 2026, laptop)

- 2026-11-16: the lab's drone arrived with only the frame, motors, ESCs and a Cube Black running PX4
  1.15.2. Prof. Das: the project drone will likely get an **ODROID-H5** companion computer, starting with
  an older ODROID in the lab. The Cube's original SD card was backed up and wiped.
- 2026-11-16: QGC's "Stable" (1.17) and stock 1.16.2 both ran the Cube Black out of RAM → **trimmed
  PX4 v1.16.2** firmware; props-off actuator test verified on the outputs.
- 2026-11-17: batteries found in the lab (4S packs), Power Brick Mini found; motor sizing concern: the
  E310 set is rated 800 g per rotor and designed for 330–350 mm frames.
- 2026-12-03: setup guide adapted from the Hawks-Work F450 guide; wiring diagrams; hardware moved into
  `hardware/`. Power Brick Mini → POWER1 cable made by hand (Molex CLIK-Mate to JST-GH 6-pin).
- 2026-12-03/04: SD card removed and logging/mission storage turned off to free RAM; uXRCE-DDS over an FTDI
  cable on TELEM2 brought up (51 topics, 18,896 B heap left).
- 2026-12-12: SiK radio pair working on TELEM1 (QGC wireless); DSM receiver bound and calibrated; **armed
  from the transmitter with motors spinning, props off**.
- 2026-12-12: all project knowledge consolidated into this repo ([`AGENTS.md`](../../AGENTS.md)).
