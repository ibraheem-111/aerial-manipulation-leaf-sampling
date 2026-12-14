# Whole-body MPC for the F450 + 3-DoF arm

Code: `uam_quad/wbmpc.py` (model + OCP), `scripts/mpc_task.py` (task scene, closed loop, metrics, video).
Status (2026-11-13): flying in MuJoCo on the stock F450 with the ROBOTIS OpenMANIPULATOR-X arm, both standalone
(thrusts mode, the sections below) and through PX4 v1.16.2 SITL (rates mode, the last section).

## Platform used
| Part | Source | Values |
|---|---|---|
| Airframe | DJI F450 spec + DJI E310 propulsion spec; ESC/battery/avionics masses estimated | 1.104 kg airframe, 7.85 N max per rotor (800 g @ 12 V), PX4 quad-X order |
| Arm | ROBOTIS OpenMANIPULATOR-X URDF (Apache-2.0), joints 2–4 only | 0.415 kg moving, links 0.130 / 0.124 / 0.126 m, XM430-W350 (4.1 N·m @ 12 V) |
| Shoulder bracket | OMX link2, merged into the airframe inertia | 0.098 kg |
| Total | | 1.617 kg; hover with arm forward: 5.1 N front, 2.8 N rear |

## Prediction model
State X (19): position p, quaternion Q, world velocity v, body rates ω, 3 joint angles q, 3 joint rates q̇.
Input U (7): four rotor thrusts f and three joint commands q_cmd. Symbols are defined in the README section "Notation".

- **Base:** the coupled Newton–Euler equations from `docs/eom.md`, written symbolically in CasADi. They include the CoM offset c(q), the inertia J(q), and the arm-motion terms ḣ, ċ, c̈ and J̇.
- **Arm:** a critically damped reference model, q̈ = ω_a²(q_cmd − q) − 2ω_a q̇. In the simulator, stiff joint servos with gravity feedforward track this model's output. So the MPC knows q̈, and therefore the arm's reaction on the base.
- **Check against MuJoCo:** the CasADi model matches MuJoCo's accelerations to 10⁻⁹ m/s² and 10⁻⁷ rad/s², and the end-effector position to machine precision (`tests/test_model.py::test_wbmpc_prediction_model_matches_mujoco`).

## Optimal control problem (ACADOS)
- **Horizon:** 25 × 40 ms = 1.0 s. RK4 (2 steps per interval), SQP-RTI, Gauss–Newton Hessian, HPIPM QP solver.
- **Rate:** runs at 50 Hz on the true MuJoCo state, with 500 Hz physics and 20 ms motor lag in the plant.
- **Cost:** nonlinear least squares on:
  - end-effector position (400): the objective
  - base-position anchor (2, or 200 when the base must hold still)
  - upright attitude (40, 40, 20)
  - base velocity (4) and body rates (1)
  - arm posture (0.02), joint rates (0.002)
  - rotor thrusts and joint commands near hover (0.02 each)
- **Constraints:** rotor thrust 0–7.85 N, joint limits, |Q_x|, |Q_y| ≤ 0.6.
- **Reference:** each solve receives a minimum-jerk end-effector trajectory, with base velocity feedforward, sampled across the horizon.

## Tuning lessons
1. **Smooth references, not step targets.** A step target produced bang-bang thrust (0 ↔ 7.85 N) and 33° of tilt. Minimum-jerk references brought this down to 5°.
2. **Keep arm regularization light.** Posture and joint-rate weights of 0.5 / 0.2 made moving the arm "expensive". The MPC then used the base or accepted centimeters of error: 25 mm RMS on a 1 Hz arm sweep. Dropping them to 0.02 / 0.002 gives 0.5–3.5 mm.
3. **Check reachability before blaming the controller.** The first sweep went 8 cm forward, past the OMX workspace with the base fixed (verified by inverse kinematics). The MPC correctly moved the base about 15 mm to cover it.

## Results (`runs/uam_quad/*.json`)
Reach task: hold, then end effector to target A on a post (1.2, 0, 1.35), then B (1.2, 0.45, 1.15), then home.

| Run | EE tracking while moving | Holding at A / B | Max tilt | Rotor thrust | Solve time (median / max) |
|---|---|---|---|---|---|
| Reach | 0.5 mm RMS (2.1 max) | 0.3 / 0.3 mm | 5.2° | 2.7–5.3 N | 2.5 / 3.5 ms |
| Reach, 4 N side push at 12 s | 82 mm max during push | 0.3 / 0.3 mm | 17.4° | 0–7.85 N (brief saturation) | 2.6 / 3.4 ms |
| Fast reach (1 m/s) | 3.5 mm RMS (13.8 max) | 1.8 / 2.0 mm | 14.5° | 2.2–5.9 N | 2.5 / 4.7 ms |

All 1,100 solves converged in every run above.

**Arm sweep:** the base holds still (anchor weight 200, ω_a = 25 rad/s) while the end effector traces a figure-eight in the arm plane (±5 cm in x, ±5 cm in z). Every point is reachable with the base fixed.

| Sweep frequency | With coupling terms | Without coupling terms (ablation) |
|---|---|---|
| 0.2 Hz | 0.5 mm RMS, base ±3 mm, 0.3° | **flips** (tilt > 10° at 3.9 s; joints driven to 5.1 rad/s vs 0.9 with coupling) |
| 0.7 Hz | 1.7 mm RMS, base ±3 mm, 2.7° | flips |
| 1.0 Hz | 3.5 mm RMS, base ±3 mm, 2.9° | flips |

The fast reach task without coupling also flips (154°).

With heavy arm damping (old weights) the ablation made no difference, because the arm never moved fast. The coupling terms are what let the MPC use the arm aggressively and stay stable.

## Run it
```bash
source setup/env.sh && cd src/uam_quad      # from the repo root
python scripts/mpc_task.py --video                       # reach task, plot + json + mp4 in runs/uam_quad (repo root)
python scripts/mpc_task.py --push 4                      # disturbance rejection
python scripts/mpc_task.py --fast [--no-coupling]        # fast moves / ablation
python scripts/mpc_task.py --task sweep --T 13 --arm-wn 25 --w-base 200 --sweep-f 0.7 --video
```

## Limitations and next steps
- **Perfect information:** the simulator gives exact state and the model matches the plant. Next: state-estimation noise, mass and inertia mismatch (±20%), and model error in the arm servos.
- **Thrust as the command:** done. Rates mode (thrust + body rates through PX4) is in the last section.
- **No contact:** the end effector reaches the pad but contact forces aren't modeled. Next: hold contact against a surface or compliant target (the project's open gap), and rotor downwash on the target.
- **Estimated parameters:** airframe masses beyond the frame and motors are estimates. Weigh the lab F450 and update `f450_stock(...)`.

## MPC vs cascaded PID, arm-driven task (`scripts/compare_controllers.py`, 2026-10-15)
The base parks in front of the post and the arm moves the end effector through points around the pad. The PID baseline is an autopilot-style cascade: position PID → geometric attitude PD at 500 Hz, with arm IK from the measured base pose at 50 Hz. The MPC runs at 50 Hz with integral action on the end-effector error.

"Realistic" applies the same conditions to both controllers:
- **Sensor noise:** position 2 mm, attitude 0.3°, gyro 0.02 rad/s, joint encoders 0.002 rad.
- **Delay:** 10 ms on the state the controller sees.
- **Model mismatch:** plant 10% heavier, rotors give 95% of commanded thrust, 30 ms motor lag (model assumes 20 ms).
- **Wind:** Ornstein–Uhlenbeck, mean 0.34 N, σ 0.5 N.

| End-effector error, arm phase (RMS) | PID ideal | MPC ideal | PID realistic | MPC realistic |
|---|---|---|---|---|
| Total | 5.6 mm | 1.1 mm | 39.7 mm | 7.5 mm |
| In the arm plane | 5.6 | 1.1 | 20.2 | 4.9 |
| Sideways (the arm can't reach this direction) | 0.0 | 0.0 | 34.2 | 5.7 |
| Holding on pad (mean) | 0.2 | 0.1 | 37.0 | 8.2 |
| Base off its reference (RMS) | 3.4 | 3.4 | 53.3 | 41.6 |
| Max tilt | 1.0° | 0.9° | 6.8° | 7.1° |

Neither controller saturated the rotors. The MPC solved 100% of problems, at 2.6 ms median.

Caveats:
- **PID gains not retuned:** the baseline uses the geometric controller's default gains (position integral 0.6).
- **Integral action differs:** the MPC has an integrator on the end-effector error, while the PID has one on base position. The PID's slow integrator explains most of its sideways error.
- **First PID run was unfair:** run at the MPC's 50 Hz, the PID's attitude loop went unstable under the 10 ms delay. Real autopilots run that loop at 250 Hz–1 kHz.

## Correction and extended comparison (2026-10-15, later)
**Correction:** the realistic default-PID result above (39.7 mm, no crash) was one lucky run. Over three seeds, and with the gust strength changed from 0.500 to 0.5025 N, the default PID + IK crashes every time. Freezing the arm makes it survive all three seeds (68–99 mm end-effector error), which pins the cause on the decoupled loop: base wobble → IK from the measured base moves the arm → arm reaction moves the base.

### Controllers
- **PID (default):** geometric cascade, position bandwidth 2.5 rad/s, integral 0.6; arm by IK from the measured base pose.
- **PID (tuned):** chosen by `scripts/sweep_wind.py --tune` (18 settings × 2 seeds). Only 2 of 18 survived both seeds; the best is position bandwidth 3.0 rad/s, integral 0.8, no outer end-effector integrator. The other surviving setting was worse (53–85 mm).
- **LQR (fixed):** LQI from `uam_quad/lqr.py`, linearized at hover with the nominal arm pose, with feedback on arm states. **It crashes even in ideal conditions** once the arm swings more than 1 rad from the linearization pose: one gain is valid at one pose.
- **LQR (arm-blind):** the same gain with the arm-state columns zeroed. Ideal: 11 mm.
- **LQR (gain-scheduled):** relinearizes every 0.15 rad of arm motion (33 redesigns in the ideal run), arm states not fed back. With arm-state feedback kept, the scheduled LQR flew but poorly (51 mm).
- **MPC:** whole-body, as above.

### Baseline conditions (mean wind 0.335 N; realistic results over 2 seeds)
| Controller | Ideal: end-effector RMS, arm phase | Realistic: end-effector RMS, arm phase | Realistic: crashes |
|---|---|---|---|
| PID (default) + IK | 5.6 mm | — | 2/2 (plus 3/3 in the recheck) |
| PID (tuned) + IK | 5.6 mm | 27 mm | 0/2 |
| LQR (fixed) + IK | crash | crash | — |
| LQR (gain-scheduled) + IK | 5.5 mm | 30 mm | 0/2 |
| Whole-body MPC | 1.1 mm | 7 mm | 0/2 |

### Wind sweep (`scripts/sweep_wind.py`, gust σ = 1.5 × mean, 2 seeds per cell)
Mean end-effector RMS over the runs that didn't crash; ✗ = crashed runs.

| Mean wind [N] | 0.34 | 0.75 | 1.25 | 1.75 | 2.5 | 3.5 |
|---|---|---|---|---|---|---|
| PID (default) | ✗✗ | ✗✗ | ✗✗ | ✗✗ | ✗✗ | ✗✗ |
| PID (tuned) | 27 mm | ✗✗ | ✗✗ | ✗✗ | ✗✗ | ✗✗ |
| LQR (gain-scheduled) | 30 mm | 78 mm | ✗✗ | ✗✗ | ✗✗ | ✗✗ |
| Whole-body MPC | 7 mm | 21 mm | 59 mm | 89 mm | 139 mm (1 ✗) | 202 mm (1 ✗) |

The drone weighs 15.9 N, so 3.5 N mean with σ 5 N gusts is a severe storm for an F450.

Files: `runs/uam_quad/compare/{tune,wind_sweep,wind_sweep_summary}.json`, `wind_sweep.png`, `compare_4way_realistic.mp4`.

## Touch and push (`scripts/push_task.py`)
**Setup:** a vertical board with a compliant contact (45 ms), and a sphere at the end effector.
- **Force sensing:** the contact force from MuJoCo, filtered, with 0.1 N noise in realistic mode.
- **Admittance loop:** the end-effector reference moves along the board normal at 0.006 m/s per N of force error.
- **Force-aware MPC:** the MPC model takes an external end-effector force parameter (validated against `mj_applyFT` in the tests). Once in contact, the commanded force is fed forward, so the MPC plans the lean.

**Setpoints:** 2 N from 9 s, 4 N from 15 s, release at 20 s.

| Run | 2 N phase: mean ± RMS error | 4 N phase | Contact lost | Max tilt |
|---|---|---|---|---|
| Force-aware, ideal | 1.97 ± 0.28 N | 3.84 ± 0.29 N | 0% | 13.8° |
| Plain MPC, ideal | 0.38 N | 0.43 N | 70% | 2.9° |
| Force-aware, realistic (4 seeds) | 2.16 N | 3.75 N | 6.6% (3.8–10%) | 18.9° |
| Plain MPC, realistic | 0.50 N | 0.70 N | 60% | 7.1° |

**How realistic contact got fixed (2026-10-15):**
- **First attempt:** before the fix, the force-aware run under realistic conditions lost contact 45% of the time (1.71 / 2.89 N, 31° tilt).
- **Isolating the cause:** testing one effect at a time showed the slow disturbances were to blame: model mismatch lost contact 19% of the time and wind 13%. Sensor noise, delay and force noise each stayed under 3%.
- **What fixed it:** contact detection with hysteresis (`CONTACT_ON` = 0.3 N to enter, under 0.1 N for 0.1 s to leave). The force feedforward had been switching on and off with the noisy force signal. An entry threshold of 0.5 N regressed the ideal case to 1.51 N with 6.7% lost; 0.3 N doesn't.
- **What didn't help:** a stiff 10 ms contact bounced and flipped the drone (hence the compliant contact). Tangential integral action (`TANGENTIAL_INTEGRAL`) and the first velocity observer (`wbmpc.DisturbanceObserver`) didn't help either; the observer fought the admittance loop and mistook motor lag for a disturbance.

## Kalman disturbance estimator (`uam_quad/estimator.py`, `scripts/eval_estimator.py`)
**What it estimates:** one world-frame force d on the hub, per axis a [p, v, d] Kalman filter.
- **Prediction:** the nominal model's acceleration from the measured state, the measured contact force and the motor-lagged thrusts.
- **Measurement:** position and velocity.
- **Use:** d goes into the MPC as parameter `p[3:6]`.

It recovers d_z = −2.0 to −2.5 N for the +10% mass and 95% thrust mismatch (−2.4 N expected).

Realistic results, 4 seeds:

| | End-effector RMS | Base deviation RMS | Max tilt |
|---|---|---|---|
| MPC + end-effector-error integrator | 9.1 mm | 41.9 mm | 6.9° |
| MPC + Kalman estimator | 8.9 mm | 21.9 mm | 8.0° |

| Push, estimate in contact | Contact lost | 4 N mean | Max tilt |
|---|---|---|---|
| none | 6.6% | 3.75 N | 18.9° |
| live y, z (`est_axes="tangential"`) | 16.8% | 3.62 N | 22.2° |
| live z only (`"vertical"`) | 9.8% | 3.61 N | 18.5° |
| free-flight value held (`"freeze"`) | 30.9% | 3.33 N | 35.6° |

**Conclusion:** use the estimator in free flight, where it halves base drift, and leave it out while in contact.
- **Likely cause (not tested):** the board adds friction and a torque through the arm that a force-only, hub-located estimate can't represent.
- **Next:** a 6-D wrench estimate with a 3-axis end-effector force sensor.

## Through PX4 SITL: rates mode (2026-10-15 to 2026-11-13)
The same MPC flies through unmodified PX4 v1.16.2 SITL (`scripts/mpc_px4_node.py`, launched by
`scripts/px4_experiment.py`). How to run it, the run naming and the gotchas are in the README section
"Run with PX4 and ROS 2". The PX4 runs write to `runs/uam_quad/px4/` (not in git).

**Model changes for PX4 (`MPCParams(input_mode="rates")`).**
- The input is U = [T, ω_cmd, q_cmd]: collective thrust, body-rate setpoint (sent to `/fmu/in/vehicle_rates_setpoint`) and arm targets.
- PX4's rate loop is a torque source inside the coupled equations:
  M_rate = J diag(1/τ)(ω_tgt − ω) + ω × Jω − m c × g_B, where ω_tgt = ω_cmd (with `--yaw-model`, its yaw
  component is the delayed, scaled command). The last term is the steady gravity moment, which
  PX4's rate integrator cancels.
- The node sets `arm_wn = 25`, `w_base = 200`, `w_rate_cmd = 0.5` and `w_thcmd_rel = 0.5`. The last one is a cost on
  q_cmd − q, which damps a 12.5 Hz arm-command limit cycle.
- The other costs are unchanged, and the horizon is still 25 × 40 ms. T is bounded by 0 and 4 × 7.85 N, and |ω_cmd| by (3, 3, 1.5) rad/s.
- Options:
  - `--cancel-contact-moment` (`rate_int_cancels_contact`): PX4's rate integrator also cancels the steady moment of the contact force, r_ee × f_ext.
  - `--yaw-model` (`yaw_rate_model`): the identified yaw loop with its delay, as a first-order Padé state z (X grows to 20 entries). ż = (2/t_d)(ω_cmd,z − z), and the delayed command is ≈ 2z − ω_cmd,z.
  - `--rotor-limits` (`rotor_limits`): soft bounds 0 ≤ f_i ≤ f_max on the rotor thrusts implied by T and M_rate.
  - `--truth-state`: feeds the MPC MuJoCo's true state instead of PX4's estimate. Diagnostic only.

**Rate-loop identification** (`--task excite`, seeds 0 and 1 to fit and seed 2 held out; free-run fit by `scripts/fit_rate_loop.py`,
written to `runs/uam_quad/px4/rate_id_fit.json`). The full model is τ ω̇ = K ω_cmd(t − t_d) − ω, with delay t_d. The "MPC form" is a
first-order lag with K = 1 and no delay. VAF is on the held-out seed.

| Axis | Full model (τ, K, t_d) | VAF | MPC form τ | VAF | Old placeholder τ = 0.05 s, VAF |
|---|---|---|---|---|---|
| Roll | 0.020 s, 1.02, 0.012 s | 99.3% | **0.034 s** | 95.6% | 91.5% |
| Pitch | 0.050 s, 0.84, 0.004 s | 92.5% | **0.066 s** | 89.7% | 86.3% |
| Yaw | **0.393 s, 1.352, 0.104 s** | **99.2%** | 0.446 s | 74.7% | −186% |

The node's default `--tau-rate` is (0.034, 0.066, 0.05): roll and pitch use the MPC form. Yaw still has the
0.05 s placeholder unless `--yaw-model` is given, which loads the full yaw model from `rate_id_fit.json`.

**Touch and push through PX4.** The same 2 N then 4 N task as `push_task.py`, with the admittance loop and the force
feedforward f_ext = −n̂ F_des. Realistic = sensor noise, +10% mass, 95% thrust, slower motors, gusty wind and
force-sensor noise. The tags are the variants listed in the README run naming. Compare them with
`python scripts/compare_push.py base truth cc cy cyr`, and plot one run with `python scripts/plot_px4_run.py push_px4_<tag>`.

| Variant (tag prefix) | Options | 4 N phase, ideal | RMS err | 4 N phase, realistic mean (4 seeds) | RMS err | Motors saturated (realistic) | Contact lost (realistic) |
|---|---|---|---|---|---|---|---|
| `base` | none | 3.61 N | 0.42 N | 3.40 N | 0.89 N | 24.8% | 0.1% |
| `truth` | `--truth-state` | 3.72 N | 0.86 N | 3.50 N | 0.94 N | not logged | 1.1% |
| `cc` | `--cancel-contact-moment` | 3.97 N | 0.18 N | 3.38 N | 1.24 N | not logged | 0% |
| `cy` | cc + `--yaw-model` | **4.06 N** | **0.13 N** | 3.48 N | 1.08 N | 23.3% | 0% |
| `cyr` | cy + `--rotor-limits` | 2.95 N | 4.53 N | 2.42 N | 4.87 N | 24.5% | 47% (one flip) |

What the table shows:
- **The estimator is not the cause.** With the true state the push reaches 3.50 N, against 3.42 N with PX4's estimate.
- **In ideal conditions, the undershoot was model mismatch.**
  - PX4's rate integrator cancels the contact moment, but the MPC also counted it.
  - The yaw loop has a 0.10 s delay that the model lacked.
  - With both fixed (`cy`), the ideal push reaches 4.06 N with a 0.13 N RMS error.
- **In realistic conditions, the motors are the limit.**
  - The motors are saturated about a quarter of the push whatever the variant, so the mean stays near 3.5 N.
  - `scripts/thrust_demand.py` raises the ceiling in both the plant and the MPC to measure demand: peak demand is 9.4–10.8 N per rotor against the E310's 7.85 N.
  - Hover alone already puts the front rotors at 65% of the limit (`docs/eom.md`, section 5).
- **Per-rotor bounds make contact unstable.** As formulated, the soft per-rotor bounds made contact unstable, so `--rotor-limits` stays off.
  - Only collective thrust is bounded in the MPC.
  - PX4's mixer and the plant clip the real motor commands.
- **Pitch-rate chatter (open).** In `push_px4_cy_ideal_s0` the pitch-rate command ω_y chatters during the 4 N contact (t ≈ 21–24 s). Not investigated.

**Motion capture** (`--mocap`): the bridge publishes the true pose, plus 1 mm / 0.3° noise, at 125 Hz as PX4 external vision
(`/fmu/in/vehicle_visual_odometry`). EKF2 is set to fuse vision position and yaw, with GPS and magnetometer off.

| Reach task | End-effector RMS error against truth (after 6 s) | Max | Motors saturated |
|---|---|---|---|
| GPS + barometer (default) | 29.8 mm (22–30 mm across runs) | – | 0% |
| Motion capture | **10.6 mm** | 20.5 mm | 0% |

**Timing.** Solve time is 3.0 ms median (100% solver success) at 50 Hz on the desktop. The loop period is 20.0 ms, with one missed tick
(about 41 ms) per run at most. Two delays are not in the model: the 3 ms solve and the 20 ms command hold. The rate-loop lags and the yaw delay are modelled.

### Experiment: contact model inside the MPC (branch `exp/contact-model-mpc`, 2026-11-06, not merged)
`--contact-model` replaces the admittance loop and the force feedforward with a force the MPC predicts.
- **Contact force:** F(X) = k_c s · softplus(n̂ · (p_ee − p_c) / s), with k_c = 4000 N/m (measured from a static MuJoCo push) and s = 0.2 mm.
- **Cost:** F − F_des is added to Y with weight 0.1 N⁻².
- **Lean reference:** the attitude reference is set to the lean the push needs.
- **Board-offset estimate:** an estimate of where the board is, updated every tick from the raw force sensor. It is needed because 1 mm of EKF error is 4 N at this stiffness.
- **Integral action:** through f_dist.

| Realistic, mean of 4 seeds | 2 N mean | 2 N RMS err | 4 N mean | 4 N RMS err | Contact lost |
|---|---|---|---|---|---|
| Admittance + f_ext (baseline at the time) | 1.98 N | 0.57 N | 3.42 N | 0.87 N | 0.4% |
| Contact model | 1.99 N | 0.45 N | **4.07 N** | 1.02 N | 0.1% |

What the table shows:
- **The mean force reaches 4 N.** The 4 N undershoot is gone.
- **The 4 N RMS error is worse.** The integral winds up and the force overshoots to 4.5–5.5 N in seeds 1 and 3.
- **Force prediction is poor.** The force predicted 0.2 s ahead is off by 1–4 N RMS, because millimetre-level EKF error becomes newtons at this stiffness.
- **Status:** promising for the mean force, but the overshoot needs anti-windup before it can replace the admittance loop. The derivation, the stiffness measurement and the per-seed table are in `docs/wbmpc.md` on that branch.
- **Merging:** the branch also carries a duplicate of the EKF2-source fix already on main (7f0b6c1 vs 2f5aa76), so merge it by hand.
- **Results files:** its results were written to `runs/uam_quad/px4/push_px4_{ideal_s0,realistic_s0..3}.json`, the tags without a variant prefix. Those are contact-model runs, not baseline runs.

### Sim open work (PX4)
- **Motor upgrade or 4S.** The hardware has 4S packs; the model assumes the E310 on 3S at 7.85 N per rotor.
  - Measure the 4S thrust, then rerun the realistic push with that `thrust_max` and the battery mass.
- **Pitch-rate chatter.** Investigate the ω_y chatter during the 4 N contact.
- **Per-rotor thrust constraint.** Find a formulation that doesn't destabilize contact.
- **Contact-model branch.** Add anti-windup before considering a merge.
- **Solver on the companion computer.** Benchmark it there; above about 15–20 ms per solve, lower the rate or shorten the horizon.
- **Tests.** There are no unit tests for the rates-mode model yet.
