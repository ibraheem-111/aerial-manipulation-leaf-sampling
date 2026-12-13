# Simulation evidence and limits

Baseline observations were produced on September 12, 2026. Packaging and launch
were checked again on September 14 after resuming the interrupted session.
Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic 8.11.0, Python 3.12, NumPy 1.26.4 and
Matplotlib 3.8.4 were used. Python project dependencies live in the workspace
venv. The pinned asset commit and per-run metadata are retained with results.

## Actual Gazebo runs

Canonical raw evidence: `/home/ibraheem/ros2_ws/runs/aerial_contact/baseline-20260912/`.
The machine-readable `validation.json` reports **all eight checks passed**.
Each experiment includes generated SDF/YAML, raw trace, ODE reference, summary,
logs, model provenance and plots. Runs integrate the target in Gazebo; the
reference is an additional calculation, not a replacement for the simulator.

| Check | Observed result | Acceptance bound |
|---|---:|---:|
| Ringdown angle RMSE against ODE, 1 ms step | 0.00197089 rad | <0.01 rad |
| Ringdown angle RMSE against ODE, 0.5 ms step | 0.00100959 rad | <0.01 rad |
| Maximum coarse/fine trajectory difference | 0.00391501 rad | <0.01 rad |
| Control equilibrium versus gravity prediction | <0.000001 rad | <0.001 rad |
| Control aerodynamic torque | Exactly zero | Exactly zero |
| 20→40 panels, final angle difference at 0.2 m | 0.00000568588 rad | <0.001 rad |
| Every sweep trace final-second angle standard deviation | <0.001 rad | <0.001 rad |
| Additional airflow deflection at each distance | Positive | Positive |

The finer timestep roughly halved the ringdown RMSE. The coarse maximum ODE
error was 0.00797 rad (0.457°), dominated by transients. These tolerances establish
a usable baseline, not arbitrary numerical precision; tighten them when a
controller needs a smaller error budget. A single panel refinement comparison
also does not establish convergence for every geometry or parameter set.

![Gazebo ringdown and independent reference](images/ringdown.png)

The strip initially settles under gravity. A short torque pulse at three
seconds creates another decay. The gravity-only equilibrium is 19.8281°.
Final samples occur at 7.995 s for an 8 s run because observations label the
beginning of the step and are recorded every 5 ms.

## Standoff sweep

| Hinge-to-rotor-plane distance | Total final angle | Additional angle versus no-air control | Mean aerodynamic torque |
|---|---:|---:|---:|
| 0.20 m | 20.63486° | 0.80678° | 3.17445e-4 N m |
| 0.30 m | 20.01702° | 0.18894° | 7.42192e-5 N m |
| 0.45 m | 19.86666° | 0.03858° | 1.51475e-5 N m |
| 0.65 m | 19.83679° | 0.00871° | 3.41903e-6 N m |

![Additional synthetic deflection versus standoff](images/standoff.png)

The smallest observed probe clearance in this sweep was about 27.3 mm at the
0.2 m standoff. No contact occurred in these validated runs. The descending
curve is consistent with the chosen upstream inflow formula. Its magnitude is
**a synthetic prediction**, awaiting airflow and target measurements.

## Software and integration checks

The Python suite covers inertia, gravity equilibrium, airflow limits/sign,
configuration validity, generated geometry, probe clearance, malformed traces,
experiment mode behavior and output collision protection, plus package lint.
The native suite exercises aerodynamic loads, excitation timing and invalid
parameters. Final colcon results are recorded in this workspace's `log/`
and summarized in `docs/verification/test-results.txt`.

A real headless ROS launch completed and shut down its bridge. An interactive
Gazebo window also started, the bridge delivered a measured hinge angle and
velocity, and a bounded GUI smoke check shut down cleanly on September 14.
`runs/aerial_contact/gui-20260914/` contains that trace and summary. Desktop
screenshot capture failed with an X get_image error, so visual composition has
not been confirmed by a captured image. Scene loading, state evolution and
process shutdown were verified separately.

The GUI left running when the previous session was interrupted was stopped.
Its oversized continuous log was reduced to its first eight seconds, with a
retention note in `runs/aerial_contact/gui-check/`; that incomplete run is not
the canonical validation evidence. Use bounded CLI runs for unattended work.

## Review corrections

Review and runtime checks led to these fixes before handoff:

- Correct target orientation and rectangular-strip inertia, including gravity.
- Align pre-step Gazebo state timestamps with the independently integrated ODE.
- Honor YAML airflow-off settings in the airflow experiment mode.
- Check passive, transient and observed probe clearance before accepting a
  contact-free comparison; lock the imported rotor-plane offset to its asset.
- Couple bridge shutdown to the simulator lifecycle; launch the CLI as a
  process so ROS-specific arguments are not injected into its parser.
- Isolate Python site packages to avoid mixing incompatible Matplotlib installs.

An independent agent reviewed the model and runner; its actionable findings
were addressed. A requested final independent native-code rereview could not
run because the agent hit workspace credits. Native source was inspected
locally, built and exercised through the tests and real simulator runs above.

## Reproduce or challenge a result

Follow the build commands in [README](../README.md), then run:

```bash
source ros_env.sh
ros2 run aerial_contact simulate validate \
  --config "$PWD/src/aerial_contact/config/default.yaml"
```

The new output folder contains fresh evidence and does not overwrite the
September 12 baseline. Change one physical assumption at a time initially.
For changed mass, stiffness, damping or duration, check equilibrium, settling
and probe clearance before interpreting the standoff curve.

No PX4 flight, ceiling effect, contact controller or real-leaf prediction has
been validated. The next evidence needed is measured target mechanics and
independent airflow/deflection data; see [the model guide](MODEL_GUIDE.md).
