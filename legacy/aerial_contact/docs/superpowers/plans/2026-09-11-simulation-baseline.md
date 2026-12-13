# Explainable Simulation Implementation Plan

**Goal:** Deliver the inspectable Gazebo baseline defined by the adjacent spec.
**Spec:** ../specs/2026-09-11-simulation-baseline.md
**Architecture:** Python config/generation/analysis plus a small deterministic
Gazebo force system. Prescribed drone pose separates airflow identification from
flight control. Source equations and assumptions remain visible.
**Tech Stack:** ROS Jazzy, Gazebo Harmonic, Python 3.12, ament_python,
ament_cmake, C++17, NumPy, Matplotlib, YAML.

## Global constraints

Source ros_env.sh. Colcon builds only. Workspace-local Python dependencies.
No modifications to existing PX4 topic contracts or neighboring code.

## Tasks

- [x] Environment: snapshot source; preserve the inherited venv; create a 3.12
  venv; make ros_env.sh handle the first build; install pinned local tooling.
  Verify Python path, ROS/Gazebo executables, and source from another directory.
- [x] Model: audit source dimensions and equations; write failing tests for
  rectangular inertia, rotor velocity limits, gravity equilibrium, and panel
  load sign. Implement config/physics/world modules with documented parameters.
- [x] Gazebo: implement the specified per-step force plugin; register an
  ament_cmake package; build via colcon; exercise its real simulator output
  against the independent analytical model and zero-air control.
- [x] Experiments: add bounded process lifecycle, explicit experiment modes,
  CSV parsing/validation, failure reporting, summary JSON and plots. Verify a
  real ringdown and standoff sweep, including a smaller timestep comparison.
- [x] Handoff: package assets and launch entry point; model guide and validation
  report; independent review and fixes; GUI check if possible; exact run commands.

## Progress and rulings

- Ruling: work directly in the requested directory because it has no Git repo;
  don't initialize repositories or change neighboring repository branches.
- Ruling: use prescribed drone poses for the first aerodynamic bench because
  PX4 is absent and model verification should precede flight-controller claims.
- Ruling: use a C++ Gazebo system for force application at every physics step;
  Python transport bindings are absent, and a slow external topic loop would
  introduce transport timing into the physics validation.
- Interface review: model generator produces exactly the plugin parameters
  specified above; force system produces CSV consumed by experiment analysis.
  Environment is shared by build and runners. Only parent edits packaging/docs.

- Completion, 2026-09-14: both packages built; colcon reports 39 tests, zero
  errors/failures, one skipped scaffold test. Real Gazebo validation passes all
  eight checks. GUI process/state/bridge/shutdown verified; screenshot capture
  failed at the desktop X server, so image-based scene review remains unverified.
- Model and runner independent review findings were corrected. A final requested
  native rereview hit agent credits; local source inspection, native tests and
  actual Gazebo runs provide the available verification.
- Handoff: README, MODEL_GUIDE, VALIDATION and packaged plots; raw canonical
  evidence in runs/aerial_contact/baseline-20260912. Flight and hardware model
  calibration remain explicitly outside this delivered bench.
