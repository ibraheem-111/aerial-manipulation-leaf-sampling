# Explainable simulation baseline

User authorization: build the aerial-contact simulation now, evaluate the drone
and flexible target, and leave an understandable, editable result for feedback.

This first baseline is a prescribed-pose aerodynamic bench in Gazebo Harmonic.
The x500 is fixed in space at a configurable rotor-plane standoff; its weight
sets nominal hover thrust. This is explicitly not PX4 flight or contact-control
validation. PX4 is absent locally. The target is dynamic and Gazebo integrates
its actual hinge motion under gravity, spring, damping, and explicit air load.

## Deliverable

- Workspace-local Python 3.12 environment, preserving the old virtualenv.
- A ROS Python package for config, world generation, launch, experiments,
  plots, and an independent analytical target reference.
- A small Gazebo system in a sibling ament_cmake package for deterministic
  aerodynamic force application and CSV observations at physics timesteps.
- Pinned upstream x500 base assets with license and provenance; fixed probe.
- Horizontal rectangular target with a y-axis hinge, geometry-derived inertia,
  configurable spring and damper, and retained gravitational sag.
- Explicit per-rotor upstream centerline induced-velocity model, with a labeled
  uncalibrated Gaussian radial envelope. Integrate normal drag over leaf panels.
- Ringdown, zero-air control, and standoff sweep. Save configuration, simulator
  logs, generated SDF, observations, summary, and PNG plots for each run.
- Model audit, source citations, equation/parameter guide, limitations, commands,
  and actual verification results. No invented physical calibration claims.

## Shared configuration and interfaces

YAML top-level mappings: world, target, drone, airflow, experiment.
All physical values in SI; angles in radians. Positive target theta about +y
bends a leaf initially along +x down toward the rotor plane.

The generated target plugin is `aerial_contact::LeafAerodynamics`, library
`libaerial_contact_aero.so`. It is attached to model `compliant_target`, joint
`hinge`. SDF parameters: length, width, mass, stiffness, damping, rho, cd,
rotor_radius, rotor_arm, rotor_plane_z, rotor_center_x, rotor_center_y,
thrust_total, radial_spread, panels, airflow_enabled, pulse_start,
pulse_duration, pulse_torque, csv_path, log_period. Target hinge world pose is
(0,0,target.hinge_height). No plugin gravity/spring/damping force duplication.
The plugin applies only aero and excitation generalized joint torque.

CSV columns: time_s, theta_rad, omega_rad_s, aero_torque_nm, pulse_torque_nm,
air_speed_m_s, standoff_m. Log pre-step state and forces with the same timestamp.

Python modules: config.py validates YAML; physics.py computes geometry, torque,
reference dynamics; world.py generates SDF; experiments.py runs owned Gazebo
processes and evaluates data; cli.py exposes commands; launch/simulation.launch.py
launches a generated world and ROS joint-state bridge.

## Boundaries

Use `source ros_env.sh`; build ROS packages only with `colcon build`. Preserve
user files, existing PX4 topics, and neighboring repos. No global pip installs.
No code exists in a Git repository for these two new packages; work in the
requested source directory and keep a local pre-change snapshot. No deployment,
messages, Linear mutations, flight commands, or hardware operations.

## Acceptance

1. Environment activation succeeds with Python 3.12 and local colcon.
2. Colcon builds both packages; model and analysis tests pass.
3. Generated world validates and Gazebo produces finite, time-ordered joint data.
4. Gazebo gravity equilibrium/ringdown agrees with independent target dynamics
   within an explicit reported tolerance; airflow-off is a true control.
5. Standoff sweep has measured simulator outputs and plots; derived values are
   labeled synthetic predictions, not measurements of a real drone or leaf.
6. GUI opens locally if the display permits; report its verification separately.
