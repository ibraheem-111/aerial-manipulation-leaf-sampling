# Legacy: the aerial_contact phase (Sep 2026)

The project's first version, kept as a record. **Superseded** in October 2026 by the quadrotor + 3-DoF arm
work in `src/uam_quad/`. Not built or maintained. `COLCON_IGNORE` keeps colcon from building it if this
repo is placed in a ROS 2 workspace. The story of this phase and why it ended is in
[`docs/project/history.md`](../docs/project/history.md).

What it was: a ROS 2 Jazzy + Gazebo Harmonic bench with a PX4 x500 **pinned in place** under a compliant
leaf-like strip on a spring-damper hinge, and a Gazebo plugin that adds the rotor **inflow (downwash) torque**
on the strip, because Gazebo simulates no rotor airflow. A probe on top of the drone was meant to touch the
strip from below.

| Path | What |
|---|---|
| `aerial_contact/README.md` | Bench overview and run commands (as they were) |
| `aerial_contact/docs/MODEL_GUIDE.md` | Equations (actuator-disc inflow, panel drag), where every parameter came from, limits |
| `aerial_contact/docs/VALIDATION.md`, `docs/images/` | 8/8 validation checks passed on 2026-09-12, ringdown and standoff plots |
| `aerial_contact/docs/verification/` | Build and test output, `baseline-20260912-validation.json` |
| `aerial_contact/docs/superpowers/` | Design spec and implementation plan (2026-09-11) |
| `aerial_contact/docs/reports/downwash-branch-diagram.html` | Why the probe goes on top: inflow vs wake physics, plan for a learned airflow correction |
| `aerial_contact/aerial_contact/` | Python package: world generation, reference ODE, experiments, CLI |
| `aerial_contact/sim/compliant_target.sdf` | The very first prototype target (retired: wrong inertia, edge-on to the flow) |
| `aerial_contact_gazebo/` | C++ Gazebo plugin `leaf_aerodynamics.cpp`, `aero_model.hpp`, unit test |

Not copied: the 28 MB upstream `x500_base` model (re-fetchable from PX4 at the commit pinned in
`aerial_contact/models/provenance.json`), run outputs, caches, and planning notes with personal or course
details. The originals stay in `~/ros2_ws/src/aerial_contact*` on the laptop.
