# Aerial contact with flexible targets

Applied project, RAS 593, Fall 2026. Advisor: Prof. Jnaneshwar Das.
A drone approaches a flexible target from below with a probe on its top plate.
The research question is how its airflow moves the target before contact, and
how to account for that motion during approach.

## Current implementation — September 2026

The first runnable baseline is a **Gazebo aerodynamic test bench**: a pinned
PX4 x500 model held at a prescribed pose underneath a dynamic spring-damper
hinge and strip. A native plugin applies explicit aerodynamic torque at every
physics step. The drone does not fly in this baseline. Airflow parameters are
engineering assumptions awaiting measurements, not a calibrated leaf model.

Start with the [model guide](docs/MODEL_GUIDE.md) for equations, geometry,
parameter justification and modification points. The [validation report](docs/VALIDATION.md)
contains actual Gazebo results, convergence checks and remaining limitations.

## Run it

From the workspace root:

```bash
cd /home/ibraheem/ros2_ws
source ros_env.sh
colcon build --packages-select aerial_contact_gazebo aerial_contact --symlink-install
source ros_env.sh
ros2 launch aerial_contact simulation.launch.py config:="$PWD/src/aerial_contact/config/default.yaml"
```

The scene starts running. The orange probe is fixed to the x500; the green
strip moves about its hinge. Close Gazebo or press Ctrl+C in the launch
terminal to stop the simulation and bridge. Interactive mode logs continuously;
use the bounded commands below for unattended experiments. GUI Reset restarts
the current trace; launch a fresh run to preserve separate trials.

For headless operation use `gui:=false` on the launch command. To inspect ROS
state from another terminal, first source `ros_env.sh`, then run
`ros2 topic echo /aerial_contact/joint_state --once`. `/clock` is also bridged.
Use CSV `aero_torque_nm` for applied torque; bridged joint effort is not that
measurement.

```bash
# Inspect the effective configuration and calculated inertia/gravity sag.
ros2 run aerial_contact simulate describe

# Eight simulated seconds; output includes observations and an ODE comparison.
ros2 run aerial_contact simulate run --mode ringdown
ros2 run aerial_contact simulate run --mode airflow --standoff 0.2

# A no-air control plus four distances, or the full numerical validation suite.
ros2 run aerial_contact simulate sweep
ros2 run aerial_contact simulate validate
```

All commands accept `--config /absolute/path/to/config.yaml` and
`--output /absolute/path/to/a/fresh/folder`. Otherwise results go into a new
`runs/aerial_contact/<UTC timestamp>/` directory beneath the current directory.
Existing nonempty output directories are refused. Each bounded run saves the
resolved YAML, generated SDF, raw CSV, reference CSV, logs, provenance, summary
JSON and PNG/SVG plots. A failed run reports an error instead of a success plot.

## Change an experiment

Edit [config/default.yaml](config/default.yaml), then pass its path explicitly
to the launch or CLI command. Start with `target.stiffness`, `target.damping`,
`experiment.standoff`, and `airflow.enabled`. All units are SI. The guide
explains which parameters change the physical target, the analytical airflow,
or only the experiment. No Python rebuild is needed for an external YAML file.
Build both packages again after changing C++ code; source the environment again
after building.

## Workspace Python environment

The existing `.venv` uses Python 3.12 with isolated site packages. Project
Python dependencies are local; installed ROS Jazzy and Gazebo native libraries
are reused. The inherited Python 3.10 environment was preserved as
`.venv.legacy-python310-20260911` and is excluded from colcon discovery.

If the workspace `.venv` is absent, create it with `python3.12 -m venv .venv`
from the workspace root. Then use the single supported environment entry point:

```bash
source ros_env.sh
python -m pip install -r src/aerial_contact/requirements-dev.txt
python -m pip check
```

Do not enable system site packages: mixing the system and local Matplotlib
installations caused a namespace conflict during setup. `ros_env.sh` sources
Jazzy, activates the local venv, and sources the workspace overlay if it exists.
No system Python packages need to be changed for this project.

## Verify changes

```bash
source ros_env.sh
colcon test --packages-select aerial_contact aerial_contact_gazebo
colcon test-result --verbose
ros2 run aerial_contact simulate validate
```

The generated Python lint tests scan their working directory. When invoking
pytest directly, run it inside `src/aerial_contact`, not at workspace root.

## Next milestones and context

Before treating this as a real target model, measure target geometry/mass and
its mechanical response, then calibrate airflow versus distance and thrust.
Before flight experiments in simulation, integrate PX4 SITL, motor dynamics,
vehicle motion and a contact model/controller. Current PX4 topic contracts in
`../cave_exploration` remain authoritative when that integration is added.

The semester goal remains repeated contact success and duration measurements
across target stiffnesses. This bench supplies the inspectable model and
numerical checks needed before that controller work.

[CONTEXT.md](CONTEXT.md) and [WEEK1.md](WEEK1.md) preserve the September 4
starting point and original plan; their pending-work statements are historical.
The predecessor is Daniel S. Cohen's 2022 ASU thesis, *Sagittal Plane Dynamic
Modeling and Control of Aerial Manipulator for Phytobiopsy*. Keep the applied
project's approach/aerodynamics work distinct from any RAS 556 contact-phase
course submission, as recorded in [AGENTS.md](AGENTS.md).
