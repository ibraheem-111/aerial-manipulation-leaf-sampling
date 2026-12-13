# An inspectable aerial-contact model

## What this experiment isolates

The x500 is a fixed fixture. Its assumed hover thrust determines a synthetic
inflow field; it does not produce simulated flight. Gazebo integrates the strip's
actual rigid-body motion, gravity and native hinge spring/damper. A C++ system
adds aerodynamic and excitation torque. A separately implemented Python ODE
predicts the same experiment for comparison with observed Gazebo state.

```mermaid
flowchart LR
  Y["Editable YAML: geometry, mechanics, airflow, experiment"] --> W["Generated world.sdf"]
  W --> G["Gazebo: gravity + hinge spring/damper"]
  Y --> A["C++ panel airflow model"]
  G -->|"observed angle and velocity"| A
  A -->|"aerodynamic + pulse torque each step"| G
  G --> C["Observed trace.csv + ROS joint state"]
  Y --> P["Python ODE reference"]
  C --> V["Comparison plots and validation checks"]
  P --> V
```

The distinction matters: ODE agreement verifies implementation consistency. It
does not show that the assumed airflow or target parameters describe hardware.

## Coordinates and target mechanics

World z points up. The hinge is at `(0, 0, hinge_height)`. Initially the strip
extends along +x, its width along y and thickness along z. Positive angle theta
is a rotation about +y, so its tip moves downward. A strip point at distance s
from the hinge is `(s cos(theta), 0, -s sin(theta))` relative to the hinge.

The target is a uniform rigid strip attached to a compliant hinge. Flexibility
is concentrated at that hinge; there is no distributed bending, twist, flutter,
vein geometry, viscoelasticity or nonlinear material law.

For length L, width W, thickness t and mass m, the center-of-mass moments are:

```text
Ixx = m (W² + t²) / 12
Iyy = m (L² + t²) / 12
Izz = m (L² + W²) / 12
J_hinge = Iyy + m (L/2)² = m (L²/3 + t²/12)

J_hinge theta_ddot + c theta_dot + k theta
    = M_aero + M_pulse + m g L/2 cos(theta)
```

The reference spring angle is zero; there is no preload canceling gravity.
With the defaults, `J_hinge = 7.5000833e-5 kg m²`. The gravity equilibrium solves
`k theta = m g L/2 cos(theta)` and is **19.8281 degrees downward**. Additional
airflow deflection must therefore be measured against an airflow-off control,
not against the initially horizontal pose.

Gazebo supplies gravity, spring and damping. The custom plugin supplies only
`M_aero + M_pulse`, avoiding double application of the native loads. Joint limits
are ±0.9 rad. Parameter validation rejects configurations whose passive
equilibrium lies too close to those limits.

The earlier [compliant_target.sdf](../sim/compliant_target.sdf) is retained as a
historical prototype. Its vertical orientation put length along z while some
inertia components assumed length along x. A vertical strip also presents its
edge to vertical inflow. The new generator uses the horizontal geometry and
recomputed inertia above; it does not load that old SDF.

## Parameter provenance

| YAML parameter | Default | Meaning and justification |
|---|---:|---|
| `target.length`, `width`, `thickness` | 0.15, 0.03, 0.001 m | Editable surrogate geometry, not measured foliage |
| `target.mass` | 0.01 kg | Assumption inherited from the prototype; implies 2222 kg/m³ bulk density with this geometry |
| `target.stiffness` | 0.02 N m/rad | Assumed torsional stiffness |
| `target.damping` | 0.0003 N m s/rad | Assumed viscous hinge damping |
| `target.hinge_height` | 1.5 m | Scene placement above the ground |
| `drone.mass` | 2.064307692 kg | Pinned x500 base plus four rotor-link masses; analytical thrust input |
| `drone.rotor_radius` | 0.139615385 m | Half the vendor collision span; an aerodynamic-radius assumption |
| `drone.rotor_arm` | 0.174 m | Each rotor's x and y offset, not the diagonal center distance |
| `drone.rotor_plane_offset` | 0.06 m | Pinned vendor rotor plane above base origin; must stay 0.06 |
| `drone.probe_length`, `probe_radius`, `probe_mass` | 0.15 m, 0.004 m, 0.02 kg | Editable assumed probe; mass added to nominal hover load |
| `airflow.rho` | 1.225 kg/m³ | Assumed air density |
| `airflow.cd` | 1.2 | Assumed normal drag coefficient; requires calibration |
| `airflow.radial_spread` | 1.0 | Gaussian width divided by rotor radius; uncalibrated |
| `airflow.panels` | 20 | Midpoint integration panels along strip length |
| `airflow.thrust_scale` | 1.0 | Total thrust divided by nominal weight |
| `experiment.standoff` | 0.3 m | Hinge height minus rotor-plane height, **not probe gap** |
| `world.step_size`, `experiment.log_period` | 0.001 s, 0.005 s | Physics and observation intervals |

The vehicle center is at x=L/2 and y=0. Its base z is
`hinge_height - standoff - 0.06`. The probe starts 0.03 m above that base and
extends upward by `probe_length`. Target deflection changes probe clearance;
the nominal standoff itself stays constant in each experiment.

The imported geometry is from [PX4/PX4-gazebo-models, pinned commit
5577035667afb4b63fe1f966fb1a58bbb05d905b](https://github.com/PX4/PX4-gazebo-models/tree/5577035667afb4b63fe1f966fb1a58bbb05d905b/models/x500_base).
Local [provenance.json](../models/provenance.json) records file hashes and the
upstream source. Upstream licenses remain with the assets. The archived motor
SDF specifies kT=8.54858e-6 N/(rad/s)² and maximum speed 1000 rad/s, giving
34.19432 N total nominal maximum thrust. The validator uses this ceiling;
the motor model itself is not active in this fixture.

Changing drone mass, radius or arm changes the analytical airflow inputs but
**does not resize or alter the pinned x500 mesh, collision shapes or inertia**.
World generation warns about that mismatch. A different physical drone needs
matching assets and a fresh inertia/motor audit before flight modeling.

## Airflow and force calculation

The target is above the rotor plane, in upstream inflow. With per-rotor thrust
Ti, radius R, density rho and height h>0 above a rotor:

```text
vi = sqrt(Ti / (2 rho pi R²))
uz_axis = -vi (1 - h / sqrt(h² + R²))
Ti = thrust_scale (drone_mass + probe_mass) g / 4
```

The minus sign means air travels down toward the rotor. Speed approaches vi at
the disc and decays toward zero far above it. The axial relation follows the
actuator-disc treatment in NASA's [NDARC Theory, Appendix 1](https://ntrs.nasa.gov/api/citations/20160012474/downloads/20160012474.pdf),
printed pages 130–131, with the downstream coordinate transformed to upstream
height. Python uses the algebraically equivalent stable decay
`R² / (hypot(h,R) * (hypot(h,R) + h))`.

To extend that one-dimensional relation off-axis, this model multiplies each
rotor contribution by `exp(-r_xy² / (2 (radial_spread R)²))` and sums the four
vertical velocities. **That Gaussian extension and the superposition are
engineering assumptions, not an exact rotor solution.** There are no lateral
velocity components, rotor-target blockage feedback, ceiling-effect correction,
transient wake or resolved CFD. A small target's presence does not automatically
justify a ceiling-effect model for a large flat surface.

For each midpoint panel of area dA=W L/panels:

```text
r = (s cos(theta), 0, -s sin(theta))
n = (sin(theta), 0, cos(theta))
v_panel = theta_dot (r_z, 0, -r_x)
u_normal = (u_air - v_panel) dot n
dF = 0.5 rho Cd dA u_normal abs(u_normal) n
M_aero = sum((r cross dF)_y)
```

This includes the strip's motion relative to air. `airflow.enabled: false`
removes all aerodynamic torque. Setting `thrust_scale: 0` while leaving airflow
enabled retains drag from strip motion through still air. Those are different
experiments.

## Experiments and observable quantities

- **Control:** no aerodynamic load, no pulse; observe gravity settling.
- **Ringdown:** no aerodynamic load; a 0.002 N m pulse from t=3 to 3.05 s,
  followed by free decay. Initial gravity settling is also recorded.
- **Airflow:** enabled as specified in YAML, no excitation pulse.
- **Sweep:** independent runs at 0.2, 0.3, 0.45 and 0.65 m, with a measured
  no-air control subtracted from each final angle.
- **Validate:** ringdown versus the ODE; half timestep; no-air control; standoff
  sweep; twice the panel count at the first configured distance.

A final angle is the mean over the last simulated second, accompanied by its
standard deviation and angular velocity RMS. Shortening duration can prevent
settling; inspect those values before calling a result steady state. The
validation command checks settling for its sweep, but an arbitrary single run
is not automatically a validated parameter set.

CSV timestamps label the state at the beginning of the physics step, along
with the torque computed from that state. The plugin uses `simTime - dt`
because Gazebo's pending-step `simTime` denotes the end of that step. This
matches the documented [Gazebo system lifecycle](https://gazebosim.org/api/sim/8/createsystemplugins.html).
The Python reference uses RK4 with internal dt no greater than one quarter of
the configured Gazebo step, splits at pulse edges and evaluates at observed
timestamps. It shares assumptions with C++ but not its implementation or solver.

Probe contact is outside this reference model's domain. Config checks reject
initial/passive intersections, the reference checks transient intersections,
and completed runs check observed clearance. The simulator has collision shapes,
but a trajectory that touches the probe is rejected as a contact-free model
comparison. It is not evidence of a working contact controller.

## Where to modify the implementation

| File | Responsibility |
|---|---|
| `config/default.yaml` | Main experiment inputs and assumptions |
| `aerial_contact/config.py` | Schema and physical domain checks |
| `aerial_contact/physics.py` | Inertia, gravity, panel loads, independent ODE |
| `aerial_contact/world.py` | Exact scene geometry, joints and plugin parameters |
| `../aerial_contact_gazebo/include/aerial_contact_gazebo/aero_model.hpp` | Per-step aerodynamic equation used by Gazebo |
| `../aerial_contact_gazebo/src/leaf_aerodynamics.cpp` | Gazebo state/force interface and CSV logging |
| `aerial_contact/experiments.py` | Owned process lifecycle, experiment modes, comparisons and plots |
| `launch/simulation.launch.py` | Simulator and ROS bridge lifecycle |

Changes to aerodynamic equations need matching C++ and reference updates plus
new numerical checks. Keep raw observations separate from predictions. Retain
original run folders when changing parameters so feedback can cite a specific
configuration and result.

## What measurements are missing

Nothing further is required to run this baseline. To make physical claims,
choose the actual target and probe first, measure dimensions/mass, and record a
no-air mechanical response. Free ringdown principally identifies stiffness to
inertia and damping to inertia ratios (with gravity linearized about equilibrium).
It cannot independently identify k, c and J without additional information.
Use measured geometry/mass for J, or known excitation/static loads, then estimate
stiffness and damping. Real leaves may require a different mechanical model.

Next measure airflow-induced deflection over standoff, lateral offset and
known thrust, using separate fitting and validation trials. That can challenge
the Gaussian field assumption rather than simply tuning it to every datum.
PX4 SITL, moving-vehicle dynamics, actuator delays, sensors, contact compliance
and the approach/contact controller are subsequent implementation work. Current
results establish none of those behaviors.
