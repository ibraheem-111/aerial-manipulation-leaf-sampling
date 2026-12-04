# Hardware: F450 + Cube Black

The real drone: F450 frame, Hex Cube Black on the standard carrier running PX4 v1.16 (the same version as the
simulation), DJI E310 propulsion (2312 motors, 420-series ESCs). The controller itself is shared with the
simulation: `src/uam_quad/scripts/mpc_px4_node.py` talks to PX4 over uXRCE-DDS, so on hardware the same node
runs against the real flight controller instead of SITL.

| Path | What |
|---|---|
| [`docs/f450_cube_black_setup.md`](docs/f450_cube_black_setup.md) | Setup guide: parts, wiring, RC, PX4 setup in QGroundControl, props-off motor test, battery handling, first hover |
| `docs/f450_cube_black_wiring.drawio`, `docs/f450_cube_black_wiring_detailed.drawio` | Wiring diagrams (open in draw.io / diagrams.net) |
| `scripts/pixhawk_check.py` | Read-only MAVLink check: identity, firmware, key parameters, live attitude and IMU. Never arms. |
| `scripts/motor_test.py` | Props-off motor test, one motor at a time at low throttle |
| `px4_firmware/build_px4_fmu_v3_trimmed.sh`, `px4_firmware/px4_fmu_v3_trim.diff` | PX4 v1.16.2 for the Cube Black (FMUv3) with unused modules switched off; output in `firmware/` (not in git) |

Run the scripts from the repo root, with the ROS environment (it has pymavlink):

```bash
source setup/env_ros.sh
python hardware/scripts/pixhawk_check.py --no-stream
```
