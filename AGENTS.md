# AGENTS.md: start here

Entry point for any coding agent (Claude, Codex, Cursor, Copilot, Gemini, …) or new collaborator. It
assumes **no access to earlier chat logs**: all project knowledge is in this repo. This file is the index:
**each topic has exactly one owner file**, linked below. Update the owner file, not a copy.

## The project in one paragraph

RAS 593 applied project, Arizona State University, Fall 2026, supervised by Prof. Jnaneshwar Das. Goal:
**leaf sample return with an aerial manipulator**: a DJI F450 quadrotor carrying a 3-DoF arm
(ROBOTIS OpenMANIPULATOR-X, 3 pitch joints) that flies to a plant, reaches out and touches or presses on a
surface. **Simulation is done** (MuJoCo, whole-body MPC, force control, flown through unmodified PX4 SITL
and ROS 2). **Hardware is in bench bring-up** (Cube Black running trimmed PX4, radios and RC working,
armed with props off; **not flown**).

## Where everything lives

| Topic | Owner file |
|---|---|
| Simulation: install, every run command, PX4 + ROS 2 run, sim gotchas, notation, model, controllers and equations, results, code map, repo layout | [README.md](README.md) |
| MPC design, tuning lessons, all experiment results incl. PX4 SITL, sim open work | [src/uam_quad/docs/wbmpc.md](src/uam_quad/docs/wbmpc.md) |
| Equations of motion; control background | [src/uam_quad/docs/eom.md](src/uam_quad/docs/eom.md), [control_fundamentals.md](src/uam_quad/docs/control_fundamentals.md) |
| Control-loop block diagrams | [docs/diagrams/f450_control_loops.drawio](docs/diagrams/f450_control_loops.drawio) |
| **Hardware current state**: parts, ports, radios, RC, firmware, RAM, parameters, hardware gotchas | [hardware/README.md](hardware/README.md) |
| Hardware procedure: wiring, QGC setup, motor test, battery handling, first hover | [hardware/docs/f450_cube_black_setup.md](hardware/docs/f450_cube_black_setup.md) |
| Wiring diagrams | [hardware/docs/*.drawio](hardware/docs/) |
| Why things are the way they are (decision log) | [docs/project/decisions.md](docs/project/decisions.md) |
| How the project got here (timeline, course frame, the first Gazebo phase) | [docs/project/history.md](docs/project/history.md) |
| Things that exist only outside git (run outputs, firmware builds, SD backup, Linear, website) | [docs/project/sources.md](docs/project/sources.md) |
| The superseded Sep 2026 Gazebo downwash bench (code + docs) | [legacy/README.md](legacy/README.md) |
| Practice exercises and demo script | [practice/README.md](practice/README.md) |
| Fall 2026 report as a public project page (GitHub Pages, served from `docs/`) | [docs/index.html](docs/index.html) |

## Machines and sync

| | Desktop | Laptop |
|---|---|---|
| Used for | Simulation (MuJoCo, acados, PX4 SITL), experiments | Hardware (QGroundControl, the real Cube Black, radios) |
| ROS 2 | Kilted | Jazzy |
| Repo path | `~/ros2_ws` | `~/aerial-manipulation-leaf-sampling` |
| Python envs | `.venv` (standalone sim, `setup/env.sh`), `.venv-ros` (Py 3.12: ROS + MuJoCo + acados, `setup/env_ros.sh`) | `.venv-ros` with pymavlink + pyserial only |

The machines share nothing but **git**: GitHub `ibraheem-111/aerial-manipulation-leaf-sampling`, branch
`main` (public). Pull before you start, commit and push when you finish. Work left only on one machine is
invisible to the other. If `git push` fails with 403, the `gh` account flipped: run
`gh auth switch --user ibraheem-111` or `GH_TOKEN=$(gh auth token -u ibraheem-111) git push`.

`.gitignore` is a **whitelist**: a new top-level file or folder is ignored until you add a `!/name` line.

## Quick start

```bash
bash setup/install_sim.sh && source setup/env.sh            # simulation, once / every terminal
cd src/uam_quad && python -m pytest -q                       # "15 passed"
```
Then README → "How to run" or "Run with PX4 and ROS 2". Hardware tools: see [hardware/README.md](hardware/README.md).

## Open work (priority order; details in the owner files)

1. Technical report for Prof. Das (Linear IBR-79): written 2026-12-14 as the project page
   [docs/index.html](docs/index.html); hardware photos still to add. Also open: manuscript (IBR-68), drone bill
   of materials (IBR-69).
2. **First hover**: the checklist under "Not done" in [hardware/README.md](hardware/README.md) and the
   setup guide's Part 7. Tethered, Stabilized mode.
3. **Offboard control over the air** (DDS link to the drone without a cable): second radio pair on TELEM2 or
   the ODROID onboard.
4. **Position source**: motion capture indoors (sim: 10.6 mm end-effector RMS) or a serial GPS outdoors.
5. **Thrust margin**: measure 4S thrust; rerun the realistic push with it (see wbmpc.md "Sim open work").
6. **Arm on the drone** (Dynamixel driver for `/arm/joint_command`), then force sensing, a gripper and the
   leaf sampling itself.
7. Tidy-up: symlink the repo into the laptop's `~/ros2_ws/src`; move PX4/QGC out to a tools folder.

## Working rules

- **Before any motor test or arming, get explicit confirmation that the props are off.**
- Never blur simulation and hardware results; say which one a number comes from.
- Say what is verified (hardware, test output, datasheet) versus from memory; mark the latter **[verify]**.
- Standard control terminology. Body rates are ω_x, ω_y, ω_z. Say "end effector", not "fingertip".
- Cite only references you have opened; never invent specs or citations.
- Plain, concise writing.
- No secrets in the repo, and nothing personal (this repo is public). API keys stay in `~/ros2_ws/.env`.
- Keep knowledge here: when you learn or change something, update its owner file in the same commit.
  Don't create a second file on a topic that already has an owner.
- Commits end with a Co-Authored-By line for the agent and are pushed from the `ibraheem-111` account.
