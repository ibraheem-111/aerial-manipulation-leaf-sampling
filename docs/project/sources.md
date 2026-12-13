# Project knowledge outside this repo

What exists only outside git, where it is, and whether it matters. The repo is the source of truth; these
are pointers, not copies. Machine names: **desktop** (simulation), **laptop** (hardware).

| What | Where | Notes |
|---|---|---|
| Simulation run outputs (JSON, logs, plots, videos), 2.6 GB | desktop `runs/uam_quad/` (PX4 runs under `px4/`) | Regenerable with the commands in the README. Key numbers are written up in the README and `src/uam_quad/docs/wbmpc.md`. |
| Generated acados solver code | desktop `build/uam_wbmpc*` | Regenerated on the first MPC run |
| Built firmware: trimmed `px4_fmu-v3_trimmed.px4`, official and local stock 1.16.2 images | laptop `firmware/` (gitignored) | Rebuild with `hardware/px4_firmware/build_px4_fmu_v3_trimmed.sh`. The flashed image differs from the current file only by build timestamp. |
| PX4 source trees | laptop `external/PX4-Autopilot-v1.16.2` (trim applied), `external/PX4-Autopilot-v1.15.2` (unbuilt, kept); desktop `external/PX4-Autopilot` (SITL) | Planned move to a tools folder with a `PX4_DIR` variable |
| Cube Black's original SD card (lab logs, PX4 1.15.2, 2024–2025) | laptop `~/px4_sd_card_backup/2026-11-16_cube_black/` | 1066 files, 533 MB, checksum-verified |
| aerial_contact originals, including its run outputs | laptop `~/ros2_ws/src/aerial_contact*`, `~/ros2_ws/runs/aerial_contact/` | Code and docs imported into `legacy/`. The 2.2 GB run `20260916T214835` is a failed, interrupted run and can be deleted. |
| Linear project "Applied Project With Dr Das" | Linear, team IBR | Task tracking. Open at 2026-12-12: IBR-79 technical report for Prof. Das, IBR-68 manuscript, IBR-69 drone bill of materials, IBR-66, IBR-16 and IBR-31 reading. All 17 issues carry the `aerial-contact` label (added 2026-12-12); give new issues the same label. |
| Public case study | `ibraheem-111.github.io/projects/aerial-manipulation.html` | Written from this repo. Only publish results that are already in this repo, labelled sim or hardware. |
| Earlier planning notes with personal or course details | laptop `~/ros2_ws/reports/`, `~/ros2_ws/output/` | Deliberately **not** in this public repo |
| Lab communication | DREAMS Lab Slack; Prof. Das replies fastest to text | Parts requests (batteries, charger, GPS) go through the lab Slack |
