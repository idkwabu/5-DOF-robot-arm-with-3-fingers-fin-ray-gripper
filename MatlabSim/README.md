# `MatlabSim/` — Simscape/Simulink simulation assets

MATLAB/Simulink artifacts for visualizing and following Dum-E poses.

## Contents

| Path | Purpose |
|---|---|
| `dum_e_v2/` | v2 Simscape export/import assets (`.urdf`, generated `.slx`, meshes, loop constraints, import/follow scripts). |
| `dum_e_v3/` | v3 Simscape export/import assets (newer CAD/URDF/constraints and generated models). |
| `pick_place_Matlab/` | Local MATLAB pick-and-place runner and a local copy of the pick/place GUI/planner used for Simscape-driven demos. |

## Typical usage

- Open MATLAB with the relevant subfolder as current folder.
- Use the folder's `follow_dume_*.m` / README instructions to rebuild or load the generated Simscape model.
- `sim_dume.m` (repo root) and bridge JSON files are used for live pose following depending on the workflow.
- New live models group the pose source, filters, and joint converters under `DumeLiveControl`. Run `sim_dume('organizeLive')` to apply that layout to an existing `dum_e_simscape_live.slx`.

## Notes

- Generated Simulink/SLX files and CAD-derived inertias are included for simulation workflows; inertia values are preliminary unless explicitly validated.
- The pick/place MATLAB subproject keeps a local bridge/state workflow to avoid commanding real hardware.
- The main GUI's **Hand following** page sends smoothed, changed six-joint poses directly to the root `simulation_bridge.json` for `sim_dume.m`. It updates Dum-E's shared 3D view but does not write either robot state file or command hardware. Other GUI modes can mirror to `robot_state.json`; the v2/v3 followers read that state file, while `sim_dume.m` reads the bridge. The Command page uses `mind/` (local parser and coordinate IK, with an Ollama `qwen3:8b` tool-agent fallback on abstention); see [`../mind/README.md`](../mind/README.md).
