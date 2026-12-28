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
- `sim_dume.m` (repo root) reads the GUI's latest pose from `simulation_bridge.json` for live following.
- New live models group the pose source, joint converters, and stop sink under `DumeLiveControl`. Run `sim_dume` to rebuild the live model after controller changes; `sim_dume('organizeLive')` only arranges a compatible current model.
- During live GUI control, `sim_dume.m` waits with Simulink time stationary until a changed bridge pose arrives, then follows the newest joint angles through a 10 ms quintic sampled every 2 ms. It waits again after settling, and replans immediately if a newer target arrives mid-move; no intermediate-pose queue builds up. Simulink-PS converters derive consistent derivatives with a 1 ms filter to keep Simscape's constrained joints stable. Timestamped stale messages are ignored. Pick & place carries its complete ordered ten-waypoint plan on every bridge event; the GUI and `sim_dume.m` share a 5 s wall-clock sequence. MATLAB advances each move for 0.4 s and holds it for 0.1 s, including the initial move to Home. The ball uses the plan's world-space center at each waypoint and interpolates between those centers; this root follower does not attach the ball to a CAD palm sensor. The separate local runner in `pick_place_Matlab/` has its own attached-ball kinematics. GUI Stop and Pick & place Stop end the Simulink run through a Stop Simulation block. Switching away from Hand following stops camera updates but leaves the live simulation waiting for the next tab's pose update. Signal, time, state, and operating-point logging are disabled for this live run.
- Tracker checks: `matlab -batch "addpath(pwd); results=runtests(fullfile('MatlabSim','tests','test_sim_dume_live_pose_tracker.m')); assertSuccess(results);"`

## Notes

- Generated Simulink/SLX files and CAD-derived inertias are included for simulation workflows; inertia values are preliminary unless explicitly validated.
- The pick/place MATLAB subproject keeps a local bridge/state workflow to avoid commanding real hardware.
- The main GUI's **Hand following** page sends smoothed, changed six-joint poses directly to the root `simulation_bridge.json` for `sim_dume.m`. It updates Dum-E's shared 3D view but does not write either robot state file or command hardware. Other GUI modes can mirror to `robot_state.json`; the v2/v3 followers read that state file, while `sim_dume.m` reads the bridge. The Command page uses `mind/` (local parser and coordinate IK, with an Ollama `qwen3:8b` tool-agent fallback on abstention); see [`../mind/README.md`](../mind/README.md).
