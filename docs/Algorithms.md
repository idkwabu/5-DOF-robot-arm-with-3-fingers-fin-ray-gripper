# Algorithms

This document explains the algorithms used in Dum-E: robot kinematics, angle/pose selection, motion sequencing, language parsing, the Ollama tool agent, input control, hardware mapping, state/bridge I/O, and verification workflows.

It is maintainer-facing and grounded in the current code. Function/file references point to the main implementation.

## Source map

| Area | Primary files |
|---|---|
| Shared contract / state | `core/robot_contract.py`, `core/state_utils.py`, `core/state_io.py` |
| Arm kinematics & gripper math | `movements/robot_arm.py` |
| Pick-and-place planning | `movements/pick_place.py`, `pick_place_demo/*` |
| Natural-language brain | `mind/mind.py`, `mind/agent.py`, `mind/tools.py`, `mind/agent_system_prompt.txt` |
| Keyboard control | `keyboard_control/keyboard_control.py`, `keyboard_control/keyboard_gui*.py` |
| Hand/vision control | `Dum-E.py`, `hand_following/features.py`, `hand_following/mapping.py`, `hand_following/controller.py`, `hand_following/camera.py`, `hand_following/gui_worker.py`, `hand_following/hand_recognition.py` |
| Hardware / bridge | `motor_controller.py`, `actual_application/motor_control/`, `core/simulation_bridge.py` |
| GUI / adapters / view math | `gui/*.py`, `dume_compat.py`, `Dum-E.py`, `Dum-E-2finger.py` |
| Tests / agent workflow | `tests/test_resolver.py`, `tests/test_mind_tools.py`, `tests/test_agent.py`, `tests/*` |

## 0. Repository and folder responsibilities

This report is the detailed math/algorithm reference; the README files explain day-to-day usage. Folder responsibilities (what code lives where and why):

| Folder / root area | Responsibility | What runs here |
|---|---|---|
| Root (`Dum-E.py`, `Dum-E-2finger.py`, `dume_compat.py`) | User-facing desktop apps and compatibility adapter. | Tkinter GUI pages (command/joint/XYZ/keyboard/hand-following/pick-place), pose publishing. |
| `core/` | Shared source-of-truth contracts and state/bridge plumbing. | Joint limits, gripper normalization, atomic JSON writes, state<->angle mapping, simulation bridge validation/publishing. |
| `movements/` | Pure robot math/model/planning. | FK/IK, reachability, joint-limit checks, interpolation, gripper geometry, pick-place waypoint/frame planning. |
| `gui/` | Reusable GUI primitives. | View-limit math, widgets, animation stepping, XYZ pose resolution/verification. |
| `mind/` | Natural-language command pipeline with deterministic parser, local coordinate IK, and Ollama tool agent. | Parser/resolver, local FK/IK for 2/3-number coordinates, tool schemas and validated handlers, command/state persistence, agent loop. See `mind/README.md`; `old_plan/` archives the retired classifier. |
| `hand_following/` | Camera-based hand control shared by the desktop GUI and standalone CLI. | MediaPipe landmark extraction, calibration and direct mapping, reversed default wrist-bend gain, neutral-anchored wrist offsets, stem-down `joint3`, smoothing/rate limiting, GUI bridge output and CLI state-file output. |
| `keyboard_control/` | Keyboard teleop. | Key-state polling (CLI) / Tk key events (GUI), jog integration, clamping, atomic pose writes. |
| `pick_place_demo/` | Pick-and-place UI/controller layer. | Map/3D rendering, click-to-plan/preview/run, dwell/timing, optional motor mirroring. |
| `actual_application/` | Embedded firmware. | ESP32 serial parser, CAN servo commands, PWM gripper, watchdog/feedback. |
| `motor_controller.py` (root) | PC-to-hardware bridge. | Poll state file, validate/map units, serial send/ack verify. |
| `MatlabSim/` + `sim_dume.m` | Simulation visualization/following. | Simscape models/import scripts, bridge/state followers, local MATLAB pick/place demo. |
| `3D_model/`, `meshes/` | Mechanical reference assets. | STEP/STL geometry used by CAD/URDF/render pipelines (not control logic). |
| `docs/` | Reports and generated technical documents. | This algorithm report, FK/IK note, Word overview generator/output. |
| `tests/` | Automated regression checks for math/control logic. | unittest suites for kinematics, resolver, controller, pick/place, view math, etc. |
| `agent/`, `hearing/` | Reserved placeholders. | Currently no runtime logic. |

```mermaid
flowchart LR
    A[User / sensor input] --> B{Mode}
    B -->|Text| C[mind.mind\nparse + local FK/IK]
    B -->|Keyboard| D[keyboard_control\nheld-key jog]
    B -->|Hand pose| E[Dum-E Hand following page\nhand_following direct mapping]
    B -->|Pick & place| F[movements.pick_place\nwaypoints/frames]

    C -->|abstain| C1[mind.agent + qwen3:8b\nThinking...]
    C1 --> C2[mind.tools\nallow-list + validation]
    C2 --> G
    C --> G[Shared six-value pose]
    D --> G
    F --> H[movements.robot_arm\nFK / IK / interpolation]
    H --> G
    G --> I[State files\nother GUI modes + standalone hand CLI]
    E --> L[In-memory GUI pose\nshared 3D arm view]
    E --> J[core.simulation_bridge.py\nhand-following pose event]
    G --> M[motor_controller.py\nvalidate + serial degrees]
    J --> N[sim_dume.m / MATLAB]
```

## 0.1 Techniques catalog (applied across the project)

This is a checklist-style map of the techniques used in the codebase, with where they appear. The sections below give the detailed math/logic.

### Math / geometry / kinematics
- **Planar 2-link geometric IK (law of cosines)** for shoulder/elbow after reducing the chain (`movements/robot_arm.py`: `_ik_rad`, `_ik_stem_world`).
- **Rigid-link vector composition / effective forearm reduction** (`L2 + (L3 + l_g)*e^(i*joint3)` collapsed to magnitude/offset `m,delta`) to convert a 3-link spatial wrist problem into a 2-link solve.
- **Forward kinematics by planar accumulation + base yaw rotation** (no DH matrix build in runtime path) (`forward_kinematics`).
- **Signed radial projection** in shoulder frame (allows folded-behind-base solutions) and base azimuth recovery with `atan2`.
- **Reachability via triangle inequality / annulus bounds** in shoulder-relative space (`is_reachable`, `_reach_bounds_with_joint3`).
- **World-frame orientation constraint solving** for vertical tool mode (`joint3="down"`) by subtracting known tool vector then solving 2-link IK.
- **Deterministic wrist search heuristic** for `joint3="auto"` (proximity-ordered candidate sweep + branch order + limit acceptance).
- **Angle wrapping / shortest angular delta** (`_wrap_angle`, interpolation wrap for base/roll) to avoid 360-degree jumps.
- **Linear interpolation in joint space** with wrap-aware channels (`interpolate_joint_angles`).
- **Rigid-body/tool-axis geometry** for grip point, finger ring, finger arc polyline, contact/clearance estimation, and ball-seating offset along tool axis.
- **World-roll alignment via vector projection onto tool-normal plane** and nearest-equivalent angle selection (`world_aligned_roll`).
- **Workspace annulus sampling** (uniform-by-area radius sampling) and clamp-to-annulus projection.
- **Collision-aware approach planning** (vertical-first attempt, then tool-axis hover backoff / inward hover for constrained down-mode).

### Control / software techniques
- **Single source-of-truth contract** for joint limits and gripper semantics (`core/robot_contract.py`).
- **Input normalization/validation** (finite-number checks, range checks, legacy gripper-percent conversion).
- **Atomic file persistence** (temp file + replace) with Windows lock retry/fallback (`core/state_io.py`, `replace_with_retry`).
- **Schema-stable state mapping** between persisted keys and kinematic dataclasses (`core/state_utils.py`).
- **Separation of planning, control, and I/O** (pure planner in `movements/pick_place.py`; GUI/controller/bridge layers inject solvers and handle side effects).
- **Deterministic rule-based NLP parsing first** (regex/keyword extraction, explicit-number precedence, ambiguity guards, local FK/IK for bare coordinates) with an Ollama tool-calling agent fallback (`mind/mind.py`, `mind/agent.py`, `mind/tools.py`); see `mind/README.md`.
- **Stateful command completion** (fill omitted joints from remembered pose; emit full absolute command/state).
- **Smoothing/filtering for live control** (EMA), **deadbanding**, and **rate limiting** (hand-following/keyboard control loops).
- **Calibration/rebaselining** for hand control (neutral pose capture, hand-loss grace, auto-recalibration on hand switch/return).
- **Mode-specific safety/feasibility gating** (IK solve + joint-limit checks + reachability checks before accepting poses/waypoints).
- **Bridge/event protocol validation** for simulation messages (schema/type/range checks before publish).
- **Serial command/ack verification** with feedback parsing and timeout handling (`motor_controller.py`).
- **Embedded safety behavior**: command validation, calibration sign/offset, bounded resend watchdog (hold-last-pose) on ESP32 firmware.
- **Test-driven verification**: unit tests for math, parser, mapping, controllers, pick/place geometry/sequence, tool validation (including FK/IK round-trip) and the agent loop with a fake client.

## 1. Shared contract and state model

### 1.1 Joint contract (`core/robot_contract.py`)

`JOINT_LIMITS` is the single source of truth for logical joint ranges (degrees, inclusive):

- `base`: `[-180, 180]`
- `joint1`: `[0, 180]`
- `joint2`: `[-150, 150]`
- `joint3`: `[-120, 120]`
- `joint4` / `gripper_roll`: `[-180, 180]`
- `gripper`: `[0.0, 1.0]` (normalized closure)

Gripper semantics:
- `0.0` = fully open
- `1.0` = fully closed

`normalize_gripper_value(value)`:
1. Reject bool/non-numeric/non-finite values.
2. If value is `> 1.0`, treat as legacy opening percent: `closure = 1 - value/100`.
3. Accept only values in `[0.0, 1.0]`; otherwise return `None`.

`replace_with_retry(temp, path, ...)` handles Windows file-lock races:
1. Try atomic `os.replace` several times.
2. If still locked, fall back to writing bytes in place.
3. Clean up temp file / raise clear error on final failure.

### 1.2 Pose mapping (`core/state_utils.py`)

Persisted pose/state keys are:
`base, joint1, joint2, joint3, gripper_roll, gripper`.

- `state_to_angles(state) -> ra.JointAngles`: maps the 4 arm joints + `gripper_roll` to `joint4` (opening remains separate).
- `pose_from_angles(angles, opening) -> dict`: emits the canonical 6-key pose.

### 1.3 Atomic JSON persistence (`core/state_io.py`)

- `write_json_atomic(...)`: writes JSON to a temp file, flushes, then replaces target atomically (optionally unique temp name, mkdir parents, cleanup).
- `write_pose_files(...)`: rounds pose values to 6 decimals and writes primary/mirror state files with the same schema.

```mermaid
flowchart TD
    A[Command / pose update] --> B[Normalize values\nrobot_contract.normalize_gripper_value]
    B --> C[Map state <-> angles\nstate_utils.state_to_angles / pose_from_angles]
    C --> D[Serialize JSON\nstate_io.write_json_atomic / write_pose_files]
    D --> E{os.replace succeeds?}
    E -->|yes| F[State file updated]
    E -->|no, locked| G[Retry / fallback byte write]
    G --> F
```

## 2. Robot model (kinematic conventions)

Defined mainly in `movements/robot_arm.py`.

### 2.1 Physical chain

`base -> fixed vertical L0 -> joint1 -> L1 -> joint2 -> L2 -> joint3 -> L3 -> gripper_mount -> fingers`

Default dimensions (`RobotConfig`):
- `L0 = 150 mm` (base origin to shoulder, including CAD yaw offset)
- `L1 = 400 mm`
- `L2 = 300 mm`
- `L3 = 312.31459 mm` (`L3_PITCH_TO_ROLL_MM + L3_ROLL_TO_FINGER_BASE_MM`)

### 2.2 Coordinate/angle conventions

- Public API uses degrees; internal math uses radians (`_to_rad`, `_to_deg`).
- `theta_base` (base): yaw around `+Z`.
- `joint1`: shoulder pitch in radial-Z plane (`0` outward horizontal, `90` up, `180` inward horizontal).
- `joint2`: elbow pitch relative to `joint1`.
- `joint3`: wrist pitch relative to `joint2`.
- `joint4` / `gripper_roll`: tool/finger-layout roll around the tool axis.

Important invariants:
- FK/IK targets the **grip point** (on-axis fingertip/object center), not the wrist mount.
- The radial projection is signed (a folded arm can project behind the base).
- Geometric reachability and joint-limit validity are checked separately.

### 2.3 Gripper model

The gripper is a 3-finger rigid curved claw (kinematic model; not compliant fin-ray actuation).

- `gripper_opening` in config is normalized closure default.
- Opening interpolates finger spread from `finger_opening_deg` (open) toward `0` (closed).
- Finger arc radius: `R_arc = finger_length / radians(finger_curl_deg)`.
- Base ring radius: `R_base = R_arc * (1 - cos(curl))`.
- Nominal grip depth is constant: `GRIP_DEPTH = R_arc * sin(curl)`.
  - This keeps the target grip point stable across opening changes (opening affects finger pose/clearance, not the IK target depth).

## 3. Forward kinematics (FK)

Main functions: `_fk_parts`, `_gripper_zero_roll_reference`, `_gripper_pose`, `_fk_rad`, `forward_kinematics`, `gripper_pose`.

### 3.1 Joint/link FK (`_fk_parts`)

Given radians `(theta_base, joint1, joint2, joint3)`:
1. Validate inputs are finite.
2. Compute base yaw direction `cb=cos(theta_base), sb=sin(theta_base)`.
3. Compute planar/radial chain in the arm plane:
   - `joint1_pos = (0, 0, L0)`
   - `link2_angle = joint1 + joint2`
   - `joint2 = (L1*cos(joint1)*cb, L1*cos(joint1)*sb, L0 + L1*sin(joint1))`
   - `link3_angle = link2_angle + joint3`
   - `joint3 = joint2 + L2*cos(link2_angle)` (radial) / `+ L2*sin(link2_angle)` (z)
   - `mount = joint3 + L3*cos(link3_angle)` (radial) / `+ L3*sin(link3_angle)` (z)
4. Return base, joint1, joint2, joint3, mount.

### 3.2 Tool axis and zero-roll frame

`_gripper_pose` computes full gripper geometry:
1. Get mount/joint positions from `_fk_parts`.
2. Compute spread/opening parameters (`_gripper_pose_params`).
3. Tool axis `ax` = unit direction of link3 (`cos(gripper_angle)*cb, cos(gripper_angle)*sb, sin(gripper_angle)`).
4. Build zero-roll reference `u0` using `_gripper_zero_roll_reference`:
   - preferred: arm-plane normal `(sb, -cb, 0)` (stable when tool points down)
   - fallback: radial `(cb, sb, 0)`
   - fallback: world up `(0,0,1)`
   - project onto plane orthogonal to `ax`, normalize.
5. `v0 = cross(ax, u0)`; rotate `(u0,v0)` by `joint4` roll.
6. Grip point = `mount + grip_depth * ax`.
7. For each finger (120° spacing), compute radial direction and rigid arc path (`_finger_arc`), collect tip/path.

`forward_kinematics(...)` returns `grip_point` (degrees API).

```mermaid
flowchart TD
    A[Input angles + opening + roll] --> B[_fk_parts\ncompute joint/mount positions]
    B --> C[Compute tool axis ax]
    C --> D[Choose zero-roll reference\narm-plane normal projected on tool plane]
    D --> E[Rotate basis by joint4]
    E --> F[Grip point = mount + l_g * ax]
    E --> G[Generate finger arcs/tips]
    F --> H[Return FK grip point / FingerGripper pose]
    G --> H
```

## 4. Inverse kinematics (IK)

Main functions: `_ik_rad`, `_ik_stem_world`, `inverse_kinematics`, `_inverse_kinematics_auto_joint3`.

### 4.1 General IK (fixed `joint3`) (`_ik_rad`)

Solves for `theta_base, joint1, joint2` given target `(x,y,z)`, `joint2_up`, config, fixed wrist `joint3` (radians), opening.

1. **Validate** finite target.
2. **Base yaw**: `theta_base = atan2(y, x)`.
3. **Effective forearm** (fold `L2`, `L3`, grip depth, and wrist angle into one planar 2-link equivalent):
   - `real = L2 + (L3 + l_g) * cos(phi3)`
   - `imag = (L3 + l_g) * sin(phi3)`
   - `m = hypot(real, imag)` (effective forearm length)
   - `delta = atan2(imag, real)`
4. **Reduce to shoulder-centered radial-Z problem**:
   - `r = hypot(x,y)`
   - `height = z - L0`
   - `d = hypot(r, height)`
5. **Reachability check**: require `|L1-m| - eps <= d <= L1+m + eps`.
6. **Law of cosines**:
   - elbow offset `te' = joint2 + delta`
   - `cos_te' = clamp((d^2 - L1^2 - m^2) / (2*L1*m), -1, 1)`
   - `te_abs = acos(cos_te')`
   - `psi = atan2(height, r)`
   - `gamma = acos(clamp((L1^2 + d^2 - m^2) / (2*L1*d), -1, 1))`
7. **Branch selection** (elbow up/down by sign pairing):
   - if `joint2_up`: `joint1 = psi + gamma`, `joint2 = -te_abs - delta`
   - else: `joint1 = psi - gamma`, `joint2 = +te_abs - delta`
8. **Return** wrapped radian angles (`joint3` passes through). No joint-limit clamping is applied here.

This gives a closed-form geometric solution for a fixed wrist angle.

```mermaid
flowchart TD
    A[Target x,y,z + fixed joint3] --> B[theta_base = atan2(y,x)]
    B --> C[Compute effective forearm\nm, delta from L2,L3,l_g,joint3]
    C --> D[Project to shoulder frame\nr,height,d]
    D --> E{Geometrically reachable?}
    E -->|no| X[ValueError]
    E -->|yes| F[Law of cosines\ncompute te', psi, gamma]
    F --> G{joint2_up?}
    G -->|yes| H[j1=psi+gamma\nj2=-te_abs-delta]
    G -->|no| I[j1=psi-gamma\nj2=+te_abs-delta]
    H --> J[Wrap/validate angles]
    I --> J
```

### 4.2 World-vertical wrist mode (`joint3="down"`) (`_ik_stem_world`)

This mode constrains absolute tool orientation instead of wrist-relative angle.

Constraint:
- `joint1 + joint2 + joint3 = STEM_DOWN_ANGLE_DEG` (`-90°`), so the tool/stem points straight down in world frame.

Algorithm:
1. Convert stem angle to radians; compute rigid tool length `tool = L3 + l_g`.
2. Remove the known tool vector from the target:
   - `r' = hypot(x,y) - tool*cos(stem)`
   - `z' = (z - L0) - tool*sin(stem)`
3. Solve a plain 2-link IK for `(L1, L2)` against `(r', z')` using law of cosines.
4. Recover wrist: `joint3 = stem - joint1 - joint2`.
5. Return degrees (limits still checked by caller).

Why this works: fixing the world stem direction makes the wrist+gripper offset a constant vector, reducing the problem to a standard 2-link planar solve.

### 4.3 Auto wrist selection (`joint3="auto"`) (`_inverse_kinematics_auto_joint3`)

When `joint3` is `"auto"`, the solver searches for a wrist angle that is both reachable and within joint limits.

Search strategy:
1. Read `joint3` limits from config (default `[-120, 120]`).
2. Build candidate wrist angles ordered by proximity to default `-60°`:
   - `-60, -55, -65, -50, -70, ...` (5° steps), clamped/deduped to limits.
3. Try elbow branches in order: requested `joint2_up`, then alternate branch.
4. For each candidate:
   - quick geometric reject via `is_reachable(...)`
   - attempt `_ik_rad(...)`
   - accept first solution passing `check_joint_limits(...)`
5. If no candidate works, raise `ValueError`.

This is a deterministic heuristic search (not iterative optimization): it prefers the configured default posture, then nearby wrist poses.

```mermaid
flowchart TD
    A[joint3='auto' target] --> B[Build candidates around -60 deg]
    B --> C[Branch order: preferred, alternate]
    C --> D[Try next candidate j3]
    D --> E{Geometrically reachable?}
    E -->|no| D
    E -->|yes| F[Solve IK with fixed j3]
    F --> G{Joint limits OK?}
    G -->|no| D
    G -->|yes| H[Return solution]
    D --> I{No candidates left?}
    I -->|yes| J[ValueError: no valid joint3]
```

### 4.4 Public IK API (`inverse_kinematics`)

- `joint3` numeric: solve fixed wrist.
- `joint3 == "down"`: solve world-vertical tool.
- `joint3 == "auto"`: search wrist/branch for a valid solution.
- `gripper_roll` (joint4) is passed through/validated as finite.
- Returns `JointAngles` in degrees.
- Joint limits are intentionally not enforced inside the geometric solvers except the auto-search acceptance check; callers can use `solve_ik_limited` / `check_joint_limits` / `requires_joint_limits`.

### 4.5 World-aligned roll choice (`world_aligned_roll`)

Used by pick-and-place when roll mode is `"world"` (keep finger orientation stable in world space).

High-level algorithm:
1. Compute gripper pose for candidate angles.
2. Project `WORLD_ROLL_REFERENCE` (`+X` by default) onto plane perpendicular to tool axis.
3. Compute the roll angle that aligns finger-0 direction to that projected reference.
4. Compare with current/home roll and choose the wrapped equivalent nearest the current roll (prevents unnecessary long twist).
5. Return commanded roll in degrees.

## 5. Reachability and limits

### 5.1 Geometric reach (`is_reachable`, `_reach_bounds_with_joint3`)

- Shoulder-relative distance: `d = hypot(hypot(x,y), z - L0)`.
- Effective forearm `m` depends on `joint3` and grip depth.
- Reachable if `d` is in `[|L1-m| - eps, L1+m + eps]`.
- Rejects non-finite coordinates.

This answers "can the geometry reach it?" not "is the physical joint configuration allowed?".

### 5.2 Joint limits (`check_joint_limits`, `requires_joint_limits`, `solve_ik_limited`)

`check_joint_limits(...)`:
- verifies all angles are finite
- checks each against configured inclusive min/max
- supports legacy positional `gripper_roll` argument form used by adapters

`requires_joint_limits(...)` raises with limit details.

`solve_ik_limited(...)` pattern:
1. solve IK
2. validate limits
3. return valid pose or raise

```mermaid
flowchart TD
    A[Candidate pose / IK result] --> B{Finite?}
    B -->|no| R[Reject]
    B -->|yes| C{Within joint min/max?}
    C -->|no| R
    C -->|yes| D[Accept pose]
```

## 6. Motion interpolation and animation

### 6.1 Joint interpolation (`interpolate_joints`)

Inputs: start/end `JointAngles`, `frames >= 2`.

Algorithm:
1. Compute shortest angular deltas for `theta_base` and `joint4` using wrapped radians.
2. Use linear deltas for `joint1/2/3`.
3. For each frame `k/(frames-1)` apply smoothstep easing: `ease = t*t*(3 - 2*t)`.
4. For intermediate frames, wrap base/roll back to canonical `(-180, 180]`.
5. Force exact final frame values to the requested target.

Properties:
- smooth start/stop (ease-in-out)
- no long-way spin for base/roll
- deterministic frame count and endpoints

### 6.2 Gripper interpolation (`interpolate_opening`)

Uses the same smoothstep curve and frame count so opening changes synchronize with joint motion.

### 6.3 Animation runtime

- `plot_animation(...)` (matplotlib): precomputes joint/opening frames and fixed limits (`animation_limits`) then updates one persistent `RobotView`.
- `gui/animation.py`: generic frame-step scheduler using Tk `after(...)`; applies final frame exactly and supports completion callback.

```mermaid
flowchart TD
    A[Start pose, target pose, frames] --> B[Compute shortest deltas\nbase/joint4 wrapped]
    B --> C[For each frame]
    C --> D[t = k/(n-1)\nease = smoothstep(t)]
    D --> E[Interpolate joints + gripper]
    E --> F[Store frame]
    F --> C
    C --> G[Animate precomputed frames\nfixed view limits]
```

## 7. Pick-and-place algorithm (`movements/pick_place.py`)

The pick/place module is pure planning logic (no Tk/IO). It produces waypoints and animation frames.

### 7.0 Grasp seating (palm-depth) offset

To make the ball sit deeper in the palm (not at the fingertip grip point), planning separates:
- **ball center**: physical sphere center (`surface_z + ball_radius`) used for scene/animation placement
- **grip target**: IK target point = `ball_center + GRIP_SEAT_DEPTH_MM * tool_axis`

`GRIP_SEAT_DEPTH_MM` (default 6.0 mm) moves the gripper farther along the tool axis toward the fingertips, which seats the fixed ball center closer to the mount/palm. During attached carry frames, the animated ball center is `FK_grip_point - GRIP_SEAT_DEPTH_MM * tool_axis`.

### 7.1 Zones and spawn/drop selection

`PickPlane` (open annulus):
- `min_radius_for(ball_radius, margin) = max(min_radius, BASE_RADIUS_MM + ball_radius + margin)`
- `contains(...)` checks annulus membership
- `clamp(...)` projects point radially into annulus (preserves direction)
- `sample(...)` picks uniform random point by **area** (`r = sqrt(uniform(rmin^2, rmax^2))`)

`Zone` (rectangular tray):
- `contains`, `clamp`, and rectangle sampling (`_random_rectangle`)

Selection helpers:
- `random_drop_point(...)` samples tray with inset for ball + margin.
- `random_points(...)` samples pick (plane or rectangle) and drop.

Mode-specific pick annulus:
- `pick_plane_for(joint3)`: `"down"` -> `PICK_PLANE_DOWN` (smaller, vertical-wrist-safe), else `PICK_PLANE`.

### 7.2 Hover and approach strategy

- Shared hover height: `hover_height = max(pick_z, drop_z) + hover_clearance`.
- Ball-center Z is `surface + ball_radius` (physical object center).
- Grip-target Z/point is seated along tool axis: `ball_center + GRIP_SEAT_DEPTH_MM * axis`.

For each target zone (`resolve_zone` inside `build_sequence`):
1. Try to solve hover+grasp with chosen mode.
2. If `joint3 == "auto"`:
   - first try vertical `"down"` at both hover and grasp using seated targets (`z - GRIP_SEAT_DEPTH_MM`, since tool axis is world -Z)
   - if valid, use it.
3. If no vertical solution:
   - solve a provisional grasp at the ball center to get tool axis
   - compute seated grasp target (`ball_center + seat_depth * axis`) and re-solve grasp
   - compute hover XY:
     - `auto`: `_tool_axis_hover_xy(...)` backs off along the grasp tool axis to shared hover Z (avoids sweeping the ball), then enforces min radius
     - `down`: `_down_hover_xy(...)` pulls far hover inward to `DOWN_HOVER_RADIUS_MM` along same azimuth (diagonal descent, vertical tool)
     - numeric fixed joint3: hover directly above target
   - solve provisional hover, get hover tool axis, compute seated hover target, re-solve hover
4. Determine roll command:
   - `"world"`: `world_aligned_roll(...)` (stable world-facing finger orientation)
   - numeric: explicit roll
5. Re-solve hover+grasp with commanded roll; reject if roll makes pose invalid.

This yields hover/grasp poses, seated hover/grasp grip targets, and a roll command per zone. The ball center remains the physical center (not the grip target).

```mermaid
flowchart TD
    A[Zone target + mode] --> B{joint3 == auto?}
    B -->|yes| C[Try vertical-down hover+grasp]
    C --> D{Both valid?}
    D -->|yes| E[Use down solution]
    D -->|no| F[Fallback to requested mode]
    B -->|no| F
    F --> G[Solve grasp]
    G --> H[Choose hover XY\naxis-backoff / inward / direct]
    H --> I[Solve hover]
    E --> J[Select roll\nworld-aligned or fixed]
    I --> J
    J --> K[Re-solve with commanded roll]
    K --> L[Return hover, grasp, hover point]
```

### 7.3 Waypoint sequence (`build_sequence`)

Outputs 10 waypoints:
1. `Home`
2. `Hover-pick`
3. `Descend` (to pick grasp)
4. `Close` (same pose, closed opening)
5. `Lift`
6. `Hover-drop`
7. `Descend` (to drop grasp)
8. `Open` (same pose, open opening)
9. `Lift`
10. `Home`

Additional rules:
- Shared hover Z clears both surfaces.
- Closed opening is computed from ball radius (`closure_for_ball_radius`) unless explicitly overridden.
- Ball phase tags: `pick`, `gripper`, `drop` (drives ball marker position).
- Grasp targets are seated (`+GRIP_SEAT_DEPTH_MM` along tool axis); carried ball center is offset back (`-GRIP_SEAT_DEPTH_MM`) so the ball sits deeper in the palm.

```mermaid
flowchart LR
    A[Home] --> B[Hover-pick]
    B --> C[Descend pick]
    C --> D[Close]
    D --> E[Lift]
    E --> F[Hover-drop]
    F --> G[Descend drop]
    G --> H[Open]
    H --> I[Lift]
    I --> J[Home]
```

### 7.4 Frame expansion (`build_frames`)

Converts sparse waypoints into animation/state frames.

Algorithm:
1. Validate inputs (`frames_per_move >= 2`, `dwell_frames >= 0`).
2. Emit first waypoint frame with pose payload (state-write frame) and dwell frames (no repeated pose write).
3. For each transition:
   - interpolate joints and opening across `frames_per_move`
   - skip duplicate first interpolated frame
   - append intermediate frames with `pose=None`
   - replace last with exact waypoint frame (`pose` present)
   - append dwell frames
4. Ball position per frame:
   - `BALL_AT_PICK` -> pick ball center
   - `BALL_ATTACHED` -> `FK grip point - GRIP_SEAT_DEPTH_MM * tool_axis` (seated deeper in palm)
   - `BALL_AT_DROP` -> drop ball center

This separates smooth visual motion from waypoint-commit state writes.

```mermaid
flowchart TD
    A[Waypoints] --> B[Emit initial pose frame]
    B --> C[Add dwell frames]
    C --> D[For each transition]
    D --> E[Interpolate joints/opening]
    E --> F[Append intermediate frames\nno pose write]
    F --> G[Append exact waypoint frame\npose write]
    G --> H[Append dwell frames]
    H --> D
    D --> I[Return frame tuple]
```

## 8. Natural-language pipeline (`mind/mind.py`)

The language layer turns text into a validated command/state update. It uses deterministic
parsing and local coordinate IK first, then an Ollama `qwen3:8b` tool-agent fallback on
abstention. See `mind/README.md` for the plain-language walkthrough of this pipeline.

### 8.1 Normalization

- `_normalize_joint_words(...)`: maps ordinals/aliases (`first joint`, `j2`) to `joint1..joint3` forms.
- `_words_to_digits(...)`: converts number words (`twenty five`, `minus thirty`) to numeric text.
- `_normalize_prompt(...)`: applies both.

### 8.2 Intent extraction (rule-based)

Main extractors:
- `is_stop_request(...)`: phrase match + negation guard (`don't stop` etc.).
- `control_command(...)`: detects `home/status/help` via regex patterns with negation guard for home.
- `detect_direction(...)`: detects up/down/left/right/middle and composites.
  - hard turn (`all the way`, `fully`, `hard`, etc.) upgrades left/right to `hard-left/right`
  - vertical + horizontal -> diagonal (`up-left`, etc.)
  - middle compounds supported (`up-middle`, `down-middle`)
- `parse_explicit_values(...)`: parses explicit joint/gripper targets, ranges, and keywords.
- `gripper_from_prompt(...)`: open/close/percent/degree handling.
- `local_overrides(...)`: merges explicit parsed values.

Direction presets (`DIRECTION_PRESETS`) define the joint targets and also drive `DIRECTION_AXES` (which joints a direction is allowed to affect).

### 8.3 Local command construction

`build_local_command(prompt)` returns on the first matching rule, in this order:
1. **Stop** — `is_stop_request(...)`, with `STOP_NEGATED` guarding "don't stop".
2. **Coordinates** — safe 2/3-number or labeled `x/y/z` targets, solved locally via FK/IK
   (see below).
3. **Bare hard turn** — "all the way left", "hard left" (no turn verb).
4. **Bare middle** — "middle", "center", "straight ahead" (no turn verb); resets only `base`.
5. **Direction plus verb** — `turn`/`tilt`/`move` with an action verb, bare hard turn, or
   bare middle; `coerce_action(...)` forces `turn` when explicit numeric overrides exist.
6. **Middle conflict** — a middle word beside a real left or right returns `None` so the
   agent can resolve the genuinely ambiguous target.
7. **Overrides with no direction** — gripper open/close, "set joint 2 to 45".
8. **Bare control word** — `home`/`status`/`help`, tried last so a prompt that also has a
   direction or a number still moves.
9. **`None`** — abstain; an unsolvable coordinate target also abstains here.

On abstention the CLI/GUI show only `Thinking...` before the agent starts.

Coordinate extraction accepts exactly three numbers as `x,y,z` in mm, two numbers as
`x,y` with `z` taken from the current grip point via FK, or explicit `x/y/z` labels.
It rejects prompts containing joint, gripper or roll wording so those keep the older
parser path. `solve_ik_limited()` is attempted with `joint3="down"` first and, if that
solve fails reach or joint limits, with `joint3="auto"`. A failed coordinate solve
abstains and leaves the request to the agent.

### 8.4 Resolution, validation, and state update

- `resolve_command(action, direction, overrides)`:
  - movement actions map to preset joint values for the direction's axes
  - `home` returns `DEFAULT_STATE`
  - `status/help/stop` return no joint changes
- `is_valid_command(...)`: validates schema, action/direction, ranges, and joint key types.
- `save_state(command, state_file)`:
  - loads current state (or default)
  - applies only keys present in command
  - clamps/normalizes via contract ranges and `normalize_gripper_value`
  - writes atomically
- `absolute_command(...)`: expands command into a full absolute pose using current state (useful for UI/echo).
- `save_command(...)`: writes `robot_command.json` atomically.

### 8.5 Ollama tool-agent fallback

`ask_bot(prompt)`:
1. Try the local parser (`build_local_command`), including local FK/IK for safe coordinate targets.
2. If it abstains, CLI/GUI show `Thinking...`, then lazily import `mind/agent.py`. Ollama is started only here, by `mind/ollama_client.py`, which also checks that `qwen3:8b` is installed.
3. `agent.run_agent()` injects the system prompt and the current remembered pose, then chats with the model using the tool schemas, `think=False`, `temperature=0`, `keep_alive="10m"` and a six-step cap.
4. Each tool call is dispatched through `tools.execute()`. Only handlers in the `mind/tools.py` allow-list can run; read-only tools are unrestricted. `set_joint`, `set_gripper`, `move_to`, `move_by`, `home` and `stop` are motions, and at most **one successful** motion is emitted per request.
5. Motion handlers validate every argument, run deterministic FK/IK against `JOINT_LIMITS`, and build their command with `resolve_command()`. The same validator as the parser therefore applies.
6. If a command is produced, it is applied without printing the model's normal explanatory text. If no usable command is produced, or Ollama fails, the caller emits `help` and leaves the arm unchanged. Errors and the no-motion fallback are reported to the user rather than escaping.

The exposed tools are `get_state`, `describe_pose`, `check_reach`, `set_joint`, `set_gripper`, `move_to`, `move_by`, `home`, `stop`, `status`, `help` and `pick_and_place`. The model may propose angles or coordinates, but only as tool arguments; it never writes state files. `pick_and_place` plans ten waypoints only and must be run from the GUI's Pick & place mode.

The deterministic parser handles common/safe commands and valid coordinate IK with no
network or model dependency. Only parser abstentions enter the Ollama loop.

```mermaid
flowchart TD
    A[Prompt] --> B[Normalize text]
    B --> C{Stop?}
    C -->|yes| D[Stop command]
    C -->|no| E{Safe 2/3-number coordinates?}
    E -->|yes| F[FK + IK: down then auto]
    E -->|no| G[Parse explicit values / gripper / direction / control]
    G --> H{Local rule can resolve?}
    H -->|yes| I[build_local_command]
    H -->|no| J[Thinking... then Ollama qwen3:8b tool loop]
    J --> K[tools.execute\nallow-list + numeric/limit/reach validation]
    K --> L[resolve_command]
    F --> L
    I --> L
    D --> L
    L --> M[save_state + save_command]
```

## 9. Keyboard and hand-following control algorithms

### 9.1 Keyboard jogging (`keyboard_control/keyboard_control.py`)

`KeyboardController` tracks a 6-value pose (`base,joint1,joint2,joint3,gripper_roll,gripper`).

Per tick (`tick(dt, key_reader)`):
1. Clamp `dt` to `[0, 0.1]`.
2. Compute step: `step = speed_deg_per_sec * dt` (default 60 deg/s).
3. For each control:
   - read `+` and `-` keys
   - direction = `(+1 if plus held else 0) + (-1 if minus held else 0)`
   - `value += direction * step` (gripper uses same step in normalized closure units)
   - clamp to joint limit
4. Return changed status.

State I/O:
- `load_state()` merges defaults + validated JSON values (supports legacy gripper normalization).
- `write_state_files()` writes primary and optional mirror atomically only when changed (`pose_changed` tolerance).
- `run()` loops with sleep/poll timing and optional key-reader injection.

```mermaid
flowchart TD
    A[Read held keys] --> B[dt clamp + step]
    B --> C[For each control axis]
    C --> D[dir = plus - minus]
    D --> E[integrate + clamp]
    E --> F{Pose changed?}
    F -->|yes| G[Atomic JSON write]
    F -->|no| H[No write]
    G --> I[Sleep/poll next tick]
    H --> I
```

### 9.2 Hand-following mapping (`hand_following/`)

The main `Dum-E.py` host exposes Hand following as a page beside Command, Joint
angles, XYZ target, Keyboard, and Pick & place. `gui_worker.py` owns webcam and
MediaPipe work on a background thread; only the Tk thread renders the embedded
preview, advances the controller, updates the shared 3D arm, and publishes poses.
`features.py` extracts measurements, `mapping.py` maps them to joints,
`controller.py` owns calibration/tracking/smoothing, `camera.py` supplies the
annotated frame, and `hand_recognition.py` retains the standalone CLI.

This controller uses **direct joint control**, not a Cartesian grip-point target or
an IK solve. Each frame maps hand features straight to the six canonical pose keys
in `core/robot_contract.py` (`JOINT_LIMITS`), so every output is bounded by
construction and there is no unreachable-target hold state.

Display coordinates: `view_x = 1 - palm_x` for the default horizontally mirrored
preview (`--no-mirror` uses `palm_x`), and `view_y = palm_y` with `0` at the top
and `1` at the bottom. With the defaults (`base` 180° → -180° left-to-right,
`joint1` 180° → 0° top-to-bottom), each hand axis maps as follows:

| Hand motion | State key | Rule |
|---|---|---|
| Screen left ↔ right | `base` | Absolute: `base_min + view_x * (base_max - base_min)` |
| Screen up ↔ down | `joint1` | Absolute: `joint1_min + view_y * (joint1_max - joint1_min)` |
| Wrist bend up ↔ down | `joint2` | `baseline - signed_angle(normal, neutral.normal, X_AXIS)` with the default gain `joint2_gain = -1.0` |
| — | `joint3` | Stem down: `clamp(STEM_DOWN_ANGLE_DEG - joint1 - joint2)` = `-90 - joint1 - joint2` |
| Wrist roll left ↔ right | `gripper_roll` | Baseline + `signed_angle(normal, neutral.normal, feature.axis) * roll_gain` |
| Thumb-index pinch | `gripper` | Normalized closure `0` (open) → `1` (closed), unchanged |

The default negative `joint2_gain` reverses the previous wrist-bend response;
`--joint2-gain 1` restores that earlier direction in the CLI. Wrist roll keeps
its positive default gain. Wrist offsets and gripper are anchored to the neutral
hand captured during calibration and to the arm pose at that moment (`baseline`).
`base` and `joint1` are absolute functions of screen position and ignore the
neutral hand. `STEM_DOWN_ANGLE_DEG = -90` is imported from
`movements/robot_arm.py`: it is the world-frame condition
`joint1 + joint2 + joint3 == -90°` used by `joint3="down"` IK, enforced here
algebraically without IK. `joint3` is recomputed after `joint2` and clamped to
`[-120°, 120°]`, so extreme `joint1`/`joint2` combinations may not keep the stem
perfectly vertical.

Pipeline (runtime):
1. **Capture & detect** landmarks (`CameraBackend`) from webcam (MediaPipe task model); pick the highest-confidence hand.
2. **Feature extraction** (`extract_features`): palm center `(x, y)` from wrist and four MCP points, 2D and 3D wrist-to-middle-MCP apparent sizes, 3D palm normal, forearm axis, and thumb-index pinch ratio normalized by hand size.
3. **Calibration** (`HandFollower.finish_calibration`): average a three-second neutral-hand sample window for wrist/pinch reference (`calibration.neutral`) and capture the current in-memory arm pose (`calibration.baseline`). No FK/IK anchor is computed. On resume or hand change, wrist/pinch are rebaselined to the current output pose.
4. **Direct joint mapping** (`direct_position_angles`, `wrist_angles`, `stem_down_joint3`, `gripper_closure`, `map_features_to_pose`): screen position sets absolute `base`/`joint1`; palm-normal pitch and roll about the forearm axis offset `joint2`/`gripper_roll` from the baseline; `joint3 = -90 - joint1 - joint2` keeps the stem down; pinch sets normalized gripper closure. Every value is clamped to `JOINT_LIMITS`. A missing hand holds `current`.
5. **Tracking & smoothing** (`HandFollower.step`, `Smoother`): hand-loss grace, hand-swap rebaselining, pause/resume, deadband, EMA and elapsed-time-based per-joint rate limiting. The GUI mode disables file arbitration because its pose is in memory; the standalone CLI retains external state-file arbitration.
6. **Output by frontend**: the Dum-E page updates the shared renderer and publishes changed `pose` events through `core.simulation_bridge.publish_pose` at 20 Hz. It does not write `robot_state.json` or its mirror. The standalone CLI instead uses `PoseRateLimiter` and atomically writes those two state files; `--dry-run` skips writes.

```mermaid
flowchart TD
    A[Camera frame] --> B[Hand landmarks]
    B --> C[Extract geometric features]
    C --> D[Neutral wrist/pinch calibration + baseline pose]
    D --> E[Screen x/y -> absolute base, joint1]
    E --> F[Wrist pitch/roll -> joint2, gripper_roll offsets]
    F --> G[joint3 = -90 - joint1 - joint2, stem down]
    G --> H[Pinch -> gripper closure, clamp to JOINT_LIMITS]
    H --> I[Deadband + EMA + dt rate limit]
    I --> J{Frontend}
    J -->|Dum-E GUI page| K[Shared 3D view + live latest-pose bridge]
    J -->|Standalone CLI| L[20 Hz atomic state files]
```

## 10. Hardware and simulation bridge

### 10.1 Motor controller (`motor_controller.py`)

Purpose: stream `robot_state.json` to the ESP32 using the same engineering units as the simulator.

Algorithm:
1. Poll state file signature (`mtime_ns`, size); reload only on change.
2. Parse JSON and validate the six canonical keys.
3. Validate each arm joint against `JOINT_LIMITS`; accept legacy `joint4` for roll and legacy 0..100 opening percentages via `normalize_gripper_value()`.
4. Pass the five arm joints through as signed degrees. Map gripper closure `c` to MG996R degrees: `gripper_deg = 0 + c * 180`.
5. Send CSV line: `base,joint1,joint2,joint3,gripper_roll,gripper`.
6. Read the acknowledgement, skip asynchronous `FB`/`WD` lines, and verify that the `OK` echo matches the sent values within wire precision.

There is no linear `0..180` remap of arm joints. Direction sign, zero offset and mechanical travel are configurable in firmware; identity calibration is only a starting point.

### 10.2 ESP32 firmware (`actual_application/motor_control/`)

`motor_control.ino` reads a newline-terminated CSV line with six signed floats, applies the configured sign/offset and soft limits, then commands five AK V3 actuators and one MG996R. It replies `OK,<six applied values>` followed by `FB,<six values>` (measured CAN positions where available, gripper target otherwise), or `ERR:<reason>` for a malformed command or actuator fault. A watchdog holds and re-sends the last pose at 20 Hz after 500 ms of serial silence; a physical e-stop remains necessary for a hard stop.

`MotorConfig.h` holds CAN IDs 1..5 at 1 Mbit/s, TWAI TX/RX GPIO 5/4, MG996R PWM GPIO 13, 50 Hz PWM with 500..2500 µs endpoints, joint limits from `core/robot_contract.py`, and per-channel sign/offset calibration. `AKMotorCAN.h/.cpp` implements native CubeMars servo mode: extended arbitration id `(packet_id << 8) | motor_id`, `SET_POS_SPD` packet 6 with degrees × 10⁴ and speed/acceleration divided by 10, plus `0x29` status decoding at 0.1° per LSB. The `0x2C` handshake and `0x09` bootloader frames are excluded from position feedback.

The AK drivers must be put into servo mode and have CAN status enabled with CubeMarsTool. Bench calibration must verify CAN IDs, direction, zero, travel, current limits, PWM endpoints, supplies, and common grounding before the arm is attached.

### 10.3 Simulation bridge (`core/simulation_bridge.py`)

- `normalize_pose(...)`: validates the six pose keys against `JOINT_LIMITS` and normalizes gripper closure.
- `publish_message(...)`: atomically replaces the bridge JSON with a versioned event containing `event_type`, `timestamp_unix`, `pose_deg`, and source metadata. Pick & place events also carry their sequence and scene data.
- `publish_pose(...)`: publishes the latest GUI pose as a `pose` event. The bridge is a latest-value mailbox; MATLAB does not replay a backlog.
- `publish_stop(...)`: publishes a `stop` event so Simulink can end the current live run. Pick & place's `sequence_stopped` event has the same stop effect.

`sim_dume.m` waits with Simulink time stationary while a live pose is unchanged. A changed pose starts a 10 ms quintic sampled every 2 ms; a newer pose replaces the target from the current kinematics. After the move settles, the S-function waits for the next angle change. The Simulink-PS converters derive derivatives with a 1 ms filter for the constrained joints. Simulation time, signal, state, and operating-point logging are disabled.

For Pick & place, the GUI sends the complete ordered ten-waypoint plan with
every bridge event. The root `sim_dume.m` follows that plan on a five-second
wall-clock schedule: 0.4 seconds of movement and 0.1 seconds of hold per
waypoint. It interpolates the world-space ball centers supplied by the plan;
the root follower does not use a CAD palm sensor or attach the ball to the arm.
The local runner under `MatlabSim/pick_place_Matlab/` has separate attached-ball
kinematics.

```mermaid
flowchart LR
    R[robot_state.json] --> S[Load + validate + normalize gripper]
    S --> T[Motor controller]
    T --> U[ESP32 parse + calibrate + soft-limit]
    U --> V[CubeMars CAN x5 + MG996R PWM]
    A[Dum-E GUI] -->|pose latest value| B[Atomic simulation bridge]
    A -->|Stop| B
    C[Pick & place] -->|ordered sequence events| B
    B --> D{MATLAB S-function}
    D -->|changed pose| E[10 ms quintic, sampled every 2 ms]
    E --> F[Simscape pose converters]
    F --> G[Robot mechanism]
    D -->|waiting for next pose| H[Simulation time paused]
    D -->|stop event| I[Stop Simulation block]
```

## 11. GUI / adapter algorithms (summary)

The GUI files mostly orchestrate rendering and user interaction, but they include a few algorithmic helpers:

- `gui/view_limits.py`: origin-centered 3D bounds, fixed 300 mm grid ticks, aspect-preserving limits, zoom-within-bounds behavior.
- `gui/pose.py`: resolves target XYZ by calling IK, then verifies with FK error (`verify_fk_ik`/FK distance) before accepting a pose.
- `gui/animation.py`: timer-driven frame stepping over precomputed frame sequences.
- `gui/view.py` / `gui/widgets.py`: view fitting/zoom application and structured input/output widgets.
- `dume_compat.py`: compatibility facade preserving legacy `Dum-E.py` API names over `movements.robot_arm` functions/classes.

`Dum-E.py` and the GUIs use the same FK/IK/interpolation/sequence logic from the shared modules, which keeps the manual, keyboard, and pick-place modes consistent.

## 12. Verification and tool-agent workflows

### 12.1 Automated tests (algorithm checks)

- `tests/test_robot_arm.py`: FK/IK round trips, reachability, limits, interpolation, gripper geometry/clearance behavior.
- `tests/test_resolver.py`: parser/resolver/state behavior, bare 2/3-number coordinate IK, labeled `x/y/z`, down-first/auto wrist selection, and command resolution rules.
- `tests/test_mind_tools.py`: tool allow-list, argument validation, joint limits, reach/IK round trips and single-motion commands.
- `tests/test_agent.py`: Ollama tool loop with a fake client; step cap, read-only calls, one-motion guard and error fallback.
- `tests/test_dume_runtime.py`: runtime/command handling behavior around the Dum-E app/mind integration.
- `tests/pick_place/*`: zone/geometry validation, sequence generation, controller/frame behavior.
- `tests/test_keyboard_control.py`: key-jog integration/clamping/writes.
- `tests/test_motor_controller.py`: degree mapping, channel map, validation, and echo behavior.
- `tests/test_view_limits.py`: view bound/grid/zoom math.
- `tests/test_simulation_bridge.py`: atomic stop-event publishing for the live MATLAB follower.
- `MatlabSim/tests/test_sim_dume_live_pose_tracker.m`: newest-pose replacement, stale timestamps, retarget continuity, and settle behavior.

### 12.2 Tool-agent workflow (`mind/`)

See `mind/README.md` for the plain-language overview of the same flow.

- `agent_system_prompt.txt`: the model's role, safety rules, frame conventions and one-motion contract.
- `ollama_client.py`: starts Ollama if needed, verifies `qwen3:8b`, and provides the shared chat wrapper.
- `tools.py`: allow-listed handlers and JSON schemas; every number is validated before deterministic code runs.
- `agent.py`: six-step loop, structured tool results and one-motion-per-request guard.
- `models/qwen3_8b.py`: standalone chatbot CLI using the same client.
- `old_plan/`: archived Qwen3-0.6B classifier pipeline. Historical only; never imported at runtime.

```mermaid
flowchart TD
    A[Parser abstention] --> B[ready_client\nstart Ollama + check qwen3:8b]
    B --> C[Chat with tool schemas]
    C --> D{Tool calls?}
    D -->|no| E[Text reply\nno motion]
    D -->|yes| F[tools.execute\nallow-list + validation]
    F --> G{Read-only tool?}
    G -->|yes| H[Append JSON result]
    G -->|no| I{First motion?}
    I -->|yes| J[resolve_command\nfull validated pose]
    I -->|no| K[Error: one motion per request]
    H --> C
    J --> C
    K --> C
```

## 13. Practical invariants (for future changes)

- Keep **degrees in public APIs**, radians internal to math.
- Keep **grip-point targeting** consistent across FK/IK/pick-place.
- Preserve **gripper closure semantics** (`0=open, 1=closed`) and legacy-percent normalization.
- Treat **reachability** and **joint limits** as separate checks.
- Preserve `joint3` mode meanings: numeric (relative wrist), `"down"` (world-vertical tool), `"auto"` (search).
- Preserve `joint4` as tool roll around tool axis; zero-roll reference is arm-plane based.
- Keep state writes atomic and schema-compatible (`base,joint1,joint2,joint3,gripper_roll,gripper`).
- When changing pick/place logic, validate both `"auto"` and `"down"` annuli and the world-roll behavior.

