# DUM-E direct-joint hand following

`hand_following/` turns palm pose from a webcam into the six values in DUM-E's
shared pose contract. It uses the MediaPipe Tasks hand landmarker and maps hand
position and wrist orientation **directly to joint angles** (no Cartesian target
and no inverse kinematics). The main `Dum-E.py` GUI exposes this as a Hand
following page with an embedded preview and simulation-only bridge publishing.
The standalone CLI can write smoothed poses at 20 Hz to `robot_state.json` so
`motor_controller.py` can stream them to the ESP32.

One hand controls the whole arm. Screen position sets `base` and `joint1`
absolutely; wrist bend and wrist roll offset `joint2` and `gripper_roll` from a
neutral hand captured at startup; `joint3` is recomputed every frame to keep the
wrist stem pointing straight down; pinch drives gripper closure. If the active
hand changes or is lost long enough, the controller automatically rebaselines
the wrist/pinch reference against the new hand, so there is no jump in wrist
offsets.

## What this feature does

This is a **continuous controller**, not a gesture launcher. While the program
is running:

- one visible hand is measured every camera frame;
- screen position maps directly to `base` and `joint1`;
- palm-normal bend and roll offset `joint2` and `gripper_roll` relative to a
  neutral hand, and `joint3` follows the stem-down constraint;
- pinch drives normalized gripper closure;
- smoothing and elapsed-time rate limits make the motion gradual;
- the resulting six joint values are clamped to `core/robot_contract.py`
  `JOINT_LIMITS` and smoothed before output.

The desktop GUI's Hand following page updates the shared 3D view at up to 60 Hz
and sends changed poses to `simulation_bridge.json` through a background
latest-pose writer. It does not write either robot state file. Preview resizing
and PNG encoding are limited to 10 Hz. The standalone CLI retains the state-file
output described below, including the mirrored `mind/robot_state.json` file.

You do not need to hold a pose still to issue a command. Moving your palm
left/right, up/down, bending and rolling your wrist, and pinching your thumb and
index finger move the arm continuously.

---

## Control map

| Hand measurement | Where it comes from | Robot output | Behaviour |
|---|---|---|---|
| Palm centre left/right | Mean of wrist and four MCP points in the mirrored display | `base` | **Absolute** across the frame: display left → `--base-min` (default `180°`), display right → `--base-max` (default `-180°`) |
| Palm up/down | Same palm centre, image `y` | `joint1` | **Absolute** across the frame: display top → `--joint1-min` (default `180°`), display bottom → `--joint1-max` (default `0°`) |
| Wrist bend up/down | Tilt of the 3D palm normal about the image X axis | `joint2` | Offset from the neutral `joint2` angle, scaled by `--joint2-gain` |
| Wrist roll left/right | Rotation of the palm normal about the forearm axis | `gripper_roll` | Offset from the neutral `gripper_roll` angle, scaled by `--roll-gain` |
| — | Derived from `joint1` and `joint2` | `joint3` | Always stem down: `joint3 = -90 - joint1 - joint2`, clamped to `[-120°, 120°]` |
| Thumb–index pinch | Thumb-tip/index-tip distance divided by hand size | `gripper` | Pinched = 1 (closed), neutral pinch = captured gripper value, wider = toward 0 (open) |

All six outputs are clamped to the shared limits in `core/robot_contract.py`;
`gripper` is normalized closure `0..1` (0 = fully open, 1 = closed). There is
no IK solve and no unreachable-target hold: every frame produces valid joint
angles directly.

Because `base` and `joint1` are absolute, the arm starts moving toward the
mapped angles on the very first frame after calibration — even with a neutral
hand. Always check with `--dry-run` first.

### Calibration reference

At startup the controller:

1. reads the current pose from `robot_state.json` (falling back to
   `mind/robot_state.json`, then built-in defaults),
2. asks you to hold one hand relaxed in front of the camera for three seconds,
3. records the neutral palm centre, 2D and 3D apparent hand sizes, 3D palm
   normal, forearm axis, and pinch ratio,
4. uses the arm pose from step 1 as the `joint2`, `gripper_roll` and `gripper`
   baseline.

The neutral hand is the zero point for wrist bend, wrist roll and pinch only.
`base` and `joint1` do **not** use the neutral hand: they depend only on where
your palm is in the frame.

### Stem-down `joint3`

`joint3` implements the same world-frame orientation condition as the
`joint3="down"` IK mode in `movements/robot_arm.py`
(`STEM_DOWN_ANGLE_DEG = -90°`):

```
joint1 + joint2 + joint3 == -90°
```

so the L3 stem plus gripper grip depth points straight down in the world frame.
It is computed algebraically every frame after `joint2` and clamped to
`JOINT_LIMITS["joint3"]` (`-120°..120°`). At extreme `joint1`/`joint2`
combinations the clamp prevents an exact vertical stem; this is intentional so
the joint never exceeds its mechanical travel.

### Display coordinates and mirroring

Hand position is measured in the **display** frame. With the default mirrored
preview, `view_x = 1 - palm_x`, `view_y = palm_y` (`0` = top, `1` = bottom), so
moving your hand right on screen decreases `base` and moving it up increases
`joint1`. `--no-mirror` uses `view_x = palm_x` and flips the left/right
direction. The four range flags (`--base-min`, `--base-max`, `--joint1-min`,
`--joint1-max`) are all CLI-tunable.

For example, `--base-min 180 --base-max 0` limits `base` to a front-facing
180° arc where a centred hand commands `base = 90°` instead of `0°`. The
defaults use the full joint ranges (`180° → -180°` and `180° → 0°`).

### Hand selection behavior

- **One hand visible:** that hand is the controller.
- **Two hands visible:** the hand with the higher MediaPipe handedness confidence is used.
- **Another hand becomes dominant:** the new hand becomes the neutral wrist/pinch reference, and the arm's current pose becomes the new baseline.
- **Hand briefly lost:** tracking continues through the `--hand-loss-grace` window.
- **Hand lost longer than the grace period:** all joints hold their last values.
- **Hand returns after a hold:** it is treated as a new neutral hand and the current arm pose is rebaselined again.
- **Pause (`space`):** holds the arm; pressing `space` again resumes and rebaselines against the next visible hand.
- **External pose change:** if the GUI, keyboard or another controller writes `robot_state.json`, hand following pauses automatically so the two writers do not fight. Press `space` to resume.

Handedness is not used to decide which joint moves.

### Preview overlay

The preview always draws MediaPipe landmarks plus the segments that drive the robot. Labels are drawn after the mirror flip so they stay readable. The HUD shows hand/status, the six joint values and the direct-joint mode.

| Label | Color | Meaning |
|---|---|---|
| `BASE` | cyan | Palm centre → absolute `base` |
| `J1` | green | Palm vertical position → absolute `joint1` |
| `J2` | orange | Wrist → middle MCP → palm normal pitch → `joint2` |
| `ROLL` | magenta | Knuckle line → palm roll → `gripper_roll` |
| `GRIP` | yellow | Thumb–index line → `gripper` |

Use `--no-landmarks` to hide all overlays. Use `--no-mirror` if you do not want the preview flipped; note that the position mapping follows the display frame.

---

## Install

From the repository root, using the project virtual environment:

```powershell
.venv\Scripts\python.exe -m pip install -r hand_following/requirements.txt
```

Or manually:

```powershell
.venv\Scripts\python.exe -m pip install opencv-python mediapipe
```

`numpy` is already required by the rest of the project. OpenCV and MediaPipe are
imported lazily in `hand_following/camera.py`, so the mapping helpers and tests
still import without a camera.

On first run the MediaPipe Tasks hand landmarker model is downloaded
automatically to `hand_following/hand_landmarker.task` and cached for later
runs. This needs an internet connection once. Use `--model PATH` to point at a
model you downloaded yourself. The model URL is:

```
https://storage.googleapis.com/mediapipe-models/hand_landmarker/hand_landmarker/float16/1/hand_landmarker.task
```

---

## Quick start

From the repository root, in four commands:

```powershell
# 1. Install dependencies (once)
.venv\Scripts\python.exe -m pip install -r hand_following/requirements.txt

# 2. Safe preview: prints angles, writes no state, touches no hardware
.venv\Scripts\python.exe hand_following/hand_recognition.py --dry-run

# 3. Live hand control: writes robot_state.json and mind/robot_state.json
.venv\Scripts\python.exe -m hand_following

# 4. In a second terminal, stream the pose to the ESP32
.venv\Scripts\python.exe motor_controller.py --port COM3 --poll 0.03
```

During calibration, hold one hand relaxed in front of the camera. During control, press `q`
in the camera window to stop, or `space` to pause/resume. Steps 2 and 4 can be skipped while you are only checking the
state files; step 4 is required only when you want the physical arm to move.

### Use the Hand following page in Dum-E

Install the same requirements, run `python Dum-E.py`, select **Hand following**,
and press **Start**. Keep a relaxed hand visible through the three-second
calibration. The embedded preview and Dum-E's shared 3D arm view then follow the
hand, and changed poses go to `simulation_bridge.json` for the root
`sim_dume.m` runner. **Pause** holds the current pose; **Resume** rebaselines
against the next visible hand; **Stop** releases the camera. This page does not
write the robot state files or command motor hardware.

---

## Run

### 1. Dry run (recommended first)

Prints the six angles at 20 Hz without writing any state file or touching the motor bridge:

```powershell
.venv\Scripts\python.exe hand_following/hand_recognition.py --dry-run
```

A camera window shows the mirrored preview, tracking status, and current pose. Press `q` in
that window to stop.

### 2. Live state-file control

```powershell
.venv\Scripts\python.exe -m hand_following
```

This writes atomically to both:

- `robot_state.json` (repo root)
- `mind/robot_state.json`

`motor_controller.py` watches the root file, so start it in another terminal:

```powershell
.venv\Scripts\python.exe motor_controller.py --port COM3 --poll 0.03
```

The `--poll 0.03` matters: the default `0.1` would miss most 50 ms pose updates and look
jerky.

### 3. Typical workflow

1. Run `--dry-run` and confirm the numbers respond in the direction you expect (adjust `--base-min`/`--base-max`, `--joint1-min`/`--joint1-max`, or `--joint2-gain`/`--roll-gain` if needed).
2. Run live control **without** the ESP32 connected and watch the state files change.
3. Connect the ESP32, keep clear of the arm, and run `motor_controller.py` with a low speed first.
4. Increase gains only after you trust the mapping.

---

## Timing for smooth motion

| Stage | Setting | Default |
|---|---|---|
| Camera sampling | webcam frame rate | ~30 FPS / 33 ms |
| Angle smoothing | EMA alpha | `0.25` |
| Deadband | ignore changes below this size | `2.0` degrees; `0.01` for the normalized gripper |
| Pose writes | `--poll` | `0.05` s = 20 Hz |
| Motor file polling | `motor_controller.py --poll` | `0.03` s |
| Hand-loss grace | `--hand-loss-grace` | `0.3` s |
| Calibration | `--calibration-seconds` | `3.0` s |

### Rate limits

Rate limits are applied with the **elapsed time between frames** (capped at 0.25 s),
so they stay accurate whether the camera runs at 20 or 30 FPS.

| Output | Max speed |
|---|---|
| `base` | 90°/s |
| `joint1` | 60°/s |
| `joint2` | 90°/s |
| `joint3` | 90°/s |
| `gripper_roll` | 120°/s |
| `gripper` | 1.0/s (full closure range per second) |

The controller applies a deadband, then EMA smoothing, then the rate limit on every frame,
and gates state writes with `PoseRateLimiter` at `--poll`. If the arm feels laggy, raise
`--ema`; if it feels jittery, lower `--ema` or raise `--deadband`.

### Tuning guide

| What you notice | Try this |
|---|---|
| Hand right/left maps to unexpected `base` angles | Swap `--base-min` and `--base-max`, or narrow them to a front arc such as `180 0` |
| `base` sweeps too far for your workspace | Narrow `--base-min`/`--base-max` |
| `joint1` goes too high or too low | Narrow `--joint1-min`/`--joint1-max` |
| Vertical direction feels reversed | Swap `--joint1-min` and `--joint1-max` |
| Wrist bend is reversed or too sensitive | Negate or lower `--joint2-gain` |
| Wrist roll is reversed or too sensitive | Negate or lower `--roll-gain` |
| Gripper closes too early or too late | Adjust `--pinch-closed-ratio`, then recalibrate |
| Arm jitters | Lower `--ema`, raise `--deadband`, or improve lighting |
| Arm feels laggy | Raise `--ema` |
| Left/right feels mirrored | Try `--no-mirror` (this also flips `view_x` in the mapping) |
| Tracking drops out often | Lower `--min-detection-confidence` and `--min-tracking-confidence`, or raise `--hand-loss-grace` |

Change one setting at a time and test with `--dry-run` before using live hardware.

### Hand loss and hand swaps

- If the active hand disappears for less than 0.3 s, tracking continues.
- If it stays gone longer, the arm enters **hold**: all joints stop updating.
- If a different hand becomes the most confident detection, that hand becomes neutral and
  the arm's current pose becomes the new baseline.
- The same auto-recalibration happens when a hand reappears after a hold, or when you resume with `space`.

This keeps the wrist offsets and gripper continuous when you switch hands; `base` and
`joint1` still track the new hand's screen position.

---

## Advanced: how the pose is computed

### 1. Raw hand measurements

MediaPipe gives 21 normalized landmarks per hand. `features.py` computes:

- `palm_x`, `palm_y`: mean of the wrist, index MCP, middle MCP, ring MCP, and pinky MCP.
- `size`, `size3d`: 2D and 3D wrist → middle-MCP distance.
- `normal`: 3D palm normal from the knuckle line crossed with the wrist → middle-MCP vector.
- `axis`: approximate forearm axis, wrist → middle MCP.
- `pinch`: thumb-tip/index-tip distance divided by `size`.

All values are stored at calibration as the neutral reference. The arm pose at that moment
is the `baseline` for `joint2`, `gripper_roll` and `gripper`.

### 2. Absolute screen position to `base` and `joint1`

1. Convert palm position to display coordinates: `view_x = 1 - palm_x` when mirrored,
   otherwise `palm_x`; `view_y = palm_y`.
2. `base = clamp(base_min + view_x * (base_max - base_min), -180, 180)`
3. `joint1 = clamp(joint1_min + view_y * (joint1_max - joint1_min), 0, 180)`

With the defaults (`180 → -180` and `180 → 0`), moving your hand right decreases
`base` and moving it up increases `joint1`. The neutral hand has no effect on these
two angles.

### 3. Wrist bend and roll offsets

- **Bend (`joint2`)**: signed angle of the palm normal relative to neutral, measured about
  the image X axis, multiplied by `--joint2-gain`, added to the baseline `joint2`.
- **Roll (`gripper_roll`)**: signed rotation of the palm normal about the forearm axis
  relative to neutral, multiplied by `--roll-gain`, added to the baseline `gripper_roll`.

Both are offsets from neutral, so a level relaxed hand keeps the captured baseline.
Negative gains invert the direction.

### 4. Stem-down `joint3`

`joint3 = clamp(-90 - joint1 - joint2, -120, 120)`, recomputed every frame after
`joint2`. This enforces `joint1 + joint2 + joint3 == -90°` whenever the clamp is
not active, matching the `joint3="down"` condition in `movements/robot_arm.py`
without running an IK solver.

### 5. Gripper and smoothing

- Pinch distance between the calibrated closed ratio (`--pinch-closed-ratio`) and neutral
  ratio maps from fully closed (1.0) to the captured baseline gripper closure; opening wider
  than neutral moves toward fully open (0.0).
- Smoothing is wrap-aware for `base` and `gripper_roll`, linear for the other joints.
- The gripper uses a `0.01` deadband because its range is 0..1; the joint angles keep the
  degree-sized `--deadband` value.
- Every update is deadbanded, EMA-smoothed, rate-limited over real elapsed time, and clamped
  to joint limits before it reaches `robot_state.json`.

---

## Command-line options

| Flag | Purpose |
|---|---|
| `--camera N` | Webcam index (default `0`) |
| `--model PATH` | MediaPipe hand model (default `hand_following/hand_landmarker.task`, auto-downloaded) |
| `--state PATH` | Primary state file (default root `robot_state.json`) |
| `--poll SECONDS` | Pose write interval (default `0.05`) |
| `--ema ALPHA` | Smoothing factor (default `0.25`) |
| `--deadband VALUE` | Minimum change to act on (default `2.0`) |
| `--hand-loss-grace SECONDS` | Drop tolerance before holding (default `0.3`) |
| `--calibration-seconds SECONDS` | Neutral wrist/pinch calibration duration (default `3.0`) |
| `--base-min DEG`, `--base-max DEG` | `base` at display left / right (default `180`, `-180`) |
| `--joint1-min DEG`, `--joint1-max DEG` | `joint1` at display top / bottom (default `180`, `0`) |
| `--joint2-gain` | Signed wrist-bend multiplier (default `-1.0`, reversing the prior bend response) |
| `--roll-gain` | Signed wrist-roll multiplier (default `1.0`) |
| `--pinch-closed-ratio` | Normalized pinch distance treated as fully closed (default `0.08`) |
| `--min-detection-confidence`, `--min-tracking-confidence` | MediaPipe thresholds (default `0.6`) |
| `--no-mirror` | Do not flip the camera preview horizontally (also flips `view_x` in the mapping) |
| `--no-landmarks` | Hide landmarks, control segments, and labels (on by default) |
| `--show-landmarks` | Accepted for compatibility; landmarks are already on by default |
| `--dry-run` | Print angles instead of writing state files |

---

## Files

| File | Purpose |
|---|---|
| `hand_following/features.py` | Landmark measurements, neutral averaging, angle helpers |
| `hand_following/mapping.py` | Direct screen-to-joint mapper, wrist offsets, stem-down `joint3`, pinch |
| `hand_following/controller.py` | Calibration state machine, hand tracking, time-based smoothing, state writes |
| `hand_following/camera.py` | Lazy OpenCV/MediaPipe capture, model cache, preview overlay and HUD |
| `hand_following/gui_worker.py` | Background camera capture worker used by the embedded Dum-E page; it never calls Tk |
| `hand_following/hand_recognition.py` | CLI entry point (`python hand_following/hand_recognition.py`) and convenience re-exports |
| `hand_following/__main__.py` | Entry point for `python -m hand_following` |
| `hand_following/test_hand_recognition.py` | Camera-free unit tests for mapping, smoothing and state arbitration |
| `hand_following/requirements.txt` | OpenCV and MediaPipe dependencies |
| `hand_following/hand_landmarker.task` | Auto-downloaded MediaPipe model cache (gitignored) |
| `hand_following/README.md` | This document |
| `movements/robot_arm.py` | `STEM_DOWN_ANGLE_DEG` constant (FK/IK used elsewhere in the project) |
| `core/robot_contract.py`, `core/state_io.py` | Shared joint limits and atomic state writes |
| `robot_state.json` | Root state file watched by `motor_controller.py` |
| `mind/robot_state.json` | Mirrored state used by the GUI and the language brain (`mind/README.md`) |

---

## Testing

Run the camera-free tests from the repository root:

```powershell
.venv\Scripts\python.exe hand_following/test_hand_recognition.py
```

They cover angle helpers, feature extraction, neutral wrist/pinch calibration,
absolute `base`/`joint1` spans and mirroring, stem-down `joint3` and clamping,
neutral-anchored wrist offsets and gain signs, pinch mapping, elapsed-time rate
limiting, missing-hand hold behaviour, hand-swap rebaselining, pause and
external-state arbitration, and state validation. No webcam or MediaPipe
installation is needed for these tests.

---

## Safety and limitations

### Before live hardware

1. Run `--dry-run` and confirm the printed joints move in the direction you expect.
2. Park the arm in a safe mid-range pose and start with narrow `--base-min`/`--base-max` and `--joint1-min`/`--joint1-max` if needed.
3. Clear the workspace around the arm and keep your hands away from its travel volume.
4. Run live control with the ESP32 disconnected and watch both state files change.
5. Start `motor_controller.py` with a low speed and one hand clearly visible.
6. Keep the camera window focused so you can press `q` immediately.
7. Be ready to stop `motor_controller.py` separately if the arm moves unexpectedly.

### Limitations

- The preview and the printed angles are the fastest way to verify behavior before motion.
- Because `base` and `joint1` are absolute, control starts by moving the arm toward the mapped angles on the first frame; rate limits make this gradual but not instant-free.
- The controller respects joint limits and rate limits, but it does **not** know about obstacles or mechanical calibration. Hardware calibration is still required.
- `joint3` is clamped to `[-120°, 120°]`, so the stem cannot stay exactly vertical at every `joint1`/`joint2` combination.
- Palm bend and roll come from MediaPipe's 3D landmarks, which are relative and can be noisy. Good lighting and keeping one hand clearly visible help a lot.
- Any editor or GUI holding `robot_state.json` open can briefly block writes; the shared writer retries and falls back to a direct write before failing, and the controller then pauses on the next frame if another process changed the pose.

## Troubleshooting

| Symptom | Fix |
|---|---|
| `OpenCV and MediaPipe are required` | Install `hand_following/requirements.txt` |
| `Could not download the hand model` | Check the internet connection, or pass `--model PATH` to a local `hand_landmarker.task` |
| Model download is impossible offline | Copy a valid `hand_landmarker.task` into `hand_following/`; it is gitignored and cached |
| `Could not open camera index 0` | Try `--camera 1` or another index |
| No hand detected | Improve lighting, keep one hand in frame, restart to recalibrate |
| Landmarks or labels are missing | Make sure `--no-landmarks` was not passed |
| Controls feel reversed left/right | Swap `--base-min` and `--base-max`, or try `--no-mirror` |
| `joint1` moves the wrong way vertically | Swap `--joint1-min` and `--joint1-max` |
| Arm sweeps too far on first frame | Narrow `--base-min`/`--base-max` and `--joint1-min`/`--joint1-max`, and start from a mid-range pose |
| Wrist jitters | Lower `--ema`, raise `--deadband`, or improve lighting |
| Arm feels laggy | Raise `--ema` |
| Hand swapping causes frequent recalibration | Keep only one hand clearly in frame, or improve lighting so confidence is stable |
| Gripper never fully closes | Lower `--pinch-closed-ratio` or recalibrate with your fingers open |
| Gripper never reaches 1.0 | Recalibrate with fingers open wider than the neutral pinch |
| Motor motion still jerky | Confirm `motor_controller.py --poll 0.03` is running |
| `Could not update robot_state.json: file is locked` | Close the JSON file in any editor/GUI; the controller retries briefly before failing |
| State files do not change | Check that `--dry-run` was not used, that the controller is not paused, and that the pose is actually different from the held value |
