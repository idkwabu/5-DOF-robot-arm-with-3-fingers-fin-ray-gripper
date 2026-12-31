# DUM-E

A 5-DOF robot arm with a 3-finger gripper, driven by natural-language commands. The
brain is a **hybrid**: a deterministic parser handles known commands instantly, and an
Ollama `qwen3:8b` **tool-using agent** handles everything else by calling validated
tools that wrap the arm's real kinematics and state code.

DUM-E parses plain English ("tilt the arm up", "turn all the way left", "go to
300 400 150", "put the gripper at x=500, y=0, z=200"), resolves it, and writes a
full pose to `mind/robot_command.json` for whatever consumes it. Bare coordinate
commands are solved locally by FK/IK; only ambiguous requests need the model. The
model never invents angles: it emits tool arguments, and deterministic code validates
joint limits, reachability and inverse kinematics before anything is written. No GPU
is required for the parser or local coordinate IK; the agent runs on whatever hardware
Ollama uses.

---

## Table of contents

- [Run the project](#run-the-project)
- [Status and limitations](#status-and-limitations)
- [Quickstart](#quickstart)
- [Architecture](#architecture)
- [The language pipeline](#the-language-pipeline)
- [Direction and angle reference](#direction-and-angle-reference)
- [Kinematics at a glance](#kinematics-at-a-glance)
- [Mathematics](#mathematics)
- [The tool agent](#the-tool-agent)
- [File formats](#file-formats)
- [Ball pick-and-place demo](#ball-pick-and-place-demo)
- [Verification](#verification)
- [Known issues](#known-issues)
- [Further documentation](#further-documentation)

---

## Run the project

### 1. Install the Python environment (Windows)

Install Python **3.13** first. From the repository root, double-click `setup.cmd`,
or run it in Command Prompt:

```bat
setup.cmd
```

The script creates `.venv`, installs the Python packages used by the GUI, hand
tracking, and motor serial interface, and downloads the Ollama `qwen3:8b` model if
Ollama is installed. If Ollama is missing, install it from
[ollama.com/download](https://ollama.com/download), then run `ollama pull qwen3:8b`.
MATLAB, Simulink, and Simscape are separate MathWorks installations and must be
installed manually.

### 2. Run the Dum-E GUI

From the repository root, run:

```bat
.venv\Scripts\python.exe Dum-E.py
```

The GUI can run its 3D preview and deterministic commands without MATLAB. Commands
that need the language model also require Ollama to be running; start Ollama and pull
`qwen3:8b` once as described above. Other launch commands are listed under
[Entry points](#entry-points).

### 3. Run the live MATLAB/Simulink simulation

Install MATLAB with **Simulink** and **Simscape Multibody**. Then:

1. Start MATLAB and set its Current Folder to this repository's root directory (the
   folder containing `sim_dume.m` and `Dum-E.py`).
2. Make sure the Python setup above has completed, so `.venv\Scripts\python.exe`
   exists in the repository root.
3. In the MATLAB Command Window, enter:

   ```matlab
   sim_dume
   ```

`sim_dume` opens the generated Simscape model and launches `Dum-E.py` for you. Once
the GUI is open, use its controls as usual; the simulation follows pose updates from
`simulation_bridge.json`. Keep MATLAB and the GUI open while using the live
simulation. To stop, use the GUI's Stop control or stop the simulation in Simulink.

If you want to open the GUI yourself, run `Dum-E.py` first and then enter
`sim_dume(false)` in MATLAB. The `false` tells MATLAB not to launch a second GUI;
start the simulation after the GUI has published its first pose. MATLAB asset and
model details are in [MatlabSim/README.md](MatlabSim/README.md).

---

## Status and limitations

Read this section before assuming any of the above works on hardware.

| | Status |
|---|---|
| Natural-language parsing | Working; known commands and bare 2/3-number coordinates resolve locally with no model call |
| Joint resolution and validation | Working |
| Forward / inverse kinematics | Working in both the module-level API and the `RobotArm` facade |
| Tkinter GUIs | Working |
| Ollama tool agent | Working with `qwen3:8b`; requires Ollama running locally; slower than the parser |
| **Hardware / motors** | ESP32 + native CubeMars CAN controls five AK V3 actuators; an MG996R handles the gripper. Bench calibration is required. |
| **"Fin-ray" gripper** | **Kinematic only.** Three rigid *curled* fingers (a circular arc of fixed curvature — no joint along a finger). No tendons, no underactuation, no compliant elements. The opening swings the whole finger and is animated, but never changes the reach. |
| Hand / gesture recognition | Working. The main `Dum-E.py` GUI has a Hand following page with an embedded webcam preview that maps palm pose directly to joints and publishes MATLAB simulation poses. The standalone `hand_following/` CLI can also write `robot_state.json` for hardware mirroring. |
| Keyboard control | Working on Windows. `keyboard_control/keyboard_control.py` jogs the six state values with held keys. |

The repository name says "fin-ray" because that is the intended end state. What exists
today is a rigid three-finger gripper whose fingers are curled talons (see the grip
geometry in `movements/robot_arm.py` and `movements/README.md`), not a compliant fin-ray
or a straight-finger cone. Nothing in the code contradicts that.

The language layer and GUI modes that mirror to motors write pose values to
`robot_state.json`. The Hand following page is simulation-only and publishes changed
poses to `simulation_bridge.json`. `motor_controller.py` streams the motor state file
to an ESP32 running `actual_application/motor_control/motor_control.ino`.
The MATLAB live follower consumes the newest bridge pose, moves for 10 ms with 2 ms
solver samples, then waits with Simulink time stationary for the next changed pose.
It does not queue intermediate GUI poses or save simulation time/state logs.
The five AK V3 actuators receive the same signed joint degrees that the simulator uses.
Only the gripper changes units on the wire: normalized closure `0..1` becomes MG996R
degrees `0..180` (`0` open, `180` closed).

### Running the motor controller

| State key | Joint | Actuator | Bus / default ID | Wire value |
|---|---|---|---|---|
| `base` | base yaw | AK45-36 V3 | CubeMars CAN 1 | degrees, `-180..180` |
| `joint1` | shoulder | AK60-39 V3 | CubeMars CAN 2 | degrees, `0..180` |
| `joint2` | elbow | AK45-36 V3 (second unit) | CubeMars CAN 3 | degrees, `-150..150` |
| `joint3` | wrist pitch | AK45-10 V3 | CubeMars CAN 4 | degrees, `-120..120` |
| `gripper_roll` | wrist roll | AK-10 V3 | CubeMars CAN 5 | degrees, `-180..180` |
| `gripper` | gripper | MG996R | ESP32 PWM GPIO 13 | MG996R degrees, `0..180` |

The CAN defaults are 11-bit IDs at **1 Mbit/s**. The ESP32 classic TWAI defaults are
`TX = GPIO 5`, `RX = GPIO 4`, with a 3.3 V transceiver such as the SN65HVD230. Drive the
MG996R signal through a level shifter on GPIO 13. Power the actuators and gripper from
their own supplies, tie all supply grounds to the ESP32 ground, and keep clear of the arm
during first power-up. All pins, IDs, direction signs, zero offsets, travel limits and
PWM endpoints are collected in `actual_application/motor_control/MotorConfig.h`.

The AK drivers must be switched to **native CubeMars servo mode** and the CAN status
rate enabled with CubeMarsTool before the bridge will see position feedback. The
native CAN codec lives in `AKMotorCAN.h/.cpp`; it sends packet `6` (`SET_POS_SPD`) with
`degrees × 10⁴`, speed/10, and acceleration/10, and decodes `0x29` feedback at
0.1° per LSB. The `0x2C` handshake and `0x09` bootloader frames are ignored.

Install the ESP32 core, the PWM servo library, and `pyserial`, then compile and upload
from the project root (replace `COM3` with the board's port):

```bash
arduino-cli core update-index
arduino-cli core install esp32:esp32
arduino-cli lib install ESP32Servo
arduino-cli compile --fqbn esp32:esp32:esp32 actual_application/motor_control
arduino-cli upload -p COM3 --fqbn esp32:esp32:esp32 actual_application/motor_control

pip install pyserial
python motor_controller.py --port COM3
```

The sketch reads one newline-terminated comma-separated line at 115200 baud:

```text
base,joint1,joint2,joint3,gripper_roll,gripper
```

It replies `OK,<six values>` with the calibrated targets actually applied and an
additional `FB,<six values>` line containing measured CAN positions where available
(MG996R feedback is not available, so its target is echoed). Rejected commands return
`ERR:<reason>`. The host skips asynchronous `FB`/`WD` lines and verifies the `OK` echo
against what it sent.

`--state PATH` selects another JSON file, `--baud RATE` overrides 115200, and
`--poll SECONDS` changes the 0.1-second polling interval. Old state files may still use
`joint4` for roll or 0..100 opening percentages; both are normalized on read. Direction
signs and zero offsets default to identity, so calibrate them on the bench before
attaching linkages. If a command stops arriving, the firmware holds the last pose for
500 ms and then re-sends it at 20 Hz. This is not a torque-off safety device: use a
physical e-stop or disconnect motor power for a hard stop.

---

## Quickstart

Requires **Python 3.13** (developed against 3.13.15).

```bash
git clone https://github.com/idkwabu/5-DOF-robot-arm-with-3-fingers-fin-ray-gripper.git
cd 5-DOF-robot-arm-with-3-fingers-fin-ray-gripper
```

On Windows, run `setup.cmd` as described in [Run the project](#run-the-project).
For macOS/Linux, create and activate the environment, then install the Python
dependencies:

```bash
python -m venv .venv
source .venv/bin/activate
python -m pip install --upgrade pip
python -m pip install ollama matplotlib numpy opencv-python mediapipe pyserial
```

Install [Ollama](https://ollama.com), start the Ollama app or run `ollama serve`,
and pull the agent model once:

```bash
ollama pull qwen3:8b
```

The deterministic parser and coordinate IK work without Ollama. Ambiguous or
non-local commands need the model; if Ollama or `qwen3:8b` is missing, the arm is left
unchanged and the CLI/GUI reports the exact fix (`ollama serve` / `ollama pull qwen3:8b`).

### Entry points

| Command | What it is |
|---|---|
| `python Dum-E.py` | Main GUI: text box, live 3D preview, parser, Keyboard, Hand following and Pick & place modes |
| `python Dum-E-2finger.py` | Full Dum-E GUI with two symmetrical fingers; every mode, including Pick & place, uses that config |
| `python pick_place_demo/ball_pick_place_demo.py` | Standalone ball-pick demo window backed by the same shared controller as `Dum-E.py` |
| `python mind/mind.py` | The brain on its own, as a CLI. Useful for debugging the pipeline |
| `python gui/robot_arm_gui.py` | Kinematics sandbox: sliders, FK/IK, reach envelope |
| `python gui/robot_arm_2finger_gui.py` | Same kinematics sandbox with two symmetric fingers (same dimensions) |
| `python hand_following/hand_recognition.py` | Continuous direct-joint hand control from a webcam (`python -m hand_following` also works) |
| `python keyboard_control/keyboard_control.py` | Continuous keyboard jog control on Windows |
| `python keyboard_control/keyboard_gui.py` | Tkinter keyboard simulator with the same 3D renderer as `movements` |

`Dum-E.py`, `Dum-E-2finger.py` and `mind/mind.py` need Ollama with `qwen3:8b` to answer
anything the deterministic parser does not cover. `gui/robot_arm_gui.py` does not.

All Tkinter arm simulators (`Dum-E.py`, `gui/robot_arm_gui.py`,
`keyboard_control/keyboard_gui.py`, and the standalone pick-place demo) share the origin-centred view and zoom helpers in
`gui/view_limits.py`. Every view box is centred on `(0, 0, 0)`, so the arm origin is also the
centre of all three grid planes and their common intersection. Mouse-wheel or
`Zoom in`/`Zoom out`/`Fit view` controls keep that centre fixed. The grid uses a
fixed 300 mm world scale (`0, 300, 600, 900, …` and their negatives), so zooming
in shows fewer grid lines and zooming out reveals more; guide lengths snap to
the same 300 mm scale and numeric labels show real millimetre positions.

`Dum-E.py` also has a **Keyboard** mode. It uses `keyboard_control.py` as a library, so
the main GUI and `Dum-E-2finger.py` get the exact same key map, clamped jogging, state
writer, and Dry run behavior without a second window. Keys only move the arm while the
Dum-E window has focus and the keyboard loop is running.

The main GUI also has a **Pick & place** mode. It opens no second window: the 2D spawn
map lives in the side pane and the ten-pose animation uses the same shared 3D canvas
and the same `RobotConfig` as every other mode. `Dum-E-2finger.py` therefore runs the
identical pick-place logic with two symmetric fingers. The standalone demo is a thin
launcher over the same `pick_place_demo/pick_place_gui.py` controller, so the two entry points cannot
drift on map validation, roll choice, closure or state writes.
When the GUI publishes a Pick & place run to the root MATLAB follower, it sends
the full ten-waypoint plan on every bridge event. The Tkinter 3D preview uses
blitting (offscreen `FigureCanvasAgg.draw()` background capture with
`do_3d_projection()` and zorder-sorted artist redraws) so the animation stays
smooth without affecting other tabs. In `sim_dume.m`, the plan runs on
Simulink `simTime` (0.4 s per move and 0.1 s per hold) in the same clock domain
as the 2nd-order `Simulink-PS Converter` filters (`0.005 s` on open-chain arm
joints, `0.02 s` on `gripper_servo_pivot_joint` for closed-loop stability, and
`0.001 s` on the ball axes). During carry (`Lift` through `Open`),
`pickPlaceAttachedBallKinematics()` seats the ball in the gripper palm
(`-6.0 mm` tool-axis offset) using the arm trajectory evaluated `0.008 s`
earlier so the ball stays on the exact curved FK path with matching `10 ms`
total lag.

### No bundled model

Nothing is fine-tuned or merged into the repository. The agent talks to a local Ollama
server; the retired Qwen3-0.6B classifier pipeline (datasets, adapter, training,
merging and verification scripts) is archived unchanged under `mind/old_plan/` for
reference only. It is not imported at runtime.

Frozen PyInstaller builds are not supported: they cannot ship the Ollama model and the
old spec only packaged the CLI. Run from source.

### Running the tests

```bash
python tests/test_resolver.py
python tests/test_mind_tools.py
python tests/test_agent.py
python -m unittest discover -s tests -p "test_*.py"
```

---

## Architecture

Three subsystems. They share one angle contract and are otherwise independent.

```mermaid
flowchart TD
    U[User command] --> H[Dum-E.py GUI or mind/mind.py CLI]
    H --> P[Deterministic parser and local coordinate IK]
    P -->|recognized| R[Validated six-value pose]
    P -->|abstains| A[Ollama qwen3:8b agent]
    A --> T[Allow-listed tools with argument validation]
    T --> K[movements/robot_arm.py FK, IK and reach]
    K --> C[core/robot_contract.py joint limits]
    C --> R
    R --> F[Frontend-specific output]
    F -->|state-writing modes| S[robot_state.json and mind/robot_state.json]
    F -->|Hand following page| B[simulation_bridge.json]
    S --> M[motor controller or MATLAB state-file followers]
    B --> Q[sim_dume.m]
```

The parser is the fast path, including local FK/IK for bare coordinate commands.
`mind/agent.py` is imported lazily only when the parser abstains, so known commands
and valid coordinates never contact Ollama. While the agent works, CLI and GUI show
only `Thinking...`.

### Which file owns what

| File | Responsibility |
|---|---|
| `Dum-E.py` | Main GUI. Imports the parser, state files, kinematics, renderer, keyboard and hand-following controllers, pick-place controller and Tk widgets from the shared modules, re-exporting the legacy adapter API for launchers and tests. |
| `Dum-E-2finger.py` | Launches the main GUI with the same parser and kinematics, configured for two symmetrical fingers via `RobotConfig(gripper_fingers=2)`. |
| `dume_compat.py` | Shared legacy Dum-E config, kinematics and renderer adapters over `movements/robot_arm.py`; re-exported by `Dum-E.py` so older scripts keep working. |
| `core/state_utils.py` | Shared conversion between persisted six-value robot state and `JointAngles`, used by the GUI, keyboard simulator and pick-place controller. |
| `core/state_io.py` | Shared atomic JSON writer used by the state-file writers in the GUI, CLI, keyboard and hand-following controllers. |
| `core/robot_contract.py` | Shared joint-limit contract imported by the GUI, CLI brain, and kinematics module. |
| `mind/mind.py` | Parser, resolver, state files, CLI and the GUI-facing `ask_agent_command()` adapter. |
| `mind/__init__.py` | Makes `mind` a package so `mind.agent` and `mind.tools` can be imported alongside the parser. |
| `mind/agent.py` | Ollama tool-calling loop, step cap and one-motion-per-request guard. |
| `mind/tools.py` | Allow-listed tool handlers with argument validation; returns JSON and validated commands. |
| `mind/ollama_client.py` | Shared Ollama server bootstrap and chat wrapper. |
| `mind/agent_system_prompt.txt` | The agent's role, safety rules, reference frame and angle conventions. |
| `mind/models/qwen3_8b.py` | Standalone chatbot CLI using the shared Ollama client. |
| `mind/old_plan/` | Archived Qwen3-0.6B classifier pipeline. Historical only; never imported at runtime. |
| `tests/test_resolver.py` | Resolver regression suite. |
| `tests/test_mind_tools.py` | Tool-layer validation and IK/reach round-trip suite. |
| `tests/test_agent.py` | Agent-loop suite with a fake Ollama client. |
| `movements/robot_arm.py` | Forward/inverse kinematics, gripper, reach envelope. |
| `movements/pick_place.py` | Pure ten-waypoint sequence, frame interpolation and world-fixed roll policy. |
| `pick_place_demo/pick_place_gui.py` | Shared pick-place controller: 2D spawn map, 3D decorations, config-bound IK/FK and state writes. |
| `pick_place_demo/ball_pick_place_demo.py` | Thin standalone launcher for the shared pick-place controller. |
| `pick_place_demo/pick_place_calculations.md` | Derivations for the ten poses, both reach annuli, down-wrist limits and roll selection. |
| `gui/view_limits.py` | Shared origin-anchored zoom, fixed 300 mm world-grid and wall-clock pacing constants for every Tkinter arm simulator. |
| `gui/view.py` | Shared view-box transitions: base/zoomed limits, mouse-wheel zoom, fit and animation-limit sync. |
| `gui/animation.py` | Shared one-second, 60 FPS pose-animation scheduler and stop/finish state. |
| `gui/blit.py` | Cached-background renderer for live and animated 3D arm poses. |
| `gui/async_pose.py` | Background latest-pose writer for simulation bridge and pick-place state updates; supports ordered events and timed pose samples. |
| `gui/widgets.py` | Shared Tk widgets, aligned input/target grids, joint-value panels and lazy Tk/Matplotlib canvas setup used by the desktop apps. |
| `gui/pose.py` | Shared XYZ-panel solver that turns typed coordinates, J3 mode, roll and grip into IK inputs for both desktop apps. |
| `gui/robot_arm_gui.py` | Tkinter + Matplotlib control panel for the above. |
| `gui/robot_arm_2finger_gui.py` | Alternate kinematics GUI with two symmetric fingers; reuses the same arm model and dimensions. |
| `keyboard_control/keyboard_control.py` | Shared held-key jog controller and state-file writer. |
| `keyboard_control/keyboard_gui.py` | Tkinter keyboard simulator using the shared renderer and view helpers. |
| `keyboard_control/keyboard_gui_support.py` | Shared key bindings, held-key handling, run-state text, poll scheduling and pose-write gate. |

### Composition instead of duplication

`Dum-E.py` is now a thin host that composes the tested libraries: `mind/mind.py` owns the
parser, resolver, state files and CLI; `mind/agent.py` and `mind/tools.py` own the tool agent;
`movements/robot_arm.py` owns the kinematics,
animation interpolation and 3-D renderer; `movements/pick_place.py` owns the pure sequence;
`pick_place_demo/pick_place_gui.py` owns the shared pick-place controller; `keyboard_control/` owns continuous
jogging and its shared Tk glue; `gui/view_limits.py` owns the origin-anchored zoom and shared pacing constants;
`gui/view.py` owns the view-box transitions; `gui/animation.py` owns the timed frame
scheduler; `gui/blit.py` owns cached-background arm drawing; `gui/async_pose.py` owns
nonblocking pose publication; `gui/widgets.py` owns the Tk widgets, aligned input/target grids and Matplotlib
canvas setup; `gui/pose.py` owns the shared XYZ-panel IK call; `core/state_utils.py` owns both
directions of the six-key state mapping; `core/state_io.py` owns atomic JSON persistence; and
`dume_compat.py` owns the legacy adapters.

Thin adapters live in `dume_compat.py` and are re-exported by `Dum-E.py` only where the old
single-file API differs from the shared modules (for example the legacy `finger_count` config
names and the renderer's historical `(angles, opening, target)` draw order). `core/robot_contract.py`
remains the single source of physical joint limits, so the GUI, CLI, bridge and kinematics
cannot drift on the contract.

---

## The language pipeline

Implemented in `mind/mind.py` and imported by `Dum-E.py`, so both front ends use one resolver. For a plain-language walkthrough of the whole `mind/` folder, see [`mind/README.md`](mind/README.md).

```mermaid
flowchart TD
    I[Input text] --> P[build_local_command: deterministic parser]
    P -->|preset, explicit values, control command or local FK and IK| R[resolve_command: validate and clamp]
    P -->|abstains; frontend shows Thinking| A[mind/agent.py with Ollama qwen3:8b]
    A --> T[Read tools and at most one motion tool]
    T --> V[mind/tools.py validates arguments]
    V --> R
    R --> O[mind/robot_command.json: action, direction and six joint values]
```

### Parser precedence

`build_local_command()` returns a decision on the first rule that matches, and the order
is not the order you would guess. Control words come **last** on purpose.

1. **Stop** — `STOP_PHRASES`, a 14-phrase frozenset. Checked first, so "stop" wins even
   inside a longer sentence. `STOP_NEGATED` un-matches "don't stop" / "no need to stop".
2. **Coordinates** — a safe bare `x,y,z` triplet or `x,y` pair, or explicit `x/y/z`
   labels, is resolved by FK/IK locally. Two numbers keep the current grip-point `Z`.
   The solver tries `wrist="down"` first and falls back to `"auto"` when down is not
   reachable or limit-valid. Joint, gripper and roll wording keeps the older path.
3. **Bare hard turn** — "all the way left" and "hard left" name no turn verb, so without
   this they would fall through to the model, which only knows the soft labels and would
   answer with a 45° turn.
4. **Bare middle** — "middle", "center", "straight ahead" name a turn without naming a
   turn verb. Without this they would be detected and then never dispatched. Resets the
   base to 90° and leaves every other joint untouched.
5. **Direction plus verb** — turn, tilt, or move, with an action verb, a bare hard turn, or
   a bare middle. This is the main path.
6. **Middle conflict** — a middle word beside a real left or right. Returns `None` and
   defers to the agent, because the base-angle reading and the arm-pitch reading are
   genuinely different and the English is ambiguous.
7. **Overrides with no direction** — gripper open/close, and "set joint 2 to 45". These
   are reached only when no direction was detected.
8. **Control words** — home, status, help. Tried **last**, so a prompt that also carries a
   real direction or a number still moves: "help me turn left" is a turn, not a help
   request. Reaching this point means nothing moved, so a bare control word is the whole
   intent and the model is not needed to hear it.
9. **`None`** — abstain, and let the Ollama agent answer.

Within step 8 the order is `home` → `status` → `help`. The deliberate abstention at
step 6 is not the only abstention: an unreachable coordinate target also falls through
to the agent.

### Turn magnitude

A plain turn is **45° off middle**. Guard words promote it to the full 90° stop:

- `HARD_NEAR` — "fully", "completely", "entirely", "hard", "far", "max" immediately
  preceding the direction, optionally with "to the" / "towards the".
- `HARD_ANYWHERE` — "all the way" or "as far as" anywhere in the sentence.

So `"turn left"` → 135°, and `"turn all the way left"` → 180°.

### Compound directions

Six of the thirteen presets combine a base angle with arm angles — the four diagonals
plus `up-middle` and `down-middle`. `up-left` and `down-left` are mirrored pairs at base
135; `up-right` and `down-right` are mirrored at base 45; `middle`, `up-middle` and
`down-middle` all sit at base 90 and differ only in arm pitch. The remaining seven set
either the base alone or the arm alone.

### Agent fallback

When the parser abstains, CLI and GUI show `Thinking...` and `mind/agent.py` starts
Ollama (lazily), sends the prompt with the current pose and the tool schemas, and
executes tool calls. Successful commands are applied without printing the agent's
explanatory text; errors and no-motion fallbacks are still reported. Read-only tools are free;
at most one motion tool is allowed per request, and every numeric argument is validated
by `mind/tools.py` before the deterministic kinematics run. A motion tool returns a
command built by `resolve_command()`, so the same validator as the parser applies. If the
agent fails or uses no motion tool, the arm is left unchanged and `help` is emitted.

Two small normalizations keep filler words from masquerading as directions: `straight
up/down` is treated as a vertical move rather than the `middle` alias, and a bare `right
now` (or a `go ahead and` preamble) is ignored when no real direction verb remains, so
questions like "What are you doing right now?" reach the agent instead of turning right.
"turn right now" still turns right.

### Deliberate abstentions

The middle conflict at step 6 is the place the parser knowingly declines an answer it
could guess at: "turn left to the middle" and "go to the middle on your left" both name a
base target and an arm target, and the English genuinely admits both readings. A
coordinate target that cannot be solved in either down or auto mode also abstains.

Bare `middle` with no direction at all is *not* an abstention; it is handled directly by
rule 4, and never reaches the agent. Valid coordinates are likewise handled directly by
rule 2.

---

## Direction and angle reference

All values in degrees.

### The thirteen presets

```python
DIRECTION_PRESETS = {
    "up":           {"joint1": 60, "joint2": -30, "joint3": 0},
    "down":         {"joint1":  60, "joint2": -90, "joint3": -60},
    "left":         {"base": 135},
    "right":        {"base":  45},
    "hard-left":    {"base": 180},
    "hard-right":   {"base":   0},
    "up-left":      {"base": 135, "joint1": 60, "joint2": -30, "joint3": 0},
    "up-right":     {"base":  45, "joint1": 60, "joint2": -30, "joint3": 0},
    "down-left":    {"base": 135, "joint1":  60, "joint2": -90, "joint3": -60},
    "down-right":   {"base":  45, "joint1":  60, "joint2": -90, "joint3": -60},
    "middle":       {"base":  90},
    "up-middle":    {"base":  90, "joint1": 60, "joint2": -30, "joint3": 0},
    "down-middle":  {"base":  90, "joint1":  60, "joint2": -90, "joint3": -60},
}
```

| Direction | Action | base | joint1 | joint2 | joint3 |
|---|---|---|---|---|---|
| `up` | tilt | — | 60 | -30 | 0 |
| `down` | tilt | — | 60 | -90 | -60 |
| `left` | turn | 135 | — | — | — |
| `right` | turn | 45 | — | — | — |
| `hard-left` | turn | 180 | — | — | — |
| `hard-right` | turn | 0 | — | — | — |
| `up-left` | move | 135 | 60 | -30 | 0 |
| `up-right` | move | 45 | 60 | -30 | 0 |
| `down-left` | move | 135 | 60 | -90 | -60 |
| `down-right` | move | 45 | 60 | -90 | -60 |
| `middle` | turn | 90 | — | — | — |
| `up-middle` | move | 90 | 60 | -30 | 0 |
| `down-middle` | move | 90 | 60 | -90 | -60 |

Omitted columns are left at their current value. This is what makes `middle` non-destructive.

### Presets versus the agent

The parser has **13 spatial presets**; it adds `hard-left` and `hard-right` beyond the
plain directions, and upgrades left/right to the hard variant when a guard word is
present. `ALL_DIRECTION_VALUES` is the 13 presets plus `default` = **14 values**.

The agent does not choose from this closed set. It calls tools that either return one of
these validated commands (`home`, `stop`, `status`, `help`, single-joint changes) or
compute a full six-value pose through inverse kinematics (`move_to`, `move_by`). The
parser can also compute that full pose locally for bare coordinate commands, so the
agent is not needed for ordinary `x,y,z` movement.

### Joint limits and defaults

```python
JOINT_RANGES = {
    "base":   (-180, 180),   # signed yaw range; 90 is the command preset's centre
    "joint1": (0, 180),       # 0/180 horizontal, 90 straight up
    "joint2": (-150, 150),
    "joint3": (-120, 120),
    "gripper_roll": (-180, 180),
    "gripper": (0, 1),
}

DEFAULT_STATE = {
    "base": 90, "joint1": 120, "joint2": -105, "joint3": -75,
    "gripper_roll": 0, "gripper": 0.5,
}
MIDDLE_BASE = 90
```

`MIDDLE_BASE` is the reason bare `middle` is a single base reset: the arm's neutral facing
is 90°, not 0°.

### Actions

Seven: `turn`, `tilt`, `move`, `home`, `stop`, `status`, `help`. `turn` is base-only,
`tilt` is arm-pitch-only, `move` is both. The split is enforced by `is_valid_command()`, so
a `tilt` carrying a base angle is rejected rather than silently half-applied.

---

## Kinematics at a glance

The full derivation, the signed-radius reasoning, and the effective-forearm treatment live
in [`movements/README.md`](movements/README.md), which is re-derived from the source and
agrees with it. Where anything still conflicts, the source is correct.

### Link geometry

| Symbol | Value | Meaning |
|---|---|---|
| `L0` | 150 mm | Fixed vertical base column, not a controlled joint |
| `L1` | 400 mm | Upper arm, driven by `joint1` |
| `L2` | 300 mm | Forearm, driven by `joint2` |
| `L3` | 312.315 mm | Wrist link, driven by `joint3` |
| `WRIST_STEM_ANGLE` | -60° | Legacy reporting value; live FK/IK use `joint3` |
| `GRIPPER_FINGERS` | 3 | |
| `FINGER_LENGTH` (`Lf`) | 91.975 mm | Arc length of one rigid finger |
| `FINGER_OPENING_DEG` | 30° | Max swing of a finger off the tool axis |
| `FINGER_CURL_DEG` | 29.288° | Fixed inward curl of the rigid finger |
| `POSITION_TOLERANCE_MM` | 0.1 mm | FK/IK agreement tolerance |

### Five joints, three arm links

`L0` is fixed. The five controlled angles are `theta_base`, `joint1`, `joint2`, `joint3`,
and `gripper_roll`. The roll rotates the gripper around its tool axis without changing
the grasp-point position. The three movable arm links are `L1`, `L2`, `L3`. Some older notes describe this arm as
"3 DOF" because they predate `joint3`; the code and the `JointAngles` dataclass both have
five fields.

### `forward_kinematics` returns the grip point

Not the wrist. The return value is the point between the fingertips, which is why the
`L3` offset and the finger spread are folded into the result. A sanity check:

```python
import robot_arm as ra

ra.forward_kinematics(45, 30, -20, -60, ra.DEFAULT_CONFIG, 1.0)
# -> CartesianPoint(x=635.8188, y=635.8188, z=95.4193) mm
```

### Reach envelope

Measured from the `joint1` pivot at `(0, 0, L0)`, **not** from the world origin. The
envelope depends on `joint3`, because the effective forearm `m` is measured from `L2`
along a direction set by `joint3`. It does **not** depend on the gripper closure — the
grasp point is a fixed on-axis depth, so there is one envelope per `joint3`:

| `joint3` | Reach |
|---|---|
| −120° | 39.21 – 760.79 mm |
| −90° | 100.27 – 900.27 mm |
| −60° (default) | 208.58 – 1008.58 mm |
| −30° | 276.97 – 1076.97 mm |
| **0°** | 300.34 – **1100.34 mm** |
| +30° | 276.97 – 1076.97 mm |
| +60° | 208.58 – 1008.58 mm |
| +90° | 100.27 – 900.27 mm |
| +120° | 39.21 – 760.79 mm |

**Maximum reach is 1100.34 mm, at `joint3 = 0°`** — not at the `joint3 = −60°` default,
which is the figure most references quote.

The inner bound is a signed quantity reported as a distance. `m` equals `L1 = 400 mm`
at `joint3 ≈ ±112.07°`, so the inner bound reaches zero within the allowed range; at
either ±120° limit it is 39.21 mm. See
[known issue 8](#8-absl1---m-hides-a-sign-change).

Earlier revisions had the grip depth fall as the fingers opened (`l_g = FINGER_LENGTH·cos(spread)`),
which made the envelope a *family* of curves — one per opening. The fingers are now rigid
curled talons and `l_g` is the **constant** 88.02 mm, so the opening splay no longer touches
the arm's kinematics at all. See [known issue 9](#9-opening-once-leaked-into-the-kinematic-chain).

### Verification

`verify_fk_ik()` checks 20 random poses, round-tripping each through both elbow
branches:

```
Position error: 0.000000 mm  (tolerance 0.1 mm)
Max angle round-trip error: 0.000000 deg
Samples: 40/40 passed
```

`inverse_kinematics()` takes the wrist as `joint3`, which may be a number of degrees, the
string `"auto"` (sweep the full range for the configuration that reaches), or `"down"` (pin
the stem vertical — see [below](#straight-down-wrist-joint3down)).

### Rendering

Every Tkinter arm view shares `movements/robot_arm.py::RobotView`. All hardware
and the optional drop-zone fill are fully opaque (`alpha=1.0`), so the arm no
longer looks see-through. Only the guide grid stays translucent (`alpha=0.35`),
and it is forced behind the solid parts so its lines never paint across them.

---

## Mathematics

All angles are stored in radians internally; every public function takes and returns
degrees. Lengths are millimetres. This section documents what `movements/robot_arm.py`
actually computes — each equation is paired with its verified value.

### Grip geometry

Each finger is a **rigid curled talon**: a circular arc of fixed curvature. It is one
solid piece — there is no joint anywhere along it — and normalized `closure`
(0 = open, 1 = closed) only swings the whole piece about its base:

```
spread = FINGER_OPENING_DEG · (1 − closure)        swing of the whole finger ∈ [0°, 30°]
R_arc  = FINGER_LENGTH / radians(FINGER_CURL_DEG)  arc radius       = 179.93 mm
R_base = R_arc · (1 − cos(FINGER_CURL_DEG))        base ring radius = 23.00 mm
l_g    = R_arc · sin(FINGER_CURL_DEG)              grip depth       = 88.02 mm  (constant)
```

The three finger bases sit on a ring of radius `R_base` around the tool axis rather than
all sharing one point. That is what lets a curled finger close *onto* the axis instead of
through it. The tip traces

```
axial(s)  = R_arc · [sin(spread) − sin(spread − curl·s/L)]
radial(s) = R_base + R_arc · [cos(spread − curl·s/L) − cos(spread)]
```

so at `closure = 1` every tip lands exactly on the axis at depth `l_g`, and the three tips
and the grip point coincide. As `FINGER_CURL_DEG → 0` this reduces to a straight finger,
`axial = s·cos(spread)`, `radial = s·sin(spread)`.

Crucially, the grip depth `l_g` is a **constant** — it no longer depends on the spread:

| `closure` | `spread` | tip off axis | tip depth |
|---|---|---|---|
| 0.00 (open) | 30.0° | 47.09 mm | 87.73 mm |
| 0.25 | 22.5° | 35.44 mm | 90.12 mm |
| 0.50 | 15.0° | 23.57 mm | 90.98 mm |
| 0.75 | 7.5° | 11.69 mm | 90.27 mm |
| 1.00 (closed) | 0.0° | 0.00 mm | 88.02 mm |

The tip swings inward as the gripper closes, but the grasp centre — the point IK aims
at — never moves.

### The effective forearm

This is the central trick, and the reason the arm is tractable.

`L2`, `L3` and the grip depth `l_g` are rigidly fixed relative to each other, so their
*vector sum* can be collapsed into a single magnitude and offset angle. Treating the
plane as complex numbers:

```
z  ≡ L2 + (L3 + l_g) · e^(iφ),   φ = joint3 = -60° (example)
m  = |z|            effective forearm length
δ  = arg(z)         effective forearm offset angle
```

`m` is the distance from `joint2` to the grip point when the forearm is straight; `δ` is
how far the folded tool axis is rotated away from `L2`. Together they turn a **three-link
arm into a plain two-link arm** with links `(L1, m)`.

For the stem alone, with no finger contribution:

```
m = |300 + 312.315·e^(i(-60°))| = 530.316 mm  δ = -30.669°
```

Compare that with the naive `L2 + L3 = 612.315 mm`. Folding saves **81.999 mm**, because `L3`
is pitched −60° rather than collinear with `L2`. Treating the links as a simple sum
overstates the arm's length by nearly a tenth.

### Forward kinematics

FK never builds a rotation matrix. It accumulates in a **radial–height plane**, then
rotates the whole result by the base angle at the end — which is why the base joint
cannot tilt the arm, only spin it.

With `r` the horizontal distance from the Z axis and `z` the height:

```
joint1     : r = 0                       z = L0
link 2     : r₂ = L1 · cos(joint1)
             z₂ = L0 + L1 · sin(joint1)
link 3     : r₃ = r₂ + L2 · cos(joint1 + joint2)
             z₃ = z₂ + L2 · sin(joint1 + joint2)
link 4     : r_m = r₃ + L3 · cos(joint1 + joint2 + joint3)
             z_m = z₃ + L3 · sin(joint1 + joint2 + joint3)
base spin  : x = r_m · cos(θ_base)      y = r_m · sin(θ_base)
```

Note that each link angle is the **sum** of every joint above it — absolute link
orientations, not relative deltas. The grip point then advances a further `l_g` along the
tool axis, whose unit vector is
`ax = (cos(γ)cos(θ_base), cos(γ)sin(θ_base), sin(γ))` with `γ = joint1 + joint2 + joint3`.

Worked example, the `up` preset `(90, 60, -30, 0)`:

```
r₂ = 400·cos(60°)               =  200.000   z₂ = 150 + 400·sin(60°)   = 496.410
r₃ = 200 + 300·cos(30°)         =  459.808   z₃ = 496.410 + 300·sin(30°)= 646.410
r_m = 459.808 + 312.315·cos(30°)=  730.211   z_m = 646.410 + 312.315·sin(30°)= 802.567
x   = 730.211·cos(90°)          =    0.000   y   = 730.211·sin(90°)     = 730.211
```

The grip point then advances `l_g = 88.021` mm along the tool axis, whose unit vector at
`γ = 30°` is `(0, 0.866025, 0.500000)`, giving `(0.00, 806.51, 846.58)` mm. Verify it
yourself:

```python
import robot_arm as ra

ra.forward_kinematics(90, 60, -30, 0, ra.DEFAULT_CONFIG, 1.0)
# -> CartesianPoint(x=0.0, y=806.5088, z=846.5782) mm
```

### The distance identity

Because of the effective forearm, the grip point obeys a two-link law of cosines. Let
`d` be the distance from the `joint1` pivot to the target — **measured from the pivot, not
the world origin**:

```
d² = L1² + m² + 2 · L1 · m · cos(joint2 + δ)
```

This single equation is what makes IK a short closed form rather than a numerical search.
It has been verified across 2880 poses with a maximum error of **2.3 × 10⁻¹³ mm**.

It also yields the reach bounds, `d ∈ [|L1 - m|, L1 + m]`, and it explains why `joint2`
depends only on `d` — a consequence shared by every target at the same distance.

### Inverse kinematics

Five steps, no iteration:

```
1.  θ_base = atan2(y, x)                       the base isolates the azimuth
2.  r = √(x² + y²)                             collapse to the radial–height plane
    height = z - L0
    d = √(r² + height²)
3.  cos(te′) = (d² - L1² - m²) / (2 · L1 · m)  law of cosines, te′ = joint2 + δ
    te_abs = acos(clamp(cos(te′), -1, 1))
4.  ψ = atan2(height, r)                       bearing of the target
    γ = acos(clamp((L1² + d² - m²) / (2 · L1 · d), -1, 1))
5.  joint1 = ψ ± γ                             ± chosen by joint2_up
    joint2 = ±te_abs - δ                       the δ is removed to get the physical angle
```

The signs are forced, not free: `joint2_up=True` gives `joint1 = ψ + γ` and
`te′ = -te_abs`, while `joint2_up=False` gives `joint1 = ψ - γ` and `te′ = +te_abs`.
Either way `joint2 = te′ - δ`, because `δ` was folded into `m` on the way in and must come
back out.

Targets outside `[|L1 - m|, L1 + m]`, or within `MIN_D_SHARE_LIMIT` of the pivot, raise
`ValueError`. Joint limits are deliberately **not** applied here — use
`check_joint_limits()` separately. Geometric reachability and joint limits are two
different questions, although all interfaces now share the same configured ranges.

```python
import robot_arm as ra

a = ra.inverse_kinematics(300, 0, 200, joint2_up=True, joint3="auto", opening=1.0)
# JointAngles(theta_base=0.0, joint1=88.037, joint2=-73.706, joint3=-105.0)
ra.forward_kinematics(a.theta_base, a.joint1, a.joint2, a.joint3, ra.DEFAULT_CONFIG, 1.0)
# -> (300.00, 0.00, 200.00) mm, exactly on target
```

### Automatic `joint3` selection

Because `m` depends on `joint3`, a target that is unreachable at one wrist angle may be
reachable at another. `joint3="auto"` sweeps the full `joint3` range in 5° steps,
preferring values nearest the −60° default, and returns the first configuration that is
both geometrically reachable and inside every joint limit:

```python
import robot_arm as ra

ra.inverse_kinematics(600, 0, 0, joint3="auto", opening=1.0)
# -> JointAngles(theta_base=0.0, joint1=55.605, joint2=-72.953, joint3=-60.0)
```

The inner reach falls to zero at `joint3 ≈ ±112.07°`; at either wrist limit
(`joint3 = ±120°`) it is 39.21 mm.
The requested `joint2_up` branch is searched across all wrist candidates first; only if
that branch has no limit-valid solution does `"auto"` try the alternate elbow branch.

### Straight-down wrist (`joint3="down"`)

`"auto"` picks *any* wrist angle that fits. Sometimes you want the opposite trade: the
angle is decided for you, and the reach is whatever falls out. `joint3="down"` pins the
L3 stem **and** the gripper grip depth straight down in the **world frame**, so the
gripper always approaches the target along a vertical line:

```python
import robot_arm as ra

a = ra.inverse_kinematics(300, 120, 150, joint3="down", opening=1.0)
# -> JointAngles(theta_base=21.801, joint1=86.541, joint2=-81.803, joint3=-94.738)
a.joint1 + a.joint2 + a.joint3
# -> -90.0
```

This is a different constraint from the numeric `joint3` argument, and the distinction
matters:

| `joint3` value | meaning |
| --- | --- |
| a number, e.g. `-60` | wrist angle **relative to L2** — the forearm's own orientation |
| `"auto"` | any wrist angle that works, nearest −60° first |
| `"down"` | the stem is **absolutely** vertical, i.e. `joint1 + joint2 + joint3 == -90°` |

So `joint3=-90` is *not* the same request as `joint3="down"`. The first rotates the wrist
90° off the forearm; the second says the forearm must bend so that the total comes out
vertical, whatever it takes.

Because the stem is rigid, pinning its direction turns the problem into a plain two-link
`(L1, L2)` solve: peel the known stem vector off the target, solve the remaining links, then
recover `joint3` from the constraint. That keeps it closed-form, and it is why the mode
costs no search. The price is reach — the peeled-off point must land inside the two-link
envelope, and the pose must also satisfy the joint limits, so roughly **half** of the
targets reachable by default have a down-wrist solution.

The mode is available in both solver copies (`movements/robot_arm.py` and `Dum-E.py`), and
`mind/verify_kinematics_down.py` checks that the stem really is vertical in both:

```
python mind/verify_kinematics_down.py
```

---

## The tool agent

The tool agent lives in `mind/agent.py` and is documented in [`mind/README.md`](mind/README.md). It is a generic command interpreter, not a classifier. It is imported lazily by
`mind/mind.py` when the parser abstains. Bare coordinate commands are already handled
locally, so the model is reserved for wording the deterministic rules cannot safely
resolve. `mind/ollama_client.py` starts Ollama if needed, checks that `qwen3:8b` is
installed, and chats with `think=False`, `temperature=0` and `keep_alive="10m"`. Every
reply is bounded by a six-step cap.

### Tools exposed to the model

| Tool | What it does |
|---|---|
| `get_state` | Read the six remembered joint values. |
| `describe_pose` | FK from the current pose: grip point and tool axis. No motion. |
| `check_reach` | Geometric and limit-valid reachability of an x/y/z target. No motion. |
| `set_joint` | Set a named joint to an angle in degrees; aliases and word numbers accepted. |
| `set_gripper` | Set normalized closure 0..1, or legacy 0..100 opening percent. |
| `move_to` | Solve IK for an x/y/z grip-point target and emit a full validated pose. The prompt tells the model to map 3 numbers to x/y/z, 2 numbers to x/y plus current grip Z, and to prefer `wrist="down"` when valid. |
| `move_by` | FK from the current pose, offset by a world direction and distance, then IK. |
| `home`, `stop`, `status`, `help` | The matching control commands. |
| `pick_and_place` | Plan the existing ten-waypoint sequence; does not move the arm. |

### Safety rules

- Tools are an allow-list in `mind/tools.py`; the model cannot call arbitrary Python.
- Tool schemas constrain `wrist` to `auto`, `down` or numeric degrees and `move_by`
  direction to the six world axes, so the model cannot invent values like `wrist="palm"`.
- The model may emit angle or coordinate numbers, but only as **tool arguments**. Joint
  names are aliased, every number is checked against `core.robot_contract.JOINT_LIMITS`,
  unreachable targets go through `is_reachable()` / `solve_ik_limited()`, and any bad
  value is returned to the model as a structured error so it can retry.
- Read-only tools are unrestricted. `set_joint`, `set_gripper`, `move_to`, `move_by`,
  `home` and `stop` are motions: **at most one per request**.
- `pick_and_place` plans only. Run the sequence from the GUI's Pick & place mode.
- If Ollama is unavailable, the local parser and coordinate IK still work, and ambiguous
  commands return a clear error with the arm unchanged. No exception escapes to crash the
  CLI or GUI.

### Running the agent CLI

```bash
python mind/mind.py
```

Ask something the parser does not cover, for example "what is the grip point right
now?" or a phrased spatial request such as "put the hand near the front edge at
roughly 500, 0, 200". Known commands such as "turn left" and coordinate commands such
as "go to 300 400 150" stay on the local path and never start Ollama.

---

## File formats

### `mind/robot_command.json`

The output contract, written by `save_command()`. Eight keys, always all eight, never a
`null` — the file records what was done and where the arm ended up:

```json
{
  "action": "home",
  "direction": "default",
  "base": 90,
  "joint1": 120,
  "joint2": -105,
  "joint3": -75,
  "gripper_roll": 0,
  "gripper": 0.5
}
```

A resolver command only names the joints it actually moves, so the rest arrive as `null`
and mean "unchanged". `absolute_command()` fills each of those from memory, so the emitted
pose is the **full post-command pose**: an angle the command names is the new one, an
angle it omits is the one the arm is already holding. `null` never reaches the disk.

### `mind/robot_state.json`

The remembered pose, per joint:

```json
{
  "base": 90,
  "joint1": 120,
  "joint2": -105,
  "joint3": -75,
  "gripper_roll": 0,
  "gripper": 0.5
}
```

`load_state()` validates every value against `JOINT_RANGES` and falls back to that joint's
default alone, so one bad value never erases the whole remembered pose. A missing or
unparseable file falls back to `DEFAULT_STATE` outright.

The main `Dum-E.py` GUI shares this file with `mind/mind.py` and mirrors the same
six values to a root-level `robot_state.json` for convenient access. At startup it
initializes that mirror from `mind/robot_state.json`; later GUI pose updates write both
files. The exception is Pick & place: its ten waypoints write only
`mind/robot_state.json` unless **Mirror to motors** is enabled. Command mode saves
resolved commands; the joint-angle and XYZ modes save their validated pose when plotted
or when an animation completes or is stopped. The stored
gripper value is the normalized closure (0 = open, 1 = closed), matching the visualization's
0..1 input; legacy 0..100 opening percentages are inverted when reading an older file.

Both files are written through `_write_json()`, which serialises to a sibling `.tmp` file
and then renames it into place. The rename is atomic, so a crash or a full disk cannot
leave a half-written state file behind.

---

## Ball pick-and-place demo

The demo described in `pick_place_demo/ball_grabbing_plan.txt` is available both as
a **Pick & place** mode inside `Dum-E.py` and as a standalone Tk/Matplotlib window:

```bash
python Dum-E.py                # select the "Pick & place" radio button
python Dum-E-2finger.py        # same mode, two-finger gripper
python pick_place_demo/ball_pick_place_demo.py
```

All three use the shared `pick_place_demo.pick_place_gui.PickPlaceController` and the
active `RobotConfig`, so the spawn map, random drop, closure, wrist roll, state writes and
collision geometry are identical. The standalone window is only a thin launcher, not a
second implementation.

There is no blue pick rectangle in the 3D view. Instead, a dedicated 2D
top-down **reachability map** shows the XY area the arm can reach: a blue
annulus around the excluded base at the origin, 300 mm grid guides, and the
green drop tray for context. The inner radius uses the largest ball plus the
5 mm collision margin, so every point in the blue area is safe for every random
radius. The map is drawn to `±1200 mm`. Its outer radius follows the **J3 mode**
selector: `auto` uses 95–1060 mm, while `down` uses 95–625 mm. Changing the mode
redraws both the blue map and the thin 3D reach ring; if the selected spawn is
outside the new range, the selection is cleared rather than silently moved.

The 3D simulation view uses fixed X/Y limits of `±1200 mm` and a subtle
`±1100 mm` simulation frame. Its box aspect is computed from the actual axis
spans, so one millimetre is the same size on X, Y and Z, and an orthographic
camera removes depth distortion. Clicking any coordinate in the blue map area
places the ball at that exact XY point and previews a pose; it does not start
the sequence. Clicks outside the reachable area are ignored. The picked
coordinate stays selected until **Clear selection** is pressed. The drop point
is sampled randomly inside the enlarged 140 × 120 mm green tray at
`(400, 100)` mm, and the ball gets a fresh random radius of 20–40 mm on every
preview/run. Every **Run sequence** rolls a fresh drop point and radius while
keeping the picked spawn coordinate; drop centres keep the whole sphere inside
the tray rim.

The arm follows ten poses — Home, Hover-pick, Descend, Close, Lift,
Hover-drop, Descend, Open, Lift, Home — while a solid, world-sized gold sphere
rides with the gripper from Close until it is released into the green **drop**
tray. Both hover poses use the shared pick/drop plane height
`max(z_pick, z_drop) + HOVER_CLEARANCE_MM = 190 mm`; the reported waypoint
`target.z` is the seated grip-target height (6 mm farther along the tool axis
from the ball center). In the default `auto` mode, each pick and drop first
tries the straight-down wrist (`joint3="down"`); wherever that is limit-valid,
the hover stays directly above the ball and the descent is vertical. Only when
the vertical pair is unreachable does the solver use the free wrist for the full
annulus and back the hover XY off along the grasp tool axis, so the open fingers
do not sweep through the ball at maximum reach. Selecting `down` makes the
vertical posture mandatory: every non-Home pose satisfies
`joint1 + joint2 + joint3 = -90°`, and the map is limited to the
95–625 mm annulus. A direct down hover is only limit-valid to 534.95 mm at
190 mm height, so far picks hover at 500 mm along the same azimuth and descend
diagonally to the exact grasp point with the tool still vertical. Geometry
allows a 636.95 mm down grasp radius for a 40 mm ball; the code uses 625 mm as
the round limit-checked operating boundary. The planner retains the shared
60-sample eased interpolation and dwell frames. The GUI's wall-clock sequence
targets five seconds and repaints at up to about 60 Hz, so a slow redraw can skip
displayed interpolation samples while all ten waypoint events still reach the
bridge in order. Live bridge frames and mirrored state writes use background
latest-value writers to keep disk I/O off the Tk event loop. Full derivations are in
`pick_place_demo/pick_place_calculations.md`.

The arm also decides its own wrist twist. `world_aligned_roll()` computes, from
each grasp pose, the `joint4` / `gripper_roll` command that keeps one finger
world-aligned with its home direction, choosing the finger-equivalent angle
closest to the current roll (`gripper_fingers` from the active config; two for
`Dum-E-2finger.py`, three by default). That command is held through the matching hover and
grasp poses. Home stays at `0`; `interpolate_joints()` animates each twist on the
way into and out of those poses. A numeric `roll` argument still disables this
choice for callers that want an explicit value.

The fingers are modelled as 5 mm-radius capsules and the grasp height follows
`surface + ball_radius`. Instead of closing fully (which drove the fingertips
through the ball centre), the **Close** pose stops at the computed
first-contact closure, so a finger never overlaps the sphere.

The renderer's zero-roll frame is the arm plane's normal rather than a world
reference, so base yaw no longer looks like a wrist twist and the visible
finger orientation only changes when `joint4` is explicitly commanded. This
applies to every GUI that shares `movements/robot_arm.py`.

Each waypoint writes a complete six-key pose to `mind/robot_state.json`. The
**Mirror to motors** checkbox is off by default; ticking it also writes the root
`robot_state.json` watched by `motor_controller.py`, which can move real
hardware. **Stop** cancels the remaining waypoints.

The pure sequence logic lives in `movements/pick_place.py`; the shared GUI controller
lives in `pick_place_demo/pick_place_gui.py`. Their tests are in `tests/test_robot_arm.py`,
`tests/pick_place/pick_place_sequence_test.py`,
`tests/pick_place/pick_place_geometry_test.py`,
`tests/pick_place/pick_place_controller_test.py`, and `tests/test_dume_runtime.py`
(`python -m unittest discover -s tests/pick_place -p '*_test.py'` for the demo suite).

---

## Verification

Measured on the committed state, not aspirational. Note that only some of these are
committed scripts — the rest were run ad hoc and are not in the repository.

| Check | Where it lives | Result |
|---|---|---|
| Resolver suite | `tests/test_resolver.py` | **788 checks, 0 failed** (current) |
| Tool-layer suite | `tests/test_mind_tools.py` | **57 checks, 0 failed** (current) |
| Agent-loop suite | `tests/test_agent.py` | **22 checks, 0 failed** (fake client, no server) |
| Root unittest suite | `tests/` | **165 tests, 0 failures, 0 errors** (current, Python 3.13 / .venv; includes Hand following page and simulation bridge integration) |
| Pick-place unittest suite | `tests/pick_place/` | **60 tests, 0 failures, 0 errors** (current, Python 3.13 / .venv) |
| Hand-following suite | `hand_following/test_hand_recognition.py` | **25 tests, 0 failures, 0 errors** (current; mapping, controller, and CLI behavior) |
| Static analysis | `pyrightconfig.json` | Not rerun in this session |
| FK -> IK -> FK round-trip | `robot_arm.verify_fk_ik()` | **40 / 40** at 0.000000 mm |
| Parser fast path | ad hoc | Known commands and bare coordinate IK emit locally; no agent/Ollama import |
| Agent tool smoke | real `qwen3:8b` | General spatial command writes a full validated pose |
| Differential parser harness | ad hoc | **57,651 / 57,651**, worst error 0.0000 mm |
| Golden geometry suite | ad hoc | **22 / 22** |
| Naming audit | ad hoc | **11 files, 0 problems** |
| GUI smoke test | ad hoc | **0 failures** |

GUI tests intentionally pass lightweight fakes where Tk or Matplotlib objects are
expected, so those test files disable the matching Pyright diagnostics locally.
Production modules remain fully checked.

The three script-based suites are the fast checks for the language layer. The
agent-loop suite uses a fake client, so it needs neither Ollama nor a model download.

The root and pick-place suites were repaired in this revision. Missing legacy
aliases are re-exported from `dume_compat.py`, `gui/robot_arm_gui.py` and
`pick_place_demo/ball_pick_place_demo.py`; stale keyboard, renderer and
pick-place geometry expectations now follow the current CAD-based source
behavior. All six Python suites listed above are green.

Reproduce the committed checks with:

```bash
python tests/test_resolver.py
python tests/test_mind_tools.py
python tests/test_agent.py
python -m unittest discover -s tests -p 'test_*.py'
python -m unittest discover -s tests/pick_place -p '*_test.py'
python hand_following/test_hand_recognition.py
```

---

## Known issues

The list below tracks known repository issues; historical fixes are noted where useful.
The previously reported `RobotArm` facade argument-forwarding defect is fixed; see
[`movements/README.md`](movements/README.md#class-based-usage) for the corrected API.

### 1. Joint-limit drift between kinematics copies — resolved

`Dum-E.py`, `mind/mind.py`, `movements/robot_arm.py` and the keyboard bridge all import the
physical joint ranges from `core/robot_contract.py`: base is `−180–180°`, shoulder/joint1 is
`0–180°`, elbow/joint2 is `−150–150°`, and wrist/joint3 is `−120–120°`. `Dum-E.py` now calls
the shared kinematics directly instead of carrying a second mathematical implementation, so
the GUI and CLI cannot drift in behavior either.

### 2. `HELP_TEXT` compound middle directions — resolved

`HELP_TEXT` in `mind/mind.py` (reused by the main GUI) now advertises
`up-middle` and `down-middle` alongside the other compound directions, matching
the parser and the direction table.

### 3. An orphan file at the repository root

`robot_command.json` exists at the repo root. The brain reads and writes
`mind/robot_command.json`. Nothing reads the root copy. It is a leftover from the pre-`mind/`
layout and is gitignored.

### 4. Sub-documentation was stale — corrected in this release

Both sub-documents previously carried numbers derived from a gripper model the code never
used: `l_g = finger_length/2 · cos(spread)`, a pre-tripod **half-length** model. Under it,
`m_g = 306.29 mm` and reach is `6.29 – 606.29 mm`. The code then used the full
`l_g = FINGER_LENGTH · cos(spread)` (43.30 mm open), giving `m_g = 321.97 mm` at
`joint3 = -60°` and a **joint3-dependent** envelope whose maximum was 663.30 mm at
`joint3 = 0°`. The document and the code were mathematically consistent with *different*
gripper models; that, not a typo, is why every downstream number was off.

That full-length model has itself since been replaced: the fingers are now CAD-matched rigid curled
talons and the grip depth is the constant `l_g = 88.02 mm` (see
[issue 9](#9-opening-once-leaked-into-the-kinematic-chain)). The current figures are
`m_g = 608.58 mm` at `joint3 = -60°` and a maximum reach of **1100.34 mm** at `joint3 = 0°`.

Also stale and now fixed:

- `movements/README.md` once glossed DOF as 3, built `JointAngles` with three arguments
  against a four-field dataclass, omitted `joint3` from most FK/IK signatures, described
  `WRIST_STEM_ANGLE` as a *fixed* stem kink rather than a commandable fourth joint, and
  omitted `joint3` from the `JOINT_LIMITS` listing. It now documents the repaired
  `RobotArm` facade as well.
- The retired `mind/README-DUM-E.txt` previously reported `test_resolver.py` as having 211
  assertions. It now lives at `mind/old_plan/README-DUM-E.txt`; the current suite is
  `tests/test_resolver.py` with 788 checks.

Every numeric claim in `movements/README.md` is now re-derived from
`movements/robot_arm.py`, and every Python block in both documents executes as written.
Trust the source code over any document for numeric values.

### 5. `features_macro/` has been removed

The old `features_macro/hand_recognition.py` placeholder was a 0-byte file with no
MediaPipe, OpenCV or gesture logic. Gesture control now lives in
`hand_following/hand_recognition.py`.

### 6. `explain.txt` has been removed

It was tracked but described a different system: an ESP32/Arduino C++ firmware with
`JOINT_PINS`, 150 mm links, and a `MOVE_JOINT` text protocol. None of that exists in this
repository. It was the design ancestor of the current `{"action", "direction"}` flow, not
documentation of it, so the deletion is committed and the file is gitignored.

### 7. The reach envelope depends on `joint3`, and dead code hides it

`movements/robot_arm.py` once had two functions that computed reach bounds:

| Function | Status | Uses |
|---|---|---|
| `_reach_bounds` | removed | `φ` pinned to `WRIST_STEM_ANGLE`; obsolete helper |
| `_reach_bounds_with_joint3` | current | `φ = joint3`; used by `is_reachable` |

The live movement-library path is `joint3`-aware. The obsolete helper was accidentally
right only when `joint3 == WRIST_STEM_ANGLE == -60°`; it has been removed so there is no
competing reach-bound implementation. The unused reach helpers in `Dum-E.py` were also
removed; its `is_reachable` delegates to inverse kinematics directly.

### 8. `abs(L1 - m)` hides a sign change

The inner reach bound is reported as `abs(L1 - m)`. With the current dimensions, `m`
equals `L1 = 400 mm` at `joint3 ≈ ±112.07°`, inside the allowed wrist travel, so the
inner bound reaches zero there. At either wrist limit (`joint3 = ±120°`), the inner
bound is 39.21 mm. The bound is symmetric in the sign of `joint3` because `m` depends
on `cos(joint3)`.

### 9. Opening once leaked into the kinematic chain

The grip depth used to be computed from the finger spread,
`l_g = FINGER_LENGTH · cos(spread)`, which is a property of the *gripper* but was fed
straight into the effective forearm `m_g = |L2 + (L3 + l_g)·e^(i·joint3)|`. Because `spread`
depends on the opening, opening the gripper moved the grasp point, changed the reach
envelope, and made IK return *different joints for the same target* — at fixed joints the
grip point slid 6.70 mm along the tool axis, which re-aimed the whole arm.

`l_g` is now the constant `GRIP_DEPTH = 88.02 mm`, the depth at which the rigid curled
fingers meet the axis when closed, and `_gripper_pose_params` no longer derives it from the
opening. The opening only swings the fingers. `mind/verify_kinematics_down.py` asserts the
grip point is identical across every opening to machine precision. The `opening` arguments
on `is_reachable`, `_reach_bounds_with_joint3` and `verify_fk_ik` are kept for API
stability but no longer affect their results.

---

## Repository layout

The root contains the runnable entry points, the shared state/bridge files, and one folder per subsystem.

| Path | What it is | Main entry points / notes |
|---|---|---|
| Dum-E.py | Main 3-finger desktop GUI (command, joint, XYZ, keyboard, pick-and-place modes). | Run python Dum-E.py. Uses dume_compat.py, gui/, mind/, movements/, core/. |
| Dum-E-2finger.py | Same main GUI configured for a 2-finger gripper. | Run python Dum-E-2finger.py. |
| dume_compat.py | Backward-compatible adapter layer over the shared kinematics/renderer API. | Imported by the GUIs/launchers; prefer movements/robot_arm.py for new code. |
| motor_controller.py | PC-side bridge: watches robot_state.json, validates it, sends serial CSV to ESP32. | Run python motor_controller.py --port COM3. |
| sim_dume.m | MATLAB/Simulink follower for live/simulated pose updates. | Reads bridge/state files used by the simulation workflow. |
| robot_state.json | Live shared pose state (degrees + normalized gripper closure). | Written by GUIs/controllers; consumed by motor bridge / Simscape followers. |
| robot_command.json | Command record (legacy/root mirror). | Canonical language command file is mind/robot_command.json. |
| simulation_bridge.json | GUI -> Simulink bridge envelope for pose/pick-place events. | Produced by core/simulation_bridge.py. |
| loop_constraints.json | Gripper closed-loop joint constraints for Simscape import. | Used by MATLAB import/follow scripts. |
| cad_inertia_estimates.json | Preliminary CAD-derived mass/inertia estimates. | Not verified physical properties. |
| dum_e_v2_mk16.urdf | Robot URDF used by Simscape export/import flow. | Mechanical source for kinematic/visual frames. |
| pyrightconfig.json | Static type-checking configuration. | Excludes `mind/old_plan/` and generated folders. |
| core/ | Shared contract, atomic state I/O, pose mapping, Simulink bridge helpers. | See core/README.md. |
| movements/ | Kinematics, interpolation, gripper math, pick-place planner. | See movements/README.md. |
| gui/ | Tk/Matplotlib GUI widgets, view limits, animation and pose helpers. | See gui/README.md. |
| mind/ | Parser, Ollama tool agent, validated tools and CLI; `old_plan/` archives the retired classifier. | See mind/README.md. |
| hand_following/ | Webcam direct-joint hand controller. | See hand_following/README.md. |
| keyboard_control/ | Keyboard jog controller and simulator. | See keyboard_control/README.md. |
| pick_place_demo/ | Shared pick-and-place GUI/controller/tests/calculation notes. | See pick_place_demo/README.md. |
| actual_application/ | Embedded firmware (ESP32 + CubeMars CAN + MG996R PWM). | See actual_application/README.md. |
| MatlabSim/ | Simscape/Simulink models, import helpers, and local pick-place MATLAB runner. | See MatlabSim/README.md. |
| 3D_model/ | CAD STEP source exports (reference geometry). | See 3D_model/README.md. |
| meshes/ | STL meshes used by rendering/URDF workflows. | Binary assets. |
| docs/ | Reports and technical documents (algorithms/math, kinematics note, generated overviews). | See docs/README.md. |
| tests/ | Automated unit/integration-style tests (no hardware required for most). | See tests/README.md. |
| agent/ | Placeholder package (currently empty). | Reserved; no runtime behavior. |
| hearing/ | Placeholder package (currently empty). | Reserved; no runtime behavior. |

Generated/local-only directories such as .venv/, __pycache__/, .git/, and model weight folders are environment artifacts, not source-of-truth documentation.

## Further documentation

| Document | Contents | Reliability |
|---|---|---|
| docs/Algorithms.md | Detailed report of the math and algorithms used across the project (kinematics, IK modes, pick/place planning, deterministic parsing and local coordinate IK, the Ollama tool agent, control, bridge, verification). | Current maintainer report (this update). |
| docs/KINEMATICS_FK_IK.txt | Focused FK/IK derivation note for the arm model. | Current. |
| mind/README.md | Plain-language guide to `mind/`: local parser/coordinate IK, tools, safety rules, Ollama setup and tests | Current |
| movements/README.md | Kinematics derivation, signed-radius reasoning, effective forearm | Current - equations, examples and reach values re-derived from source |
| hand_following/README.md | Direct-joint control map, stem-down `joint3`, calibration, tuning and troubleshooting | Current - modular direct-joint controller |
| keyboard_control/README.md | Keyboard jog map, CLI/GUI options, simulator and safety notes | Current |
| mind/agent_system_prompt.txt | The agent's exact role, safety rules and frame conventions | Source of truth for tool use |
| mind/old_plan/README.md | Why the Qwen3-0.6B pipeline is archived | Historical only |

For anything the sub-documents disagree on, the source code wins.

---

## License

No license file is present. All rights reserved by default.



