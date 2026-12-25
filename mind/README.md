# `mind/` — Dum-E's brain

This folder turns a plain-English sentence into a safe, complete six-number pose for
the robot arm. It does **not** contain trained weights or a model to fine-tune. The
intelligence is split into two jobs:

1. **Local deterministic code decides everything about the arm.** It parses known
   wording, runs the kinematics (FK/IK), checks joint limits and reach, and writes the
   state and command files.
2. **An Ollama `qwen3:8b` tool-calling agent is a fallback for ambiguous wording.**
   It only translates what the user meant into tool calls. It never writes files and
   never gets the last word on angles or coordinates.

In short: **the model suggests intent; local code owns the numbers.**

```
You type a sentence
        |
        v
  mind.py: build_local_command()          <-- fast path, no Ollama, instant
        |  stop / direction / joint / gripper / control
        |  bare 2 or 3 numbers -> FK + IK locally (down wrist, then auto)
        |
        | None (parser is not sure; CLI/GUI show only "Thinking...")
        v
  agent.py + ollama_client.py             <-- lazy Ollama qwen3:8b tool loop
        |  reads current pose, calls only allow-listed tools
        v
  tools.py: validated handlers            <-- checks every number, joint limit, reach
        |
        v
  mind.py: resolve_command() -> save_state() + save_command()
        |
        v
  robot_state.json  (memory)   +   robot_command.json  (output pose)
```

## What happens to a sentence, step by step

1. **Entry point.** The CLI calls `ask_bot(prompt)`; the GUI worker calls
   `ask_agent_command(prompt)`. Both start with `build_local_command()`.
2. **Fast path.** The local parser checks its rules in a deliberate order:
   stop phrases first, then safe coordinates; after that it combines direction
   presets with explicit joint/gripper values, and finally tries bare control words
   (`home`, `status`, `help`). If a rule matches, a command is returned immediately —
   Ollama is never started or even imported.
3. **Abstention.** If no rule can answer safely — for example a middle-direction
   conflict or an unreachable coordinate — the parser returns `None`. The CLI and GUI
   show only `Thinking...`, then lazily import `mind/agent.py`.
4. **Tool loop.** `agent.py` loads `agent_system_prompt.txt` plus the current remembered
   pose, and asks `qwen3:8b` to call one of the tools in `tools.py`. The loop is capped
   at 6 steps. Read-only tools (`get_state`, `describe_pose`, `check_reach`) may be used
   freely; at most **one successful motion tool** is allowed per request.
5. **Validation and commit.** Every tool result comes back as JSON (`{"ok": true, ...}`
   or `{"ok": false, "error": ...}`). Bad values are sent back to the model as errors so
   it can correct itself. The accepted motion goes through `resolve_command()`,
   `save_state()`, and `save_command()`. A successful command is applied quietly, without
   printing the model's explanation; errors and the no-motion `help` fallback are reported.

### Three concrete examples

| You type | Path | What happens |
|---|---|---|
| `turn left` | Local parser | `base` moves to 135° via the `left` preset; other joints keep their remembered values. No model call. |
| `go to 300 400 150` | Local FK + IK | Three numbers mean `x=300, y=400, z=150` mm. `solve_ik_limited()` tries `wrist="down"`, then `"auto"` if needed, and emits a full six-value pose. No model call. |
| `put the hand near the front edge at roughly 500, 0, 200` | Ollama agent | Parser abstains, `Thinking...` appears, the model calls `move_to`, and local IK/limit checks validate the result before anything is written. |

## Where the pose lives

The arm is driven by two small JSON files in this folder:

- **`robot_state.json`** — Dum-E's memory: the last known values of `base`, `joint1`,
  `joint2`, `joint3`, `gripper_roll`, and `gripper`. Every command is applied on top of
  this state; `home` resets it to the defaults.
- **`robot_command.json`** — the output contract that the GUI / simulation reads. It
  contains `action`, `direction`, and **all six absolute joint values**. Unchanged joints
  are filled in from memory, so this file is always a complete post-command pose and
  never contains `null`.

Only `mind.py` (through `_emit()` / `save_command()` / `save_state()`) writes these
files. The language model cannot touch them.

## Coordinate commands (local IK)

`build_local_command()` tries coordinates before direction and joint rules:

- **3 numbers** — `go to 300 400 150` or `300,400,150` → `x=300, y=400, z=150` mm.
- **2 numbers** — `go to 300 400` → `x=300, y=400` mm; `z` is the current grip-point
  `Z`, computed with forward kinematics from remembered state.
- **Labels** — `x=300 y=400 z=200` and `move to x 300 y 0 z 200` are also local.
- **Wrist choice** — solve with `wrist="down"` first; retry with `"auto"` if down is
  unreachable or outside joint limits.
- **No guessing** — wording that mentions a joint, gripper, or roll stays on the older
  parser path. Ambiguous wording or an unsolvable target abstains to the agent.

## Safety rules

- Angles are in **degrees**; coordinates are in **millimetres** in the world frame
  (`+X` front, `+Y` left, `+Z` up). Gripper closure is `0` = open, `1` = closed.
- The model may put numbers in tool arguments, but every number is checked against
  `core.robot_contract.JOINT_LIMITS`, `is_reachable()`, and `solve_ik_limited()`.
- `wrist` accepts only `"auto"`, `"down"`, or degrees in `-120..120`; `move_by` is
  restricted by its schema to the six world axes
  (`up`, `down`, `front`, `back`, `left`, `right`).
- Only handler functions in `tools.py` can run; there is no arbitrary code execution.
- One successful motion per request. If the agent errors out or produces no motion,
  the caller emits `help` and the arm is left unchanged.
- `pick_and_place` only **plans** ten waypoints; it does not move the arm. Run the plan
  from the GUI's Pick & place mode.

## Tools offered to the agent

| Tool | Moves the arm? | What it does |
|---|---|---|
| `get_state` | no | Returns the six remembered values. |
| `describe_pose` | no | Returns the FK grip point and tool axis. |
| `check_reach` | no | Checks whether an `x/y/z` target is geometrically reachable and limit-valid. |
| `set_joint` | yes | Sets one joint; accepts aliases such as `elbow`, `j2`, `shoulder`, and word numbers. |
| `set_gripper` | yes | Sets normalized closure `0..1`, or legacy `0..100` opening percent. |
| `move_to` | yes | Solves IK for an `x/y/z` grip-point target (3 numbers → `x,y,z`; 2 numbers → `x,y` plus current grip Z), preferring `wrist="down"` then `"auto"`. |
| `move_by` | yes | Offsets the current grip point along one world axis, then solves IK. |
| `home`, `stop`, `status`, `help` | `home`/`stop` yes; `status`/`help` no | Control commands. |
| `pick_and_place` | no | Plans ten waypoints for the GUI to execute. |

## File map

| File | Role |
|---|---|
| `mind.py` | Local parser, local coordinate IK, resolver/validator, state and command file I/O, `ask_bot()` (CLI) and `ask_agent_command()` (GUI). |
| `__init__.py` | Makes `mind` a package so `mind.agent` and `mind.tools` can be imported properly. |
| `agent.py` | Lazy Ollama tool loop: system prompt + current pose, 6-step cap, one-motion guard, structured tool results. |
| `ollama_client.py` | Starts Ollama if needed, verifies `qwen3:8b` is installed, wraps chat with `think=False`, `temperature=0`, `keep_alive="10m"`. |
| `tools.py` | JSON tool schemas (`TOOL_SPECS`) and the allow-listed, validating handlers. |
| `agent_system_prompt.txt` | The model's role, frame/units, coordinate and wrist rules, and safety limits. |
| `models/qwen3_8b.py` | Standalone Ollama chatbot CLI that reuses `ollama_client.py`. |
| `verify_kinematics_down.py` | Checks the straight-down wrist mode in both solver copies. |
| `robot_state.json` / `robot_command.json` | Runtime memory and emitted command (see above). |
| `old_plan/` | Archived Qwen3-0.6B classifier pipeline. **Historical only; nothing in the active runtime imports it.** |

## Setup

```bash
pip install ollama matplotlib numpy
ollama pull qwen3:8b
```

Ollama (`ollama serve`) is only needed when the parser abstains. The local parser and
local coordinate IK work completely offline. If Ollama or `qwen3:8b` is missing,
`ask_bot()` / `ask_agent_command()` report the exact command to fix and emit `help`,
leaving the arm unchanged.

## Tests

```bash
python tests/test_resolver.py     # 788 checks: parser, coordinate IK, resolver
python tests/test_mind_tools.py   # 57 checks: tool schemas and validation
python tests/test_agent.py        # 22 checks: agent loop with a fake client
```

`tests/test_agent.py` uses a fake client, so it needs neither Ollama nor a model.
See the root `README.md` and `docs/Algorithms.md` for the wider architecture and math.
