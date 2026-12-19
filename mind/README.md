# `mind/` — Dum-E's brain

The brain is a hybrid of a deterministic parser and an Ollama tool-using agent.

```
prompt
  |
  +-- build_local_command()  --> command      (fast path, no Ollama)
  |
  +-- agent.run_agent()       --> tool calls  --> validated handlers
                                            --> one motion command
```

## Files

| File | Role |
|---|---|
| `mind.py` | Parser, resolver, state files, CLI (`ask_bot`) and GUI adapter (`ask_agent_command`). |
| `__init__.py` | Makes `mind` a package so `mind.agent` / `mind.tools` can be imported. |
| `agent.py` | Ollama tool loop: six-step cap, structured tool results, one-motion guard. |
| `tools.py` | Allow-listed typed handlers; every argument validated before deterministic code runs. |
| `ollama_client.py` | Server bootstrap, model check and chat wrapper (`qwen3:8b`). |
| `agent_system_prompt.txt` | Role, safety rules, degree/coordinate conventions and reference frame. |
| `models/qwen3_8b.py` | Standalone chatbot CLI built on the shared client. |
| `robot_state.json` / `robot_command.json` | Runtime state and the emitted command contract. |
| `verify_kinematics_down.py` | Checks the straight-down wrist mode in both solver copies. |
| `old_plan/` | Archived Qwen3-0.6B classifier. Historical only; never imported. |

## Requirements

```bash
pip install ollama matplotlib numpy
ollama pull qwen3:8b
```

Ollama must be running (`ollama serve`). The parser path works without it. If Ollama
or the model is missing, `ask_bot()` / `ask_agent_command()` report the exact fix and
emit `help`, leaving the arm unchanged.

## Agent loop

1. `agent._initial_messages()` injects the system prompt and the current remembered pose.
2. `ollama_client.chat()` calls `qwen3:8b` with `tools=TOOL_SPECS`, `think=False`,
   `temperature=0`, `keep_alive="10m"`.
3. Each tool call is dispatched through `tools.execute()`. Results are JSON
   (`{"ok": true, ...}` or `{"ok": false, "error": ...}`) appended as `role="tool"`.
4. A motion tool emits a command built by `mind.resolve_command()`. Only the **first
   successful** motion in a request is emitted; later motions are rejected with an error.
5. The loop ends on a plain text reply or after `MAX_STEPS` (6). If no motion was emitted,
   callers fall back to `help`.

## Tools

| Tool | Motion? | Notes |
|---|---|---|
| `get_state` | no | Six remembered joint values. |
| `describe_pose` | no | FK grip point and tool axis. |
| `check_reach` | no | Geometric + limit validity of an x/y/z target. |
| `set_joint` | yes | Joint aliases (`elbow`, `j2`, `shoulder`...) and word numbers accepted. |
| `set_gripper` | yes | Normalized closure 0..1 or legacy 0..100 opening percent. |
| `move_to` | yes | IK for a grip-point target; `wrist` = `auto`, `down` or degrees. |
| `move_by` | yes | FK from current pose, world-axis offset, then IK. |
| `home`, `stop`, `status`, `help` | yes / no | Control commands. |
| `pick_and_place` | no | Plans ten waypoints; run them from the GUI's Pick & place mode. |

Angles are degrees. Coordinates are millimetres in the world frame: `+X` front, `+Y`
left, `+Z` up. Gripper closure is `0` open and `1` closed. The JSON schemas constrain
`wrist` to `auto`, `down` or numeric degrees and `move_by` direction to the six world
axes, so the model cannot invent values such as `wrist="palm"`.

The model may put numbers in tool arguments, but it never writes `robot_command.json`
or `robot_state.json` itself. Every value is checked against
`core.robot_contract.JOINT_LIMITS`; spatial targets go through `is_reachable()` and
`solve_ik_limited()`. A rejected value is fed back as an error so the model can correct
itself.

## Tests

```bash
python tests/test_resolver.py
python tests/test_mind_tools.py
python tests/test_agent.py
```

`tests/test_agent.py` uses a fake client, so it needs no Ollama server or model.
