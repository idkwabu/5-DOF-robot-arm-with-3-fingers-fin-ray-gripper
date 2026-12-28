# `tests/` — automated checks

This folder contains Python unit/integration-style tests for the software side of Dum-E. Most tests are pure-Python and do not require robot hardware.

## Layout

| Path | Covers |
|---|---|
| `test_robot_arm.py` | Kinematics/geometry: FK/IK round trips, reachability, joint limits, interpolation, gripper geometry and clearance behavior. |
| `test_robot_contract.py` | Shared contract behavior (limits, gripper normalization, replacement retry semantics as applicable). |
| `test_resolver.py` | Language resolver/parser behavior (`mind/mind.py`), bare 2/3-number coordinate IK, labeled `x/y/z`, down-first/auto wrist selection, and command resolution rules. |
| `test_mind_tools.py` | Agent tool handlers: allow-list, argument validation, joint limits, reach/IK round trips and one-motion commands. |
| `test_agent.py` | Ollama tool loop with a fake client: step cap, read-only calls, one-motion guard and error fallback. |
| `test_dume_runtime.py` | Runtime/command handling behavior around the Dum-E app/mind integration. |
| `test_hand_following_gui.py` | Embedded Hand following page lifecycle, camera worker, PNG preview encoding, calibration, pause/resume and simulation-only bridge publishing. |
| `test_simulation_bridge.py` | Stop-event bridge envelope validation and atomic publishing for the MATLAB live follower. |
| `test_keyboard_control.py` | Keyboard jog mapping, clamping, and state-write behavior. |
| `test_keyboard_gui.py` | Keyboard GUI/controller integration behavior. |
| `test_motor_controller.py` | Motor bridge mapping/validation/serial echo parsing (`motor_controller.py`). |
| `test_view_limits.py` | 3D view box/grid/zoom math (`gui/view_limits.py`). |
| `pick_place/` | Pick-and-place sequence, geometry/map, and controller tests. |

## Running tests

From the repo root (using the project venv if present):

```powershell
.\.venv\Scripts\python.exe tests\test_resolver.py
.\.venv\Scripts\python.exe tests\test_mind_tools.py
.\.venv\Scripts\python.exe tests\test_agent.py
.\.venv\Scripts\python.exe -m unittest discover -s tests -p "test_*.py"
.\.venv\Scripts\python.exe -m unittest discover -s tests\pick_place -p "*_test.py"
```

Notes:
- The three `test_*.py` script suites are the fast language-layer checks for `mind/` (see [`../mind/README.md`](../mind/README.md)). `test_agent.py` uses a fake client, so it needs no Ollama server or model download.
- Some tests are named `*_test.py` (especially under `tests/pick_place/`), so run that folder explicitly.
- `pyrightconfig.json` configures static analysis for the repo and excludes `mind/old_plan/`; tests are part of normal maintenance when changing shared math/contracts.
