"""Unit tests for the validated tool layer used by Dum-E's Ollama agent."""

import sys
import tempfile
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]
if str(REPO_ROOT) in sys.path:
    sys.path.remove(str(REPO_ROOT))
sys.path.insert(0, str(REPO_ROOT))

from mind import mind as brain  # noqa: E402
from mind import tools  # noqa: E402

MOVEMENTS_DIR = REPO_ROOT / "movements"
if str(MOVEMENTS_DIR) not in sys.path:
    sys.path.insert(0, str(MOVEMENTS_DIR))
import robot_arm as ra  # noqa: E402

FAILURES = []
CHECKS = 0


def check(label, actual, expected):
    global CHECKS
    CHECKS += 1
    if actual != expected:
        FAILURES.append(f"{label}\n     expected: {expected}\n     actual:   {actual}")


def check_true(label, value):
    check(label, bool(value), True)


def test_read_only_tools_do_not_move():
    for name in ("get_state", "describe_pose", "check_reach"):
        result = tools.execute(name, {"x": 500, "y": 0, "z": 200} if name == "check_reach" else {})
        check_true(f"{name} succeeds", result.get("ok") is True)
        check_true(f"{name} emits no motion command", "command" not in result)

    result = tools.execute("describe_pose")
    grip = result["grip_point"]
    check_true("grip point has three coordinates", set(grip) == {"x", "y", "z"})


def test_invalid_arguments_are_rejected():
    result = tools.set_joint("not-a-joint", 45)
    check_true("unknown joint is rejected", result.get("ok") is False)
    check_true("unknown joint has an error", "error" in result)

    result = tools.set_joint("joint1", 200)
    check_true("out-of-range angle is rejected", result.get("ok") is False)

    result = tools.set_gripper(110)
    check_true("impossible gripper percentage is rejected", result.get("ok") is False)

    result = tools.move_to(0, 0, 0, wrist="sideways")
    check_true("unknown wrist mode is rejected", result.get("ok") is False)

    result = tools.move_by("sideways", 10)
    check_true("unknown direction is rejected", result.get("ok") is False)

    result = tools.execute("not_a_tool", {})
    check_true("unknown tool is rejected", result.get("ok") is False)


def test_word_numbers_and_percent_gripper():
    result = tools.set_joint("elbow", "ninety")
    check_true("word-number angle works", result.get("ok") is True)
    check("word-number angle value", result["state"]["joint2"], 90)

    result = tools.set_gripper("50")
    check_true("percent opening works", result.get("ok") is True)
    check("50 percent opening becomes 0.5 closure", result["state"]["gripper"], 0.5)


def test_reach_and_ik_round_trip():
    target = (500.0, 0.0, 200.0)
    reach = tools.check_reach(*target)
    check_true("a normal target is reachable", reach.get("ok") and reach["reachable"])

    far = tools.check_reach(5000, 0, 200)
    check_true("a far target is unreachable", far.get("ok") and not far["reachable"])

    moved = tools.move_to(*target)
    check_true("move_to succeeds", moved.get("ok") is True)
    check_true("move_to emits a valid command", brain.is_valid_command(moved["command"]))
    state = moved["state"]
    point = ra.forward_kinematics(
        state["base"], state["joint1"], state["joint2"], state["joint3"],
        ra.DEFAULT_CONFIG, state["gripper"], state["gripper_roll"],
    )
    for axis, expected in zip("xyz", target):
        check_true(f"IK reaches {axis}", abs(getattr(point, axis) - expected) < 1.0)


def test_motion_tools_emit_valid_commands():
    for name, arguments in (
        ("set_joint", {"joint": "shoulder", "degrees": 45}),
        ("set_gripper", {"closure": 0.25}),
        ("home", {}),
        ("stop", {}),
        ("status", {}),
        ("help", {}),
    ):
        result = tools.execute(name, arguments)
        check_true(f"{name} succeeds", result.get("ok") is True)
        command = result.get("command")
        check_true(f"{name} emits a command", command is not None)
        if command is not None:
            check_true(f"{name} command is valid", brain.is_valid_command(command))


def test_tool_registry_is_an_allow_list():
    check("tool count", len(tools.TOOL_SPECS), len(tools.HANDLERS))
    for name in tools.HANDLERS:
        check_true(f"{name} has a schema",
                   any(spec["function"]["name"] == name for spec in tools.TOOL_SPECS))
    check_true("motion set is a subset of handlers", tools.MOTION_TOOLS <= set(tools.HANDLERS))


def main():
    with tempfile.TemporaryDirectory() as tmp:
        original = brain.STATE_FILE
        brain.STATE_FILE = Path(tmp) / "robot_state.json"
        brain.ensure_state_file()
        try:
            for name, function in sorted(globals().items()):
                if name.startswith("test_") and callable(function):
                    function()
        finally:
            brain.STATE_FILE = original
    print(f"{CHECKS} checks run, {len(FAILURES)} failed")
    for failure in FAILURES:
        print(f"  FAIL {failure}")
    return 1 if FAILURES else 0


if __name__ == "__main__":
    raise SystemExit(main())
