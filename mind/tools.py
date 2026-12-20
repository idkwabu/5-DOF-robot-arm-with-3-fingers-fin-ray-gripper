"""Typed, validated tools for Dum-E's Ollama agent.

The model never writes files or poses. It names a tool and supplies arguments;
these handlers validate every number, run the deterministic kinematics/state
code, and return JSON results. Motion tools return a command dict that the
calling agent emits through the same contract as the deterministic parser.
"""

from __future__ import annotations

import math
import re
import sys
from pathlib import Path
from typing import Any, Callable

BASE_DIR = Path(__file__).resolve().parent
REPO_ROOT = BASE_DIR.parent
# The repository root must come before mind/ so ``import mind.mind`` resolves
# to this package rather than to mind/mind.py as a top-level module.
for _path in (str(BASE_DIR), str(REPO_ROOT / "movements"), str(REPO_ROOT)):
    if _path in sys.path:
        sys.path.remove(_path)
    sys.path.insert(0, _path)

import robot_arm as ra  # noqa: E402

import mind.mind as mind  # noqa: E402


JOINTS = tuple(mind.ALL_JOINTS)

JOINT_ALIASES = {
    "base": "base", "yaw": "base", "theta_base": "base",
    "joint1": "joint1", "shoulder": "joint1", "j1": "joint1", "first": "joint1",
    "joint2": "joint2", "elbow": "joint2", "j2": "joint2", "second": "joint2",
    "joint3": "joint3", "wrist": "joint3", "wrist pitch": "joint3",
    "j3": "joint3", "third": "joint3",
    "joint4": "gripper_roll", "j4": "gripper_roll", "roll": "gripper_roll",
    "wrist roll": "gripper_roll", "tool roll": "gripper_roll",
    "gripper roll": "gripper_roll", "fourth": "gripper_roll",
    "gripper": "gripper", "fingers": "gripper", "finger": "gripper",
    "hand": "gripper", "closure": "gripper", "opening": "gripper",
}

MOVE_DIRECTIONS = {
    "up": (0.0, 0.0, 1.0),
    "down": (0.0, 0.0, -1.0),
    "front": (1.0, 0.0, 0.0),
    "back": (-1.0, 0.0, 0.0),
    "right": (0.0, 1.0, 0.0),
    "left": (0.0, -1.0, 0.0),
}


def _ok(**fields: Any) -> dict:
    return {"ok": True, **fields}


def _fail(message: str) -> dict:
    return {"ok": False, "error": message}


def _as_number(value: Any, name: str) -> float:
    if isinstance(value, bool):
        raise ValueError(f"{name} must be a number")
    if isinstance(value, (int, float)):
        number = float(value)
    else:
        text = str(value).strip()
        converted = mind._words_to_digits(text)
        match = re.search(r"-?\d+(?:\.\d+)?", converted)
        if match is None:
            raise ValueError(f"{name} must be a number, got {value!r}")
        number = float(match.group(0))
    if not math.isfinite(number):
        raise ValueError(f"{name} must be finite")
    return number


def _joint_name(value: Any) -> str:
    key = str(value).strip().lower().replace("_", " ")
    key = re.sub(r"\s+", " ", key)
    if key in JOINT_ALIASES:
        return JOINT_ALIASES[key]
    raise ValueError(f"unknown joint {value!r}")


def _wrist(value: Any) -> float | str:
    if isinstance(value, str):
        mode = value.strip().lower()
        if mode in {"auto", "down"}:
            return mode
        number = _as_number(mode, "wrist")
    else:
        number = _as_number(value, "wrist")
    lo, hi = mind.JOINT_RANGES["joint3"]
    if not lo <= number <= hi:
        raise ValueError(f"wrist angle must be between {lo} and {hi} degrees")
    return number


def _clean_pose(pose: dict[str, Any]) -> dict[str, float]:
    cleaned: dict[str, float] = {}
    for joint in JOINTS:
        if joint not in pose:
            raise ValueError(f"missing joint {joint}")
        value = mind._normalized_state_value(joint, _as_number(pose[joint], joint))
        lo, hi = mind.JOINT_RANGES[joint]
        if not mind._in_range(value, lo, hi):
            raise ValueError(f"{joint} must be between {lo} and {hi}, got {value}")
        cleaned[joint] = mind._number(value)
    return cleaned


def _move_command(pose: dict[str, float]) -> dict:
    command = mind.resolve_command("move", "default", pose)
    if not mind.is_valid_command(command):
        raise ValueError("the planned pose failed command validation")
    return command


def _state_pose() -> dict[str, float]:
    return mind.load_state()


def _angles_from_state(state: dict[str, float]) -> ra.JointAngles:
    return ra.JointAngles(
        theta_base=state["base"],
        joint1=state["joint1"],
        joint2=state["joint2"],
        joint3=state["joint3"],
        joint4=state["gripper_roll"],
    )


def get_state() -> dict:
    """Return the six joint angles Dum-E currently holds."""
    return _ok(state=_state_pose())


def describe_pose() -> dict:
    """Return the current grip-point position and tool-axis direction."""
    state = _state_pose()
    grip = ra.gripper_pose(
        state["base"], state["joint1"], state["joint2"], state["joint3"],
        ra.DEFAULT_CONFIG, state["gripper"], state["gripper_roll"],
    )
    return _ok(
        state=state,
        grip_point={"x": grip.grip_point.x, "y": grip.grip_point.y, "z": grip.grip_point.z},
        tool_axis=list(grip.axis),
    )


def check_reach(x: Any, y: Any, z: Any, wrist: Any = "auto") -> dict:
    """Check whether a grip-point target is reachable and limit-valid. Never moves."""
    try:
        target = (_as_number(x, "x"), _as_number(y, "y"), _as_number(z, "z"))
        mode = _wrist(wrist)
        wrist_rad = math.radians(-60.0) if isinstance(mode, str) else math.radians(mode)
        geometric = ra.is_reachable(
            *target, ra.DEFAULT_CONFIG, wrist_rad, 0.0
        )
        if not geometric:
            return _ok(reachable=False, limit_valid=False, reason="outside geometric reach")
        pose = ra.solve_ik_limited(
            *target, config=ra.DEFAULT_CONFIG, joint3=mode, opening=0.0
        )
        state = dict(_state_pose(), base=pose.theta_base, joint1=pose.joint1,
                     joint2=pose.joint2, joint3=pose.joint3,
                     gripper_roll=pose.joint4)
        return _ok(reachable=True, limit_valid=True, pose=_clean_pose(state),
                   reason="a limit-valid pose exists")
    except ValueError as exc:
        return _ok(reachable=False, limit_valid=False, reason=str(exc))


def set_joint(joint: Any, degrees: Any) -> dict:
    """Set one named joint to an angle in degrees. Angles are validated."""
    try:
        target = _joint_name(joint)
        value = _as_number(degrees, "degrees")
        if target == "gripper":
            return set_gripper(value)
        lo, hi = mind.JOINT_RANGES[target]
        if not mind._in_range(value, lo, hi):
            return _fail(f"{target} must be between {lo} and {hi}")
        pose = dict(_state_pose(), **{target: mind._number(value)})
        return _ok(state=_clean_pose(pose), command=_move_command(_clean_pose(pose)))
    except ValueError as exc:
        return _fail(str(exc))


def set_gripper(closure: Any) -> dict:
    """Set gripper closure: 0 open, 1 closed; 0..100 is treated as opening percent."""
    try:
        value = mind._normalized_state_value("gripper", _as_number(closure, "closure"))
        if not mind._in_range(value, *mind.JOINT_RANGES["gripper"]):
            return _fail("gripper closure must be between 0 and 1")
        pose = dict(_state_pose(), gripper=mind._number(value))
        return _ok(state=_clean_pose(pose), command=_move_command(_clean_pose(pose)))
    except ValueError as exc:
        return _fail(str(exc))


def move_to(x: Any, y: Any, z: Any, wrist: Any = "auto", elbow_up: Any = True) -> dict:
    """Move the grip point to x/y/z in millimetres using inverse kinematics."""
    try:
        target = (_as_number(x, "x"), _as_number(y, "y"), _as_number(z, "z"))
        mode = _wrist(wrist)
        up = elbow_up if isinstance(elbow_up, bool) else str(elbow_up).lower() in {"true", "yes", "up"}
        state = _state_pose()
        angles = ra.solve_ik_limited(
            *target, config=ra.DEFAULT_CONFIG, joint2_up=up,
            joint3=mode, opening=state["gripper"],
            gripper_roll=state["gripper_roll"],
        )
        pose = _clean_pose(dict(
            state, base=angles.theta_base, joint1=angles.joint1,
            joint2=angles.joint2, joint3=angles.joint3,
            gripper_roll=angles.joint4,
        ))
        return _ok(state=pose, target={"x": target[0], "y": target[1], "z": target[2]},
                   command=_move_command(pose))
    except ValueError as exc:
        return _fail(str(exc))


def move_by(direction: Any, distance_mm: Any) -> dict:
    """Move the grip point by a distance in mm along up/down/front/back/left/right."""
    try:
        key = str(direction).strip().lower()
        if key not in MOVE_DIRECTIONS:
            return _fail(f"direction must be one of {', '.join(sorted(MOVE_DIRECTIONS))}")
        distance = _as_number(distance_mm, "distance_mm")
        state = _state_pose()
        point = ra.forward_kinematics(
            state["base"], state["joint1"], state["joint2"], state["joint3"],
            ra.DEFAULT_CONFIG, state["gripper"], state["gripper_roll"],
        )
        dx, dy, dz = MOVE_DIRECTIONS[key]
        return move_to(
            point.x + dx * distance,
            point.y + dy * distance,
            point.z + dz * distance,
            "auto",
        )
    except ValueError as exc:
        return _fail(str(exc))


def home() -> dict:
    """Park the arm at its remembered home pose."""
    command = mind.resolve_command("home")
    return _ok(state=dict(mind.DEFAULT_STATE), command=command)


def stop() -> dict:
    """Stop the arm where it is."""
    return _ok(command=mind.resolve_command("stop"))


def status() -> dict:
    """Report the remembered pose without moving the arm."""
    return _ok(state=_state_pose(), command=mind.resolve_command("status"))


def help() -> dict:
    """Explain what Dum-E can do without moving the arm."""
    return _ok(message=mind.HELP_TEXT, command=mind.resolve_command("help"))


def pick_and_place(pick_x: Any, pick_y: Any, drop_x: Any, drop_y: Any,
                   ball_radius_mm: Any = 30.0, wrist: Any = "auto") -> dict:
    """Plan the ten-pose pick-and-place sequence. Planning only; does not move."""
    try:
        import movements.pick_place as pp

        spawn = (_as_number(pick_x, "pick_x"), _as_number(pick_y, "pick_y"))
        drop = (_as_number(drop_x, "drop_x"), _as_number(drop_y, "drop_y"))
        radius = _as_number(ball_radius_mm, "ball_radius_mm")
        mode = _wrist(wrist)
        state = _state_pose()
        waypoints = pp.build_sequence(
            spawn, drop,
            ik=ra.solve_ik_limited,
            home_angles=_angles_from_state(state),
            ball_radius=radius,
            joint3=mode,
            config=ra.DEFAULT_CONFIG,
        )
        plan = [
            {"name": wp.name, "pose": pp.pose_from_waypoint(wp)}
            for wp in waypoints
        ]
        return _ok(
            plan=plan,
            message=("Ten waypoints planned. GUI execution is not wired to the "
                     "agent yet; use the Pick & place mode to run this sequence."),
        )
    except (ValueError, ImportError) as exc:
        return _fail(str(exc))


HANDLERS: dict[str, Callable[..., dict]] = {
    "get_state": get_state,
    "describe_pose": describe_pose,
    "check_reach": check_reach,
    "set_joint": set_joint,
    "set_gripper": set_gripper,
    "move_to": move_to,
    "move_by": move_by,
    "home": home,
    "stop": stop,
    "status": status,
    "help": help,
    "pick_and_place": pick_and_place,
}

MOTION_TOOLS = frozenset({"set_joint", "set_gripper", "move_to", "move_by", "home", "stop"})


def _schema(name: str, description: str, properties: dict,
            required: list[str] | None = None) -> dict:
    return {
        "type": "function",
        "function": {
            "name": name,
            "description": description,
            "parameters": {
                "type": "object",
                "properties": properties,
                "required": required or [],
                "additionalProperties": False,
            },
        },
    }


NUMBER = {"type": "number"}
STRING = {"type": "string"}
BOOLEAN = {"type": "boolean"}
WRIST = {
    "type": "string",
    "description": "Wrist mode: 'auto', 'down', or a numeric angle in degrees between -120 and 120.",
}
DIRECTION = {
    "type": "string",
    "enum": sorted(MOVE_DIRECTIONS),
    "description": "World-frame axis: up, down, front, back, left or right.",
}
JOINT = {
    "type": "string",
    "description": "Canonical joint name or alias such as base, shoulder, elbow, wrist, gripper_roll or gripper.",
}

TOOL_SPECS = [
    _schema("get_state", "Read the six joint angles Dum-E currently holds.", {}),
    _schema("describe_pose", "Read the current grip point and tool-axis direction.", {}),
    _schema("check_reach", "Check if a grip-point target is reachable and limit-valid; never moves.",
            {"x": NUMBER, "y": NUMBER, "z": NUMBER, "wrist": WRIST}, ["x", "y", "z"]),
    _schema("set_joint", "Set one named joint to an angle in degrees.",
            {"joint": JOINT, "degrees": NUMBER}, ["joint", "degrees"]),
    _schema("set_gripper", "Set gripper closure, 0 open and 1 closed, or 0..100 opening percent.",
            {"closure": NUMBER}, ["closure"]),
    _schema("move_to", "Move the grip point to an x/y/z target in millimetres using IK. Use this when the user gives coordinates (3 numbers = x,y,z; 2 numbers = x,y and keep current grip Z). Prefer wrist='down' when valid, else 'auto'.",
            {"x": NUMBER, "y": NUMBER, "z": NUMBER, "wrist": WRIST, "elbow_up": BOOLEAN},
            ["x", "y", "z"]),
    _schema("move_by", "Move the grip point by a distance in mm along a world direction.",
            {"direction": DIRECTION, "distance_mm": NUMBER}, ["direction", "distance_mm"]),
    _schema("home", "Park the arm at its home pose.", {}),
    _schema("stop", "Stop the arm where it is.", {}),
    _schema("status", "Report the remembered pose without moving.", {}),
    _schema("help", "Explain what Dum-E can do without moving.", {}),
    _schema("pick_and_place", "Plan a ten-pose pick-and-place sequence; does not move the arm.",
            {"pick_x": NUMBER, "pick_y": NUMBER, "drop_x": NUMBER, "drop_y": NUMBER,
             "ball_radius_mm": NUMBER, "wrist": WRIST},
            ["pick_x", "pick_y", "drop_x", "drop_y"]),
]


def execute(name: str, arguments: dict | None = None) -> dict:
    """Run one allow-listed tool with validated arguments."""
    handler = HANDLERS.get(name)
    if handler is None:
        return _fail(f"unknown tool {name!r}")
    if arguments is None:
        arguments = {}
    if not isinstance(arguments, dict):
        return _fail("tool arguments must be a JSON object")
    try:
        return handler(**arguments)
    except (TypeError, ValueError) as exc:
        return _fail(str(exc))
