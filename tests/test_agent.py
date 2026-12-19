"""Agent-loop tests with a fake Ollama client (no server or model needed)."""

import sys
import tempfile
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]
if str(REPO_ROOT) in sys.path:
    sys.path.remove(str(REPO_ROOT))
sys.path.insert(0, str(REPO_ROOT))

from mind import agent  # noqa: E402
from mind import mind as brain  # noqa: E402

FAILURES = []
CHECKS = 0


def check(label, actual, expected):
    global CHECKS
    CHECKS += 1
    if actual != expected:
        FAILURES.append(f"{label}\n     expected: {expected}\n     actual:   {actual}")


def check_true(label, value):
    check(label, bool(value), True)


class FakeFunction:
    def __init__(self, name, arguments):
        self.name = name
        self.arguments = arguments

    def model_dump(self):
        return {"name": self.name, "arguments": self.arguments}


class FakeToolCall:
    def __init__(self, name, arguments):
        self.function = FakeFunction(name, arguments)

    def model_dump(self):
        return {"function": self.function.model_dump()}


class FakeMessage:
    def __init__(self, calls=None, content=""):
        self.tool_calls = calls or []
        self.content = content


class FakeResponse:
    def __init__(self, calls=None, content=""):
        self.message = FakeMessage(calls, content)


def call(name, **arguments):
    return FakeToolCall(name, arguments)


class FakeClient:
    def __init__(self, responses):
        self.responses = list(responses)
        self.requests = []

    def chat(self, **kwargs):
        self.requests.append(kwargs)
        if not self.responses:
            raise AssertionError("the agent made an unexpected extra chat request")
        return self.responses.pop(0)


def run(responses, prompt="put the gripper at x=500, y=0, z=200"):
    client = FakeClient(responses)
    return agent.run_agent(prompt, client=client), client


def test_read_then_move():
    result, client = run([
        FakeResponse(calls=[call("get_state")]),
        FakeResponse(calls=[call("move_to", x=500, y=0, z=200)]),
        FakeResponse(content="The gripper is at the requested point."),
    ])
    check_true("the agent emitted a command", result.command is not None)
    if result.command is not None:
        check_true("the agent command is valid", brain.is_valid_command(result.command))
    check("two tools were executed", len(result.steps), 2)
    check("three chat turns", len(client.requests), 3)
    check("final text is kept", result.text, "The gripper is at the requested point.")
    check_true("tools were advertised",
               all("tools" in request for request in client.requests))


def test_invalid_arguments_are_corrected():
    result, _ = run([
        FakeResponse(calls=[call("move_to", x="abc", y=0, z=200)]),
        FakeResponse(calls=[call("move_to", x=500, y=0, z=200)]),
        FakeResponse(content="Done."),
    ])
    check_true("the first call failed", result.steps[0]["result"].get("ok") is False)
    check_true("the model corrected itself", result.steps[1]["result"].get("ok") is True)
    check_true("a command was emitted after correction", result.command is not None)


def test_only_one_motion_per_request():
    result, _ = run([
        FakeResponse(calls=[call("move_to", x=500, y=0, z=200)]),
        FakeResponse(calls=[call("set_joint", joint="joint1", degrees=45)]),
        FakeResponse(content="I stopped after the first motion."),
    ])
    check_true("the first motion was applied", result.steps[0]["result"].get("ok") is True)
    check_true("the second motion was blocked", result.steps[1]["result"].get("ok") is False)
    check_true("the error explains the limit",
               "one motion" in result.steps[1]["result"].get("error", ""))
    check("only one step emitted a command", len([s for s in result.steps if "command" in s["result"]]), 1)


def test_step_cap():
    responses = [FakeResponse(calls=[call("get_state")]) for _ in range(agent.MAX_STEPS + 2)]
    result, client = run(responses)
    check("the loop stops at the cap", len(result.steps), agent.MAX_STEPS)
    check("no extra chat turns", len(client.requests), agent.MAX_STEPS)
    check_true("the user is told about the cap", "step limit" in result.text)
    check_true("no command was emitted", result.command is None)


def test_no_tool_leaves_arm_unchanged():
    result, _ = run([FakeResponse(content="I cannot interpret that request.")])
    check_true("plain text carries no command", result.command is None)
    check("plain text is returned", result.text, "I cannot interpret that request.")


def test_gui_adapter_falls_back_to_help():
    original = agent.run_agent
    try:
        agent.run_agent = lambda prompt: agent.AgentResult(None, "No tool used.")
        command = brain.ask_agent_command("tell me a joke")
        check("no-tool agent result becomes help", command["action"], "help")

        agent.run_agent = lambda prompt: (_ for _ in ()).throw(RuntimeError("offline"))
        command = brain.ask_agent_command("put the gripper at 500, 0, 200")
        check("agent failure becomes help", command["action"], "help")

        def forbidden(prompt):
            raise AssertionError("the parser should have answered locally")

        agent.run_agent = forbidden
        command = brain.ask_agent_command("turn left")
        check("parser path never calls the agent", command["action"], "turn")
    finally:
        agent.run_agent = original


def main():
    with tempfile.TemporaryDirectory() as tmp:
        original_state = brain.STATE_FILE
        brain.STATE_FILE = Path(tmp) / "robot_state.json"
        brain.ensure_state_file()
        try:
            for name, function in sorted(globals().items()):
                if name.startswith("test_") and callable(function):
                    function()
        finally:
            brain.STATE_FILE = original_state
    print(f"{CHECKS} checks run, {len(FAILURES)} failed")
    for failure in FAILURES:
        print(f"  FAIL {failure}")
    return 1 if FAILURES else 0


if __name__ == "__main__":
    raise SystemExit(main())
