"""Ollama tool-calling agent for commands the deterministic parser cannot answer.

The parser stays the fast path. This module is imported lazily, so ordinary
movement commands never start Ollama or load a model.
"""

from __future__ import annotations

import json
import sys
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

BASE_DIR = Path(__file__).resolve().parent
# The repository root must come before mind/ so ``import mind`` resolves to
# this package rather than to mind/mind.py as a top-level module.
for _path in (str(BASE_DIR), str(BASE_DIR.parent)):
    if _path in sys.path:
        sys.path.remove(_path)
    sys.path.insert(0, _path)

import mind.mind as mind  # noqa: E402
from mind import ollama_client, tools  # noqa: E402

SYSTEM_PROMPT = (BASE_DIR / "agent_system_prompt.txt").read_text(encoding="utf-8").strip()
MAX_STEPS = 6


@dataclass
class AgentResult:
    command: dict | None
    text: str
    steps: list[dict] = field(default_factory=list)


def _initial_messages(prompt: str) -> list[dict[str, Any]]:
    state = mind.load_state()
    context = SYSTEM_PROMPT + "\n\nCurrent remembered pose: " + json.dumps(
        state, separators=(",", ":")
    )
    return [
        {"role": "system", "content": context},
        {"role": "user", "content": prompt},
    ]


def _call_arguments(call: Any) -> dict:
    function = getattr(call, "function", None)
    raw = getattr(function, "arguments", {}) if function is not None else {}
    if isinstance(raw, str):
        try:
            parsed = json.loads(raw)
        except json.JSONDecodeError:
            return {}
        raw = parsed if isinstance(parsed, dict) else {}
    return dict(raw) if isinstance(raw, dict) else {}


def _call_name(call: Any) -> str:
    function = getattr(call, "function", None)
    return str(getattr(function, "name", ""))


def run_agent(prompt: str, client: Any | None = None) -> AgentResult:
    """Run one agent turn. Returns at most one motion command."""
    client = client if client is not None else ollama_client.ready_client()
    messages = _initial_messages(prompt)
    steps: list[dict] = []
    command: dict | None = None
    motion_used = False

    for _ in range(MAX_STEPS):
        response = ollama_client.chat(client, messages, tools=tools.TOOL_SPECS)
        message = getattr(response, "message", None)
        calls = list(getattr(message, "tool_calls", None) or [])
        content = str(getattr(message, "content", "") or "").strip()

        if not calls:
            return AgentResult(command=command, text=content, steps=steps)

        assistant_call = {
            "role": "assistant",
            "content": content,
            "tool_calls": [
                call.model_dump() if hasattr(call, "model_dump") else {"function": vars(call)}
                for call in calls
            ],
        }
        messages.append(assistant_call)

        for call in calls:
            name = _call_name(call)
            arguments = _call_arguments(call)
            if name in tools.MOTION_TOOLS and motion_used:
                result = tools._fail(
                    "only one motion tool is allowed per request; ask separately for more"
                )
            else:
                result = tools.execute(name, arguments)
            if result.get("ok") and name in tools.MOTION_TOOLS:
                emitted = result.get("command")
                if emitted is not None:
                    command = emitted  # type: ignore[assignment]
                    motion_used = True
            steps.append({"tool": name, "arguments": arguments, "result": result})
            messages.append({
                "role": "tool",
                "content": json.dumps(result, separators=(",", ":")),
            })

    return AgentResult(
        command=command,
        text="I reached the tool step limit; nothing further was changed.",
        steps=steps,
    )
