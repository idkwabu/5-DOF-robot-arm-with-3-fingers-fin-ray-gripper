"""Shared Ollama bootstrap and chat helper for Dum-E's agent.

The deterministic parser never touches this module. It is imported lazily only
when a command needs the reasoning agent.
"""

from __future__ import annotations

import shutil
import subprocess
import time
import urllib.request
from typing import Any

import ollama

OLLAMA_URL = "http://localhost:11434"
DEFAULT_MODEL = "qwen3:8b"
STARTUP_TIMEOUT_SECONDS = 15.0


class OllamaError(RuntimeError):
    """Ollama is unavailable or the requested model is not installed."""


def is_ollama_running() -> bool:
    try:
        with urllib.request.urlopen(f"{OLLAMA_URL}/api/tags", timeout=5) as response:
            return response.status == 200
    except Exception:
        return False


def start_ollama() -> None:
    if is_ollama_running():
        return
    path = shutil.which("ollama")
    if path is None:
        raise OllamaError(
            "Ollama is not running and its executable was not found. "
            "Install Ollama, then run 'ollama serve'."
        )
    flags = getattr(subprocess, "CREATE_NO_WINDOW", 0)
    try:
        subprocess.Popen(
            [path, "serve"], stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL, creationflags=flags,
        )
    except OSError as exc:
        raise OllamaError(f"Ollama could not be started: {exc}") from exc
    deadline = time.monotonic() + STARTUP_TIMEOUT_SECONDS
    while time.monotonic() < deadline:
        if is_ollama_running():
            return
        time.sleep(0.5)
    raise OllamaError(
        "Ollama did not become ready in time. Run 'ollama serve' and check its logs."
    )


def ensure_model_installed(client: ollama.Client, model: str = DEFAULT_MODEL) -> None:
    try:
        models = client.list().models
    except Exception as exc:
        raise OllamaError(f"Could not list Ollama models: {exc}") from exc
    installed = {
        item.model for item in models
        if isinstance(getattr(item, "model", None), str)
    }
    if model not in installed:
        raise OllamaError(
            f"Model '{model}' is not installed. Run: ollama pull {model}"
        )


def ready_client(model: str = DEFAULT_MODEL, timeout: float = 120.0) -> ollama.Client:
    """Ensure the server and model are ready, then return a chat client."""
    start_ollama()
    client = ollama.Client(host=OLLAMA_URL, timeout=timeout)
    ensure_model_installed(client, model)
    return client


def chat(client: ollama.Client, messages: list[dict[str, Any]], *,
         model: str = DEFAULT_MODEL, tools: list[dict] | None = None,
         options: dict | None = None, stream: bool = False,
         think: bool = False) -> Any:
    """Thin wrapper around ollama.Client.chat with Dum-E's defaults."""
    return client.chat(
        model=model,
        messages=messages,
        tools=tools,
        stream=stream,
        think=think,
        keep_alive="10m",
        options=options or {"temperature": 0},
    )
