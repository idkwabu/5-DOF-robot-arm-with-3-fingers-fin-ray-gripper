"""Standalone Qwen3 Ollama chatbot.

Kept as a useful CLI and as a thin consumer of the shared Ollama client used by
Dum-E's tool agent.
"""

from __future__ import annotations

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))

try:
    import ollama
except ImportError:
    print("The Ollama Python package is not installed. Run: pip install ollama", file=sys.stderr)
    raise SystemExit(1) from None

from mind.ollama_client import (
    DEFAULT_MODEL,
    OllamaError,
    ready_client,
    start_ollama,
)

ChatbotError = OllamaError  # backwards-compatible name
MODEL_NAME = DEFAULT_MODEL
SYSTEM_PROMPT = "You are a helpful assistant. Answer clearly and concise."
REQUEST_TIMEOUT_SECONDS = 300.0
MAX_HISTORY_MESSAGES = 20
EXIT_COMMANDS = frozenset({"byr", "bye", "exit", "quit"})


def _configure_output() -> None:
    for stream in (sys.stdout, sys.stderr):
        if hasattr(stream, "reconfigure"):
            stream.reconfigure(encoding="utf-8", errors="replace")


def is_exit_command(message: str) -> bool:
    normalized = " ".join(message.casefold().split()).strip(".!?")
    return normalized in EXIT_COMMANDS


def request_reply(client: ollama.Client, history: list[dict[str, str]],
                  user_message: str) -> str:
    messages = [
        {"role": "system", "content": SYSTEM_PROMPT},
        *history,
        {"role": "user", "content": user_message},
    ]
    try:
        stream = client.chat(
            model=MODEL_NAME,
            messages=messages,
            stream=True,
            think=False,
            keep_alive="10m",
            options={"temperature": 0.7},
        )
        parts: list[str] = []
        print("Qwen: ", end="", flush=True)
        for chunk in stream:
            content = getattr(getattr(chunk, "message", None), "content", None)
            if isinstance(content, str) and content:
                parts.append(content)
                print(content, end="", flush=True)
    except KeyboardInterrupt:
        print("\nGeneration cancelled.")
        raise
    except Exception as exc:
        print()
        raise OllamaError(f"Ollama request failed: {exc}") from exc
    answer = "".join(parts).strip()
    if not answer:
        print()
        raise OllamaError("The model returned an empty response. Please try again.")
    print()
    history.extend([
        {"role": "user", "content": user_message},
        {"role": "assistant", "content": answer},
    ])
    if len(history) > MAX_HISTORY_MESSAGES:
        del history[:-MAX_HISTORY_MESSAGES]
    return answer


def run_chatbot() -> int:
    print("Checking Ollama server...")
    try:
        start_ollama()
        client = ready_client(MODEL_NAME, REQUEST_TIMEOUT_SECONDS)
    except OllamaError as exc:
        print(f"Error: {exc}", file=sys.stderr)
        return 1
    print(f"Chatbot ready. Model: {MODEL_NAME}")
    print("Type 'exit', 'quit', or 'bye' to stop.")
    history: list[dict[str, str]] = []
    while True:
        try:
            user_message = input("\nYou: ").strip()
        except (EOFError, KeyboardInterrupt):
            print("\nGoodbye!")
            return 0
        if not user_message:
            continue
        if is_exit_command(user_message):
            print("Qwen: Goodbye!")
            return 0
        try:
            request_reply(client, history, user_message)
        except KeyboardInterrupt:
            continue
        except OllamaError as exc:
            print(f"Error: {exc}", file=sys.stderr)
        except Exception as exc:
            print(f"Unexpected error: {exc}", file=sys.stderr)


def main() -> int:
    _configure_output()
    try:
        return run_chatbot()
    except KeyboardInterrupt:
        print("\nDum-E: Goodbye!")
        return 0
    except Exception as exc:
        print(f"Unexpected startup error: {exc}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
