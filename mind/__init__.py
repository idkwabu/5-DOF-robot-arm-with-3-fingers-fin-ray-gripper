"""Dum-E's brain package.

The deterministic parser and state helpers live in :mod:`mind.mind`; the Ollama
tool agent lives in :mod:`mind.agent`. Re-exporting the parser API keeps older
``import mind`` callers working while allowing real submodules such as
``mind.agent`` to be imported from the same name.
"""

from .mind import *  # noqa: F401,F403
