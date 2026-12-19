# `mind/old_plan/` — retired Qwen3-0.6B classifier pipeline

This folder is an archive of the original language system: a closed-set classifier that
mapped every prompt to one of 13 direction presets via a fine-tuned Qwen3-0.6B model.
It is kept for reference only. **Nothing in the active runtime imports it.**

## What is here

| File | Old role |
|---|---|
| `generate_robot_dataset.py` | Expanded seed phrases into training/holdout JSONL files. |
| `robot_dataset*.jsonl` | 3990 training rows, 480 validation rows, 1716 holdout rows. |
| `system_prompt.txt` | The classifier's action/direction contract, embedded in every row. |
| `train_robot.py` | QLoRA fine-tuning of Qwen3-0.6B. |
| `merge_robot.py` | Merged the adapter into a standalone model. |
| `verify_model.py` | Accuracy and prompt-staleness checks. |
| `dum-e-qwen3-robot/` | The committed LoRA adapter and tokenizer. |
| `dum-e-qwen3-merged/` | Generated merged weights, if present (gitignored here). |
| `Dum-E.spec` | PyInstaller spec that bundled the CLI but no model. |
| `README-DUM-E.txt` | The old parser/resolver reference. |
| `Dum-E.py.ollama-gui.bak` | Untracked backup of a previous GUI revision. |

## Why it was retired

The classifier could only choose a preset; it could not reason about coordinates,
interpret angles, inspect the current pose or call code. A full retrain also regressed
because two status seeds overlapped with `help` phrasing. The active brain is now a
hybrid: `mind/mind.py` keeps the deterministic fast path, and `mind/agent.py` runs an
Ollama `qwen3:8b` tool-calling loop with validated handlers in `mind/tools.py`.

Do not use these scripts to rebuild runtime behaviour. See `mind/README.md` and the
root `README.md` for the current architecture.
