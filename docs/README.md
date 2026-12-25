# `docs/` — technical documents and reports

Project documentation that is more detailed than the top-level README.

## Files

| File | Purpose |
|---|---|
| `Algorithms.md` | Maintainer-facing report of the math and algorithms used across the project (kinematics, IK modes, interpolation, pick/place planning, deterministic language parsing and local coordinate IK, the Ollama tool-agent fallback, control mappings, bridge protocol, verification workflows). |
| `KINEMATICS_FK_IK.txt` | Focused FK/IK derivation note for the current arm/gripper model. |
| `Dum-E_Technical_Overview.docx` | Generated technical overview document. |
| `DUM_E_4DOF_Tai_lieu_ky_thuat.docx` | Vietnamese technical document from an earlier 4-DOF design stage. Historical reference only; it predates the current 5-DOF model and the `mind/` language system. |
| `generate_technical_overview.py` | Script that generates figures and assembles the technical overview Word document from the current hybrid parser/local-IK/tool-agent contract. |

## Current language / brain documentation

The active language system lives in `mind/`: a deterministic local parser (including
local coordinate IK), with an Ollama `qwen3:8b` tool-calling agent only for abstentions.
Start with [`../mind/README.md`](../mind/README.md) for a plain-language walkthrough, then
use these related sources:

| Document | Role |
|---|---|
| `../mind/README.md` | What `mind/` does, step by step, with examples, file map and safety rules. |
| `../mind/agent_system_prompt.txt` | Exact rules and coordinate conventions sent to `qwen3:8b`. |
| `../mind/old_plan/README.md` | Why the Qwen3-0.6B classifier archive is historical only. |
| `../tests/README.md` | The three language-layer suites (`test_resolver.py`, `test_mind_tools.py`, `test_agent.py`). |

## Regenerating the Word overview

```powershell
.\.venv\Scripts\python.exe -m pip install python-docx matplotlib
.\.venv\Scripts\python.exe docs\generate_technical_overview.py
```

The generator renders figures in memory and writes the `.docx` output under `docs/`.
