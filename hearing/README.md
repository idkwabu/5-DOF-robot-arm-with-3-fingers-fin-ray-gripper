# `hearing/`

Placeholder package reserved for future audio/speech input code.

Current state: no runtime modules (empty folder aside from VCS metadata). Voice input is
not wired into the main control flow yet. When speech is added, it should feed transcribed
text into `mind/mind.py` (`ask_agent_command()`), so the same local parser, coordinate IK
and validated tool agent stay the single path to the arm; see
[`../mind/README.md`](../mind/README.md).
