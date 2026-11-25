# Claude Code context for griplab

@AGENTS.md

All project rules live in AGENTS.md. Do not duplicate them here. Claude-specific additions:

- Use the superpowers skills as the plan directs: test-driven development for each task, verification before completion before any "done" claim, and subagent-driven development or executing-plans to run the plan.
- Run the Commands block from AGENTS.md through the Bash tool (Git Bash), never the PowerShell tool. Its `cd`/`PY=`/`export` lines are POSIX.
- Use `$PY`, never the system Python (3.13). The system Python has no OpenSim, so OpenSim tests would skip.
- Quote paths: they contain spaces.
- Michael prefers plain-language explanations of the engineering. Give the meaning of a result, not only its numbers.
