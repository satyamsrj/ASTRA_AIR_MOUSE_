## graphify

This project has a knowledge graph at graphify-out/ with god nodes, community structure, and cross-file relationships.

Rules:
- For codebase questions, first run `graphify query "<question>"` when graphify-out/graph.json exists. Use `graphify path "<A>" "<B>"` for relationships and `graphify explain "<concept>"` for focused concepts. These return a scoped subgraph, usually much smaller than GRAPH_REPORT.md or raw grep output.
- If graphify-out/wiki/index.md exists, use it for broad navigation instead of raw source browsing.
- Read graphify-out/GRAPH_REPORT.md only for broad architecture review or when query/path/explain do not surface enough context.
- After modifying code, run `graphify update .` to keep the graph current (AST-only, no API cost).

## Project context

Start with `context/README.md` (architecture, safety layers, simulation, hardware, working rules, open issues). Most important rules (full list: `context/working_rules.md`):
- Commit/push only when the user asks; never use `git checkout`/`git stash` on the dirty tree (rollback via `PLANNING_DOCS/patches/`).
- Ask when in doubt; no random actions.
- Nothing goes to the FC and no FC parameter changes without explicit go-ahead; do not add failsafe/radio params to the FC load file (`fc_params/nidar_fc_load.params`).
- Jetson over SSH is read/copy only; no Docker/QEMU in the dev container.
- Never `pkill -f` a pattern that appears in the same command (use `[r]oslaunch`).
- No heavy analysis, builds or repo edits while a sim batch runs; stage edits outside the repo.
- Do not claim results without evidence (run ids, numbers, paths); simulation does not replace hardware tests.
- Keep `TASK_STATUS.md` current; use cheaper models (Haiku monitor, Sonnet implement, Opus review).
