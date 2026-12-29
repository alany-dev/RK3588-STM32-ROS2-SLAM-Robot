## Agent skills

### Issue tracker

Issues and specs live as local markdown files under `.scratch/<feature-slug>/`. See `docs/agents/issue-tracker.md`.

### Domain docs

Single-context layout (`GLOSSARY.md` and `docs/adr/` at the repo root). See `docs/agents/domain.md`.

### Development and validation environment

All code is authored in this local checkout. RK3588 (`cat@192.168.188.6`) is for synced builds, tests and board acceptance via `tools/sync_code_to_board.sh`; GPU (`lj@192.168.188.2`) is for model training and experiments. Before editing code, starting or closing tickets, or treating worktrees/results as delivered, read `docs/development/DEVELOPMENT-ENVIRONMENTS.md`. Worktrees and `.scratch/` are local-only and are not synced; credentials never belong in the repository.
