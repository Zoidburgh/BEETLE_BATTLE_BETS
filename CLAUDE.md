# Claude Code Rules for This Project

## Git Rules

- **NEVER push to GitHub automatically** - Only push when the user explicitly says "push" or "push to github"
- **LOCAL CHECKPOINT COMMITS are allowed** (changed 2026-12-23, user's choice): commit on your own after each important, verified change (compile-checked + offline checks passed) so any step can be traced and undone with git. No need to ask first. Never push without being told. Keep commit messages clear enough to find a step later.
- Code edits made by scripts are NOT covered by Claude Code's rewind - git commits are the safety net, so don't leave important work uncommitted for long.
- Before every commit: run `git status`/`git diff --stat` and confirm the diff contains ONLY your intended changes (two-context stale-file sweeps have silently reverted other sessions' work twice). Never commit `perf_log.txt` or `BUILD_PLAYTEST.bat`.
- Never run background tests/heavy scripts while the user is playing the game (they compete for memory/CPU; killed game runs lose the kernel cache).

## No band-aids

- **If you even CONSIDER a band-aid fix, STOP and ask the user first** (user, 2026-12-27). Say that it is one, what the real cause is, and what the real fix would take. Never just build it. Band-aids are e.g. immunity timers, pins, caps, special cases for one situation, or turning a number far past what it means. Find and fix the root cause of the whole system, checked with numbers.
