# Boot Time Plan (2026-12-17)

**Goal:** game launch -> playable arena noticeably faster, on BOTH machines,
with **zero gameplay change** (no kernel logic edits, no removed warmups that
would bring back mid-match compile hitches). Successor to `cache_plan.md`
(that plan = no hitches DURING play; this one = less waiting BEFORE play).

## What we know (no boot tracker exists yet — only console `[Timing]` prints)
- Arena Watch clock (starts mid-file, ~line 6500, so it EXCLUDES imports,
  ti.init and the early kernel definitions) to "title transition done":
  **laptop 18.9s, mini PC 90.1s** (both --lanhost/--lanjoin, title
  auto-advances). The mini is ~5x slower — mostly compile-bound CPU work.
- The arc since the last startup look added MANY warmups (first-use compile
  fixes: per-slot kernel families, field accessors, to/from_numpy per field,
  dirty-region extract, batched spray, geo upload kernels...). Each one moved
  a mid-match hitch into the load — the right trade, but it adds up.
- Offline kernel cache (`%LOCALAPPDATA%\BeetleBattle\taichi_cache`, policy
  never) should make warm launches fast. **Unverified on the mini**: a 90s
  warm boot smells like cache misses (written only on a clean exit; a killed
  process or changed kernels = recompile). Must measure, not assume.
- Not compiled-and-cached: Python-scope field accessors and to/from_numpy
  copy kernels (memory notes) — those may recompile EVERY launch regardless.

## Phase 0 — Boot timeline (measure first; zero gameplay effect)
**STATUS 2026-12-17: BUILT (uncommitted), awaiting runs.** 33 `boot_mark()`
checkpoints (top of beetle_physics.py; module code split at section headers,
warmup Phases 0-10, gc, arena warmups, main-loop entry, first title frame,
title done). Writes `boot_log.txt` (each launch) + appends `boot_history.csv`
(one row per launch: to_title, to_playable, LAN wait excluded, kernel-cache
files/MB at boot, --fresh flag); perf logs get a "Boot Timeline" section.
Note `--fresh` = offline_cache off for that run only (doesn't wipe the cache).
- `boot_mark(name)` at ~25 milestones from process start (imports, ti.init,
  simulation import, each warmup Phase 0-9 block, arena warmups, background,
  first title frame, title done). Record wall time + delta.
- Auto-write `boot_log.txt` at the first title frame (no button press) and
  include a "Boot Timeline" section in every perf log.
- Cache evidence: kernel-cache dir file count + total size at boot start and
  at exit (grows every run = something recompiles every run).
- Runs to collect (both machines): (a) normal launch x2 in a row (warm),
  (b) one `--fresh` launch (cold = what a new Steam player gets).
- Output: a ranked table "where the seconds go" per machine, warm vs cold.

## Phase 1 — Free wins (decide from Phase 0 data; each verified by re-timing)
1. **Make the cache actually stick.** If warm != fast on the mini: check the
   dump happens (clean exit path, Steam/LAN shutdown not killing the process,
   lock), and that kernel arg types are stable so cached variants are reused.
2. **Delete dead warmups** — warmups of kernels nothing calls anymore (we
   already hit two: `update_ball_physics`, `check_ball_beetle_collision_kernel`).
   Pure load-time cost, zero gameplay effect.
3. **Dedupe repeated warmups** (same kernel+arg types warmed twice).
4. **Python-side boot work** (big Python loops / table builds / numpy staging
   at import) — vectorize; outputs must be byte-identical (assert in a test).

## Phase 2 — Load during the title screen (perceived time; gameplay identical)
The title screen idles waiting for a key press / auto-advance. Move the
warmups that are only needed AT MATCH TIME (hazards, weapons, ball modes,
4-slot families, network paths) into a queue drained a few per title frame.
- Hard guarantee: when the match starts, any undrained warmups run
  synchronously first — so a match can NEVER start with a cold kernel
  (gameplay + no-hitch guarantee unchanged; worst case = today's timing).
- Keep everything the title/arena render needs in the up-front load.
- Risk: title-screen frame drops while draining — budget ~1-2 warmups per
  frame, measure the title FPS.

## Phase 3 — Compile throughput (only if Phase 0 says compile dominates)
- Taichi compile config (`num_compile_threads`, LLVM opt level for rarely-hot
  kernels) — must A/B physics/render frame times afterwards: a slower
  compiled kernel IS a gameplay regression on the mini. Reject if any
  in-match timing worsens.
- Ship a pre-warmed cache (cache_plan.md Phase 2) for Steam builds — first
  launch for new players.

## Rules
- Every change is re-timed against the Phase 0 baseline on BOTH machines and
  logged here (date, change, before -> after, verdict).
- No warmup is removed unless proven dead; no hitch may return (spike log
  must stay clean in a 2-PC session after each phase).
- Out of scope: AOT compilation (cache_plan.md: incompatible with our
  dynamic kernel factories).

## Ledger
| Date | Change | Laptop boot | Mini boot | Verdict |
|---|---|---|---|---|
| 2026-12-17 | (baseline, Arena Watch clock, partial) | 18.9s | 90.1s | Phase 0 needed |
