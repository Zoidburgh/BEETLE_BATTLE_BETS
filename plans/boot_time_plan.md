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

## MINI PC FINDING (2026-12-17) — THE BIG ONE
Mini kernel cache = **0 files**: normal launch 96.3/96.0s == --fresh 95.3s.
Every launch recompiles everything. Taichi writes the cache only at program
teardown; a process killed or crashing during shutdown writes NOTHING
(verified headless: compile + os._exit = 0 files; explicit ti.reset() first =
files written). Fix: the game calls ti.reset() itself at the end of a normal
exit (save_kernel_cache_and_exit_marker), and an exit marker
(%LOCALAPPDATA%\BeetleBattle\last_exit.txt) tells the next boot log whether
the last run exited cleanly / died while saving / was killed. Expected mini
warm boot after one clean exit: roughly laptop-like ratio (~1/3 of cold).
Mini cold breakdown: extract_voxels 21.7s, late warmups 13.7s, P4 7.2s,
P2e 6.8s, P2c 6.5s, P1 6.5s.

## SHIPPED CACHE SEED (built 2026-12-17, uncommitted, untested in a real build)
- `BUILD_PLAYTEST.bat`: PyInstaller release build -> launches the BUILT exe
  with `--prewarm-seed` (compiles into dist\BeetleBattle\kernel_cache_seed,
  exits itself at the first title frame = cache saved) -> cleans dev files ->
  optional TEST_SEED -> uploads to the Playtest app (4318480).
- simulation.py `_apply_cache_seed()`: empty player cache + shipped seed ->
  copy before ti.init. Crash guard via seed_state.txt + last_exit.txt: the
  run after seeding must exit cleanly, else the next boot wipes the cache and
  disables seeding for good (normal compile path). Logic tested headless
  (6 scenarios incl. crash -> wipe -> disabled).
- `TEST_SEED.bat`: copies the build to %TEMP% (different install path) and
  runs it with an EMPTY `--cachedir`; boot log must say "SEEDED this launch"
  with a warm-like time. Writes TEST_SEED_HERE.bat into the copy to repeat
  the check on the mini (different CPU).
- OPEN RISKS to verify with TEST_SEED: (1) cache keys might include the
  install path -> seed silently unused (safe, just no speedup); (2) LLVM IR
  from the build CPU on an older player CPU -> the crash guard limits it to
  one crash, then normal compiles. Build the seed on the OLDEST machine if (2)
  ever shows up.

## Ledger
| Date | Change | Laptop boot | Mini boot | Verdict |
|---|---|---|---|---|
| 2026-12-17 | (baseline, Arena Watch clock, partial) | 18.9s | 90.1s | Phase 0 needed |
| 2026-12-17 | Phase 0 tracker, laptop to first title frame | warm 19.1-19.7s, fresh 67.8-68.5s | (pending) | cache stable (5347 files / 90MB, no growth) |
| 2026-12-17 | Explicit cache save at exit (`830b446`) | unchanged | **96.1s -> 19.2s** (cache 0 -> 443 files / 8.2MB; prev exit CLEAN) | **WIN** — mini now matches the laptop warm |
| 2026-12-17 | Dead-warmup sweep + first laptop run WITH the exit save | **19.6s -> 12.7s** (cache 5347 -> 5425 files: the laptop had ALSO stopped saving — cache frozen at 5347 since the newer kernels; they recompiled every launch) | mini **19.2s -> 16.1s** (same 443-file cache = the sweep's own share on the slow PC) | **WIN**, mostly the exit save; sweep's share ~0.6s laptop / ~3s mini |

Remaining warm boot (both PCs ~19s): spread per-kernel cache-load cost; mini
top: per-slot families 1.7s, late warmups 1.5s, P4 1.3s, ti.init 1.3s, P1
1.2s, extract_voxels 1.1s. Next levers per the 2026-12-17 direction (user:
a second wait after pressing start feels bad -> NO title-screen deferral):
fewer/merged warmups (dead/duplicate first), smoother loading bar on cold
runs, ship a pre-warmed cache for first launches (cache_plan.md Phase 2).

**Dead-warmup sweep (2026-12-17, uncommitted):** AST audit (scratchpad
warmup_audit.py: warmup-region calls whose callee has zero call sites outside
the warmup in any module) -> removed warmups of: check_floor_collision
(numpy probe replaced it), calculate_beetle_lowest_point (alias of the
already-warmed lowest_point_kernels[0]), spawn_comet_telegraph /
spawn_comet_trail / check_comet_collision (batched comets replaced them),
clear_beetles_bounded, clear_shadow_layer + place_shadow_kernel (voxel
shadows -> mesh discs); gated behind `not SPRAY_BATCH` (= --oldspray only):
check_spray_voxel_collision_kernel + 7 per-field spray readbacks. ~15 kernel
first-calls fewer. KEPT on purpose: clear_beetles() (grid hygiene — arena
inits only clear floor layers), the numpy-float32 spawn_spray_explosion
variant (mine/bomb callers may pass numpy floats). Expected: modest
(sub-second to ~1s); the remaining time is kernels the game really uses.

**Laptop findings (2026-12-17):** WARM: P2 death/explosion 8.35s (!! — half
its cold 18.0s survives the cache, so ~8s there is NOT cache-served),
pre-warmup module code + ti.init ~3.6s, P0 renderer 1.7s, P1 1.2s, rest <1s
each. COLD: P0 renderer 19.2s + P2 18.0s + late warmups 9.5s + P4 5.0s + P1
4.4s. Loading-bar stall at 10-30% = P0 (bar moves 5%->25% around one 19s
compile on cold runs). Next: P2 sub-marks (P2a-k) to find the uncached 8s.

**P2 sub-marks result:** NO single culprit — the warm 8.4s is spread over
every group (dirty-region extract 2.3s, per-slot families 1.3s, dust/UFO
1.0s, field copies 0.9s, comets 0.8s ...), each ~40-50% of its cold cost.
Consistent with the CPU-backend offline cache storing LLVM IR and still
running machine-code generation per kernel on every launch: the warm cost
is per-KERNEL, so the levers are (a) faster codegen and (b) fewer kernels
up front (Phase 2 title-screen drain). Cold P0 = extract_voxels alone 15.1s
(one giant kernel) = the loading-bar stall.
- Experiment A (2026-12-17): `num_compile_threads` 4 (Taichi default) ->
  os.cpu_count() (8 on laptop). Compile speed only, identical generated
  code. `--compilethreads 4` = old default for A/B. **RESULT: NO-MOVE**
  (fresh 68.5 -> 69.0s, warm 19.3 -> 19.6s). Each kernel compiles serially;
  reverted to the default 4 (flag kept). Do-not-retry.

## FRESH START 300 s -> 104 s (2026-12-29)
- Fresh starts had grown 67 s (2026-12-17) -> 290-320 s. Cause: the sloped floor's drawing. Taichi pastes every helper into every use:
  `_smooth_corner` + floor color + stone texture dozens of times per kernel, and `ti.static(range(n))` writes a loop out n times.
- Fix: `fill_terrain_corners` works out each cell's 4 corners once (`_corner_at`, `_corner_col`), the drawing kernels look them up; plain loops.
  Compile from nothing: extract_voxels 59 -> 17 s, merge_terrain_smooth 85 -> 6, merge_terrain_rects 48 -> 1, emit_terrain_rim 46 -> 4. All: 239 -> 28 s.
  Same tiles (to 0.00002) on all 29 arenas, whole / hole / break / shrunk; rebuild time the same. Check: `combat_audit_tools/terrain_draw_same.py`.
- RULE for new kernels: a helper used more than ~3 times in one kernel = a table or a plain loop, `ti.static(range())` only where it must be.
- MEASURED on the laptop: 104.3 s to the title (was 290-320). ("title done" in the log also counts waiting for SPACE.) Left: extract_voxels 18, floor merge 13, P1 collision 9, P5 shadows 8, P2i 6, first render 6, P4 6, P2c 6, P2e 5, silk 5. Spread out now: no single big one.
- Release: test the shipped cache seed in a real build (above), also on the mini.
