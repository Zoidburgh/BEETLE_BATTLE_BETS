# Dirty-Region Extract Plan (perf_plan.md candidate #12)

Status: **IMPLEMENTED 2026-12-09** (same day as planned) — Phases 0-3 all landed
in one pass; kernels JIT-verified headless (_extract_smoke_test.py). Awaiting
user audit tour + perf A/B. Default ON; `--fullextract` reverts; `--extractaudit`
machine-verifies.

## Phase 0 audit results (2026-12-09, two-agent sweep — full tables in the
## session, key conclusions here)

- **simulation.py (110 writes): ALL floor-type or arena-build.** Live writers
  are only the 12 arena floor kernels (CONCRETE y=33 slab), bowl ring
  (SLIPPERY), goal-pit clears. STEEL/GOAL writers = dead code (cathedral/
  fortress/colosseum/golden-gate sculptures, no callers). **Zero live static
  non-floor voxels in normal play** — static index is empty insurance.
- **beetle_physics.py (68 writes incl. the nested-bracket one at
  clear_dirty_voxels).** Live DYNAMIC stampers: per-slot beetle kernels
  (vtypes via voxel_owner table), render_ball_fast (16/17, 71-74),
  place_ladybug_kernel (35-39), place_ufo_kernel + beam (45-49),
  render_score_digit (23/24, billboarded+bounce-scaled every frame),
  render_referee_beam (borrows 23/24, freeform spiral after goals).
  STATIC: title/loading text (40-44) — title states use full path anyway.
  DEAD: place_beetle_rotated, assembly grid stampers, place_shadow_kernel
  (shadows = mesh discs), clear_shadow_layer. beetle_controls.py /
  beetle_rotation.py are standalone prototypes, not imported.
- Digit clear boxes (copied as window boxes): blue x88-103 y43-84 z56-71,
  red x24-39 (same y/z). Beetle worst extent: giraffe +25 fwd / -14 rear /
  +24 up (clear_beetles_bounded uses margin 26/23).

## As-implemented design notes (deltas from the original sketch)

1. **Static CACHE became a static INDEX of cells**: it stores only (i,j,k) of
   static-class cells at build time; every frame re-READS voxel_type + color
   live at those cells. Deletions/type-changes/color-changes (ice, pickers,
   flashes) self-correct with zero invalidation; only ADDITIONS need
   invalidate_static_extract() (wired: update_pending_arena_switch tail +
   the two netplay arena-restore sites).
2. **Beetle windows are EXACT, not estimated**: the live stamp kernel updates
   beetle_stamp_bounds[slot] (atomic min/max beside the dirty-voxel record,
   reset in kernel prologue) — the window IS the stamped AABB +1. No giraffe
   worst-casing, no tilt math.
3. Ball/digit/UFO/ladybug boxes are Python-computed (ball r+4; digits = the
   fixed clear boxes; UFO one tall box floor→saucer covering the beam;
   ladybug ±22 h / -14+24 v — first audit tour caught the referee's 30°
   flight tilt rotating antennae to +20/legs to -10 vs the original
   -8..+15 box; vtype 37/38 mismatches on ~92% of frames, fixed same day).
4. **Referee goal beam → full-scan fallback** (returns [] boxes while
   referee_beam_active): freeform spiral, rare, ~seconds — not worth a window.
   Same fallback: title/menu states, >24 boxes, static-index overflow.
5. Floor parity: new path only runs when skip_floor==1, where the full kernel
   also emits zero floor particles (edge-sphere emission only happens on
   floor-rebuild frames, which always take the full path). Ice/hole/board
   break → floor cache invalid → full path every frame (no benefit there,
   by design).
6. Windowed kernel: one flat loop over exact total cells (no padded ndrange),
   box located by prefix, first-box-wins dedup on overlaps. One consolidated
   from_numpy per frame for boxes; one to_numpy for beetle bounds.
7. Audit mode renders the OLD path's buffer (reference visuals) while
   comparing counts + f64 order-independent checksums every frame; on
   mismatch prints and runs audit_find_uncovered → exact (i,j,k,vtype) of
   any cell the new path failed to visit (audit_cover stamp field).

## Original plan below (kept for rationale)

Goal: stop rescanning the whole voxel grid every render frame to pull back what
the stamp kernels just wrote. extract_all averages ~2.3ms (12-09 baseline);
target ≤0.8ms → ~1.5ms off a ~19.5ms frame. This is the biggest CPU render
lever left (perf_plan.md 2026-12-09 baseline: render-bound, GPU floor ~5.8ms).

## The core safety principle

**The grid stays the single source of truth. We never emit render data that
didn't come from reading the grid.** (Same lesson as "grid detects, analytics
measure" — 3 failed attempts at asserting state analytically.) This plan only
changes WHERE we read the grid, never replaces grid reads with computed
positions. Consequence: the only possible new bugs are
1. **missing voxels** — we didn't scan a region that had something in it, or
2. **stale statics** — the static cache wasn't rebuilt after the arena changed.

Both are mechanically detectable (Phase 1 parity audit), both have a runtime
kill-switch (`--fullextract`), and neither can ever make render disagree with
physics about a voxel that IS rendered.

## Current architecture (verified 2026-12-09)

- `extract_voxels` (renderer.py:1037) scans `ndrange((2,126),(1,100),(2,126))`
  ≈ 1.52M cells/frame. Floor voxels (CONCRETE=2, SLIPPERY=21) → mesh quads,
  **already cached** via `floor_cache_valid`/`skip_floor` except during
  ice/hole/board-break — the floor cache is the working precedent for this
  whole plan. Non-floor voxels → sphere particles with per-owner fractional
  offsets (vtype→owner mapping at renderer.py:~1489).
- `extract_particles` (renderer.py:1587) reads debris/spray/silk/projectiles/
  bg-cache/assembly from their own buffers — **not part of this project**.
- Dynamic grid stampers known so far: per-slot beetle kernels
  (`make_place_beetle_kernel`), ball stamps, `render_score_digit` (every
  frame, over goal pits), `place_ufo_kernel`, `place_ladybug_kernel`.
  Static writers: arena build/walls/goals/steel (mostly simulation.py).
  ~67 `voxel_type[...] =` sites in beetle_physics.py + ~82 in simulation.py
  → full enumeration is Phase 0, not an assumption.

## Target design

Three buckets, by update cadence:

| Bucket | Today | After |
|---|---|---|
| Floor | mesh quads, cached (skip_floor) | unchanged |
| Static non-floor (walls, goals, steel, arena décor) | rescanned every frame | **static cache**: one full scan into `static_cache_{positions,colors,radii}` on arena build + explicit invalidation; per-frame = bulk copy into the render buffer head (GPU-side linear copy, cheap) |
| Dynamic (beetles, balls, score digits, ufo/ladybug, anything that moves) | rescanned every frame | **windowed scan**: per-entity AABB boxes read the grid only around each active entity (positions + generous margins from the same state the stampers use) |

Windowed scans still execute the exact same per-cell emit code (colors, hole
checks, fractional offsets) — just over ~200-300k cells instead of 1.52M.

Note: this subsumes perf_plan candidate #11 (Y-scan narrowing) with zero
clipping risk — dynamic windows track entity Y automatically; the static scan
is one-time so full Y costs nothing per-frame.

## Phases (each lands separately, feel-tested, revertible)

### Phase 0 — stamper audit (no behavior change)
Enumerate EVERY `voxel_type[...] = <nonzero>` write site (grep
`voxel_type\[.*\] =` in beetle_physics.py + simulation.py; ignore `= 0`
clears paired with stamps). Classify each into: floor / static / dynamic
(+ which entity's AABB covers it) / dead code. Output: a table appended to
this doc. **Rule going forward: a new stamper must declare its bucket.**
Anything unclassifiable = dynamic with its own window or stays full-scan.

### Phase 1 — parity audit harness BEFORE any optimization
`--extractaudit` flag: run BOTH the old full scan and the new path each frame,
compare order-independently (counts + sum of positions/colors per vtype class,
float tolerance). Any mismatch prints frame#, vtype, and the grid cell region.
This is the trace-first discipline (balltrace precedent): build the detector
before the change, so every later phase is verified by machine, not by eyeball.
Also add a `max occupied Y / dynamic-cell count` stat to the perf log while in
here (cheap, informs window margins).

### Phase 2 — static cache (small, well-defined risk)
- Full scan at arena build fills the static cache; per-frame copy to buffer.
- ONE invalidation function `invalidate_static_extract()`; called from every
  arena-mutating site found in Phase 0 (board break, biome/arena rebuild,
  steel moves if any, …). Missing a call site = stale cache = parity audit
  catches it in Phase 1 mode.
- Score digits: dynamic (they change on goals) — fixed AABB over each goal
  pit, NOT static cache, NOT invalidation-on-score (simpler, always correct).
- Ship behind `--fullextract` fallback (old path kept intact, selectable at
  launch; also the A/B instrument).

### Phase 3 — dynamic AABB windows
- Per active entity (4 beetles, up to 3 balls, ufo, ladybug, 2 digit regions):
  window = entity position ± (max stamp extent + margin). Margins generous —
  cells are cheap now; a 50% fat window still beats 1.52M by ~5x.
- Union/overlap handling: just scan each window; dedup not needed if windows
  are disjoint by construction OR accept double-emit guard via a per-cell
  frame-stamp field (decide in implementation; parity audit arbitrates).
- Death explosions: beetle voxels convert to debris (separate buffer) — the
  disappearing-beetle frame must still clear correctly; covered because the
  grid is truth (cleared cells simply emit nothing).

### Acceptance gate per phase
1. `--extractaudit` run with ZERO mismatches over the full feature tour:
   deaths + respawn rain, goal scored (digit change), board break, moving
   hole, ice, each biome bg, multi-ball (3), ufo + ladybug active, silk/spray
   fight, title screen ↔ game transitions, 4P online host.
2. User feel/visual pass (ghost voxels are instantly visible — trailing
   after-images when beetles move; missing voxels = holes in beetles).
3. Perf log A/B (extract_all avg), logged in perf_plan.md attempt table.

## Risks & mitigations

| Risk | Mitigation |
|---|---|
| Unknown stamper missed | Phase 0 grep enumeration + Phase 1 audit runs continuously during dev; `--fullextract` kill-switch at runtime |
| Stale static cache (ghosts/holes in walls) | single invalidation function, call sites from Phase 0 table, audit catches |
| Window too small (beetle horn pokes out of AABB) | margins from MAX stamp extent incl. horn at full tilt, not body size; audit catches |
| Render buffer ordering changes (atomics) | spheres are opaque, no sort dependency; parity compares order-independently |
| MAX_VOXELS overflow semantics | keep identical clamp behavior in all paths |
| Perf regression from static-copy overhead | copy is one linear GPU kernel over ~2-4k entries; measure in Phase 2 A/B before Phase 3 |

## Expected landing

extract_all 2.3 → ~0.6-0.8ms (static copy ~0.1 + windowed scan ~0.3-0.5 +
extract_particles unchanged ~0.2). Combined with GUI-collapse (~1.2ms free),
frame ≈ 16.5-17ms → **~60 FPS light scenes, ~50 heavy**, against the ~5.8ms
fixed GPU floor (perf_plan.md 12-09: resolution-independent, do-not-retry).
