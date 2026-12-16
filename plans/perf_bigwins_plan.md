# Big-Win Perf Plan: GGUI buffer audit + heavy-scene physics sprint

Status: PLANNED 2026-12-16. Companion to plans/frame_pacing_plan.md (Phases
0-2 landed: vsync default ON, pacing percentiles/histogram/spike-attribution
in the perf log, beetle_render 2.29 -> 1.57ms via owner-transform numpy
staging + ladybug clear/place kernel merge).

Ledger rule unchanged: EVERY attempt below gets a perf_plan.md entry
(hypothesis, lever, A/B numbers, verdict) — including failures.

Baseline (2026-12-16 logs, dev laptop, Arc 130V):
- Light 2P: frame_total 13.8ms + present ~2 → ~60 FPS, 86% frames <16.7ms
- HEAVY 4P + hazards + balls: frame_total 30ms, physics 12.4ms at
  **2 substeps/frame** — physics rows (ball_physics 4.6, beetle_collision
  3.4, ball_batch_check 2.2, floor_collision 2.1, ball_midtick_stamps 1.8)
  ≈ 14ms, every hitch spike attributes to physics +13-21ms
- scene_render ~7ms in BOTH scenes (capacity-upload + draw overhead, NOT
  lighting/resolution — both measured no-ops, do-not-retry)

The amplifier that makes Part B compound: frame slow enough → accumulator
runs 2 substeps → physics cost doubles → frame slower. Cutting per-substep
cost pays double in heavy scenes, and below the threshold frames fall back
to 1 substep. (NEVER fix this by touching PHYSICS_TIMESTEP or substep rules
— that changes feel. Cost-cutting only.)

---

## Part A — GGUI render-buffer audit — **CLOSED 2026-12-16, NO-MOVE**

VERDICT: particle SMALL tier implemented (6000-slot head copy, mirrors floor
tier) + session-peak watermarks — particles_draw 1.30 → 1.41ms = no win on the
Vulkan/Arc backend. The ~2.5ms/MB upload model was measured on the CPU
backend; on GPU the fixed submit overhead dominates and buffer capacity
barely matters. Tier KEPT (harmless; may genuinely help CPU-backend/weak-iGPU
machines — re-A/B if a min-spec machine ever runs CPU backend) but do NOT
spend more effort shrinking GGUI buffers for this hardware class. Light play
peaks ~6.3k voxels (death debris bursts) per the new watermarks.
LESSON for the ledger: re-measure cost models per backend before sizing work.

→ All remaining effort goes to Part B.

## Part A (original plan, kept for reference)

Mechanism: GGUI's scene.particles/scene.mesh upload FULL field capacity every
frame (~2.5ms/MB, taichi-ggui-buffer-cost memory). Hazard-era features grew
particle systems; any oversized render field is a per-frame upload tax on
every machine, used or not.

### A0 — instrument + enumerate (no behavior change)
1. Add PEAK WATERMARKS to the perf log's Particle Counts section: session max
   (not rolling) for debris / spray / silk / assembly / any other
   GGUI-rendered buffer. One integer per system updated per frame, printed as
   "debris: cur / peak / capacity".
2. Enumerate every scene.particles + scene.mesh call in renderer.py: field,
   capacity, bytes/element (pos 12B + color 12B + radius), MB uploaded per
   frame. Table goes HERE. Suspects: debris MAX_DEBRIS=20000 (heavy log peak
   seen: 1858 live — if real peaks are <6k, ~70% of ~0.5MB/frame upload is
   empty slots), spray 500 + silk 600 (small, likely fine), assembly buffer,
   ball cache, voxel render buffer (dirty-region extract already tightened
   the fill; capacity still uploads — check its MAX_VOXELS headroom).
3. User plays the LOUDEST scene we have (4P + mines + bomb + comet + tornado
   + 3 balls, deaths and goals) → log captures true peaks.

### A1 — right-size with an overflow policy
- New capacity per system = observed peak x 1.5 (headroom for untested
  stacking), rounded up. Overflow stays graceful: debris already has a free
  list + lifetime cleanup; spawns past capacity silently drop the oldest/skip
  — verify each system's overflow path BEFORE shrinking, never after.
- One system at a time, A/B scene_render in the perf log, ledger entry each.
- Acceptance: hazard mega-scene tour with zero visible particle starvation
  (user eyes) + scene_render delta logged. Expected win: 1-2ms scene_render,
  all machines, both scenes.

### A2 (only if A0 finds it) — split hot/cold buffers
If one big field serves rare-peak bursts (e.g. death explosions) plus a small
steady population, split: small always-uploaded field + burst field rendered
only on frames where live count > 0. GGUI re-renders what we submit; a
zero-population system shouldn't cost an upload. Skip if A1 alone lands the
win.

---

## Part B — heavy-scene physics sprint (the big one, own session)

Target: heavy 4P frame ~30ms → low-20s (physics 12.4 → ~7-8ms) with ZERO
behavior change. Precedent: July ball sprint 37.9 → 24.3ms; the decisive
lesson then (Python-side Taichi field element access ~26us EACH; numpy-stage
+ one from_numpy) found again THIS session in beetle_render — assume the
same disease exists in hazard-era ball/physics code until proven otherwise.

### B0 — refresh the trace before touching anything
1. Capture the heavy scenario WITH --perfsync (the log itself warns: without
   it, midtick stamp ms are launch cost only and GPU cost lands at the next
   sync — the current 1.78ms row may be mis-attributed).
2. Reproducible scenario, write it down in the ledger: 4P (3 bots), 3 balls,
   hazard rotation (mines + comet), ~2 min. All A/Bs use THIS scenario.
3. Add sub-timers where rows are opaque (same move that cracked
   beetle_render): ball_physics 4.6ms is the fattest row and currently one
   bucket — split into per-ball force/integration vs analytic channels vs
   Python-side glue. beetle_collision 3.4ms: split kernel launch vs readback
   vs Python response loop.
4. Grep-audit for the 26us disease in everything added since July: mines,
   bomb, abduction, comet shoves, hazard_targets loops — any per-substep
   Python read/write of Taichi fields (field[None] reads in loops, per-
   element writes). Each hit is a numpy-staging candidate. (Known clean:
   hazards row is only 0.62ms — but its cost may hide in ball rows via
   shared fields.)

### B1..Bn — one lever at a time, in whatever order B0's numbers rank them
Candidate levers (hypotheses to CONFIRM with the trace, not assumptions):
- **Python glue in ball paths** (26us disease): stage reads once per substep
  via to_numpy, write once via from_numpy — the exact July playbook.
- **beetle_collision at 4P**: 6 beetle pairs + ball pairs per substep. The
  batched all-pairs kernel exists; check whether readbacks happen per-pair
  or batched, and whether the >52-voxel distance cull is applied before
  batching. Readback consolidation = one sync instead of N.
- **floor_collision 2.1ms**: per-entity floor probes against
  floor_height_cache — check for per-probe field reads from Python vs a
  kernel; cache invalidation frequency during hazards (ice/holes force the
  slow path — is a hazard leaving the cache permanently invalid?).
- **ball_midtick_stamps**: re-rank AFTER --perfsync capture; if real, the
  stamp quantization skip-rules (already skip parked/sub-quantization) may
  have room at speed thresholds that don't affect visuals.
- **Substep-aware effect work**: anything purely VISUAL that runs per
  substep (dust spawn checks, particle timers) can run per frame instead —
  audit which per-substep loops are feel-relevant vs cosmetic. Visual-only
  moves are behavior-safe by definition.

### Rules of engagement
- Physics BEHAVIOR untouched: no timestep, cap, threshold, or ordering
  changes. Perf-only refactors (staging, batching, caching, skipping
  provably-dead work).
- One lever per A/B; heavy-scenario capture before/after; ledger entry even
  for failures (the July postmortems are why this works).
- User feel-pass after each landed lever (hazards + combat + balls — the
  systems these rows feed are ALL tuned).
- Spike check: the pacing spike-attribution log should show physics spikes
  shrinking as levers land — that's the player-visible metric, not just avgs.

### Expected landing
Physics 12.4 → ~7-8ms heavy → many frames drop back to 1 substep → frame
~30 → low-20s (40-50 FPS brawls). Combined with Part A's 1-2ms, heavy scenes
on the dev laptop should pace at a stable 40+ under vsync; weaker machines
keep proportional gains.
