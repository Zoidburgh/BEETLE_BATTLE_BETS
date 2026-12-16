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

## Part B — heavy-scene physics sprint — **TARGET HIT 2026-12-16**

Three levers landed same-day (full A/Bs in perf_plan.md ledger):
1. Stamped-AABB pair windows (--fullpairwindow kill switch): bc_batch 2.86→1.56
2. Comet batching (check + fx + telegraph, ~40 launches/substep → 3): hz_comet 2.43→~0, 10ms spikes gone
3. Floor numpy mirror (probe_floor_height, returning-kernel killed): floor_collision 2.1→0.94
RESULT: physics 12.55 → 7.02ms perfsync heavy, iters 1.8 → 1.4 (compounding),
frame ~29 → 21.4ms under measurement tax. Remaining rows are fixed launch+sync
overhead (bc_batch/ball_batch ~1ms each/launch) — the merge idea is REJECTED
(moves detection timing within the substep = behavior change). Further gains
here = diminishing returns; next perf frontier is GPU-side (renderer rework,
someday) or spike hunting via the pacing attribution log.
FEEL-PASS CHECKLIST still owed: close-quarters 4P horn brawls (pair windows),
comet volley visuals + direct hits, floor settling/edge tipping/bowl arenas.

## Part B lever 4 (PLANNED 2026-12-16): batch the contact-frame cluster kernel

DIAGNOSIS: bc_response (0.77 avg, 3.25 max in the post-sprint heavy log)
spikes on exactly the frames where beetles collide: beetle_collision() calls
cluster_pair_kernel (fused occupied-scan x2 + collision-point scan + packed
collision_pack readback) ONCE PER COLLIDING PAIR — a 4P scrum with 2-3
simultaneous contacts pays 2-3 launch+syncs in the already-heaviest frames.
Worth ~0.5-1.5ms at brawl peaks. Also the GC fix (landed same day) covers
the unattributed 37-55ms stalls; after both, remaining physics rows are
fixed launch overhead (~2.2ms/frame) and real simulation — sprint closed.

DESIGN (serialize-inside-one-kernel — minimal divergence from today):
1. Inputs: cluster_batch_data field (MAX_COLLISION_PAIRS, 6) = x1,z1,c1,
   x2,z2,c2 per colliding pair, numpy-staged. Outputs: cluster_batch_pack
   (MAX_COLLISION_PAIRS, 9) — per-pair copy of today's collision_pack.
2. ONE kernel: ti.loop_config(serialize=True) outer loop over pairs,
   body = exactly today's _occupied_scan x2 + _collision_point_scan,
   REUSING the existing singleton occupied/hash fields (serial pair order
   = safe, zero new memory). Writes pack row p. One launch + one to_numpy.
3. Host: collect colliding pairs after the batched detection readback,
   launch the cluster batch ONCE, then run the beetle_collision() response
   loop with its pack row passed in (new precomputed_pack arg; the kernel
   call inside beetle_collision skipped when provided).

KNOWN DELTA (the one honesty caveat): today pair N's cluster scan sees
positions ALREADY MUTATED by pair N-1's separation response (the calls
interleave with responses). Batched, all scans use pre-response positions.
Separation moves beetles sub-voxel per substep and the scan window is a
±20-cell int-truncated box, so outcomes differ only when a separation
nudge crosses an int boundary on a multi-contact frame — rare single-frame
edge. Mitigation: --clusterbatch kill switch (old per-pair path kept),
user feel-pass on 4P scrums, ledger entry either way. If ANY feel
difference is reported, revert without argument.

## Part B (original plan, kept for rationale)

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

### Lever 3 (PLANNED 2026-12-16): floor_collision — kill the probe kernel

DIAGNOSIS: floor_collision (2.0-2.3ms heavy) is dominated by
`check_floor_collision(x, z)` — a @ti.kernel WITH A RETURN VALUE, meaning
every call is a launch + full GPU sync. It's called per beetle (4) and per
ball/bomb (4) per substep (amortized by the Python floor_cache, but during
active play everyone moves, so it fires most substeps) ≈ up to 8 launch+syncs
per substep. The kernel itself does trivial work: a 7x7 window MAX over
floor_height_cache, a 128x128 field rebuilt ONLY on arena changes.

FIX — numpy mirror (same cure as the owner transforms):
1. `floor_height_np = floor_height_cache.to_numpy()` refreshed in
   build_floor_height_cache() — the ONLY writer path (verified by grep:
   the kernel is called from exactly one function). No other invalidation
   sites exist, so the mirror cannot go stale.
2. `check_floor_collision` calls → Python helper doing
   `floor_height_np[max(0,cx-3):cx+4, max(0,cz-3):cz+4].max()` (~2us, no
   launch, no sync). Identical result: the kernel's index clamping only ever
   duplicates cells already inside the clipped window, so the max is the same.
3. Switch the 6 Python-side single-element reads of floor_height_cache[...]
   (26us each) to the mirror: mine spawn, tornado ground dust, comet hole
   checks (2 sites — these run PER COMET PER SUBSTEP during rain), + 2 misc.
4. Keep the kernel defined (warmup unchanged) but unused — zero-risk revert.

EXPECTED: floor_collision 2.1 → ~0.5ms heavy (the remaining cost is the real
Python branch logic), plus a shave off hz_comet's hole checks. Risk: LOW —
single writer path, read-only mirror, identical math.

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
