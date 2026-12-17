# Perf Plan — ROLLING DOC

Purpose: ONE place that records every perf attempt (win, loss, or no-move) so we
never re-try a known loser or re-guess a known cost model. **Update this file every
time a perf change is attempted**: add a row to the Attempt Log with date, change,
measured before/after, verdict. Candidates move PROPOSED → IN PROGRESS → SHIPPED /
REJECTED (with the number that killed them).

Related docs (detail lives there, verdicts live here): plans/ball_perf_plan.md,
plans/collision_sync_perf_plan.md, GPU_CPU_OPT_PLAN.md, plans/multi_ball_plan.md,
plans/dirty_region_plan.md, plans/floor_mesh_tier_plan.md.

---

## 2026-12-09/10 RENDER PERF ARC — what changed + visual-bug triage

The frame went from render-bound ~48 FPS to its structural floor via several
render-side rewrites. **If you later hit ghost voxels, missing voxels, floor
holes, wrong shadows, or a wrong-colored sky dome, start here** — each change
has a runtime kill-switch that bisects it in one relaunch:

| Symptom | Likely culprit | Kill-switch (relaunch flag) | If flag fixes it |
|---|---|---|---|
| Ghost/missing voxels on beetles, balls, ladybug, UFO, score digits (trails, holes, flicker) | **Dirty-region extract** window too small / missed stamper | `--fullextract` (old full grid scan) | the entity's window box in `_build_extract_boxes()` (beetle_physics) needs widening or a new box; run `--extractaudit`, read extract_audit.log for the exact (i,j,k,vtype) |
| Floor triangles flicker/disappear/holes after arena switch or ice/hole/board-break | **Floor mesh tier** stale SMALL copy | `--bigfloor` (force 4000-quad buffer) | a floor-mutation path isn't invalidating the cache; SMALL copy re-syncs on rebuild→cached so suspect a NEW floor writer |
| Shadow discs wrong size / missing / on wrong floor layer | shadow builder targeting wrong tier | `--bigfloor` | `build_shadow_discs` tier args in render() |
| Sky dome wrong color / not updating with brightness/biome | dome bake tier | `--bigfloor` | `_write_dome_colors` double-write |
| Beetle leaves voxel trail when moving fast | **beetle_stamp_bounds** window (extract) OR dirty-voxel clear | `--fullextract` first | exact-bounds atomics in the stamp kernel |
| Ladybug (referee) leaves trail / holes | **clear_ladybug_exact** bounds too tight | n/a (grid-side, not extract) | widen `ladybug_stamp_bounds` margins / the referee-tilt box already widened once (vtype 37/38) |

Key architectural facts this arc established (don't relearn the hard way):
- **Grid stays the source of truth** everywhere — extract only changed WHICH
  cells are read, never computes positions. A rendered voxel always came from
  a grid read, so render can't disagree with physics about a drawn voxel.
- **Dirty-region is render-only + local**: zero physics/netcode impact, no
  PROTOCOL_VERSION bump, safe vs an older build (each PC renders its own way).
- GPU floor ~6ms (present + canvas.scene submit) is resolution-independent —
  `--res` is dead, do-not-retry. That's the real FPS ceiling now.
- Ball-mode physics is near its floor (perfsync-measured) — see do-not-retry.
- Shipped kill-switches summary: `--fullextract`, `--extractaudit`,
  `--bigfloor`. Instrumentation: `present` perf bucket, averaged renderer
  breakdown, `extract_mode`/`floor_mesh_tier` perf-log lines.

---

## Cost model (established facts — argue with data only)

- Backend: **CPU Taichi** + Vulkan GGUI on Intel Arc 130V iGPU, 1080p.
- Every kernel launch or scalar-return kernel = Python↔Taichi sync **~0.1-0.2ms**.
- Python-side Taichi field element read/write = **~26µs each** (benchmarked).
  Fix: numpy staging + one from_numpy / to_numpy.
- GGUI uploads **full field capacity** every frame (~2.5ms/MB) regardless of
  active count; each `scene.mesh` call ≈ **2ms fixed** on this iGPU.
- Physics is fixed-rate; render at 26 FPS ⇒ **~2.4 physics substeps per render
  frame**. Physics cost per render frame scales with substeps ⇒ every render-side
  ms saved also cuts physics ms (compounding), and vice versa (the spiral).

## Measurement protocol (all learned the hard way)

1. Run-to-run variance is HUGE (combat intensity, 50→61 FPS same scene):
   **3× runs, take median**. Single runs lie.
2. **Check for zombie game instances** before every canary (contaminated ≥2 runs).
3. Back-to-back runs thermal-throttle — decisive numbers need a rested machine.
4. Agent-run canaries must be window-FOCUSED (SetForegroundWindow poll script).
5. Ball-section sub-timer attribution requires **--perfsync** (Taichi launches are
   async; without it stamp cost lands on the next sync = misattributed into
   ball_batch_check). Perfsync runs are diagnostic-only — strip for A/B.
6. User feel-test gates every perf change that touches physics ordering/staleness.
7. (2026-12-09) New `present` bucket times window.show() swapchain/GPU wait —
   it is OUTSIDE frame_total (kept comparable to older logs): true frame period
   = frame_total + present. If present grows as CPU buckets shrink, the wall is
   GPU-side (see render-perf memory). Renderer breakdown is now a 120-frame
   rolling average (was last-frame snapshot) via get_render_timing_stats().

## DO-NOT-RETRY list (measured losers)

- **GPU/Vulkan physics backend**: physics 5ms → 50ms (serialized cleanup loops,
  atomics, O(N²) silk). GPU_CPU_OPT_PLAN.md has the phase plan IF ever revisited;
  parallel-on-GPU has burned us repeatedly — treat as last resort, not a lever.
- **Batching the cache-amortized floor lookup** (July-7): replaced "0 launches
  most steps" with "1 launch every step" — WORSE. Never batch a path that
  usually skips. `check_floor_collision` beetle+ball paths stay as-is.
- **Fix 2 brute-force batched cluster scan** (2026-07-16): replaced the hash
  pipeline with a 77×77×40 box scan per pair — 22.5ms, WORSE. Never replace a
  clever algorithm with a big scan; batch OVERHEAD only.
- **Dropping the secondary point light** (2026-07-08): within noise on Arc 130V.
- **Lowering resolution (--res 900)** (2026-12-09): present 3.46→3.25ms,
  scene_render 8.64→8.52 — within noise. GPU cost is upload/submit/swapchain
  FIXED overhead, not raster-bound. Resolution is a dead lever on this iGPU;
  stay at 1080p.
- **Removing bots**: physics-only ~3ms, fixed render tax unchanged — no FPS move.
- **Shrinking MAX_VOXELS (16000)**: headroom is real — 4P peak ~8813 battle
  voxels + up to 8000 background share the buffer; overflow silently drops.
- **MB-PERF analytic-detection-replaces-kernels** as a perf play: ball_physics
  did not move (15.7→15.5); kept for architecture only. Also FAILED 3× on
  correctness: grid detects, analytics measure.
- **Ball stamp-gating** (2026-12-10, the long-gated --perfsync run FINALLY done,
  log 20261210_101839, 3-ball 4P BALLS-ACTIVE state): honest split is
  batch_check 1.79ms > midtick_stamps 0.93ms — REVERSING the perfsync-OFF
  reading that made stamps look like the 2.4ms hog (that was GPU cost smearing
  into batch_check's readback). Stamps are already 65% skipped (6792/10380
  parked/quantized/exploded) → near their floor, gating lever is chasing a
  fraction of 0.93ms. batch_check is genuine ball-vs-beetle DETECTION (don't
  analytic-shortcut it). **Ball-mode physics declared near-floor; no cheap
  win. Don't re-chase without a new idea.**

## Historical attempt log (pre-doc, summarized)

| Date | Change | Result | Verdict |
|---|---|---|---|
| 07-07 | Batch floor lookup kernel | worse (amortized path) | REVERTED |
| 07-12 | Pair GATE batching (mandatory launches) | collision 5→1.5ms | SHIPPED |
| 07-16 | Fix 1: pack ~10 scalar reads → one to_numpy per pair | collision 17→~10ms, 20→35 FPS best | SHIPPED |
| 07-16 | Fix 2: batched brute-force cluster scan | 22.5ms, worse | REVERTED |
| 07-18 | P0 six ball sub-timers + --perfsync flag | attribution fixed | SHIPPED |
| 07-18 | P1 numpy fill fix (both batches) + stamp gate | frame 52→39.4ms, 19→25 FPS | SHIPPED 62ade26 |
| 07-18 | Spiral breaker (--nospiral to disable) | fires 14% of substeps, insurance | SHIPPED 3109e0c |
| 07-08 | Point-light drop A/B | within noise | REJECTED |

---

## BASELINE 2026-07-24 (log perf_20260724_095535_4p, --perfsync OFF)

4 rhinos (1 player + 3 bots), 3 balls, online-host, 1080p. **26 FPS, frame 37.86ms
avg (max 51)**, physics_iters 2.4/render.

| Bucket | ms | Notes |
|---|---|---|
| physics | 19.29 | = ball 7.12 + beetle_collision 7.01 + floor 3.78 + particles/misc ~1.4 |
| scene_render | 9.29 | scene_draw 4.79 (particles 1.71 + floor_mesh 1.55 + shadow 1.36), extract_all 2.12 |
| beetle_render | 3.87 | grid-stamp kernels, not uploads |
| ball_render | 2.17 | grid-stamp, has skip-if-unchanged guard |
| gui | 1.22 | full SETTINGS panel drawn every play frame |
| background/anim/clear/camera | ~1.4 | |

Ball section (sums exactly to ball_physics 7.12): batch_check 4.42,
midtick_stamps 2.12, misc 0.33, responses 0.22, manifold+ball_ball 0.02.
**Attribution caveat: --perfsync OFF ⇒ some stamp cost is hiding inside
batch_check's readback sync.** Collision diags: pairs 12.15/frame checked,
**pairs_culled 0** (cull threshold 77 > arena diameter 64 — structurally dead).

Tracking completeness: top buckets sum to ~37.2 of 37.86; ball sub-timers sum
exactly. **Nothing material is untracked** — the frame is fully accounted for.

---

## CANDIDATE LEDGER (2026-07-24 audit: floor, render, collision-sync agents)

Ranked by expected ms/render-frame ÷ risk. "Pure" = zero behavior change.

### Tier 1 — do these first (~4-6ms combined, all low risk)

| # | Candidate | Where | Est. save | Risk | Status |
|---|---|---|---|---|---|
| 1 | **Bound batch kernel ndrange to pair_count.** `check_collision_pairs_kernel` iterates a FIXED 18×77×77 = 106,722 cells per launch (MAX_COLLISION_PAIRS×PAIR_TILE²) regardless of active rows (~3.18) — **~82% dead iterations**, every substep, both call sites (ball 22651 + beetle 25512). Kernel at `beetle_physics.py:5546-5556`. Recompile caveat resolved: `pair_count` was already a ti.i32 kernel arg (compiled per signature, not per value) and both call sites pass plain Python `len(...)` ints. | bp:5555 | **~2-3ms** | Pure | IMPLEMENTED 2026-07-24, awaiting A/B |
| 2 | **Merge shadow mesh into floor-mesh tail.** Shadow discs are 297 verts but a separate scene.mesh call = ~2ms fixed iGPU overhead. Implemented via FIXED-SIZE shadow index block between dome and floor blocks (index_count can only truncate the LAST block): unused disc slots collapse to a hidden degenerate point (zero-area tris rasterize free), floor stays the variable tail. build_shadow_discs now writes the floor-field tail at SHADOW_VERT_BASE and always runs (clears inactive slots). Watch for: shadows on ice/stepped floors, moving-hole clipping, title→game transitions, sphere-floor + --nodome legacy path. | renderer.py | **~1.0-1.3ms** | Pure (zero visual) | IMPLEMENTED 2026-07-24, awaiting A/B |
| 3 | **Batch the 4 per-slot lowest_point kernels → 1 launch + packed readback.** Implemented as lowest_point_batch_kernel: ti.static-unrolled per-slot blocks each closing over that slot's OWN geometry caches (identical rotation math), results in lowest_point_batch[4], one to_numpy. Dispatch: batch at ≥2 needed slots, old single call at 1 (batch = 2 syncs, single call = 1 — batching a lone call would be a loss). Floor loop split into lookup pass → batch → apply pass; nothing between mutates beetle state. | bp:8517+ / floor loop | **~0.8-1.8ms** | Pure if per-slot geo kept | IMPLEMENTED 2026-07-24, awaiting A/B |
| 4 | **Fuse the 3 cluster kernels per colliding pair → 1.** Implemented as cluster_pair_kernel: bodies extracted to ti.func (_occupied_scan / _collision_point_scan, single copy of logic), legacy kernels kept as thin never-called wrappers, warmup swapped to the fused kernel. | bp:cluster_pair_kernel | **~0.5-1.0ms** | Pure | IMPLEMENTED 2026-07-24, awaiting A/B |

### Tier 2 — real but smaller / conditional

| # | Candidate | Est. save | Risk | Status |
|---|---|---|---|---|
| 5 | GUI collapse toggle: HIDE PANEL button collapses SETTINGS window to FPS box + PANEL restore button (`hide_settings_panel` / `gui_panel_off`); standalone HUDs (LIVES, net debug, beetle tuning, disconnect) stay visible | up to ~1.0ms *when collapsed* | settings hidden while toggled | IMPLEMENTED 2026-07-24, awaiting A/B |
| 6 | Ball-row small-tile kernel `check_collision_pairs_kernel_ball`: 25×25 tile CENTERED ON THE BALL (contacts can only exist in ball-occupied columns → detection-identical, not approximate). BALL_PAIR_TILE=25 covers Ball Radius slider max 10 (+margin); MUST stay > 2*max_radius+2 if the slider cap ever rises | ~0.3-0.6ms | Pure (tile ≥ ball footprint by construction) | IMPLEMENTED 2026-07-24, awaiting A/B |
| 7 | Stage owner_* per-slot field writes through numpy (bp beetle_render/ball_render; ~16-21 × 26µs) | ~0.1-0.2ms net | Pure | REJECTED 2026-07-24: ~0.4ms of writes replaced by ~0.3ms of from_numpy syncs — a wash, not worth the churn |
| 8 | MAX_FLOOR_QUADS 4000→~3300 (observed 3038; overflow guard warns, holes if exceeded) | ~0.3ms | Low-mod (visual on overflow) | REJECTED 2026-07-24: floor-hole risk for 0.3ms is a bad trade |
| 9 | Fix dead cull 77→52 (true max interaction ~48; arena diameter 64). Hygiene — expect <0.5ms, most useful in spread-out ball mode | <0.5ms | Pure if ≥48 | **SHIPPED 2026-12-10** — watch pairs_culled > 0 in next log |

### Tier 3 — bigger levers, real trade-offs (user decision)

| # | Candidate | Est. save | Trade-off |
|---|---|---|---|
| 10 | `--res 900` at launch (already exists, bp:169-193) — cuts raster share of scene_draw only | variable | sharpness |
| 11 | Narrow extract_voxels Y-scan (1,100)→(1,~60) — 1.52M cells/frame today (renderer.py:1026) | ~0.5-0.9ms | clips anything above cutoff (high throws / tall stacks) — needs height audit first |
| 12 | Dirty-region extract (stop rescanning the whole grid to pull back what beetle_render just stamped) | ~1.5ms (extract 2.3→~0.7) | **SHIPPED 2026-12-09, WIN** (extract 2.29→1.03) — plans/dirty_region_plan.md |
| 13 | Floor mesh tier: small (1700-quad) vertex/index buffer set picked at floor-cache bake, BIG fallback on overflow (kills #8's hole risk). Shadows/dome track active tier. | ~0.9ms (floor_mesh_draw 1.8→0.9 typical arenas) | PLANNED 2026-12-10 — plans/floor_mesh_tier_plan.md |

Note: runtime render-scale slider is NOT cheap in GGUI (window size = framebuffer
size, swapchain recreate) — launch-time --res presets are the lever.

### Next diagnostic before any ball-section work

Re-log the same scenario **with --perfsync** to un-smear batch_check vs
midtick_stamps attribution (candidate 1 is justified either way — the dead
iterations are structural — but honest numbers gate candidate 6 and any further
stamp gating).

## Projection

Tier 1 alone ≈ 4-6ms off a 37.9ms frame → ~32-34ms. Compounding: substeps/render
drop from 2.4 toward 2.0, which cuts physics-per-frame by a further ~8-15% —
realistic landing zone **~30-33ms ≈ 30-33 FPS** for this worst-ish-case scene,
better in normal play. 60 FPS at 1080p on this iGPU is NOT reachable without
Tier 3 #12 or the (do-not-retry) GPU story.

---

## ATTEMPT LOG (append every attempt below)

| Date | Change (candidate #) | Before → After (3× median) | Verdict |
|---|---|---|---|
| 2026-12-17 | SPRAY BATCH: per-substep spray hits = 1 detection kernel for ALL slots (check_spray_hits_all, bitmask per particle + packed pos/vel/color/life/active) + 1 readback shared by beetle/ball/mine checks + 1 FX kernel (spray_hits_fx_batch: all explosions + kills). Was ~17 readbacks/substep, per-particle Python x ball loop, 1 launch + 1 field write PER HIT. --oldspray kill switch. | Headless equivalence on real Taichi: 969 slot-hits identical over 5 trials (incl. multi-slot particles + excluded slots), pack payload exact, ball hit lists identical on 20 trials. Bench (laptop CPU backend, 400 particles, 4 slots): detection+readback 6.63 -> 0.58ms/substep (11x), before counting the removed per-hit launches + ball loop. Trigger: 2-PC barrage test with balls had spray_collision 8-13ms/frame on the mini PC (30-cap missed: 25 FPS), laptop 31 FPS. 2-PC confirmation pending. | **WIN (headless-verified)** |
| 2026-12-16 | Part B levers 2+3: COMET BATCHING (one check kernel + one packed readback + one fx launch per substep for ALL airborne comets, was ~40 launches/volley-substep; telegraph circles one launch for all ~16 spots) + FLOOR NUMPY MIRROR (check_floor_collision returning-kernel -> probe_floor_height numpy 7x7 max, 6 call sites incl. bot AI; 5 Python element reads of floor_height_cache -> mirror; single writer path refreshes it) | perfsync heavy A/B: hz_comet 2.43 -> ~0 (spikes 10.2 -> gone), floor_collision 2.1 -> 0.94, **physics 12.55 -> 7.02ms, iters 1.8 -> 1.4, frame 28-30 -> 21.4ms** (hazard-activity variance flatters the headline; row deltas solid). SPRINT TARGET (7-8ms) HIT. Remaining rows = fixed launch+sync overhead (bc_batch 1.56, ball_batch 1.75) — merge rejected (detection timing = behavior). | **WIN (sprint complete)** |
| 2026-12-16 | Part B lever 1: stamped-AABB pair windows (pair_check_data cols 6-9 = intersection of beetle_stamp_bounds +2, ball tile clipped by beetle box; --fullpairwindow kill switch; bounds cached via one to_numpy/frame after stamps) | perfsync A/B heavy 4P: bc_batch 2.86 -> 1.96ms, beetle_collision 4.17 -> 2.93. ball_batch_check FLAT (2.07 -> 2.13) -> remaining batch cost is FIXED launch+sync overhead ~1ms/launch, not scan columns — further column cuts pointless; launch-merge would change detection timing (rejected, behavior). NEW #3 row: hazards 2.52 avg / 11.2 max (bursty — suspect per-particle spawn kernel launches in comet/mine volleys). Feel-pass pending user. | **WIN (~1.2ms heavy)** |
| 2026-12-16 | FRAME PACING ARC (plans/frame_pacing_plan.md): pacing percentiles/histogram/spike-attribution instrumentation; vsync default ON (--novsync escape); owner-transform numpy staging (all 5 writer sites -> one from_numpy x3/frame); ladybug clear merged into place kernel (1 launch/ladybug, invisible-path clear kept) | beetle_render 2.29 -> 1.43-1.57ms (br_stamp 1.36->0.85, br_ladybug 0.85->0.63); light 2P 86% frames <16.7ms (was 43% unsynced); p95 18.2 -> 17.2. Pacing = delivery evenness, not FPS: heavy 4P+hazards now one tight ~30 FPS bucket under vsync. | **WIN (stacked)** |
| 2026-12-16 | Particle SMALL tier (perf_bigwins_plan.md A1): 6000-slot copy of voxel buffer head drawn when count fits, mirrors floor tier; session-peak watermarks added (voxel_count/floor_quads) | particles_draw 1.30 -> 1.41ms = NO WIN on Vulkan/Arc (within variance). The 2.5ms/MB upload model was CPU-backend; on this GPU the submit overhead dominates, buffer size barely matters. Light play peaks 6306 voxels (death debris) so frames straddle the 6000 cap anyway. KEPT (harmless, may help CPU-backend/weak-iGPU machines) but counted as a loss for the model. Lesson: re-measure cost models per backend before sizing work by them. | **NO-MOVE (kept)** |
| 2026-07-24 | #3 lowest_point batch + #4 cluster fuse + #5 panel toggle + #6 ball small tile (stacked; logs 113356/114050) | **Cumulative day total: frame 37.86→24.26ms (26→~41 FPS pace), physics 19.3→8.5, iters 2.4→1.6, ball_batch_check 4.42→0.78, floor_collision 3.78→1.70, beetle_collision 7.01→4.36, frame max 51→31.5.** floor_collision beat the substep-scaling expectation (2.33 proportional → 1.70 measured = real #3 gain); scene variance caveat applies to ball numbers. | **WIN (stacked)** |
| 2026-07-24 | #2 shadow mesh merged into floor+dome call (fixed-size degenerate-padded index block; renderer.py) | shadow_draw 1.36→0.21ms, floor_mesh_draw 1.55→1.22, scene_draw 4.79→3.07 (last-frame breakdowns; log 20260724_110620). Frame avg 31.2→32.0 BUT polluted by a 176ms gui hitch + 5× debris vs prior run — mechanism-level win is unambiguous, frame-level ≈ −1ms after noise. User to confirm shadows look right (ice ring, hole, sphere floor). | **WIN (mechanism confirmed)** |
| 2026-07-24 | #1 ndrange(MAX_COLLISION_PAIRS,…) → ndrange(pair_count,…) in check_collision_pairs_kernel (bp:5555; guard `p < pair_count` dropped as redundant). | frame 37.86→31.21ms (26→30 FPS), physics 19.3→14.2, iters 2.4→2.0, batch_check per-launch 2.09→1.46ms, ball_batch_check 4.42→2.67 (log 20260724_101843 vs 20260724_095535). Caveat: single run, lighter ball combat than baseline (ball_ball_hits 245 vs 2189) — per-launch 2.09→1.46 is the robust signal. | **WIN (provisional, 1 run)** |
| 2026-12-09 | NEW BASELINE (post-instrumentation: present bucket + averaged renderer stats). 4P online-host, no balls, 1080p, log 20261209_124200. | **48 FPS; frame_total 16.08 + present 3.46 ≈ 19.5ms, fully accounted.** Physics only 3.35 (light scene, iters 1.2). RENDER-BOUND: scene_render 8.64 (extract 2.29, scene_draw 3.83, canvas.scene ~2.3 unattributed) + present 3.46. GPU-side ≈ 5.8ms fixed. | BASELINE |
| 2026-12-09 | #10 --res 900 vs 1080p (logs 124751 vs 124200; heavier combat in 900p run — compare buckets not FPS) | present 3.46→3.25, scene_render 8.64→8.52, extract/particles/floor flat — within noise. GPU cost is fixed upload/submit overhead, NOT raster-bound. | **REJECTED → do-not-retry** |
| 2026-12-10 | #9 pair cull 77→52 (never fired at 77 — arena is 64 across; max real interaction ~48-50) | pairs_culled 0 → 825/session (3-ball 4P). physics 12.98→11.93ms vs prior ball-mode log but WITHIN run-to-run variance — honest verdict: pure hygiene win, sub-0.5ms, now actually firing. | **SHIPPED (small win)** |
| 2026-12-10 | #13 floor mesh tier IMPLEMENTED (plans/floor_mesh_tier_plan.md): SMALL 1700-quad field set drawn when the baked arena fits; BIG stays the only build target; shadows template to active tier, dome bakes double-write; self-healing dirty-recopy on rebuild→cached transitions; --bigfloor kill-switch; headless parity asserts pass. | Expected floor_mesh_draw ~1.8→~0.9ms on standard arenas (upload 600→267KB + idx 106→47KB). 2026-12-10 USER VISUAL TOUR PASSED (shadows/dome/hazards/arenas). ONE unreproduced sighting: board invisible on the MENU during the first boot of the new build only — gone on relaunch, both with and without --bigfloor; suspect first-run JIT state. IF IT RECURS: note what preceded it + probe with FLAT FLOOR toggle off/on (full rebake) — if that restores the board, the bug is in the bake→small-copy handoff. Numeric floor_mesh_draw A/B still unmeasured. | SHIPPED (visuals confirmed; A/B pending) |
| 2026-12-10 | Ladybug exact-bounds clears: clear_ladybug_bounded (2× margin-28 ≈ 370k cells/frame per ladybug) → clear_ladybug_exact over the stamp kernel's own recorded AABB (~15-20k cells, 1×). Same bounds-atomics trick as beetle stamps; slots: referee 0, test 1, circle 2+. clear_ladybug_bounded now legacy/uncalled. | Est. ~0.5-1ms off beetle_render (2.98ms with referee on vs ~1.9 in referee-off logs). 2026-12-10 user visual check passed (no trails/artifacts reported). Numeric A/B pending. | SHIPPED (visuals confirmed; A/B pending) |
| 2026-12-09 | #12 dirty-region extract IMPLEMENTED (static index + exact per-entity windows; plans/dirty_region_plan.md has audit + design). Default ON, --fullextract kill-switch, --extractaudit parity harness. Headless JIT smoke test passed. | **extract_all 2.29→1.03ms, scene_render 8.64→7.30, 48→50 FPS** (4-bot scene, 120k window cells vs 1.52M full scan). First audit tour caught ONE gap — referee ladybug 30° flight tilt vs box height, vtype 37/38 on 92% of frames — box widened, SECOND AUDIT TOUR CLEAN (0 mismatches). Fuller tour (balls/UFO/arena switches) accrues in normal play via extract_audit.log. | **WIN (audit-clean)** |
