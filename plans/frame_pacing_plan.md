# Frame Pacing Plan — smooth motion, not just high average FPS

Status: **Phases 0-2 LANDED 2026-12-16** (same day). Phase 0 instrumentation in
(pacing percentiles/histogram/spike-attribution in perf log + GUI line,
refresh-rate detection at boot). Phase 1: extract audit toured CLEAN by user
(windowed extract already live: extract_all 2.3 -> 0.73ms light / 1.42ms 4P);
HIDE PANEL deferred — user wants the panel visible while testing. Phase 2:
vsync default flipped ON (--novsync = escape hatch) after feel test passed
("not fluctuating too much") — measured BEFORE: light scene p50/p95 16.9/18.2ms
wandering across two buckets at "60 FPS"; ball mode 20.9/27.5 across three.
AFTER (vsync, heavy 4P+hazards tail): 59% of frames in one bucket ~30 FPS.
REMAINING: heavy-scene limiter is PHYSICS, not render — 12.4ms @ 2 substeps/
frame in 4P hazard brawls, spike attribution names physics +13-21ms on every
hitch. That's ball/collision perf-ledger territory (Phase 3 here only tracks
it). Light-scene true cost ~16.8ms straddles the 16.7 lock line: ~1-2ms shave
(beetle_render 2.13ms staging? physics 2.56ms light?) buys the clean 60 lock. Motivation: user reports beetle voxels look choppy
when turning even at 50+ FPS. Diagnosis: chop = VARIANCE in displayed motion
per screen refresh, not low average. Average FPS is the wrong metric; this
plan targets frame-time *consistency*.

## The mechanism (why chop happens at "above 50 FPS")

1. **Vsync is OFF by default** (get_vsync_from_args, window creation
   beetle_physics.py ~20615). Frames present whenever they finish. A 60Hz
   monitor still refreshes on its own clock, so an unsynced ~50 FPS stream
   gets sampled irregularly: some refreshes show a new frame, some repeat the
   old one, plus tearing. Motion delta per REFRESH varies frame to frame —
   that variance IS the judder. It's most visible during fast rotation
   because that's when per-frame motion is largest (horn tip ~0.5 voxel/frame
   at full turn).
2. **Frame-time variance on top**: perf history shows big run-to-run variance
   (render-perf memory). Even the frames that do arrive aren't evenly spaced.
3. Voxel re-rasterization shimmer during rotation is a separate, inherent
   artifact (translation has frac-offset smoothing; rotation can't) — pacing
   won't remove it, but uniform pacing + more frames = smaller, evenly-timed
   rotation steps, which reads much calmer.

## Why the fix will work (the argument, up front)

- Judder from unsynced/variable presentation is a *delivery* artifact with a
  known cure: frame time consistently under 16.67ms + vsync ON = every
  refresh shows exactly one new frame, every frame shows equal motion.
  This is standard real-time practice, not a hypothesis about our code.
- The throughput headroom is already measured, not hoped for:
  - 12-09 baseline: light scene ~19.5ms frame, render-bound. Physics only
    ~3.4ms — no risk from the simulation side.
  - Dirty-region extract (plans/dirty_region_plan.md) is ALREADY IMPLEMENTED,
    default ON, machine-verifiable via --extractaudit: extract_all 2.3 →
    ~0.6-0.8ms expected (needs the acceptance tour + A/B).
  - HIDE PANEL / GUI collapse: ~1.2ms measured.
  - GPU floor ~5.8ms (resolution-independent) — comfortably under 16.67ms,
    so the ceiling is CPU-side work, which is exactly what's being cut.
  - Sum: ~19.5 − 1.5 − 1.2 ≈ 16.5-17ms → light scenes cross under 16.67ms.
- Every step is verifiable: parity audit for correctness, and Phase 0 adds
  the actual judder metric (frame-time p95 / histogram) so "smoother" is a
  number, not an eyeball claim.

## Phases

### Phase 0 — measure pacing (no behavior change)
Add to the perf logger (rolling 120-frame window like the renderer breakdown):
- frame-time p50 / p95 / p99 and a histogram bucket count
  (<16.7 / 16.7-20 / 20-25 / 25-33 / >33ms),
- a spike attribution line: when a frame exceeds p50 × 1.5, log which perf
  bucket grew (catches JIT-recompile spikes — the float()-arg lesson — GC,
  hazard bursts),
- run one light-scene and one 3-ball-scrum capture as the BEFORE record in
  perf_plan.md.
Acceptance: we can state "p95 = Xms, N% of frames in the 16.7ms bucket"
before touching anything.

### Phase 1 — land the throughput already built
1. Run the --extractaudit acceptance tour from dirty_region_plan.md (deaths,
   goals, board break, ice, multi-ball, UFO+ladybug, mines now too — they
   have extract boxes, verify coverage) → zero mismatches.
2. Perf A/B extract_all (full vs windowed) → log in perf_plan.md ledger.
3. HIDE PANEL default-on in gameplay (menu unchanged) or equivalent GUI
   collapse → ~1.2ms.
Acceptance: light-scene p50 ≤ 16.0ms with Phase 0 stats proving it.

### Phase 2 — turn pacing ON
1. Flip the vsync default to ON (keep --novsync as the escape hatch; swap the
   flag pair's sense). With frame time < 16.67ms, present blocks until the
   next refresh: perfectly even 16.67ms cadence, zero tearing. The present
   bucket (already outside frame_total) absorbs the wait — frame_total stays
   honest.
2. Verify with Phase 0 stats: the histogram should collapse into the 16.7ms
   bucket; p95 ≈ p50. Feel pass on turning chop — this is the moment the
   user's complaint should audibly improve.
3. Risk: a frame that misses the refresh costs a full extra 16.67ms (classic
   vsync cliff). That's why Phase 1 must land FIRST and p95 (not p50) is the
   gate — if p95 is 16.5ms we're too close to the cliff and need more
   headroom before flipping the default.

### Phase 3 — heavy scenes (can't hold 60)
Heavy brawls (~50 FPS today) will still dip under vsync. Mitigations in
preference order:
1. Spike hunting from Phase 0 attribution — one-off >33ms frames read as
   hitches and are usually fixable (recompiles, Python-side field writes).
2. Keep cutting throughput via the existing perf ledger until heavy p95 < 16.7.
3. Document the VRR option for the user: a FreeSync/G-Sync display makes
   sub-60 pacing smooth with ZERO code (monitor displays frames when ready).
   Worth one line in the README; not a code deliverable.
Explicitly REJECTED: frame-rate caps below 60 (30-lock feels worse for an
action game) and physics-substep manipulation (changes feel — never trade
feel for pacing).

## Steam / general-hardware reframe (2026-12-16)

Target player, not the dev laptop: assume a **60Hz non-VRR display and a
mid-range GPU** (the worst common case — that's where 40-55 FPS judder is
ugliest and where no hardware bails us out). Dev laptop (120Hz Arc 130V,
likely Adaptive Sync) is the BEST case and must not calibrate decisions.

What this adds to the plan:

1. **Pacing options in the settings menu, not just launch flags** (Phase 2
   deliverable): VSYNC toggle (default ON) and a FRAME CAP selector
   (UNCAPPED / 60 / 30). The 30 cap exists because 30-locked at 60Hz is
   perfectly even — a weak-GPU player's escape from the judder band. Store
   with the other persisted settings.
2. **Read the display refresh rate at launch** and surface it in the perf
   log + an FPS-overlay line. Pacing targets are refresh-relative: a 60Hz
   player needs 60-or-stable-30; a 144Hz player paces evenly at 48/72/144.
3. **Throughput budget is set by min-spec, not the dev box.** The ~5.8ms GPU
   floor was measured on Arc 130V; on an older iGPU it's worse. Phase 1's
   acceptance ("p50 ≤ 16ms light scenes") holds for the dev box, but the
   real gate before Steam is the same measurement on a designated min-spec
   machine (pick one when closer to launch — e.g. a several-year-old iGPU
   laptop). The Phase 0 instrumentation ships in the build, so ANY machine
   (playtesters') can produce the histogram — that's the data channel for
   tuning beyond one laptop.
4. **Scalable detail lever (backlog, only if min-spec demands it)**: a
   PARTICLE DETAIL setting scaling dust/debris counts (the knobs already
   exist per-effect). Physics/feel never scales — visual counts only.
5. VRR remains a free win for players who have it (note in store-page/README
   recommended specs: "FreeSync/G-Sync recommended") — but the design must
   be smooth WITHOUT it, which is what the vsync default + 30-cap + budget
   work delivers.

## Non-goals
- Rotation re-rasterization shimmer (inherent to voxel stamping; separate
  problem, likely never worth the render-path rework).
- --res changes (do-not-retry list; GPU floor is resolution-independent).
