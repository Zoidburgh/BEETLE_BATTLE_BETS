# Floor Mesh Tier Plan — shrink the per-frame mesh upload

Status: **IMPLEMENTED 2026-12-10**, awaiting user visual tour + A/B.
As-built deltas from the plan: the SMALL copy is marked dirty on EVERY
rebuild frame and lazily re-copied on the next cached frame (self-healing —
a missed floor-cache invalidation can no longer draw stale SMALL data);
shadow builder takes the target fields as ti.template() args (2 instantiated
variants, both warmed at boot); copy parity + dome double-write verified
headless in _extract_smoke_test.py. Perf log line: `floor_mesh_tier:`.
Goal: floor_mesh_draw ~1.8ms → ~0.9ms on standard arenas by uploading a
right-sized vertex buffer instead of the fixed 4000-quad one.

## Why this works (cost model)

GGUI uploads the FULL field capacity on every scene.mesh call (~2.5ms/MB,
measured — see taichi-ggui-buffer-cost). The merged floor+dome+shadow call
uploads TOTAL_MESH_VERTS = 16,609 verts × 3 fields (pos/normal/color) × 12B
≈ 600KB/frame + ~106KB indices. The floor block (MAX_FLOOR_QUADS 4000 =
16,000 verts) is 96% of that, while typical cached arenas use ~1,300-1,700
quads → ~1ms/frame is slack upload.

This is NOT ledger candidate #8 (cap shrink, REJECTED for floor-hole risk):
here overflow falls back to the big buffer — nothing is ever dropped.

## Design

Two field SETS, one draw call either way (never a second scene.mesh — that's
the ~2ms-per-call iGPU tax the July merges exist to avoid):

- BIG (exists today): floor 4000 quads + dome 312 + shadow 297 verts.
  Layout unchanged: [floor 0..16000)[dome][shadow tail].
- SMALL (new): identical layout, floor capacity SMALL_FLOOR_QUADS = 1700
  → 6,800+312+297 = 7,409 verts ≈ 267KB. Own SHADOW_VERT_BASE_SMALL and
  own prebuilt index arrays (all three variants: dome+shadow+floor,
  shadow+floor, dome+shadow — mirroring today's).

**Load-bearing invariants:**

1. **BIG is the only build target.** Every floor-writing kernel
   (extract_voxels floor branches, merge_interior_floor, hole edge, board
   break, SDF snap) keeps writing the BIG fields untouched. SMALL is only
   ever a COPY destination.
2. **Tier is chosen exactly once per floor-cache bake** (the moment
   cached_floor_count becomes known): count ≤ 1700 → one copy kernel
   (BIG floor block → SMALL floor block) + active_tier = SMALL; else BIG.
3. **SMALL can only be drawn while floor_cache_valid.** Every floor
   mutation in the game (ice, moving hole, board break, arena switch, bowl
   render, pit clear) already invalidates the floor cache → those frames
   rebuild in BIG and draw BIG. A stale SMALL copy is therefore impossible
   by the same mechanism that already guards the quad cache.

## Shadows and dome — the "still works" story

These two write the mesh fields EVERY frame / on events, so they must track
the active tier:

- **build_shadow_discs** (runs every frame, writes the shadow tail incl.
  collapsing unused discs to a degenerate point): parameterize the target —
  Taichi kernel with the field as ti.template() + base offset arg, called
  on the ACTIVE tier's fields each frame (template instantiates 2 variants;
  warm both at boot). The degenerate-point trick and fixed-size shadow
  index block are preserved verbatim in the SMALL index arrays.
- **_bake_dome_albedo / _write_dome_colors / refresh_default_sky** (rare:
  brightness change, biome/picker change): write BOTH tiers' dome blocks —
  bake is event-driven, so double-writing costs nothing per frame and
  removes any active-tier bookkeeping from the bake path.
- Dome VERTEX positions (static unit sphere): initialize both tiers'
  dome blocks at startup, same numpy bake.
- render() mesh-call site: pick (fields, index array, vertex_count,
  index_count, shadow/dome index offsets) from the active tier. The
  sphere-floor and --nodome legacy branches stay BIG-only (rare configs,
  zero new risk).

## Phases

1. SMALL fields + index arrays + copy kernel + tier state (+ `--bigfloor`
   flag forcing BIG — kill-switch and A/B instrument). Tier + quad count
   line in the perf log.
2. build_shadow_discs templated to active tier; dome bake double-write;
   warmups for both variants.
3. render() call-site switch.
4. A/B + visual tour.

## Test checklist (user, in-game)

- Shadows: under beetles (jump/lift), balls, referee ladybug; respawn
  (disc disappears/returns); 3-ball mode (9-disc worst case).
- Sky dome: on/off toggle, brightness slider mid-match (bake), biome
  switches, no-biome picker-derived sky.
- Floor stress: ice rounds, moving hole, board break (all should force
  BIG tier + per-frame rebuild exactly as today), every arena in the
  switcher (each bakes → re-tiers; star/squiggle likely the quad-heaviest
  — note which tier each lands in from the perf log line).
- Goal pits + bowl ring in ball mode (floor cuts rebake correctly).
- --spherefloor and --nodome still render.
- A/B: floor_mesh_draw avg with/without --bigfloor, same arena.

## Expected

Standard arenas: floor_mesh_draw ~1.8 → ~0.9ms (vertex ~600→267KB + index
~106→47KB). Quad-heavy/hazard states: unchanged (BIG, as today). Combined
with HIDE PANEL (~1.1ms) this is the last practical CPU render cut before
the ~6ms GPU present/submit floor (perf_plan.md do-not-retry).

## Risks

| Risk | Mitigation |
|---|---|
| Stale SMALL copy after floor change | invariant 3: cache invalidation already gates every mutation; SMALL drawable only while cache valid |
| Shadow tail written to wrong tier | single active_tier source of truth read at both the shadow build and the draw, same frame; --bigfloor to bisect |
| Index/vertex base mismatch in SMALL arrays | arrays generated by the same loops as BIG with a base parameter, not hand-copied |
| Worst-case arena > 1700 quads flapping between tiers | tier picked per bake, not per frame; hysteresis unnecessary (count is constant while cached) |
| Taichi template recompile (2 variants) | warm both at boot like other kernels |
