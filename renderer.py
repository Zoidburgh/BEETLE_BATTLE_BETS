import math
import taichi as ti
import numpy as np
import simulation
from grid import *

# ===== ARENA FLICKER ROOT CAUSE (2026-12-19): Taichi 1.7 GGUI dangling buffer =====
# taichi/ui/scene.py builds every mesh/particles vertex buffer as a FRESH
# temporary numpy array per call (staging_buffer.get_vbo_field_v2), fills it,
# and hands the C++ renderer only its RAW ADDRESS (utils.get_field_info:
# FieldSource.HostMappedPtr, field.ctypes.data) — keeping no Python reference.
# The array is freed when scene.mesh() returns, but the renderer reads that
# address later at draw time. When Python reuses the memory first (heavy
# allocation: title explode, match start, loading) the floor mesh draws
# garbage -> the arena vanishes / flickers while every count and cache flag
# was correct. Fix: one PERMANENT buffer per (vertex field, size), reused
# every frame, so the address never dangles.
import sys as _sys
# NOT `import taichi.ui.scene` — `taichi.ui` resolves to taichi/ui/ui.py and
# that import raises; the real module is already loaded under this name
_ti_ui_scene = _sys.modules['taichi.ui.scene']

_persistent_vbos = {}


def _persistent_vbo_field_v2(vertices):
    n = vertices.shape[0]
    key = (id(vertices), n)
    vbo = _persistent_vbos.get(key)
    if vbo is None:
        vbo = np.zeros((n, 3 + 3 + 2 + 4), dtype=np.float32)  # pos, normal, tex, color (Taichi's layout)
        _persistent_vbos[key] = vbo
    return vbo


_ti_ui_scene.get_vbo_field_v2 = _persistent_vbo_field_v2

# Maximum number of voxels to render
# Kept tight: scene.particles() uploads the FULL field capacity every frame
# (measured ~2.5ms per MB on CPU backend), so slack costs real frame time.
# Typical usage: arena ~4000 + 4 beetles ~4800 + live debris ~2000 = ~11000;
# bg themes add up to 8000. Overflow just skips rendering excess particles.
MAX_VOXELS = 16000

# Particle render caps - prevents high water mark from tanking FPS
# These cap how many particle slots we CHECK (not just render) to avoid
# iterating over thousands of inactive slots after spray attacks
MAX_DEBRIS_CHECK = 5000   # Cap debris iteration (actual active usually < 500)
MAX_SPRAY_CHECK = 500     # Cap spray iteration (actual active usually < 100)
MAX_SILK_CHECK = 600      # Cap silk iteration (matches MAX_SILK)

# Voxel type constants (must match simulation.py)
MOLTEN = 3
DEBRIS = 4

# Taichi fields for rendering
num_voxels = ti.field(dtype=ti.i32, shape=())
voxel_positions = ti.Vector.field(3, dtype=ti.f32, shape=MAX_VOXELS)
voxel_colors = ti.Vector.field(3, dtype=ti.f32, shape=MAX_VOXELS)
voxel_radii = ti.field(dtype=ti.f32, shape=MAX_VOXELS)  # Per-vertex radius for mixed voxel/debris sizes

# === PARTICLE SMALL TIER (perf_bigwins_plan.md Part A, 2026-12-16) ===
# scene.particles uploads FULL field capacity per call (index_count only limits
# drawing), so a light scene with ~2.4k live voxels still paid the 16000-slot
# upload (~1.1ms). Same cure as the floor mesh tier: when the frame's count
# fits, GPU-copy the head into these small fields and draw THEM (~0.4ms
# upload). Heavy frames (bg themes, debris storms) use the full buffer as
# before — per-frame decision, no hysteresis needed (copy cost is trivial).
SMALL_VOXELS = 6000
voxel_positions_small = ti.Vector.field(3, dtype=ti.f32, shape=SMALL_VOXELS)
voxel_colors_small = ti.Vector.field(3, dtype=ti.f32, shape=SMALL_VOXELS)
voxel_radii_small = ti.field(dtype=ti.f32, shape=SMALL_VOXELS)

@ti.kernel
def copy_voxels_to_small(n: ti.i32):
    for i in range(SMALL_VOXELS):
        if i < n:
            voxel_positions_small[i] = voxel_positions[i]
            voxel_colors_small[i] = voxel_colors[i]
            voxel_radii_small[i] = voxel_radii[i]

# Sub-voxel render offsets per owner (slots 0-3 = beetles, 4 = ball): the
# fractional position that integer voxel-grid placement discards. Applied to
# rendered particle positions ONLY, so beetle/ball motion glides at sub-voxel
# resolution instead of stepping voxel-to-voxel. Grid/collision never see it.
owner_frac_offset = ti.Vector.field(3, dtype=ti.f32, shape=10)  # 0-3 beetles, 4 ball, 5 ladybug (referee), 6-7 balls 2-3, 8 bomb, 9 UFO

# Floor mesh fields (flat quads + bevel skirts — single merged mesh for one draw call)
# Capacity kept tight: scene.mesh() uploads the FULL vertex buffer every frame
# regardless of vertex_count, so slack costs milliseconds. Observed peak across
# arenas ~1500 quads; render() warns if a rebuild ever overflows this.
MAX_FLOOR_QUADS = 20000  # BUILD target (draw tiers SMALL 1700 / MED 4800 / LARGE 8000 / BIG 20000 (T: BIG HILL needs 16000);
                         # each frame draws the smallest tier that fits, so only a floor that
                         # NEEDS > 4800 quads pays the big upload)
MAX_FLOOR_VERTS = MAX_FLOOR_QUADS * 4

# Sky dome vertices ride in the TAIL of the floor mesh fields (indices
# MAX_FLOOR_VERTS..+SKY_DOME_VERTS) so the dome adds ZERO draw calls — a
# separate scene.mesh call costs ~2ms fixed overhead on iGPUs (measured
# 2026-07-08, same as the shadow mesh call). Floor quad writes are all
# guarded < MAX_FLOOR_QUADS so they never touch the tail.
SKY_DOME_SEGS = 24
SKY_DOME_RINGS = 13
SKY_DOME_RADIUS = 300.0  # bg voxels top out ~220; must stay inside far plane
SKY_DOME_VERTS = SKY_DOME_SEGS * SKY_DOME_RINGS  # 312 verts — upload cost is noise

# Shadow discs ride this SAME mesh call too (perf_plan.md candidate #2,
# 2026-07-24): their verts live in a reserved tail AFTER the dome block, and
# their index block is FIXED-SIZE — unused discs collapse to a degenerate
# point below the world (zero-area triangles rasterize to nothing) — so the
# variable floor block can stay the index_count-truncated tail. This kills
# the separate scene.mesh call shadows used to pay (~2ms fixed on iGPUs).
MAX_SHADOW_DISCS = 9  # 4 beetles + 3 balls (MB2) + ladybug + spare — 6 crashed the mesh draw with --balls 3 (7 discs > buffer)
SHADOW_DISC_SEGMENTS = 32
# RINGS (user 2026-12-28): with only a rim the disc ran in straight lines up to 10 voxels long, and the ground came through where slopes
# meet (up to 21% of a shadow hidden, dunes). 8 rings: 0-1%. Check: plans/combat_audit_tools/shadow_drape_check.py
SHADOW_DISC_RINGS = 8
SHADOW_VERTS_PER_DISC = SHADOW_DISC_SEGMENTS * SHADOW_DISC_RINGS + 1  # center + rings (inside first)
SHADOW_TRIS_PER_DISC = SHADOW_DISC_SEGMENTS * (2 * SHADOW_DISC_RINGS - 1)
MAX_SHADOW_VERTS = MAX_SHADOW_DISCS * SHADOW_VERTS_PER_DISC
MAX_SHADOW_INDICES = MAX_SHADOW_DISCS * SHADOW_TRIS_PER_DISC * 3
SHADOW_VERT_BASE = MAX_FLOOR_VERTS + SKY_DOME_VERTS
TOTAL_MESH_VERTS = SHADOW_VERT_BASE + MAX_SHADOW_VERTS

num_floor_quads = ti.field(dtype=ti.i32, shape=())
floor_vertices = ti.Vector.field(3, dtype=ti.f32, shape=TOTAL_MESH_VERTS)
floor_normals = ti.Vector.field(3, dtype=ti.f32, shape=TOTAL_MESH_VERTS)
floor_colors = ti.Vector.field(3, dtype=ti.f32, shape=TOTAL_MESH_VERTS)

# Floor texture contrast (runtime-tunable — changing these won't trigger kernel recompilation)
stone_coarse_strength = ti.field(dtype=ti.f32, shape=())   # ±coarse patch variation
stone_fine_strength = ti.field(dtype=ti.f32, shape=())     # ±fine grain variation
stone_temp_strength = ti.field(dtype=ti.f32, shape=())     # ±warm/cool shift
stone_coarse_strength[None] = 0.035
stone_fine_strength[None] = 0.055
stone_temp_strength[None] = 0.02

# Silk emissive brightness (runtime-tunable)
silk_emissive = ti.field(dtype=ti.f32, shape=())
silk_emissive[None] = 2.8

# Pre-computed numpy index array (static quad pattern) — avoids GPU-CPU sync
_floor_indices_np = np.zeros(MAX_FLOOR_QUADS * 6, dtype=np.int32)
for _q in range(MAX_FLOOR_QUADS):
    _bv, _bi = _q * 4, _q * 6
    _floor_indices_np[_bi:_bi+6] = [_bv, _bv+1, _bv+2, _bv, _bv+2, _bv+3]

SKIRT_DEPTH = 2.0
SKIRT_SHADE = 0.55

# Shadow disc params (geometry lives in the floor-field tail, see
# SHADOW_VERT_BASE above — perfect circles instead of grid-based blobs)
num_shadow_discs = ti.field(dtype=ti.i32, shape=())
shadow_disc_params = ti.Vector.field(3, dtype=ti.f32, shape=MAX_SHADOW_DISCS)  # [x, z, radius]

# Pre-computed numpy index array (a fan in the middle, bands between the rings),
# pre-shifted into the shadow tail of the floor fields
_shadow_tris = []
for _d in range(MAX_SHADOW_DISCS):
    _center = SHADOW_VERT_BASE + _d * SHADOW_VERTS_PER_DISC
    for _s in range(SHADOW_DISC_SEGMENTS):
        _s2 = (_s + 1) % SHADOW_DISC_SEGMENTS
        _shadow_tris.append((_center, _center + 1 + _s, _center + 1 + _s2))
        for _ri in range(SHADOW_DISC_RINGS - 1):
            _in = _center + 1 + _ri * SHADOW_DISC_SEGMENTS
            _out = _in + SHADOW_DISC_SEGMENTS
            _shadow_tris.append((_in + _s, _out + _s, _out + _s2))
            _shadow_tris.append((_in + _s, _out + _s2, _in + _s2))
_shadow_indices_np = np.array(_shadow_tris, dtype=np.int32).reshape(-1)
del _shadow_tris

# === Sky dome mesh (BACKGROUND_ART_PLAN.md) ===
# A low-poly sphere far behind the background voxels with a per-vertex
# horizon->zenith gradient per biome. World-anchored, so the gradient pans
# with camera pitch/yaw — the depth cue a flat clear color can't give.
# Probe result (2026-07-08, offscreen GGUI test): scene.mesh shades as
# EXACTLY albedo * ambient_light when normals face away from all point
# lights (zero diffuse/specular leak, no attenuation, linear, and winding
# is not culled). Dome albedo is therefore baked as
# desired_color / (AMBIENT_BASE * base_light_brightness) and re-baked
# whenever the brightness changes — the on-screen color is deterministic.
# Geometry lives in the floor-field TAIL (see SKY_DOME_SEGS above): the
# dome block sits FIRST in the merged index array so index_count =
# SKY_DOME_INDEX_COUNT + floor_count * 6 stays contiguous from 0.
AMBIENT_BASE = (0.26, 0.26, 0.29)  # scene.ambient_light = AMBIENT_BASE * base_light_brightness

_dome_verts_np = np.zeros((SKY_DOME_VERTS, 3), dtype=np.float32)
_dome_sin_elev_np = np.zeros(SKY_DOME_VERTS, dtype=np.float32)
for _ri in range(SKY_DOME_RINGS):
    _elev = -0.5 * np.pi + np.pi * _ri / (SKY_DOME_RINGS - 1)
    for _si in range(SKY_DOME_SEGS):
        _az = 2.0 * np.pi * _si / SKY_DOME_SEGS
        _vi = _ri * SKY_DOME_SEGS + _si
        _dome_verts_np[_vi] = (np.cos(_az) * np.cos(_elev) * SKY_DOME_RADIUS,
                               np.sin(_elev) * SKY_DOME_RADIUS,
                               np.sin(_az) * np.cos(_elev) * SKY_DOME_RADIUS)
        _dome_sin_elev_np[_vi] = np.sin(_elev)

_dome_indices_np = np.zeros((SKY_DOME_RINGS - 1) * SKY_DOME_SEGS * 6, dtype=np.int32)
_di = 0
for _ri in range(SKY_DOME_RINGS - 1):
    for _si in range(SKY_DOME_SEGS):
        _v00 = _ri * SKY_DOME_SEGS + _si
        _v01 = _ri * SKY_DOME_SEGS + (_si + 1) % SKY_DOME_SEGS
        _dome_indices_np[_di:_di + 6] = [_v00, _v00 + SKY_DOME_SEGS, _v01 + SKY_DOME_SEGS,
                                         _v00, _v01 + SKY_DOME_SEGS, _v01]
        _di += 6
SKY_DOME_INDEX_COUNT = len(_dome_indices_np)

# Merged index arrays: [dome?][shadow (fixed-size)][floor (variable tail)].
# index_count truncates only the LAST block, so the fixed shadow block sits
# before the floor quads; unused discs draw as degenerate points (free).
_dome_only_indices_np = (_dome_indices_np + MAX_FLOOR_VERTS).astype(np.int32)
_dome_shadow_floor_indices_np = np.concatenate([_dome_only_indices_np, _shadow_indices_np, _floor_indices_np])
_shadow_floor_indices_np = np.concatenate([_shadow_indices_np, _floor_indices_np])
_dome_shadow_indices_np = np.concatenate([_dome_only_indices_np, _shadow_indices_np])

# Write dome verts + outward normals (away from interior lights -> ambient-
# only shading) into the floor-field tail once; quad kernels never touch it.
# Shadow tail starts collapsed below the world (degenerate until built).
_dome_init_np = np.zeros((TOTAL_MESH_VERTS, 3), dtype=np.float32)
_dome_init_np[MAX_FLOOR_VERTS:SHADOW_VERT_BASE] = _dome_verts_np
_dome_init_np[SHADOW_VERT_BASE:, 1] = -500.0
floor_vertices.from_numpy(_dome_init_np)
_dome_init_np[SHADOW_VERT_BASE:, 1] = 0.0
_dome_init_np[MAX_FLOOR_VERTS:SHADOW_VERT_BASE] = _dome_verts_np / SKY_DOME_RADIUS
floor_normals.from_numpy(_dome_init_np)
del _dome_init_np

# === FLOOR MESH SMALL TIER (plans/floor_mesh_tier_plan.md, 2026-12-10) ===
# GGUI uploads FULL field capacity per scene.mesh call (~2.5ms/MB); the
# 4000-quad floor block is 96% of a ~600KB/frame upload while typical cached
# arenas use ~1300-1700 quads. A second, small field set (same layout:
# [floor][dome][shadow]) is drawn instead whenever the baked arena fits.
# INVARIANTS: BIG stays the only build target (all floor-writing kernels
# untouched); SMALL is a copy made from BIG; rebuild frames (skip_floor==0:
# ice/hole/board-break/bake) always draw BIG fresh, and every rebuild marks
# the SMALL copy dirty so the next cached frame re-copies — stale SMALL is
# structurally impossible even if an invalidation call were missing.
SMALL_FLOOR_QUADS = 1700
SMALL_FLOOR_VERTS = SMALL_FLOOR_QUADS * 4
SHADOW_VERT_BASE_SMALL = SMALL_FLOOR_VERTS + SKY_DOME_VERTS
SMALL_TOTAL_MESH_VERTS = SHADOW_VERT_BASE_SMALL + MAX_SHADOW_VERTS

floor_small_vertices = ti.Vector.field(3, dtype=ti.f32, shape=SMALL_TOTAL_MESH_VERTS)
floor_small_normals = ti.Vector.field(3, dtype=ti.f32, shape=SMALL_TOTAL_MESH_VERTS)
floor_small_colors = ti.Vector.field(3, dtype=ti.f32, shape=SMALL_TOTAL_MESH_VERTS)

# Small-tier merged index arrays — generated by the SAME patterns as BIG
# with the small bases (floor quad pattern is position-independent, so a
# slice of the big floor index array is exact)
_floor_indices_small_np = _floor_indices_np[:SMALL_FLOOR_QUADS * 6].copy()
_dome_only_indices_small_np = (_dome_indices_np + SMALL_FLOOR_VERTS).astype(np.int32)
_shadow_indices_small_np = (_shadow_indices_np - SHADOW_VERT_BASE + SHADOW_VERT_BASE_SMALL).astype(np.int32)
_dome_shadow_floor_indices_small_np = np.concatenate(
    [_dome_only_indices_small_np, _shadow_indices_small_np, _floor_indices_small_np])
_shadow_floor_indices_small_np = np.concatenate(
    [_shadow_indices_small_np, _floor_indices_small_np])

# Dome verts + outward normals into the SMALL tail (same bake as BIG above);
# shadow tail starts collapsed below the world
_dome_init_small_np = np.zeros((SMALL_TOTAL_MESH_VERTS, 3), dtype=np.float32)
_dome_init_small_np[SMALL_FLOOR_VERTS:SHADOW_VERT_BASE_SMALL] = _dome_verts_np
_dome_init_small_np[SHADOW_VERT_BASE_SMALL:, 1] = -500.0
floor_small_vertices.from_numpy(_dome_init_small_np)
_dome_init_small_np[SHADOW_VERT_BASE_SMALL:, 1] = 0.0
_dome_init_small_np[SMALL_FLOOR_VERTS:SHADOW_VERT_BASE_SMALL] = _dome_verts_np / SKY_DOME_RADIUS
floor_small_normals.from_numpy(_dome_init_small_np)
del _dome_init_small_np

@ti.kernel
def copy_floor_block_to_small(quad_count: ti.i32):
    """Copy the baked floor quads BIG -> SMALL (verts+normals+colors).
    Runs once per bake / per rebuild->cached transition, never per frame."""
    n = ti.min(quad_count, SMALL_FLOOR_QUADS) * 4
    for v in range(n):
        floor_small_vertices[v] = floor_vertices[v]
        floor_small_normals[v] = floor_normals[v]
        floor_small_colors[v] = floor_colors[v]

# === FLOOR MESH MEDIUM TIER (2026-12-23) ===
# Same idea one step up: BIG is now 8000 quads (smooth terrain arenas can need
# it), but a floor that fits 4800 draws from these fields - so raising the
# build cap costs nothing on arenas that don't need it.
MED_FLOOR_QUADS = 4800
MED_FLOOR_VERTS = MED_FLOOR_QUADS * 4
SHADOW_VERT_BASE_MED = MED_FLOOR_VERTS + SKY_DOME_VERTS
MED_TOTAL_MESH_VERTS = SHADOW_VERT_BASE_MED + MAX_SHADOW_VERTS
floor_med_vertices = ti.Vector.field(3, dtype=ti.f32, shape=MED_TOTAL_MESH_VERTS)
floor_med_normals = ti.Vector.field(3, dtype=ti.f32, shape=MED_TOTAL_MESH_VERTS)
floor_med_colors = ti.Vector.field(3, dtype=ti.f32, shape=MED_TOTAL_MESH_VERTS)
_floor_indices_med_np = _floor_indices_np[:MED_FLOOR_QUADS * 6].copy()
_dome_only_indices_med_np = (_dome_indices_np + MED_FLOOR_VERTS).astype(np.int32)
_shadow_indices_med_np = (_shadow_indices_np - SHADOW_VERT_BASE + SHADOW_VERT_BASE_MED).astype(np.int32)
_dome_shadow_floor_indices_med_np = np.concatenate(
    [_dome_only_indices_med_np, _shadow_indices_med_np, _floor_indices_med_np])
_shadow_floor_indices_med_np = np.concatenate([_shadow_indices_med_np, _floor_indices_med_np])
_dome_init_med_np = np.zeros((MED_TOTAL_MESH_VERTS, 3), dtype=np.float32)
_dome_init_med_np[MED_FLOOR_VERTS:SHADOW_VERT_BASE_MED] = _dome_verts_np
_dome_init_med_np[SHADOW_VERT_BASE_MED:, 1] = -500.0
floor_med_vertices.from_numpy(_dome_init_med_np)
_dome_init_med_np[SHADOW_VERT_BASE_MED:, 1] = 0.0
_dome_init_med_np[MED_FLOOR_VERTS:SHADOW_VERT_BASE_MED] = _dome_verts_np / SKY_DOME_RADIUS
floor_med_normals.from_numpy(_dome_init_med_np)
del _dome_init_med_np


@ti.kernel
def copy_floor_block_to_med(quad_count: ti.i32):
    """Copy the baked floor quads BIG -> MED (verts+normals+colors)."""
    n = ti.min(quad_count, MED_FLOOR_QUADS) * 4
    for v in range(n):
        floor_med_vertices[v] = floor_vertices[v]
        floor_med_normals[v] = floor_normals[v]
        floor_med_colors[v] = floor_colors[v]


# === FLOOR MESH LARGE TIER (2026-12-23): 8000, so only a floor that needs more
# than 8000 quads (T: BIG HILL) pays the BIG upload ===
LARGE_FLOOR_QUADS = 8000
LARGE_FLOOR_VERTS = LARGE_FLOOR_QUADS * 4
SHADOW_VERT_BASE_LARGE = LARGE_FLOOR_VERTS + SKY_DOME_VERTS
LARGE_TOTAL_MESH_VERTS = SHADOW_VERT_BASE_LARGE + MAX_SHADOW_VERTS
floor_large_vertices = ti.Vector.field(3, dtype=ti.f32, shape=LARGE_TOTAL_MESH_VERTS)
floor_large_normals = ti.Vector.field(3, dtype=ti.f32, shape=LARGE_TOTAL_MESH_VERTS)
floor_large_colors = ti.Vector.field(3, dtype=ti.f32, shape=LARGE_TOTAL_MESH_VERTS)
_floor_indices_large_np = _floor_indices_np[:LARGE_FLOOR_QUADS * 6].copy()
_dome_only_indices_large_np = (_dome_indices_np + LARGE_FLOOR_VERTS).astype(np.int32)
_shadow_indices_large_np = (_shadow_indices_np - SHADOW_VERT_BASE + SHADOW_VERT_BASE_LARGE).astype(np.int32)
_dome_shadow_floor_indices_large_np = np.concatenate(
    [_dome_only_indices_large_np, _shadow_indices_large_np, _floor_indices_large_np])
_shadow_floor_indices_large_np = np.concatenate([_shadow_indices_large_np, _floor_indices_large_np])
_dome_init_large_np = np.zeros((LARGE_TOTAL_MESH_VERTS, 3), dtype=np.float32)
_dome_init_large_np[LARGE_FLOOR_VERTS:SHADOW_VERT_BASE_LARGE] = _dome_verts_np
_dome_init_large_np[SHADOW_VERT_BASE_LARGE:, 1] = -500.0
floor_large_vertices.from_numpy(_dome_init_large_np)
_dome_init_large_np[SHADOW_VERT_BASE_LARGE:, 1] = 0.0
_dome_init_large_np[LARGE_FLOOR_VERTS:SHADOW_VERT_BASE_LARGE] = _dome_verts_np / SKY_DOME_RADIUS
floor_large_normals.from_numpy(_dome_init_large_np)
del _dome_init_large_np


@ti.kernel
def copy_floor_block_to_large(quad_count: ti.i32):
    """Copy the baked floor quads BIG -> LARGE (verts+normals+colors)."""
    n = ti.min(quad_count, LARGE_FLOOR_QUADS) * 4
    for v in range(n):
        floor_large_vertices[v] = floor_vertices[v]
        floor_large_normals[v] = floor_normals[v]
        floor_large_colors[v] = floor_colors[v]


floor_bake_log = []            # (perf_counter, cached quads, tier) per floor-cache bake (Arena Watch)
floor_tier_small = False       # last drawn tier was SMALL (kept for the perf/arena logs)
floor_tier = 'BIG'             # 'SMALL' | 'MED' | 'BIG' - the tier drawn last frame
_small_copy_dirty = True       # BIG floor block newer than the SMALL copy
_med_copy_dirty = True         # BIG floor block newer than the MED copy
_large_copy_dirty = True       # BIG floor block newer than the LARGE copy
force_big_floor = False        # --bigfloor kill-switch / A/B instrument


def pick_floor_tier(quad_count):
    """Smallest draw tier that holds quad_count quads."""
    if force_big_floor:
        return 'BIG'
    if quad_count <= SMALL_FLOOR_QUADS:
        return 'SMALL'
    if quad_count <= MED_FLOOR_QUADS:
        return 'MED'
    if quad_count <= LARGE_FLOOR_QUADS:
        return 'LARGE'
    return 'BIG'


def set_force_big_floor(on):
    global force_big_floor, floor_tier_small
    force_big_floor = on
    if on:
        floor_tier_small = False

sky_dome_enabled = False
_dome_desired_np = np.zeros((SKY_DOME_VERTS, 3), dtype=np.float32)  # target on-screen colors
_dome_baked_b = -1.0  # base_light_brightness the albedo was last baked for

@ti.kernel
def _write_dome_colors(cols: ti.types.ndarray()):
    # Writes BOTH tiers' dome blocks — bakes are event-driven (brightness/
    # biome/picker changes), so double-writing costs nothing per frame and
    # the bake path needs no active-tier bookkeeping
    for i in range(SKY_DOME_VERTS):
        c = ti.math.vec3(cols[i, 0], cols[i, 1], cols[i, 2])
        floor_colors[MAX_FLOOR_VERTS + i] = c
        floor_small_colors[SMALL_FLOOR_VERTS + i] = c
        floor_med_colors[MED_FLOOR_VERTS + i] = c
        floor_large_colors[LARGE_FLOOR_VERTS + i] = c

# Sky gradient curve: blend factor from horizon(0) to zenith(1) is
# (clamp(sin(elev)/BAND))^GAMMA. GAMMA > 1 keeps the bright horizon glow
# dominant across the low-to-mid sky and rolls it into the dark zenith only
# near the top — a fuller, stronger, smoother gradient than a smoothstep
# (whose flat shoulders dump most of the sky to zenith early and read weak).
# simulation._show_background's fog target MUST use this SAME curve — change both.
# Gradient placement in WORLD elevation sin(elev) (vertex.y / radius):
# horizon(warm) at LEVEL-SPREAD/2, zenith(cool) at LEVEL+SPREAD/2, linear
# between. LEVEL can be NEGATIVE to push the whole sunset below the world
# horizon — REQUIRED for the gameplay camera, which pitches down ~31deg and
# therefore sees the LOWER dome hemisphere; a gradient that starts at the
# equator (the old "band" model) shows that camera only the flat warm base.
# simulation._show_background's fog target uses the SAME level/spread — change both.
SKY_GRADIENT_LEVEL = -0.15   # center of the warm->cool transition
SKY_GRADIENT_SPREAD = 0.40   # width of the transition (bigger = softer)

def set_sky_dome(horizon, zenith, level=None, spread=None):
    """Enable the dome with a horizon->zenith gradient (final on-screen colors).

    Blend is linear in WORLD sin(elev): full horizon at level-spread/2, full
    zenith at level+spread/2 (level/spread default to the module constants;
    the GUI passes live slider values). simulation._show_background uses the SAME
    mapping for its fog target so fogged bg voxels melt into the dome.
    """
    global sky_dome_enabled, _dome_baked_b
    if level is None:
        level = SKY_GRADIENT_LEVEL
    if spread is None:
        spread = SKY_GRADIENT_SPREAD
    hor = np.array(horizon, dtype=np.float32)
    zen = np.array(zenith, dtype=np.float32)
    s = _dome_sin_elev_np
    low = level - spread * 0.5
    t = np.clip((s - low) / max(spread, 0.01), 0.0, 1.0)
    _dome_desired_np[:] = hor[None, :] + (zen - hor)[None, :] * t[:, None]
    sky_dome_enabled = True
    _dome_baked_b = -1.0  # force re-bake on next render

def disable_sky_dome():
    global sky_dome_enabled
    sky_dome_enabled = False

def _bake_dome_albedo(b):
    """Meshes render as albedo * ambient, so divide the desired colors out."""
    global _dome_baked_b
    amb = np.array(AMBIENT_BASE, dtype=np.float32) * max(b, 0.02)
    _write_dome_colors(np.ascontiguousarray(_dome_desired_np / amb[None, :]))
    _dome_baked_b = b

_write_dome_colors(np.zeros((SKY_DOME_VERTS, 3), dtype=np.float32))  # compile at import (avoids a mid-game JIT hitch)

# Particle radius constants
VOXEL_RADIUS = 0.407  # Standard voxel size (10% bigger)
# Beetle-only voxel size multiplier (2026-12-17, user: beetles ~10% bigger).
# A FIELD so the BEETLE VOXEL SIZE slider changes it live without recompiling
# the extract kernels. Render-only: collision/physics use the voxel grid.
beetle_voxel_scale = ti.field(dtype=ti.f32, shape=())
BEETLE_VOXEL_SCALE_DEFAULT = 1.1  # written by beetle_physics before the first render
DEBRIS_RADIUS = 0.25  # Smaller dust/debris particles

# Arena SDF shape mode for smooth border snapping
# 0=disabled, 1=circle, 2=donut, 3=x_stage, 4=barbell, 5=yinyang, 6=hourglass, 7=square_bridge, 8=circle+bowl, 9=figure8
arena_shape_mode = ti.field(ti.i32, shape=())

# Precomputed SDF cache at half-voxel resolution (257x257 covers grid 0..128 corners)
# Index (ci, ck) maps to world coords: wx = ci * 0.5 - 64.0, wz = ck * 0.5 - 64.0
# Voxel (i, k) corner v0 maps to ci=2*i-1, ck=2*k-1 etc.
EDGE_MAP_W = 2 * GRID_W + 1
sdf_cache = ti.field(dtype=ti.f32, shape=(EDGE_MAP_W, EDGE_MAP_W))

# Arena SDF dimensions per snap mode (row = mode, 8 params), filled from
# simulation.ARENAS (the single source of truth) before every precompute.
sdf_params = ti.field(dtype=ti.f32, shape=(16, 8))


def load_sdf_params():
    """simulation.ARENAS -> sdf_params rows (layout documented in arena_sdf)."""
    A = simulation.ARENAS
    p = np.zeros((16, 8), dtype=np.float32)
    p[1, :1] = [A['circle']['r']]
    p[2, :2] = [A['donut']['r'], A['donut']['inner']]
    p[3, :2] = [A['x_stage']['r'], A['x_stage']['arm']]
    p[4, :3] = [A['barbell']['center_off'], A['barbell']['circle_r'], A['barbell']['bridge']]
    yy = A['yinyang']
    p[5, :4] = [yy['outer'], yy['inner'], yy['bridge'], yy['inner'] * yy['curve_factor']]
    hg = A['hourglass']
    p[6, :3] = [hg['half_len'], hg['waist'], (hg['tip'] - hg['waist']) / hg['half_len']]
    sb = A['square_bridge']
    p[7, :5] = [sb['outer_x'], sb['outer_z'], sb['inner_x'], sb['inner_z'], sb['bridge']]
    f8 = A['figure8']
    p[9, :4] = [f8['center_off'], f8['circle_r'], f8['half_width'], np.radians(f8.get('angle', 0.0))]
    sq = A['squiggle']
    p[10, :3] = [sq['half_width'], sq['spacing'], sq['seg_half_len']]
    # Mode 11 is shared by square and cut square: use whichever is active
    _sq_name = 'cut_square' if getattr(simulation, 'CURRENT_ARENA', '') == 'cut_square' else 'square'
    p[11, :1] = [A[_sq_name]['half']]
    _st = A['tristar'] if getattr(simulation, 'CURRENT_ARENA', '') == 'tristar' else A['star']
    p[12, :5] = [_st['outer'], _st['inner'], _st['points'], np.radians(_st['tip_deg']), _st.get('circle_r', 0.0)]
    tp = A['tripad']
    p[13, :4] = [tp['pad_r'], tp['pad_dist'], tp['bridge'], np.radians(tp.get('rot_deg', 0.0))]
    # Mode 14: SHAPE arenas (clover / hexagon / gear) — the active one
    _sh = getattr(simulation, 'CURRENT_ARENA', '')
    if _sh in simulation.SHAPE_ARENAS:
        p[14, :8] = list(simulation.shape_params(_sh))
    goal_tint_on[None] = 1 if p[14, 0] == 9 else 0
    sdf_params.from_numpy(p)


# BALL BOWL: the goals (edge of the hole + the wall behind it) in their team's color
goal_tint_on = ti.field(ti.i32, shape=())
GOAL_TINT_BAND = 2.0      # width of the colored edge around the hole (voxels)
GOAL_TINT = 0.8           # how much of the team color covers the stone
BOWL_SKIRT_DEPTH = 7.0    # height of the bowl's outside border
GOAL_NET_GAP = 3.0        # the goals' nets: distance between two cords ...
GOAL_NET_CORD = 0.42      # ... how thick they are ...
GOAL_NET_COLOR = (0.80, 0.78, 0.72)
_goal_net = None          # (corners, colors) of all cords at rest, made once
# THE NETS SWING (drawing only, user 2027-01-02: what ball and beetles hit stays simulation.goal_net_out). Every knot is a weight on springs: one back to
# where it hangs, one to each knot next to it (so a hit runs through the net as a wave). The top row is tied to the goal's edge.
NET_HOME = 7.0            # how hard it is pulled back to its shape (rad/s: 7 = swings about once a second)
NET_LINK = 14.0           # how fast a wave runs through it (knots per second)
NET_CALM = 2.5            # how fast it comes to rest (per second)
NET_HIT = 1.0             # a knot right where the ball hits takes this share of the ball's speed ... (a shot of 50: the net bulges 3 voxels)
NET_HIT_WIDE = 5.0        # ... and this far away (voxels) still 60% of that
NET_STEP = 1.0 / 120.0
_net_knots = None         # where the knots hang (2 goals, rows, around, 3), which one each corner of a cord belongs to
_net_off = _net_speed = None      # how far each knot is from there, and how fast it moves
_net_awake = False
_net_skin = []            # what of the beetles lies against the nets now: (slot, goal, [x, y, z, how far past the net])
_net_first_quad = None    # where the cords start in the floor mesh (None = no nets in it)


@ti.func
def goal_tint(x: ti.f32, z: ti.f32) -> ti.i32:
    """1 = this spot of the floor belongs to a goal (its edge band or its back wall)."""
    on = 0
    if goal_tint_on[None] == 1:
        x1 = sdf_params[14, 3]
        hz = sdf_params[14, 4]
        d = simulation.goal_hole_sdf(x, z, sdf_params[14, 2], x1, hz, sdf_params[14, 5])
        if d < GOAL_TINT_BAND or (ti.abs(x) > x1 and ti.abs(z) < hz + GOAL_TINT_BAND):
            on = 1
    return on


TERRAIN_OVERLAP = 0.06      # every piece of sloped floor reaches this far over its neighbours, along its own plane (_emit_over)


@ti.func
def _before_overlap(x: ti.f32) -> ti.f32:
    """Where a corner of a floor piece was before _emit_over pushed it out: on the grid of half voxels."""
    at = ti.round(x * 2.0) * 0.5
    if ti.abs(x - at) > TERRAIN_OVERLAP + 0.001:
        at = x                                   # (a point of the outline)
    return at


@ti.kernel
def tint_goal_floor():
    """After the floor quads are built (the cells around the goals are drawn one by one,
    so the color can't smear along a merged quad)."""
    for v in range(ti.min(num_floor_quads[None], MAX_FLOOR_QUADS) * 4):
        p = floor_vertices[v]
        if goal_tint(_before_overlap(p[0]), _before_overlap(p[2])) == 1:
            team = simulation.blue_body_color[None]
            if p[0] > 0.0:
                team = simulation.red_body_color[None]
            c = floor_colors[v]
            light = (c[0] + c[1] + c[2]) / 3.0      # keeps the stone's own light and slope shade
            floor_colors[v] = c * (1.0 - GOAL_TINT) + team * GOAL_TINT * ti.min(1.0, 0.1 + 3.5 * light)


def goal_net_cords():
    """BALL BOWL: the goals' nets as flat cords, (4 corners each, their colors). Shape: simulation.goal_net_out."""
    global _goal_net, _net_knots, _net_off, _net_speed
    if _goal_net is not None:
        return _goal_net if not _net_awake else (_net_corners(), _goal_net[1])
    a = simulation.ARENAS['ballbowl']
    H = simulation.terrain_height_grid('ballbowl', extended=True)
    x0, x1, hz, c = a['goal_x0'], a['goal_x1'], a['goal_z'], a['goal_corner']
    # around the hole's edge, evenly: (x, z, outward x, outward z)
    fine = []
    for cx, cz, turn in ((x1 - c, hz - c, 0.0), (x0 + c, hz - c, 0.5), (x0 + c, -hz + c, 1.0), (x1 - c, -hz + c, 1.5)):
        for w in np.linspace(0.0, 0.5, 24):
            nx, nz = math.cos((turn + w) * math.pi), math.sin((turn + w) * math.pi)
            fine.append((cx + c * nx, cz + c * nz, nx, nz))
    fine = np.array(fine + fine[:1])
    far = np.concatenate(([0.0], np.cumsum(np.hypot(np.diff(fine[:, 0]), np.diff(fine[:, 1])))))
    n = int(round(far[-1] / GOAL_NET_GAP))
    ring = np.stack([np.interp(np.arange(n) * far[-1] / n, far, fine[:, q]) for q in range(4)], axis=1)
    ring[:, 2:] /= np.hypot(ring[:, 2], ring[:, 3])[:, None]
    fx, fz = ring[:, 0] + MID, ring[:, 1] + MID                    # (the drawing's frame: cell i is at i - 64)
    i, k = fx.astype(int), fz.astype(int)
    fx, fz = fx - i, fz - k
    top = (H[i, k] * (1 - fx) + H[i + 1, k] * fx) * (1 - fz) + (H[i, k + 1] * (1 - fx) + H[i + 1, k + 1] * fx) * fz
    rows = int(round((top.max() - a['net_low']) / GOAL_NET_GAP))
    down = np.linspace(0.0, 1.0, rows + 1)[:, None] * (top - a['net_low'])[None]
    back = np.maximum(0.0, ring[:, 2])
    out = simulation.goal_net_out(down, back[None])[0]
    P = np.stack((ring[:, 0] + ring[:, 2] * out, 33.0 + VOXEL_RADIUS + top - down, ring[:, 1] + ring[:, 3] * out), axis=2)
    shade = 1.0 - 0.45 * down / down.max()
    quads, cols, knots = [], [], []

    def cord(at, to, wide, sa, sb):
        p, q = P[at], P[to]
        knots.extend(r * n + j for r, j in (at, to, to, at))
        quads.extend((p - wide, q - wide, q + wide, p + wide))
        cols.extend((sa, sb, sb, sa))
    for j in range(n):
        side = np.array((-ring[j, 3], 0.0, ring[j, 2])) * GOAL_NET_CORD * 0.5
        for r in range(rows):
            j2 = (j + 1) % n
            cord((r, j), (r + 1, j), side, shade[r, j], shade[r + 1, j])
            along = P[r + 1, j] - P[r, j]                            # (cords going around lie flat in the net)
            cord((r + 1, j), (r + 1, j2), along / np.linalg.norm(along) * GOAL_NET_CORD * 0.5, shade[r + 1, j], shade[r + 1, j2])
    quads = np.array(quads)
    both = np.concatenate((quads, quads * (-1.0, 1.0, 1.0)))
    cols = np.outer(np.array(cols + cols), GOAL_NET_COLOR)
    _goal_net = both.astype(np.float32), cols.astype(np.float32)
    knots = np.array(knots)
    way = np.column_stack((ring[:, 2], np.zeros(n), ring[:, 3]))
    _net_knots = np.stack((P, P * (-1.0, 1.0, 1.0))), np.concatenate((knots, knots + P.shape[0] * n)), np.stack((way, way * (-1.0, 1.0, 1.0)))
    _net_off, _net_speed = np.zeros_like(_net_knots[0]), np.zeros_like(_net_knots[0])
    return _goal_net


RIM_NET_AROUND = 60        # the net around the bowl: cords around it (squares of 6: three times fewer pieces than the goals' squares of 3 would be) ...
RIM_NET_ROWS = 3
RIM_NET_POST = RIM_NET_AROUND // simulation.RIM_NET_POSTS       # ... a post at every fifth
RIM_NET_CORD, RIM_NET_ROPE, RIM_NET_POLE = 0.34, 0.7, 1.1       # how thick: cord, rope along the top, post
RIM_NET_POLE_COLOR = (0.34, 0.24, 0.16)
# It fades (gets thinner, then is gone) where the camera looks through it from outside: from edge-on (0) to this much face-on (1 = straight through it);
# thinner than RIM_NET_THIN of its thickness it would only flicker: gone. And nothing of it this close to the camera (22 to 45 at first: what hangs
# beside your beetle and covers nothing went too, the 3rd person camera is about that far away, user 2027-01-02)
RIM_NET_FADE = 0.1
RIM_NET_THIN = 0.15
RIM_NET_CLEAR = (8.0, 20.0)
# ... but where a ball or a beetle touches it, it shows (user 2027-01-02): this thick, this long after (s), only right at the camera not
RIM_NET_SHOWN = 0.55
RIM_NET_SHOWN_FOR = 0.8
RIM_NET_SHOWN_CLEAR = (6.0, 16.0)
_rim_net = None            # (ends of all cords (n, 2, 3), half their width (n, 1, 3), their way out (n, 2, 3), knot at each end, 1 = moves with it, colors,
#                            the way the net faces there (n, 2, 3)), made once
_rim_net_eye = None        # where the camera was when they got the thickness they have now
_rim_first_quad = None     # where they start in the floor mesh (None = not in it)
_rim_knots = None          # where the knots hang (rows, around, 3), their way out, which ones can move (not at the edge, not at a post)
_rim_off = np.zeros((RIM_NET_ROWS + 1, RIM_NET_AROUND))          # how far out each is pushed, how fast that changes, how much of it shows (1 = touched now)
_rim_speed, _rim_shown = np.zeros_like(_rim_off), np.zeros_like(_rim_off)
_rim_touch = {}            # who touches it: [for how long this still counts, places, how far past the net each is]


def _make_rim_net():
    global _rim_net, _rim_knots
    a = simulation.ARENAS['ballbowl']
    n = RIM_NET_AROUND
    w = np.arange(n) * 2.0 * math.pi / n
    way = np.stack((np.cos(w), np.zeros(n), np.sin(w)), axis=1)
    edge = simulation.rim_net_edge(n)

    def at(j, up, more=0.0):
        p = way[j] * (a['r'] + simulation.rim_net_out(up) + more)
        p[1] = 33.0 + VOXEL_RADIUS + edge[j] + up
        return p
    ends, wide, out, knot, moves, cols = [], [], [], [], [], []

    def cord(p, q, half, a0, a1, free, color):
        ends.append((p, q))
        wide.append((half,))
        out.append((way[a0[1]], way[a1[1]]))
        knot.append((a0[0] * n + a0[1], a1[0] * n + a1[1]))
        moves.append(free)
        cols.extend((color,) * 4)
    step = a['rim_net'] / RIM_NET_ROWS
    for j in range(n):
        side = np.array((-way[j, 2], 0.0, way[j, 0]))
        if j % RIM_NET_POST == 0:                                    # (outside the net, two crossed strips: as thick from every side)
            for r in range(RIM_NET_ROWS * 2):
                p, q = at(j, r * step * 0.5, 0.5), at(j, (r + 1) * step * 0.5, 0.5)
                for flat in (side, way[j]):
                    cord(p, q, flat * RIM_NET_POLE * 0.5, (r // 2, j), ((r + 1) // 2, j), 0.0, RIM_NET_POLE_COLOR)
        for r in range(RIM_NET_ROWS):
            p, q, j2 = at(j, r * step), at(j, (r + 1) * step), (j + 1) % n
            if j % RIM_NET_POST:
                cord(p, q, side * RIM_NET_CORD * 0.5, (r, j), (r + 1, j), 1.0, GOAL_NET_COLOR)
            thick = RIM_NET_ROPE if r == RIM_NET_ROWS - 1 else RIM_NET_CORD
            cord(q, at(j2, (r + 1) * step), (q - p) / np.linalg.norm(q - p) * thick * 0.5, (r + 1, j), (r + 1, j2), 1.0, GOAL_NET_COLOR)
    free = np.ones((RIM_NET_ROWS + 1, n))
    free[0] = free[:, ::RIM_NET_POST] = 0.0
    knots = np.array([[at(j, r * step) for j in range(n)] for r in range(RIM_NET_ROWS + 1)])
    _rim_knots = knots, way, free
    # (square to the net, which leans in over the bowl. Taken as standing straight up, a camera looking down through its top counted as inside: cords right
    # across your beetle stayed, user 2027-01-02)
    up = np.gradient(knots, axis=0)
    face = way * up[:, :, 1:2] - np.array((0.0, 1.0, 0.0)) * (up * way).sum(axis=2, keepdims=True)
    face = (face / np.linalg.norm(face, axis=2, keepdims=True)).reshape(-1, 3)
    knot = np.array(knot)
    _rim_net = np.array(ends), np.array(wide), np.array(out), knot, np.array(moves)[:, None], np.array(cols, dtype=np.float32), face[knot]


def rim_net_cords():
    """BALL BOWL: the net around it as flat cords, (4 corners each, their colors), as it hangs now. Shape: simulation.rim_net_out."""
    if _rim_net is None:
        _make_rim_net()
    ends, wide, out, knot, moves, cols, face = _rim_net
    ends = ends + out * (_rim_off.ravel()[knot] * moves)[:, :, None]
    if _rim_net_eye is not None:
        to = np.array(_rim_net_eye) - ends
        far = np.sqrt((to * to).sum(axis=2))
        through = np.clip((to * face).sum(axis=2) / np.maximum(far, 1e-3) / RIM_NET_FADE, 0.0, 1.0)      # 0 = seen from inside the bowl
        clear, near = (np.clip((far - c0) / (c1 - c0), 0.0, 1.0) for c0, c1 in (RIM_NET_CLEAR, RIM_NET_SHOWN_CLEAR))
        full = np.maximum((1.0 - through) * clear, RIM_NET_SHOWN * _rim_shown.ravel()[knot] * near)
        wide = wide * np.where(full < RIM_NET_THIN, 0.0, full)[:, :, None]
    p, q = ends[:, 0], ends[:, 1]
    wp, wq = np.broadcast_to(wide, ends.shape)[:, 0], np.broadcast_to(wide, ends.shape)[:, 1]
    return np.stack((p - wp, q - wq, q + wq, p + wp), axis=1).reshape(-1, 3).astype(np.float32), cols


def rim_net_touched(who, v, past):
    """These places (the physics') of a ball or a beetle lie in the net around the bowl, each this far past where it hangs at rest."""
    q = np.argsort(-past)[::1 + len(past) // 24]
    _rim_touch[who] = [0.04, v[q] + (0.0, 32.5 + VOXEL_RADIUS, 0.0), past[q]]      # (a bit longer than one step: there are frames without one)


def step_rim_net(dt, x, y, z):
    """The net around the bowl for this frame: it swings on for dt seconds, and has its thickness for a camera at (x, y, z). Costs nothing while it
    hangs still and the camera stands still."""
    global _rim_net_eye
    if _rim_first_quad is None:
        _rim_touch.clear()
        return
    o, v, shown = _rim_off, _rim_speed, _rim_shown
    moves = bool(_rim_touch) or o.any() or shown.any()
    if moves:
        at, way, free = _rim_knots
        for _ in range(max(1, int(round(min(dt, 0.05) / NET_STEP)))):
            pull = np.roll(o, 1, axis=1) + np.roll(o, -1, axis=1) - 4.0 * o
            pull[1:] += o[:-1]
            pull[:-1] += o[1:]
            pull[-1] += o[-1]                                        # (nobody above the rope)
            v += (NET_LINK ** 2 * pull - NET_HOME ** 2 * o) * NET_STEP
            v *= free * math.exp(-NET_CALM * NET_STEP)
            o += v * NET_STEP
        seen = np.zeros_like(shown)
        for who, touch in list(_rim_touch.items()):
            d = at[:, :, None] - touch[1]                            # [row, around, place]
            d -= (d * way[None, :, None]).sum(axis=3, keepdims=True) * way[None, :, None]
            far = np.sqrt((d * d).sum(axis=3))
            near = np.clip((13.0 - far) / 7.0, 0.0, 1.0)             # (the whole square around it goes along: a horn does not stick out through its middle)
            need = (near * touch[2]).max(axis=2) * free
            v[need > o] = 0.0
            np.maximum(o, need, out=o)
            np.maximum(seen, np.clip((16.0 - far.min(axis=2)) / 8.0, 0.0, 1.0), out=seen)
            touch[0] -= dt
            if touch[0] <= 0.0:
                del _rim_touch[who]
        shown[:] = np.maximum(np.minimum(seen, shown + dt / 0.08), shown - dt / RIM_NET_SHOWN_FOR)
        np.maximum(shown, 0.0, out=shown)
        if not _rim_touch and np.abs(o).max() < 0.03 and np.abs(v).max() < 0.3:
            o[:] = v[:] = 0.0
    old_copy = {'SMALL': _small_copy_dirty, 'MED': _med_copy_dirty, 'LARGE': _large_copy_dirty}.get(floor_tier, False)
    if not floor_cache_valid or old_copy:
        return                                                       # (its copy for drawing is still being made)
    if not moves and _rim_net_eye is not None and abs(x - _rim_net_eye[0]) + abs(y - _rim_net_eye[1]) + abs(z - _rim_net_eye[2]) < 1.0:
        return
    _rim_net_eye = (x, y, z)
    _move_cords(rim_net_cords()[0], _rim_first_quad)


def _move_cords(at, first):
    to = {'SMALL': floor_small_vertices, 'MED': floor_med_vertices, 'LARGE': floor_large_vertices}.get(floor_tier, floor_vertices)      # (the one that is drawn)
    move_goal_net(to, at, first, len(at) // 4)


def _net_corners():
    return (_goal_net[0] + _net_off.reshape(-1, 3)[_net_knots[1]]).astype(np.float32)


def goal_net_hit(x, y, z, way, speed, heavy=False):
    """Something hit a goal's net at (x, y, z) (the physics' place), moving along way (length 1) into it that fast. heavy: a beetle takes the net
    along as fast as it moves itself, however long it pushes (a ball gives it one kick)."""
    global _net_awake
    if _goal_net is None:
        goal_net_cords()
    g = 0 if x > 0.0 else 1
    far2 = ((_net_knots[0][g] - (x, y + 32.5 + VOXEL_RADIUS, z)) ** 2).sum(axis=2)
    kick = np.exp(-0.5 * far2 / NET_HIT_WIDE ** 2) * NET_HIT * speed
    if heavy:
        kick = np.maximum(0.0, kick - np.maximum(0.0, _net_speed[g] @ np.array(way)))
    _net_speed[g] += kick[:, :, None] * np.array(way)
    _net_awake = True


def goal_net_leans(slot, v, past):
    """These parts of a beetle lie against a goal's net (v: the physics' places, past: how far outside of it at rest each is)."""
    global _net_awake
    if _goal_net is None:
        goal_net_cords()
    q = np.argsort(-past)[::1 + len(past) // 48]
    _net_skin[:] = [s for s in _net_skin if s[0] != slot] + [(slot, 0 if v[0, 0] > 0.0 else 1, v[q] + (0.0, 32.5 + VOXEL_RADIUS, 0.0), past[q])]
    _net_awake = True


def step_goal_nets(dt, balls=()):
    """Let the nets swing on for dt seconds. Costs nothing while they hang still."""
    global _net_awake
    if not _net_awake:
        return
    o, v = _net_off, _net_speed
    for _ in range(max(1, int(round(min(dt, 0.05) / NET_STEP)))):
        pull = np.roll(o, 1, axis=2) + np.roll(o, -1, axis=2) - 4.0 * o
        pull[:, 1:] += o[:, :-1]
        pull[:, :-1] += o[:, 1:]
        pull[:, -1] += o[:, -1]                                      # (the lowest row has nobody below it)
        v += (NET_LINK ** 2 * pull - NET_HOME ** 2 * o) * NET_STEP
        v *= math.exp(-NET_CALM * NET_STEP)
        v[:, 0] = 0.0
        o += v * NET_STEP
    for ball in balls:                                               # (swinging back it does not go through the ball)
        if ball.active and _down_the_net(ball):
            g = 0 if ball.x > 0.0 else 1
            d = _net_knots[0][g] + o[g] - (ball.x, ball.y + 32.5 + VOXEL_RADIUS, ball.z)
            far = np.sqrt((d * d).sum(axis=2))
            out = np.maximum(0.0, ball.radius - far) / np.maximum(far, 1e-3)
            out[0] = 0.0
            o[g] += d * out[:, :, None]
    for _slot, g, v_at, past in _net_skin:                           # (it lies around a beetle's parts, they do not stick out through it)
        way = _net_knots[2][g]
        d = _net_knots[0][g][:, :, None] - v_at                      # [row, around, part]
        d -= (d @ way[None, :, :, None]) * way[None, :, None]
        near = np.clip((4.0 - np.sqrt((d * d).sum(axis=3))) / 2.5, 0.0, 1.0)
        more = np.maximum(0.0, ((past + 0.7) * near).max(axis=2) - (o[g] * way).sum(axis=2))
        more[0] = 0.0
        o[g] += more[:, :, None] * way
    _net_skin.clear()
    if max(-o.min(), o.max()) < 0.03 and max(-v.min(), v.max()) < 0.3:
        o[:] = v[:] = 0.0
        _net_awake = False
    if _net_first_quad is not None and floor_cache_valid:            # (being built anew this frame it is drawn as it hangs now: goal_net_cords)
        _move_cords(_net_corners(), _net_first_quad)


def _down_the_net(ball):
    a = simulation.ARENAS['ballbowl']
    return abs(ball.x) > a['goal_x0'] - 12.0 and abs(ball.z) < a['goal_z'] + 12.0


@ti.kernel
def move_goal_net(to: ti.template(), at: ti.types.ndarray(), first: ti.i32, n: ti.i32):
    for q in range(n):
        for v in ti.static(range(4)):
            to[(first + q) * 4 + v] = ti.math.vec3(at[q * 4 + v, 0], at[q * 4 + v, 1], at[q * 4 + v, 2])


@ti.kernel
def emit_goal_net(at: ti.types.ndarray(), col: ti.types.ndarray(), n: ti.i32):
    first = num_floor_quads[None]                                    # (in order: move_goal_net finds each cord again)
    num_floor_quads[None] += n
    for q in range(n):
        qi = first + q
        if qi < MAX_FLOOR_QUADS:
            for v in ti.static(range(4)):
                floor_vertices[qi * 4 + v] = ti.math.vec3(at[q * 4 + v, 0], at[q * 4 + v, 1], at[q * 4 + v, 2])
                floor_colors[qi * 4 + v] = ti.math.vec3(col[q * 4 + v, 0], col[q * 4 + v, 1], col[q * 4 + v, 2])
                floor_normals[qi * 4 + v] = ti.math.vec3(0.0, 1.0, 0.0)


def set_arena_snap(mode):
    arena_shape_mode[None] = mode
    if mode > 0:
        load_sdf_params()
        precompute_sdf(mode)
    invalidate_floor_cache()

# Floor rendering toggle (mesh quads vs old sphere voxels)
mesh_floor_enabled = True

# Floor mesh caching — arena floor is static, no need to rebuild every frame
floor_cache_valid = False
cached_floor_count = 0
ice_active = False  # When True, bypass floor cache so ice circles update each frame

def invalidate_floor_cache():
    global floor_cache_valid, cached_floor_count
    floor_cache_valid = False
    cached_floor_count = 0

def set_ice_active(active):
    global ice_active
    ice_active = active

# Moving hole hazard state
hole_active = False

def set_hole_active(active):
    global hole_active
    hole_active = active

# Board break hazard state
board_break_active = False

def set_board_break_active(active):
    global board_break_active
    board_break_active = active

# Projectiles (cannonballs) are now merged into main voxel buffer with larger radius
# This eliminates a separate scene.particles() call, reducing CPU->GPU sync overhead

# Ice circle params for smooth distance-based blending (c1x, c1z, c2x, c2z, radius)
# When radius > 0, ice is active and get_voxel_color uses smooth falloff instead of binary overlay
ice_params = ti.Vector.field(5, dtype=ti.f32, shape=())

# Moving hole params (cx, cz, radius) — floor voxels inside this circle are skipped
hole_params = ti.Vector.field(3, dtype=ti.f32, shape=())

# Removed-floor mask — 0 = solid, 1 = board-break cell, 2 = shrinking-edge cell
# (renderer treats any non-zero as removed; physics gives shrink cells NO spawn
# immunity — plans/shrink_edge_plan.md)
board_break_mask = ti.field(ti.i32, shape=(GRID_W, GRID_W))
board_break_mask_active = ti.field(ti.i32, shape=())  # 1 during gap phase

@ti.kernel
def clear_board_break_mask():
    for i, k in board_break_mask:
        board_break_mask[i, k] = 0

# Gradient background (2 triangles forming full-screen quad)
gradient_positions = ti.Vector.field(2, dtype=ti.f32, shape=6)
gradient_colors = ti.Vector.field(3, dtype=ti.f32, shape=6)

# OPTIMIZATION: Pre-computed metallic shimmer lookup table (256KB, ~8-12% render speedup)
SHIMMER_TABLE_SIZE = 2 * GRID_W
shimmer_lut = ti.field(dtype=ti.f32, shape=(SHIMMER_TABLE_SIZE, SHIMMER_TABLE_SIZE))

@ti.kernel
def init_shimmer_lut():
    """Pre-compute metallic shimmer values for all arena positions"""
    for i, j in ti.ndrange(SHIMMER_TABLE_SIZE, SHIMMER_TABLE_SIZE):
        # Map table indices to world coordinates (arena is 128×128, centered at origin)
        world_x = (i / SHIMMER_TABLE_SIZE) * float(GRID_W) - MID
        world_z = (j / SHIMMER_TABLE_SIZE) * float(GRID_W) - MID
        # Pre-compute shimmer value using same formula as original
        shimmer_lut[i, j] = 0.85 + 0.105 * ti.sin(world_x * 0.35 + world_z * 0.45)

@ti.func
def get_shimmer_from_lut(world_x: ti.f32, world_z: ti.f32) -> ti.f32:
    """Fast shimmer lookup - replaces expensive sin() calculation"""
    # Map world coords to table indices with wrapping
    i = int((world_x + MID) / float(GRID_W) * SHIMMER_TABLE_SIZE) % SHIMMER_TABLE_SIZE
    j = int((world_z + MID) / float(GRID_W) * SHIMMER_TABLE_SIZE) % SHIMMER_TABLE_SIZE
    return shimmer_lut[i, j]

@ti.func
def get_voxel_color(voxel_type: ti.i32, world_x: ti.f32, world_z: ti.f32) -> ti.math.vec3:
    """Get color for voxel type with metallic sheen (GPU function)"""
    # Default color (steel/concrete)
    color = ti.math.vec3(0.7, 0.7, 0.75)

    # Steel - slightly blue tint
    if voxel_type == 1:  # STEEL
        color = ti.math.vec3(0.6, 0.65, 0.7)

    # Concrete - customizable arena floor color (with smooth ice blending)
    elif voxel_type == 2:  # CONCRETE
        color = simulation.board_color[None]
        ip = ice_params[None]
        if ip[4] > 0.0:  # radius > 0 means ice active
            d1 = ti.sqrt((world_x - ip[0])**2 + (world_z - ip[1])**2)
            d2 = ti.sqrt((world_x - ip[2])**2 + (world_z - ip[3])**2)
            dist = ti.min(d1, d2)
            blend = ti.math.clamp((ip[4] - dist) / 2.0, 0.0, 1.0)
            ice_color = ti.math.vec3(0.45, 0.65, 0.88)
            color = color * (1.0 - blend) + ice_color * blend

    # Molten voxels are bright orange (flowing metal)
    elif voxel_type == 3:  # MOLTEN
        color = ti.math.vec3(1.0, 0.4, 0.0)

    # Debris voxels are gray/brown (destroyed rubble)
    elif voxel_type == 4:  # DEBRIS
        color = ti.math.vec3(0.4, 0.35, 0.3)

    # Beetle voxels are blue - customizable via color picker
    elif voxel_type == 5:  # BEETLE_BLUE
        color = simulation.blue_body_color[None]

    # Second beetle is red - customizable via color picker
    elif voxel_type == 6:  # BEETLE_RED
        color = simulation.red_body_color[None]

    # Blue beetle legs - customizable via color picker
    elif voxel_type == 7:  # BEETLE_BLUE_LEGS
        color = simulation.blue_leg_color[None]

    # Red beetle legs - customizable via color picker
    elif voxel_type == 8:  # BEETLE_RED_LEGS
        color = simulation.red_leg_color[None]

    # Blue beetle leg tips - customizable via color picker
    elif voxel_type == 9:  # LEG_TIP_BLUE
        color = simulation.blue_leg_tip_color[None]

    # Red beetle leg tips - customizable via color picker
    elif voxel_type == 10:  # LEG_TIP_RED
        color = simulation.red_leg_tip_color[None]

    # Blue beetle racing stripe - customizable via color picker
    elif voxel_type == 11:  # BEETLE_BLUE_STRIPE
        color = simulation.blue_stripe_color[None]

    # Red beetle racing stripe - customizable via color picker
    elif voxel_type == 12:  # BEETLE_RED_STRIPE
        color = simulation.red_stripe_color[None]

    # Blue beetle horn prong tips - customizable via color picker
    elif voxel_type == 13:  # BEETLE_BLUE_HORN_TIP
        color = simulation.blue_horn_tip_color[None]

    # Red beetle horn prong tips - customizable via color picker
    elif voxel_type == 14:  # BEETLE_RED_HORN_TIP
        color = simulation.red_horn_tip_color[None]

    # Scorpion stinger tips - black/dark grey
    elif voxel_type == 15:  # STINGER_TIP_BLACK
        color = ti.math.vec3(0.15, 0.15, 0.15)  # Dark grey/black

    # Dung ball - use customizable ball color (balls 2/3 share the look;
    # distinct ids exist for per-ball sub-voxel smoothing, not color)
    elif voxel_type == 16 or voxel_type == 71 or voxel_type == 73:  # BALL / BALL2 / BALL3
        color = simulation.ball_color[None]

    # Dung ball stripe - use customizable ball stripe color
    elif voxel_type == 17 or voxel_type == 72 or voxel_type == 74:  # BALL*_STRIPE
        color = simulation.ball_stripe_color[None]

    # Bomb hazard: deep-violet shell (complements the purple portal) + gold
    # stripe; bomb_pulse (0-1, fuse-driven heartbeat) blends toward hot red —
    # shell fully, stripe partially, so the pulse reads at any distance
    elif voxel_type == 75:  # BOMB
        _bp = simulation.bomb_pulse[None]
        color = ti.math.vec3(0.16, 0.12, 0.26) * (1.0 - _bp) + ti.math.vec3(1.0, 0.12, 0.05) * _bp
    elif voxel_type == 76:  # BOMB_STRIPE
        _bps = simulation.bomb_pulse[None] * 0.6
        color = ti.math.vec3(0.95, 0.75, 0.20) * (1.0 - _bps) + ti.math.vec3(1.0, 0.25, 0.10) * _bps

    # Landmine housing: static dark gunmetal (pad + corner prongs)
    elif voxel_type == 77:  # MINE
        color = ti.math.vec3(0.26, 0.27, 0.31)
        # CHAIN mine: amber pad edge + prongs (simulation.chain_mine_mask)
        _ci = ti.cast(world_x + MID, ti.i32)
        _ck = ti.cast(world_z + MID, ti.i32)
        if 0 <= _ci < GRID_W and 0 <= _ck < GRID_W:
            if simulation.chain_mine_mask[_ci, _ck] == 1:
                color = ti.math.vec3(0.95, 0.55, 0.10)
    # Landmine sensor eye: blinks to hot red (shared mine_pulse, CPU-driven;
    # bright enough to read over floor silk)
    elif voxel_type == 78:  # MINE_CORE
        _mp = simulation.mine_pulse[None]
        color = ti.math.vec3(0.25, 0.05, 0.05) * (1.0 - _mp) + ti.math.vec3(1.0, 0.1, 0.06) * _mp

    # Stag beetle hook interior - use body color (inner curve of pincers)
    elif voxel_type == 18:  # STAG_HOOK_INTERIOR_BLUE (spider: silk-tank edge column)
        _m = simulation.stripe_edge_mix[0]
        color = simulation.blue_body_color[None] * (1.0 - _m) + simulation.blue_stripe_color[None] * _m
    elif voxel_type == 19:  # STAG_HOOK_INTERIOR_RED
        _m = simulation.stripe_edge_mix[1]
        color = simulation.red_body_color[None] * (1.0 - _m) + simulation.red_stripe_color[None] * _m

    # Shadow blob beneath airborne beetles (contrast-adaptive)
    elif voxel_type == 20:  # SHADOW
        bc = simulation.board_color[None]
        lum = bc[0] * 0.299 + bc[1] * 0.587 + bc[2] * 0.114
        if lum > 0.3:
            color = bc * 0.05
        else:
            color = bc * 0.4 + ti.math.vec3(0.18, 0.18, 0.18)

    # Floating score digits (with flash effect support)
    elif voxel_type == 23:  # SCORE_DIGIT_BLUE
        flash = simulation.blue_score_flash[None]
        color = ti.math.vec3(0.3 * flash, 0.6 * flash, 1.0 * flash)  # Bright blue with flash
    elif voxel_type == 24:  # SCORE_DIGIT_RED
        flash = simulation.red_score_flash[None]
        color = ti.math.vec3(1.0 * flash, 0.3 * flash, 0.2 * flash)  # Bright red with flash
    # Assembly animation voxels - use exact beetle body colors (dynamically from settings)
    elif voxel_type == 25:  # ASSEMBLY_VOXEL_BLUE
        color = simulation.blue_body_color[None]
    elif voxel_type == 26:  # ASSEMBLY_VOXEL_RED
        color = simulation.red_body_color[None]
    elif voxel_type == 27:  # ASSEMBLY_VOXEL_BALL
        color = simulation.ball_color[None]
    elif voxel_type == 28:  # ASSEMBLY_VOXEL_BALL_STRIPE
        color = simulation.ball_stripe_color[None]
    elif voxel_type == 29:  # ASSEMBLY_VOXEL_BLUE_STRIPE
        color = simulation.blue_stripe_color[None]
    elif voxel_type == 30:  # ASSEMBLY_VOXEL_RED_STRIPE
        color = simulation.red_stripe_color[None]
    elif voxel_type == 31:  # ASSEMBLY_VOXEL_BLUE_HORN_TIP
        color = simulation.blue_horn_tip_color[None]
    elif voxel_type == 32:  # ASSEMBLY_VOXEL_RED_HORN_TIP
        color = simulation.red_horn_tip_color[None]
    # Scorpion venom tip - glows based on venom charges
    elif voxel_type == 33:  # VENOM_TIP_BLUE
        color = simulation.blue_venom_tip_color[None]
    elif voxel_type == 34:  # VENOM_TIP_RED
        color = simulation.red_venom_tip_color[None]

    # Ladybug cheerleader colors
    elif voxel_type == 35:  # LADYBUG_SHELL - bright red
        color = ti.math.vec3(0.85, 0.12, 0.08)
    elif voxel_type == 36:  # LADYBUG_SPOTS - dark charcoal
        color = ti.math.vec3(0.15, 0.13, 0.12)
    elif voxel_type == 37:  # LADYBUG_HEAD - dark brown
        color = ti.math.vec3(0.22, 0.18, 0.14)
    elif voxel_type == 38:  # LADYBUG_LEGS - dark brown
        color = ti.math.vec3(0.25, 0.2, 0.15)
    elif voxel_type == 39:  # LADYBUG_WINGS - translucent amber/gold
        color = ti.math.vec3(0.95, 0.85, 0.6)

    # Title screen text colors (with flash effect)
    elif voxel_type == 40:  # TITLE_BLUE - "BEETLE" text
        flash = simulation.title_flash[None]
        color = ti.math.vec3(0.3 * flash, 0.6 * flash, 1.0 * flash)
    elif voxel_type == 41:  # TITLE_RED - "BATTLE" text
        flash = simulation.title_flash[None]
        color = ti.math.vec3(1.0 * flash, 0.3 * flash, 0.2 * flash)
    elif voxel_type == 42:  # TITLE_GOLD - "BROS" text
        flash = simulation.title_flash[None]
        color = ti.math.vec3(0.9 * flash, 0.75 * flash, 0.3 * flash)
    elif voxel_type == 43:  # TITLE_WHITE - controls text
        color = ti.math.vec3(0.9, 0.9, 0.85)
    elif voxel_type == 44:  # TITLE_PINK - "SPACE/A/START" text (with flash)
        flash = simulation.title_flash[None]
        color = ti.math.vec3(1.0 * flash, 0.4 * flash, 0.7 * flash)  # Nice pink
    elif voxel_type == 45:  # UFO_HULL - silver metallic
        color = ti.math.vec3(0.75, 0.78, 0.82)
    elif voxel_type == 46:  # UFO_DOME - green glass (flashes during telegraph/fire)
        flash = simulation.ufo_dome_flash[None]
        color = ti.math.vec3(0.2 * flash, 0.85 * flash, 0.3 * flash)
    elif voxel_type == 47:  # UFO_LIGHTS - warm orange engine glow
        color = ti.math.vec3(1.0, 0.6, 0.15)
    elif voxel_type == 48:  # UFO_BEAM - bright green
        color = ti.math.vec3(0.3, 1.0, 0.3)
    elif voxel_type == 49:  # UFO_RIM - bright purple belt
        color = ti.math.vec3(0.7, 0.15, 0.95)
    # Player 3 beetle (green) - ids 51-57
    elif voxel_type == 51:  # BEETLE_P3 body
        color = simulation.p3_body_color[None]
    elif voxel_type == 52:  # BEETLE_P3_LEGS
        color = simulation.p3_leg_color[None]
    elif voxel_type == 53:  # LEG_TIP_P3
        color = simulation.p3_leg_tip_color[None]
    elif voxel_type == 54:  # BEETLE_P3_STRIPE
        color = simulation.p3_stripe_color[None]
    elif voxel_type == 55:  # BEETLE_P3_HORN_TIP
        color = simulation.p3_horn_tip_color[None]
    elif voxel_type == 56:  # STAG_HOOK_INTERIOR_P3 (spider: silk-tank edge column)
        _m = simulation.stripe_edge_mix[2]
        color = simulation.p3_body_color[None] * (1.0 - _m) + simulation.p3_stripe_color[None] * _m
    elif voxel_type == 57:  # VENOM_TIP_P3
        color = simulation.p3_venom_tip_color[None]
    # Player 4 beetle (yellow) - ids 58-64
    elif voxel_type == 58:  # BEETLE_P4 body
        color = simulation.p4_body_color[None]
    elif voxel_type == 59:  # BEETLE_P4_LEGS
        color = simulation.p4_leg_color[None]
    elif voxel_type == 60:  # LEG_TIP_P4
        color = simulation.p4_leg_tip_color[None]
    elif voxel_type == 61:  # BEETLE_P4_STRIPE
        color = simulation.p4_stripe_color[None]
    elif voxel_type == 62:  # BEETLE_P4_HORN_TIP
        color = simulation.p4_horn_tip_color[None]
    elif voxel_type == 63:  # STAG_HOOK_INTERIOR_P4 (spider: silk-tank edge column)
        _m = simulation.stripe_edge_mix[3]
        color = simulation.p4_body_color[None] * (1.0 - _m) + simulation.p4_stripe_color[None] * _m
    elif voxel_type == 64:  # VENOM_TIP_P4
        color = simulation.p4_venom_tip_color[None]
    # P3/P4 assembly animation voxels (65-70)
    elif voxel_type == 65:  # ASSEMBLY_VOXEL_P3
        color = simulation.p3_body_color[None]
    elif voxel_type == 66:  # ASSEMBLY_VOXEL_P3_STRIPE
        color = simulation.p3_stripe_color[None]
    elif voxel_type == 67:  # ASSEMBLY_VOXEL_P3_HORN_TIP
        color = simulation.p3_horn_tip_color[None]
    elif voxel_type == 68:  # ASSEMBLY_VOXEL_P4
        color = simulation.p4_body_color[None]
    elif voxel_type == 69:  # ASSEMBLY_VOXEL_P4_STRIPE
        color = simulation.p4_stripe_color[None]
    elif voxel_type == 70:  # ASSEMBLY_VOXEL_P4_HORN_TIP
        color = simulation.p4_horn_tip_color[None]
    # OPTIMIZATION: Metallic sheen from lookup table instead of sin() (~8-12% speedup)
    if (voxel_type >= 5 and voxel_type <= 15) or voxel_type == 18 or voxel_type == 19 or voxel_type == 33 or voxel_type == 34 or voxel_type == 35 or voxel_type == 45 or voxel_type == 49 or (voxel_type >= 51 and voxel_type <= 64):  # All beetle/ladybug shell/UFO hull/rim parts
        sx = world_x
        sz = world_z
        # BODY-ANCHORED SHEEN for beetles (2026-12-17): the sheen bands used
        # WORLD position, so a driving beetle slid under fixed diagonal
        # stripes = "lines of shimmer moving down" the shell (user report).
        # Beetles now sample the pattern in their own body frame (cell offset
        # from the stamp pivot, un-rotated by the stamped yaw) so the bands
        # are painted ON the shell and move/turn with it. Ladybug/UFO keep
        # the world pattern (unchanged).
        sh_owner = simulation.beetle_owner(voxel_type)
        if sh_owner >= 0:
            piv = owner_rot_pivot[sh_owner]
            syaw = owner_stamp_yaw[sh_owner]
            dx = world_x - piv[0]
            dz = world_z - piv[2]
            cy = ti.cos(syaw)
            sy = ti.sin(syaw)
            sx = dx * cy + dz * sy
            sz = -dx * sy + dz * cy
        shimmer = get_shimmer_from_lut(sx, sz)
        color *= shimmer

    return color

@ti.func
def get_floor_color(voxel_type: ti.i32, world_x: ti.f32, world_z: ti.f32) -> ti.math.vec3:
    """Simplified color for floor-only types (CONCRETE=2).
    Avoids inlining the full 45-branch get_voxel_color into merge kernels."""
    color = simulation.board_color[None]
    ip = ice_params[None]
    if ip[4] > 0.0:
        d1 = ti.sqrt((world_x - ip[0])**2 + (world_z - ip[1])**2)
        d2 = ti.sqrt((world_x - ip[2])**2 + (world_z - ip[3])**2)
        dist = ti.min(d1, d2)
        blend = ti.math.clamp((ip[4] - dist) / 2.0, 0.0, 1.0)
        ice_color = ti.math.vec3(0.45, 0.65, 0.88)
        color = color * (1.0 - blend) + ice_color * blend
    return color

@ti.func
def _region_hash(ri: ti.i32, rk: ti.i32) -> ti.f32:
    """Hash a region coordinate to a -0.5..+0.5 value."""
    h = (ri * 48611) ^ (rk * 95317)
    return (h % 1000) / 1000.0 - 0.5

@ti.func
def stone_texture_color(color: ti.math.vec3, ci: ti.i32, ck: ti.i32) -> ti.math.vec3:
    """Two-scale stone texture with smooth blending for floor quads"""
    # Coarse: smoothly blended region tonal shift (no hard edges)
    REGION = ti.static(4)
    ri = ci // REGION
    rk = ck // REGION
    # Fractional position within region cell (0..1)
    fi = float(ci % REGION) / float(REGION)
    fk = float(ck % REGION) / float(REGION)
    # Bilinear interpolation of 4 neighboring region hashes
    h00 = _region_hash(ri, rk)
    h10 = _region_hash(ri + 1, rk)
    h01 = _region_hash(ri, rk + 1)
    h11 = _region_hash(ri + 1, rk + 1)
    q_shift = (h00 * (1.0 - fi) * (1.0 - fk) + h10 * fi * (1.0 - fk) +
               h01 * (1.0 - fi) * fk + h11 * fi * fk) * stone_coarse_strength[None]
    # Fine: per-corner grain
    h = (ci * 73856093) ^ (ck * 19349663)
    fine = ((h % 1000) / 1000.0 - 0.5) * stone_fine_strength[None]
    # Warm/cool color temperature shift
    h2 = (ci * 29423) ^ (ck * 61781)
    temp = ((h2 % 1000) / 1000.0 - 0.5) * stone_temp_strength[None]
    warm = ti.math.vec3(temp, 0.0, -temp)
    return color * (1.0 + q_shift + fine) + warm

@ti.func
def _seg_dist_r(px, pz, ax, az, bx, bz):
    """Distance from point p to segment a-b (Tri-Pad bridges)."""
    abx = bx - ax
    abz = bz - az
    t = ((px - ax) * abx + (pz - az) * abz) / (abx * abx + abz * abz)
    t = ti.max(0.0, ti.min(1.0, t))
    dx = px - (ax + t * abx)
    dz = pz - (az + t * abz)
    return ti.sqrt(dx * dx + dz * dz)


@ti.func
def arena_sdf(x: ti.f32, z: ti.f32, mode: ti.i32) -> ti.f32:
    """Signed distance function for arena shapes. Negative=inside, positive=outside.
    Dimensions come from sdf_params (filled from simulation.ARENAS by
    load_sdf_params before every precompute — the arena table is the single
    source of truth). Comments give today's values. Mode 8 (ball bowl) keeps
    its literals (ball mode is not resized)."""
    d = 999.0
    p0 = sdf_params[mode, 0]
    p1 = sdf_params[mode, 1]
    p2 = sdf_params[mode, 2]
    p3 = sdf_params[mode, 3]
    p4 = sdf_params[mode, 4]
    if mode == 1:
        # Circle: radius p0 (32)
        d = ti.sqrt(x * x + z * z) - p0
    elif mode == 2:
        # Donut: outer r=p0 (32), inner r=p1 (13)
        dist = ti.sqrt(x * x + z * z)
        d = ti.max(dist - p0, p1 - dist)
    elif mode == 3:
        # X Stage: circle r=p0 (32) intersected with cross (arm half-width p1=12)
        dist = ti.sqrt(x * x + z * z)
        d = ti.max(dist - p0, ti.min(ti.abs(x) - p1, ti.abs(z) - p1))
    elif mode == 4:
        # Barbell: two circles r=p1 (20) at x=+/-p0 (22), bridge |x|<=p0 |z|<=p2 (6)
        dx_l = x + p0
        dist_left = ti.sqrt(dx_l * dx_l + z * z)
        dx_r = x - p0
        dist_right = ti.sqrt(dx_r * dx_r + z * z)
        bridge = ti.max(ti.abs(x) - p0, ti.abs(z) - p2)
        d = ti.min(ti.min(dist_left - p1, dist_right - p1), bridge)
    elif mode == 5:
        # Yin Yang: ring (inner=p1 26, outer=p0 38) + S-curve bridge
        # (half-width p2=5, arc radius p3=20.8)
        dist = ti.sqrt(x * x + z * z)
        ring = ti.max(dist - p0, p1 - dist)
        # Upper arc: center (0, p3), radius p3, half-width p2
        # Restricted to z>=-p2, x>=-p2, and inside inner circle (dist<=p1)
        arc_dz_u = z - p3
        arc_dist_u = ti.sqrt(x * x + arc_dz_u * arc_dz_u)
        upper_arc = ti.max(ti.abs(arc_dist_u - p3) - p2, ti.max(-z - p2, ti.max(-x - p2, dist - p1)))
        # Lower arc: center (0, -p3), radius p3, half-width p2
        # Restricted to z<=p2, x<=p2, and inside inner circle (dist<=p1)
        arc_dz_l = z + p3
        arc_dist_l = ti.sqrt(x * x + arc_dz_l * arc_dz_l)
        lower_arc = ti.max(ti.abs(arc_dist_l - p3) - p2, ti.max(z - p2, ti.max(x - p2, dist - p1)))
        d = ti.min(ring, ti.min(upper_arc, lower_arc))
    elif mode == 6:
        # Hourglass: |x|<=p0 (32), |z|<=p1 (6) + p2 (0.5625 slope)*|x|
        d = ti.max(ti.abs(x) - p0, ti.abs(z) - p1 - p2 * ti.abs(x))
    elif mode == 7:
        # Square Bridge: outer p0 x p1 (38x25), hole p2 x p3 (28x15), bridge |x|<=p2 |z|<=p4 (5)
        outer = ti.max(ti.abs(x) - p0, ti.abs(z) - p1)
        hole_interior = ti.min(p2 - ti.abs(x), p3 - ti.abs(z))
        ring = ti.max(outer, hole_interior)
        bridge = ti.max(ti.abs(x) - p2, ti.abs(z) - p4)
        d = ti.min(ring, bridge)
    elif mode == 9:
        # True figure 8: two circles r=p1 at +-p0 along an axis rotated p3
        # (radians, 45 deg = diagonal), path half-width p2
        _ca = ti.cos(p3)
        _sa = ti.sin(p3)
        _lx = x * _ca + z * _sa
        _lz = -x * _sa + z * _ca
        dx_l = _lx + p0
        dist_left = ti.sqrt(dx_l * dx_l + _lz * _lz)
        dx_r = _lx - p0
        dist_right = ti.sqrt(dx_r * dx_r + _lz * _lz)
        d = ti.min(ti.abs(dist_left - p1), ti.abs(dist_right - p1)) - p2
    elif mode == 10:
        # Squiggle: serpentine with 5 vertical segments + 4 horizontal connectors
        # half-width p0 (5), segment spacing p1 (21), segment half-length p2 (20)
        hw = p0  # path half-width
        min_d = ti.cast(999.0, ti.f32)
        # 5 vertical segments at x = -2s, -s, 0, +s, +2s; z from -L to +L
        for seg_i in ti.static(range(5)):
            sx = -2.0 * p1 + seg_i * p1
            dx_s = x - sx
            cz_s = ti.max(0.0, ti.max(-p2 - z, z - p2))
            seg_d = ti.sqrt(dx_s * dx_s + cz_s * cz_s)
            min_d = ti.min(min_d, seg_d)
        # 4 horizontal connectors
        for conn_i in ti.static(range(4)):
            cx_l = -2.0 * p1 + conn_i * p1
            cx_r = cx_l + p1
            conn_z = p2 if conn_i % 2 == 0 else -p2
            dz_c = z - conn_z
            cx_c = ti.max(0.0, ti.max(cx_l - x, x - cx_r))
            conn_d = ti.sqrt(cx_c * cx_c + dz_c * dz_c)
            min_d = ti.min(min_d, conn_d)
        d = min_d - hw
    elif mode == 11:
        # Square (also cut square's outer edge): half-size p0 (32)
        d = ti.max(ti.abs(x) - p0, ti.abs(z) - p0)
    elif mode == 13:
        # Tri-Pad: pads r=p0 (18) at distance p1 (26), angles 90/210/330 deg,
        # joined pairwise by bridges of half-width p2 (5)
        # (+ p3 = the arena's rotation, rad)
        c0x = p1 * ti.cos(1.5707963 + p3)
        c0z = p1 * ti.sin(1.5707963 + p3)
        c1x = p1 * ti.cos(3.6651914 + p3)
        c1z = p1 * ti.sin(3.6651914 + p3)
        c2x = p1 * ti.cos(5.7595865 + p3)
        c2z = p1 * ti.sin(5.7595865 + p3)
        d_pads = ti.min(ti.sqrt((x - c0x) ** 2 + (z - c0z) ** 2),
                        ti.min(ti.sqrt((x - c1x) ** 2 + (z - c1z) ** 2),
                               ti.sqrt((x - c2x) ** 2 + (z - c2z) ** 2))) - p0
        d_br = ti.min(_seg_dist_r(x, z, c0x, c0z, c1x, c1z),
                      ti.min(_seg_dist_r(x, z, c1x, c1z, c2x, c2z),
                             _seg_dist_r(x, z, c2x, c2z, c0x, c0z))) - p2
        d = ti.min(d_pads, d_br)
    elif mode == 12:
        # Star / tri-star: N points (p2) with straight edges, a tip at p3 rad
        # (star 5 at -pi/2 = the old fixed +1.5707963 shift)
        _np2 = ti.cast(p2, ti.i32) * 2
        dist = ti.sqrt(x * x + z * z)
        angle = ti.atan2(z, x)
        shifted = angle - p3
        shifted = shifted - ti.floor(shifted / 6.2831853) * 6.2831853
        sector_angle = 6.2831853 / ti.cast(_np2, ti.f32)
        sin_sa = ti.sin(sector_angle)
        sector_pos = shifted - ti.floor(shifted / sector_angle) * sector_angle
        sector_idx = ti.cast(ti.floor(shifted / sector_angle), ti.i32) % _np2
        # Tip radius p0 (58), valley radius p1 (23)
        r1 = p0
        r2 = p1
        if sector_idx % 2 == 0:
            r1 = p0
            r2 = p1
        else:
            r1 = p1
            r2 = p0
        sin_alpha = ti.sin(sector_pos)
        sin_rem = ti.sin(sector_angle - sector_pos)
        denom = r2 * sin_alpha + r1 * sin_rem
        r_boundary = p0
        if denom > 0.001:
            r_boundary = r1 * r2 * sin_sa / denom
        else:
            r_boundary = r1
        d = dist - r_boundary
        if p4 > 0.0:
            d = ti.min(d, dist - p4)  # tri-star: disc UNION star
    elif mode == 14:
        # SHAPE arenas: the SAME sdf the builder uses (simulation.shape_arena_sdf)
        d = simulation.shape_arena_sdf(x, z, ti.cast(p0, ti.i32), p1, p2, p3, p4, sdf_params[mode, 5],
                                       sdf_params[mode, 6], sdf_params[mode, 7])
    return d

@ti.kernel
def precompute_sdf(mode: ti.i32):
    """Fill sdf_cache at half-voxel resolution. Called once when arena changes."""
    for ci, ck in ti.ndrange(EDGE_MAP_W, EDGE_MAP_W):
        wx = ci * 0.5 - MID
        wz = ck * 0.5 - MID
        sdf_cache[ci, ck] = arena_sdf(wx, wz, mode)

@ti.func
def sdf_snap_corner_cached(ci: ti.i32, ck: ti.i32) -> ti.math.vec2:
    """Project corner onto SDF=0 boundary using cached SDF + Newton step."""
    wx = ci * 0.5 - MID
    wz = ck * 0.5 - MID
    sdf_val = sdf_cache[ci, ck]
    # Gradient from cached finite differences (spacing = 0.5 world units)
    gx = (sdf_cache[ci + 1, ck] - sdf_cache[ci - 1, ck])  # / (2*0.5) = /1.0
    gz = (sdf_cache[ci, ck + 1] - sdf_cache[ci, ck - 1])
    g_dot = gx * gx + gz * gz
    rx = wx
    rz = wz
    if g_dot > 1.0e-8:
        step_x = sdf_val * gx / g_dot
        step_z = sdf_val * gz / g_dot
        # Clamp step to prevent overshoot at SDF gradient discontinuities
        step_len = ti.sqrt(step_x * step_x + step_z * step_z)
        if step_len > 1.5:
            step_x *= 1.5 / step_len
            step_z *= 1.5 / step_len
        rx = wx - step_x
        rz = wz - step_z
    return ti.math.vec2(rx, rz)

@ti.func
def _shadow_floor(voxel_field: ti.template(), n_grid: ti.i32, floor_j: ti.i32, terr: ti.i32, x: ti.f32, z: ti.f32) -> ti.i32:
    """1 = there is board to throw a shadow on at (x, z): not past the edge, in the moving hole or in a break."""
    on = 0
    gi = ti.cast(ti.floor(x + n_grid / 2.0 + 0.5), ti.i32)      # (cell i is drawn from i - 64.5 to i - 63.5)
    gk = ti.cast(ti.floor(z + n_grid / 2.0 + 0.5), ti.i32)
    if terr == 1:
        if 0 <= gi < GRID_W and 0 <= gk < GRID_W:
            if terrain_h[gi, gk] > -500.0:
                on = 1
    elif 0 <= gi < n_grid and 0 <= gk < n_grid:
        for jj in ti.static(range(3)):      # (the floor can step up)
            vt = voxel_field[gi, floor_j + jj, gk]
            if vt == 2:                     # concrete
                on = 1
    # Along the edge the drawn outline decides, not the square cells: they stick out past a rounded edge (user 2026-12-29)
    if arena_shape_mode[None] > 0 and 1 <= gi < GRID_LAST and 1 <= gk < GRID_LAST:
        fx = x + n_grid / 2.0 + 0.5 - float(gi)
        fz = z + n_grid / 2.0 + 0.5 - float(gk)
        a = 2 * gi - 1                      # (the outline's distance at the cell's 4 corners)
        b = 2 * gk - 1
        c0, c1, c2, c3 = sdf_cache[a, b], sdf_cache[a + 2, b], sdf_cache[a, b + 2], sdf_cache[a + 2, b + 2]
        if ti.max(c0, c1, c2, c3) >= 0.0:   # not all inside: the outline passes here
            on = ti.cast((c0 * (1.0 - fx) + c1 * fx) * (1.0 - fz) + (c2 * (1.0 - fx) + c3 * fx) * fz < 0.0, ti.i32)
    hp = hole_params[None]
    if hp[2] > 0.0:
        if (x - hp[0]) * (x - hp[0]) + (z - hp[1]) * (z - hp[1]) < hp[2] * hp[2]:
            on = 0
    if board_break_mask_active[None] == 1:
        if 0 <= gi < GRID_W and 0 <= gk < GRID_W:
            if board_break_mask[gi, gk] != 0:
                on = 0
    return on


@ti.kernel
def build_shadow_discs(floor_y: ti.f32, voxel_field: ti.template(), n_grid: ti.i32, use_mesh_floor: ti.i32,
                       tverts: ti.template(), tnorms: ti.template(), tcols: ti.template(), vert_base: ti.i32):
    """Build circular disc meshes for shadows, clipped to arena floor.

    Shadows run every frame, so they target the ACTIVE floor-mesh tier:
    tverts/tnorms/tcols + vert_base are (floor_vertices, ..., SHADOW_VERT_BASE)
    or the small-tier equivalents — Taichi instantiates one variant per field
    set (both warmed at boot)."""
    CONCRETE_T = ti.static(2)
    PI2 = 3.14159265358979 * 2.0
    floor_j = ti.cast(floor_y, ti.i32)

    for d in range(MAX_SHADOW_DISCS):
        base = vert_base + d * SHADOW_VERTS_PER_DISC
        if d >= num_shadow_discs[None]:
            # Inactive slot: collapse to a hidden point — zero-area triangles
            # rasterize to nothing, keeping the merged index block fixed-size
            for s_off in range(SHADOW_VERTS_PER_DISC):
                tverts[base + s_off] = ti.math.vec3(0.0, -500.0, 0.0)
                tnorms[base + s_off] = ti.math.vec3(0.0, 1.0, 0.0)
                tcols[base + s_off] = ti.math.vec3(0.0, 0.0, 0.0)
            continue
        cx = shadow_disc_params[d][0]
        cz = shadow_disc_params[d][1]
        radius = shadow_disc_params[d][2]
        # Mesh floor: slight offset above quads. Sphere floor: higher to sit above sphere tops
        top_y = floor_y + VOXEL_RADIUS + 0.06
        if use_mesh_floor == 0:
            top_y = floor_y + VOXEL_RADIUS + 0.15
        # Shadow color: subtract fixed amount from board color (constant contrast)
        bc = simulation.board_color[None]
        drop = ti.math.vec3(0.15, 0.15, 0.15)
        if use_mesh_floor == 0:
            drop = ti.math.vec3(0.29, 0.29, 0.29)
        shadow_color = ti.max(bc - drop, 0.0)
        up = ti.math.vec3(0.0, 1.0, 0.0)

        # The floor can step UP (the ice bowl ring sits +1 voxel): scan a small
        # vertical window and LIFT the disc onto the layer found
        _terr_sh = ti.cast(terrain_floor_mode[None] == 1, ti.i32)
        ci = ti.cast(cx + n_grid / 2.0, ti.i32)
        ck = ti.cast(cz + n_grid / 2.0, ti.i32)
        c_lift = 0.0
        if 0 <= ci < n_grid and 0 <= ck < n_grid:
            for jj in ti.static(range(3)):
                cvt = voxel_field[ci, floor_j + jj, ck]
                if cvt == CONCRETE_T:
                    c_lift = float(jj)
        # A straddling disc rides the HIGHER layer entirely: the triangle fan
        # sloping between per-vertex layers submerged into the step (only the
        # outer sliver showed on the ice). Sample the rim for the max layer
        for s0 in range(SHADOW_DISC_SEGMENTS):
            a0 = PI2 * s0 / SHADOW_DISC_SEGMENTS
            rgi = ti.cast(cx + radius * ti.cos(a0) + n_grid / 2.0, ti.i32)
            rgk = ti.cast(cz + radius * ti.sin(a0) + n_grid / 2.0, ti.i32)
            if 0 <= rgi < n_grid and 0 <= rgk < n_grid:
                for jj in ti.static(range(3)):
                    rvt = voxel_field[rgi, floor_j + jj, rgk]
                    if rvt == CONCRETE_T and float(jj) > c_lift:
                        c_lift = float(jj)
        # The disc is a fan from ONE spot on the board: its middle, or past an edge the board's nearest spot to that. (The whole
        # shadow went out as soon as its middle was past the edge: half of it or nothing, user 2026-12-28)
        ax, az = cx, cz
        found = _shadow_floor(voxel_field, n_grid, floor_j, _terr_sh, cx, cz)
        if found == 0:
            nearest = radius * radius
            off = n_grid / 2.0 + 0.5                    # (where cell 0 begins)
            r_c = ti.cast(ti.ceil(radius), ti.i32) + 1
            for gi, gk in ti.ndrange((ti.cast(cx + off, ti.i32) - r_c, ti.cast(cx + off, ti.i32) + r_c + 1),
                                     (ti.cast(cz + off, ti.i32) - r_c, ti.cast(cz + off, ti.i32) + r_c + 1)):
                px = ti.math.clamp(cx, float(gi) - off + 0.02, float(gi) - off + 0.98)
                pz = ti.math.clamp(cz, float(gk) - off + 0.02, float(gk) - off + 0.98)
                far = (px - cx) * (px - cx) + (pz - cz) * (pz - cz)
                if far < nearest:
                    if _shadow_floor(voxel_field, n_grid, floor_j, _terr_sh, px, pz) == 1:
                        nearest = far
                        ax, az = px, pz
                        found = 1
        center_pos = ti.math.vec3(ax, top_y + c_lift, az)
        # TERRAIN (2026-12-23): the disc DRAPES over the ground - every point at the ground height under it
        if _terr_sh == 1:
            center_pos[1] = _surface_y(ax, az) + TERRAIN_SHADOW_LIFT

        # Edge color: gradient falloff (subtler on sphere floor)
        edge_color = shadow_color * 0.7 + bc * 0.3
        if use_mesh_floor:
            edge_color = shadow_color * 0.5 + bc * 0.5

        tverts[base] = center_pos
        tnorms[base] = up
        tcols[base] = shadow_color + (edge_color - shadow_color) * ti.min(1.0, ti.math.length(ti.math.vec2(ax - cx, az - cz)) / radius)

        # Rim: from that spot out to the circle, or to where the board ends on the way. The inner rings divide the way to it evenly
        for s in range(SHADOW_DISC_SEGMENTS):
            angle = PI2 * s / SHADOW_DISC_SEGMENTS
            tx = cx + radius * ti.cos(angle) - ax
            tz = cz + radius * ti.sin(angle) - az
            reach = 0.0
            if found == 1:
                way = ti.max(1e-4, ti.sqrt(tx * tx + tz * tz))
                gap = 1.0                               # first spot past reach without board
                for step in range(1, 33):
                    f = float(step) / 32.0
                    if _shadow_floor(voxel_field, n_grid, floor_j, _terr_sh, ax + tx * f, az + tz * f) == 1:
                        reach = f
                        gap = 1.0
                    else:
                        gap = ti.min(gap, f)
                        if (f - reach) * way > 2.5:     # (the board's cells are jagged along an edge: a short gap is none. A real one: it ends)
                            break
                if reach < 1.0:
                    for _ in range(4):                  # exactly to the edge
                        f = 0.5 * (reach + gap)
                        if _shadow_floor(voxel_field, n_grid, floor_j, _terr_sh, ax + tx * f, az + tz * f) == 1:
                            reach = f
                        else:
                            gap = f
            for ring in range(SHADOW_DISC_RINGS):
                f = reach * float(ring + 1) / float(SHADOW_DISC_RINGS)
                p = center_pos + ti.math.vec3(tx * f, 0.0, tz * f)
                if _terr_sh == 1 and reach > 0.0:
                    y_ground = _surface_y(p[0], p[2])
                    if y_ground > -400.0:               # (over a small gap: straight across)
                        p[1] = y_ground + TERRAIN_SHADOW_LIFT
                vi = base + 1 + ring * SHADOW_DISC_SEGMENTS + s
                tverts[vi] = p
                tnorms[vi] = up
                # darkest right under it, lighter outward (a cut shadow is as dark at the cut as it would be without)
                tcols[vi] = shadow_color + (edge_color - shadow_color) * ti.min(1.0, ti.math.length(ti.math.vec2(p[0] - cx, p[2] - cz)) / radius)
        if _terr_sh == 1:
            # OVER A FOLD (a cliff's edge) the flat triangles cut through the ground and the shadow tore: raise both ends of each line by
            # what it is under the ground, nothing elsewhere. (Collected in the normals, they are set right below)
            for v in range(1, 1 + SHADOW_DISC_RINGS * SHADOW_DISC_SEGMENTS):
                tnorms[base + v][0] = 0.0
            for ring in range(SHADOW_DISC_RINGS):
                for s in range(SHADOW_DISC_SEGMENTS):
                    va = base + 1 + ring * SHADOW_DISC_SEGMENTS + s
                    for e in range(3):                  # along the ring, straight out, slanted out: the lines that are drawn
                        out = ti.min(e, 1)
                        if ring + out < SHADOW_DISC_RINGS:
                            s2 = s
                            if e != 1:
                                s2 = (s + 1) % SHADOW_DISC_SEGMENTS
                            vb = base + 1 + (ring + out) * SHADOW_DISC_SEGMENTS + s2
                            pa, pb = tverts[va], tverts[vb]
                            under = 0.0
                            for q in range(1, 4):
                                m = pa + (pb - pa) * (0.25 * float(q))
                                under = ti.max(under, _surface_y(m[0], m[2]) + TERRAIN_SHADOW_LIFT - m[1])
                            tnorms[va][0] = ti.max(tnorms[va][0], under)
                            tnorms[vb][0] = ti.max(tnorms[vb][0], under)
            for v in range(1 + SHADOW_DISC_RINGS * SHADOW_DISC_SEGMENTS):
                if v > 0:
                    tverts[base + v][1] += tnorms[base + v][0]
                    tnorms[base + v] = up
                # AS DARK AS THE SLOPE IT LIES ON: a steep wall is drawn darker, in the plain floor color a shadow on it was LIGHTER
                p = tverts[base + v]
                fx = p[0] + (MID + 0.5)
                fz = p[2] + (MID + 0.5)
                i = ti.math.clamp(ti.cast(ti.floor(fx), ti.i32), 0, GRID_LAST)
                k = ti.math.clamp(ti.cast(ti.floor(fz), ti.i32), 0, GRID_LAST)
                fx = ti.math.clamp(fx - float(i), 0.0, 1.0)
                fz = ti.math.clamp(fz - float(k), 0.0, 1.0)
                tcols[base + v] *= ((_corner_at[i, k, 0][1] * (1.0 - fx) + _corner_at[i, k, 1][1] * fx) * (1.0 - fz)
                                    + (_corner_at[i, k, 3][1] * (1.0 - fx) + _corner_at[i, k, 2][1] * fx) * fz)

_shadow_np = np.zeros((MAX_SHADOW_DISCS, 3), dtype=np.float32)


_shadow_count = 0


def set_shadow_params(index, x, z, radius):
    """Set shadow disc position/radius (called from beetle_physics).
    Bounds-clamped: an over-index would silently corrupt the Taichi field."""
    if index >= MAX_SHADOW_DISCS:
        return
    _shadow_np[index] = (x, z, radius)   # sent by flush_frame_data, all in one go

def set_num_shadows(count):
    """Number of shadow discs this frame (called from beetle_physics), sent by flush_frame_data"""
    global _shadow_count
    _shadow_count = min(count, MAX_SHADOW_DISCS)

# TERRAIN floor mode (slope arenas): set by beetle_physics.build_floor_height_cache
terrain_floor_mode = ti.field(ti.i32, shape=())
TERRAIN_J_LO = 31      # terrain voxels live in grid rows 31..57 (world -2..+24)
TERRAIN_J_HI = 57       # (+24 max terrain height)
# COLUMN-HEIGHT MAP (2026-12-23): top floor row per column, filled when terrain is
# built (beetle_physics.build_floor_height_cache) - one read instead of scanning
# every height row, so floor-mesh cost doesn't grow with terrain height
terrain_col_top = ti.field(ti.i32, shape=(GRID_W, GRID_W))
# SMOOTH TERRAIN DRAWING (2026-12-23): the physics ground is a smooth surface
# through each column's center; drawing it as flat-topped stairs left step edges
# up to ~1.25 (2.5 at corners) above it, and horns sank into them. Smooth mode
# draws each cell's top as a quad whose corners sit ON that surface (corner =
# mean of the cells sharing it: exact on straight slopes), shaded by slope.
terrain_h = ti.field(ti.f32, shape=(GRID_W, GRID_W))    # exact terrain height per column (-1000 = none)
terrain_h_ext = ti.field(ti.f32, shape=(GRID_W, GRID_W))  # the ground continued past the floor's edge (rims)
terrain_smooth = ti.field(ti.i32, shape=())       # 1 = smooth, 0 = stairs (old look)
terrain_smooth_py = True                          # host copy (picks the merge kernel)
_terrain_mode_py = False                          # host copy of terrain_floor_mode


def set_terrain_mode(on):
    global _terrain_mode_py
    _terrain_mode_py = bool(on)
    terrain_floor_mode[None] = 1 if on else 0
_TL = (-0.35, 1.0, -0.45)                         # slope-shade light direction (not normalized)
_TLN = math.sqrt(_TL[0] ** 2 + _TL[1] ** 2 + _TL[2] ** 2)
TERRAIN_LIGHT = (_TL[0] / _TLN, _TL[1] / _TLN, _TL[2] / _TLN)
TERRAIN_SHADE_MIN = 0.5    # darkest (steep, facing away from the light)
TERRAIN_SHADE_MAX = 1.12   # brightest (facing the light); flat ground = exactly 1.0
TERRAIN_PLANAR_EPS = 0.01  # (exact-plane test)
TERRAIN_MERGE_EPS = 0.04   # drawing accuracy: cells join a run while every corner stays
                           # within this of the run's plane (gently curved ground merges)
TERRAIN_BEND_EPS = 0.08    # drawing accuracy: a cell whose middle is further than this off
                           # its single-quad shape is drawn as 4 sub-quads (exact)


def set_terrain_smooth(on):
    global terrain_smooth_py
    terrain_smooth_py = bool(on)
    terrain_smooth[None] = 1 if on else 0


@ti.func
def _th(i: ti.i32, k: ti.i32) -> ti.f32:
    h = -1000.0
    if 0 <= i < GRID_W and 0 <= k < GRID_W:
        h = terrain_h[i, k]
    return h


@ti.func
def _fix_quad_order(base: ti.i32):
    """A board-edge cell is the square CLIPPED by the arena outline - always convex.
    Snapping each outside corner onto the outline on its own sometimes put a corner
    past its neighbor = CROSSED quad (bow-tie: one triangle flipped, drawn dark
    on sloped rims). Re-order the 4 points by angle around their center (the
    normal cell winding: -x-z, +x-z, +x+z, -x+z) - always the right convex quad."""
    px = ti.Vector([0.0, 0.0, 0.0, 0.0])
    py = ti.Vector([0.0, 0.0, 0.0, 0.0])
    pz = ti.Vector([0.0, 0.0, 0.0, 0.0])
    cr = ti.Vector([0.0, 0.0, 0.0, 0.0])
    cg = ti.Vector([0.0, 0.0, 0.0, 0.0])
    cb = ti.Vector([0.0, 0.0, 0.0, 0.0])
    an = ti.Vector([0.0, 0.0, 0.0, 0.0])
    mx = 0.0
    mz = 0.0
    for v in range(4):
        p = floor_vertices[base + v]
        c = floor_colors[base + v]
        px[v] = p[0]
        py[v] = p[1]
        pz[v] = p[2]
        cr[v] = c[0]
        cg[v] = c[1]
        cb[v] = c[2]
        mx += 0.25 * p[0]
        mz += 0.25 * p[2]
    for v in range(4):
        an[v] = ti.atan2(pz[v] - mz, px[v] - mx)
    for _p in range(3):
        for j in range(3):
            if an[j] > an[j + 1]:
                t = an[j]
                an[j] = an[j + 1]
                an[j + 1] = t
                t = px[j]
                px[j] = px[j + 1]
                px[j + 1] = t
                t = py[j]
                py[j] = py[j + 1]
                py[j + 1] = t
                t = pz[j]
                pz[j] = pz[j + 1]
                pz[j + 1] = t
                t = cr[j]
                cr[j] = cr[j + 1]
                cr[j + 1] = t
                t = cg[j]
                cg[j] = cg[j + 1]
                cg[j + 1] = t
                t = cb[j]
                cb[j] = cb[j + 1]
                cb[j + 1] = t
    # CONCAVE (a snapped corner landed inside): the quad draws as triangles
    # (0,1,2)+(0,2,3); if one of those runs backwards, the dent is at 1 or 3 -
    # start at 1 so the diagonal goes THROUGH the dent (both triangles forward)
    a012 = (px[1] - px[0]) * (pz[2] - pz[0]) - (px[2] - px[0]) * (pz[1] - pz[0])
    a023 = (px[2] - px[0]) * (pz[3] - pz[0]) - (px[3] - px[0]) * (pz[2] - pz[0])
    if a012 < 0.0 or a023 < 0.0:
        for v in range(4):
            floor_vertices[base + v] = ti.math.vec3(px[(v + 1) % 4], py[(v + 1) % 4], pz[(v + 1) % 4])
            floor_colors[base + v] = ti.math.vec3(cr[(v + 1) % 4], cg[(v + 1) % 4], cb[(v + 1) % 4])
    else:
        for v in range(4):
            floor_vertices[base + v] = ti.math.vec3(px[v], py[v], pz[v])
            floor_colors[base + v] = ti.math.vec3(cr[v], cg[v], cb[v])


@ti.func
def _surface_y(wx: ti.f32, wz: ti.f32) -> ti.f32:
    """Draw y of the physics ground at DRAWN position (wx, wz) - the same rule as
    beetle_physics.terrain_sample (bilinear through cell centers; next to a missing
    cell, the highest of the 4) - for board-edge corners snapped off the grid."""
    fx = wx + MID
    fz = wz + MID
    i0 = ti.max(0, ti.min(GRID_W - 2, ti.cast(ti.floor(fx), ti.i32)))
    k0 = ti.max(0, ti.min(GRID_W - 2, ti.cast(ti.floor(fz), ti.i32)))
    tx = ti.math.clamp(fx - float(i0), 0.0, 1.0)
    tz = ti.math.clamp(fz - float(k0), 0.0, 1.0)
    h00 = terrain_h[i0, k0]
    h10 = terrain_h[i0 + 1, k0]
    h01 = terrain_h[i0, k0 + 1]
    h11 = terrain_h[i0 + 1, k0 + 1]
    # next to a missing cell: the missing cells take the arena's ground CONTINUED
    # past the edge (terrain_h_ext) - the rim is drawn at the real surface (an
    # average of the floor cells zig-zagged on steep edges: funnel hole, halfpipe)
    # (also where none of the 4 is floor: the tip of a pointed outline reaches past the last cell)
    if h00 <= -500.0:
        h00 = terrain_h_ext[i0, k0]
    if h10 <= -500.0:
        h10 = terrain_h_ext[i0 + 1, k0]
    if h01 <= -500.0:
        h01 = terrain_h_ext[i0, k0 + 1]
    if h11 <= -500.0:
        h11 = terrain_h_ext[i0 + 1, k0 + 1]
    h = (h00 * (1.0 - tx) + h10 * tx) * (1.0 - tz) + (h01 * (1.0 - tx) + h11 * tx) * tz
    return 33.0 + h + VOXEL_RADIUS


@ti.func
def _th_ext(i: ti.i32, k: ti.i32, h: ti.f32) -> ti.f32:
    """A cell's height, or (missing / off-grid) the ground continued past the edge."""
    out = h
    if h <= -500.0:
        ci = ti.max(0, ti.min(GRID_LAST, i))
        ck = ti.max(0, ti.min(GRID_LAST, k))
        out = terrain_h_ext[ci, ck]
    return out


@ti.func
def _smooth_corner(i: ti.i32, k: ti.i32, sx: ti.i32, sz: ti.i32) -> ti.math.vec2:
    """(draw y, slope shade) of the smooth terrain at cell (i, k)'s corner toward
    (sx, sz) = +-1: height = mean of the up-to-4 cells sharing the corner; shade
    from the surface normal there (flat = 1.0, so flat floor looks unchanged)."""
    ha = _th(i, k)
    hb = _th(i + sx, k)
    hc = _th(i, k + sz)
    hd = _th(i + sx, k + sz)
    s = 0.0
    n = 0.0
    if ha > -500.0:
        s += ha
        n += 1.0
    if hb > -500.0:
        s += hb
        n += 1.0
    if hc > -500.0:
        s += hc
        n += 1.0
    if hd > -500.0:
        s += hd
        n += 1.0
    h = s / ti.max(n, 1.0)
    # SLOPE SHADE from all 4 cells - a missing (void) cell takes the ground
    # continued past the edge: from the existing cells alone, a corner at a steep
    # edge read as flatter = shaded LIGHTER (light fans at the funnel's hole)
    ea = _th_ext(i, k, ha)
    eb = _th_ext(i + sx, k, hb)
    ec = _th_ext(i, k + sz, hc)
    ed = _th_ext(i + sx, k + sz, hd)
    gx = 0.5 * ((eb - ea) + (ed - ec)) * float(sx)
    gz = 0.5 * ((ec - ea) + (ed - eb)) * float(sz)
    nrm = ti.math.vec3(-gx, 1.0, -gz).normalized()
    L = ti.math.vec3(TERRAIN_LIGHT[0], TERRAIN_LIGHT[1], TERRAIN_LIGHT[2])
    shade = ti.math.clamp(nrm.dot(L) / L[1], TERRAIN_SHADE_MIN, TERRAIN_SHADE_MAX)
    return ti.math.vec2(33.0 + h + VOXEL_RADIUS, shade)


# The 4 corners of every cell (0 = -x-z, 1 = +x-z, 2 = +x+z, 3 = -x+z), worked out ONCE per floor rebuild: the kernels below only look
# them up. (Each use pasted the whole calculation into the kernel: minutes of compiling, user 2026-12-29)
_corner_at = ti.Vector.field(2, ti.f32, shape=(GRID_W, GRID_W, 4))      # draw y, slope shade
_corner_col = ti.Vector.field(3, ti.f32, shape=(GRID_W, GRID_W, 4))     # its color: floor + stone texture, before the shade


@ti.kernel
def fill_terrain_corners(voxel_field: ti.template(), n_grid: ti.i32):
    """After mark_open_columns, before everything that draws the smooth ground."""
    half_grid = float(n_grid) / 2.0
    for i, k in ti.ndrange(GRID_W, GRID_W):
        top = terrain_col_top[i, k]
        vt = 2
        if top >= 0:
            vt = voxel_field[i, top, k]
        for v in range(4):
            east = ti.cast(v == 1 or v == 2, ti.i32)
            south = ti.cast(v >= 2, ti.i32)
            _corner_at[i, k, v] = _smooth_corner(i, k, 2 * east - 1, 2 * south - 1)
            _corner_col[i, k, v] = stone_texture_color(
                get_floor_color(vt, float(i) - half_grid + float(east) - 0.5, float(k) - half_grid + float(south) - 0.5), i + east, k + south)


@ti.func
def _col_top_j(voxel_field: ti.template(), i: ti.i32, k: ti.i32) -> ti.i32:
    """Top floor row of column (i, k) in the terrain band, -1 = no floor
    (the precomputed column-height map; voxel_field kept for the call sites)."""
    top = -1
    if 0 <= i < GRID_W and 0 <= k < GRID_W:
        top = terrain_col_top[i, k]
    return top


@ti.func
def _emit_merged_quad(run_start: ti.i32, i_end: ti.i32, j: ti.i32, k: ti.i32,
                       half_grid: ti.f32, top_y: ti.f32, up: ti.math.vec3,
                       vt_start: ti.i32, vt_end: ti.i32):
    """Emit a single wide quad covering cells [run_start, i_end] in row k."""
    HALF = ti.static(0.5)
    wx_start = float(run_start) - half_grid
    wx_end = float(i_end) - half_grid
    wz = float(k) - half_grid
    qi = ti.atomic_add(num_floor_quads[None], 1)
    if qi < MAX_FLOOR_QUADS:
        base = qi * 4
        floor_vertices[base + 0] = ti.math.vec3(wx_start - HALF, top_y, wz - HALF)
        floor_vertices[base + 1] = ti.math.vec3(wx_end + HALF, top_y, wz - HALF)
        floor_vertices[base + 2] = ti.math.vec3(wx_end + HALF, top_y, wz + HALF)
        floor_vertices[base + 3] = ti.math.vec3(wx_start - HALF, top_y, wz + HALF)
        floor_normals[base + 0] = up
        floor_normals[base + 1] = up
        floor_normals[base + 2] = up
        floor_normals[base + 3] = up
        c0 = get_floor_color(vt_start, wx_start - HALF, wz - HALF)
        c1 = get_floor_color(vt_end, wx_end + HALF, wz - HALF)
        c2 = get_floor_color(vt_end, wx_end + HALF, wz + HALF)
        c3 = get_floor_color(vt_start, wx_start - HALF, wz + HALF)
        floor_colors[base + 0] = stone_texture_color(c0, run_start, k)
        floor_colors[base + 1] = stone_texture_color(c1, i_end + 1, k)
        floor_colors[base + 2] = stone_texture_color(c2, i_end + 1, k + 1)
        floor_colors[base + 3] = stone_texture_color(c3, run_start, k + 1)


@ti.kernel
def merge_interior_floor(voxel_field: ti.template(), n_grid: ti.i32, floor_j: ti.i32):
    """Row-wise greedy merge of fully-interior floor cells into wide quads.

    Reduces ~2800 interior 1x1 quads to ~80-100 row-runs.
    """
    CONCRETE = ti.static(2)

    up = ti.math.vec3(0.0, 1.0, 0.0)
    half_grid = float(n_grid) / 2.0

    # Scan floor_j through floor_j+2 to cover bowl perimeter raised voxels (j=34)
    # (TERRAIN arenas: every terrain row, and runs up to 8)
    _terr = terrain_floor_mode[None]
    j_lo = floor_j
    j_n = 3
    max_run = 3
    if _terr == 1:
        j_lo = TERRAIN_J_LO
        j_n = TERRAIN_J_HI - TERRAIN_J_LO + 1
        max_run = 7
    for k in range(2, GRID_W - 2):
        for j_off in range(j_n):
            j = j_lo + j_off
            top_y = float(j) + VOXEL_RADIUS
            run_start = -1
            for i in range(2, GRID_W - 2):
                vtype = voxel_field[i, j, k]
                is_interior = 0
                if vtype == CONCRETE:
                    n_mx = voxel_field[i - 1, j, k]
                    n_px = voxel_field[i + 1, j, k]
                    n_mz = voxel_field[i, j, k - 1]
                    n_pz = voxel_field[i, j, k + 1]
                    n_mxmz = voxel_field[i - 1, j, k - 1]
                    n_pxmz = voxel_field[i + 1, j, k - 1]
                    n_pxpz = voxel_field[i + 1, j, k + 1]
                    n_mxpz = voxel_field[i - 1, j, k + 1]
                    if _terr == 1:
                        # TERRAIN: interior = all 8 neighbor COLUMNS have floor (any height)
                        if (_col_top_j(voxel_field, i - 1, k) >= 0 and _col_top_j(voxel_field, i + 1, k) >= 0 and
                                _col_top_j(voxel_field, i, k - 1) >= 0 and _col_top_j(voxel_field, i, k + 1) >= 0 and
                                _col_top_j(voxel_field, i - 1, k - 1) >= 0 and _col_top_j(voxel_field, i + 1, k - 1) >= 0 and
                                _col_top_j(voxel_field, i + 1, k + 1) >= 0 and _col_top_j(voxel_field, i - 1, k + 1) >= 0):
                            is_interior = 1
                    elif n_mx == CONCRETE and \
                       n_px == CONCRETE and \
                       n_mz == CONCRETE and \
                       n_pz == CONCRETE and \
                       n_mxmz == CONCRETE and \
                       n_pxmz == CONCRETE and \
                       n_pxpz == CONCRETE and \
                       n_mxpz == CONCRETE:
                        is_interior = 1
                    # Skip interior voxels that have ANY corner inside the hole
                    if is_interior == 1:
                        hp = hole_params[None]
                        if hp[2] > 0.0:
                            wx = float(i) - half_grid
                            wz = float(k) - half_grid
                            r2m = hp[2] * hp[2]
                            for dci, dck in ti.static([(-1, -1), (1, -1), (1, 1), (-1, 1)]):
                                cx_m = wx + dci * 0.5
                                cz_m = wz + dck * 0.5
                                cdx = cx_m - hp[0]
                                cdz = cz_m - hp[1]
                                if cdx * cdx + cdz * cdz < r2m:
                                    is_interior = 0
                    # Skip interior voxels near board break broken cells
                    if is_interior == 1 and board_break_mask_active[None] == 1:
                        if board_break_mask[i, k] != 0:
                            is_interior = 0
                        elif board_break_mask[i - 1, k] != 0 or board_break_mask[i + 1, k] != 0 or \
                             board_break_mask[i, k - 1] != 0 or board_break_mask[i, k + 1] != 0:
                            is_interior = 0

                if is_interior:
                    if run_start < 0:
                        run_start = i
                    if i - run_start >= max_run:  # Max 4 cells per merged quad (8 on terrain)
                        vt0 = voxel_field[run_start, j, k]
                        vt1 = voxel_field[i, j, k]
                        _emit_merged_quad(run_start, i, j, k, half_grid, top_y, up, vt0, vt1)
                        run_start = -1
                else:
                    if run_start >= 0:
                        i_end = i - 1
                        vt0 = voxel_field[run_start, j, k]
                        vt1 = voxel_field[i_end, j, k]
                        _emit_merged_quad(run_start, i_end, j, k, half_grid, top_y, up, vt0, vt1)
                        run_start = -1

            # End of row: flush any open run
            if run_start >= 0:
                i_end = GRID_W - 3
                vt0 = voxel_field[run_start, j, k]
                vt1 = voxel_field[i_end, j, k]
                _emit_merged_quad(run_start, i_end, j, k, half_grid, top_y, up, vt0, vt1)


@ti.func
def _emit_quad(p0: ti.math.vec3, p1: ti.math.vec3, p2: ti.math.vec3, p3: ti.math.vec3,
               k0: ti.math.vec3, k1: ti.math.vec3, k2: ti.math.vec3, k3: ti.math.vec3):
    qi = ti.atomic_add(num_floor_quads[None], 1)
    if qi < MAX_FLOOR_QUADS:
        base = qi * 4
        up = ti.math.vec3(0.0, 1.0, 0.0)
        floor_vertices[base + 0] = p0
        floor_vertices[base + 1] = p1
        floor_vertices[base + 2] = p2
        floor_vertices[base + 3] = p3
        floor_colors[base + 0] = k0
        floor_colors[base + 1] = k1
        floor_colors[base + 2] = k2
        floor_colors[base + 3] = k3
        for v in ti.static(range(4)):
            floor_normals[base + v] = up


@ti.func
def _emit_over(p0: ti.math.vec3, p1: ti.math.vec3, p2: ti.math.vec3, p3: ti.math.vec3,
               k0: ti.math.vec3, k1: ti.math.vec3, k2: ti.math.vec3, k3: ti.math.vec3):
    """_emit_quad for a rectangle (p0 -x-z, p1 +x-z, p2 +x+z, p3 -x+z) that OVERLAPS its neighbours a little: a long straight side against
    a few short ones is up to TERRAIN_MERGE_EPS higher or lower than they are, and through that slit the background showed as a dark
    hairline (2027-01-02; before, a second floor lay under the first to hide them)."""
    O = ti.static(TERRAIN_OVERLAP)
    x0 = (p1.y - p0.y) / (p1.x - p0.x) * O      # (how much each side rises over that bit)
    x1 = (p2.y - p3.y) / (p2.x - p3.x) * O
    z0 = (p3.y - p0.y) / (p3.z - p0.z) * O
    z1 = (p2.y - p1.y) / (p2.z - p1.z) * O
    _emit_quad(ti.math.vec3(p0.x - O, p0.y - x0 - z0, p0.z - O), ti.math.vec3(p1.x + O, p1.y + x0 - z1, p1.z - O),
               ti.math.vec3(p2.x + O, p2.y + x1 + z1, p2.z + O), ti.math.vec3(p3.x - O, p3.y - x1 + z0, p3.z + O), k0, k1, k2, k3)


@ti.func
def _emit_cell_bend(voxel_field: ti.template(), i: ti.i32, k: ti.i32, half_grid: ti.f32):
    """A cell ON A BEND (its surface is not one plane): 4 sub-quads through the
    cell center, edge midpoints and corners - every one of those points lies
    exactly on the physics surface (bilinear through the cell centers), so ramp
    kinks, crests and slope-to-flat joins are drawn where the physics has them."""
    xm = float(i) - half_grid
    zm = float(k) - half_grid
    x0 = xm - 0.5
    x1 = xm + 0.5
    z0 = zm - 0.5
    z1 = zm + 0.5
    hc = _th(i, k)
    yc = 33.0 + hc + VOXEL_RADIUS
    y_mz = 33.0 + 0.5 * (hc + _th(i, k - 1)) + VOXEL_RADIUS
    y_pz = 33.0 + 0.5 * (hc + _th(i, k + 1)) + VOXEL_RADIUS
    y_mx = 33.0 + 0.5 * (hc + _th(i - 1, k)) + VOXEL_RADIUS
    y_px = 33.0 + 0.5 * (hc + _th(i + 1, k)) + VOXEL_RADIUS
    c00 = _corner_at[i, k, 0]
    c10 = _corner_at[i, k, 1]
    c11 = _corner_at[i, k, 2]
    c01 = _corner_at[i, k, 3]
    k00 = _corner_col[i, k, 0] * c00[1]
    k10 = _corner_col[i, k, 1] * c10[1]
    k11 = _corner_col[i, k, 2] * c11[1]
    k01 = _corner_col[i, k, 3] * c01[1]
    kc = (k00 + k10 + k11 + k01) * 0.25
    kmz = (k00 + k10) * 0.5
    kpx = (k10 + k11) * 0.5
    kpz = (k11 + k01) * 0.5
    kmx = (k01 + k00) * 0.5
    pc = ti.math.vec3(xm, yc, zm)
    pmz = ti.math.vec3(xm, y_mz, z0)
    ppz = ti.math.vec3(xm, y_pz, z1)
    pmx = ti.math.vec3(x0, y_mx, zm)
    ppx = ti.math.vec3(x1, y_px, zm)
    p00 = ti.math.vec3(x0, c00[0], z0)
    p10 = ti.math.vec3(x1, c10[0], z0)
    p11 = ti.math.vec3(x1, c11[0], z1)
    p01 = ti.math.vec3(x0, c01[0], z1)
    # a bend running ONE way (a ramp kink, a crest line) is exact with 2 halves
    # split along it; only two-way bends (corners, dome tops) need 4 quarters
    err_x = ti.max(ti.abs(yc - 0.5 * (y_mz + y_pz)),
                   ti.max(ti.abs(y_mx - 0.5 * (c00[0] + c01[0])), ti.abs(y_px - 0.5 * (c10[0] + c11[0]))))
    err_z = ti.max(ti.abs(yc - 0.5 * (y_mx + y_px)),
                   ti.max(ti.abs(y_mz - 0.5 * (c00[0] + c10[0])), ti.abs(y_pz - 0.5 * (c01[0] + c11[0]))))
    if err_x <= TERRAIN_MERGE_EPS and err_x <= err_z:
        _emit_over(p00, pmz, ppz, p01, k00, kmz, kpz, k01)      # -x half | +x half
        _emit_over(pmz, p10, p11, ppz, kmz, k10, k11, kpz)
    elif err_z <= TERRAIN_MERGE_EPS:
        _emit_over(p00, p10, ppx, pmx, k00, k10, kpx, kmx)      # -z half / +z half
        _emit_over(pmx, ppx, p11, p01, kmx, kpx, k11, k01)
    else:
        _emit_over(p00, pmz, pc, pmx, k00, kmz, kc, kmx)
        _emit_over(pmz, p10, ppx, pc, kmz, k10, kpx, kc)
        _emit_over(pc, ppx, p11, ppz, kc, kpx, k11, kpz)
        _emit_over(pmx, pc, ppz, p01, kmx, kc, kpz, k01)


# 2D MERGE (2026-12-23): row runs are COLLECTED here, then merge_terrain_rects
# stacks identical runs of consecutive rows that stay on one plane into
# rectangles (a planar ramp/bank/flat = a few big quads instead of many strips)
TERRAIN_MAX_ROW_RUNS = 64
TERRAIN_RECT_ROWS = 8          # rectangle height limit (same as the 8-cell run limit)
_run_lo = ti.field(ti.i32, shape=(GRID_W, TERRAIN_MAX_ROW_RUNS))
_run_hi = ti.field(ti.i32, shape=(GRID_W, TERRAIN_MAX_ROW_RUNS))
_run_n = ti.field(ti.i32, shape=GRID_W)
_open_k0 = ti.field(ti.i32, shape=GRID_W)     # open rectangle per START column: first row (-1 none)
_open_last = ti.field(ti.i32, shape=GRID_W)   # last row it covers
_open_hi = ti.field(ti.i32, shape=GRID_W)     # its end column
_open_br = ti.field(ti.f32, shape=GRID_W)     # bottom-right height (first row)
_open_bm = ti.field(ti.f32, shape=GRID_W)     # bottom height at the middle column
_open_b0 = ti.field(ti.f32, shape=GRID_W)     # plane: bottom-left height,
_open_dx = ti.field(ti.f32, shape=GRID_W)     # rise per cell along x,
_open_dz = ti.field(ti.f32, shape=GRID_W)     # rise per row along z


@ti.func
def _emit_rect(voxel_field: ti.template(), st: ti.i32, en: ti.i32, k0: ti.i32, k1: ti.i32,
               half_grid: ti.f32):
    """One quad over cells [st..en] x rows [k0..k1] on the smooth surface (the
    rectangle is planar, so its 4 outer corners describe it)."""
    HALF = ti.static(0.5)
    wx0 = float(st) - half_grid - HALF
    wx1 = float(en) - half_grid + HALF
    wz0 = float(k0) - half_grid - HALF
    wz1 = float(k1) - half_grid + HALF
    c0 = _corner_at[st, k0, 0]
    c1 = _corner_at[en, k0, 1]
    c2 = _corner_at[en, k1, 2]
    c3 = _corner_at[st, k1, 3]
    _emit_over(ti.math.vec3(wx0, c0[0], wz0), ti.math.vec3(wx1, c1[0], wz0), ti.math.vec3(wx1, c2[0], wz1), ti.math.vec3(wx0, c3[0], wz1),
               _corner_col[st, k0, 0] * c0[1], _corner_col[en, k0, 1] * c1[1], _corner_col[en, k1, 2] * c2[1], _corner_col[st, k1, 3] * c3[1])


@ti.func
def _push_run(voxel_field: ti.template(), k: ti.i32, st: ti.i32, en: ti.i32, half_grid: ti.f32):
    n = _run_n[k]
    if n < TERRAIN_MAX_ROW_RUNS:
        _run_lo[k, n] = st
        _run_hi[k, n] = en
        _run_n[k] = n + 1
    else:
        _emit_rect(voxel_field, st, en, k, k, half_grid)


@ti.kernel
def merge_terrain_rects(voxel_field: ti.template(), n_grid: ti.i32):
    """2D MERGE: walk the rows in order; a run continues the open rectangle that
    has the SAME columns when its far corners lie on that rectangle's plane (the
    shared edge with the row below is identical by construction). Serial on
    purpose: ~124 rows x a few runs, once per floor rebuild."""
    half_grid = float(n_grid) / 2.0
    ti.loop_config(serialize=True)
    for _once in range(1):
        for s0 in range(GRID_W):
            _open_k0[s0] = -1
        for k in range(2, GRID_W - 2):
            for r in range(_run_n[k]):
                st = _run_lo[k, r]
                en = _run_hi[k, r]
                ext = 0
                if _open_k0[st] >= 0 and _open_hi[st] == en and _open_last[st] == k - 1 and \
                        k - _open_k0[st] < TERRAIN_RECT_ROWS:
                    # CHORD test down the rectangle's left / middle / right columns:
                    # every row boundary within EPS of the line first row -> new top
                    k0r = _open_k0[st]
                    jm = (st + en) // 2
                    tl = _corner_at[st, k, 3][0]
                    tr_ = _corner_at[en, k, 2][0]
                    tm = _corner_at[jm, k, 2][0]
                    nrow = float(k - k0r + 1)
                    ok_r = 1
                    for rr in range(k0r, k):
                        f = float(rr - k0r + 1) / nrow
                        if ti.abs(_corner_at[st, rr, 3][0] - (_open_b0[st] + (tl - _open_b0[st]) * f)) > TERRAIN_MERGE_EPS or \
                                ti.abs(_corner_at[en, rr, 2][0] - (_open_br[st] + (tr_ - _open_br[st]) * f)) > TERRAIN_MERGE_EPS or \
                                ti.abs(_corner_at[jm, rr, 2][0] - (_open_bm[st] + (tm - _open_bm[st]) * f)) > TERRAIN_MERGE_EPS:
                            ok_r = 0
                    # ...and the middle column must sit on the quad between left and right
                    # (the drawn quad interpolates across): new top edge midpoint
                    fm = float(jm - st + 1) / float(en - st + 1)
                    if ti.abs(tm - (tl + (tr_ - tl) * fm)) > TERRAIN_MERGE_EPS:
                        ok_r = 0
                    # TWIST of the whole rectangle (drawn as 2 triangles)
                    if ti.abs((_open_b0[st] + tr_) - (_open_br[st] + tl)) * 0.25 > TERRAIN_MERGE_EPS:
                        ok_r = 0
                    if ok_r == 1:
                        ext = 1
                if ext == 1:
                    _open_last[st] = k
                else:
                    if _open_k0[st] >= 0:
                        _emit_rect(voxel_field, st, _open_hi[st], _open_k0[st], _open_last[st], half_grid)
                    b0 = _corner_at[st, k, 0][0]
                    _open_k0[st] = k
                    _open_last[st] = k
                    _open_hi[st] = en
                    _open_b0[st] = b0
                    _open_br[st] = _corner_at[en, k, 1][0]
                    _open_bm[st] = _corner_at[(st + en) // 2, k, 1][0]
                    _open_dx[st] = (_corner_at[en, k, 1][0] - b0) / float(en - st + 1)
                    _open_dz[st] = _corner_at[st, k, 3][0] - b0
            # close every rectangle this row did not continue
            for s1 in range(GRID_W):
                if _open_k0[s1] >= 0 and _open_last[s1] < k:
                    _emit_rect(voxel_field, s1, _open_hi[s1], _open_k0[s1], _open_last[s1], half_grid)
                    _open_k0[s1] = -1
        for s2 in range(GRID_W):
            if _open_k0[s2] >= 0:
                _emit_rect(voxel_field, s2, _open_hi[s2], _open_k0[s2], _open_last[s2], half_grid)
                _open_k0[s2] = -1


@ti.kernel
def merge_terrain_smooth(voxel_field: ti.template(), n_grid: ti.i32):
    """SMOOTH terrain: interior cells (all 8 neighbor columns have floor) as
    quads on the smooth surface; neighbors merge along the row only while they
    lie on ONE plane (flat floor and straight ramps collapse into long quads)."""
    CONCRETE = ti.static(2)
    half_grid = float(n_grid) / 2.0
    for k in range(2, GRID_W - 2):
        _run_n[k] = 0
        run_start = -1
        r_b0 = 0.0
        r_t0 = 0.0
        r_dyb = 0.0
        r_dz = 0.0
        for i in range(2, GRID_W - 2):
            top = _col_top_j(voxel_field, i, k)
            interior = 0
            if top >= 0:
                vtype = voxel_field[i, top, k]
                if vtype == CONCRETE and \
                        _col_top_j(voxel_field, i - 1, k) >= 0 and _col_top_j(voxel_field, i + 1, k) >= 0 and \
                        _col_top_j(voxel_field, i, k - 1) >= 0 and _col_top_j(voxel_field, i, k + 1) >= 0 and \
                        _col_top_j(voxel_field, i - 1, k - 1) >= 0 and _col_top_j(voxel_field, i + 1, k - 1) >= 0 and \
                        _col_top_j(voxel_field, i + 1, k + 1) >= 0 and _col_top_j(voxel_field, i - 1, k + 1) >= 0:
                    interior = 1
                if interior == 1 and board_break_mask_active[None] == 1:
                    if board_break_mask[i, k] != 0 or board_break_mask[i - 1, k] != 0 or \
                            board_break_mask[i + 1, k] != 0 or board_break_mask[i, k - 1] != 0 or \
                            board_break_mask[i, k + 1] != 0:
                        interior = 0
            cb0 = _corner_at[i, k, 0]
            cb1 = _corner_at[i, k, 1]
            ct0 = _corner_at[i, k, 3]
            ct1 = _corner_at[i, k, 2]
            dyb = cb1[0] - cb0[0]
            dz0 = ct0[0] - cb0[0]
            dz1 = ct1[0] - cb1[0]
            planar = ti.abs(dz1 - dz0) <= TERRAIN_PLANAR_EPS
            # ...and ONE plane inside it too: center + edge midpoints on that plane
            # (a cell straddling a bend has its corners coplanar-ish but its middle
            # off the plane - drawn as one quad it cut the bend by up to ~0.5)
            bend = 0.0
            if interior == 1:
                hc = _th(i, k)
                yc = 33.0 + hc + VOXEL_RADIUS
                y_mz = 33.0 + 0.5 * (hc + _th(i, k - 1)) + VOXEL_RADIUS
                y_pz = 33.0 + 0.5 * (hc + _th(i, k + 1)) + VOXEL_RADIUS
                y_mx = 33.0 + 0.5 * (hc + _th(i - 1, k)) + VOXEL_RADIUS
                y_px = 33.0 + 0.5 * (hc + _th(i + 1, k)) + VOXEL_RADIUS
                bend = ti.max(ti.max(ti.abs(yc - 0.25 * (cb0[0] + cb1[0] + ct0[0] + ct1[0])),
                                     ti.abs(y_mz - 0.5 * (cb0[0] + cb1[0]))),
                              ti.max(ti.max(ti.abs(y_pz - 0.5 * (ct0[0] + ct1[0])),
                                            ti.abs(y_mx - 0.5 * (cb0[0] + ct0[0]))),
                                     ti.abs(y_px - 0.5 * (cb1[0] + ct1[0]))))
            # cell close enough to ONE plane to be part of a merged quad
            cell_ok = bend <= TERRAIN_MERGE_EPS and ti.abs(dz1 - dz0) <= TERRAIN_MERGE_EPS
            if goal_tint_on[None] == 1:   # cells at a goal's colored parts stay single
                _gx = float(i) - half_grid
                _gz = float(k) - half_grid
                if goal_tint(_gx - 1.0, _gz - 1.0) + goal_tint(_gx + 1.0, _gz - 1.0) + \
                        goal_tint(_gx - 1.0, _gz + 1.0) + goal_tint(_gx + 1.0, _gz + 1.0) > 0:
                    cell_ok = False
            if interior == 1:
                can_join = 0
                if run_start >= 0 and cell_ok and i - run_start <= 7:
                    # CHORD test: the merged quad is drawn from its END corners, so
                    # every corner in between must lie within EPS of the straight
                    # line start->new end (extrapolating the first cell's slope
                    # grew the error with length^2 and cut curved runs at ~3 cells)
                    nseg = float(i - run_start + 1)
                    ok_c = 1
                    for jj in range(run_start, i):
                        f = float(jj - run_start + 1) / nseg
                        if ti.abs(_corner_at[jj, k, 1][0] - (r_b0 + (cb1[0] - r_b0) * f)) > TERRAIN_MERGE_EPS or \
                                ti.abs(_corner_at[jj, k, 2][0] - (r_t0 + (ct1[0] - r_t0) * f)) > TERRAIN_MERGE_EPS:
                            ok_c = 0
                    # TWIST: a quad draws as 2 triangles - corners off one plane put
                    # the error across its middle (straight-line checks can't see it)
                    if ti.abs((r_b0 + ct1[0]) - (cb1[0] + r_t0)) * 0.25 > TERRAIN_MERGE_EPS:
                        ok_c = 0
                    if ok_c == 1:
                        can_join = 1
                if can_join == 0:
                    if run_start >= 0:
                        _push_run(voxel_field, k, run_start, i - 1, half_grid)
                        run_start = -1
                    if cell_ok:
                        run_start = i
                        r_b0 = cb0[0]
                        r_t0 = ct0[0]
                        r_dyb = dyb
                        r_dz = dz0
                    elif bend > TERRAIN_BEND_EPS:
                        _emit_cell_bend(voxel_field, i, k, half_grid)
                    else:
                        _emit_rect(voxel_field, i, i, k, k, half_grid)
            else:
                if run_start >= 0:
                    _push_run(voxel_field, k, run_start, i - 1, half_grid)
                    run_start = -1
        if run_start >= 0:
            _push_run(voxel_field, k, run_start, GRID_W - 3, half_grid)


@ti.func
def _rim_vert(x: ti.f32, z: ti.f32, col: ti.math.vec3) -> ti.math.vec4:
    """(y, r, g, b) helper: draw height of the smooth surface + a color."""
    return ti.math.vec4(_surface_y(x, z), col[0], col[1], col[2])


TERRAIN_SHADOW_LIFT = 0.16      # shadow discs above the terrain (covers the drawing's ~0.1 on bends)


@ti.kernel
def mark_open_columns():
    """terrain_col_top from the ground, -1 where the board is missing: past its edge, in the moving hole, in a break, shrunk away. So
    all of the floor's drawing treats those as one more edge of the board (they were cut out as flat stairs, or not at all)."""
    hp = hole_params[None]
    for i, k in terrain_col_top:
        h = terrain_h[i, k]
        top = -1
        if h > -500.0:
            f = ti.floor(h)
            up = h - f
            r = ti.cast(f, ti.i32)
            if up > 0.5 or (up == 0.5 and (r & 1) == 1):        # (halves to the even one, as numpy does)
                r += 1
            top = 33 + r
            dx = float(i) - MID - hp[0]
            dz = float(k) - MID - hp[1]
            if hp[2] > 0.0 and dx * dx + dz * dz < hp[2] * hp[2]:
                top = -1
            if board_break_mask_active[None] == 1 and board_break_mask[i, k] != 0:
                top = -1
        terrain_col_top[i, k] = top


@ti.func
def _rim_sd(ci: ti.i32, ck: ti.i32) -> ti.f32:
    """How far a cell corner is outside the board (negative = on it): the arena's outline, the moving hole's circle, and around broken
    and shrunk away cells half the share of the 4 cells there that are missing."""
    d = sdf_cache[ci, ck]
    hp = hole_params[None]
    if hp[2] > 0.0:
        dx = ci * 0.5 - MID - hp[0]
        dz = ck * 0.5 - MID - hp[1]
        d = ti.max(d, hp[2] - ti.sqrt(dx * dx + dz * dz))
    if board_break_mask_active[None] == 1:
        broken = 0
        missing = 0
        for a, b in ti.static(ti.ndrange(2, 2)):
            i = (ci - 1) // 2 + a
            k = (ck - 1) // 2 + b
            if board_break_mask[i, k] != 0:
                broken = 1
            if terrain_col_top[i, k] < 0:
                missing += 1
        if broken == 1:
            d = ti.max(d, float(missing) * 0.25 - 0.5)
    return d


@ti.kernel
def emit_terrain_rim(voxel_field: ti.template(), n_grid: ti.i32):
    """SMOOTH TERRAIN RIM (2026-12-23): every floor cell that is not fully interior,
    plus the empty cells next to the floor that the arena outline passes through,
    drawn as the cell square CLIPPED EXACTLY by the outline (marching squares on
    the cached outline distance): the cell's inside corners + the points where
    the outline crosses its sides. A side shared by two cells gives both the SAME
    crossing point, so the drawn edge IS the outline - no sawtooth. (The old
    snapped 4-corner quads zig-zagged up to 1 voxel sideways, which a sloped rim
    turned into height teeth.) Skirts run along the cut, 2 deep."""
    CONCRETE = ti.static(2)
    HALF = ti.static(0.5)
    half_grid = float(n_grid) / 2.0
    for i, k in ti.ndrange((2, GRID_W - 2), (2, GRID_W - 2)):
        top = _col_top_j(voxel_field, i, k)
        is_floor = 0
        if top >= 0:
            vt = voxel_field[i, top, k]
            if vt == CONCRETE:
                is_floor = 1
        nfloor = 0
        for di, dk in ti.static([(-1, -1), (0, -1), (1, -1), (-1, 0), (1, 0), (-1, 1), (0, 1), (1, 1)]):
            if _col_top_j(voxel_field, i + di, k + dk) >= 0:
                nfloor += 1
        skip = 0
        if is_floor == 1 and nfloor == 8:
            skip = 1                      # fully interior: the merge kernel draws it
        if is_floor == 0 and nfloor == 0:
            skip = 1
        if skip == 0:
            wx = float(i) - half_grid
            wz = float(k) - half_grid
            # corners in cell order v0(-x-z) v1(+x-z) v2(+x+z) v3(-x+z)
            cxs = ti.Vector([wx - HALF, wx + HALF, wx + HALF, wx - HALF])
            czs = ti.Vector([wz - HALF, wz - HALF, wz + HALF, wz + HALF])
            sd = ti.Vector([_rim_sd(2 * i - 1, 2 * k - 1), _rim_sd(2 * i + 1, 2 * k - 1),
                            _rim_sd(2 * i + 1, 2 * k + 1), _rim_sd(2 * i - 1, 2 * k + 1)])
            # corner colors (same stone texture + slope shade the interior uses)
            k0 = _corner_col[i, k, 0] * _corner_at[i, k, 0][1]
            k1 = _corner_col[i, k, 1] * _corner_at[i, k, 1][1]
            k2 = _corner_col[i, k, 2] * _corner_at[i, k, 2][1]
            k3 = _corner_col[i, k, 3] * _corner_at[i, k, 3][1]
            kc = ti.Matrix([[k0[0], k0[1], k0[2]], [k1[0], k1[1], k1[2]],
                            [k2[0], k2[1], k2[2]], [k3[0], k3[1], k3[2]]])
            # polygon (<= 10 points): walk the 4 sides - inside corners, the exact
            # side MIDPOINT where the side bends (matches a bend-split neighbor: no
            # T-join crack), and the outline crossings
            px = ti.Vector([0.0] * 10)
            pz = ti.Vector([0.0] * 10)
            pr = ti.Vector([0.0] * 10)
            pg = ti.Vector([0.0] * 10)
            pb = ti.Vector([0.0] * 10)
            onl = ti.Vector([0] * 10)   # 1 = point lies ON the outline
            m = 0
            has_mid = 0
            for v in range(4):
                w = (v + 1) % 4
                if sd[v] < 0.0:
                    if m < 10:
                        px[m] = cxs[v]
                        pz[m] = czs[v]
                        pr[m] = kc[v, 0]
                        pg[m] = kc[v, 1]
                        pb[m] = kc[v, 2]
                        onl[m] = 0
                    m += 1
                    if sd[w] < 0.0:
                        mxp = 0.5 * (cxs[v] + cxs[w])
                        mzp = 0.5 * (czs[v] + czs[w])
                        dev = _surface_y(mxp, mzp) - 0.5 * (_surface_y(cxs[v], czs[v]) + _surface_y(cxs[w], czs[w]))
                        if ti.abs(dev) > TERRAIN_MERGE_EPS:
                            has_mid = 1
                            if m < 10:
                                px[m] = mxp
                                pz[m] = mzp
                                pr[m] = 0.5 * (kc[v, 0] + kc[w, 0])
                                pg[m] = 0.5 * (kc[v, 1] + kc[w, 1])
                                pb[m] = 0.5 * (kc[v, 2] + kc[w, 2])
                                onl[m] = 0
                            m += 1
                if (sd[v] < 0.0) != (sd[w] < 0.0):
                    t = sd[v] / (sd[v] - sd[w])
                    if m < 10:
                        px[m] = cxs[v] + (cxs[w] - cxs[v]) * t
                        pz[m] = czs[v] + (czs[w] - czs[v]) * t
                        pr[m] = kc[v, 0] + (kc[w, 0] - kc[v, 0]) * t
                        pg[m] = kc[v, 1] + (kc[w, 1] - kc[v, 1]) * t
                        pb[m] = kc[v, 2] + (kc[w, 2] - kc[v, 2]) * t
                        onl[m] = 1
                    m += 1
            m = ti.min(m, 10)
            if m >= 3:
                py = ti.Vector([0.0] * 10)
                for q in range(10):
                    if q < m:
                        py[q] = _surface_y(px[q], pz[q])
                # a two-way bend: sides straight but the MIDDLE off -> center fan too
                sxp = 0.0
                szp = 0.0
                syp = 0.0
                for q in range(10):
                    if q < m:
                        sxp += px[q]
                        szp += pz[q]
                        syp += py[q]
                if ti.abs(_surface_y(sxp / float(m), szp / float(m)) - syp / float(m)) > TERRAIN_MERGE_EPS:
                    has_mid = 1
                up = ti.math.vec3(0.0, 1.0, 0.0)
                if has_mid == 1:
                    # side midpoints sit IN LINE with their corners: a corner fan made
                    # zero-area triangles there and skipped the midpoint (T-join crack).
                    # Fan from the polygon's CENTER: every side is a real triangle edge
                    cxp = 0.0
                    czp = 0.0
                    ccr = 0.0
                    ccg = 0.0
                    ccb = 0.0
                    for q in range(10):
                        if q < m:
                            cxp += px[q]
                            czp += pz[q]
                            ccr += pr[q]
                            ccg += pg[q]
                            ccb += pb[q]
                    fm = float(m)
                    cxp /= fm
                    czp /= fm
                    pcen = ti.math.vec3(cxp, _surface_y(cxp, czp), czp)
                    kcen = ti.math.vec3(ccr / fm, ccg / fm, ccb / fm)
                    for f in range(5):
                        a1 = 2 * f
                        if a1 < m:
                            a2 = (a1 + 1) % m
                            a3 = (a1 + 2) % m
                            if a1 == m - 1:
                                a3 = a2      # odd m: the last edge alone (even m: was
                                             # dropping the closing triangle = a hole)
                            qi = ti.atomic_add(num_floor_quads[None], 1)
                            if qi < MAX_FLOOR_QUADS:
                                base = qi * 4
                                floor_vertices[base + 0] = pcen
                                floor_vertices[base + 1] = ti.math.vec3(px[a1], py[a1], pz[a1])
                                floor_vertices[base + 2] = ti.math.vec3(px[a2], py[a2], pz[a2])
                                floor_vertices[base + 3] = ti.math.vec3(px[a3], py[a3], pz[a3])
                                floor_colors[base + 0] = kcen
                                floor_colors[base + 1] = ti.math.vec3(pr[a1], pg[a1], pb[a1])
                                floor_colors[base + 2] = ti.math.vec3(pr[a2], pg[a2], pb[a2])
                                floor_colors[base + 3] = ti.math.vec3(pr[a3], pg[a3], pb[a3])
                                for v4 in range(4):
                                    floor_normals[base + v4] = up
                # fan of quads: (0,1,2,3), (0,3,4,5), ...; short polygons repeat a point
                for f in range(4):
                    a = 0
                    b = 1 + 2 * f
                    c = 2 + 2 * f
                    d = 3 + 2 * f
                    if b < m - 1 and has_mid == 0:
                        cc = ti.min(c, m - 1)
                        dd = ti.min(d, m - 1)
                        qi = ti.atomic_add(num_floor_quads[None], 1)
                        if qi < MAX_FLOOR_QUADS:
                            base = qi * 4
                            floor_vertices[base + 0] = ti.math.vec3(px[a], py[a], pz[a])
                            floor_vertices[base + 1] = ti.math.vec3(px[b], py[b], pz[b])
                            floor_vertices[base + 2] = ti.math.vec3(px[cc], py[cc], pz[cc])
                            floor_vertices[base + 3] = ti.math.vec3(px[dd], py[dd], pz[dd])
                            floor_colors[base + 0] = ti.math.vec3(pr[a], pg[a], pb[a])
                            floor_colors[base + 1] = ti.math.vec3(pr[b], pg[b], pb[b])
                            floor_colors[base + 2] = ti.math.vec3(pr[cc], pg[cc], pb[cc])
                            floor_colors[base + 3] = ti.math.vec3(pr[dd], pg[dd], pb[dd])
                            for v4 in range(4):
                                floor_normals[base + v4] = up
                # SKIRTS along the cut: consecutive points both ON the outline
                for q in range(10):
                    q2 = (q + 1) % 10
                    if q < m:
                        qn = q2
                        if q == m - 1:
                            qn = 0
                        if onl[q] == 1 and onl[qn] == 1:
                            si = ti.atomic_add(num_floor_quads[None], 1)
                            if si < MAX_FLOOR_QUADS:
                                sb = si * 4
                                low_a = py[q] - SKIRT_DEPTH
                                low_b = py[qn] - SKIRT_DEPTH
                                if goal_tint_on[None] == 1:       # the bowl's steep rim: a deeper outside, else you see under it
                                    low_a = py[q] - BOWL_SKIRT_DEPTH
                                    low_b = py[qn] - BOWL_SKIRT_DEPTH
                                if goal_tint_on[None] == 1 and simulation.goal_hole_sdf(
                                        px[q], pz[q], sdf_params[14, 2], sdf_params[14, 3], sdf_params[14, 4], sdf_params[14, 5]) < 0.5:
                                    low_a = py[q] - SKIRT_DEPTH          # (only the floor's thickness, the net hangs below: emit_goal_net)
                                    low_b = py[qn] - SKIRT_DEPTH
                                floor_vertices[sb + 0] = ti.math.vec3(px[q], low_a, pz[q])
                                floor_vertices[sb + 1] = ti.math.vec3(px[qn], low_b, pz[qn])
                                floor_vertices[sb + 2] = ti.math.vec3(px[qn], py[qn], pz[qn])
                                floor_vertices[sb + 3] = ti.math.vec3(px[q], py[q], pz[q])
                                # colored PER END (blends along the piece): one flat color per
                                # piece took the stone texture at one end -> neighbours
                                # differed = vertical stripes in the skirt band
                                dk_a = ti.math.vec3(pr[q], pg[q], pb[q]) * SKIRT_SHADE
                                dk_b = ti.math.vec3(pr[qn], pg[qn], pb[qn]) * SKIRT_SHADE
                                floor_colors[sb + 0] = dk_a
                                floor_colors[sb + 1] = dk_b
                                floor_colors[sb + 2] = dk_b
                                floor_colors[sb + 3] = dk_a
                                for v4 in range(4):
                                    floor_normals[sb + v4] = up


# ============================================================================
# DIRTY-REGION EXTRACT (plans/dirty_region_plan.md, 2026-12-09)
# Replaces the per-frame 1.52M-cell full-grid scan with:
#   - a STATIC INDEX: list of grid cells that held a static voxel at arena
#     build; per-frame we re-read voxel_type at those cells LIVE (grid stays
#     the source of truth — a destroyed/changed cell just emits differently;
#     only ADDED static voxels need invalidate_static_extract())
#   - DYNAMIC WINDOWS: per-entity AABB boxes (beetles/balls/digits/...) set
#     each frame by the caller; we scan only those cells for dynamic vtypes
# Modes: 'on' (new path), 'off' (--fullextract, old full scan), 'audit'
# (--extractaudit: run BOTH, compare order-independent checksums, report
# uncovered cells; renders the OLD path so visuals stay reference).
# ============================================================================

dirty_extract_mode = 'on'  # 'on' | 'off' | 'audit' — set via set_dirty_extract_mode()

def set_dirty_extract_mode(mode):
    global dirty_extract_mode
    dirty_extract_mode = mode

MAX_STATIC_INDEX = 8000
static_index_cells = ti.Vector.field(3, dtype=ti.i32, shape=MAX_STATIC_INDEX)
num_static_index = ti.field(dtype=ti.i32, shape=())
static_index_valid = False  # Python-side; rebuilt lazily in render()
static_index_overflow = False
_static_index_count = 0
_audit_frame_no = 0
_audit_mismatch_count = 0

def invalidate_static_extract():
    """Call after ANY code path that ADDS static (non-floor, non-entity)
    voxels to the grid — arena build/switch is the main one. Removals and
    in-place type/color changes do NOT need this (cells re-read live)."""
    global static_index_valid
    static_index_valid = False

# Dynamic window boxes (grid-index space, inclusive min / exclusive max).
# One field + one from_numpy per frame (a from_numpy is a ~0.1ms sync each —
# perf_plan.md cost model). Row layout: min_i,min_j,min_k,max_i,max_j,max_k,
# prefix (flat-cell start index of this box).
MAX_DYN_BOXES = 24
dyn_box_data = ti.field(dtype=ti.i32, shape=(MAX_DYN_BOXES, 7))
_dyn_box_count = 0
_dyn_box_total_cells = 0    # (for the perf log)
_dyn_box_slices = 0
_dyn_box_overflow_warned = False

_dyn_box_np = np.zeros((MAX_DYN_BOXES, 7), dtype=np.int32)      # (sent by flush_frame_data)


def set_dynamic_boxes(boxes):
    """boxes: list of (min_i, min_j, min_k, max_i, max_j, max_k) in GRID index
    space, max exclusive — one per active dynamic entity. Clamped to the
    full-scan region here. MORE than MAX_DYN_BOXES forces the full-scan path
    (correctness over speed) rather than silently dropping coverage."""
    global _dyn_box_count, _dyn_box_total_cells, _dyn_box_slices, _dyn_box_overflow_warned
    if len(boxes) > MAX_DYN_BOXES:
        if not _dyn_box_overflow_warned:
            _dyn_box_overflow_warned = True
            print(f"[Extract] WARNING: {len(boxes)} dynamic boxes > {MAX_DYN_BOXES} — falling back to full scan")
        _dyn_box_count = 0
        _dyn_box_total_cells = _dyn_box_slices = 0
        return
    n = len(boxes)
    data = _dyn_box_np
    data[:] = 0
    total = slices = 0
    for b in range(n):
        x0, y0, z0, x1, y1, z1 = boxes[b]
        # Clamp to the same region the full scan covers: (2,126),(1,100),(2,126)
        x0 = max(2, min(GRID_W - 2, x0)); x1 = max(2, min(GRID_W - 2, x1))
        y0 = max(1, min(GRID_H - 1, y0)); y1 = max(1, min(GRID_H - 1, y1))
        z0 = max(2, min(GRID_W - 2, z0)); z1 = max(2, min(GRID_W - 2, z1))
        data[b] = (x0, y0, z0, x1, y1, z1, slices)
        slices += max(0, x1 - x0)
        total += max(0, x1 - x0) * max(0, y1 - y0) * max(0, z1 - z0)
    _dyn_box_count = n
    _dyn_box_total_cells = total
    _dyn_box_slices = slices

@ti.func
def _is_floor_vtype(vtype: ti.i32) -> ti.i32:
    return 1 if vtype == 2 else 0  # CONCRETE

@ti.func
def _is_dynamic_vtype(vtype: ti.i32) -> ti.i32:
    """Voxel types that MOVE across frames — covered by dynamic windows,
    never by the static index. Classification from the Phase-0 stamper audit
    (plans/dirty_region_plan.md); a new moving stamper MUST be added here
    AND given a window box in beetle_physics._build_extract_boxes()."""
    dyn = 0
    if simulation.beetle_owner(vtype) >= 0:
        dyn = 1  # beetle body/horn/leg voxels, all 4 slots (voxel_owner table)
    elif vtype == 16 or vtype == 17 or (71 <= vtype <= 78):
        dyn = 1  # balls 1-3 body/stripe + bomb (75/76) + mine (77/78 — spawns/despawns mid-match, must not bake into the static index)
    elif 35 <= vtype <= 39:
        dyn = 1  # ladybug shell/spots/head/legs/wings (referee + decor)
    elif vtype == 23 or vtype == 24:
        dyn = 1  # score digits (billboard+bounce every frame) + referee beam
    elif 45 <= vtype <= 49:
        dyn = 1  # UFO hull/dome/lights/beam/rim
    elif vtype == 15:
        dyn = 1  # STINGER_TIP_BLACK — legacy beetle id, guard
    return dyn

@ti.kernel
def build_static_index(voxel_field: ti.template()) -> ti.i32:
    """Full scan collecting the CELLS of all static non-floor voxels.
    Runs only on invalidation (arena build) — not per frame."""
    num_static_index[None] = 0
    for i, j, k in ti.ndrange((2, GRID_W - 2), (1, GRID_H - 1), (2, GRID_W - 2)):
        vtype = voxel_field[i, j, k]
        if vtype != 0 and vtype != 4:  # EMPTY / DEBRIS
            if _is_floor_vtype(vtype) == 0 and _is_dynamic_vtype(vtype) == 0:
                idx = ti.atomic_add(num_static_index[None], 1)
                if idx < MAX_STATIC_INDEX:
                    static_index_cells[idx] = ti.math.ivec3(i, j, k)
    return num_static_index[None]

# Audit coverage stamp: which cells the NEW path visited this frame
audit_cover = ti.field(dtype=ti.i32, shape=(GRID_W, GRID_H, GRID_W))
MAX_AUDIT_REPORT = 16
audit_report = ti.Vector.field(4, dtype=ti.i32, shape=MAX_AUDIT_REPORT)  # i,j,k,vtype
num_audit_report = ti.field(dtype=ti.i32, shape=())

@ti.kernel
def emit_static_index(voxel_field: ti.template(), n_grid: ti.i32,
                      audit_frame: ti.i32):
    """Per-frame static pass: re-read indexed cells LIVE and emit what's
    actually there now. Deleted/changed cells self-correct; colors always
    live (ice, pickers)."""
    count = ti.min(num_static_index[None], MAX_STATIC_INDEX)
    for n in range(count):
        cell = static_index_cells[n]
        i, j, k = cell[0], cell[1], cell[2]
        if audit_frame >= 0:
            audit_cover[i, j, k] = audit_frame
        vtype = voxel_field[i, j, k]
        if vtype != 0 and vtype != 4:
            if _is_floor_vtype(vtype) == 0 and _is_dynamic_vtype(vtype) == 0:
                world_x = float(i) - n_grid / 2.0
                world_y = float(j)
                world_z = float(k) - n_grid / 2.0
                color = get_voxel_color(vtype, world_x, world_z)
                _emit_nonfloor_voxel(vtype, world_x, world_y, world_z, color)

@ti.kernel
def emit_dynamic_windows(voxel_field: ti.template(), n_grid: ti.i32,
                         box_count: ti.i32, slices: ti.i32,
                         audit_frame: ti.i32):
    """Per-frame dynamic pass: search only the window boxes, slice by slice
    (one x of one box). Overlapping boxes: the first box has the cell, so it
    never comes out twice - asked only for cells that hold something.
    One thread: with exact boxes (~80k cells) all of them were no faster."""
    ti.loop_config(serialize=True)
    for s in range(slices):
        b = 0                                # whose slice is it (col 6 = a box's first slice)
        for bb in range(box_count):
            if s >= dyn_box_data[bb, 6]:
                b = bb
        i = dyn_box_data[b, 0] + s - dyn_box_data[b, 6]
        for j in range(dyn_box_data[b, 1], dyn_box_data[b, 4]):
            for k in range(dyn_box_data[b, 2], dyn_box_data[b, 5]):
                if audit_frame >= 0:
                    audit_cover[i, j, k] = audit_frame
                vtype = voxel_field[i, j, k]
                if vtype != 0 and vtype != 4 and _is_dynamic_vtype(vtype) == 1:
                    owned = 1
                    for bb in range(b):
                        if (i >= dyn_box_data[bb, 0] and i < dyn_box_data[bb, 3]
                                and j >= dyn_box_data[bb, 1] and j < dyn_box_data[bb, 4]
                                and k >= dyn_box_data[bb, 2] and k < dyn_box_data[bb, 5]):
                            owned = 0
                    if owned == 1:
                        world_x = float(i) - n_grid / 2.0
                        world_y = float(j)
                        world_z = float(k) - n_grid / 2.0
                        color = get_voxel_color(vtype, world_x, world_z)
                        _emit_nonfloor_voxel(vtype, world_x, world_y, world_z, color)

checksum_out = ti.field(dtype=ti.f64, shape=3)  # pos-sum, color-sum, radius-sum

@ti.kernel
def extract_checksum():
    """Order-independent summary of the current render buffer [0, num_voxels)
    into checksum_out (f64 atomics — the two paths emit in different orders,
    f64 keeps the rounding wobble far below any real mismatch)."""
    checksum_out[0] = 0.0
    checksum_out[1] = 0.0
    checksum_out[2] = 0.0
    count = ti.min(num_voxels[None], MAX_VOXELS)
    for n in range(count):
        p = voxel_positions[n]
        c = voxel_colors[n]
        ti.atomic_add(checksum_out[0], ti.cast(p[0] + p[1] + p[2], ti.f64))
        ti.atomic_add(checksum_out[1], ti.cast(c[0] + c[1] + c[2], ti.f64))
        ti.atomic_add(checksum_out[2], ti.cast(voxel_radii[n], ti.f64))

@ti.kernel
def audit_find_uncovered(voxel_field: ti.template(), audit_frame: ti.i32):
    """On checksum mismatch: full scan for non-floor voxels the new path never
    VISITED this frame (cell outside every window + not in static index) —
    names the blind spot instead of just flagging it."""
    num_audit_report[None] = 0
    for i, j, k in ti.ndrange((2, GRID_W - 2), (1, GRID_H - 1), (2, GRID_W - 2)):
        vtype = voxel_field[i, j, k]
        if vtype != 0 and vtype != 4 and _is_floor_vtype(vtype) == 0:
            if audit_cover[i, j, k] != audit_frame:
                idx = ti.atomic_add(num_audit_report[None], 1)
                if idx < MAX_AUDIT_REPORT:
                    audit_report[idx] = ti.math.ivec4(i, j, k, vtype)


# Beetle legs bend down to the ground in whole voxels in the grid; what is left of the bend is drawn here, so a foot glides like the
# body does (it popped a whole voxel ~17 times a second on a scorpion in the ball bowl, user 2026-12-29). By where a leg voxel is in
# the beetle's own space: side, 48 along (from 24 behind the middle), 16 out. frame = the stamped turn's three axes; on = 0: straight
LEG_REST_X = 48
owner_leg_rest = ti.field(dtype=ti.f32, shape=(4, 2, LEG_REST_X, 16))
owner_leg_frame = ti.Vector.field(3, dtype=ti.f32, shape=(4, 3))
owner_leg_on = ti.field(dtype=ti.i32, shape=4)
_leg_rest_on = [False] * 4


@ti.kernel
def _upload_leg_rest(o: ti.i32, on: ti.i32, frame: ti.types.ndarray(), rest: ti.types.ndarray()):
    ti.loop_config(serialize=True)
    for i in range(3):
        owner_leg_frame[o, i] = ti.math.vec3(frame[0, i], frame[1, i], frame[2, i])
    owner_leg_on[o] = on
    if on == 1:
        for s in range(2):
            for x in range(LEG_REST_X):
                for z in range(16):
                    owner_leg_rest[o, s, x, z] = rest[s, x, z]


_NO_FRAME, _NO_REST = np.eye(3, dtype=np.float32), np.zeros((2, LEG_REST_X, 16), dtype=np.float32)


def set_leg_rest(o, frame=None, rest=None):
    """The part of beetle o's leg bend the grid cannot hold. None = legs straight."""
    if rest is not None:
        _upload_leg_rest(o, 1, frame, rest)
    elif _leg_rest_on[o]:
        _upload_leg_rest(o, 0, _NO_FRAME, _NO_REST)
    _leg_rest_on[o] = rest is not None


@ti.func
def _emit_nonfloor_voxel(vtype: ti.i32, world_x: ti.f32, world_y: ti.f32,
                         world_z: ti.f32, color: ti.math.vec3):
    """Emit one non-floor voxel into the render particle buffer.

    THE single copy of the emit logic (sub-voxel smoothing, rotation
    residual, squash & stretch, per-type radius) — shared by the full-scan
    extract, the static-index pass, and the dynamic-window pass
    (plans/dirty_region_plan.md) so the paths cannot diverge per-voxel."""
    idx = ti.atomic_add(num_voxels[None], 1)
    if idx < MAX_VOXELS:
        # Sub-voxel smoothing: beetle/ball voxels carry their
        # owner's fractional render offset + rotation residual
        off = ti.math.vec3(0.0, 0.0, 0.0)
        frac_owner = simulation.beetle_owner(vtype)
        if vtype == 16 or vtype == 17:  # Ball 1 body/stripe
            frac_owner = 4
        elif vtype == 71 or vtype == 72:  # Ball 2 (MB2)
            frac_owner = 6
        elif vtype == 73 or vtype == 74:  # Ball 3 (MB2)
            frac_owner = 7
        elif vtype == 75 or vtype == 76:  # Bomb hazard
            frac_owner = 8
        elif 45 <= vtype <= 49:  # UFO hull/dome/lights/beam/rim
            frac_owner = 9
        elif 35 <= vtype <= 39:  # Ladybug shell/spots/head/legs/wings
            # One shared slot: in practice only the flying referee
            # exists (last-drawn ladybug wins if more are spawned)
            frac_owner = 5
        pos = ti.math.vec3(world_x, world_y, world_z)
        if frac_owner >= 0:
            off = owner_frac_offset[frac_owner]
            if frac_owner < 4:
                if owner_leg_on[frac_owner] == 1:
                    part = simulation.voxel_part[vtype]
                    if part == simulation.PART_LEGS or part == simulation.PART_LEG_TIP:
                        lp = pos - owner_rot_pivot[frac_owner]
                        lz = lp.dot(owner_leg_frame[frac_owner, 2])
                        lx = ti.math.clamp(int(ti.floor(lp.dot(owner_leg_frame[frac_owner, 0]) + 0.5)) + LEG_REST_X // 2, 0, LEG_REST_X - 1)
                        pos -= owner_leg_frame[frac_owner, 1] * owner_leg_rest[frac_owner, int(lz > 0.0), lx, ti.min(15, int(ti.abs(lz) + 0.5))]
            rr = owner_rot_residual[frac_owner]
            if rr[0] != 0.0 or rr[1] != 0.0 or rr[2] != 0.0:
                pv = owner_rot_pivot[frac_owner]
                p = pos - pv
                # Yaw (Y axis) — same convention as the place kernels
                cy = ti.cos(rr[0])
                sy = ti.sin(rr[0])
                p = ti.math.vec3(p[0] * cy - p[2] * sy, p[1],
                                 p[0] * sy + p[2] * cy)
                # Pitch (Z axis) + roll (X axis) — ball spin; residuals
                # are tiny so axis-order error is negligible
                cp = ti.cos(rr[1])
                sp = ti.sin(rr[1])
                p = ti.math.vec3(p[0] * cp - p[1] * sp,
                                 p[0] * sp + p[1] * cp, p[2])
                cr = ti.cos(rr[2])
                sr = ti.sin(rr[2])
                p = ti.math.vec3(p[0], p[1] * cr - p[2] * sr,
                                 p[1] * sr + p[2] * cr)
                pos = p + pv
            # Squash & stretch: sq[0] along the direction of the hit
            # (any direction), sq[1] across it, about the ball's middle,
            # then moved so the touching side stays where it is. The
            # ball's spin turns through it, as in a real squeezed ball
            sq = owner_squash[frac_owner]
            if sq[0] != 1.0 or sq[1] != 1.0:
                pv2 = owner_rot_pivot[frac_owner]
                way = owner_squash_axis[frac_owner]
                q2 = pos - pv2
                pos = pv2 + owner_squash_shift[frac_owner] + q2 * sq[1] + way * (q2.dot(way) * (sq[0] - sq[1]))
        voxel_positions[idx] = pos + off
        voxel_colors[idx] = color
        if vtype == 23 or vtype == 24:  # SCORE_DIGIT_BLUE or SCORE_DIGIT_RED
            voxel_radii[idx] = VOXEL_RADIUS * 0.72
        elif simulation.beetle_owner(vtype) >= 0:
            # Beetle voxels: live size multiplier (BEETLE VOXEL SIZE slider).
            # Render-only — collisions use the grid, untouched
            voxel_radii[idx] = VOXEL_RADIUS * beetle_voxel_scale[None]
        else:
            voxel_radii[idx] = VOXEL_RADIUS


@ti.func
def _emit_skirts(open_side: ti.math.vec4, px: ti.math.vec4, py: ti.math.vec4, pz: ti.math.vec4, col: ti.math.vec3):
    """The skirt under a floor cell's top face, on its open sides (-x, +x, -z, +z). One loop: written out four times it took far longer to compile."""
    up = ti.math.vec3(0.0, 1.0, 0.0)
    ends_a = ti.math.ivec4(0, 2, 1, 3)
    ends_b = ti.math.ivec4(3, 1, 0, 2)
    for side in range(4):
        if open_side[side] > 0.0:
            a = ends_a[side]
            b = ends_b[side]
            qi = ti.atomic_add(num_floor_quads[None], 1)
            if qi < MAX_FLOOR_QUADS:
                base = qi * 4
                floor_vertices[base + 0] = ti.math.vec3(px[a], py[a] - SKIRT_DEPTH, pz[a])
                floor_vertices[base + 1] = ti.math.vec3(px[b], py[b] - SKIRT_DEPTH, pz[b])
                floor_vertices[base + 2] = ti.math.vec3(px[b], py[b], pz[b])
                floor_vertices[base + 3] = ti.math.vec3(px[a], py[a], pz[a])
                for v in range(4):
                    floor_normals[base + v] = up
                    floor_colors[base + v] = col


@ti.func
def _extract_cell(voxel_field: ti.template(), n_grid: ti.i32, use_mesh_floor: ti.i32, skip_floor: ti.i32, i: ti.i32, j: ti.i32, k: ti.i32, vtype: ti.i32):
    """One filled cell of the grid: a piece of the board -> its quads, anything else -> a ball to draw."""
    CONCRETE = ti.static(2)
    HALF = ti.static(0.5)
    world_x = float(i) - n_grid / 2.0
    world_y = float(j)
    world_z = float(k) - n_grid / 2.0
    color = get_voxel_color(vtype, world_x, world_z)

    if vtype == CONCRETE:
        # Check if floor voxel is inside or on the edge of the moving hole
        hp = hole_params[None]
        in_hole = 0
        is_hole_edge = 0
        # Pre-init corner positions (may be snapped for hole edge)
        c0x = world_x - HALF
        c0z = world_z - HALF
        c1x = world_x + HALF
        c1z = world_z - HALF
        c2x = world_x + HALF
        c2z = world_z + HALF
        c3x = world_x - HALF
        c3z = world_z + HALF
        hx_h = hp[0]
        hz_h = hp[1]
        hr_h = hp[2]
        r2_h = hr_h * hr_h
        c0_in = 0
        c1_in = 0
        c2_in = 0
        c3_in = 0
        if hr_h > 0.0:
            # Corner-based hole detection (smooth boundary)
            d0x = c0x - hx_h
            d0z = c0z - hz_h
            d1x = c1x - hx_h
            d1z = c1z - hz_h
            d2x = c2x - hx_h
            d2z = c2z - hz_h
            d3x = c3x - hx_h
            d3z = c3z - hz_h
            if d0x * d0x + d0z * d0z < r2_h:
                c0_in = 1
            if d1x * d1x + d1z * d1z < r2_h:
                c1_in = 1
            if d2x * d2x + d2z * d2z < r2_h:
                c2_in = 1
            if d3x * d3x + d3z * d3z < r2_h:
                c3_in = 1
            corners_in = c0_in + c1_in + c2_in + c3_in
            if corners_in == 4:
                in_hole = 1  # All corners inside — fully hidden
            elif corners_in > 0:
                is_hole_edge = 1  # Partial — snap inside corners
                if c0_in == 1:
                    dd = ti.sqrt(d0x * d0x + d0z * d0z)
                    if dd > 0.01:
                        c0x = hx_h + d0x / dd * hr_h
                        c0z = hz_h + d0z / dd * hr_h
                if c1_in == 1:
                    dd = ti.sqrt(d1x * d1x + d1z * d1z)
                    if dd > 0.01:
                        c1x = hx_h + d1x / dd * hr_h
                        c1z = hz_h + d1z / dd * hr_h
                if c2_in == 1:
                    dd = ti.sqrt(d2x * d2x + d2z * d2z)
                    if dd > 0.01:
                        c2x = hx_h + d2x / dd * hr_h
                        c2z = hz_h + d2z / dd * hr_h
                if c3_in == 1:
                    dd = ti.sqrt(d3x * d3x + d3z * d3z)
                    if dd > 0.01:
                        c3x = hx_h + d3x / dd * hr_h
                        c3z = hz_h + d3z / dd * hr_h
        # Board break mask check (grid-based broken floor)
        is_bb_edge = 0
        bb_mx = 0
        bb_px = 0
        bb_mz = 0
        bb_pz = 0
        if board_break_mask_active[None] == 1:
            if board_break_mask[i, k] != 0:
                in_hole = 1
                is_hole_edge = 0
            elif in_hole == 0 and is_hole_edge == 0:
                if board_break_mask[i - 1, k] != 0: bb_mx = 1
                if board_break_mask[i + 1, k] != 0: bb_px = 1
                if board_break_mask[i, k - 1] != 0: bb_mz = 1
                if board_break_mask[i, k + 1] != 0: bb_pz = 1
                if bb_mx + bb_px + bb_mz + bb_pz > 0:
                    is_bb_edge = 1
        if use_mesh_floor and terrain_floor_mode[None] == 1 and terrain_smooth[None] == 1:
            in_hole = 1    # smooth slopes: the merge and rim kernels draw all of the floor, its holes too
        if in_hole:
            pass  # Skip - floor voxel is inside the hole/break
        elif is_hole_edge and use_mesh_floor:
            # Emit snapped floor quad with round hole edge
            top_y_h = world_y + VOXEL_RADIUS
            up_h = ti.math.vec3(0.0, 1.0, 0.0)
            qi = ti.atomic_add(num_floor_quads[None], 1)
            if qi < MAX_FLOOR_QUADS:
                base = qi * 4
                floor_vertices[base + 0] = ti.math.vec3(c0x, top_y_h, c0z)
                floor_vertices[base + 1] = ti.math.vec3(c1x, top_y_h, c1z)
                floor_vertices[base + 2] = ti.math.vec3(c2x, top_y_h, c2z)
                floor_vertices[base + 3] = ti.math.vec3(c3x, top_y_h, c3z)
                for v in range(4):
                    floor_normals[base + v] = up_h
                    ci = i + (1 if v == 1 or v == 2 else 0)
                    ck = k + (1 if v == 2 or v == 3 else 0)
                    floor_colors[base + v] = stone_texture_color(color, ci, ck)
            # Bevel quads on sides facing the hole
            side_h = ti.math.vec4(0.0, 0.0, 0.0, 0.0)
            nmx_t = voxel_field[i - 1, j, k]
            npx_t = voxel_field[i + 1, j, k]
            nmz_t = voxel_field[i, j, k - 1]
            npz_t = voxel_field[i, j, k + 1]
            if nmx_t == CONCRETE and (world_x - 1.0 - hx_h) ** 2 + (world_z - hz_h) ** 2 < r2_h:
                side_h[0] = 1.0
            if npx_t == CONCRETE and (world_x + 1.0 - hx_h) ** 2 + (world_z - hz_h) ** 2 < r2_h:
                side_h[1] = 1.0
            if nmz_t == CONCRETE and (world_x - hx_h) ** 2 + (world_z - 1.0 - hz_h) ** 2 < r2_h:
                side_h[2] = 1.0
            if npz_t == CONCRETE and (world_x - hx_h) ** 2 + (world_z + 1.0 - hz_h) ** 2 < r2_h:
                side_h[3] = 1.0
            _emit_skirts(side_h, ti.math.vec4(c0x, c1x, c2x, c3x), ti.math.vec4(top_y_h, top_y_h, top_y_h, top_y_h),
                         ti.math.vec4(c0z, c1z, c2z, c3z), color * SKIRT_SHADE)
        elif is_bb_edge and use_mesh_floor:
            # Board break edge — emit top face quad + bevel on exposed sides
            top_y_bb = world_y + VOXEL_RADIUS
            up_bb = ti.math.vec3(0.0, 1.0, 0.0)
            qi_bb = ti.atomic_add(num_floor_quads[None], 1)
            if qi_bb < MAX_FLOOR_QUADS:
                base_bb = qi_bb * 4
                floor_vertices[base_bb + 0] = ti.math.vec3(c0x, top_y_bb, c0z)
                floor_vertices[base_bb + 1] = ti.math.vec3(c1x, top_y_bb, c1z)
                floor_vertices[base_bb + 2] = ti.math.vec3(c2x, top_y_bb, c2z)
                floor_vertices[base_bb + 3] = ti.math.vec3(c3x, top_y_bb, c3z)
                for v_bb in range(4):
                    floor_normals[base_bb + v_bb] = up_bb
                    ci_bb = i + (1 if v_bb == 1 or v_bb == 2 else 0)
                    ck_bb = k + (1 if v_bb == 2 or v_bb == 3 else 0)
                    floor_colors[base_bb + v_bb] = stone_texture_color(color, ci_bb, ck_bb)
            # Bevel quads on sides facing broken cells
            _emit_skirts(ti.math.vec4(bb_mx, bb_px, bb_mz, bb_pz), ti.math.vec4(c0x, c1x, c2x, c3x),
                         ti.math.vec4(top_y_bb, top_y_bb, top_y_bb, top_y_bb), ti.math.vec4(c0z, c1z, c2z, c3z), color * SKIRT_SHADE)
        elif use_mesh_floor and skip_floor:
            # Floor mesh cached — skip entirely
            pass
        elif use_mesh_floor:
            shape_mode = arena_shape_mode[None]
            if shape_mode > 0:
                # SDF snap mode — cache 4 cardinal neighbors
                n_mx = voxel_field[i - 1, j, k]
                n_px = voxel_field[i + 1, j, k]
                n_mz = voxel_field[i, j, k - 1]
                n_pz = voxel_field[i, j, k + 1]
                is_floor_mx = n_mx == CONCRETE
                is_floor_px = n_px == CONCRETE
                is_floor_mz = n_mz == CONCRETE
                is_floor_pz = n_pz == CONCRETE
                t_mx = -1
                t_px = -1
                t_mz = -1
                t_pz = -1
                if terrain_floor_mode[None] == 1:
                    # TERRAIN: a neighbor COLUMN with floor at any height
                    # is not an arena edge (stairs are not rims)
                    t_mx = _col_top_j(voxel_field, i - 1, k)
                    t_px = _col_top_j(voxel_field, i + 1, k)
                    t_mz = _col_top_j(voxel_field, i, k - 1)
                    t_pz = _col_top_j(voxel_field, i, k + 1)
                    is_floor_mx = t_mx >= 0
                    is_floor_px = t_px >= 0
                    is_floor_mz = t_mz >= 0
                    is_floor_pz = t_pz >= 0
                all_cardinal = is_floor_mx and is_floor_px and is_floor_mz and is_floor_pz

                top_y = world_y + VOXEL_RADIUS
                if terrain_floor_mode[None] == 1 and terrain_smooth[None] == 0:
                    # RISERS: one shaded side quad per step, on the side
                    # facing LOWER floor, down to that neighbor's top
                    r_col = color * SKIRT_SHADE
                    for rs in range(4):
                        nt = t_mx
                        if rs == 1:
                            nt = t_px
                        elif rs == 2:
                            nt = t_mz
                        elif rs == 3:
                            nt = t_pz
                        if 0 <= nt < j:
                            rbot = float(nt) + VOXEL_RADIUS
                            rqi = ti.atomic_add(num_floor_quads[None], 1)
                            if rqi < MAX_FLOOR_QUADS:
                                rb = rqi * 4
                                ax = world_x - HALF
                                az = world_z - HALF
                                bx = world_x - HALF
                                bz = world_z + HALF
                                rn = ti.math.vec3(-1.0, 0.0, 0.0)
                                if rs == 1:
                                    ax = world_x + HALF
                                    az = world_z + HALF
                                    bx = world_x + HALF
                                    bz = world_z - HALF
                                    rn = ti.math.vec3(1.0, 0.0, 0.0)
                                elif rs == 2:
                                    ax = world_x + HALF
                                    az = world_z - HALF
                                    bx = world_x - HALF
                                    bz = world_z - HALF
                                    rn = ti.math.vec3(0.0, 0.0, -1.0)
                                elif rs == 3:
                                    ax = world_x - HALF
                                    az = world_z + HALF
                                    bx = world_x + HALF
                                    bz = world_z + HALF
                                    rn = ti.math.vec3(0.0, 0.0, 1.0)
                                floor_vertices[rb + 0] = ti.math.vec3(ax, rbot, az)
                                floor_vertices[rb + 1] = ti.math.vec3(bx, rbot, bz)
                                floor_vertices[rb + 2] = ti.math.vec3(bx, top_y, bz)
                                floor_vertices[rb + 3] = ti.math.vec3(ax, top_y, az)
                                for rv in range(4):
                                    floor_normals[rb + rv] = rn
                                    floor_colors[rb + rv] = r_col
                up = ti.math.vec3(0.0, 1.0, 0.0)

                if terrain_floor_mode[None] == 1 and terrain_smooth[None] == 1:
                    pass  # SMOOTH terrain: emit_terrain_rim draws every non-interior cell
                elif all_cardinal:
                    # Check diagonals to distinguish fully-interior vs partial
                    n_mxmz = voxel_field[i - 1, j, k - 1]
                    n_pxmz = voxel_field[i + 1, j, k - 1]
                    n_pxpz = voxel_field[i + 1, j, k + 1]
                    n_mxpz = voxel_field[i - 1, j, k + 1]
                    all_diag = n_mxmz == CONCRETE and \
                               n_pxmz == CONCRETE and \
                               n_pxpz == CONCRETE and \
                               n_mxpz == CONCRETE
                    if terrain_floor_mode[None] == 1:
                        all_diag = (_col_top_j(voxel_field, i - 1, k - 1) >= 0 and
                                    _col_top_j(voxel_field, i + 1, k - 1) >= 0 and
                                    _col_top_j(voxel_field, i + 1, k + 1) >= 0 and
                                    _col_top_j(voxel_field, i - 1, k + 1) >= 0)
                    if all_diag:
                        pass  # Fully interior — merge kernel handles
                    else:
                        # Partial interior: diag-triggered snap, no bevel
                        qi = ti.atomic_add(num_floor_quads[None], 1)
                        if qi < MAX_FLOOR_QUADS:
                            base = qi * 4
                            for v in range(4):
                                corner_x = world_x + (-HALF if v == 0 or v == 3 else HALF)
                                corner_z = world_z + (-HALF if v == 0 or v == 1 else HALF)
                                n_diag = n_mxmz  # default (v==0)
                                if v == 1:
                                    n_diag = n_pxmz
                                elif v == 2:
                                    n_diag = n_pxpz
                                elif v == 3:
                                    n_diag = n_mxpz
                                if n_diag != CONCRETE:
                                    corner_ci = 2 * i + (-1 if v == 0 or v == 3 else 1)
                                    corner_ck = 2 * k + (-1 if v == 0 or v == 1 else 1)
                                    snapped = sdf_snap_corner_cached(corner_ci, corner_ck)
                                    corner_x = snapped[0]
                                    corner_z = snapped[1]
                                _vy = top_y
                                _vs = 1.0
                                floor_vertices[base + v] = ti.math.vec3(corner_x, _vy, corner_z)
                                floor_normals[base + v] = up
                                ci = i + (1 if v == 1 or v == 2 else 0)
                                ck = k + (1 if v == 2 or v == 3 else 0)
                                floor_colors[base + v] = stone_texture_color(color, ci, ck) * _vs
                            _fix_quad_order(base)
                else:
                        # Edge voxel: full snap + bevel (uses cached cardinals)
                        qi = ti.atomic_add(num_floor_quads[None], 1)
                        if qi < MAX_FLOOR_QUADS:
                            base = qi * 4
                            n_mxmz = voxel_field[i - 1, j, k - 1]
                            n_pxmz = voxel_field[i + 1, j, k - 1]
                            n_pxpz = voxel_field[i + 1, j, k + 1]
                            n_mxpz = voxel_field[i - 1, j, k + 1]

                            snap_x = ti.Vector([0.0, 0.0, 0.0, 0.0])
                            snap_y = ti.Vector([0.0, 0.0, 0.0, 0.0])
                            snap_z = ti.Vector([0.0, 0.0, 0.0, 0.0])

                            for v in range(4):
                                corner_x = world_x + (-HALF if v == 0 or v == 3 else HALF)
                                corner_z = world_z + (-HALF if v == 0 or v == 1 else HALF)
                                nc = is_floor_mx  # default (v==0)
                                nz_v = is_floor_mz
                                nd = n_mxmz == CONCRETE
                                if v == 1:
                                    nc = is_floor_px
                                    nz_v = is_floor_mz
                                    nd = n_pxmz == CONCRETE
                                elif v == 2:
                                    nc = is_floor_px
                                    nz_v = is_floor_pz
                                    nd = n_pxpz == CONCRETE
                                elif v == 3:
                                    nc = is_floor_mx
                                    nz_v = is_floor_pz
                                    nd = n_mxpz == CONCRETE
                                if not nc or not nz_v or not nd:
                                    corner_ci = 2 * i + (-1 if v == 0 or v == 3 else 1)
                                    corner_ck = 2 * k + (-1 if v == 0 or v == 1 else 1)
                                    snapped = sdf_snap_corner_cached(corner_ci, corner_ck)
                                    corner_x = snapped[0]
                                    corner_z = snapped[1]

                                _vy = top_y
                                _vs = 1.0
                                snap_x[v] = corner_x
                                snap_y[v] = _vy
                                snap_z[v] = corner_z
                                floor_vertices[base + v] = ti.math.vec3(corner_x, _vy, corner_z)
                                floor_normals[base + v] = up
                                ci = i + (1 if v == 1 or v == 2 else 0)
                                ck = k + (1 if v == 2 or v == 3 else 0)
                                floor_colors[base + v] = stone_texture_color(color, ci, ck) * _vs
                            _fix_quad_order(base)

                            # Bevel (skirt) quads — merged into floor mesh
                            # All bevels use downward normal so lighting is uniform (hides seams)
                            side_e = ti.math.vec4(0.0, 0.0, 0.0, 0.0)
                            if not is_floor_mx:
                                side_e[0] = 1.0
                            if not is_floor_px:
                                side_e[1] = 1.0
                            if not is_floor_mz:
                                side_e[2] = 1.0
                            if not is_floor_pz:
                                side_e[3] = 1.0
                            _emit_skirts(side_e, snap_x, snap_y, snap_z, color * SKIRT_SHADE)
            else:
                # Non-circle arena: original edge/interior logic
                is_edge = 0
                for di, dk in ti.static([(-1, 0), (1, 0), (0, -1), (0, 1)]):
                    ntype = voxel_field[i + di, j, k + dk]
                    if ntype != CONCRETE:
                        is_edge = 1
                if is_edge:
                    # Edge → sphere fallback
                    idx = ti.atomic_add(num_voxels[None], 1)
                    if idx < MAX_VOXELS:
                        voxel_positions[idx] = ti.math.vec3(world_x, world_y, world_z)
                        voxel_colors[idx] = color
                        voxel_radii[idx] = 0.47
                else:
                    # Check diagonals — fully interior skipped (merge kernel handles)
                    all_diag_nonsdf = 1
                    for di, dk in ti.static([(-1, -1), (1, -1), (1, 1), (-1, 1)]):
                        ntype2 = voxel_field[i + di, j, k + dk]
                        if ntype2 != CONCRETE:
                            all_diag_nonsdf = 0
                    if all_diag_nonsdf:
                        pass  # Fully interior — merge kernel handles
                    else:
                        # Partial interior → flat mesh quad
                        qi = ti.atomic_add(num_floor_quads[None], 1)
                        if qi < MAX_FLOOR_QUADS:
                            base = qi * 4
                            top_y = world_y + VOXEL_RADIUS
                            floor_vertices[base + 0] = ti.math.vec3(world_x - HALF, top_y, world_z - HALF)
                            floor_vertices[base + 1] = ti.math.vec3(world_x + HALF, top_y, world_z - HALF)
                            floor_vertices[base + 2] = ti.math.vec3(world_x + HALF, top_y, world_z + HALF)
                            floor_vertices[base + 3] = ti.math.vec3(world_x - HALF, top_y, world_z + HALF)
                            up = ti.math.vec3(0.0, 1.0, 0.0)
                            floor_normals[base + 0] = up
                            floor_normals[base + 1] = up
                            floor_normals[base + 2] = up
                            floor_normals[base + 3] = up
                            for v in range(4):
                                ci = i + (1 if v == 1 or v == 2 else 0)
                                ck = k + (1 if v == 2 or v == 3 else 0)
                                floor_colors[base + v] = stone_texture_color(color, ci, ck)
        else:
            # Old style: all floor as spheres
            idx = ti.atomic_add(num_voxels[None], 1)
            if idx < MAX_VOXELS:
                voxel_positions[idx] = ti.math.vec3(world_x, world_y, world_z)
                voxel_colors[idx] = color
                voxel_radii[idx] = VOXEL_RADIUS
    else:
        # Non-floor voxels → particle buffer (spheres); emit logic
        # shared with the dirty-region extract paths (ONE copy)
        _emit_nonfloor_voxel(vtype, world_x, world_y, world_z, color)


@ti.kernel
def extract_voxels(voxel_field: ti.template(), n_grid: ti.i32, use_mesh_floor: ti.i32, skip_floor: ti.i32,
                   j0: ti.i32, j1: ti.i32, floor_only: ti.i32):
    """Extract arena/beetle voxels into render buffer (split from megakernel for faster compilation).
    Rows j0 to j1 - 1 (1, GRID_H - 1 = all). floor_only: the board alone, the rest comes from the windows (a hazard changes the board every frame).
    Three plain loops, not one ndrange: with rows that are not fixed that one was 3 times slower."""
    for i in range(2, GRID_W - 2):
        for j in range(j0, j1):
            for k in range(2, GRID_W - 2):
                vtype = voxel_field[i, j, k]
                if vtype != 0 and vtype != 4 and (floor_only == 0 or vtype == 2):        # (empty, debris, the board)
                    _extract_cell(voxel_field, n_grid, use_mesh_floor, skip_floor, i, j, k, vtype)


# Rotation-residual smoothing: beetles/ball are STAMPED into the grid at a
# QUANTIZED rotation; the leftover angle (continuous render rotation minus
# stamped rotation) rotates each owner's voxels around its pivot here in the
# extract. Slow turns glide as a rigid body between stamp steps instead of
# re-snapping every voxel to the lattice each frame (rotation shimmer).
# [yaw, pitch, roll] residuals — beetles use yaw only; ball uses all three
owner_rot_residual = ti.Vector.field(3, dtype=ti.f32, shape=10)  # 0-3 beetles, 4 ball1, 5 ladybug, 6-7 balls 2-3 (MB2), 8 bomb, 9 UFO
owner_rot_pivot = ti.Vector.field(3, dtype=ti.f32, shape=10)
# Stamped (quantized) yaw per owner — the body frame the sheen pattern is
# anchored to (get_voxel_color). Beetle slots 0-3 only are written.
owner_stamp_yaw = ti.field(dtype=ti.f32, shape=10)

# Python-side staging for the owner transform fields. Writers (beetles, balls,
# bomb, ladybug, UFO) fill these numpy rows during the frame; ONE from_numpy
# per field flushes them before scene render. Replaces up to ~21 per-element
# Taichi field writes/frame at ~26us each (ball_perf_plan lesson, 2026-12-16).
# Rows persist across frames (never zeroed) — same semantics as the old
# element writes, where inactive owners kept their stale (harmless) values.
owner_frac_np = np.zeros((10, 3), dtype=np.float32)
owner_rot_residual_np = np.zeros((10, 3), dtype=np.float32)
owner_rot_pivot_np = np.zeros((10, 3), dtype=np.float32)
owner_stamp_yaw_np = np.zeros(10, dtype=np.float32)

@ti.kernel
def _upload_frame(a: ti.types.ndarray(), shadows: ti.i32):
    """Everything small the drawing needs, in ONE call: every call costs 0.2 - 0.3 ms however little it does, and these were three.
    Rows: 10 x (draw offset 3, left-over turn 3, pivot 3, yaw), then the shadow discs (x, z, radius), then the boxes (7 whole numbers, as bits)."""
    num_shadow_discs[None] = shadows
    ti.loop_config(serialize=True)   # one thread: waking them all costs more than the work
    for o in range(10):
        for c in range(3):
            owner_frac_offset[o][c] = a[o, c]
            owner_rot_residual[o][c] = a[o, 3 + c]
            owner_rot_pivot[o][c] = a[o, 6 + c]
        owner_stamp_yaw[o] = a[o, 9]
    ti.loop_config(serialize=True)
    for d in range(shadows):
        shadow_disc_params[d] = [a[10 + d, 0], a[10 + d, 1], a[10 + d, 2]]
    ti.loop_config(serialize=True)
    for b in range(MAX_DYN_BOXES):
        for c in range(7):
            dyn_box_data[b, c] = ti.bit_cast(a[10 + MAX_SHADOW_DISCS + b, c], ti.i32)


_frame_np = np.zeros((10 + MAX_SHADOW_DISCS + MAX_DYN_BOXES, 10), dtype=np.float32)


@ti.kernel
def upload_owner_frac(frac: ti.types.ndarray()):
    """Only the draw offsets (10 x 3 float32)."""
    ti.loop_config(serialize=True)
    for o in range(10):
        for c in range(3):
            owner_frac_offset[o][c] = frac[o, c]


def flush_frame_data():
    """Once a frame, after set_num_shadows and set_dynamic_boxes, before render()."""
    a = _frame_np
    a[:10, 0:3], a[:10, 3:6], a[:10, 6:9], a[:10, 9] = owner_frac_np, owner_rot_residual_np, owner_rot_pivot_np, owner_stamp_yaw_np
    a[10:10 + MAX_SHADOW_DISCS, :3] = _shadow_np
    a.view(np.int32)[10 + MAX_SHADOW_DISCS:, :7] = _dyn_box_np
    _upload_frame(a, _shadow_count)

# Squash & stretch (ball bounce): applied in the FLOAT extract stage, so the
# deformation is sub-voxel smooth — the stamped grid stays a perfect sphere.
# [along the hit, across it, unused] scale, 1 = none
owner_squash = ti.Vector.field(3, dtype=ti.f32, shape=10)
owner_squash_axis = ti.Vector.field(3, dtype=ti.f32, shape=10)    # direction of the hit, length 1
owner_squash_shift = ti.Vector.field(3, dtype=ti.f32, shape=10)   # how far the middle moves (the touching side stays)
for _sq_i in range(10):
    owner_squash[_sq_i] = [1.0, 1.0, 1.0]

# Beetle respawn-assembly flight particles: FLOAT positions so the voxel rain
# glides instead of ticking cell-to-cell on the integer grid (the old path
# stamped assembly voxels into voxel_type each frame — visibly choppy at the
# slow flight speeds). Filled per frame by beetle_physics' per-slot assembly
# kernels; count reset each frame by the caller. Drawn through the existing
# shared particle buffer: no new draw call, no new GGUI upload.
MAX_ASSEMBLY_PARTICLES = 8000  # 4 slots x MAX_BODY_VOXELS(2000)
num_assembly_particles = ti.field(ti.i32, shape=())
assembly_pt_pos = ti.Vector.field(3, dtype=ti.f32, shape=MAX_ASSEMBLY_PARTICLES)
assembly_pt_color = ti.Vector.field(3, dtype=ti.f32, shape=MAX_ASSEMBLY_PARTICLES)

_owner_squash_sent = {}


def set_owner_squash(slot, along, across, axis=(0.0, 1.0, 0.0), shift=(0.0, 0.0, 0.0)):
    """Bounce squash of a ball-like owner, written only when it changes (three field writes
    per ball per frame, almost always 1, 1)."""
    v = (along, across, axis, shift)
    if _owner_squash_sent.get(slot) == v:
        return
    _owner_squash_sent[slot] = v
    owner_squash[slot] = [along, across, 1.0]
    owner_squash_axis[slot] = axis
    owner_squash_shift[slot] = shift


@ti.kernel
def extract_particles():
    """Extract debris, spray, silk, projectiles, background into render buffer."""
    # ===== Beetle assembly flight particles (respawn voxel rain) =====
    asm_count = ti.min(num_assembly_particles[None], MAX_ASSEMBLY_PARTICLES)
    for aidx in range(asm_count):
        asm_write = ti.atomic_add(num_voxels[None], 1)
        if asm_write < MAX_VOXELS:
            voxel_positions[asm_write] = assembly_pt_pos[aidx]
            voxel_colors[asm_write] = assembly_pt_color[aidx]
            # Flying respawn voxels BECOME the beetle — match its voxel size
            voxel_radii[asm_write] = VOXEL_RADIUS * beetle_voxel_scale[None]

    # ===== PHASE 2: Extract debris particles =====
    debris_count = simulation.num_debris[None]
    debris_check = ti.min(debris_count, MAX_DEBRIS_CHECK)

    for idx in range(debris_check):
        if simulation.debris_active[idx] == 0:
            continue

        write_idx = ti.atomic_add(num_voxels[None], 1)
        if write_idx < MAX_VOXELS:
            voxel_positions[write_idx] = simulation.debris_pos[idx]
            base_color = simulation.debris_material[idx]
            lifetime = simulation.debris_lifetime[idx]

            # Per-particle radius: use custom if set, otherwise default
            base_radius = simulation.debris_radius[idx]
            if base_radius < 0.01:
                base_radius = DEBRIS_RADIUS

            if lifetime < 0.4:
                t = lifetime / 0.4
                alpha = ti.max(t * t, 0.0)
                fade_target = base_color * 0.3 + ti.math.vec3(0.7, 0.7, 0.7)
                if simulation.debris_glow[idx] == 1:
                    # Weapon-hit explosion: keep full color to death (the grey
                    # dust-fade was washing the neon out), dissolve by shrink only
                    voxel_colors[write_idx] = base_color
                else:
                    voxel_colors[write_idx] = base_color * alpha + fade_target * (1.0 - alpha)
                voxel_radii[write_idx] = base_radius * (0.3 + 0.7 * t)
            else:
                voxel_colors[write_idx] = base_color
                voxel_radii[write_idx] = base_radius

    # ===== PHASE 3: Extract spray particles =====
    spray_count = simulation.num_spray[None]
    spray_check = ti.min(spray_count, MAX_SPRAY_CHECK)

    if spray_check > 0:
        for idx in range(spray_check):
            if simulation.spray_active[idx] == 0:
                continue

            write_idx = ti.atomic_add(num_voxels[None], 1)
            if write_idx < MAX_VOXELS:
                voxel_positions[write_idx] = simulation.spray_pos[idx]
                base_color = simulation.spray_color[idx]
                lifetime = simulation.spray_lifetime[idx]

                is_venom = base_color[0] > base_color[1]
                alpha = 1.0
                if lifetime < 0.3:
                    alpha = lifetime / 0.3

                glow = 1.0
                if is_venom:
                    glow = 1.3 + 0.4 * ti.sin(lifetime * 20.0)

                voxel_colors[write_idx] = base_color * alpha * glow
                voxel_radii[write_idx] = DEBRIS_RADIUS

    # ===== PHASE 4: Extract silk particles =====
    SILK_FADE_TIME = ti.static(2.0)
    SILK_EMISSIVE_VAL = silk_emissive[None]
    SILK_RADIUS = ti.static(DEBRIS_RADIUS * 1.44)

    silk_count = simulation.num_silk[None]
    silk_check = ti.min(silk_count, MAX_SILK_CHECK)

    if silk_check > 0:
        for idx in range(silk_check):
            if simulation.silk_active[idx] == 0:
                continue

            lifetime = simulation.silk_lifetime[idx]
            write_idx = ti.atomic_add(num_voxels[None], 1)
            if write_idx < MAX_VOXELS:
                voxel_positions[write_idx] = simulation.silk_pos[idx]
                base_color = simulation.silk_color[idx]

                pulse = 1.0
                if simulation.silk_stuck[idx] >= 1:
                    pulse = 1.0 + 0.08 * ti.sin(lifetime * 12.0)

                voxel_colors[write_idx] = base_color * pulse * SILK_EMISSIVE_VAL

                if lifetime < SILK_FADE_TIME:
                    t = lifetime / SILK_FADE_TIME
                    voxel_radii[write_idx] = SILK_RADIUS * t
                else:
                    voxel_radii[write_idx] = SILK_RADIUS

    # ===== PHASE 5: Extract projectiles =====
    PROJECTILE_RADIUS = ti.static(0.8)

    for idx in range(simulation.MAX_PROJECTILES):
        if simulation.projectile_active[idx] == 1:
            write_idx = ti.atomic_add(num_voxels[None], 1)
            if write_idx < MAX_VOXELS:
                voxel_positions[write_idx] = simulation.projectile_pos[idx]
                voxel_colors[write_idx] = ti.math.vec3(1.0, 1.0, 0.0)
                voxel_radii[write_idx] = PROJECTILE_RADIUS

    # ===== PHASE 6: Extract background voxels from cache =====
    if simulation.bg_theme_active[None] > 0:
        bg_vis = simulation.num_visible_bg[None]
        for idx in range(bg_vis):
            write_idx = ti.atomic_add(num_voxels[None], 1)
            if write_idx < MAX_VOXELS:
                voxel_positions[write_idx] = simulation.bg_cache_positions[idx]
                voxel_colors[write_idx] = simulation.bg_cache_colors[idx]
                voxel_radii[write_idx] = simulation.bg_cache_radii[idx]

@ti.kernel
def init_gradient_background():
    """Initialize gradient background (forest pit atmosphere)"""
    # Top color - forest canopy
    top_color = ti.math.vec3(0.22, 0.42, 0.32)
    # Bottom color - darker forest floor (creates depth)
    bottom_color = ti.math.vec3(0.10, 0.22, 0.14)

    # First triangle: bottom-left, bottom-right, top-left
    gradient_positions[0] = ti.math.vec2(0.0, 0.0)
    gradient_colors[0] = bottom_color

    gradient_positions[1] = ti.math.vec2(1.0, 0.0)
    gradient_colors[1] = bottom_color

    gradient_positions[2] = ti.math.vec2(0.0, 1.0)
    gradient_colors[2] = top_color

    # Second triangle: bottom-right, top-right, top-left
    gradient_positions[3] = ti.math.vec2(1.0, 0.0)
    gradient_colors[3] = bottom_color

    gradient_positions[4] = ti.math.vec2(1.0, 1.0)
    gradient_colors[4] = top_color

    gradient_positions[5] = ti.math.vec2(0.0, 1.0)
    gradient_colors[5] = top_color

class Camera:
    """Free-flying FPS camera - fly anywhere, look anywhere"""
    def __init__(self):
        import math

        # Camera position in world space (can be anywhere)
        self.pos_x = 0.0
        self.pos_y = 40.0  # Start at eye level above cathedral
        self.pos_z = -100.0  # Start back from cathedral

        # Camera orientation (Euler angles in degrees)
        self.yaw = 0.0  # Face forward toward cathedral
        self.pitch = 0.0  # Vertical rotation (up/down)

        # Movement speed
        self.move_speed = 30.0  # Units per second
        self.look_sensitivity = 0.15  # Mouse sensitivity

        # Mouse tracking
        self.last_mouse_x = None
        self.last_mouse_y = None
        self.mouse_captured = False

        # OPTIMIZATION: Cached key light position (only recalculate on camera rotation)
        self.cached_yaw = None
        self.cached_key_light_pos = None

    def get_forward_vector(self):
        """Get forward direction based on yaw and pitch"""
        import math
        yaw_rad = math.radians(self.yaw)
        pitch_rad = math.radians(self.pitch)

        # Forward vector (where camera is looking)
        forward_x = math.cos(pitch_rad) * math.sin(yaw_rad)
        forward_y = math.sin(pitch_rad)
        forward_z = math.cos(pitch_rad) * math.cos(yaw_rad)

        return (forward_x, forward_y, forward_z)

    def get_right_vector(self):
        """Get right direction (perpendicular to forward on XZ plane)"""
        import math
        yaw_rad = math.radians(self.yaw)
        # Right is perpendicular to forward, ignoring pitch
        right_x = math.cos(yaw_rad)
        right_y = 0.0
        right_z = -math.sin(yaw_rad)
        return (right_x, right_y, right_z)

    def get_up_vector(self):
        """Get up direction - always world up (positive Y)"""
        return (0.0, 1.0, 0.0)

    def get_position(self):
        """Return current camera position"""
        return (self.pos_x, self.pos_y, self.pos_z)

    def get_lookat(self):
        """Point camera is looking at (position + forward)"""
        forward = self.get_forward_vector()
        return (
            self.pos_x + forward[0],
            self.pos_y + forward[1],
            self.pos_z + forward[2]
        )

def setup_camera(camera, scene):
    """Configure camera for the scene"""
    pos = camera.get_position()
    lookat = camera.get_lookat()
    up = camera.get_up_vector()

    # Create ti.ui.Camera with the correct parameters
    cam = ti.ui.Camera()
    cam.position(*pos)
    cam.lookat(*lookat)
    cam.up(*up)
    scene.set_camera(cam)

def render(camera, canvas, scene, voxel_field, n_grid, dynamic_lighting=True, spotlight_pos=None, spotlight_strength=0.55, base_light_brightness=1.0, front_light_strength=0.5, floor_y=1.0):
    """
    Render voxels using Taichi GPU renderer

    Args:
        canvas: Taichi canvas
        scene: Taichi 3D scene
        voxel_field: Voxel data field
        n_grid: Grid size
        dynamic_lighting: If True, key light follows camera angle for cinematic effect
        spotlight_pos: (x, y, z) tuple for spotlight position above beetles (optional)
        spotlight_strength: Intensity of spotlight (default 0.55)
        base_light_brightness: Brightness multiplier for all non-spotlight lights (default 1.0)
        front_light_strength: DEPRECATED - no longer used (kept for API compatibility)
    """
    import math
    import time

    # === RENDER TIMING (for performance analysis) ===
    _t0 = time.perf_counter()

    # OPTIMIZATION: Gradient background removed - each GPU call costs ~15 FPS on integrated GPUs
    # Background color now comes from ambient light + scene clearing
    _t1 = time.perf_counter()

    # Extract voxels (arena/beetles) and particles (debris/spray/silk/projectiles/bg)
    # Split into 2 kernels for faster compilation (~60s each vs ~120s monolithic)
    global floor_cache_valid, cached_floor_count
    global static_index_valid, static_index_overflow, _static_index_count
    global _audit_frame_no, _audit_mismatch_count
    global floor_tier_small, _small_copy_dirty, floor_tier, _med_copy_dirty, _large_copy_dirty, _net_first_quad, _rim_first_quad
    num_voxels[None] = 0  # Reset counter
    use_mesh = 1 if mesh_floor_enabled else 0
    skip_floor = 0
    if use_mesh and floor_cache_valid and not ice_active and not hole_active and not board_break_active:
        # Floor mesh cached — skip floor extraction, reuse cached floor fields
        skip_floor = 1
    else:
        num_floor_quads[None] = 0  # Reset floor mesh counter (rebuilding)

    # Dirty-region path (plans/dirty_region_plan.md): static index + dynamic
    # windows instead of the 1.52M-cell full scan, when the caller has supplied
    # window boxes this frame. While ice / hole / board-break change the board
    # every frame, only the board is rebuilt (below), the rest comes from the
    # windows too (the full scan for it cost 3.5 ms a frame). A new arena's
    # first frame: full scan.
    hazard_floor = skip_floor == 0 and use_mesh and (ice_active or hole_active or board_break_active)
    new_path = (dirty_extract_mode != 'off' and (skip_floor == 1 or hazard_floor)
                and not static_index_overflow and _dyn_box_count > 0)
    if new_path and not static_index_valid:
        _static_index_count = build_static_index(voxel_field)
        static_index_valid = True
        if _static_index_count > MAX_STATIC_INDEX:
            static_index_overflow = True
            new_path = False
            print(f"[Extract] WARNING: static index overflow ({_static_index_count} > {MAX_STATIC_INDEX}) — dirty-region extract disabled, using full scan")
    if new_path and hazard_floor and not (terrain_smooth_py and _terrain_mode_py):       # (smooth slopes: the merge and rim kernels below draw all of it)
        _rows = (1, GRID_H - 1) if _terrain_mode_py else (33, 34)                               # (flat: the board is one row)
        extract_voxels(voxel_field, n_grid, use_mesh, 0, *_rows, 1)
    if new_path:
        if dirty_extract_mode == 'audit':
            _audit_frame_no += 1
            if _static_index_count > 0:
                emit_static_index(voxel_field, n_grid, _audit_frame_no)
            if _dyn_box_slices > 0:
                emit_dynamic_windows(voxel_field, n_grid, _dyn_box_count,
                                     _dyn_box_slices, _audit_frame_no)
            extract_checksum()
            new_count = num_voxels[None]
            new_cs = [checksum_out[0], checksum_out[1], checksum_out[2]]
            new_quads = num_floor_quads[None]
            if skip_floor == 0:
                num_floor_quads[None] = 0
            # Reference pass (old full scan) — ALSO what gets rendered in
            # audit mode, so visuals stay reference while the machine compares
            num_voxels[None] = 0
            extract_voxels(voxel_field, n_grid, use_mesh, skip_floor, 1, GRID_H - 1, 0)
            extract_checksum()
            old_count = num_voxels[None]
            old_cs = [checksum_out[0], checksum_out[1], checksum_out[2]]
            if (new_count != old_count or new_quads != num_floor_quads[None]
                    or any(abs(a - b) > 0.01 for a, b in zip(new_cs, old_cs))):
                _audit_mismatch_count += 1
                if _audit_mismatch_count <= 20:
                    _lines = [f"[ExtractAudit] MISMATCH #{_audit_mismatch_count} frame {_audit_frame_no}: "
                              f"count new={new_count} old={old_count}, "
                              f"possum new={new_cs[0]:.3f} old={old_cs[0]:.3f}, "
                              f"colsum new={new_cs[1]:.3f} old={old_cs[1]:.3f}, "
                              f"floor quads new={new_quads} old={num_floor_quads[None]}"]
                    audit_find_uncovered(voxel_field, _audit_frame_no)
                    n_rep = min(num_audit_report[None], MAX_AUDIT_REPORT)
                    rep = audit_report.to_numpy()
                    for r in range(n_rep):
                        i, j, k, vt = rep[r]
                        _lines.append(f"[ExtractAudit]   uncovered cell ({i},{j},{k}) vtype={vt} "
                                      f"world=({i - GRID_MID},{j},{k - GRID_MID})")
                    if n_rep == 0:
                        _lines.append("[ExtractAudit]   (no uncovered cells — mismatch is emit-side: "
                                      "double-emit or classification drift, not a window gap)")
                    if _audit_mismatch_count == 20:
                        _lines.append("[ExtractAudit] 20 mismatches — suppressing further reports this run")
                    for _ln in _lines:
                        print(_ln)
                    try:  # console output is lost on double-click launches — keep a file copy
                        with open("extract_audit.log", "a") as _f:
                            _f.write("\n".join(_lines) + "\n")
                    except OSError:
                        pass
        else:
            if _static_index_count > 0:
                emit_static_index(voxel_field, n_grid, -1)
            if _dyn_box_slices > 0:
                emit_dynamic_windows(voxel_field, n_grid, _dyn_box_count,
                                     _dyn_box_slices, -1)
    else:
        extract_voxels(voxel_field, n_grid, use_mesh, skip_floor, 1, GRID_H - 1, 0)
    extract_particles()
    _t_merge0 = time.perf_counter()
    if use_mesh and not skip_floor:
        _net_first_quad = _rim_first_quad = None
        if terrain_smooth_py and _terrain_mode_py:
            mark_open_columns()
            fill_terrain_corners(voxel_field, n_grid)
            merge_terrain_smooth(voxel_field, n_grid)
            merge_terrain_rects(voxel_field, n_grid)
            emit_terrain_rim(voxel_field, n_grid)
            if goal_tint_on[None] == 1:
                tint_goal_floor()
                net = goal_net_cords()
                _net_first_quad = num_floor_quads[None]
                emit_goal_net(net[0], net[1], len(net[0]) // 4)
                net = rim_net_cords()
                _rim_first_quad = num_floor_quads[None]
                emit_goal_net(net[0], net[1], len(net[0]) // 4)
        else:
            merge_interior_floor(voxel_field, n_grid, 33)
    _t_merge1 = time.perf_counter()
    if use_mesh and not floor_cache_valid:
        # Cache the freshly-built floor mesh count (fill + edge + bevel + merged quads)
        cached_floor_count = num_floor_quads[None]
        floor_cache_valid = True
        if cached_floor_count >= MAX_FLOOR_QUADS:
            print(f"[Renderer] WARNING: floor quad overflow ({cached_floor_count} >= {MAX_FLOOR_QUADS}) - floor may have holes, raise MAX_FLOOR_QUADS")
        # Floor mesh tier pick (floor_mesh_tier_plan.md): the baked arena's
        # quad count is now known — draw from the small fields if it fits
        # Arena Watch: every floor bake (time, quads, tier) — a bake with a
        # suspiciously low count = the "invisible arena" smoking gun
        floor_bake_log.append((time.perf_counter(), int(cached_floor_count),
                               pick_floor_tier(cached_floor_count)))
        if len(floor_bake_log) > 20:
            floor_bake_log.pop(0)

    # Any frame that rebuilt floor quads wrote the BIG fields — the SMALL
    # copy is stale until re-copied on the next cached (skip_floor) frame.
    # This also self-heals a hypothetical missed invalidation: SMALL can
    # never be drawn with data older than the latest rebuild.
    if use_mesh and not skip_floor:
        _small_copy_dirty = True
        _med_copy_dirty = True
        _large_copy_dirty = True
    # 3 TIERS (2026-12-23): EVERY frame draws the smallest tier that holds this
    # frame's floor - rebuild frames too (a moving hole/ice rebuilds each frame:
    # drawing them from BIG would make the 8000 cap cost on every arena). The
    # copy into the tier happens right after the build, so it is never stale.
    _fq_now = cached_floor_count if (floor_cache_valid and skip_floor == 1) else num_floor_quads[None]
    floor_tier = pick_floor_tier(_fq_now) if use_mesh else 'BIG'
    floor_tier_small = floor_tier == 'SMALL'
    draw_small_tier = floor_tier == 'SMALL'
    draw_med_tier = floor_tier == 'MED'
    draw_large_tier = floor_tier == 'LARGE'
    if draw_small_tier and _small_copy_dirty:
        copy_floor_block_to_small(_fq_now)
        _small_copy_dirty = False
    if draw_med_tier and _med_copy_dirty:
        copy_floor_block_to_med(_fq_now)
        _med_copy_dirty = False
    if draw_large_tier and _large_copy_dirty:
        copy_floor_block_to_large(_fq_now)
        _large_copy_dirty = False

    _t2 = time.perf_counter()

    # Set up camera
    setup_camera(camera, scene)

    # OPTIMIZED LIGHTING: Reduced from 5-6 point_light calls to 2-3
    # Each point_light() call has ~15 FPS overhead on integrated GPUs
    # Removed: fill light, front light. Boosted: ambient for even coverage
    b = base_light_brightness

    # Main overhead light - centered above arena for even coverage
    scene.point_light(pos=(0, 120, 0), color=(0.66 * b, 0.65 * b, 0.62 * b))

    # Secondary light - slight offset for depth, but mostly overhead to avoid uneven sides
    if dynamic_lighting:
        if camera.yaw != camera.cached_yaw:
            # Gentle offset from camera angle (reduced from 100 to 30 distance, higher up)
            key_angle = math.radians(camera.yaw) + math.radians(30)
            key_x = math.cos(key_angle) * 30
            key_z = math.sin(key_angle) * 30
            camera.cached_key_light_pos = (key_x, 110, key_z)
            camera.cached_yaw = camera.yaw

        scene.point_light(pos=camera.cached_key_light_pos, color=(0.36 * b, 0.34 * b, 0.30 * b))
    else:
        scene.point_light(pos=(20, 110, -20), color=(0.36 * b, 0.34 * b, 0.30 * b))

    # Spotlight above beetles - follows the action (conditional, only when needed)
    if spotlight_pos is not None:
        spot_x, spot_y, spot_z = spotlight_pos
        scene.point_light(pos=(spot_x, spot_y, spot_z), color=(spotlight_strength * 1.15, spotlight_strength, spotlight_strength * 0.85))

    # Ambient light for even base illumination (AMBIENT_BASE — the sky dome
    # bake divides by this exact value, keep them in sync)
    scene.ambient_light((AMBIENT_BASE[0] * b, AMBIENT_BASE[1] * b, AMBIENT_BASE[2] * b))

    _t5 = time.perf_counter()

    # Sky dome color re-bake (biome toggle or brightness change only). The
    # dome DRAW is merged into the floor mesh call below — zero extra calls.
    if sky_dome_enabled and abs(b - _dome_baked_b) > 0.01:
        _bake_dome_albedo(b)

    # Render non-floor particles as spheres
    # (beetles, steel, goals, debris, spray, silk, projectiles, etc.)
    # Clamp: the atomic counter keeps counting past MAX_VOXELS even though
    # writes are guarded — an unclamped index_count would overrun the buffer
    count = min(num_voxels[None], MAX_VOXELS)
    _t_particles0 = time.perf_counter()
    _particles_small = count <= SMALL_VOXELS
    if count > 0:
        if _particles_small:
            # SMALL TIER: copy head, upload 6000 slots instead of 16000
            copy_voxels_to_small(count)
            scene.particles(
                voxel_positions_small,
                radius=VOXEL_RADIUS,
                per_vertex_color=voxel_colors_small,
                per_vertex_radius=voxel_radii_small,
                index_count=count
            )
        else:
            scene.particles(
                voxel_positions,
                radius=VOXEL_RADIUS,  # Fallback radius (per_vertex_radius overrides this)
                per_vertex_color=voxel_colors,
                per_vertex_radius=voxel_radii,  # Mixed sizes: 0.37 voxels, 0.25 debris/spray/silk, 0.8 projectiles
                index_count=count
            )
    _t_particles1 = time.perf_counter()

    # Build shadow discs into the ACTIVE tier's floor-field tail BEFORE the
    # merged mesh call. Runs even at disc_count 0 — it also collapses unused
    # disc slots to degenerate points so the fixed shadow block draws nothing.
    disc_count = _shadow_count
    _t_shadow0 = time.perf_counter()
    if draw_small_tier:
        build_shadow_discs(float(floor_y), voxel_field, n_grid, use_mesh,
                           floor_small_vertices, floor_small_normals,
                           floor_small_colors, SHADOW_VERT_BASE_SMALL)
    elif draw_med_tier:
        build_shadow_discs(float(floor_y), voxel_field, n_grid, use_mesh,
                           floor_med_vertices, floor_med_normals,
                           floor_med_colors, SHADOW_VERT_BASE_MED)
    elif draw_large_tier:
        build_shadow_discs(float(floor_y), voxel_field, n_grid, use_mesh,
                           floor_large_vertices, floor_large_normals,
                           floor_large_colors, SHADOW_VERT_BASE_LARGE)
    else:
        build_shadow_discs(float(floor_y), voxel_field, n_grid, use_mesh,
                           floor_vertices, floor_normals,
                           floor_colors, SHADOW_VERT_BASE)
    _t_shadow1 = time.perf_counter()

    # Floor quads + sky dome + shadow discs in ONE scene.mesh call — each
    # extra call costs ~2ms fixed on iGPUs (dome merged 2026-07-08, shadows
    # merged 2026-07-24, perf_plan.md candidate #2). Index layout:
    # [dome?][shadow fixed-size][floor variable tail]. GGUI uploads FULL
    # field capacity per call, so cached arenas that fit draw from the
    # SMALL tier fields (~267KB vs ~600KB — floor_mesh_tier_plan.md).
    floor_count = 0
    _t_mesh0 = time.perf_counter()
    if mesh_floor_enabled:
        floor_count = cached_floor_count if floor_cache_valid else num_floor_quads[None]
        if draw_small_tier:
            floor_count = min(floor_count, SMALL_FLOOR_QUADS)
            if sky_dome_enabled:
                scene.mesh(floor_small_vertices, indices=_dome_shadow_floor_indices_small_np,
                           normals=floor_small_normals,
                           per_vertex_color=floor_small_colors, two_sided=False,
                           vertex_count=SMALL_TOTAL_MESH_VERTS,
                           index_count=SKY_DOME_INDEX_COUNT + MAX_SHADOW_INDICES + floor_count * 6)
            elif floor_count > 0 or disc_count > 0:
                scene.mesh(floor_small_vertices, indices=_shadow_floor_indices_small_np,
                           normals=floor_small_normals,
                           per_vertex_color=floor_small_colors, two_sided=False,
                           vertex_count=SMALL_TOTAL_MESH_VERTS,
                           index_count=MAX_SHADOW_INDICES + floor_count * 6)
        elif draw_med_tier:
            floor_count = min(floor_count, MED_FLOOR_QUADS)
            if sky_dome_enabled:
                scene.mesh(floor_med_vertices, indices=_dome_shadow_floor_indices_med_np,
                           normals=floor_med_normals,
                           per_vertex_color=floor_med_colors, two_sided=False,
                           vertex_count=MED_TOTAL_MESH_VERTS,
                           index_count=SKY_DOME_INDEX_COUNT + MAX_SHADOW_INDICES + floor_count * 6)
            elif floor_count > 0 or disc_count > 0:
                scene.mesh(floor_med_vertices, indices=_shadow_floor_indices_med_np,
                           normals=floor_med_normals,
                           per_vertex_color=floor_med_colors, two_sided=False,
                           vertex_count=MED_TOTAL_MESH_VERTS,
                           index_count=MAX_SHADOW_INDICES + floor_count * 6)
        elif draw_large_tier:
            floor_count = min(floor_count, LARGE_FLOOR_QUADS)
            if sky_dome_enabled:
                scene.mesh(floor_large_vertices, indices=_dome_shadow_floor_indices_large_np,
                           normals=floor_large_normals,
                           per_vertex_color=floor_large_colors, two_sided=False,
                           vertex_count=LARGE_TOTAL_MESH_VERTS,
                           index_count=SKY_DOME_INDEX_COUNT + MAX_SHADOW_INDICES + floor_count * 6)
            elif floor_count > 0 or disc_count > 0:
                scene.mesh(floor_large_vertices, indices=_shadow_floor_indices_large_np,
                           normals=floor_large_normals,
                           per_vertex_color=floor_large_colors, two_sided=False,
                           vertex_count=LARGE_TOTAL_MESH_VERTS,
                           index_count=MAX_SHADOW_INDICES + floor_count * 6)
        else:
            floor_count = min(floor_count, MAX_FLOOR_QUADS)  # same buffer-overrun guard
            if sky_dome_enabled:
                scene.mesh(floor_vertices, indices=_dome_shadow_floor_indices_np, normals=floor_normals,
                           per_vertex_color=floor_colors, two_sided=False,
                           vertex_count=TOTAL_MESH_VERTS,
                           index_count=SKY_DOME_INDEX_COUNT + MAX_SHADOW_INDICES + floor_count * 6)
            elif floor_count > 0 or disc_count > 0:
                scene.mesh(floor_vertices, indices=_shadow_floor_indices_np, normals=floor_normals,
                           per_vertex_color=floor_colors, two_sided=False,
                           vertex_count=TOTAL_MESH_VERTS,
                           index_count=MAX_SHADOW_INDICES + floor_count * 6)
    elif sky_dome_enabled:
        # Sphere-floor fallback: no floor mesh call to ride; dome+shadows share one
        scene.mesh(floor_vertices, indices=_dome_shadow_indices_np, normals=floor_normals,
                   per_vertex_color=floor_colors, two_sided=False,
                   vertex_count=TOTAL_MESH_VERTS,
                   index_count=SKY_DOME_INDEX_COUNT + MAX_SHADOW_INDICES)
    elif disc_count > 0:
        # Sphere floor, no dome: shadows pay their own call (legacy config)
        scene.mesh(floor_vertices, indices=_shadow_indices_np, normals=floor_normals,
                   per_vertex_color=floor_colors, two_sided=False,
                   vertex_count=TOTAL_MESH_VERTS,
                   index_count=MAX_SHADOW_INDICES)
    _t_mesh1 = time.perf_counter()

    if (_t_merge1 - _t_merge0) > 1.0 or (_t_particles1 - _t_particles0) > 1.0 or (_t_mesh1 - _t_mesh0) > 1.0 or (_t_shadow1 - _t_shadow0) > 1.0:
        print(f"[Timing] render() breakdown: merge={(_t_merge1 - _t_merge0):.2f}s particles={(_t_particles1 - _t_particles0):.2f}s mesh={(_t_mesh1 - _t_mesh0):.2f}s shadow={(_t_shadow1 - _t_shadow0):.2f}s")

    _t6 = time.perf_counter()

    # === STORE RENDER TIMING FOR ANALYSIS ===
    # Store timing breakdown in module-level dict for access from main loop
    global _render_timing
    _render_timing = {
        'extract_all': (_t2 - _t1) * 1000,  # Megakernel: voxels + debris + spray + silk + projectiles
        'lighting_setup': (_t5 - _t2) * 1000,
        'scene_draw': (_t6 - _t5) * 1000,  # particles + mesh
        'particles_draw': (_t_particles1 - _t_particles0) * 1000,  # scene.particles (uploads voxel fields)
        'floor_mesh_draw': (_t_mesh1 - _t_mesh0) * 1000,  # scene.mesh floor+dome+shadows (uploads floor fields)
        'shadow_draw': (_t_shadow1 - _t_shadow0) * 1000,  # shadow disc build kernel only (draw merged into floor mesh)
        'sky_dome_on': 1 if sky_dome_enabled else 0,  # dome rides the floor mesh call
        'voxel_count': count,
        'floor_quads': floor_count,
        'particles_tier': 'SMALL' if _particles_small else 'FULL',
    }
    # Session peak watermarks (perf_bigwins_plan.md A0): size tiers from REAL
    # peaks, not guesses. Piggybacks on counts already read this frame.
    global _peak_voxel_count, _peak_floor_quads
    if count > _peak_voxel_count:
        _peak_voxel_count = count
    if floor_count > _peak_floor_quads:
        _peak_floor_quads = floor_count
    # Rolling history for the ms keys (single frames lie — perf_plan.md protocol)
    for _k in _RENDER_TIMING_MS_KEYS:
        _render_timing_history[_k].append(_render_timing[_k])

    # NOTE: Don't render scene to canvas here - let caller add more elements first

# Module-level timing storage
_render_timing = {}
_peak_voxel_count = 0   # Session max live render voxels (tier sizing data)
_peak_floor_quads = 0   # Session max floor quads
_RENDER_TIMING_MS_KEYS = ('extract_all', 'lighting_setup', 'scene_draw',
                          'particles_draw', 'floor_mesh_draw', 'shadow_draw')
from collections import deque as _deque
_render_timing_history = {_k: _deque(maxlen=120) for _k in _RENDER_TIMING_MS_KEYS}

def get_render_timing():
    """Get the last frame's render timing breakdown"""
    return _render_timing

def get_render_timing_stats():
    """Rolling avg/last/max (ms) over the last 120 render() calls, per ms key.
    Returns {key: (avg, last, max)}; empty dict until the first render."""
    stats = {}
    for _k, h in _render_timing_history.items():
        if h:
            stats[_k] = (sum(h) / len(h), h[-1], max(h))
    return stats

def handle_camera_controls(camera, window, dt):
    """Handle free-flying FPS camera controls"""
    import math

    # Movement speed
    speed = camera.move_speed * dt

    # Get camera vectors
    forward = camera.get_forward_vector()
    right = camera.get_right_vector()

    # WASD movement (relative to camera orientation, locked to horizontal plane)
    # Forward/backward only moves on XZ plane (no vertical component)
    forward_flat_x = forward[0]
    forward_flat_z = forward[2]
    flat_length = math.sqrt(forward_flat_x * forward_flat_x + forward_flat_z * forward_flat_z)
    if flat_length > 0.0001:
        forward_flat_x /= flat_length
        forward_flat_z /= flat_length

    if window.is_pressed('w'):
        # Move forward (horizontal only)
        camera.pos_x += forward_flat_x * speed
        camera.pos_z += forward_flat_z * speed

    if window.is_pressed('s'):
        # Move backward (horizontal only)
        camera.pos_x -= forward_flat_x * speed
        camera.pos_z -= forward_flat_z * speed

    if window.is_pressed('a'):
        # Strafe left
        camera.pos_x += right[0] * speed
        camera.pos_z += right[2] * speed

    if window.is_pressed('d'):
        # Strafe right
        camera.pos_x -= right[0] * speed
        camera.pos_z -= right[2] * speed

    # Up/Down movement (world space) - Q and E keys
    if window.is_pressed('q'):
        camera.pos_y += speed  # Move up
    if window.is_pressed('e'):
        camera.pos_y -= speed  # Move down

    # Arrow keys for camera rotation
    turn_speed = 120.0 * dt  # Degrees per second

    if window.is_pressed(ti.ui.LEFT):
        camera.yaw += turn_speed  # Look left
    if window.is_pressed(ti.ui.RIGHT):
        camera.yaw -= turn_speed  # Look right
    if window.is_pressed(ti.ui.UP):
        camera.pitch += turn_speed  # Look up
        camera.pitch = min(89.0, camera.pitch)  # Clamp
    if window.is_pressed(ti.ui.DOWN):
        camera.pitch -= turn_speed  # Look down
        camera.pitch = max(-89.0, camera.pitch)  # Clamp

    # Wrap yaw
    camera.yaw = camera.yaw % 360.0

    # Speed adjustment
    if window.is_pressed('=') or window.is_pressed('+'):
        camera.move_speed = min(100.0, camera.move_speed * 1.05)
    if window.is_pressed('-') or window.is_pressed('_'):
        camera.move_speed = max(5.0, camera.move_speed * 0.95)

def handle_mouse_look(camera, window):
    """Handle mouse look (called separately to track mouse delta)"""
    # Get current mouse position
    mouse_x, mouse_y = window.get_cursor_pos()

    # Initialize on first frame
    if camera.last_mouse_x is None:
        camera.last_mouse_x = mouse_x
        camera.last_mouse_y = mouse_y
        return

    # Calculate mouse delta
    delta_x = mouse_x - camera.last_mouse_x
    delta_y = mouse_y - camera.last_mouse_y

    # Update camera orientation
    camera.yaw += delta_x * camera.look_sensitivity
    camera.pitch -= delta_y * camera.look_sensitivity  # Inverted Y

    # Clamp pitch to prevent flipping
    camera.pitch = max(-89.0, min(89.0, camera.pitch))

    # Wrap yaw
    camera.yaw = camera.yaw % 360.0

    # Store current mouse position for next frame
    camera.last_mouse_x = mouse_x
    camera.last_mouse_y = mouse_y
