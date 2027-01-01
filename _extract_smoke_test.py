"""One-shot JIT smoke test for the dirty-region extract kernels (no window).
Run: python _extract_smoke_test.py — deletes itself from repo concerns; not shipped.
"""
import simulation
import renderer

print("[smoke] arena init...")
simulation.init_beetle_arena()

print("[smoke] full extract (JIT ~60s on cache miss)...")
renderer.num_voxels[None] = 0
renderer.num_floor_quads[None] = 0
renderer.extract_voxels(simulation.voxel_type, simulation.n_grid, 1, 0, 1, 100, 0)
full_count = renderer.num_voxels[None]
print(f"[smoke] full extract OK, nonfloor voxels = {full_count}, floor quads = {renderer.num_floor_quads[None]}")

print("[smoke] build_static_index...")
sc = renderer.build_static_index(simulation.voxel_type)
print(f"[smoke] static index cells = {sc} (expect 0 on bare arena — all nonfloor content is dynamic)")

print("[smoke] set_dynamic_boxes + emit kernels...")
renderer.set_dynamic_boxes([(60, 30, 60, 80, 50, 80), (24, 43, 56, 40, 85, 72)])
renderer.num_voxels[None] = 0
if sc > 0:
    renderer.emit_static_index(simulation.voxel_type, simulation.n_grid, -1)
else:  # still JIT-compile it
    renderer.emit_static_index(simulation.voxel_type, simulation.n_grid, -1)
renderer.emit_dynamic_windows(simulation.voxel_type, simulation.n_grid,
                              renderer._dyn_box_count, renderer._dyn_box_slices, -1)
print(f"[smoke] windowed emit OK, voxels = {renderer.num_voxels[None]} (expect 0 — no entities stamped)")

print("[smoke] checksum + audit reporter...")
renderer.extract_checksum()
print(f"[smoke] checksum = {renderer.checksum_out[0]:.2f} {renderer.checksum_out[1]:.2f} {renderer.checksum_out[2]:.2f}")
renderer.audit_find_uncovered(simulation.voxel_type, 1)
print(f"[smoke] audit reporter OK, uncovered nonfloor cells = {renderer.num_audit_report[None]} (expect 0 on bare arena)")

print("[smoke] floor mesh tier kernels...")
renderer.num_shadow_discs[None] = 1
renderer.shadow_disc_params[0] = [0.0, 0.0, 5.0]
renderer.build_shadow_discs(33.0, simulation.voxel_type, 128, 1,
                            renderer.floor_vertices, renderer.floor_normals,
                            renderer.floor_colors, renderer.SHADOW_VERT_BASE)
renderer.build_shadow_discs(33.0, simulation.voxel_type, 128, 1,
                            renderer.floor_small_vertices, renderer.floor_small_normals,
                            renderer.floor_small_colors, renderer.SHADOW_VERT_BASE_SMALL)
renderer.num_shadow_discs[None] = 0
qc = renderer.num_floor_quads[None]
renderer.copy_floor_block_to_small(qc)
import numpy as _np
_big = renderer.floor_vertices.to_numpy()[:qc * 4]
_small = renderer.floor_small_vertices.to_numpy()[:qc * 4]
assert _np.allclose(_big, _small), "small-tier floor copy mismatch!"
print(f"[smoke] tier copy verified: {qc} quads identical in both tiers")
_bd = renderer.floor_colors.to_numpy()[renderer.MAX_FLOOR_VERTS:renderer.MAX_FLOOR_VERTS + 312]
_sd = renderer.floor_small_colors.to_numpy()[renderer.SMALL_FLOOR_VERTS:renderer.SMALL_FLOOR_VERTS + 312]
assert _np.allclose(_bd, _sd), "dome color blocks differ between tiers!"
print("[smoke] dome color double-write verified")

print("[smoke] ALL KERNELS COMPILED AND RAN")
