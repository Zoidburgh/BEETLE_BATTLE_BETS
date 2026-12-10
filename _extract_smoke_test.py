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
renderer.extract_voxels(simulation.voxel_type, simulation.n_grid, 1, 0)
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
                              renderer._dyn_box_count, renderer._dyn_box_total_cells, -1)
print(f"[smoke] windowed emit OK, voxels = {renderer.num_voxels[None]} (expect 0 — no entities stamped)")

print("[smoke] checksum + audit reporter...")
renderer.extract_checksum()
print(f"[smoke] checksum = {renderer.checksum_out[0]:.2f} {renderer.checksum_out[1]:.2f} {renderer.checksum_out[2]:.2f}")
renderer.audit_find_uncovered(simulation.voxel_type, 1)
print(f"[smoke] audit reporter OK, uncovered nonfloor cells = {renderer.num_audit_report[None]} (expect 0 on bare arena)")

print("[smoke] ALL KERNELS COMPILED AND RAN")
