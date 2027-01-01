"""THE SIZE OF THE WORLD, in voxels. Only here (plans/bigger_world_plan.md): everything else asks for these names.
Cell i is from i - MID to i - MID + 1 in world numbers, its middle is i - CELL_MID. The floor's row is RENDER_Y_OFFSET (33)."""
GRID_W = 128                        # sideways (x and z). A multiple of 8
GRID_H = 128                        # up
GRID_MID = GRID_W // 2              # the cell in the middle of the world
GRID_LAST = GRID_W - 1              # the last cell sideways
MID = float(GRID_MID)               # world number + MID = place in the grid
CELL_MID = MID - 0.5
GRID_IN = GRID_LAST - 0.001         # just inside the last cell: look-ups between two cells stop here
