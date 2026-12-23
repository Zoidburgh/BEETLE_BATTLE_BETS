# Terrain arenas: plan (2026-12-23)

Smooth terrain (drawn = physics ground, exact rims, 3-tier floor buffers) opens a
new design space. This plan covers what a terrain arena needs, what is broken on
slopes today, a toolkit so new arenas are a few lines, and the first arena ideas.

## Design rules (from testing - see terrain_plan.md)
- Interior slopes max 2.5 height per voxel (~68 deg; climbable, "hard but worth it").
- Vertical drops ONLY on sides facing off the board edge. No interior walls/pillars.
- Heights -2 .. +24. Keep tall ground AWAY from the camera side (camera looks from
  -z toward +z, fixed height): tall terrain near the camera hides the fight.
- Spawns/respawns on flat-ish ground (slope < 0.15) - spawn heights don't read the
  terrain yet (Phase 0).
- Floor quads: aim < 4800 (MED tier = today's cost); 8000 is the hard cap.
- Fights above ~+15 lose combat voxels until the scan bands are raised (Phase 0).
  (DONE 2026-12-23: scans reach the arena's highest ground.)
- DESIGN FIRST (user, 2026-12-23): shape each arena for what the design calls
  for - curves, domes, rolling ground, sharp or soft creases. NEVER flatten,
  planarize or simplify a design to save floor quads. Flat planes only where the
  design itself wants a flat plane. The renderer's 2D merging just makes flat
  parts cheap; if a design is over budget, fix the renderer or raise the tier,
  not the design.

## Phase 0 - make terrain arenas fair (code survey 2026-12-23)
Must-fix before terrain arenas ship (each is small; most = read the terrain height
where the code assumes y = 0):
1. Spawn / respawn height from the terrain (new beetle y=1.0, respawn drop 16.5,
   ghost 16.5 - all absolute) + the 90-deg double-booking rotate needs a floor check.
2. Combat voxel scan bands (rows 28-62 / 28-67) cover terrain up to +24.
3. Shadows: discs at the terrain height (today: only rows 33-35, flat discs).
4. Online "restore normal arena" paths clear tall terrain rows (2 call sites).
Hazards (fix, or disable per terrain arena until fixed - user call):
5. Comets: impact + blast at the ground height (now y 0.5 -> fall through hills).
6. Mines: blast origin at the mine's height (now 0.5); placement row rounding.
7. Bomb: lob target height; portal height above the highest terrain.
8. Tornado: throw-out height relative to the ground (fixed 14 now).
9. Geysers: rescue/launch math relative to the ground (assumes floor 0).
10. UFO: altitude above the highest terrain; beam reach measured from the ground.
11. Moving hole: the smooth floor drawing ignores it (rim kernel needs the hole).
12. Ladybug referee + hazard particles (drawn at 33.5): ride the terrain.
13. PROJECTILE GROUND HITS (user idea, LATER): scorpion + bombardier shots that
    hit the floor or a mound EXPLODE there - a small-radius hit to anything near
    (e.g. a scorp shot into the floor next to a beetle = a small mine-like blast,
    but using the scorpion hit's physics). Today shots ignore terrain.
Bots: they see the void/masks but not slopes - they shove into steep faces.
Minimal fix: treat ground steeper than the horn-wall limit as "blocked" in the
probe so they path around it.

## Toolkit - terrain RECIPES (build once, every arena is then data)
`terrain=` becomes a list of features combined into the height map:
- `('mesa', x, z, r, h, slope)` raised flat top with ramps all round
- `('ridge', x0, z0, x1, z1, h, half_w, slope)` a spine
- `('bowl', x, z, r, depth, slope)` / `('dome', x, z, r, h)` smooth
- `('ramp', x0, z0, x1, z1, h0, h1, half_w, edge_fade)`
- `('tilt', gx, gz, h0)` whole-board incline
- `('noise', amp, scale, seed)` dunes/moguls
Combine with max (or add for tilt/noise), clamp -2..+24.
VALIDATOR (offline, runs before the user tests): max interior slope <= 2.5,
height range, floor quad count + tier, spawn points flat, drawn-vs-physics error,
board-edge only verticals. Prints a one-line report per arena.

## Arena ideas (hexagon footprint r ~40 unless noted; first 5 to prototype)
1. CRATER - flat sunken pit (-2) in the middle, slopes up to a +6 rim ring that
   ends at the board edge (vertical outside). Inverts ring-outs: you must shove
   the enemy UP and over the lip; falling off the outside is a long drop.
2. KING OF THE HILL - central mesa (+6, flat top r 8) with 4 ramps (~0.6) and
   steep sides between them; flat ring around it. Spawns on the ring. High ground
   = shove down the ramps; the mesa sides are horn walls.
3. TILTED BOARD - the whole board a gentle incline (+0 south to +10 north). The
   downhill edge is the dangerous one; charging uphill is slower. Simplest new
   feel. (Tall side = north = away from the camera.)
4. DUNES - rolling moguls (+-2.5) everywhere. Tests constant tilt changes in
   combat (lifts, tumbles). Low heights = camera-safe.
5. THE RIDGE - a +5 spine across the middle (slope 1.0) splitting the board, with
   two low saddles to cross. Cover from charges; fights at the saddles.
Later:
6. TERRACES / AMPHITHEATER - stepped flats (+0/+3/+6) joined by ramps, facing
   the camera like seats.
7. HIGH LEDGE EDGE - a section of rim raised +8 with a steep inner face: getting
   knocked off there is a long fall, approaching it is a climb.
8. TWIN MESAS - two plateaus with a valley between; ramps only on the outsides,
   so you dive into the valley to fight.
9. SPIRAL - a ramp winding up to a small summit (quad-heavy; tests the budget).

## PROTOTYPES BUILT (2026-12-23) - menu "T: ..." entries, protocol v17
Sizes vary on purpose (user: KOTH = max size; others a bit smaller than the
slope test's r 50). Validator (plans/terrain_validate.py) results:
| arena | r | steepest | heights | quads -> tier |
| crater | 44 | 0.92 | -2..+6 | 3557 MED |
| koth | 58 (max) | 2.25 | 0..+6 | 4143 MED |
| tilt | 44 | 0.13 | 0..+10 | 1497 SMALL |
| dunes | 40 | 0.73 | -2..+2.2 | 5577 BIG (curved everywhere: no merging) |
| ridge | 48 | 1.00 | 0..+5 | 3302 MED |
Spawns/respawns come from the ARENAS entry (spawn= / respawn=); a new beetle
now starts ON the terrain (was y 1.0 = inside raised ground). Respawn drops
still start at 16.5 absolute (fine below ~+12 ground).
Not done yet for them: shadows on raised ground, hazards (keep hazards OFF when
testing), bots' slope awareness, players 3/4 use the generic ring spawn.

## Order
1. Toolkit + validator (no gameplay change).
2. Phase 0 items 1-4 (spawn height, scan bands, shadows, restore paths).
3. Prototype arenas 1-5 as TEST arenas in the menu (hazards off on them at first).
4. User tests feel; keep / tune / drop.
5. Hazard fixes 5-12 (or a per-arena hazard allow-list), bots slope probe.
6. Promote keepers to real arenas: ARENA_MODES, STAR_FAMILY byte, network.py name
   table + PROTOCOL_VERSION bump, ARENA_REF_EXTENT.
