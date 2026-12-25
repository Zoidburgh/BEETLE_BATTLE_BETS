# Venom, bombardier spray, webs: real ground + splash + cheaper (2026-12-25, steps 1-3 BUILT + user tested, step 4 only if needed)

User: venom + bombardier shots should EXPLODE on the board when they land instead of going through,
and anything nearby gets a small effect (small range, much weaker than a direct hit). Webs must land
on slopes too. Same look and feel otherwise. One step at a time, user tests in between.

## How it is now (read from code)
- update_spray_particles: ground = flat y 0 inside a circle of ARENA_RADIUS 32. Slopes, pits, holes and
  the bigger terrain boards are ignored. A landed shot does not explode: it stops and lies there live
  until its lifetime ends (can still hit whoever walks into it).
- update_silk_particles: sticks only at flat y 0 (holes are respected). On slopes: strands inside the hill
  or in the air over a dip. count_floor_silk_under ignores height.
- Direct hits: check_spray_hits_all + apply_spray_impact (batched, good). Per burst: venom 20 shots, spray 50.
- Heights on the GPU already: floor_height_cache (exact on terrain, -1000 = no floor) + floor_height_ext (rim).
- Cost, log 151537 (ms per FRAME at ~2 steps per frame): webs ~4 (collision 1.6, update 0.7, sync 0.6,
  counting ~1.2), spray/venom ~1.4. Webs use ~14 separate GPU calls per step, also when all strands lie still.

## Step 1: cheaper webs (no feel change)
- One kernel for "flying web vs all beetles", skipped when no strand is flying. One kernel for counting
  under all beetles + ball (they move slowly: every 2nd step is enough). Grid rebuilt only when needed.
- Check: same counts and same sticking as the old path on recorded states; --oldsilk switch while testing.

## Step 2: real ground
- One shared ti.func ground_height(x, z): bilinear, same rule as terrain_sample (rim included), -1000 = none.
- Shots move up to 1.3 voxels per step: a shot that ends below the ground is put back ON the surface.
- Order in a step: direct beetle hit first, then ground. No floor below (hole, past the edge) = keeps falling.
- Webs: stick at the surface; "standing in web" also needs the strand within ~4 voxels of height.
- Flat arenas: same landing spots as now, except the circle limit is replaced by where floor really is.

## Step 3: landing explosion + splash
- Landing = the existing small explosion (batched), shot removed.
- Splash per landed shot: radius ~4 voxels (measured to the body, not its center), full at the spot, 0 at the rim.
  Strength = SPLASH x the direct hit. Slider "Weapon Splash": 0 = off, start 0.25. Radius fixed constant.
- A whole burst landing at your feet must stay well under one direct burst: total per burst and beetle capped
  at the slider share of a direct burst (shots are counted per shooter + burst).
- Direction: away from the landing spot + a little up. Venom: mostly tip away from the splash (through
  _hit_tilt, the real touch point), little push. Bombardier: mostly push, little tip.
- The shooter is not hit by its own splash. Ball: small push. Mines within the splash go off.
- Uses the stack caps + weight already in apply_spray_impact (no pile-up), counts as last toucher for kills.

## Step 4: look on slopes
- Explosion bits and webs sit on the slope; check the splat is not half inside the hill.

## Network
Hits are decided locally on each machine today; splash follows the same rule (random spread already differs
a little between machines, the host's beetle state wins). No protocol change expected; recheck when built.

## Risks
- Low shots that used to lie on the floor and trip someone later are gone (the splash replaces them).
- More explosions at once: 50 per spray burst. If the frame time shows it, only every 2nd one draws.
- New/changed GPU functions = one slower first start while they compile.

## Later, separate
- Floor/slope check cost (~6 ms per frame in that log), edge tipping spikes 10-20 ms, net_prologue hitch.
