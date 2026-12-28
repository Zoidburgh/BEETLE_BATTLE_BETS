# ONE HIT RULE for beetle fights (written 2026-12-26)

**Status: approved to PLAN and to build IN THE SIMULATOR. Nothing in beetle_physics.py has changed.**
Putting it in the game needs the user's OK after they have seen old against new.
Line numbers = beetle_physics.py at commit 14ab7f0. Search by name if they moved.

## 1. What the user wants (their words, 2026-12-26)
- "i think it can be made SOOO much better, thats the thesis of the game": turning, sweeping the horn, moving and
  scooping/throwing must each work alone AND work together "in a physics way that makes sense".
- Every beetle type, every geometry the player builds, slopes making new angles, butt and leg hits too.
- "throws feel ok, but we need to look at them from first principles too".
- "we need to get to the root" (not another layer on top).
- The ball "is nice now", must fit in later without getting worse.
- "the beetle does need to restore from a hit so you dont lose control for too long". They like that beetles do not end
  up on their back on the board.
- Spin against charge is pure physics: how fast that part visibly moves (plus the weight behind it).

### Agreed feel (user, 2026-12-26; 3 and 4 are Claude's words, not objected to)
1. A swing slows when it hits, more against heavy beetles. ("yes ofc, but it just needs to make sense")
2. Your own hit pushes you back a little when planted, a lot in the air. (same answer)
3. A full charge pushes hardest; a spin is quicker and better at turning and tipping; both together beat either.
   (What the physics gives for most types; the exact order per type is the user's own type tuning, see 3.3.)
4. The biggest hit costs control for under a second.

5. A scoop standing still throws mostly UP and tips them away; charging or turning is what aims and carries a throw. (confirmed)

### Not changing
Edge tipping (all of it: falling, hanging, weight over the edge, EDGE TUNING window): works well now, stays as it is (user).
Gravity, all friction, ice, walk / turn / horn speeds, charge ramp, slide after a hit, speed limits, recovery (the
levelling springs, damping, tilt limit, edge rule in update_physics), voxel touch detection, soft legs, beetle weights,
back landings, hazards and weapons, the ball (until phase G3). If one of these seems to need a change: show why, ask first.

## 2. What is wrong today (measured)
**A. Turning is invisible.** A/D writes `beetle.rotation` directly (~30807). Every beetle-vs-beetle formula reads
`angular_velocity`, which only holds spin received from hits. Only the ball uses the real turn (`_body_yaw_rate`, 15339).

**B. Horn motion is mostly invisible.** The main hit (`rel_vx = b1.vx - b2.vx`, ~26320) uses body speed only. The
side-of-horn block (24560-25200) and horn-against-horn block (25201-25410) do count horn motion. Frontal tip touches skip
the first, and touches near a tip skip the second.

**C. The "main hit" is a small part of the push.** Share of the victim's sideways travel, `hit_share.py`, rhino on
rhino (position moves + speed gained / ground friction; back-and-forth counts double, so read it as rough):

| Move | Biggest contributors |
|---|---|
| Walk | "horn push" (turn converted to push) 59%, side of horn 24%, **main hit 8%** |
| Turn, horn hits | side of horn 33%, overlap push-out 26%, horn against horn 20%, horn push 11% |
| Turn + sweep | side of horn 45%, horn against horn 24%, overlap push-out 20% |
| Turn, side/legs or butt hits | overlap push-out ~85% |

Order matters: earlier blocks change the speeds first, so the main hit (last) sees what is left. HIT_POWER, hit pop,
hit tilt, knock slide all hang on that last block. This is why tuning one slider moves everything.

**D. The sweep has a fixed "forward and up" shove** (YAW_GRIND_*, input code, two copies ~31150 and ~31205): along the
way the attacker FACES, whichever way the horn moves. One face-to-face sweep with / without it: forward 6.7 / 1.9, lift
4.5 / 0.1, tilt 16 / 0.1 deg, sideways 3.9 / 2.4.

**E. Horn resistance looks at the wrong thing.** `calculate_horn_damping` (~23177) decides "into / away" by whether the
touch is in front of the horn TIP, not by which side it is on. Mirrored sweeps can differ (80 vs 69 deg/s).

**F. Throws follow the button.** Lift = horn pitch speed x height x reach (25640-25760), no body turn or charge in it.

**G. The attacker is not braced.** In turn and sweep hits it slides about as far as the victim.

**H. Baseline of today's system** (full output: `combat_audit_tools/hit_grid_baseline_old.txt`, 387 hits, 2026-12-26).
"Wrong" = the victim went less than 0.3 voxels along the way the touching part really moved, 25 steps after the touch.

| Move (rhino / stag / hercules attackers, standing rhino) | Wrong | Longest time without full control |
|---|---|---|
| walk | 0 of 36 | 0 s |
| walk + scoop | 1 of 36 | 1.9 s |
| walk + turn | 9 of 36 | 1.6 s |
| walk + turn + sweep | 10 of 35 | 2.2 s |
| turn, butt | 14 of 36 | 0 s |
| turn, legs / side | 19 of 36 | 0 s |
| turn, horn | 25 of 35 | 0 s |
| turn + scoop | 27 of 35 | 2.4 s |
| sweep only | 15 of 21 | 1.9 s |

"No full control" = off the ground or tipped more than 18 deg (where walking starts to fade); average when it happens at all
0.3-1.1 s. The simulator's floor is simple, so treat the seconds as good for comparing old with new, not as real play time.
Hercules' walk + scoop lifts 0.1 voxels against 2.9 (rhino) and 3.8 (stag), also with the scoop timed right: cause not found
yet (his upper horn does not pitch and counts his TWIST as lift, ~25569). Look at it in S4.

## 3. The new rule
One function, `beetle_hit(b1, b2, params, pack, surface)`, called INSTEAD of `beetle_collision` for beetle pairs from the
pair loop (~35666) when the switch HIT_SYSTEM is 1. `beetle_collision` itself stays untouched, so 0 = today exactly, and
the ball (own call at ~31602) keeps using it.

### 3.1 Where they touch (already measured, reuse)
`contact_pairs_kernel` gives per touching pair: touch point, number of touching voxel pairs, direction out of the surface
(points b2 -> b1, 3D), overlap depth. Drawn voxels, tilt included. NEVER decide "touching" from horn lines or distances:
that failed three times (ghost pushes). If the direction is ~0 (two separate places cancel out), use overlap push-out only.

### 3.2 How fast that bit of beetle is moving
u(point) = sum of
1. body: vx, `_vy_on_ground(b)`, vz
2. yaw: (controlled turn rate + angular_velocity) x offset: (-rz, +rx). Record the controlled rate where the input code
   turns the beetle. Do not use the rotation difference: teleports and network corrections would count as hits.
3. tilt: pitch turns about world z: (-ry*pv, +rx*pv, 0); roll about world x: (0, -rz*rv, +ry*rv). Offsets from the point
   the body turns about.
4. horn, only if the touched voxel belongs to a moving part: the speed of THAT voxel under its own joint, by type, with
   the steps of `_transform_trig` (19395) / `_real_horn_point` (15471): rhino + atlas swing, stag pincers mirror, hercules
   top horn twists and does not pitch, scorpion claws alternate, giraffe yaw first then pitch. Tail / abdomen / head aim:
   `_tail_sweep_velocity`, `_channel_sweep_velocity`. Horn at its limit = speed 0 (input code already does this).
Speed limits per part so one bad step cannot launch anyone; they must not cut normal play (tip turn = ~62-68 u/s).

### 3.3 The hit
closing = (u1 - u2) . n. Only if they close: J = closing x (1 + bounce) / (1/M1 + 1/M2).
M = weight behind the touch point = weight / (1 + lever^2 / spread^2), lever and spread measured from the drawn voxels
(the middle and spreads already exist in `_drawn_mass_cache`; add the yaw one). Friction along the surface: up to
HIT_GRIP x J, as today. The victim's speed is brought UP TO the result, never added on top each step, so a long touch
becomes a shove and a short one a smack without a timer.

`hit_weight.py` (sideways push, centered on a standing rhino, before any tuning; u/s the victim leaves with):

| | weight behind tip | tip speed turning | walk | full charge | tip, turn | tip, turn + sweep | butt, turn |
|---|---|---|---|---|---|---|---|
| Rhino | 0.15 | 62 | 6.2 | **15.6** | 8.3 | 11.4 | 10.1 |
| Stag | 0.25 | 26 | 6.2 | **14.2** | 5.9 | 9.2 | 6.9 |
| Hercules | 0.20 | 68 | 6.5 | 13.0 | **17.6** | **23.7** | **15.0** |

**DECIDED (user, 2026-12-26): no balancing inside the rule.** "i can of course will tune the betle types again to get the feel
I want, as long as im tuning on a good base that is consistent with physics and visuals and all the movement options".
So the rule stays honest physics, the same for every type: no per-type exceptions, no hidden caps. That Hercules spins harder
than it charges is a TYPE tuning matter, done by the user in the BEETLE TUNING panel (turn, weight, charge, yaw, accel).
Our job: make those stats do exactly what they say, and show the table above again with final numbers. SWING_WEIGHT stays
at 1 (= pure physics) unless the user asks. The turn is a motor that never runs out, so 3.4 (a hit costs swing and turn
speed) is part of the physics, not a balance trick.

### 3.4 What J does (all from the same J, at the same point)
- **Push:** J / weight, horizontal.
- **Spin:** yaw from the lever (today's `_hit_spin` idea: struck point cannot leave faster than the hit).
- **Tip:** pitch / roll from the 3D lever, reuse `_hit_tilt` (raises TO a value). World axes, see `_body_tilt_point`.
- **Lift / throw:** the upward part of J. A horn moving up under a beetle has an upward surface speed, so a scoop comes out
  of the same formula; charging or turning at the same time throws forward or sideways by itself. Off-center = tips it.
  Down on a grounded beetle: the floor takes it.
- **Back on the attacker:** the same J, reduced by FOOTING while its feet are planted, full in the air or tipped (use
  `air_gap`, `_knock_tilt_frac`). What footing takes is taken by the ground.
- **The swing slows:** part of J goes into the horn / turn: lower the horn speed and turn rate for the next steps by what
  the hit cost, more against heavy victims, easing back when clear. Replaces calculate_horn_damping + horn_lock_mult inputs.
- **Real hit** (sideways speed given > 6 u/s, as today): knockback_timer, knockback_cap_hit, knock_dir, turn_hold_time = 0,
  hit_rock, throw up via `_hit_throw_up`. One clash = one event.

### 3.5 Overlap push-out (anti-clipping only)
Moves them apart by the measured depth, shared by weight and footing. Gives NO speed, tip, spin or lift. Must not be able
to win a fight: in the grid its share of the victim's travel should drop from ~85% (butt / legs) to a small part.

### 3.6 Sliders (few, one job each)
HIT_SYSTEM (0 old, 1 new) - Hit Strength - Hit Spin - Hit Tip - Throw Height - Footing - Swing Weight. Legs keep
LEG_CONTACT_FORCE. Everything else fixed. Old sliders keep working for the old system.

### 3.7 What happens to each old rule (beetle pairs only)
| Old rule | New |
|---|---|
| main hit, side of horn, horn against horn, horn push, press-down / even / advantage lift, YAW_GRIND, away-from-attacker spin, lever spin, horn tip tilt, body tilt, hit pop / tilt / power / charge guard | replaced by 3.3-3.4 (charge guard should come out of the closing speed by itself: check) |
| overlap push-out, body overlap | one push-out, 3.5 |
| horns crossing detector | KEEP: fast horns jump through each other between steps. Only un-cross, its speed part goes |
| tips about to meet, body near a horn | drop, put back only if clipping gets worse |
| legs vs horn cage | keep, soft |
| back landing, PUSH_SMOOTH / AIR_MATCH / TILT_SMOOTH / AIR_TURN_SMOOTH / TIP_SMOOTH | back landing keep; smoothing not carried over, "raise to" should make it needless (check chatter) |

### 3.8 Things other code reads from beetle_collision: the new function must still set them
in_horn_collision, horn_engagement, horn_burial (turn lock ~30765, scorpion tail, bombardier aim), horn_pitch/yaw_damping,
knockback_timer / _cap_hit / knock_dir, turn_hold_time, hit_rock, launch_vy_*, contact_normal_*, predictive_push_*,
collision_stats counters (perf log), pair_collision_last (caller). Callers around it: drop_anchor snapshot (undoes moves of
a landing beetle and gives them to the other one: it compares x/z/v/tilt before and after) and `_hit_glide_*`.

### 3.9 Details that are easy to miss
- **What you see is what hits:** if the picture and the physics disagree about where a part is or how fast it moves, that is
  a bug to fix first (S1), not something to tune around.
- **Weight:** use the type's weight stat, as today. Shape decides where the middle is and how hard the body is to turn / tip, so a
  longer horn already swings faster and carries less behind its tip. DECIDED (user): more voxels = more weight for that type comes
  LATER, after this base is good. So read the weight in ONE place (a small helper), to make that an easy change.
- **Two weight systems:** `apply_weight_to_beetles` sets one inertia for all axes (9.4-ish x weight), while the drawn voxels
  give 54-70 for yaw. The new rule uses the drawn ones. The old fields stay for hazards and the ball.
- **pending_lift divides by weight at the drain, pending pitch / roll / yaw do not.** Do not divide twice.
- **One beetle against two or three:** pairs run one after another in the same step. The result must not depend much on the order:
  test A hits B while C pushes B, and swap the slots.
- **Both attack at once:** the rule has no attacker / victim, only two moving surfaces. Clash of two equal charges = symmetric.
- **Slopes:** speeds up / down relative to the ground (`_vy_on_ground`, `ground_vy`), planted = close to ITS ground, tilt
  measured from the slope (`_knock_tilt_frac`). A push along the ground must not become a launch.
- **Near the edge:** tipping over the edge has its own code; a hit there must hand over speed / tilt through the same fields as now. The
  edge code stays untouched, but it gets different hits: in S6 also run fights at the edge old against new (fall when
  they should, do not hang or fall when barely touched).
- **Landing (respawn) beetles** are anchors: they push but cannot be pushed.
- **Bots** use the same inputs, nothing to change; watch that they do not get stuck pushing.
- **Type tuning later:** `beetle_tuning.json` is tracked and saved from the game. Do not overwrite the user's values. Suggest saving a
  copy as the old-system tune before they start re-tuning for the new one, since both systems read the same stats.

## 4. Lessons that bind this work
- **Replace, do not stack.** July's smoothing pile was rewound: "i just cant tell visually whats knocking me up, the combat
  is not clear now". Every push must have a visible cause.
- Hits stay events. Continuous forces and added resistances were reverted ~every time (memory: physics-feel-compass).
  The swing slowdown is a resistance: tie it to real hits, own slider, 0 = off.
- **Why turning was not counted before:** it was built once (9fab8ca, July 2026) TOGETHER with early "about to touch"
  detection, which caused ghost pushes; all of it was removed in 938a137. Deep clips were 14% better with it. So the notes
  do not say that counting the turn itself felt bad. (Claude told the user "too much force" was a guess; it was wrong.)
- No caps, thresholds or smoothing as a fix. Numbers first, then change.
- 2026-12-24/25 fights the user liked = tag `checkpoint_combat_good` (d26d0d7).

## 5. The simulator (all in plans/combat_audit_tools, run from the repo root)
- `h.py` runs the real functions without Taichi; `sim.py` shapes + touch; `hit_sweep.py` horn sweep, adds horn yaw to the
  shapes and the measured surface; `hit_grid.py [types]` the main grid + recovery; `hit_share.py` which rule moves the
  victim; `hit_weight.py` weights and clean-hit estimates. Run with PYTHONDONTWRITEBYTECODE=1. Not while the user plays.
- It repeats the input code (turn, sweep, scoop, YAW_GRIND) by hand: keep it equal to ~30765-31250.
- **Limits:** only rhino, stag, hercules shapes; victim is always a rhino, standing still; flat floor; default sizes; no leg
  swing; the touch count includes a rough "tip" flag. For the stag "same / opposite" sweep only means closing / opening.
- The first runs of the scoop raised the horn too early (it had stopped in >90% of touches). Fixed: scoop starts at the
  touch. Ignore older scoop numbers.

## 6. Build order in the simulator
Each step: build, run the grid, write old against new here, commit. New code goes in `plans/combat_audit_tools/hit_rule.py`
with the final function names and only `math` + game helpers, so it can be moved into beetle_physics.py as it is.
- **S0** Read this file. Run `hit_grid.py rhino`, compare with section 2 (must match). Add an old / new switch to the grid.
  DONE 2026-12-26: rhino baseline reproduced exactly (all 11 rows). `hit_grid.py rhino old|new|both`; `new` calls `beetle_hit` in
  `hit_rule.py` and skips YAW_GRIND. With the rule still empty the victim moves 0.00 in every row, so the grid itself pushes nobody.
  The controlled turn is handed over as `beetle.turn_input_rate` (rad/s): the input code must set it in G1.
- **S1** Surface speed (3.2). Check on its own: move a beetle one step, compare with how far its drawn voxel really moved,
  for walk, turn, sweep, pitch, twist, tilt and all together, all 8 types. Must agree before going on.
  DONE 2026-12-26: `_surface_speed(b, x, y, z)` in `hit_rule.py`. Checked against the drawing itself (`hit_surface_speed.py` runs
  place_animated_beetle's own source): 8 types, 3 sizes, every motion alone and together. Body / horn voxels: average error 0.0-0.2 u/s at
  speeds of 50-90, worst 1.0 at ~350 (step size, not the formula). A real update_physics step moves x / z / tilt by exactly these speeds.
  - Goes beyond 3.2 where the drawing does: a tilted beetle turns about its TILTED axis; scorpion's left claw runs backwards;
    bombardier's butt tip dips against its aim. Which part a touch is on = the part with the nearest DRAWN voxel, no horn lines.
  - At a touch: the touch point lies half a voxel off each surface = ~3% (1.3 u/s of 44 when turning). A touch that covers a moving and
    a fixed part at once counts as one of the two (rare, up to 13-16 u/s off).
  - Left out: walking gait, bombardier's feet sliding while it aims (up to 3.5 u/s), butt pucker when it sprays. A few spider hip voxels
    inside the abdomen read as abdomen.
  - No speed limits needed (3.2 asked for them): every rate is limited where it is set, and the turn is recorded, not measured.
  - ~23 us per point (one point per beetle per touching pair).
  - TO DO at the start of S2: the grid's own `surf()` tilts hercules' TOP horn, which never pitches (turn + scoop up to 40 u/s off). Use
    `_surface_speed` there and run the old-system baseline again for hercules, or its "wrong way" count is judged by a wrong direction.
    Rhino and stag differ by 0.05-2 on average, mostly the attacker's own up / down speed, which surf() ignores.
  - Hercules' missing scoop: CAUSE FOUND (not riding, not the floor: he stays level, horn 2 voxels clear). The old lift code (~25569)
    tells his horns apart by the touch's CURRENT height (under 5, or under 8 far out = lower horn). Raised, the lower horn's tip is
    above 8, counts as the fixed top horn, speed 0, no lift. With only that check corrected in a scratch copy: walk + scoop 0.13 ->
    3.16 up (rhino 2.88, stag 3.83), turn + scoop 3.53 -> 4.35. `_surface_speed` already gets it right, so the new rule is not affected.
- **S2** Push + push-out (3.3, 3.5), grid without spin / tip / lift.
  DONE 2026-12-26 (`beetle_hit` in hit_rule.py; `hit_push_check.py`, `hit_wrong_way.py`, full grid old | new in `hit_grid_s2.txt`).
  - FLAT SPIN CAME ALONG from S3: a swing does not slow down before S5, so a push without the turning repeats every step up to full tip
    speed. With it one hit stops the closing completely and settles by itself, no timer, no memory of the clash. It also gives most of the
    swing slowdown for free (rhino tip hit: own turn 3.25, thrown back 2.36 rad/s, eases off through the normal spin friction).
  - Clean hits = the table in 3.3 worked out by hand. Any heading, mirrored, slots swapped: identical. Never adds energy.
  - Pushed the wrong way or hardly moved: old 159 of 376, NEW 80 of 381. Of the 80: 41 the touching bit moves away or along the shell,
    19 glancing or weak, 20 real hits (5%). Walk stays at 0.
  - The grid's surf() now uses _surface_speed (the hercules mistake above); old numbers in the file are run again with it.
  - Turn + sweep (rhino, along the motion): same way 3.6 > turn alone 2.6 > opposite 2.4.
  OPEN:
  - Push-out is still 40-66% of the travel for butt / legs / side (was ~85%), 13-48% elsewhere. Goal is a small part. Likely: the turn motor
    closes again every step, and leg touches pass on only 60%. Measure again after S5, do not tune it away before.
  - Walking pushes less than today (2.2-2.9 against 3.5-4.1): the walker loses half its speed to the hit until it has footing (S5).
  - Attacker still slides about as far as today: also S5.
  - Hercules: same-way sweep adds nothing to his turn (2.8 against 3.2): he twists, and these touches are mostly on his body.
- **S3** Tip (flat spin is in S2).
  DONE 2026-12-26 (`hit_tip_check.py`). Tipping shares the same hit with push and spin (one sum, nothing counted twice). Above the middle = tips
  away, below = slightly toward, same at every heading, sides ~3-6x easier than front / back. Grid: 82 of 381 wrong (S2: 80), pushes unchanged.
  - A LEVEL hit hardly tips: full charge 0-2 deg (old up to 14). Beetles are low and wide. Today's rocking comes mostly from the hit pop's
    upward throw, so look at it again after S4.
  - Full charge throws 5-10 voxels, old 7-17. Footing (S5) first, then Hit Strength is the user's call.
  - WATCH: a few hercules turn hits leave the victim tipped > 18 deg for up to 1.4 s (old: 0 there, it only slid). Goal is under 1 s.
- **S4** Lift and throws. Match today's good throws (walk + scoop) for height first, then compare.
  AGREED WITH USER 2026-12-26: hercules' weak scoop is a bug (S1 notes): fixed in the new rule, the OLD system stays as it is. So do not match
  his 0.13: rhino (2.9) and stag (3.8) are the reference, his own number comes out of his real horn speed and weight. His stats were
  tuned around the broken scoop: tell the user he is probably the first one to re-tune.
  IN PROGRESS 2026-12-26: `beetle_hit` is 3D now (up-part of the hit lifts, floor takes a push down on a planted beetle). Push / tip checks still
  pass (the full grid has NOT been run again on it). LIFT DOES NOT WORK YET: old scoops 2-4 voxels on average, new ~0.
  - `hit_scoop.py`: the grid's scoops start with the horn at rest height. In most that throw today the horn passes BESIDE the victim (shortest
    way apart is sideways, straight down 6.5 voxels), up part of the direction ~0. The old rule throws 8-13 up because the button is held.
  - The measured direction is NOT at fault (`hit_direction_truth.py`: 6 deg off at first touches, 13 deg in scoops). Do not replace it.
  - `hit_scoop_low.py` (horn down, walk in, raise): horn then is 0.2-0.5 "under"; old throws 7-14 in the face-to-face cases, new 0-1. The hit only
    gives a part of the horn's speed upward, gravity (1.9 u/s per step) eats it, and the push shoves the victim off the horn.
  - DECIDED (user, 2026-12-26): the horn has to get UNDER them; beside them it only shoves / tips. "part of the whole point of doing this is
    that it makes sense". A rising horn under them should carry them up. Lift without raising the horn (charge, turn) = only what the shapes give.
  - CARRY added (2026-12-26): with the other one under it, a beetle goes up as fast as that bit rises. Alone it gave 1-2.4 "up" that was NOT
    lift: the floor pushed the center up because the beetle tipped. Judge height by the lowest foot (`hit_scoop_air.py`), not by the center.
  - FLOOR PUSH added: feet pressed down by a hit get pushed back, so lifting one end swings the whole beetle up around its feet at the other end
    (rhino's center then leaves at ~12.6 u/s, before ~5). Push / tip checks pass. ~0.1-0.35 ms per touching pair in Python: watch it.
  - WHAT LIMITS IT NOW: rhino's horn tip swings back while it rises and slips out after ~4 steps; 12.6 u/s against this gravity is a ~0.7 hop.
  - THE OLD THROWS ARE FLIPS: center up 7-14, but feet only ~1 voxel off the floor, tilted 41-96 deg, 1.6-2.3 s without control.
    New: center up 1-2, feet ~1, tilt 5-8 deg, 0.6-0.8 s. Throw Height 3: rhino feet 4, stag 2, Hercules 4 (uneven, one case 9, one 0).
  - Full grid with carry but WITHOUT floor push: 90/381 wrong (S3: 82), extra ones mostly rhino / Hercules scoops. NOT run yet with floor push.
  - Full charges with floor push: stag face to face 7.5 (was 2.5), others 5-11; victims do not tip at all (old up to 14 deg).
  - DECIDED (user, 2026-12-26): a good scoop sends them FLYING (feet clearly up, land mostly level), no flip on end. Loss of walking stays physical
    (off the floor / tipped), no stun timer.
  - MOCK FIGHTS (`hit_chase.py`, user's point: they charge, turn, lift and chase all at once). 18 fights of 8 s, simple drivers, flat endless floor:
    | | usual best / most feet height | weak or no walking | longest in a row usual / worst | touching | top speed | overlap usual / most |
    | old | 4 / 9 | 25% | 1.4 / 2.2 s | 13% | 111 | 5 / 11 |
    | new | 1 / 2 | 2% | 0.1 / 0.4 s | 48% | 33 | 10 / 17 |
    | new, Throw Height 3 | 6 / 12 | 27% | 1.5 / 4.7 s | 43% | 35 | 8 / 17 |
    So: Throw Height 3 for every upward hit JUGGLES when they keep chasing (it multiplies every step of a long touch). Not the answer as it is.
    New also stays in touch far longer and overlaps more than old: look at that in S5.
  - Mock fights by Throw Height (usual best / most feet height; longest weak walking usual / worst; fights with > 1.5 s): 1.5: 1.5 / 4; 0.2 / 1.2 s; 0 of 18.
    2: 3 / 11; 0.7 / 3.0 s; 3 of 18. 2.5: 3 / 11; 0.8 / 3.2 s; 4 of 18. Start value 2. User: long juggles are acceptable at times, so NO juggle limit.
  - IN THE GAME EARLY (user, 2026-12-26: "lets set it up so i can actually test what we have"), before S5-S7: G1 done, slider HIT SYSTEM in BEETLE
    TUNING, default 0 = old. The rule now lives ONLY in beetle_physics.py (hit_rule.py is gone, the test tools use the game's copy).
    Off online (`_new_hits_on`). beetle_collision itself is unchanged. Not in the new rule yet: back landing, swing slowdown in contact, footing.
- **S5** Footing and swing slowdown. Print the charge / spin table per type again.
  - IN THE GAME 2026-12-26 (sliders Bracing 0.7, Swing Slowdown 1, Turn Slip 0.99). User: "im reacting to my own hits way more than i should".
    Bracing = share of the closing speed that is your OWN motion x feet on the ground; no attacker label. Rhino on rhino, unsteered turn you / them
    (`hit_recoil_check.py brace`): turning 56 / 20 -> 9 / 40 deg, walk + turn 29 / 9 -> 5 / 26, charge 16 / 45 -> 3 / 75. Speed given now ~1 : 3 (old rule too).
  - Mock fights (9, Throw Height 2): touching 42% (before 45%), overlap usual 10, most 17: STICKING IS NOT FIXED by the slowdown. Throws lower: feet 2 / 5.
  - The push check's energy test only holds with NEW_FOOTING 0 (legs add energy): set it to 0 there.
  - LIFT HOOK (user OK 2026-12-26, slider Lift Hook 1): shells reach the floor, so "only from under" could lift from the front ONLY. Now a rising horn
    pressed into a butt / side / front (lifter's body pushes, or overlap) takes that end along; a top edge still catches, lying on top does not.
    `hit_hook_check.py` (feet / center up): butt stag 2 / 2.7, hercules angled 2 / 2.3, rhino 0 / 0.8 (its horn only gets down to the butt's top edge
    and slips off); side: stag and hercules 0, rhino 0 / 0.8. Mock fights: feet 3 / 7, longest weak walking 1.1 s, overlap most 29 (before 17): look at it.
  - LIFT AND TIP MORE (user 2026-12-26). Lifts stopped tipping at ~10 deg because the hit_rock brake (critical damping, ~19% per step) also ran while
    the victim was still flying UP. New system: no such brake on the way up, unchanged on the way down. New slider Lift Tip (tipping of lifts only).
    Mock fights (9 of 8 s, Throw Height / Lift Tip: feet usual / most, tilt usual, weak walking, longest worst): before 2 / 1: 3 / 7, 8 deg, 10%, 1.1 s;
    2 / 3 (default): 9 / 12, 58 deg, 28%, 2.6 s (old system: 4 / 9, 68 deg, 25%, 2.2 s); 2.5 / 3: 13 / 19, 34%, 6.8 s; 3 / 3: 17 / 27, 37%, 3.3 s; 4 / 4: 18 / 24, 51%, 6.8 s.
    Butt lifts alone are still weak (tilt 3-11 deg, feet 0-1).
- **S6** (Atlas: the old code gives a touch > 1.5 off his center line no lift; with the horn swung sideways that is probably his moving horn,
  same mistake as hercules, not measured yet.) Widen: all 8 attackers and victims, moving / turning / counter-swinging victims, mirrored left / right, slopes,
  airborne, big / small custom shapes, 2-3 hits in a row, then random fights (`random_fights.py`, `horn_push_fights.py`
  style: clips, spin jumps, jitter) old against new.
- **S7** Report to the user, simple table, their OK to put it in the game.

### Lift feedback loop (user 2026-12-26: "both start to lift", but the initial lift power feels good) - FIXED
- Cause: Throw Height / Lift Tip multiplied EVERY upward push, also the thrown beetle's body kicking the lifter up, which kicked it up again.
- Now `_lift_boost`: only the share made by the lifter's own horn, walk and turn, feet on the ground, is multiplied. Traced lifts: every first kick still gets the full boost.
- 9 mock fights at 2 / 3: both in the air 9.4% -> 0.4% of the time, lower one's feet at most 10 -> 1 voxels. The loop also made much of the old height: usual best throw 8 -> 2,
  tilt 61 -> 21 deg, weak walking 27 -> 10%. Throw Height 3: 3 usual / 10 most, both in the air 0.8%, weak 12%. So the earlier Throw Height numbers above no longer hold.
- Left: a victim flying up can still bump the lifter up (not multiplied). Tool: `hit_loop_check.py`.

### Throw Height 3.5 + spawn wind (user 2026-12-26: lifts not high enough; spawn wind makes them go crazy, make it like the old knockback)
- Throw Height default 2 -> 3.5. 9 mock fights: usual best throw 3, most 8 voxels, both in the air 1.0%, weak walking 14%.
- Spawn wind (`_downwash_push_others`), new system only: `_wind_push`, one sideways push through the hit math (weight counts), no made-up lift or tipping torque. One number: SPAWN_WIND_PUSH 300.
  Target = one old full charge hit (pushed 9 usual / 17 most, tilt 0 / 7). Wind before: tilt 57 usual / 93 most, 1.6 s off balance, pushed 6. Now: tilt 0, pushed 7 usual / 13 most.
  Tool: `spawn_wind_check.py`. Old system: wind unchanged. Other hazards still use the old made-up tipping.

### Clipping, whole system (user 2026-12-26: saw it with hercules' low horn; no band-aid for single spots)
- Not a hercules thing. Physics after the push: 1-2% of touching steps still inside, but the PICTURE 9-16% (all types alike). Three shared causes, fixed for the new system:
  1. HIT GLIDE drew every push-apart ~4 steps late, so inside the other one. Now contact is drawn as it is, only the part of a jump over 1 voxel glides.
  2. No touch seen by the grid when a part is all the way inside: no push. Now the voxels are checked anyway.
  3. `_way_out` looked ~2 voxels far. Now up to 7 in one look (only when needed), so the shortest way is really the shortest.
- `hit_clip_where.py [seconds] [types | all]`, all 8 types: physics 0%, picture 2-7% (rest = the moment drawn between two steps, mostly 1-4 voxels). Rare big pushes stay (most 4.4 voxels, ~1 in 300 touching steps over 1.5).
### Lying on a back tilts and slips off; jitter next to someone (user 2026-12-26)
- User: up there gravity should tilt it naturally, and slipping off slowly while tilted makes sense. Was: the in-air leveling spring held it flat, and the CARRY rule ate the whole fall.
  Now (new system): no leveling while lying on someone, the floor holds the low end (`_low_end_on_floor`), no carry there. Tips 12-32 deg toward the side it hangs over, slides off;
  lower one walks away: off after 0.45 s usual, 1.1 worst. It counts as lying until its middle is down (`_lies_on`).
- Jitter causes: (1) hit and push-apart used different directions: drove in again every step; now the hit also stops the push-apart direction. (2) the grid's direction flipped with single snapped
  voxels; now `_touch_direction` from the exact shapes. (3) glide: contact up to 0.4 voxel drawn as it is, the rest glides.
- `hit_jitter_check.py`, back and forth / stutter of THEM: turn into 2.4 / 11.1% -> 0.3 / 8.0%; walk + turn 3.6 / 17% -> 1.4 / 14%; walk into 0.3 / 5.6% -> 1.0 / 3.4%;
  slide past and both push slightly up (1.2 -> 3.6, 2.9 -> 3.6% stutter). Old system 0-4% stutter. NOT all gone: walk + turn is the worst left.
### Frame drops, wiped voxels, pops on a back (2026-12-26, `578acbb`; user: collision feels flawless in a small test)
- Frame drops to ~30 fps: `_way_out` went through all voxel pairs when deep in each other (20 - 30 ms). Now looks up which offsets exist.
- "Clipping" at the rhino's base: all beetles are drawn into ONE grid; 0.9 apart, two voxels could share a cell and one beetle wiped the other's. Voxels are now full cubes (1 apart along an axis): wiped in 30 - 50% of touching steps -> 0%.
- Pops on a back: the push-apart rounded the height down to whole voxels; now the exact height, as drawn.
- Left: single jumps of 2 - 4 voxels on a back (about 2% of steps over 1 voxel); walk + turn jitter as before.
- Solo bot matches (--bots, no human guest) DO use the new system (`connected` stays False). `hit_crowd_check.py` = 3 - 4 beetles.
### Slopes and board edges, to do
- Slopes DONE 2026-12-26 (user to test): the whole hit is worked out in the frame of the ground they stand on (`_ground_frame`, mean of the standing ones; both in the air = level). Push along the slope, throw away from the ground
  (same speed limit), feet, bracing, carry, push-apart and 'lies on a back' all in that frame; real speeds incl. climbing (`_surface_speed` dropped the climb: at 45 deg half the closing speed was missing).
  `hit_slope_check.py`: same hit at 0 / 15 / 30 / 45 deg, up / down / across = same result (turning into someone: their sideways push was -33 to +28, now -2.3 everywhere). Single hits only: no moving fights on a real arena in the simulator.
- User on edges, 2026-12-26: "its solid".
- Edges DONE 2026-12-26 (user to test): `_footing` = share of the stance with board under it + where it really stands (ends at the lip). Feet in the air hold nothing: a push down on an overhanging end tips it, bracing fades with the share.
  `_shift_drops`: the push-apart alone never takes anyone's weight off the board, the other one makes the room (`hit_edge_check.py`: 9 of 36 shoves before, now 0; real shoves still go over, 34 of 36, before 35). Edge tipping / falling itself unchanged, not simulated.
- Values set by the user: Hit Strength 1.2 -> 1.1 (tried 2) and Lift Tip 7 -> 8 (2026-12-26, slider now up to 20; user: 'things are good'), Throw Height 4.2. HIT SYSTEM on and BEETLE TUNING window open on load are FOR NOW (while tuning): undo before release.

### For the tuning instructions later (user, 2026-12-26: wants as FEW sliders as possible)
- Lift Tip exists because Tip alone trades lift for tipping (the touched spot gives way more). Explain that when giving tuning steps.
- Tune first: Hit Strength, Throw Height, Lift Tip, Bracing. Leave alone unless something is wrong: Spin, Turn Slip (user likes turning), Tip, Swing Slowdown, Lift Hook.
- After tuning: fix the values nobody needed to touch in the code and drop their sliders; try one Lift slider for Throw Height + Lift Tip if their ratio stays put.
### Still missing in the new rule (2026-12-26)
1. + 2. DONE 2026-12-26. User: staying in contact is fine, CLIPPING was the issue. Cause: the grid cannot see voxels already inside the other beetle, so the
overlap often read 0, and the push went along the averaged direction (2-10 voxels) instead of the shortest way (~0.6). Now `_way_out` places the drawn voxels of
both and moves them apart the shortest way (up / down only when really under / on top). ~1.1 ms per touching pair: watch it with 4 beetles.
`hit_clip_check.py`, touching steps clearly inside each other / with 5+ voxel pairs: old game 51 / 2.9%, before 55 / 3.6%, now 43 / 1.3% (before each step's push).
Crossed horns: `_horn_crossed`, the old detector's test, answered by an ordinary hit.
3. + 4. DONE 2026-12-26. BACKS: user wants natural stacking, NO landing system (no slide kick, no bounce). In the new rule: shells do not grip whoever lies on them, clipping goes up first,
a pinned respawn drop is let go once it lies on a back (it was never released before), and legs work up there (`_on_a_back`). `back_land_check.py`: nobody moves = they stay stacked;
lower one walks = off after 0.8 s usual, 1.6 worst (before: 6 of 9 carried along); upper one can walk off. WEAPONS: tail / abdomen / spray aim count as horns (user), own brake `aim_damping`,
tail checked against its real motion (hangs down from above: strike = forward + down). `hit_weapon_check.py`: brake 0.10-0.28, rhino horn 0.26. Like horns, a clean lift is not braked.
5. All 8 types, slopes, edges, 3-4 beetles, ball matches. 6. Weak butt / side lifts. 7. Online switch. 8. Remove the old rules and sliders (G4).

### Must be true before S7
1. The part's motion decides: pushed the wrong way or hardly moved: turn and turn + scoop cases from most to < 10%
   (glancing touches aside, list them); walk stays at 0.
2. Combining: turn + sweep the same way > each alone > opposite, for rhino, hercules, atlas, giraffe.
3. Same hit mirrored left / right or at any compass heading = same result (within voxel rounding).
4. Charge against spin per type is shown (information for the user's type tuning, not a pass / fail).
5. Recovery: aim under 1 s without full control for the biggest single hit. Today's system reaches 2.4 s here, so first check
   in the game how long that really is; at the very least never longer than today. A 3-hit chain leaves the victim a chance
   to act. If it does not fit, turn Throw Height / Hit Tip down, do not touch the recovery springs.
6. No push without a touch. Clipping, spin jumps and jitter not worse than today's.
7. A victim turning with the hit gets less, swinging into it gets more.
8. Attacker slides clearly less than the victim when planted.

## 7. Then the game (only after the user's OK)
- **G1** `beetle_hit` behind HIT_SYSTEM, default 0, slider tab. Compile check, offline same-numbers check with 0. User tests.
  With 1 the YAW_GRIND block in the input code is skipped.
- **G2** Tune with the user, one slider at a time. Check speed (perf_testing.md): it should be cheaper, fewer blocks.
- **Online:** the host decides, but guests run the same step locally, and physics sliders are NOT sent. Host and guest with
  different switches would rubber-band. Fine for local tests; before it ships send the switch (PROTOCOL_VERSION bump, now
  18, and every send_game_options call) or make it the only system.
- **G3** Ball last, own switch. First record dribble, turn-carry, scoop, volley, charge and bounce numbers. The ball already
  counts real turn + horn speed. Drop a ball rule only if the shared rule is at least as good in numbers and in play; keep
  the fun ones (loft, bounce) as ball settings. Beetle fights in ball matches change from G1 on: play one after each step.
- **G4** Remove the old rules and sliders once the user is sure.
- 2026-12-28 user: after a hit the feet should not slip equally for 0.7 s. Now: KNOCK_SLIDE right after the hit, then the grip comes back evenly over KNOCKBACK_GRACE (`slip_full` / `slip_left`). Rhino charging a standing rhino from behind or the front: 29 -> 20 and 21 -> 20 voxels in 1.5 s, side 23 -> 20. Explosions and the landing gust use the same rule: bomb slides about a third shorter. Spin after a hit still flat (Turn Slip).
- 2026-12-28 user wants hits to push farther in the air: the old one-time brake (30% of the level speed gone at 1.5 voxels off the floor, `AIR_POP_SLOW` / `AIR_SLOW_LIFT`) is removed for good, with its two sliders. Rhino on rhino: thrown up from the front 20 -> 28 voxels, side lift 14 -> 17, lift from behind 12 -> 15; same height and tilt. Counts for everything in the air, hazards too. Next step if still too short: `AIR_FRICTION`.
- 2026-12-28 user: a flipped rhino's body threw the lifter up, "in a big fight everyone goes up at once". Cause: Throw Height / Lift Tip (4.35 / 17 times) made speed that then hit others as if it were real; the lifter was kicked up, its horn rose with it and lifted again: 4 lifts in 7 steps. Now each beetle remembers which share of its speed those two made (`lift_extra`, over when level again) and that share does not drive it INTO others (`_driving_in`, beetles only; the ball still feels all of it). Moving away it counts, or the horn would lift again every step.
  24 lifts: lifter tilted 10 -> 1 deg on average (max 43 -> 13), more than 2 voxels up 6 -> 1 times; the flipped one 41 -> 39 deg. Single flips that lived off the loop are weaker (one side flip 78 -> 16 deg). Partly a patch (user agreed): the root is that a lift needs such big multipliers. Tools: lift_kickback_check.py, crowd_flip_check.py
