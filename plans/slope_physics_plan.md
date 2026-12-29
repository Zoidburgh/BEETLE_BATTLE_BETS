# Slope physics plan (audit 2026-12-25)

Root: the physics was written for a floor at height 0. Terrain fixed height, tilt and drawing; several RULES still mean
"level / not moving up or down / y = 0". Test script: plans/combat_audit_tools/slope_audit.py (real update_physics, straight slope).
"calc" = from that script; "code" = read in the code, not yet seen in a match.

STATUS 2026-12-25: steps 1-3 BUILT, awaiting user test (switch SLOPE_FIXES, 0 = old). Offline: standing spots lifted by a touch crater
17 -> 2%, saddle 3 -> 0%; tilt knock 10 deg on every slope; flat identical; step 3 only compiled + read, not simulated.
User 2026-12-25: sliding on steep slopes with no keys is fine; high ground should win NATURALLY through right gravity (no special
rule) -> step 4 also takes the real slope pull, g x slope / (1 + slope^2), instead of 0.5 g x slope (item 6).
Open question found on the way: the same MIN_Y clamp on ALL arenas, see "Edge rescue" below.

**Horn hand-over jerk: BUILT 2026-12-25, awaiting user test (same switch SLOPE_FIXES).** One continuous rule: the ground ENDS the
part of a hit it stops (was stored and released at once); a dropped rear-up stays in the body as plain tilt; taking a propped horn
back starts from where it rests; the horn is measured at its real height when the beetle is held up. horn_handover.py (real slope
block, 5 x 36 beetles): snaps > 12 deg in a step 146 -> 5 (max 66 -> 17), hits tip 29 -> 20 deg at peak on average (part of the old
number WAS the snap: ask the user if hits on slopes still tip enough). Running over hills: 47 -> 21, LEFT OVER: crater, stag / rhino,
hit tilt ~0, up to 58 deg (rear-up instant up against the crater wall): next to look at if the user still sees jerks there.
Original finding (clip_trace, crater log 111004): Two systems keep a horn out of the ground:
under HORN_TERRAIN_MAX_TILT of hit tilt the rear-up tilts the beetle; over it the clearance lifts the whole beetle, horn counted.
At the crossing (a) the rear-up drops out of the slope target and the follow rule copies that into the tilt at once: step 2780 -> 2781
pitch -0.7 -> 31.5 in ONE step; 3239 -> 3240 12 deg; (b) a horn already deep suddenly counts: 1.2 per step for 8+ steps
= beetle carried ~10 voxels up (steps 397-411, 2781-2789). Older than today's changes. Fix the hand-over itself (one continuous rule),
no smoothing on top. Check: no tilt step from the crossing, no lift from a horn that was let in; flat arenas identical (terrain only).
Crater test otherwise: beetle clips normal (4.4% deep, 5.0% body); game ran 78% speed (WoW open).


## HITS FEEL PREPLANNED (2026-12-25, user) - found offline, one step at a time
Every hard hit threw the victim up at exactly 20 (glitch guard) = 1.6 voxels, ~1 deg tilt, flat slide back.
1. DONE, untested in game: HIT_POP_LIMIT 45 (slider "Hit Pop Limit (20 old)"), height grows with the hit.
2. DONE, untested in game: HIT_TILT 1 (slider "Hit Tilt (0 old, 1 real)"): rigid-body tip from the real touch point; no leg brake in the air or while falling back level.
3. THEN: lose leg grip after a big hit, back as you slow down. Two beetles head-on re-hit every
   0.1-0.3 s because the legs drive at full power while knocked back. Weakening the drive to 0.35 or
   wiping only the charge did NOT help; a fixed 0.7 s cut made a 1 s beat. Tools: snap_cycle.py, head_snap.py
Venom sinking beetles into a flat board: fixed e47f19c (venom_sink.py), flat boards only.

## SHAPE AUDIT (2026-12-25) - physics legs + horns now measured from the drawn beetle
Slider "Real Shapes (0 old, 1 feet, 2 all)", default 2. NOT YET TESTED IN GAME.
Found: back feet 5-7 voxels too far forward on every type but the spider's front pairs; scorpion /
bombardier missing leg pairs; horn tip too long: atlas 10-13, rhino 5-6, giraffe 3, hercules 3-4;
scorpion left claw moved the wrong way; hercules top horn turned around the wrong point; tip heights
rounded to whole voxels. Bodies fine. Left alone: spider fangs (2.4 off), bombardier antennae.
Tools: shape_audit.py, shape_audit_legs.py, horn_hang.py, shape_fights.py (REAL=0/1/2).
Fight comparison (shape_fights.py) was still running at this commit.
DONE 2026-12-25, untested in game: SLOPE_MOMENTUM 0.5 (slider, 0 = old) does both below + uphill lowers the top speed.
Was: (1) keep the charge when a small gap opens running downhill (shapes do NOT fix
it: still lost in most diagonal runs from the rim), (2) let downhill gravity raise the speed limit.

## CURRENT (2026-12-25, user's choice after testing round 1): everything is back EXCEPT the feet-past-edge fix. Game code = 3d7fc87
In: a-e below + tumbling no-copy, SLOPE_SPEED, legs-on-slope. Out: EDGE_FEET (fd356cf, branch slopes_v2_saved): user thinks it caused
the issues ("if i back up i float my front body over"). The micro pops running diagonally up walls are therefore back, accepted for now.
If it feels off again: first try slider "Slope Speed / Hops" at 0 (the biggest feel change of the rest).

## EARLIER (superseded): game code was put back at bbc423d (2026-12-25, user's choice: "it feels much faster pace which is good", log 101329)
In: everything up to SLOPE_LEGS (a slope no longer weakens the legs). Also taken out now, on top of the four below (all in git):
a. 29ac717 a touch no longer lifts beetles standing below height 0 (crater, dunes, saddle low spots)
b. a315f35 hits tip beetles as far on slopes as on flat ground (user liked it: "slope tip seems pretty good")
c. 3c146f1 popped beetles don't copy the hills below / stop at slopes they fly over (user on a+b+c: "tested saddle and half pipe its great")
d. 9d79d44 legs animation slower when fast (drawing only; user: "legs are moving too fast" before it, "seem better" after)
e. 757a4e5 no snap when a tipped beetle's horn meets the ground
ADDING BACK (one per user test): round 1 = a + d (d bundled on user request), awaiting test. Next: b, then c, then e.
Bring back ONE AT A TIME with a user test between. Note: log 101329 ran at 90% game speed (short bursts of very low FPS, WoW was open).

## EARLIER REVERT (superseded by the one above): game code was put back at 757a4e5 (the version of halfpipe log 112402)
User: that version "felt better overall (although some tuning needed)"; the changes after it "added some big differences".
All four are saved on the local branch slopes_v2_saved (fd356cf). Notes below marked BUILT describe THAT branch, not the game now.
Bring back ONE AT A TIME, user test in between, only what is wanted:
1. 2dd59fb tumbling (tipped > 28.6 deg) beetles stop copying the ground's tilt. Small, rims only.
2. 41d3a8b SLOPE_SPEED: beetle keeps the slope's up/down speed. THE BIG FEEL CHANGE: planted downhill, but pops / flies at wall tops.
3. 3d7fc87 legs push along the slope: only repairs a pop that 2 caused. Pointless without 2.
4. fd356cf EDGE_FEET: a foot past the edge still counts for tilt. Changes stance near every edge. User after it: "if i back up i
   float my front body over" (log 120337) - cause NOT checked; suspect 4 (feet past the edge read as ground) or 2.
Known at the reverted version: tilt jumps when a foot crosses the edge, downhill at full charge on 45 deg counts as in the air 76%.

**Step 4 BUILT 2026-12-25, awaiting user test: slider SLOPE_SPEED (1 on, 0 old).** _ground_rise = slope x speed (gentler of feet plane and
center); vy takes it on contact; launch test, settle spring, Hit Pop, horn lift, hit closing speed read vy from the ground
(_vy_on_ground). slope_speed.py: 45 deg at 31 u/s in the air 76 -> 10%, 30 deg 24 -> 0%; flat fights identical (seeded sim old vs new).
CREST HOPS ARE SMALL: 45 deg at 31 = 0.4 high, ~7 long, skimming (I had promised ~1.8 / 10): the beetle is long, its feet
bridge the crest, so it is turned over it gradually. That is right for a long body; do not force bigger hops.
Slope Gravity NOT changed: the textbook pull g x slope / (1 + slope^2) alone makes 68 deg easier to climb than 45 (9 vs 7 u/s)
because our drive is not weakened by steepness. Now 45 -> 7, 60 -> 1, 68 -> -5 (charge 17): steeper = harder, keep.
Also built: tumbling beetles (hit tilt > 28.6) no longer copy the ground's turn. User OK'd: hit tip on slopes, leg speed.
Still open: standing beetle turns 15-24 deg in a step when a foot crosses a rim; ~7 s hitch in net_prologue (11-21 ms).

**Step 4 fix 2026-12-25 (user: "when i run up the half pipe i pop off the ground"), awaiting retest.** Letting go of a charge / reversing /
a horn stopped by the wall cut the sideways speed but the climb went on alone: off the wall ~13-17 steps without grip.
Now _legs_on_slope: legs push along the slope, slowing down slows the climb too. run_up_wall.py (args: slope speed 0/1, arena):
rhino full charge, let go / reverse at z 31-36: 17-18 steps thrown -> 0 (old feel also 0).
Still different from old: going over the TOP of the wall at full charge keeps the climb (vy 12 instead of -2), and full-charge
turns on the wall are still partly counted as thrown (~3-20 steps). Ask the user before changing: a real halfpipe launches you.

**Feet past the edge BUILT 2026-12-25 (user, bombardier: "when i run diagonal up steep half pipe i do some micro pop ups"), awaiting
retest: switch EDGE_FEET (1 on, 0 old).** A foot over the edge was dropped from the tilt fit = tilt jump 7-18 deg in one step, body
pushed out up to 1.2. The bombardier's feet reach 12 out and only 4 count, so it happened with the body mid ramp. Now that foot reads the
ground as if it went on (terrain_feet_np; halfpipe wall keeps climbing, no shelf). TILT ONLY: it holds nothing up; center past the edge =
old edge code, untouched. edge_feet_tilt.py: jumps > 4 deg 0 on all 8 arenas (old up to 418). climb_edge_feet.py halfpipe: hard pushes
70 -> 4. Watch: at the moment the center leaves the board the tilt target now shifts 0-8 deg on average (p90 15; was ~0), the settle spring takes it.
TEST PITFALL: the horn segments are cached per physics_frame - a sim must advance ns['physics_frame'] or the horn check uses a stale
horn (tilted the nose DOWN). run_up*.py had this; the legs-on-slope fix was re-measured without it: no-grip steps 243 -> 10, holds.
horn_handover.py still has it: re-measure before trusting its numbers again.

## Build now, in this order (one commit + one user test each; flat arenas must stay step-for-step identical)
1. **Low-ground clamp (code).** beetle_collision MIN_Y = 0.5: any touching beetle under y 0.5 is set to 0.5 with vy = 0. Ground goes to
   -2 on crater, dunes, saddle: there every contact lifts the beetle ~1 voxel and kills its hit pop. Use the beetle's own floor.
2. **Knock tilt damping reads slope as tilt (calc).** update_physics "landing" damping: vy < -1 and |pitch|+|roll| > 0.3. On terrain
   vy is -1.87 every step, so standing on > 17 deg = damped less: same tilt knock tips 10 deg flat, 17 at 45, 20 at 60.
   Measure tilt from the ground (as SLOPE_LEGS). Vertical-speed half of the test is settled by step 4.
3. **In the air, still tied to the ground (code).** on_ground stays True after a hit pop. On terrain a popped beetle copies the
   tilt of the ground passing below, and the horn check (done at REST height) can zero its forward speed against a slope it is
   flying over. Both only when really standing (feet_off / airborne_h).
4. **Speed along the slope (calc).** vy is zeroed at each touch. 45 deg: 20 u/s = "in the air" 45% of steps, 31 u/s = 79%;
   30 deg at 31 u/s: not in the air, but Slope Gravity is off 64% of steps. Fix: on contact, vy = the ground's rise under the motion
   (grad . v), slider 0 = old. Crests then hop naturally. MUST change with it, all to vy RELATIVE TO THE GROUND:
   - _update_feet_off (vy > 0.5 = launched): else running uphill loses its grip
   - Hit Pop max(vy, pop): else no pop for a beetle running uphill, too much running downhill
   - settle spring |vy| < 2 and landing damping vy < -1: else downhill = never settled
   - horn-vs-horn lift max/min(vy), scoop _vert_closing, TILT_SMOOTH_SPEED closing, BACK_LAND fall speed
   - vy cap 20 limits hops; the ground push (1.2 per step) is no longer what climbs
   Checks: flat identical; crest table; hit uphill / downhill; rim ramps at full charge; no grip flicker on bumps.

## Keep in mind (separate, feel decisions)
5. **Tumbling in the air uses the ground rules on EVERY arena (code).** Same sticky on_ground: Air Damping, Air Tilt Speed, air
   self-righting only act after geysers / falls / respawns, never after a hit pop. Popped beetles tumble damped like standing ones.
   Biggest feel lever left; own slider, own test, after 1-4.
6. **Slope Gravity grows without limit (calc).** pull = 0.5 g x slope; real sliding is g x slope / (1 + slope^2): equal at 45,
   2x at 60, 3.6x at 68. Also slides a standing beetle: 4.5 u/s at 30, 7.8 at 45. Ask the user before touching.
7. **Hits are sideways only.** Uphill / downhill position gives no real advantage in hit direction; horizontal speed is not reduced
   by steepness, so 31 u/s on 45 deg is 44 along the ground. Deliberate so far ("shoves like flat ground").
8. Ground tilt limit (92 deg) counts from level, not from the slope: easier to flip one way than the other.
9. Landing on a slope does not turn falling speed into sliding.
10. Hazards with absolute heights: UFO grab y > 8, wing downwash y < 2, mine/other y < 4 checks. Known "hazards on slopes" work.
Already right on slopes: height, grip/landing, lift height tax, shove direction, spawn height, fall death height, ball bounce.

Slope area steeper than 17 / 27 / 45 deg: crater 43/35/0, koth 97/32/14, tilt 0/0/0, dunes 55/17/0, ridge 31/25/5, saddle 51/0/0,
funnel 31/23/12, halfpipe 27/18/6. So step 4 shows on koth, funnel, halfpipe, ridge; NOT on saddle or tilt.

11. **Edge rescue (code, to verify).** MIN_Y also applies to a beetle already dropping past the edge: touched while its y is under 0.5
    and before is_falling is set, it is put back to y 0.5 with vy 0. Could save beetles that should fall. Edge feel is tuned: test first.

## The ground pushes on the horn (2026-12-29, user: horn turned through the corner of 2 cliffs)
Before: the nose was set to the needed tilt in one step, only driving was stopped, turning never. Now (`horn_terrain_contact`): one push,
straight out of the ground where the horn (underside, sides, tip) touches, shared between nose, turn and body by how easily each gives way.
The nose keeps its own speed (`_nose_v`); gravity brings it down (`HORN_NOSE_FALL`). In a corner both sides push. Past
`HORN_TERRAIN_MAX_TILT` only turn and body give.
Measured (`horn_turn_check.py`, turning / driving + turning / swinging into cliffs and corners, 5 types):
- slope_test corners, driving + turning: deepest horn hercules 7.6 -> 0.6, stag 8.2 -> 0.9, rhino 7.2 -> 3.4, atlas 4.2 -> 3.2, scorpion 2.8 -> 2.5
- koth (gentler): about the same depth, a bit deeper on average for the rhino (0.04-0.15 -> 0.14-0.24)
- driving up slopes: same depth, fewer nose kicks; speed on the crater wall 12 -> 10 while the nose rises
- nobody stuck when backing out; flat fights the same; 88 -> ~140 us per check (sloped arenas only)
### Follow-up, same day (user: camera and body jerk around the steep corner)
Three causes, `horn_camera_check.py` (30 test drives around the corners):
1. The push only counted sideways motion: a beetle dropping off a ledge got its horn shoved out sideways at once. Now it brakes the fall too.
2. Nose at its maximum: it took all of the push or none, flipping every other step (held, let go, held ...). Now it takes what it has room
   for, the rest props the body up / holds it back (`_nose_room`).
3. The lean came only from the feet ON the board: a foot crossing the rim snapped it up to 62 deg. Now as if the ground went on past the edge
   (`terrain_past_edge`, same rule as the ball bowl); such a foot still holds nothing up.
Path jerks over 0.12 voxels: 67 -> 21 in ~8200 steps (13 before the horn push existed), worst 1.0 -> 0.46. Body tilting over 6 deg in a step:
97 (old) -> 13. Biggest snap at cliffs and corners (`horn_turn_check.py`): up to 70 -> 7 deg.
LEFT: 1 of 30 drives still shakes for ~10 steps: holding a turn into the cliff while hanging on the horn.

## Legs bend down to the ground (2026-12-29, user) - switch LEGS_BEND (1 on, 0 straight)
`_bend_legs`: each leg bends down until its foot is on the ground, up to ~4 voxels (`LEG_BEND_MOST`), gliding there (`LEG_BEND_FOLLOW`). It gives only
where its own pieces overlap (`_leg_joints`), so no type's legs come apart. The drawing (`_leg_table`) and the hit rule (`_bent`) use the same bend.
ONE WAY: body height, lean and edges come from the straight legs, never from the bent ones - else each moves the other = shaking.
`leg_ground_check.py`: feet over 3 voxels off the ground, standing: slope_test 21 -> 9%, koth 26 -> 8%, dunes 6 -> 0%; body path exactly the same on / off;
~43 us per beetle and step. `slope_fights_check.py` koth / slope_test / ridge: back and forth 0.28 / 0.07 / 0.39 -> 0.26 / 0.10 / 0.26%.
While driving up a fold a foot lags: 1-3% of the time more than half a voxel in the ground.

### Feet popped, worst on the scorpion in the ball bowl (user, 2026-12-29) - fixed
- The body is drawn gliding between voxels, the bend was whole voxels: ~17 pops a second (scorpion, driving + turning; rhino ~9). Now the grid keeps
  the whole part and the drawing adds the rest (`_leg_rest` -> `renderer.owner_leg_rest`). `leg_glide_check.py` (real kernels): jumps over .4 voxel
  187 -> 26 (scorpion), 137 -> 20 (rhino). What is left = rounding of tilted voxels. ~0.1 ms per beetle with bent legs.
- The way to the ground was stepped towards once per step and overshot on steep ground; `_way_down` solves it: target turning back 2.2 -> 0.3 per s.
- Body itself: no shakier than with straight legs, also with a ball leaning on it (`bowl_drive_check.py`).

## Parts in the ground after hard throws (2026-12-29): checked, no real sinking
- "13 voxels in the ground on halfpipe, 9 koth" was the SIMULATOR: it started level beetles inside the hill. Fixed. 288 real throws (8-10 high, spinning, all
  types, 6 arenas, `slope_throw_check.py`): body and legs never more than a hair in the ground, horn at most 1.2.
- Head: the floor check leaves everything 3+ ahead to the horn check, the horn's line starts further out: the head could dip ~2 into a crest.
  Its underside is now part of the horn's contact (`_head_points`). Horn > 1 in the ground: koth 0.12 -> 0%, ridge 2.1 -> 0.9%.
- WALL AT THE OPEN EDGE (user's screenshot, slope_test): with the middle past the edge the horn check was off, and back on the board it took the depth as
  given. Now it stays on (`past_edge`): sideways push + turn only, height and tipping stay the edge system's, falling beetles are left alone.
  `horn_rim_check.py`, > 2.5 in the wall: hercules 11.4 -> 0.1%, rhino 7.6 -> 3.0% (mostly already falling), stag 4.6 -> 0%.
- Left: scorpion elbows 1.5-3 in for a moment with the claws all the way up.
