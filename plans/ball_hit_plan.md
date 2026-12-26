# Ball on the new hit system: plan (2026-12-26, user said go 2026-12-26; B0-B5 built, user play-tests next)

User: "the ball feels good, but we need the same physics consistency and collisions as beetle to beetle ... crisp ...
of course i can tune bounciness and lift applied on the ball". Same way of working as `hit_system_plan.md`: one switch old / new,
numbers before changes, replace and don't stack, no per-type exceptions, as few sliders as possible.

## Where this is going (user, 2026-12-26)
Balls are not one fixed thing: every arena can have its OWN ball - size, weight, bounce and a color / look that tells you what it is (heavy looks
heavy, bouncy looks bouncy). Coming arenas, e.g.: a basketball-like one with a hump in the middle, one with a moat. Today's ball is the baseline to
design from; what it lacks is physics that match what you see, like beetle against beetle. So for the build:
- A ball = one small set of numbers (radius, weight, bounce, grip, drag, look) named in the arena (`ARENAS[...]`), today's ball = the default set.
  Nothing in the hit rule may assume one size or weight: no constants tuned to today's radius.
- Every check (B1-B4) runs with at least 3 balls: small + light + bouncy, today's, big + heavy. Also: fast small ball vs thin horn (path test), and a big ball
  against several parts of a beetle at once.
- Lift / bounce sliders are the baseline; an arena's ball multiplies them, not a second set of rules.
- To look at: ball gravity x1.8 and the speed caps (up 50, sideways 40) are fixed today, a light floaty ball needs its own; goals / holes must fit the ball;
  online sends the arena, so the ball's numbers come with it.

## What is there today (read in the code 2026-12-26)
Beetle vs ball runs through the OLD `beetle_collision` (call in the per-ball loop, `ball_responses`). Per touch, on top of each other:
- shape: hand-made capsules (`_ball_surface_contact`, special cases per type), NOT the drawn beetle; the old grid says if it touches
- push: separation force, momentum transfer, restitution 0.2 for hits but 0.7 for falling on a beetle, carry matching below speed 15,
  sweep bulldozer, bounce budget (made because the rules together added energy), recoil fixed at 25%
- up: loft x1.35, scoop SETS the up speed (needs a flick window + cooldown), passive lift, shaft lift, press-down when hit high
- spin: own torque strengths, x0.2 on two axes
- credit: body turn x0.5, horn x0.1 in the energy cap; BALL_MASS_RATIO is not read anywhere: the ball has no real weight
So the same swing is judged by other rules than against a beetle, and by a shape you don't see.

## First principles
0. PHYSICS WINS OVER TODAY'S FEEL (user, 2026-12-26: "maybe something feels ok now, doesnt mean we keep it if physics doesnt make sense"). B0 numbers are for comparing
   and for telling the user what changes, not a target. No extra rule to bring an old number back.
1. The ball is one round body: middle, radius, weight, spin. A solid ball resists spinning by 2/5 x weight x radius^2.
2. Touch = nearest DRAWN voxel of the beetle to the ball's middle (`_placed_voxels`). Direction = from there to the middle. Exact, no
   averages, no special shapes per type: easier than beetle vs beetle.
3. How fast does that bit move: `_surface_speed`, the same function as beetle hits (walk + turn + horn + tilt).
4. Hit = as big as needed to stop them closing in, shared by weight (`_hit_side` / `_hit_answer` for the beetle: bracing, feet, edges and
   slopes come along for free), times bounce.
5. BOUNCE grows with speed: slow touch = none (the ball rides on the horn: carry, dribble, cradle), hard hit = full. Replaces carry
   matching, minimum drops and the two different bounce values.
6. GRIP at the touch point: friction, at most grip x hit. Gives the spin (all axes) and the drag along with a sweep. Replaces torque
   strengths and the bulldozer.
7. LIFT: a horn that goes up under the ball takes it along (as with beetles). Height slider only multiplies what the lifter's own horn / legs did
   (`_lift_boost`), so a passive beetle never adds energy and no bounce budget is needed.
8. Several touches at once (stag / scorpion claws, hercules' two horns, horn + floor, two beetles): solve them together, a few rounds, or a held ball
   jitters. Beetle vs beetle gets away with one; the ball does not, it is meant to be held and pinched.
9. Out of each other: by the exact overlap along the direction, never into the floor or through a wall. Fast ones: test the path of the step, not only
   its end (replaces the crossing detector).

## Everything the ball touches, same rule (2026-12-26, user: too many sliders, "conform to physics properly")
Replaces "rolling, air drag, ball gravity, floor bounce, ball vs ball stay as they are". New ball only (old switch and bomb unchanged).
- `_ball_fly`: gravity as for everything else (was x1.8), no air drag, no speed caps except a safety stop at 80.
- `_ball_on_ground`, `_balls_touch`, `ball_hit`: ONE bounce (`_bounce_back`) and ONE grip for floor, beetles, other balls. The grip is the rolling: checked against the
  exact numbers: downhill 5/7 of a sliding block, slid in without spin ends at 5/7 speed, spun on the spot rolls off at 2/7.
- Roll drag = share of gravity (0.05), so it really stops. Floor grips the ball during a beetle hit too.
- A bounce never gives back more energy than went in (`settle` in ball_hit): a ball wedged between beetle and floor threw the beetle up from nowhere.
- Several touches on a standing beetle: pushes down and up cancel first, the floor takes only the rest (`_hit_answer`): claws squeezing the ball launched the scorpion.
- Lift counts only what is left of all touches together. Grip 0.25 (hard ball on hard shell); at 0.5 the ball stuck under the giraffe's neck.
- User tuned 2026-12-26: Bounce 0.824, Roll Drag 0.19, Lift 2.9, Squish 0.71 (defaults; the numbers below were measured at 0.75 / 0.05).
- Sliders left: Radius, Weight, Bounce, Lift, Roll Drag. In the bowl: 138 of 150 aimed shots score (112 before), 0 of 850 reach the unseen stop, up to speed 80.

## What you see of it (2026-12-26, user: bounce animation on slopes / angled hits, choppy roll, trail by speed)
- Roll: the ball is stamped lying one way and the renderer turns all its voxels (`ball.turn` quaternion, `_ball_pose`). Before, the stripe was repainted on voxels standing still.
- Two crossed stripes 3 wide (user; was one, 5 wide; same share of dark), so a roll shows in every direction. Bomb and old ball keep the single one.
- Squish: the ball is a spring (`_ball_squash` kicks it, `_squash_move` moves it every drawn frame, `_squash_place`): pressed in within 0.05 s, springs back, stretches, settles;
  along the real push direction, size from the hit (carry and lift count too), hits in a row add up. Before: full squash in ONE frame, then slow easing, and the ball jumped 1-2 voxels
  back to the horn (user: "awkward blip"). Slider Ball: Squish (looks only).
- Roll dust: thrown back / sideways / up by speed (was the same at any speed), starts where the ball touches the slope (was at flat floor height, buried on the curve).
- Check: `ball_drawn_spin.py` (runs the renderer's own kernel offline).

## Stays as it is
Old BALL arena's rim / ice ring / goal pits, goal scoring, last touch credit.
The bomb uses the same code path: it moves along with its own weight and gets its own check.

## BALL BOWL arena (built 2026-12-26, user wanted it FIRST as the test spot for the new ball; not play-tested yet)
Own arena `ballbowl` (star family byte 17, protocol v19, ball always on); the old BALL arena is unchanged. Flat middle r 28, ground curves up,
the last 6 voxels bend up steep (r 58: ~+19, was +16; user: a little taller, steeper at the very top, must fit on camera). Goals (user: "same size hole, but pushed back and up into the wall", higher wall around them) are holes IN that curve: ~22 long x 36 wide,
front edge +0.5, back edge +11, wall above them up to +22, team color, a chute with solid drawn side walls under them. None of the old slide /
conveyor / rim bounce / goal lane rules run there. Ball vs ground = `_ball_on_bowl` (nearest spot of the drawn ground, hole edges, chute walls).
Only unseen thing left: `_bowl_lip`, straight above the top edge (0 of 450 test shots reached it; it also keeps beetles from walking over the top: they climb until their outermost
feet are 1.5 over the edge or their weight 0.5 over it; the rim then always holds them).
RIDGE behind each goal (2026-12-26, replaced the higher goal wall; holes x 31.5..48, 3 shorter than before): raised 4.5, slope 0.5, ~10 wide, rim same height as
everywhere. With speed a beetle runs along it from one back corner to the other; stopping slides it into the goal (`bowl_ridge_check.py`).
Rolling drag = BOWL_BALL_ROLL 0.99 (slider Bowl Ball Roll); at 0.98 full-speed rolls died before the hole. Of 150 shots aimed at a goal 111 score (66 before the ridge).
The old flat floor brakes a rolling ball ~11% per step because its bounce grip also runs while rolling: speed 30 stops after 4.5 voxels.
Checks: plans/combat_audit_tools/bowl_ball_check.py, bowl_chute_check.py.

## Sliders after it
Ball Weight, Ball Bounce, Ball Lift, Roll Drag. About a dozen old ones go once the user is sure.

## Steps (each saved, each checkable)
- B0 Record how it plays NOW, all 8 types: dribble, turn-carry, scoop height, volley, charge, ball bouncing on a back, pinch in the claws, goal-lane shot:
  ball speed, height, contact time, beetle recoil, ball inside the drawn beetle. Numbers to compare with (see principle 0), each marked: makes physical sense / does not.
  DONE 2026-12-26 (`ball_grid.py`, results `ball_grid_old.txt`; flat floor, simulator, not in the game). What does NOT make physical sense today:
  - A walk (12) or charge (31) sends the rhino's ball off at 48 / 140, cut to the speed limit 40: 6 of 8 types hit the limit on a charge, so a harder charge is no harder shot.
    Cause: BALL_PUSH_MULTIPLIER 3.9 on top of the hit.
  - Ball rolling at 30 into a beetle standing still comes back at 36-40 for 7 of 8 types (spider 9): speed from nowhere.
  - It is pushed away by position up to 1.5 voxels a step (= 90/s) without having that speed.
  - Scoop height depends on the type more than on the swing: rhino, bombardier 0, scorpion 11-13, giraffe 21-23 with the ball 4.3 inside the drawn neck.
  - Falling on the scorpion's back: stays 1.6 inside and gains energy. Falling on the giraffe's horn: 1.2 inside.
  - A beetle never tips from the ball.
- B1 Touch + push-apart in the simulator (ball never inside what is drawn, no jumps).
- B2 Hit + bounce + grip/spin. Checks: weights share the hit right, no energy from a beetle standing still, same result in any direction and on a slope.
- B3 Several touches together + floor: pinch and carry lie still.
- B4 Lift. ONE value for all types; near today's heights where those make sense.
- B4b The ball's numbers from the arena (size, weight, bounce, color); the old ball arena and the bowl keep today's.
- B5 Into the game behind a BALL SYSTEM switch (0 old, 1 new). User plays, tunes Weight / Bounce / Lift. Speed: must cost less than now.
  BUILT 2026-12-26 (B1-B5): `ball_hit`, `_ball_facts` (the one place for weight / bounce / grip / lift), `_ball_spin`, `_ball_turn`. Slider BALL SYSTEM in the BEETLE TUNING window,
  default 1 for now, never online. Not play-tested. Results `ball_grid_new.txt` (compare `ball_grid_old.txt`), random check `ball_random.py`. Start values: weight 0.3, bounce 0.6, lift 2.
  - Walk 12 -> ball 13 and stays on the horn (was 40). Charge 31 -> 33. A ball at 30 into a standing beetle comes back at 0-8 (was up to 40).
  - Dropped on a back it bounces about 5, then lies still. A standing beetle never adds energy (3 kinds of ball, random hits); a heavy ball on the light spider can still get a push from its feet.
  - Scoops: a horn / claw going up under the ball carries it, one above its middle must be pressed in (same two rules as beetles). Today's ball (radius 4) is LOWER than most horn tips:
    walking scoops work for stag 7 and scorpion 4 only; charging 4-7 for the horned ones; bombardier, spider, giraffe next to nothing. Radius 5: atlas 7, giraffe 6 / 14. Radius 6: hercules 5 too.
    So ball size is the honest way to more scoops, not an extra rule.
  - No path test needed: fastest swing 1.7 voxels a step, never through a ball down to radius 1.5.
  - The stripe was drawn turning backwards going east / west and not at all going south: fixed (new system only). Flat floor: rolling no longer brakes 11% a step (new system only).
  - No grid check and no redraw of the ball between steps any more; a touch costs ~0.5 ms, worst ~3 (measured outside the game).
  - First play-test (user, 2026-12-26): "normal physics and collision pretty good", but the ball spun like crazy. The spin itself was right; the drawing went through a flip between two
    steps (angle helper returns 0..360) and the renderer's leftover turn ran the wrong way. Fixed, `ball_drawn_spin.py` checks what is SHOWN, not only the end of a step.
  - B4b started: `ball_r` in the arena (`_set_ball_size`); BALL BOWL has radius 5 (user, after trying 6), old arena + bomb stay at 4. Still to do: weight, bounce, look.
  - Two beetles on one ball are still worked out one after the other.
- B6 Bomb (still on the old rule), edges, slopes, bots with 4 beetles. Then with the rest: online, delete the old ball rules.

## Risks
- Today's feel is partly made BY the extra rules (scoop that always works, carry). Where the new ball plays differently, tell the user what and why;
  don't add a rule to get it back.
- Real recoil: with a heavy ball a light beetle gets pushed back by it. Decided by Ball Weight.
