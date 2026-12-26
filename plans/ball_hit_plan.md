# Ball on the new hit system: plan (2026-12-26, NOT built yet, waiting for the user's go)

User: "the ball feels good, but we need the same physics consistency and collisions as beetle to beetle ... crisp ...
of course i can tune bounciness and lift applied on the ball". Same way of working as `hit_system_plan.md`: one switch old / new,
numbers before changes, replace and don't stack, no per-type exceptions, as few sliders as possible.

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

## Stays as it is
Rolling, air drag, ball gravity, floor / rim / goal bounces, ball vs ball, silk, ice, goal scoring, last touch credit.
The bomb uses the same code path: it moves along with its own weight and gets its own check.

## Idea from the user (2026-12-26, not decided): real curved bowl for the ball arena
Today's bowl is fake: DRAWN slope 0.15 per voxel (about 2 high over 12 wide), bounces use 0.4, and `apply_bowl_slide` moves things inward by position,
reflects fast shots off nothing and has a hard cap at ARENA_RADIUS + 12. Proposal: a terrain arena, flat middle, rim curving up; ground + gravity bring ball
and beetles back; one plain wall above the top edge as the last stop. Then the slide, conveyor, rim bounce and grace bands go. User's conditions: camera
looks good, nothing falls out. Goals stay open. Suggested order: ball hits first (B0-B5), then this.

## Sliders after it
Ball Weight, Ball Bounce, Ball Lift, (Ball Grip only if needed). About a dozen old ones go once the user is sure.

## Steps (each saved, each checkable)
- B0 Record how it plays NOW, all 8 types: dribble, turn-carry, scoop height, volley, charge, ball bouncing on a back, pinch in the claws, goal-lane shot:
  ball speed, height, contact time, beetle recoil, ball inside the drawn beetle. The numbers the new rule has to match or beat.
- B1 Touch + push-apart in the simulator (ball never inside what is drawn, no jumps).
- B2 Hit + bounce + grip/spin. Checks: weights share the hit right, no energy from a beetle standing still, same result in any direction and on a slope.
- B3 Several touches together + floor: pinch and carry lie still.
- B4 Lift. Match today's scoop and volley heights with ONE value for all types.
- B5 Into the game behind a BALL SYSTEM switch (0 old, 1 new). User plays, tunes Weight / Bounce / Lift. Speed: must cost less than now.
- B6 Bomb, edges, slopes, bots with 4 beetles. Then with the rest: online, delete the old ball rules.

## Risks
- Today's feel is partly made BY the extra rules (scoop that always works, carry). If B0 numbers can't be met by weight / bounce / grip / lift, show the user
  before adding anything.
- Real recoil: with a heavy ball a light beetle gets pushed back by it. Decided by Ball Weight.
