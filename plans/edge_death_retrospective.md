# Edge/Death Physics — Retrospective + Rework Plan

2026-07-19. STATUS: the entire edge/death attempt (10 versions in one
session) was REVERTED at user decision — beetle_physics.py restored to
commit 2b35a26. The full attempt is preserved in
`plans/edge_death_attempt_v10.patch` (apply with `git apply` to
resurrect any piece). Blow-by-blow history: falling_edge_clip_plan.md.
This doc is the distilled experience + the plan for doing it RIGHT.

## What we were trying to fix
Beetles dying off edges clip through the arena (horn through the lip,
body through hole rims), tip in arbitrary directions with weak "tilt",
and fall through holes their stance visibly spans.

## What we shipped, in order (and why each step happened)
1. Lip fulcrum: floor-sampled extremity contact during falls (vy damp,
   voidward slide) — fixed clip-through, caused hole slow-motion.
2. Straddle support: 4 stance samples, opposing-pair = bridge small
   holes; tilt-release; lean.
3. Fulcrum v3/v4/v5: jam constraint, contact torque, roll + side points.
4. Grid-truth over-edge (kernel): floor cache replaces the analytic
   per-mode catalog.
5. V7: body-frame torque projection (kernel never received rotation!).
6. V8: full audit -> falling-body physics gate (_dying).
7. V9/V10: mass-true lever sum -> support-pivot torque (COG levers
   self-cancel), hover/late-fall noise gates, drop cap + sliders.
Each fix was CORRECT in isolation and each exposed the next layer.
The final result was still feel-inconsistent: too many interacting
half-tuned systems patched in sequence.

## THE REAL BUGS FOUND — still present in the restored code
These were diagnosed with evidence (audit agent + --tiptrace) and are
TRUE of the code we reverted to. Any rework starts from these facts:

1. **Tipping kernel is WORLD-frame.** calculate_edge_tipping_kernel
   maps world-space levers directly to body pitch/roll and never
   receives beetle rotation — tip direction is fixed in world axes,
   random relative to facing. (~line 12060s in the restored file.)
2. **Sign conventions** (from the placement transform, the only truth):
   POSITIVE pitch = nose UP; POSITIVE roll = right side DOWN.
   `apply_bowl_tilt` (~8283) is DEAD CODE with an INVERTED pitch
   convention — signs were derived from it twice, wrong both times.
   Never cite it. (Also recorded in collision-system-notes memory.)
3. **Death tumbles run under STANDING physics.** on_ground is sticky
   and host/local deaths never clear it: level-restoring springs
   un-tumble the dying beetle, the 92-deg ground tilt wall freezes
   rotation, the grounded tilt-speed cap throttles spin, and the
   floor-rest vy clamp is one stale flag from freezing falls. Guests
   DO clear on_ground (network death path) => host and guest tumble
   DIFFERENTLY today.
4. **Top-3-farthest levers are direction-biased** (horn hijacks tips
   toward any void it hangs over) — BUT the naive fix (sum about COG)
   self-cancels once the overhang surrounds the COG (--tiptrace:
   torque 441->0 in ~15 substeps). The correct pivot is the SUPPORT
   CENTROID; torque = sum(over-edge) - count*support_centroid, faded
   as support collapses (<~15 columns = remnant noise, one flip
   observed at sup=15).
5. **Support is center-only.** Floor presence = 7x7 scan around the
   center; legs play ZERO role. Holes 8-16 voxels wide swallow beetles
   whose ~20-voxel stance spans them. Straddle sampling (4 stance
   points + per-sample replication of hole/board-break overrides —
   the height cache does NOT know dynamic holes) fixed this and FELT
   RIGHT; it's the most resurrectable piece of the attempt.
6. **Tipping fires for hovering respawners** (they skip the floor loop
   so floor reads void; band-edge voxels give junk micro-torques at
   y=20). Pre-existing, minor, easy gate.
7. The extra downward edge-pull is ~7 vy/substep at full overhang —
   part of the old "snap", but it races the rotation (inconsistent
   tip sizes). Needs a dial, not a constant.

## 2026-12-19: bug 5 addressed (support decision only) — EDGE SUPPORT = WEIGHT
User report: walking forward off an edge = fall after 4 legs off; backing
off = all 6 legs + some neck hang over first. Cause = bug 5: the 7x7 window
around the pivot, which sits just behind the front legs (rhino legs at
+3 / -1 / -5 along the body). New default: near any void (pivot within 15
cells), every 2nd substep the tipping kernel's voxel COG pass runs
(edge_tip_cog = x, z, found) and the floor under the COG (3x3 allowance,
shrink cells = void) becomes the support height — BOTH ways (pivot over
the void but COG over floor = supported). Button EDGE SUPPORT
WEIGHT/PIVOT (old) in the physics panel; --pivotedge = old at boot.
Moving hole + board break keep their pivot overrides. The TIP/FALL itself
(bugs 1-4, 6, 7) is untouched. Lesson carried over from the shrink: never
gate the COG check on floor_y (the result sets floor_y -> flicker -> pop).

## 2026-12-19: bug 1 CORRECTED — pitch/roll are WORLD-axis tilts
The placement transform (place_animated_beetle, lowest_point, every copy —
comments say "Pitch rotation (around Z-axis in world space)") applies YAW
FIRST, then pitch about WORLD Z (positive lifts world +X), then roll about
WORLD X (positive lowers world +Z). So "positive pitch = nose up" (bug 2
above) is only true at rotation 0. Linearized: dy = x*dpitch - z*droll.
The tipping kernel did pitch += z, roll += x -> dy of the overhang = 0 at
EVERY facing (it spun the beetle about an axis pointing at the void;
verified numerically with the exact placement math, 24 facings). Fix:
pitch -= x, roll += z (overhang drops 0.5, nose over floor rises 0.6 at
every facing in the same test). Live field edge_tip_axis_fix (EDGE TIP
AXES button, --oldtipaxes = old). NOT a body-frame projection — the
world-frame lever is already the right input for world-frame tilts.
OPEN QUESTION: the hazard "body-frame idiom" (venom/comet/bomb/UFO:
roll += local_x, pitch += local_z) is, by the same math, only right near
some facings — user-approved by feel, left alone; revisit if hazard
topples look sideways at some angles.

## 2026-12-19: step 2 — EDGE LIP HINGE (anti-clip while tipping)
lip_point_kernels[slot]: lowest point of body+legs+leg tips whose world
column is solid floor (shrink/board-break cells = void), current pose.
While tipping (floor support lost), if that point is within 0.3 of / below
the floor surface and moving down (v_lip = vy + d*(ux*pitch_v - uz*roll_v),
world-frame tilt math), cancel EDGE_LIP_HOLD (0.85) of it: ROT_SHARE (0.7)
as rotation about the COG that lifts the lip point (pitch += ux*w,
roll -= uz*w, w = dv*share/d), the rest as vy; pen > 0 also pushes y up.
Lets go after MAX_TIME 0.6s, TILT 70 deg, or < 4 voxels over floor; off
near the moving hole and during board break (the old fulcrum's slow-mo
hole falls came from rims all around). Sliders in the physics panel
(Hold 0 = old; --nolip). tip_trace.csv in the logs folder (default ON
while tuning, --notiptrace): per tipping substep pose, velocities, lip
count/penetration/lever, v_lip, correction, state.

## 2026-12-19: STRADDLE SOFTENING (gaps, e.g. the squiggle arena)
User: crossing gaps, the butt "unnaturally pops up" — but the occasional
sag-and-recover at a hole's side feels natural, keep it. Cause: bridging a
gap (floor under both ends) the COG is over the void -> tip + the hinge
lifts whichever end is lowest, against the sag. lip_point_kernels now also
bins floor-borne LEG voxels by direction from the COG (16 x 22.5 deg,
lip_out[5:21]); _straddle_score: largest empty arc >= 180 -> 0 (plain
edge / side of a hole: unchanged), <= 112.5 -> 1 (legs surround the COG =
bridging). Tip push x (1 - EDGE_STRADDLE_SOFT(0.75) * score); hinge rotate
share x (1 - score) (still stops sinking, no lift). Slider "Straddle
Softening (0=old)"; tip_trace.csv gains a straddle column.

## 2026-12-19: corner 'butt pop' = hinge LAUNCH (tip_trace proved it)
Trace f2243-2260 (corner, straddle 0): rotation drove the lip point down
at -35..-178/s (lever 9-15 voxels); the hinge cancelled v_lip with 30%
LINEAR lift -> vy +20..+50, re-triggered every substep by the tip push,
plus a 0.5/substep push-out -> climbed ~7 voxels in 0.25s. Fix: split the
causes — (a) body vy < 0: hinge as before (drop -> rotation, bounded by
|vy|); (b) v_rot < 0 (rotation into the floor): counter-ROTATION only,
never upward speed; push-out capped 0.15/substep and only when vy <= 0.5.
Lesson: a contact correction must answer the motion that caused it —
linear for linear, angular for angular — or it pumps energy every substep.

## 2026-12-19: hinge braked falls on curves -> tuned
User: "falling slower, esp. into curves". Trace: a 0.53s hang (49 contact
substeps, sank ~1 voxel) + flat sinks (3-5 voxels at 2-4 deg tilt). On
curved edges floor wraps around the overhang, so the lip point sat on the
tipping side: the counter-rotation cancelled the tip itself, and the
pen > -0.3 'near' band kept the hinge (and its ~25%/substep vy braking)
on for most of the fall. Now: contact only at pen >= 0; counter-rotation
only while pen > 0.05; ROT_SHARE 0.7 -> 0.85; MAX_TIME 0.6 -> 0.35.

## 2026-12-19: EDGE TUNING window + recovery knobs
All edge knobs moved out of the physics panel into a standalone EDGE
TUNING window (settings panel toggle), saved to edge_tuning.json next to
the game (loaded at boot, like beetle_tuning.json): support rule, Weight
Allowance (EDGE_COG_ALLOW cells, 1 = 3x3), tip axes, Tip Strength (now a
live field edge_tip_strength — was the compile-time EDGE_TIPPING_STRENGTH),
SCRAMBLE GRIP (new: while tipping, drive force + speed cap x Grip x
min(1, legs touching floor / Legs For Full Grip); lip kernel flags each leg
within 1.5 of the floor surface in lip_out[22:30]. Before this, grip while
tipping was FULL by accident — air_gap goes stale once support is lost),
Point Of No Return (EDGE_NO_RETURN_Y, was a fixed -5), hinge sliders,
straddle softening, live per-player readout, TIP TRACE toggle, SAVE /
RELOAD / RESET. tip_trace.csv gains legs_on + grip columns.

## Why the attempt failed anyway (process lessons)
- **Patch-sequencing a coupled system doesn't converge.** Five writers
  of pitch/roll in three phases; every local fix shifted the blame.
  The audit should have been FIRST, not step 6.
- **Three consecutive theory-only fixes each moved the wrong lever;
  one --tiptrace run found the real one.** Instrument before fixing —
  this project has now learned this lesson in perf AND in feel.
- **Never derive signs from code that might be dead.** Check call
  sites first (apply_bowl_tilt burned us twice).
- Feel-tuning done against a broken foundation (wrong frame, fighting
  restoring springs) is worthless — every constant tuned before V7/V8
  had to be re-tuned after.

## THE REWORK PLAN (when we pick this up)
Design it as ONE system with one owner per phase, built on the fixed
foundation, instrumented from day one:

- **Phase order matters.** Fix the FOUNDATION first, feel later:
  (a) falling-body gate (bug 3) — standalone, host/guest-unifying,
      invisible except during deaths;
  (b) kernel: rotation arg + body-frame + support-centroid pivot +
      hover/depth gates (bugs 1, 4, 6) — with --tiptrace ON and a
      one-session acceptance test: walk off N/S/E/W forward+backward,
      trace must show sign-stable, growing torque each time;
  (c) THEN the death-fall state machine: TEETER (supported partially,
      full collision, tip torque + counterplay) -> COMMIT (-5, leaves
      collision) -> TUMBLE (fulcrum-lite: extremity catches as
      inelastic contacts) -> gone. One doc-defined owner for
      pitch/roll per phase — nothing else writes tilt during a fall;
  (d) straddle support LAST (it was good; resurrect from the patch).
- **Sliders from day one** (Edge Tip Scale / Drop pattern was right),
  in the MAIN physics panel.
- **Acceptance tests, not vibes:** the 4-direction walk-off trace, a
  yin-yang eye crossing, a lives-mode bot canary for death-fall
  duration variance, and host-vs-guest death comparison once v6
  testing runs.
- Budget a full session for (c) alone. Do not stack it onto a ball
  session.
