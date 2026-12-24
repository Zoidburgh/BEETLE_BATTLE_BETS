# Hit Pop plan (2026-12-25) - hits throw you up as well as back

Why: findings ## 14. Hits push sideways in one step, but the upward ram pop is spread over ~15 steps and never beats gravity;
it also ignores where you were hit and is blocked while a knock window (0.7 s) is open.

## Rule (one, for every real hit, no timer)
upward speed = HIT_POP x sideways speed the hit gave x (1 + up), up = -1..1 from the measured surface direction
(horn under you > 0, level 0, on top < 0; no direction measured = 0).
- Given at once, like the sideways push. Raises vy TO that value, never adds to it: a train of contacts cannot stack.
- Only real hits (the existing > 6 u/s test), only a grounded beetle (air nudge owns airborne). Weight already counts, because
  it uses the sideways speed received. vy cap 20 stays.
- Horn lift (pitching up under someone) untouched.

## Tuning: ONE slider
COMBAT FEEL "Hit Pop (0 old)", 0-2, start 0.9. 0 = today's ram pop exactly. Remove the Ram Pop + Ram Pop Cap sliders.
Print HIT_POP in the perf log. HIT_POP needs no renderer / GPU change (direction already in contact_surface_pack).

## Numbers (sims, 3 seeds, 54 fights per row; rhino/stag/hercules, flat floor)
first big hits: rise, over 1 voxel | highest in a fight mean / max
now 0.48, 5/57 | 1.5 / 7.4      .6: 0.88, 9/56 | 1.9 / 8.5     .9: 1.29, 25/57 | 2.2 / 7.4     1.2: 1.58, 38/60 | 2.4 / 7.4
Distance unchanged (5.4-5.9). Repeat big hits pop too (.9: 1.00). Direction alone was tested and rejected: only 6 of 79 real
hits came from below, average rise 0.05-0.08. Direction is trustworthy: sign right in 93% of clear cases, jitter p90 0.14.

## Steps
1. Build behind the slider; check slider 0 = identical fights to now, then the table again with the real code. Commit.
2. User tests 0.9 vs 0. Watch: too floaty (airborne = no traction), kills easier or harder, clipping, slopes and edges
   (popped beetles near a rim; not covered by the sims), long horns, 4 beetles.
3. Keep: remove the old ram pop code. Not good: slider 0, or git revert of that one commit.
