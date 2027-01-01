# ONE FIGHT STEP for the game and the training (agreed 2027-01-01, started 2027-01-01)

## Why
The training cuts 27 pieces out of the game's main loop by their text and runs them (`BLOCKS` / `LEFT_OUT` in ml/world.py). That works, but every change of the loop can break it, and nothing that
only the game does is seen by the training. After this, both CALL THE SAME FUNCTIONS. Then a speedup, a new setup per beetle or a physics change is made once and counts for both.

## Measured before (2027-01-01)
- In the main loop: 27 pieces, 991 lines. They reach 180 plain functions (5 170 lines), the class Beetle and 3 measurements the graphics side does (lowest points, who touches whom, voxels near a spot).
- They use 391 names. Nearly all are numbers set once, or scratch values of the loop. Really shared with the rest of the game and changing: about 20
  (physics_frame, active_player_count, TERRAIN_ON, the keys, the floor heights, hole / shrink / broken board, silk, network_manager).

## Steps. Each one: plays exactly the same, checked, own commit
- [x] (2027-01-01) A. THE PARTS BECOME FUNCTIONS, still in beetle_physics.py: fight_keys (what the keys do), fight_move (speed and turning become movement), fight_falls (over the edge or not), fight_floor (standing, leaning,
      landing), fight_edges (what holds it at an edge), fight_touch (beetle against beetle), and fight_step = all of them in order.
      The game calls the parts with its ball, hazards, weapons and online between them; the training calls fight_step. BLOCKS and LEFT_OUT are gone.
      Checked: moved code = old code (script), 40 fights bit for bit, real game old against new the same in 13 of 19 cases (old against itself: 12), all types over 9 arenas + ball bowl without errors.
- [ ] B. OWN FILE fight.py: these parts, their 180 functions, Beetle and their numbers. Imported normally by both: no more picking functions out of the text. The ~20 shared values live there, the game sets them
      there. The 3 measurements are handed in from outside (graphics side in the game, processor in the training).
- [ ] C. STATS PER BEETLE: weight, speed, turning ... belong to the beetle, not to its type (today `BEETLE_TYPE_STATS`). A beetle starts with its type's values, so nothing changes until somebody changes one.
      Needed for setups, breeding, raised beetles; the training can then vary them from fight to fight.
- [ ] D. SPEED, only now (open_list section 0, item 8). Measure fights per minute AND fps before and after each step.

## Checks (short ones)
1. The moved code is the old code: compared piece by piece by a script, not by eye.
2. 40 fixed fights in the training, 17 759 steps: bit for bit the same (hash 97e8a45d8131ca268d236344b08d876f with today's tuning files).
3. Real game `--parity`: ALL 19 cases repeat themselves exactly (since 2027-01-01 evening) and must stay the same. They did not before because the legs' walk runs by the real clock and touches are measured on the
   drawn legs; the test now gives every picture exactly one step of time. To compare with an older version, give that one the same three lines (`if PARITY:` in the main loop) and today's ml/parity.py.
   The version before all speed work (4da568c) and the one after it: the same in 19 of 19.
   Game against training: no difference at all in 9 of 19 cases, the others differ from the first touches on.
4. Real game with two beetles over flat, sloped and holed arenas, all types, the ball: no errors.

## Stays double, on purpose
WHERE beetles touch and their lowest points are measured by the graphics side in the game and on the processor in the training. Parity compares the outcome; comparing the two directly on the same poses is still open.
The ALARM for new pieces goes away with the lists. What replaces it: whatever moves a beetle in a plain fight goes INTO a fight_ function, and the parity check runs before every training.
