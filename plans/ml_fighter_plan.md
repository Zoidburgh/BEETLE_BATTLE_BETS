# LEARNING FIGHTER (user 2026-12-30: a fighter that learns by itself, for single player and to show the process as marketing)
Goal now: PROOF that it learns and gets better: rhino against rhino, flat round board, no weapons. The game's physics keep changing meanwhile, so everything here
must survive that: a change may cost a retrain from the last brain, never a rewrite. (Replaces the old REINFORCEMENT_LEARNING_GUIDE.md one folder up: other physics, other keys.)

## MEASURED (laptop, 8 cores, no NVIDIA card)
- Fight simulator: 9 x real time alone, about 39 x with six at once. One hour = 39 h of fights = about 2.8 million decisions of both beetles at 10 a second; a night of 8 h about 22 million.
- PyTorch 2.16 CPU in its own environment `BBBB/ml_env` (sees the game's numpy, the game never sees it). One learning pass over 65 000 decisions: 0.2 s, so the FIGHTS are the bottleneck, not the learning.
- A brain of 92 000 numbers thinks in 0.014 ms in plain numpy (today's bot about 0.2): the game needs no PyTorch.

## WHAT CAN GO WRONG, AND THE ANSWER
1. THE SIMULATOR IS NOT THE GAME. It runs the real hit, slope and leg functions, but the keys -> drive -> floor part of the main loop is a COPY in the test tools, and copies drift: found wrong
   several times on 2026-12-30 alone (tilt note missing, narrow paths, charge still counted the old way in bot_duel_check.py, flat boards run as terrain).
   -> One world file `ml/world.py`, nothing else copies the loop. PARITY CHECK before any long training: the same keys in the real game and in the simulator, compare speed, turning, charge, hits, falls.
   -> Real cure, later: move that part of the main loop into functions which the game AND the simulator call. Do it when the physics settle; it also helps online play.
2. THE PHYSICS CHANGE DURING TRAINING. -> Every run gets a frozen copy (beetle_physics.py, simulation.py, beetle_tuning.json, the tools), and each brain file says which one it learned in. Tuning goes on undisturbed.
3. EVERY TUNING CHANGE MAKES THE BRAIN WRONG. -> Weight, legs, grip, hit strength, slide and charge vary a bit (about +-15%) from fight to fight, so it learns to fight, not to use one exact number.
   After a change: test the old brain first, retrain FROM IT only if it got worse.
4. THE INPUT LIST CHANGES (new beetle, new rule). -> Everything as seen from the beetle and in real units: distances, speeds, tilt, charge, floor in 16 directions, slope. The beetle type as its STATS (weight, speed,
   charge, reach, horn limits), not as a name, so a retuned or new type is not a stranger. The list has a version and only grows at the end; new inputs start with zero effect, so old brains still load.
5. NOT HUMAN. -> 10 decisions a second, sees everything 0.2 s late, keys go through the bots' own `_bot_fingers`. Never sees the other one's keys, only what is on the screen.
6. LEARNS THE WRONG THING (runs circles, waits, jumps off). -> What counts is winning: +1 throw the other off, -1 fall off, a draw counts a little against both. Small help at the start (getting closer, pushing the
   other to the edge), faded to zero later. LOOK at fights at every stage, not only at the numbers.
7. FORGETS, or only beats itself. -> Opponents mixed: itself, its own older stages, today's bot, a standing and a running dummy.
8. FOOLED BY LUCK. -> Always the same exam: 200 fights against a frozen copy of today's bot, sides swapped, win rate with its error (about +-7%). Never train on the exam's seeds.
9. FINDS HOLES IN THE PHYSICS. -> Wanted: write each one down, fix it in the game (no patch in the training), keep the clip.
10. THE LAPTOP. -> Saves every 10 minutes and can go on from there; pauses by itself when the game is opened; low priority; one core stays free. Results in `BBBB/ml_runs`, outside the repo.
11. SHIPPING. -> A brain is one small file read by numpy, plugged in where get_bot_inputs is. Runs on the host like every bot. If the file is missing or of a wrong version: today's bot.

## STEPS (each has to pass before the next)
- [x] M0 PyTorch in its own environment, speed measured.
- [x] M1 DONE 2026-12-30: walking, turning, charging, falling identical to the game; first hit within about 3%; tangled fights drift apart (up to 46 voxels), but the game does that against itself too (18): it measures touches on the last drawn picture. Same outcome in most of 19 situations. About 30x real time in one process. Flat round boards only so far. After a big physics change run it again: `python beetle_physics.py --parity`, then `python -m ml.parity`.
  `ml/world.py` + parity check with the real game. Pass: speeds, turning and charge within about 5%, hits and falls alike. (Needs the game to run a minute: ask the user first.)
- [x] M2 DONE 2026-12-30: 14.5% -> 100% of 200 exam fights after 1.1 min of training (run m2_rhino). It turns to the other one, meets it horn first and drives. For comparison: hand-made "turn and drive" 25 of 25, random keys 10 of 25. `ml/fight.py` (what it sees, keys), `ml/train.py` (training).
  Learns to push a standing rhino off. Pass: over 90% within one evening. If not: the setup is wrong, stop and look.
- [x] M3 DONE 2026-12-31: run m3_rhino (61 min, rhino only), then m4_both (60 min, 2.3 million decisions, FROM m3): one brain for stag AND rhino, all four pairings, 50% itself / 20% older / 30% our bot.
  New, stricter count: a win only counts if the winner is still on the board 1.5 s after the other one fell. Under it the old rhino won only 50% (in 45% both went over); now rhino 91%, stag 86% (56 fights each).
  Against the old trained rhino brain (140 fights each): as rhino 59 won : 26 lost, as stag 56 : 25, the rest both fell. Our bot is too easy now: measure new brains against m4_both, not only against the bot. Most of the gain came in the first 8 min.
  Best against best (560 fights): rhino 56%, stag 42%, rest draws. NEXT RUN: start about a third of the fights at the match start spots (20 left / right, facing each other): every round in the game starts there now, training starts are random.
  `python -m ml.train NAME --from BRAIN --kinds stag-stag:0.3,stag-rhino:0.3,... --mix self:0.5,old:0.2,bot:0.3 --every 7.5`
- [ ] M4 BUILT 2026-12-30, user play-tests: window LEARNED FIGHTER, level slider; plays beetle 2 in a local match, rhino bots in a bot match. Levels = files in `brains/`, made by `python -m ml.make_levels`. Sliders for beetle 1 and beetle 2 since 2026-12-31 (both on = they fight each other). FIXED: ran over the edge behind the one it threw off (training ended there).
  In the real game as a bot choice; the user fights it. Pass: feels fair and not jittery, and as good as in the simulator.
- Later, when physics and tuning are final: all types (one brain), arenas with holes and slopes, weapons, fighting styles and switching between them during a match (this is the "adapts to you"), generations as difficulty levels.
## FOR THE VIDEOS, from the first run on
- Keep a brain at fixed points (start, then more and more rarely) and the same few fights of each as recorded POSES, not only keys: keys play differently after a physics change, poses always look the same.
- Say clearly: it learns to fight by itself. Not AI made art.

## NEW EYES: what the beetle sees (user 2027-01-01: "don't forget")
Now 71 numbers: itself, the other one, both beetles' stats, the edge in 16 directions. It does NOT see:
- [ ] its own and the other's SHAPE (horn length, body sizes, legs): first, needed for bred beetles and for changed horn sizes
- [ ] slopes: ground height around it (the edge directions could carry it)
- [ ] hazards, weapons, ball: each also needs the training world to run that part of the game (call it from its step, next to fight_step())
- [ ] more than one opponent (3-4 beetles)
- Cost, measured 2027-01-01 (928 decisions): seeing 1.8%, thinking 1.0%, the fight itself 97.3% of the time. So more numbers hardly slow a fight down. What does cost: it needs MORE fights to learn what to do
  with them, and slopes, hazards and more beetles make the fight itself slower to calculate.
- Old brains go on: `ml/brain.py` adds the new inputs with zero effect, further training gives them a meaning. New version number in `SEES`. Add several at once, then one training.

## ONE FIGHT STEP (agreed 2027-01-01): NOW IN `fight_step_plan.md`. Part A done: game and training call the same functions, BLOCKS / LEFT_OUT / the alarm below are history
Today the training picks 28 of the 142 pieces of the game loop by their text (`BLOCKS` in ml/world.py) and runs them. New pieces were not noticed.
- [x] ALARM 2027-01-01: a piece in neither `BLOCKS` nor `LEFT_OUT` stops the loading and names its line. Tried with a new loop, switch and call: all caught. It only sees whole pieces of the loop:
  a change inside a left-out piece, or something outside the loop that moves beetles, is only found by the parity check.
- [x] PARITY CHECK again 2027-01-01 08:17: still fine with the ground rule for horns. 8 of 19 cases exactly the same, the others drift apart after a touch; 18 of 19 end with the same one falling, or nobody
  (random keys 4: the other one). Run it after every change of the physics, before training.
- SPEED MEASURED 2027-01-01. Training fight (one process, no other training): 1.14 ms per step. Hits 48% (`beetle_hit`), standing and leaning near the edge ~14% (`_lean_on_flat`), horn against the ground ~6%. No single slow
  spot: thousands of small numpy calls. Game, 2 learned beetles, flat round board, 1 minute: 71 fps, frame 11.3 ms = drawing 5.7, windows 1.5, physics 1.3, beetles 1.2, present 1.1. With 2 beetles drawing decides, not physics. 4 beetles not measured.
- [ ] THE REAL FIX: the fight physics move out of the main loop into functions of their own file, called by the game and by the training. Hazards, ball, weapons, online stay separate calls around them.
  1. Record hits and fights (existing check tools) before. 2. Move, change nothing. 3. Same numbers after, bit for bit, in the game and in the training. 4. BLOCKS and LEFT_OUT go away.
  5. Only then speed up, each step checked the same way; measure fights per minute in the training as well as fps.
- Stays double even then: WHERE beetles touch and their lowest points, measured by the graphics card in the game and done again on the processor in the training. Compare those two directly, on the same poses.
- OLD RUNS: load them from inside their own folder (../ml_runs/RUN/game has its own ml/), not with today's ml/world.py: m2_rhino and m3_rhino need the old one.

## s1_stag_scratch (2027-01-01): a stag from nothing, 3.2 M decisions, 104 min, only against stags
- Against today's stag (m4_both, 5.5 M in all, came from the rhino): 280 fights, 53% won = level within luck. Against today's rhino 46% (today's stag 39%, maybe luck). Against the first rhino with the same practice (m3, 3.2 M): 49% won, 32% lost, 19% both.
- So the detour over the rhino brought no lasting gain for the stag. Won 43% of the exam after 3 min, 73% after 12, 85% after 30, ~90% at the end: most of it comes early.
