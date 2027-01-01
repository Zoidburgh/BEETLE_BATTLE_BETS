# TRAIN YOUR BEETLE (user's vision, 2027-01-01; an idea, nothing built, nothing decided beyond the first section)

## THE VISION (user)
Players train beetles. They choose how to spend their TRAINING BUDGET, then their beetles auto-battle other people's beetles. Depth: if big beetles are the meta, you train against
big ones, and so on.

Breed (body), train (mind), battle, and BETTING on the battles (user 2027-01-01).

## BETTING (proposal)
- In-game currency only, never bought or paid out: real money makes it gambling (licences, age limits, store rules). Even play money can raise the age rating: check before release.
- Skill, not luck: before a bet you see both bodies, records and past fights, not the training plan. Odds from what people bet (pool), or from fights simulated beforehand.
- Against thrown fights: no betting against your own beetle. The result must not be computable beforehand on a player's PC (referee picks the start late).

## WHY IT FITS (proposal)
- `breeding_plan.md` already decided: genes change SHAPE only, never raw stats. So breeding = the BODY, training = the MIND. Two halves of one beetle, neither is a grind for numbers.
- One brain shares its room and forgets what it does not practise. Annoying for our own bot, but here it IS the depth: training against big ones costs something elsewhere.
- A brain is 110 KB: easy to save, send to a friend, put on a ladder. Fights need no players online at the same time.
- The trainer already has the knobs: who it fights (--kinds, --mix), where it starts, what counts as a win.

## MEASURED (this laptop, 7 processes, 2026-12-31)
- 1 hour = 2.3 million decisions, roughly 22 000 fights. Most of the gain of that hour came in the first 8 minutes (from a brain that already knew a lot).
- A short training makes it better, hardly different (TEST 1, 2027-01-01).

## WHAT THE BUDGET BUYS (proposal)
- Budget = number of FIGHTS, never minutes: a fast PC must not make a better beetle.
- Sparring partners: type, size, weight, own older self, a friend's beetle. Situations: at the edge, from the side, from behind, when tilted. Arena. Temper: bold / careful (what a win and a fall are worth).
- Everybody starts from the same basic brain that can already fight. From zero would be hours of a beetle falling off.

## LIVE PRAISE AND SCOLDING (user's idea 2027-01-01, proposal, untested)
Watch it spar, press GOOD or BAD on the spot (known as learning from human feedback).
- A click counts for the last 1-2 seconds (people react late), strongest for the newest moment.
- Clicks are far too few to learn from alone: a person sees ~8 fights a minute, the trainer does ~370. So the clicks teach a small second net WHAT THIS PLAYER LIKES, and the beetle then
  practises hundreds of fights in fast forward with that taste added to winning and losing. Watch, click, "sleep", watch again.
- Winning always stays the biggest reward, or it learns to please and never wins. How much it listens = part of its character.
- Test without a player: a fake one that praises only hits from the side, ~50 clicks. Pass: clearly more side hits after a short practice, and it still wins.

## THREE WAYS TO TEACH, one loop (2027-01-01, user likes 1 and 2; proposal, untested)
1. SHOW: you play it, it copies you. 2. PRAISE: GOOD / BAD while it spars. 3. SPEND: the budget, who and what it practises against. After each: sleep = practice in fast forward.
- Showing (imitation learning): every step of a fight you play gives what the brain would have seen and what you pressed. 10 decisions a second: 10 minutes = 6 000 examples. Far too few from zero,
  maybe enough to bend a brain that can already fight.
- Copying alone breaks down in situations you never showed. So afterwards it practises for winning WITH a penalty for moving away from your style. That penalty is a knob for the player: "like me" <-> "win at any price".
- It sees 0.2 s late and you do too in your own way: line the examples up with what you had seen, or it learns to react before the reason.
- Test: our hand-written bot has a clear style, copy IT from 10 minutes of fights, then practise. Pass: another brain can tell whose child it is, and it wins more than the plain copy. Then the same with the user playing.
- YOU AS THE PRACTICE PARTNER (user's idea 2027-01-01, the heart of THE COMPLETE LOOP at the top of `game_vision.md`): the copy of you (your GHOST) is made once and used twice: as the start of a beetle that fights LIKE you, or frozen as the partner of one that learns to BEAT you.
  Training against itself does not give this by itself: both sides change and drift away from you, so the ghost has to stay frozen in the mix. Fits TEST 1: a person is a partner with another way of fighting.
  Live fights alone are few (~400 an hour at most, what the trainer does in 1-2 minutes). Risk: it finds the holes of the ghost, not of you. Cure: play again now and then, renew the ghost, keep other partners in.

### RESULT OF THE GHOST TEST, PART 1 (2027-01-01): YES, our bot's style can be copied, 5 minutes are enough for it
Code `ml/ghost.py`, scripts and recordings `../ml_runs/ghost/` (test1, rec, learn, exam, check). Our bot as a stag against rhinos (bot, level 3, 4, 5), 42 min recorded; every fighter 140 fights, the same ones. A few seconds of computing per ghost.
- A judge sees only the movement (16 numbers a fight: distance, speed, backing off, horn height ...), it knows our bot and 4 learned stags. It calls our bot "our bot" in 94% of fights, its ghosts 81% (2 min of play), 91% (5), 93% (10), 86% (20).
  Careful: it calls a beetle that presses random keys "our bot" in 52%, so this alone proves less than it looks.
- Harder judge, trained only to tell our bot from ONE other: other fights of our bot 48% (= cannot tell), ghosts 75-83%, our bot itself when it may only change keys 10 times a second with 0.1 s delay 85%, a learned stag 97-99%.
  So a ghost is not perfect, but about as near as our bot is to itself with slow fingers.
- It fights WORSE than the one it copies: won 13-20% (2 min of play: 6-9%), our bot 26%, with slow fingers 24%. More play helps slowly.
- Seeing its own last keys: presses the right key more often (horn 84% instead of 68% at 10 min), style and strength about the same. Starting from a brain that can fight instead of from nothing: no difference here.
- Not shown: a person. People plan, react later and change their mind; our bot mostly follows rules. Also open: does a beetle that practises against a ghost beat the REAL one more often?

## THE SLEEP = practice in fast forward (what ml/train.py does today)
Copies of the beetle fight without pictures, several fights at once. After every ~65 fights the brain is nudged a little: more of what was pressed in fights that went well, less of the rest. Then again.
- Measured with 7 processes: ~370 fights a minute, about 45 times faster than watching. Our stag, from the rhino's brain: 46% -> 82% against our bot in 8 minutes.
- What it practises in its sleep comes from the player: what was shown, praised, and bought with the budget. Size of a sleep = a number of fights, the same on every PC; a slow PC only sleeps longer.
- Decide: short naps (a minute, small change) or one long night. Could show dreams: a few of the real practice fights, the silly ones too.

## DREAMS AND TRAILER CLIPS: which fights are fun? (user likes watching dreams, 2027-01-01)
Every fight gets points while it runs, only the best are kept (all of them would be ~1 GB an hour as poses).
- Spectacle: height, tumbling, long fights that end suddenly, saved at the edge, both gone. Tried on 198 recorded fights: `python -m ml.fun_fights`, the usual fight throws 16 high, the top tenth 23 and more.
- Surprise: the trainer's second net guesses at every moment who wins. A big swing = a comeback or a blunder. Not tried yet, probably the best single number.
- Dumb: fell off alone, ran past, both slid off. For dreams these are as good as the great ones. Mix: one great, one dumb, one new (a move it did not do before the sleep).
- Missing: a player in the game that shows recorded poses (camera free, slow motion). Poses keep looking the same after physics changes.

## TEST 1: DOES TEACHING MAKE DIFFERENT BEETLES? (plan 2027-01-01, explain to the user first, then run on their go)
- Same start for all: one stag brain of middle strength (s1 after ~7 min, 68% in the exam): a finished one has little left to learn, and a player starts with a beginner.
- Three teachings, same amount (300 000 decisions, ~15 min, ~3 800 fights): A only heavy rhinos, B only light ones, C half and half. Opponent brains: see below. (Stats are per type, so learner = stag, opponent = rhino.)
- STARTED 2027-01-01 09:40 (runs t1_heavy_1, t1_light_1, t1_both_1, then _2). Heavy = Weight 1.5, Accel 1.5, Fwd Speed 0.85, turning 0.85. Light = Weight 0.7, Accel 0.8, Fwd Speed 1.2, turning 1.2 (`SETUPS` in ml/fight.py, only inside the training, measured there).
  With Accel left at 1.0 the heavy one was only slow and hit softer than a normal one.
- Opponent brains (proposal): practice against our hand-written bot, level 3, 4 and 5 mixed. Exam also against level 6, which none of them has met: learned to fight, or only learned these opponents by heart?
  Why not level 7: the half-trained stag (7 min) wins 16% and loses 79% against it. Bot 66/21, level 3 30/32, level 4 22/37, level 5 18/71 (won/lost, 120 fights each, normal weights, 2027-01-01).
- Each teaching TWICE with other luck: how far do A and A2 differ? That is the noise, only more than that counts.
- Exam: all six and the untaught start against heavy and against light, 280 fights each (luck ~ +-6 points). Plus style: seconds to win, attacks from the side, distance to the edge.
- ALONG THE WAY (user 2027-01-01): snapshots after 30, 60, 120, 210 and 300 thousand decisions (about 400 to 3 800 fights), each against heavy and light, 140 fights (A and A2 together 280). Gives the gap between A and B over time = how long a sleep has to be
  before it shows, and whether it is still growing at the end (then train all six on from their last snapshot). Done after the training, from the snapshots, so it costs no training time: ~20 min extra.
- Yes if: A beats heavy at least 10 points more often than B does, B beats light 10 more than A, both pairs agree. Also look at: did A get WORSE against light than the start (forgetting)? Is C nearly as good at both (then specialists are pointless)?
- Needs: the trainer with fixed opponent stats and a fixed opponent brain (small). About an hour of laptop time.

### RESULT OF TEST 1 (2027-01-01): NO, they got better but hardly specialised
- 12 600 fights, every brain got the same fights (`../ml_runs/teach_exam.py`, `teach_read.py`, `t1_exam.jsonl`). Won against heavy / light, two stags together, 560 fights each:
  start 24 / 40%, heavy-taught 39 / 56%, light-taught 37 / 61%, both 38 / 64%.
- Advantage of the right specialist at the end: +2.1 (+-4.8) against heavy, +4.8 (+-4.9) against light. Wanted: 10 each. Both together +3.5 (+-3.4, luck of the fights only, not of the training): tiny if real.
- Along the way (30, 60, 120, 210, 300 thousand decisions), mean advantage -0.9, -2.7, +2.3, -0.4, +3.5 (+-5): no clear growth. Nobody forgot: heavy-taught rose 40 -> 56% against light.
- "Both" is as good as the specialists at their own job: with these opponents choosing a practice partner means nothing.
- Level 6, never met, won against heavy / light (280 fights): start 11 / 29%, heavy-taught 21 / 36, light-taught 16 / 35, both 22 / 35. So part of it is real fighting skill, not only these partners by heart.
- Likely why (not proven): heavy and light ask for the same skills, the same brains steer both, and these stags still had the basics to learn (28-31% against level 5). 300 000 decisions = better beetle, not another beetle.
- Next test, when the user wants: partners that need different ANSWERS (other type or other fighting style, not only other numbers), or learning turned up (next section).

## HOW STRONGLY A BEETLE REACTS TO ITS TRAINING (user's idea 2027-01-01: overfitting as a tuner; proposal, untested)
- The player has to SEE that an evening of training did something. Our own bot should learn slow and steady; a player's beetle may learn strong and one-sided.
- Knobs, most direct first: practice partners (`--mix`, `--kinds`: fewer different ones = more one-sided), step size (`LR` 3e-4), how often each batch of fights is gone over (`EPOCHS` 4), brain width (128; indirect: wider can also learn slower, so it is not a clean knob).
- Too strong = good against the practice partner, helpless against anyone new, and it can unlearn the basics. Check every setting against an opponent it never met (level 6).
- Could be a breeding trait later: quick and one-sided or slow and steady.
- Only worth testing after TEST 1: if the specialists already differ clearly, nothing has to be turned up.

## HARD PARTS
1. TIME: 5 minutes on this laptop = about 190 000 decisions. Is that enough to feel a change? Unknown. Runs while the player is in menus, or slower beside the game.
2. SHIPPING THE TRAINER: PyTorch is big. The learning itself is small, plain numpy may do. The training world reads the game's source file: a release build has to carry that in some form.
3. CHEATING: a brain trained at home for a week looks like any other. Friends: does not matter. Ladder: train on a server (costs money) or accept it / separate leagues.
4. SAME FIGHT, SAME RESULT: two PCs may get different fights. One side has to be the referee (host, or a server).
5. BALANCE PATCHES change what brains are worth: say so, give free retraining after one.
6. WATCHING MUST BE FUN: show what it learned (before / after fight, "holds the edge 40% better"), not only a win rate.
7. Needs all beetles, sizes and later weapons in the training world, and the brain storage of ml_fighter_plan.md (old brains take new inputs, labels, own list per beetle).

## THEN, small steps
1. The test above. 2. Brain storage + all horned beetles, different sizes. 3. A plain training screen offline: pick partners, spend the budget, before / after fight. 4. Friends swap beetles, auto-battle on the host.
5. Breeding body + trained mind together. 6. Ladder, only if people like 3 and 4.

## TO DECIDE WITH THE USER
- Is this THE game, or a mode beside the fights people play themselves?
- Can you also play your own beetle, or only train and watch?
- Training budget: earned by fighting, or the same for everybody per season / tournament?
