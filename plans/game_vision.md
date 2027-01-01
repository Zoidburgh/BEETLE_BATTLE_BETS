# WHAT THIS GAME COULD BE (2027-01-01, a map of options, nothing decided)
How it would be built, the hard parts and the first tests: `train_your_beetle_plan.md`. Bodies: `breeding_plan.md`. How the brains work today: `ml_fighter_plan.md`.
(user) = the user's idea, (Claude) = proposal.

## IN ONE LINE (Claude)
Breed a beetle. Teach it to fight. Bet on it against your friends.
The feeling: YOU RAISED IT, AND NOW YOU CAN ONLY WATCH. It wins with what you taught it, or slides off the edge because you never practised that.

## >>> THE COMPLETE LOOP: FIGHT IT, LET IT SLEEP, IT COMES BACK STRONGER (user 2027-01-01: "good potential, fulfilling, complete idea". The strongest candidate so far) <<<
1. YOU FIGHT YOUR BEETLE, about ten minutes. The game makes a GHOST of you from it: a frozen copy of how you play.
2. IT SLEEPS: thousands of fights in fast forward against your ghost (and others, so it does not only know you).
3. IT COMES BACK STRONGER and you feel it in your own hands. Your old trick fails, you have to find a new one. So BOTH learn: it from you, you from it. Then again from 1.
4. YOU SEND IT OUT:
   - to a TOURNAMENT against other trained beetles,
   - to a FRIEND'S GHOST, any time, the friend need not be online (also as practice before you meet),
   - to the FRIEND IN PERSON: your beetle against their hands.
5. What happened out there tells you what to teach next.

Why it is complete (Claude): playing, training and friends all feed each other, nothing is a side mode. Playing well yourself makes the better teacher. Losing always has a next step. A handful of friends is enough, nobody
has to be online at the same time. And it needs few menus: the training IS a fight.
The real choice: WHO does it practise against tonight? Me, my friend's ghost, or what will turn up in the tournament. That only means something if it makes different beetles (TEST 1 with heavy / light: it did not. People as
partners are untested).
What works today: training in fast forward, beetle against beetle, person against learned beetle on one PC. Missing: recording what a player sees and presses, making the ghost, a screen for it, sending brains to friends, online fights with them.
Could break it: ten minutes may be too few for a ghost that feels like you (test 3 below, the first thing to find out). It may find the holes of the ghost instead of beating YOU. Too strong too soon is no fun: size of the sleep = the knob.
Ask the player before their ghost is given to anybody.

## ONE EVENING (Claude)
Friends meet in a lobby. Everybody brings a beetle. Look at the others, place bets, watch fights of a few seconds each. Somebody's champion gets launched by a tiny stag. Everybody goes home
knowing why they lost, praises and scolds a bit, lets it sleep, and is back for the rematch.

## THE PARTS
| Part | What it is | State |
|---|---|---|
| Fight yourself, friends online (user) | the game as it is | works; the new physics never tested online with a real person |
| Fight a learned bot (user) | levels 1-7, stag and rhino, round board | works |
| Train (user) | spend a budget: sparring partners, situations, temper | trainer works, no game screen |
| Praise / scold live (user) | GOOD / BAD while it spars, then it sleeps and practises | idea, untested |
| Breed (user) | shape only, never raw stats; child may inherit the parent's brain | plan exists |
| Auto-battle (user) | trained beetles fight each other | works for two on one PC |
| Bet (user) | in-game money only | idea |

## WHAT OTHER GAMES SHOW (searched 2027-01-01; sales from press and trackers, roughly)
- Cheap physics chaos with friends sells: R.E.P.O. ($10) ~18.5 M, PEAK ($8) ~15.4 M. Short, clumsy, good in clips. Many copies of it fail.
- Breeding: Mewgenics, 1 M in a week (famous developer). Training then racing: Umamusume, over 87 000 at once on Steam. Fake-money bets on computer fights: Salty Bet, running since 2013.
- Bugs: Kabuto Park ($5), 20 000 in the first week, hoped for 1 000. Beetle Sumo, a beetle party game: a handful of reviews. So beetles + party alone is not enough.
- "Train an AI" as the pitch stays small (AI Arena, Gladiabots): hard to get into. Say raise and teach, not AI.
- Ratings: Balatro first got PEGI 18 for its gambling theme, 12 after an appeal.

## NOT TALKED ABOUT YET (all Claude; the first reactions of the user are marked)
- **TEACH BY SHOWING (user likes it, 2027-01-01: "program" your fighter by playing):** you play your beetle yourself and it copies you, then practises on its own. Joins the two halves of the game: good players and good trainers both matter.
- FIGHT NEXT TO IT: 2v2, you and your own beetle.
- WHILE YOU WERE AWAY: it fights other people's beetles overnight, in the morning you get a short report and the best clip.
- **STREAMER BEETLE (user likes it):** the chat praises, scolds, names and bets on it. Probably the cheapest way to be seen.
- THE STABLE: three beetles, you pick who fights whom after seeing the other side's three. Makes specialists worth having.
- LEGENDS: beetles we train for days, one new boss a month. "Has anybody beaten it yet?"
- LEND AND SPAR: use a friend's beetle as a practice partner, share it with a code.
- A LIFE: it grows old, retires into a hall of fame, its line goes on in its children. Makes breeding matter and losing it hurt.
- SEASONS: each one bends a rule (ice, heavy hits, tiny board), so an old champion has to learn again.
- BEETLE BALL TEAMS: trained beetles play the ball mode.
- CLIPS BY ITSELF: the game saves the wildest throw of the evening.

## DAILY TOURNAMENT (user's idea 2027-01-01; the form below is Claude's proposal, nothing decided)
Everybody trains with the same number of sleep fights, then the tournament plays by itself and everybody watches (and bets).
- DAILY: all start from the SAME beetle and the same budget, today's rule on top ("heavy rhinos, small board"). Only the teaching decides, a new player can win on day one. Then it is gone.
- WEEKLY: bring your own raised beetle, in weight or experience classes, or the oldest always win.
- Best of 3 or 5: single fights between equals are close to a coin toss (our best rhino against our best stag: 56 to 42).
- ONE computer plays the tournament and sends the recorded fights, all others play them back (`fight_player_plan.md`). Nobody has to calculate the same fight, all see the same.
- Cheating: a brain trained at home can have had more fights than allowed. Among friends no matter; for strangers the training has to run on our server (costs money per player) or be replayed there as a check.
- Few players at first: fill up with our own trained beetles. Start: a tournament for one lobby of friends, 4-8 beetles, whenever they want. The daily one for everybody later (size 3: servers).

## THREE LAYERS OF CHOICE: BODY, SETUP, BRAIN (user 2027-01-01: "a stag with higher spin but less walk speed for the tournament", or slightly other shapes; layers = Claude's proposal, not decided)
- BODY = breeding, slow, for good: horn, size, legs. The body decides the rough stats (weigh-in of `breeding_plan.md`: shape only, never raw stats. User's decision of 2026-12-17, still stands unless the user changes it).
- SETUP = before a tournament, free to change: a few points to MOVE, never to add. More turning costs walking speed. Small range (first idea +-10-15%), the same for everybody.
- BRAIN = teaching. It has to fit body and setup, that is the depth: change the setup and it fights a bit wrong until it has slept again.
- Already there: the training varies weight, acceleration, speed, charge and turning by +-15% in every fight and the brain sees these numbers, so one brain should cope with such setups (not tested setup by setup).
- Missing: it does not see SHAPE (NEW EYES in `ml_fighter_plan.md`).
- Missing: stats belong to the TYPE (`BEETLE_TYPE_STATS`), in the game and in the training. Two stags with different setups in one fight need stats per BEETLE, and the training has to vary them per beetle. Do it with ONE FIGHT STEP.
- Balance check for free: let setups fight each other by the hundred over night. One that beats all others = the exchange rate is wrong.

## HOW FAR TO GO: THREE SIZES (Claude)
1. PARTY GAME: friends + learned bots, cheap. Nearly there. Risk: fun for an evening, forgotten.
2. RAISE A FIGHTER: 1 + training, praise, auto-battle, betting with friends. The hook. **Recommended aim.**
3. THE WHOLE WORLD: 2 + breeding, lines, seasons, ladder, servers. Only after people love 2.
The Steam page says Q1 2027. That fits size 1, not size 2: a free test with friends first and moving the date is the user's decision.

## WHAT DECIDES IT, cheapest first
1. Does training make DIFFERENT fighters, not only better ones? FIRST TRY 2027-01-01: no. Heavy or light practice rhinos: all better, hardly different. Again with partners that FIGHT differently.
2. Does a beetle visibly change after ~50 clicks of praise and scolding? (same)
3. Can it copy a STYLE from about 10 minutes of play? First our hand-written bot's, then the user's. (Claude: start with this one, the user can feel it, and THE COMPLETE LOOP hangs on it.)
4. Then, with a small version: do friends say "again" after losing with a beetle they trained? (one type, a few sizes, one training choice, one fight)
If 1 to 3 all fail, the idea needs another shape. One that works is enough to go on. If 4 fails, stay at size 1.

## QUESTIONS FOR THE USER
- Main game or a mode? Play your own beetle too, or only raise it (THE COMPLETE LOOP says: you fight AGAINST it)? Budget earned or the same for all?
- How long should one "sleep" take: seconds, minutes, over night?
- Cute, funny or serious? It decides names, sounds, look and the trailer.
