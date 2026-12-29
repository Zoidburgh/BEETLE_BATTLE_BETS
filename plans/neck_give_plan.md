# THE NECK GIVES (giraffe; built 2026-12-30, NECK_GIVE 1, user tests)

User: the giraffe gets tilted so easily by seemingly small hits to its horn. Idea agreed: a hit first turns the neck, only the rest tips the body.
It must feel natural although the player steers that neck.

## What was going on (measured, `neck_give_check.py`)
- Level hits tip nobody much (all 8 types: 1-4 deg on average, giraffe 3).
- A horn coming UP under the neck did it: one light touch = ~54 deg on average, up to 63. Lift Tip (17) multiplies the tipping of every lift,
  the stiff neck passed all of it on to the body.
- The high neck is a long lever too: the same push at the highest point tips it ~2 x as fast as a rhino.

## The rule
1. A hit on the neck also turns it at its joint (by its real weight and shape), so the struck bit gives way and the whole hit is smaller.
2. The share the neck gives also counts for what Lift Tip adds: that turns the neck, not the body.
3. Muscles hold it: under NECK_HOLD (0.3 rad/s) nothing moves (touching, leaning). A harder hit breaks the hold, it swings on for ~NECK_STOP (0.2 s).
4. Keys always work on top. Swinging against the hit = twice the muscle. It stays where it ends up, no springing back.
5. As far as it goes that way = stiff again, the body takes the rest.
6. Whoever drives the hit is tense (share of the closing speed that is its own): its own attacks stay strong, like the legs (Bracing).
7. What a hit gave the neck is no swing of its own (else Lift Tip multiplied it: feedback).

## Numbers, old -> new
- Lifts that catch the neck (39): body tipped 54 -> 31 deg, over 45 deg: 32 -> 7. Neck turns 18 deg on average.
- Charges into it from the front: neck turns 5 deg (most 12), body pushed 6.3 -> 5.1.
- Its own attacks: ram 6.1 -> 6.9, lift tips 50 -> 45, throws 4.7 -> 2.2 high, side swing the same.
- Fights without a giraffe: the same.

## Worked / did not work
- Did NOT work: strong muscles that stop it fast (40 rad/s^2): they held even full charges, the neck never moved.
- Did NOT work: only making the hit smaller. The tipping of a lift is made up (x 17), so the neck has to take its share of that too.
- Did NOT work: giving in its own attacks: its lift pushed 14.8 -> 9.9.
- Worked: a hold that breaks + swinging on, tense behind its own hits.

## Later
- User verdict, then maybe every horn by the same rule (long thin ones give more, short thick ones hardly): add their part to NECK_PARTS.
- Ball, bomb and hazards still find a stiff neck. Not online (like all new hits).
- Its own throws are lower (4.7 -> 2.2): look again if the user misses it.
