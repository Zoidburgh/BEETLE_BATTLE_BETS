# Ten new stages (user 2027-01-02)

User: "continue to plan then design 10 new stages for me to test, expand the stage drop down so it can actually fit them. they dont need to be MAX size,
but can be on the bigger side and sloped. think how interesting geometries or organic designs can be leveraged, keep the stages elegant and take your time
to properly plan out something special".

## What makes a good one
1. ONE figure you recognise at once in the fixed camera. Everything on the board belongs to that figure.
2. The figure IS the gameplay: one reason why fights go differently here than anywhere else (written down per stage below).
3. Good ground is contested, and every strong place has its own danger (the higher the seat, the closer the edge).
4. The old rules hold: at most 2.5 up per voxel, straight down only at the board's edge, paths at least 12 wide, holes big enough for a beetle to
   really fall in (26+ across), no walls or pillars, no spiral or winding drains.
5. High ground to the back (-z), low ground to the camera (+z), so nothing hides the fight.
6. Four starting places, each player its own, facing the middle.

All are made like THE TITAN: one formula in sculpted.py gives the outline and the ground together.

## The ten
| Stage | Figure | Why fights are different |
|---|---|---|
| LEAF | a curled leaf with veins, a stalk, and bites eaten out of it | The sides curl up and roll you back to the middle; the bites and the eaten hole are where you die. The stalk is a narrow last stand |
| LOTUS | an open flower, seed head in the middle | Every petal climbs to a tip over nothing, deep gaps between them. Chase somebody up a petal and there is no way back but through you |
| GIANT HAND | an open hand, fingers curling up | The palm is a bowl that gathers everybody; each finger is a narrow climb over the knuckles. High finger = strong, but one way out |
| SCALLOP | an open shell, nine ribs from the hinge to the rim | Flat at the hinge, steeper all the way to the rim. The grooves between the ribs are lanes; from the rim you come down with all your speed |
| SERPENT | a snake in long bends, head raised | A rounded back: the middle is safe, both sides slide off. Humps hide and launch, neighbours can be seen across the gap |
| HONEYCOMB | ten wax cells, one without a floor | Ten small rooms with sloped walls, each its own depth. Over the wall into the next one, or into the one that has nothing under it |
| TWISTED RING | a ribbon that turns as it goes round | The lean changes as you go: here the bank holds you, a few steps later it pours you out. Where you fight is the choice |
| DAY AND NIGHT | yin and yang as hill and hollow | Two equal halves with opposite rules: the hill has a hole in it, the hollow has a peak in it |
| CALDERA | a volcano, blown open to the front | Fight for the rim: outside the long slope, inside the throat. The breach is the easy way up and everybody knows it |
| TERRACES | rice terraces around a valley | Flat steps with short steep risers: always a level ground to fight on, and always somebody one step above |

(GREAT WAVE was the plan, its first version looked like a shell, and the shell is the better figure.)
Spare ideas, not built: CRESCENT DUNE (gentle outside, steep inside), THREE WINDS (monkey saddle: three ridges, three valleys).

## Checks for each
steepest slope, widest reach (91), floor pieces (20 000 at most), all in one piece, starting places level enough, picture from the fixed camera and from
behind a beetle, a walk over it, 4-player fps, hazards leave nothing behind.

## BUILT 2027-01-02, waiting for the user's review
Menu: ARENA tab, now nearly as tall as the window, three groups FLAT / SLOPED / FIGURES (the "T: " in front of the names is gone). Star bytes 23 to 32.
| Stage | size (x, z) | ground | steepest | floor pieces |
|---|---|---|---|---|
| LEAF | 173 x 94 | 7 to 45 | 2.0 | 11398 |
| LOTUS | 166 x 160 | 5 to 42 | 1.2 | 12106 |
| GIANT HAND | 160 x 176 | 5 to 39 | 1.1 | 7165 |
| SCALLOP | 180 x 136 | 3 to 41 | 1.0 | 13376 |
| SERPENT | 177 x 117 | 2 to 25 | 2.0 | 8452 |
| HONEYCOMB | 168 x 122 | -2 to 25 | 1.8 | 15654 |
| TWISTED RING | 158 x 134 | 1 to 46 | 1.4 | 6955 |
| DAY AND NIGHT | 148 x 148 | 4 to 25 | 2.0 | 9591 |
| CALDERA | 146 x 146 | 1 to 40 | 2.1 | 10131 |
| TERRACES | 158 x 127 | 2 to 37 | 2.3 | 14145 |
Checked: two computer players + all hazards on each (520 steps): nobody stuck or sunk in, nothing left behind, most comets hit the board.
4 players: circle 12.7 / 13.1 ms a frame, TITAN 16.7 / 17.2, HONEYCOMB 17.3, TERRACES 16.3, LEAF 16.8 (about 58 to 61 fps). Parity flat 19/19, slopes 14/14.
Not checked: online, the other six types on them, whether the fights are FUN (the user's part).
Known: switching stages leaves beetles where they stand; where the new stage has no floor there they fall once (as on today's stages with holes).
