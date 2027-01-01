"""WHERE THE CAMERA STANDS (plans/bigger_world_plan.md). Only math, no game state: heights over the board's zero, angles in radians, x / z from the middle."""
import math
import numpy as np

HALF_VIEW = math.radians(22.5)      # the picture is 45 degrees high
MOST_STEEP = math.radians(75.0)     # 3rd person never looks down steeper than this to see over a hill
SEE_OVER = 4.0                      # it looks past a hill this far above it, down to its beetle's feet
AIR_ROOM = 0.6                      # thrown high, your beetle goes up to here on the screen (0 middle, 1 top), then the camera rises with it
FILL = 0.94                         # fixed camera: how much of the screen a big board may fill
HEADROOM = 8.0                      # ...with room for a beetle standing on it


def over_hills(height, back, behind):
    """3rd person: how much steeper it has to look down to see its beetle. height, back: where it normally is, from the ground the beetle is on.
    behind: (how far behind the beetle, how much higher than the beetle's ground) of the ground on the way to the camera."""
    need = max((math.atan2(up + SEE_OVER, far) for far, up in behind), default=0.0)
    return max(0.0, min(need, MOST_STEEP) - math.atan2(height, back))


def air_room(height, back, pitch):
    """3rd person: how high over the camera's ground the beetle can be until it is at AIR_ROOM of the screen."""
    return height - back * math.tan(pitch - math.atan(AIR_ROOM * math.tan(HALF_VIEW)))


def back_to_fit(points, height, back, pitch, wide):
    """Fixed camera (in the middle, `back` toward +z, `height` up, looking at -z and `pitch` down): how far it has to go straight back
    until all points (n x 3) are on the screen. wide = screen width / height. 0 = all there already."""
    d = points - np.array((0.0, height, back))
    s, c = math.sin(pitch), math.cos(pitch)
    deep = -d[:, 1] * s - d[:, 2] * c                       # how far in front of it
    up = np.abs(d[:, 1] * c - d[:, 2] * s)                  # how far from the middle of the picture, up or down
    t = FILL * math.tan(HALF_VIEW)
    return max(0.0, float((up / t - deep).max()), float((np.abs(d[:, 0]) / (t * wide) - deep).max()))
