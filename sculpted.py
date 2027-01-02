"""Sculpted arenas: outline and ground out of one formula, for boards that are a FIGURE instead of a circle or a hexagon.

A sculpture is a function (X, Z) -> (d, h) on numpy arrays, world coordinates from the middle: d = distance to the outline (< 0 = board; exact
only close to the outline, that is all the drawing needs), h = height of the ground, going on smoothly past the outline.
Rules (plans/terrain_arenas_plan.md): at most 2.5 up per voxel, straight down only at the board's edge, nothing further out than 91, top 48."""
import numpy as np


def _ease(t):
    t = np.clip(t, 0.0, 1.0)
    return t * t * (3.0 - 2.0 * t)


def _join(a, b, k):
    """The smaller of two distances, the corner between them rounded over k (= two shapes grown together)."""
    h = np.maximum(k - np.abs(a - b), 0.0) / k
    return np.minimum(a, b) - h * h * k * 0.25


def _over(a, b, k):
    """The higher of two grounds, the crease between them rounded over k."""
    return -_join(-a, -b, k)


def _along(X, Z, a, b):
    """(distance to the line from a to b, how far along it 0..1)"""
    dx, dz = b[0] - a[0], b[1] - a[1]
    t = np.clip(((X - a[0]) * dx + (Z - a[1]) * dz) / (dx * dx + dz * dz), 0.0, 1.0)
    return np.hypot(X - a[0] - t * dx, Z - a[1] - t * dz), t


def _egg(X, Z, middle, length, width, top, edge, full, rear=0.0):
    """One domed plate (half length, half width): (0 middle .. 1 edge, distance, height). full = how flat its top is, rear = wider at the back."""
    x = (X - middle) / length
    z = Z / (width * (1.0 - rear * x))
    r = np.sqrt(x * x + z * z)
    d = np.where(r > 0.05, r * (r - 1.0) / np.maximum(np.hypot(x / length, z / width), 1e-6), -min(length, width))
    return r, d, top - (top - edge) * np.minimum(r, 1.25) ** full


# hip, knee, foot (x, z to one side), height of the knee
TITAN_LEGS = (((14, 16), (33, 52), (52, 78), 18.0), ((-12, 22), (-14, 57), (-6, 79), 17.0), ((-36, 24), (-56, 58), (-76, 77), 18.0))


def titan(X, Z):
    """THE TITAN: the board is one giant beetle, head toward +x. Two wing cases with a valley between them, a deep waist, the neck shield, the
    head, six legs to walk down over the knee to the foot, and the horn: up to 48, forked, nothing under it. Both sides are the same."""
    A = np.sqrt(Z * Z + 0.01)
    r_wing, d_wing, h_wing = _egg(X, A, -43.0, 47.0, 40.0, 24.0, 3.0, 2.5, rear=0.10)
    _, d_neck, h_neck = _egg(X, A, 17.0, 26.0, 31.0, 26.0, 3.0, 2.4, rear=0.08)
    _, d_head, h_head = _egg(X, A, 39.0, 15.0, 17.5, 18.0, 11.0, 2.2)
    h_wing = h_wing - 6.0 * np.exp(-(A / 8.5) ** 2) * _ease((1.1 - r_wing) / 0.6)
    d = _join(_join(d_wing, d_neck, 12.0), d_head, 12.0)
    h = _over(_over(h_wing, h_neck, 7.0), h_head, 7.0)
    for hip, knee, foot, top in TITAN_LEGS:
        d1, t1 = _along(X, A, hip, knee)
        d2, t2 = _along(X, A, knee, foot)
        l1, l2 = np.hypot(knee[0] - hip[0], knee[1] - hip[1]), np.hypot(foot[0] - knee[0], foot[1] - knee[1])
        mid = _join(d1, d2, 8.0)
        w = _ease((d1 - d2) / 10.0 + 0.5)
        q = ((1.0 - w) * t1 * l1 + w * (l1 + t2 * l2)) / (l1 + l2)             # 0 at the hip .. 1 at the foot
        k = l1 / (l1 + l2)
        d_leg = _join(mid - (10.5 - 3.0 * _ease(q * 1.4)), np.hypot(X - foot[0], A - foot[1]) - 12.0, 10.0)
        up = np.where(q < k, 5.0 + (top - 5.0) * _ease(0.15 + 0.85 * q / k), top - (top - 2.0) * _ease((q - k) / (1.0 - k) * 1.12))
        up = up - 0.014 * np.minimum(mid, 11.0) ** 2 * (1.0 - _ease((q - 0.72) / 0.2))      # rounded like a leg, the foot is flat
        d = _join(d, d_leg, 12.0)
        h = _over(h, up - 1.9 * np.maximum(0.0, d_leg), 6.0)
    shaft, _ = _along(X, A, (36, 0), (68, 0))
    prong, tp = _along(X, A, (66, 2), (83.5, 24))
    d_horn = _join(shaft - 10.5 + 1.5 * _ease((X - 44.0) / 24.0), prong - (8.8 - 1.8 * tp), 7.0)
    up = 13.0 + 31.0 * _ease((X - 33.0) / 42.0) + 4.0 * _ease((X - 70.0) / 20.0) - 0.014 * np.minimum(_join(shaft, prong, 6.0), 11.0) ** 2
    d = _join(d, d_horn, 7.0)
    h = _over(h, up - 1.8 * np.maximum(0.0, d_horn), 7.0)
    return d, h


# ---------------------------------------------------------------- ten stages (user 2027-01-02, plans/ten_stages_plan.md): -z is the back, +z the camera
def _true(f, X, Z, e=0.25):
    """Outline from any formula that is < 0 on the board: divided by its own steepness it is a distance close to the outline."""
    gx = (f(X + e, Z) - f(X - e, Z)) / (2.0 * e)
    gz = (f(X, Z + e) - f(X, Z - e)) / (2.0 * e)
    return f(X, Z) / np.maximum(np.hypot(gx, gz), 0.004)


def _turn(a):
    """Angle brought to -pi .. pi"""
    return (a + np.pi) % (2.0 * np.pi) - np.pi


def _hole(X, Z, x, z, r):
    """Distance that is > 0 inside a round hole"""
    return r - np.hypot(X - x, Z - z)


LEAF_BITES = ((30.0, 44.0, 13.0), (13.0, 51.0, 11.0), (46.0, 39.0, 10.0), (-10.0, -44.0, 12.0), (-26.0, -42.0, 10.0))


def _leaf_place(X, Z):
    """(0 at the stalk .. 1 at the tip, sideways from the midrib, half width there)"""
    t = (X + 60.0) / 146.0
    side = Z - 9.0 * np.sin(np.pi * 1.25 * np.clip(t, -0.3, 1.1)) + 3.0
    u = np.clip(t, 0.0, 1.0)
    return t, side, 118.0 * u ** 0.55 * (1.0 - u) ** 0.80


def leaf(X, Z):
    """LEAF: both sides curl up, the veins are grooves, the tip hangs down, something has been eating it. Stalk to the left."""
    def outline(x, z):
        t, side, half = _leaf_place(x, z)
        blade = np.where((t > 0.0) & (t < 1.0), np.abs(side) - half, np.abs(side) + 146.0 * np.maximum(-t, t - 1.0))
        stalk = np.maximum(np.abs(side) - 6.5 - 2.5 * _ease((-72.0 - x) / 14.0), np.maximum(-88.0 - x, x + 40.0))
        return _join(blade, stalk, 14.0)
    d = _true(outline, X, Z)
    for x, z, r in LEAF_BITES:
        d = _over(d, _hole(X, Z, x, z, r), 2.5)
    d = np.maximum(d, _hole(X, Z, 30.0, -12.0, 13.5))
    t, side, half = _leaf_place(X, Z)
    s = np.minimum(np.abs(side) / np.maximum(half, 8.0), 1.3)
    wide = _ease(half / 30.0)
    h = 9.0 - 0.17 * Z + 12.0 * np.maximum(np.sin(np.pi * np.clip(t * 1.05 + 0.05, 0.0, 1.0)), 0.0) ** 1.3 + (11.5 - 5.5 * np.tanh(side / 12.0)) * wide * s ** 2.4      # (the side to the camera lies flatter)
    vein = (X - 0.75 * np.sqrt(side * side + 9.0)) / 21.0
    h = h - 2.4 * wide * np.exp(-((vein - np.round(vein)) / 0.16) ** 2) * _ease(s * 3.0) * _ease((1.15 - s) * 3.0)
    return d, h - 2.6 * np.exp(-(side / 4.0) ** 2)


def _petals(X, Z):
    """Each of the lotus' ten petals: (long one?, distance from the middle along it, sideways, its half width there, way past its edge)"""
    r, a = np.hypot(X, Z), np.arctan2(X, -Z)                    # 0 = to the back
    for n in range(10):
        w = _turn(a - n * np.pi / 5.0)
        front = np.abs(w) < 1.4
        along, side = r * np.cos(w), np.abs(r * np.sin(w))
        end, belly = ((57.0, 15.0), (88.0, 21.0))[n % 2 == 0]
        t = along / end
        half = belly * np.maximum(np.sin(np.pi * np.clip(t, 0.0, 1.0) ** 1.5), 0.0) ** 0.62
        past = np.where(t < 1.0, side - half, np.hypot(side, along - end))
        yield n % 2 == 0, along, side / belly, np.where(front, past, 99.0), front


def lotus(X, Z):
    """LOTUS: a seed head in a hollow, five long petals that climb to a tip over nothing and five short ones between them. Opens to the camera."""
    def outline(x, z):
        d = np.hypot(x, z) - 27.0
        for petal in _petals(x, z):
            d = _join(d, np.where(np.hypot(x, z) > 15.0, petal[3], 99.0), 5.0)
        return d
    r = np.hypot(X, Z)
    open_ = 0.62 - 0.38 * Z / np.maximum(r, 20.0)               # (the back petals stand up, the front ones lie)
    h = 4.0 + 0.0 * r
    for long_, along, side, past, front in _petals(X, Z):
        up = 4.0 + (0.0092 if long_ else 0.016) * open_ * np.maximum(along - 24.0, 0.0) ** 2 + 4.5 * np.minimum(side, 1.2) ** 2
        h = _over(h, np.where(front, up - 1.6 * np.clip(past, 0.0, 40.0), -50.0), 4.0)
    k = 1.0 - _ease((r - 9.0) / 11.0)
    return _true(outline, X, Z), (1.0 - k) * h + k * 11.5


HAND_FINGERS = (((-31.0, 8.0), (-66.0, -42.0), 9.0, 25.0), ((-15.0, -2.0), (-30.0, -74.0), 9.5, 35.0), ((5.0, -4.0), (9.0, -80.0), 9.8, 39.0),
                ((24.0, 2.0), (46.0, -66.0), 9.5, 34.0), ((30.0, 40.0), (78.0, 2.0), 10.5, 21.0))        # from, to, half width, height of the tip


def hand(X, Z):
    """GIANT HAND: open toward you, the palm is a bowl, four fingers and the thumb curl up, two knuckles on each. Wrist to the camera."""
    def outline(x, z):
        return np.sqrt(((x + 2.0) / 40.0) ** 2 + ((z - 25.0) / 34.0) ** 2) - 1.0
    d = _true(outline, X, Z)
    palm = outline(X, Z) + 1.0
    arm, t = _along(X, Z, (-3.0, 40.0), (-3.0, 70.0))
    d = _join(d, arm - 15.0 - 3.0 * t, 14.0)
    h = 5.0 + 9.0 * _ease(palm / 1.3) ** 1.3 + 5.0 * np.exp(-((X - 22.0) ** 2 + (Z - 36.0) ** 2) / 220.0)      # (the ball of the thumb)
    w = _ease((Z - 42.0) / 22.0) * _ease((34.0 - arm) / 14.0)
    h = (1.0 - w) * h + w * (12.0 - 5.0 * np.minimum(arm / 18.0, 1.8) ** 2)
    for a, b, half, top in HAND_FINGERS:
        side, t = _along(X, Z, a, b)
        p = side - half + 1.5 * t
        up = 9.0 + (top - 9.0) * t ** 1.45 + 2.6 * np.exp(-((t - 0.42) / 0.09) ** 2) + 1.8 * np.exp(-((t - 0.72) / 0.07) ** 2)
        up = up - 0.045 * np.minimum(side, half + 3.0) ** 2 * (1.0 - 0.7 * _ease((t - 0.82) / 0.12))
        d = _join(d, p, 7.0)
        h = _over(h, up - 1.3 * np.maximum(p, 0.0) - 9.0 * _ease((0.2 - t) / 0.2), 7.0)
    return d, h


def shell(X, Z):
    """SCALLOP: nine ribs fan out of the hinge in front, flat there and steeper all the way up to the wavy rim at the back."""
    def place(x, z):
        r, a = np.hypot(x, z - 64.0), np.arctan2(x, 64.0 - z)      # from the hinge, 0 = straight back
        return r, a, np.sqrt(np.cos(a * 13.1) ** 2 + 0.01)         # (1 on a rib, 0.1 in a groove)
    def outline(x, z):
        r, a, rib = place(x, z)
        return r - (132.0 - 36.0 * np.clip(np.abs(a) / 1.1, 0.0, 1.5) ** 3 + 7.0 * (rib ** 0.7 - 0.6))
    r, a, rib = place(X, Z)
    d = _over(_true(outline, X, Z), r * np.sin(np.clip(np.abs(a) - 1.08, -1.5, 1.5)), 8.0)
    ears = np.maximum(np.abs(X) - 27.0, np.abs(Z - 55.0) - 10.0)
    t = np.clip(r / 132.0, 0.0, 1.1)
    h = 3.0 + 33.0 * t ** 2.6 + 10.0 * np.minimum(np.abs(a), 1.3) ** 2 * t
    return _join(d, ears, 8.0), h + 6.0 * (rib - 0.6) * _ease((t - 0.12) / 0.6)


SNAKE = (('line', -82.0, 32.0, -18.0), ('bend', -56.0, -18.0, -1.0), ('line', -30.0, -18.0, 20.0), ('bend', -4.0, 20.0, 1.0),
         ('line', 22.0, 20.0, -20.0), ('bend', 48.0, -20.0, -1.0), ('line', 74.0, -20.0, 20.0))     # line: x, from z, to z. bend: middle, to the back -1


def serpent(X, Z):
    """SERPENT: a snake in three wide bends, its back goes up and down in humps, the head is raised and looks at the camera. Tail to the left."""
    best, at, way = np.full(X.shape, 1e9), np.zeros(X.shape), 0.0
    for kind, x, z, end in SNAKE:
        if kind == 'line':
            length = abs(end - z)
            s, t = _along(X, Z, (x, z), (x, end))
        else:                                                     # (half a circle of 26 around x, z)
            length = 26.0 * np.pi
            a = np.arctan2(end * (Z - z), x - X)
            s, t = np.where(a >= 0.0, np.abs(np.hypot(X - x, Z - z) - 26.0), 1e9), a / np.pi
        near = s < best
        best, at, way = np.where(near, s, best), np.where(near, way + np.clip(t, 0.0, 1.0) * length, at), way + length
    q = at / way
    w = 5.8 + 7.2 * _ease(q / 0.4) - 2.5 * _ease((q - 0.80) / 0.12)
    top = 7.0 + 7.5 * (1.0 - np.cos(q * 9.0 * np.pi)) * (1.0 - _ease((q - 0.84) / 0.10)) * _ease(q * 6.0) + 15.0 * _ease((q - 0.82) / 0.15)
    hx, hz = Z - 33.0, X - 70.0                                   # (along the head, across)
    r, d_head, _ = _egg(hx, np.sqrt(hz * hz + 0.01), 0.0, 21.0, 17.0, 0.0, 0.0, 2.0, rear=0.28)
    h = top - 5.5 * np.minimum(best / w, 1.4) ** 2.2
    k = _ease((1.3 - r) / 0.55)
    eyes = 3.5 * (np.exp(-((hx - 2.0) ** 2 + (hz - 8.5) ** 2) / 12.0) + np.exp(-((hx - 2.0) ** 2 + (hz + 8.5) ** 2) / 12.0))
    return _join(best - w, d_head, 8.0), (1.0 - k) * h + k * (22.0 - 0.16 * hx - 4.0 * np.minimum(r, 1.2) ** 3 + eyes)


HIVE = ((-41.6, -36.0, 7.0), (0.0, -36.0, 9.5), (41.6, -36.0, 6.0), (-62.4, 0.0, 9.0), (-20.8, 0.0, 6.0), (20.8, 0.0, 0.0), (62.4, 0.0, 9.5),
        (-41.6, 36.0, 9.0), (0.0, 36.0, 7.0), (41.6, 36.0, 9.5))         # middle, how deep (0 = no floor)


def hive(X, Z):
    """HONEYCOMB: ten wax cells with sloped walls, a comb that stands a little up to the back; each has its own depth and one has no floor."""
    far = np.stack([np.maximum(np.abs(X - x), 0.5 * np.abs(X - x) + 0.8660254 * np.abs(Z - z)) for x, z, _ in HIVE]) - 20.8
    n = far.argmin(axis=0)
    inside = far.min(axis=0)
    round_ = -np.log(np.exp(-far / 2.2).sum(axis=0)) * 2.2               # (the outline with its inner corners filled a little)
    deep = np.array([c[2] for c in HIVE])[n]
    e = np.maximum(-inside, 0.0)
    h = 15.0 - 0.16 * Z - deep * _ease((e - 1.5) / 9.5)
    hole = -20.8 - far[5] + 20.8 - 5.0                                   # (the wall around it stays, 5 wide)
    return np.maximum(round_ - 1.5, np.where(n == 5, hole, -99.0)), h


def ring(X, Z):
    """TWISTED RING: a ribbon that leans in, out, in, out as it goes round."""
    r, a = np.hypot(X, Z / 0.86), np.arctan2(X, Z)
    lean = -np.cos(3.0 * a)
    s = r - 62.0
    d = np.abs(s) - 17.0
    h = 25.0 + 1.02 * lean * s - 6.0 * np.cos(a) - 0.006 * s * s
    return d, h


def day_night(X, Z):
    """DAY AND NIGHT: yin and yang, one half a hill with a hole in it, the other a hollow with a peak in it, a slope in an S between them."""
    R, half = 74.0, 37.0
    c, s = np.cos(0.35), np.sin(0.35)
    x, z = X * c + Z * s, -X * s + Z * c
    r, pit, peak = np.hypot(x, z), np.hypot(x + half, z), np.hypot(x - half, z)
    arc_l = np.where(z > 0.0, np.abs(pit - half), np.minimum(r, np.hypot(x + R, z)))
    arc_r = np.where(z < 0.0, np.abs(peak - half), np.minimum(r, np.hypot(x - R, z)))
    day = np.where(z < 0.0, peak > half, pit < half)
    line = np.where(day, 1.0, -1.0) * np.minimum(arc_l, arc_r)
    up = _ease(0.5 + line / 26.0)
    h = 4.0 + 20.0 * up - 8.0 * (1.0 - _ease((pit - 13.0) / 11.0)) + 21.0 * (1.0 - _ease((peak - 5.0) / 16.0))
    return np.maximum(r - R, 13.5 - pit), h + 6.0 * (1.0 - up) * _ease((r - 54.0) / 22.0)


def caldera(X, Z):
    """CALDERA: a volcano with gullies down its sides, a hole in its throat, and the front of the rim blown away."""
    def place(x, z):
        r, a = np.hypot(x, z + 4.0), np.arctan2(x, z + 4.0)         # 0 = to the camera
        return r, a, 73.0 + 3.0 * np.sin(3.0 * a + 2.0) + 2.0 * np.sin(7.0 * a)
    r, a, shore = place(X, Z)
    gap = np.exp(-(a / 0.5) ** 2)
    rim = 38.0 + 2.5 * np.sin(2.0 * a + 1.0) + 1.5 * np.sin(5.0 * a)
    top = 38.0 + 3.0 * np.sin(3.0 * a + 0.5) - 25.0 * gap
    out = np.clip((r - rim) / (shore - rim), 0.0, 1.3)
    gully = 1.5 * np.sin(13.0 * a + 2.0 * np.sin(2.0 * a)) * _ease((r - rim) / 16.0) * (1.0 - gap)
    outside = 2.0 + (top - 2.0) * np.maximum(1.0 - out, -0.1) * (1.0 - 0.28 * np.sin(np.pi * np.minimum(out, 1.0))) + gully
    inside = top - (top - 9.0) * _ease((rim - r) / (rim - 11.0))
    d = np.maximum(_true(lambda u, v: place(u, v)[0] - place(u, v)[2], X, Z), 13.5 - r)
    return d, np.where(r > rim, outside, inside) - 1.5 * np.exp(-((r - rim) / 3.5) ** 2)


def terraces(X, Z):
    """TERRACES: a valley open to the camera, around it flat steps with short steep risers that follow the lie of the land."""
    fx = X + 7.0 * np.sin(Z / 21.0) - 6.0
    land = 0.30 * np.maximum(18.0 - Z, 0.0) + 0.0052 * fx * fx + 5.0 * np.sin(X / 27.0 + 1.1) * np.sin(Z / 24.0) + 2.0
    land = 46.0 * np.tanh(np.maximum(land, 0.0) / 46.0)
    step = 7.0
    n = np.floor(land / step)
    f = land / step - n
    h = step * (n + 0.94 * _ease((f - 0.55) / 0.45) + 0.06 * f)
    d = _true(lambda u, v: (np.abs(u / 78.0) ** 2.6 + np.abs((v + 2.0) / 62.0) ** 2.6) ** (1.0 / 2.6) - 1.0
              + 0.035 * np.sin(5.0 * np.arctan2(v, u) + 1.0) + 0.02 * np.sin(8.0 * np.arctan2(v, u)), X, Z)
    return d, h


# middle (x, z), radius, height of its dome; the chain runs from the back left to the front right
BUBBLES = tuple((x * 0.906 - z * 0.423, x * 0.423 + z * 0.906, r, top) for x, z, r, top in (
    (0.0, 0.0, 25.0, 15.0), (36.0, -30.0, 22.5, 11.5), (-36.0, 30.0, 22.5, 11.5), (68.0, -5.5, 19.0, 8.5), (-68.0, 5.5, 19.0, 8.5)))


def bubbles(X, Z):
    """BUBBLES (bigger and with mounds, user 2027-01-02): five round ones grown together to a chain, a round dome in each and a flat ring around it, so
    nobody slides off right away; flat from one to the next."""
    d, h = None, np.full(X.shape, 1.0)
    for x, z, r, top in BUBBLES:
        far = np.hypot(X - x, Z - z)
        d = far - r if d is None else _join(d, far - r, 6.0)
        h = _over(h, 1.0 + top * (1.0 - np.minimum(far / (0.8 * r), 1.6) ** 2), 4.0)
    return d, h - 1.0


SCULPTED = {'bubbles': bubbles, 'titan': titan, 'leaf': leaf, 'lotus': lotus, 'hand': hand, 'shell': shell, 'serpent': serpent, 'hive': hive, 'ring': ring,
            'day_night': day_night, 'caldera': caldera, 'terraces': terraces}
