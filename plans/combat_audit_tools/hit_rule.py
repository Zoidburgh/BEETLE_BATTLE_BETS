# The new hit rule (plans/hit_system_plan.md, section 3). Loaded INTO the game's namespace by hit_grid.py, so it
# may use math, np and beetle_physics.py helpers only: it must move into the game as it is.

# ---------------------------------------------------------------- S1: how fast is that bit of beetle moving
_drawn_parts_cache = {}   # same keys as _drawn_shape_cache


def _drawn_parts(b):
    """The drawn voxels (beetle's own space, nothing rotated) split by what moves them: [(name, voxels)].
    The splits are place_animated_beetle's own tests. 'body' = moves with the body only (legs too: the gait is not a hit)."""
    k = _drawn_shape_key(b)
    parts = _drawn_parts_cache.get(k)
    if parts is not None:
        return parts
    ht, shaft, prong, back_h, body_len, body_w, leg_len = k
    keep = getattr(generate_beetle_geometry, '_giraffe_pivot', None)
    g = generate_beetle_geometry(shaft, prong, 4, back_h, body_len, body_w, leg_len, ht)
    if keep is not None:
        generate_beetle_geometry._giraffe_pivot = keep
    v = np.array([q[:3] for q in g[0]], dtype=float)
    legs = np.array([q[:3] for side in (g[1], g[2]) for leg in side for q in leg], dtype=float).reshape(-1, 3)
    x, y, z = v[:, 0], v[:, 1], v[:, 2]
    front = x >= 3
    if ht == "rhino":
        split = {'horn': front}
    elif ht == "atlas":
        split = {'horn': front & (abs(z) <= 1.5)}
    elif ht == "stag":
        split = {'horn': front & (z < -0.1), 'right': front & (z > 0.1), 'middle': front & (abs(z) <= 0.1)}
    elif ht == "hercules":
        low = (y < 5) | ((y < 8) & (x >= 13))
        split = {'low': front & low, 'top': front & ~low}
    elif ht == "giraffe":
        split = {'neck': x > int(_giraffe_pivot_local(b)[0])}
    elif ht == "scorpion":
        split = {'left claw': (x >= 2) & (z < -2), 'right claw': (x >= 2) & (z > 2),
                 'tail': (x >= -body_len) & (x <= -body_len + 30) & (y >= back_h + 3) & (abs(z) <= 2)}
    elif ht == "bombardier":   # the whole body aims; the last three rows of the butt dip against it
        split = {'butt 3': x <= -body_len, 'butt 2': x == -body_len + 1, 'butt 1': x == -body_len + 2,
                 'aim': x >= -body_len + 3}
    elif ht == "spider":
        split = {'abdomen': x < 3}
    else:
        split = {}
    rest = np.ones(len(v), dtype=bool)
    parts = []
    for name, m in split.items():
        rest &= ~m
        if m.any():
            parts.append((name, v[m]))
    parts.append(('body', np.vstack([v[rest], legs])))
    _drawn_parts_cache[k] = parts
    return parts


def _part_joints(b, name):
    """(pivot forward, pivot up, joints inside out, dip). A joint = (axis, angle, turn rate), axis 'y' turned like the
    body's own yaw, 'z' like pitch, 'x' like roll. dip = voxels up per radian of aim (bombardier's butt tip)."""
    if name == 'body':
        return 0.0, 0.0, (), 0.0
    hp, pv = b.horn_pitch, b.horn_pitch_velocity
    hy, yv = b.horn_yaw, b.horn_yaw_velocity
    if name == 'horn':
        return 3.0, 2.0, (('z', hp, pv), ('y', -hy, -yv)), 0.0
    if name == 'right':                      # stag: mirrors the left pincer
        return 3.0, 2.0, (('z', hp, pv), ('y', hy, yv)), 0.0
    if name == 'middle':
        return 3.0, 2.0, (('z', hp, pv),), 0.0
    if name == 'low':                        # hercules: both horns twist, only the lower one pitches
        return 3.0, 2.0, (('z', hp, pv), ('x', hy, yv)), 0.0
    if name == 'top':
        return 3.0, 2.0, (('x', hy, yv),), 0.0
    if name == 'neck':                       # giraffe: yaw first, then pitch
        px, py = _giraffe_pivot_local(b)
        return px, float(int(py)), (('y', hy, yv), ('z', hp, pv)), 0.0
    if name == 'right claw':
        return 2.0, 2.0, (('z', hp, pv),), 0.0
    if name == 'left claw':                  # the claws alternate
        return 2.0, 2.0, (('z', 2.0 * HORN_DEFAULT_PITCH_SCORPION - hp, -pv),), 0.0
    slot = _slot_of(b)
    body_len, back_h = _slot_body_dims(slot)
    if name == 'tail':
        return (1.0 - float(body_len), float(back_h),
                (('z', math.radians(15.0 + b.tail_rotation_angle), getattr(b, 'tail_vel', 0.0)),), 0.0)
    if name == 'abdomen':
        return 3.0, 0.0, (('z', spider_aim[slot] * SPIDER_AIM_MAX, getattr(b, 'spider_aim_vel', 0.0)),), 0.0
    dip = {'butt 1': 1.0, 'butt 2': 2.0, 'butt 3': 3.0}.get(name, 0.0) / 3.0 * -25.0
    return (-float(body_len), 0.0,
            (('z', spray_aim[slot] * SPRAY_AIM_MAX, getattr(b, 'spray_aim_vel', 0.0)),), dip)


def _turn_about(axis, angle, x, y, z):
    c, s = math.cos(angle), math.sin(angle)
    if axis == 'y':
        return x * c - z * s, y, x * s + z * c
    if axis == 'z':
        return x * c - y * s, x * s + y * c, z
    return x, y * c - z * s, y * s + z * c


def _joint_speed(joints, x, y, z):
    """Speed at (x, y, z) from a chain of joints given inside out: undo them from the outside, then add them up."""
    at = []
    for axis, angle, rate in reversed(joints):
        at.append((axis, angle, rate, x, y, z))
        x, y, z = _turn_about(axis, -angle, x, y, z)
    u = v = w = 0.0
    for axis, angle, rate, px, py, pz in reversed(at):
        u, v, w = _turn_about(axis, angle, u, v, w)
        if axis == 'y':
            u, w = u - rate * pz, w + rate * px
        elif axis == 'z':
            u, v = u - rate * py, v + rate * px
        else:
            v, w = v - rate * pz, w + rate * py
    return u, v, w, x, y, z


def _surface_speed(b, x, y, z):
    """How fast the bit of beetle b DRAWN at (x, y, z) moves: (east, up, south, name of the part).
    Walking / sliding + the player's turn + spin + tilting + the horn, claw, tail or aim it belongs to. No speed limits here:
    every rate is already limited where it is set. The turn comes from the input code (turn_input_rate), not from
    comparing rotations: a respawn or a network correction is not a swing."""
    body = (('y', b.rotation, getattr(b, 'turn_input_rate', 0.0) + b.angular_velocity),
            ('z', b.pitch, b.pitch_velocity), ('x', b.roll, b.roll_velocity))
    dx, dy, dz = x - b.x, y - b.y, z - b.z
    u, v, w, lx, ly, lz = _joint_speed(body, dx, dy, dz)
    name, best, pu, pv, pw = 'body', 1e9, 0.0, 0.0, 0.0
    parts = _drawn_parts(b)
    if len(parts) > 1:
        for nm, vox in parts:                # the part with a drawn voxel nearest to the point, each part put back to rest
            px, py, joints, dip = _part_joints(b, nm)
            drop = dip * joints[0][1] if dip else 0.0
            ju, jv, jw, rx, ry, rz = _joint_speed(joints, lx - px, ly - py - drop, lz)
            d = float((((vox - (rx + px, ry + py, rz)) ** 2).sum(1)).min())
            if d < best:
                best, name, pu, pv, pw = d, nm, ju, jv + (dip * joints[0][2] if dip else 0.0), jw
        for axis, angle, _r in body:
            pu, pv, pw = _turn_about(axis, angle, pu, pv, pw)
    return b.vx + u + pu, _vy_on_ground(b) + v + pv, b.vz + w + pw, name


# ---------------------------------------------------------------- S2: the push
_drawn_spread_cache = {}


def _beetle_weight(b):
    """The ONE place the new rule reads a beetle's weight (more voxels = more weight comes later: change it here)."""
    return max(0.05, BEETLE_TYPE_STATS[b.horn_type_id]["weight"])


def _body_spread(b):
    """Of all drawn voxels: middle forward and up from the beetle's center, then spread^2 around it = how hard it is to
    turn flat, to tip over its nose, to tip over its side."""
    k = _drawn_shape_key(b)
    s = _drawn_spread_cache.get(k)
    if s is None:
        v = np.vstack([p[1] for p in _drawn_parts(b)])
        mid = v.mean(axis=0)
        x, y, z = ((v - mid) ** 2).mean(axis=0)
        s = _drawn_spread_cache[k] = (float(mid[0]), float(mid[1]), float(x + z), float(x + y), float(z + y))
    return s


def beetle_hit(b1, b2, params, pack=None, surface=None):
    """One physical hit between two beetles. Called every step for every close pair; pack / surface = None: no touch.

    surface: touch point (3), number of touching voxel pairs, direction out of b2 toward b1 (3), overlap depth.
    How fast the two touching bits close in decides the hit, the weight behind them how hard it is. The hit is as big as
    it takes to stop them closing in, so it settles by itself: a long touch is a shove, a short one a smack.
    S2-S3: push along the ground + the turning and tipping that belong to it. Lifting = S4, footing = S5."""
    if surface is None or surface[3] < 0.5:
        return
    nx, nz = float(surface[4]), float(surface[6])
    nl = math.sqrt(nx * nx + nz * nz)
    if nl < 0.05:                            # touching in two places that cancel out, or straight on top: no way to push
        return
    nx, nz = nx / nl, nz / nl
    cx, cy, cz = float(surface[0]), float(surface[1]), float(surface[2])
    m1, m2 = _beetle_weight(b1), _beetle_weight(b2)

    u1, u2 = _surface_speed(b1, cx, cy, cz), _surface_speed(b2, cx, cy, cz)
    rvx, rvz = u1[0] - u2[0], u1[2] - u2[2]
    closing = -(rvx * nx + rvz * nz)
    if closing > 0.0:
        turn, tip = params.get("NEW_HIT_SPIN", 1.0), params.get("NEW_HIT_TIP", 1.0)
        lever = []
        for b, m in ((b1, m1), (b2, m2)):
            fwd, up, flat, nose, side = _body_spread(b)
            c, s = math.cos(b.rotation), math.sin(b.rotation)
            rx, rz = cx - b.x, cz - b.z      # the touch from its center, then from its middle
            lever.append((b, m, rx, rz, rx - fwd * c, rz - fwd * s, m * flat, c, s, cy - b.y, cy - b.y - up, m * nose, m * side))

        def give(dx, dz):                    # speed the two touching bits part with, per unit of hit along (dx, dz)
            t = 0.0
            for _b, m, rx, rz, qx, qz, flat, c, s, ry, qy, nose, side in lever:
                f, k = dx * c + dz * s, dz * c - dx * s
                t += (1.0 / m + turn * (qx * dz - qz * dx) * (rx * dz - rz * dx) / flat
                      + tip * ry * qy * (f * f / nose + k * k / side))
            return t
        j = closing * (1.0 + params["RESTITUTION"]) / give(nx, nz) * params.get("NEW_HIT_STRENGTH", 1.0)
        if pack is not None and pack[8] <= 0.5:   # legs only: springy, not a battering ram
            j *= params.get("LEG_CONTACT_FORCE", 0.6)
        jx, jz = nx * j, nz * j
        tx, tz = rvx + closing * nx, rvz + closing * nz      # shells grip: part of the sliding goes along
        slide = math.sqrt(tx * tx + tz * tz)
        if slide > 1e-3:
            tx, tz = tx / slide, tz / slide
            g = min(params.get("HIT_GRIP", 0.5) * j, slide / give(tx, tz))
            jx, jz = jx - tx * g, jz - tz * g
        for (b, m, rx, rz, qx, qz, flat, c, s, ry, qy, nose, side), sgn in zip(lever, (1.0, -1.0)):
            px, pz = sgn * jx / m, sgn * jz / m
            b.vx += px
            b.vz += pz
            b.angular_velocity += turn * sgn * (qx * jz - qz * jx) / flat
            # pushed above its middle it tips away from the push, below toward it (nose / side levers, then world axes)
            f = -tip * sgn * qy * (jx * c + jz * s) / nose
            k = tip * sgn * qy * (jz * c - jx * s) / side
            b.pitch_velocity += f * c + k * s
            b.roll_velocity += k * c - f * s
            got = math.sqrt(px * px + pz * pz)
            if got > 6.0:                    # a real hit: it slides, and nothing cuts the speed it was given
                old = getattr(b, 'knockback_cap_hit', 0.0) if getattr(b, 'knockback_timer', 0.0) > 0.0 else 0.0
                b.knockback_cap_hit = max(params.get("KNOCKBACK_CAP", 12.0), got * 0.95, old)
                b.knockback_timer = params.get("KNOCKBACK_GRACE", 0.7)
                b.knock_dir = (px / got, pz / got)
                b.turn_hold_time = 0.0
                b.hit_rock = True            # rocks once and comes back level (recovery rules unchanged)

    # ANTI-CLIPPING ONLY: apart by what really overlaps, the lighter one yields more. No speed, spin or tip
    depth = float(surface[7])
    if depth > 0.0:
        a1 = depth * m2 / (m1 + m2)
        b1.x += nx * a1
        b1.z += nz * a1
        b2.x -= nx * (depth - a1)
        b2.z -= nz * (depth - a1)
