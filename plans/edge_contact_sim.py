"""Offline check of the phase-2 edge contact solver on REAL beetle geometry."""
import ast, math, sys, numpy as np
src = open(sys.argv[1], encoding='utf-8').read()
g = {'np': np, 'math': math, '__name__': 'probe'}
for node in ast.parse(src).body:
    if (isinstance(node, ast.FunctionDef) and not node.decorator_list) or isinstance(node, (ast.Assign, ast.AnnAssign)):
        try:
            exec(compile(ast.Module(body=[node], type_ignores=[]), 'bp', 'exec'), g)
        except Exception:
            pass


class B:
    pass


R = 30.0
yy, xx = np.ogrid[:128, :128]
floor = np.full((128, 128), -1000.0, np.float32)
floor[((xx - 64) ** 2 + (yy - 64) ** 2) <= R * R] = 0.0      # floor[gi, gk]: gi = x+64 (symmetric disc)
g.update({'floor_height_np': floor, 'shrink_radius': None, 'board_break_active': False, 'hole_mode': False,
          'hovering': [False] * 4, 'CONTACT_TRACE': False, 'edge_scramble_mult': [1.0] * 4,
          'physics_frame': 0, 'PHYSICS_TIMESTEP': 1 / 60.0,
          'physics_params': {'GRAVITY': 112.0},
          'BEETLE_TYPE_STATS': {i: {'weight': 1.0} for i in range(8)}})
gen = g['generate_beetle_geometry']


def run(name, x, rot_deg, seconds=1.2, horn='rhino', tid=0):
    out = gen(12, 5, 4, 6, 12, 7, 8, horn)
    g['beetle_geo_lists'] = [None, None, out, None]
    b = B()
    b.active, b.is_falling, b.horn_type, b.horn_type_id = True, False, horn, tid
    b.x, b.y, b.z, b.rotation, b.pitch, b.roll = x, 1.25, 0.0, math.radians(rot_deg), 0.0, 0.0
    b.vy = b.pitch_velocity = b.roll_velocity = 0.0
    b.horn_pitch, b.horn_yaw = math.radians(10), 0.0
    b.pitch_inertia = b.roll_inertia = 16.0 * 1.15
    b.edge_mode, b.edge_quiet, b.on_ground, b.air_gap = False, 0, True, 0.0
    g['beetles'] = [b] * 4
    g['_contact_src_id'] = [None] * 4
    dt = 1 / 60.0
    log = []
    for step in range(int(seconds * 60)):
        # update_physics (edge-mode parts)
        b.vy -= 112.0 * dt
        if b.on_ground and b.air_gap <= 0.5 and b.vy < 0 and not b.edge_mode:
            b.vy = 0.0
        b.y += b.vy * dt
        damp = g['EDGE_SPIN_DAMP'] if b.edge_mode else 0.585
        b.pitch_velocity *= damp
        b.roll_velocity *= damp
        b.pitch += b.pitch_velocity * dt
        b.roll += b.roll_velocity * dt
        em = g['_edge_contact_step'](2, b, 0.0)
        if not em:  # normal mode stand-in: rest clamp at the standing band
            b.y = max(b.y, 1.25)
            b.vy = max(b.vy, 0.0)
        if step % 9 == 0 or step == int(seconds * 60) - 1:
            log.append(f"t{step / 60:4.2f} y{b.y:6.2f} pitch{math.degrees(b.pitch):7.1f} roll{math.degrees(b.roll):6.1f} {'EDGE' if b.edge_mode else 'norm'}")
        if b.y < -5:
            log.append(f"t{step / 60:4.2f} FELL (y < -5)")
            break
    print(f"== {name}")
    for l in log:
        print("   " + l)


run("A: one side near the rim, weight well inside (should STAY, no drift)", 22.0, 0)
run("B: BACKING off: facing in (+x is out behind), abdomen over the void", 34.0, 180)
run("C: walking FORWARD off: facing out, head+horn over the void", 24.5, 0)
run("D: rotated 45 deg, backing off diagonally", 33.0, 135)


def outcome(x, rot_deg, horn='rhino', tid=0, seconds=1.5):
    out = gen(12, 5, 4, 6, 12, 7, 8, horn)
    g['beetle_geo_lists'] = [None, None, out, None]
    b = B()
    b.active, b.is_falling, b.horn_type, b.horn_type_id = True, False, horn, tid
    b.x, b.y, b.z, b.rotation, b.pitch, b.roll = x, 1.25, 0.0, math.radians(rot_deg), 0.0, 0.0
    b.vy = b.pitch_velocity = b.roll_velocity = 0.0
    b.horn_pitch, b.horn_yaw = math.radians(10), 0.0
    b.pitch_inertia = b.roll_inertia = 16.0 * 1.15
    b.edge_mode, b.edge_quiet, b.on_ground, b.air_gap = False, 0, True, 0.0
    g['beetles'] = [b] * 4
    g['_contact_src_id'] = [None] * 4
    g['_edge_prev'] = [None] * 4
    g['_edge_prev_on'] = [None] * 4
    dt = 1 / 60.0
    maxtilt, maxy, edge = 0.0, b.y, False
    for step in range(int(seconds * 60)):
        b.vy -= 112.0 * dt
        if b.on_ground and b.air_gap <= 0.5 and b.vy < 0 and not b.edge_mode:
            b.vy = 0.0
        b.y += b.vy * dt
        damp = g['EDGE_SPIN_DAMP'] if b.edge_mode else 0.585
        b.pitch_velocity *= damp
        b.roll_velocity *= damp
        b.pitch += b.pitch_velocity * dt
        b.roll += b.roll_velocity * dt
        em = g['_edge_contact_step'](2, b, 0.0)
        edge = edge or em
        if not em:
            b.y = max(b.y, 1.25)
            b.vy = max(b.vy, 0.0)
        maxtilt = max(maxtilt, abs(math.degrees(b.pitch)) + abs(math.degrees(b.roll)))
        maxy = max(maxy, b.y)
        if b.y < -5:
            return f"FALL t={step / 60:.2f}s maxtilt {maxtilt:4.0f}"
    return f"stay {'(edge)' if edge else '      '} tilt {math.degrees(b.pitch):5.1f} y {b.y:5.2f} maxy {maxy:5.2f}"


cog = None
print("\n== sweep: rim at x=30. COG local x (rhino):")
out = gen(12, 5, 4, 6, 12, 7, 8, 'rhino'); Bv = np.asarray(out[0], np.float32); print("   body COG local", Bv.mean(axis=0).round(2))
for x in np.arange(24.0, 36.1, 1.0):
    print(f"   pivot x={x:4.1f} | FORWARD (face out): {outcome(x, 0):40s} | BACKWARD (face in): {outcome(x, 180)}")


print("\n== trace: backing at x=26")
out = gen(12, 5, 4, 6, 12, 7, 8, 'rhino')
g['beetle_geo_lists'] = [None, None, out, None]
b = B()
b.active, b.is_falling, b.horn_type, b.horn_type_id = True, False, 'rhino', 0
b.x, b.y, b.z, b.rotation, b.pitch, b.roll = 26.0, 1.25, 0.0, math.radians(180), 0.0, 0.0
b.vy = b.pitch_velocity = b.roll_velocity = 0.0
b.horn_pitch, b.horn_yaw = math.radians(10), 0.0
b.pitch_inertia = b.roll_inertia = 16.0 * 1.15
b.edge_mode, b.edge_quiet, b.on_ground, b.air_gap = False, 0, True, 0.0
g['beetles'] = [b] * 4; g['_contact_src_id'] = [None] * 4
g['ensure_contacts'](2)
P, L = g['contact_points_now'](2, b)
W = g['contact_world'](P, b.x, b.y, b.z, b.rotation, b.pitch, b.roll); fh = g['contact_floor'](W)
for n, w, h in zip(g['contact_names'][2], W, fh): print(f"   {n:9s} world x {w[0]:5.1f} y {w[1]:5.2f} {'FLOOR' if h > -100 else 'void'}")
dt = 1 / 60.0
for step in range(24):
    b.vy -= 112.0 * dt; b.y += b.vy * dt
    b.pitch_velocity *= g['EDGE_SPIN_DAMP']; b.roll_velocity *= g['EDGE_SPIN_DAMP']
    b.pitch += b.pitch_velocity * dt; b.roll += b.roll_velocity * dt
    g['_edge_contact_step'](2, b, 0.0)
    P, L = g['contact_points_now'](2, b)
    W = g['contact_world'](P, b.x, b.y, b.z, b.rotation, b.pitch, b.roll); fh = g['contact_floor'](W)
    yc = b.y + (W[:, 1] - float(int(b.y))); pen = (fh + 0.5 + 0.75) - yc
    lows = ", ".join(f"{g['contact_names'][2][i] if i < len(g['contact_names'][2]) else 'horn'}:{pen[i]:+.2f}" for i in np.argsort(-pen)[:3] if fh[i] > -100)
    print(f"   s{step:2d} y{b.y:6.2f} vy{b.vy:7.2f} pitch{math.degrees(b.pitch):7.1f} pv{b.pitch_velocity:6.2f} | deepest: {lows}")


print("\n== sideways (rot 90 = rim on the beetle's side) and other types")
for x in (24.0, 26.0, 28.0, 30.0, 32.0):
    print(f"   rhino side x={x:4.1f}: {outcome(x, 90):42s} | giraffe fwd: {outcome(x, 0, 'giraffe', 7):42s} | giraffe back: {outcome(x, 180, 'giraffe', 7)}")
for x in (24.0, 26.0, 28.0, 30.0, 32.0):
    print(f"   scorpion fwd x={x:4.1f}: {outcome(x, 0, 'scorpion', 3):42s} | scorpion back: {outcome(x, 180, 'scorpion', 3)}")


def trace(x, rot, horn, tid, steps=40, every=3):
    out = gen(12, 5, 4, 6, 12, 7, 8, horn)
    g['beetle_geo_lists'] = [None, None, out, None]
    b = B()
    b.active, b.is_falling, b.horn_type, b.horn_type_id = True, False, horn, tid
    b.x, b.y, b.z, b.rotation, b.pitch, b.roll = x, 1.25, 0.0, math.radians(rot), 0.0, 0.0
    b.vy = b.pitch_velocity = b.roll_velocity = 0.0
    b.horn_pitch, b.horn_yaw = math.radians(10), 0.0
    b.pitch_inertia = b.roll_inertia = 16.0 * 1.15
    b.edge_mode, b.edge_quiet, b.on_ground, b.air_gap = False, 0, True, 0.0
    g['beetles'] = [b] * 4; g['_contact_src_id'] = [None] * 4; g['_edge_prev'] = [None] * 4; g['_edge_prev_on'] = [None] * 4
    dt = 1 / 60.0
    print(f"\n== trace {horn} rot {rot} x {x}")
    for step in range(steps):
        b.vy -= 112.0 * dt; b.y += b.vy * dt
        b.pitch_velocity *= g['EDGE_SPIN_DAMP']; b.roll_velocity *= g['EDGE_SPIN_DAMP']
        b.pitch += b.pitch_velocity * dt; b.roll += b.roll_velocity * dt
        g['_edge_contact_step'](2, b, 0.0)
        if step % every == 0:
            P, L = g['contact_points_now'](2, b)
            W = g['contact_world'](P, b.x, b.y, b.z, b.rotation, b.pitch, b.roll); fh = g['contact_floor'](W)
            pen = (fh + 1.25) - (b.y + (W[:, 1] - float(int(b.y))))
            names = g['contact_names'][2] + ['horn']
            act = [f"{names[i]}:{pen[i]:+.2f}@x{W[i,0]:.0f}" for i in range(len(P)) if fh[i] > -100 and -1.0 < pen[i] < 1.5]
            print(f"   s{step:2d} y{b.y:5.2f} vy{b.vy:6.2f} pitch{math.degrees(b.pitch):6.1f} | {' '.join(act[:6])}")


trace(26.0, 180, 'scorpion', 3)


def knock(x, rot_deg, vy0, pv0=0.0, rv0=0.0, horn='rhino', tid=0, seconds=2.0):
    out = gen(12, 5, 4, 6, 12, 7, 8, horn)
    g['beetle_geo_lists'] = [None, None, out, None]
    b = B()
    b.active, b.is_falling, b.horn_type, b.horn_type_id = True, False, horn, tid
    b.x, b.y, b.z, b.rotation, b.pitch, b.roll = x, 1.25, 0.0, math.radians(rot_deg), 0.0, 0.0
    b.vy, b.pitch_velocity, b.roll_velocity = vy0, pv0, rv0
    b.horn_pitch, b.horn_yaw = math.radians(10), 0.0
    b.pitch_inertia = b.roll_inertia = 16.0 * 1.15
    b.edge_mode, b.edge_quiet, b.on_ground, b.air_gap = False, 0, True, 0.0
    g['beetles'] = [b] * 4; g['_contact_src_id'] = [None] * 4; g['_edge_prev'] = [None] * 4; g['_edge_prev_on'] = [None] * 4
    dt = 1 / 60.0
    miny, maxy = b.y, b.y
    for step in range(int(seconds * 60)):
        b.vy -= 112.0 * dt
        if b.on_ground and b.air_gap <= 0.5 and b.vy < 0 and not b.edge_mode:
            b.vy = 0.0
        b.y += b.vy * dt
        damp = g['EDGE_SPIN_DAMP'] if b.edge_mode else 0.585
        b.pitch_velocity *= damp; b.roll_velocity *= damp
        b.pitch += b.pitch_velocity * dt; b.roll += b.roll_velocity * dt
        em = g['_edge_contact_step'](2, b, 0.0)
        if not em:   # normal-mode stand-in: the game's floor block re-measures air_gap every step
            if b.y < 1.25:
                b.y = 1.25; b.vy = max(b.vy, 0.0)
            b.air_gap = max(0.0, b.y - 1.25)
            b.on_ground = True
        miny, maxy = min(miny, b.y), max(maxy, b.y)
        if b.y < -5:
            return f"FELL THROUGH/OFF at t={step / 60:.2f}s (peak y {maxy:.1f})"
    return f"landed OK  y {b.y:5.2f}  lowest {miny:5.2f}  peak {maxy:5.1f}  tilt {math.degrees(b.pitch):6.1f}"


print("\n== knocked up near the edge, lands on the board (must NOT fall through)")
for vy0 in (15.0, 30.0, 50.0):
    print(f"   rhino x=27 fwd, vy {vy0:4.0f}: {knock(27.0, 0, vy0)}")
    print(f"   rhino x=25 back, vy {vy0:4.0f}: {knock(25.0, 180, vy0)}")
print(f"   rhino x=26 fwd, vy 30 + spin:  {knock(26.0, 0, 30.0, pv0=3.0)}")
print(f"   rhino x=26 side, vy 40 + roll: {knock(26.0, 90, 40.0, rv0=-3.0)}")
print(f"   scorpion x=26 fwd, vy 40:      {knock(26.0, 0, 40.0, horn='scorpion', tid=3)}")
