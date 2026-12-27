"""Physical fixtures and auxiliary mechanisms."""

from hall import *
from isaacsim.core.prims import RigidPrim
import cad


def rigid(world, path, mass, diagonal):
    p = cad.S.GetPrimAtPath(path)
    UsdPhysics.RigidBodyAPI.Apply(p)
    m = UsdPhysics.MassAPI.Apply(p)
    m.CreateMassAttr(mass)
    m.CreateDiagonalInertiaAttr(Gf.Vec3f(*diagonal))
    m.CreateCenterOfMassAttr(Gf.Vec3f(0, 0, 0))
    m.CreatePrincipalAxesAttr(Gf.Quatf(1, 0, 0, 0))
    return world.scene.add(RigidPrim(path, name=path.rsplit("/", 1)[-1]))


def cover(s):
    r = "/World/BIW"
    group(r, [MID + s.dx, s.dy, 0.30], rot("z", s.angle))
    shell = r + "/Shell"
    group(shell, [-MID, 0, 0])
    body(shell, False)
    for side in [-1, 1]:
        shape(
            r,
            [0, side * SIDE, 1.518],
            [1.62, 0.076, 0.034],
            "364859",
            solid=True,
            tag="Flange",
        )
        for x in [-0.762, 0.762]:
            cyl(r, [x, side * 0.695, 1.537], 0.064, 0.016, DARK)
            cyl(r, [x, side * 0.695, 1.547], 0.046, 0.005, "00ffff")
    r = "/World/Roof"
    s.source = np.array([3.15, 0, 2.418])
    group(r, s.source)
    roof(r, [0, 0, 0], "728899")
    box = shape(
        r, [0, 0, -0.003], [1.6, 1.294, 0.012], METAL, solid=True, tag="PanelCollider"
    )
    hide(box)
    for x in [-0.612, 0.612]:
        for y in [-0.49, 0.49]:
            cyl(r, [x, y, 0.021], 0.037, 0.010, "ec36bc")
    s.panel = rigid(s.world, r, 6.4, [0.96, 1.39, 2.32])
    r = "/World/Bridge"
    s.bridge = group(r, [3.15, 0, 0])
    for x in [-0.451, 0.451]:
        shape(r, [x, 0, 3.963], [0.128, 3.76, 0.14], YELLOW)
        for y in [-0.432, 0.432]:
            cyl(r, [x, y, 3.61], 0.094, 0.679, STEEL)
    r = "/World/Head"
    s.head = group(r, s.source)
    for x in [-0.451, 0.451]:
        shape(r, [x, 0, 0.18], [0.082, 1.093, 0.089], TEAL)
        for y in [-0.432, 0.432]:
            cyl(r, [x, y, 1.03], 0.057, 1.715, DARK)
            cyl(r, [x, y, 0.10], 0.052, 0.136, METAL)
            cyl(r, [x, y, 0.039], 0.114, 0.036, INK)
    for y in [-0.432, 0.432]:
        shape(r, [0, y, 0.205], [0.999, 0.088, 0.068], STEEL)


def bolt_positions(theta):
    a = theta + 2 * np.pi * np.arange(5) / 5
    return np.column_stack([np.cos(a), np.sin(a)]) * 0.05715


def garage(s):
    r = "/World/Car"
    group(r, [s.dx, 0, 0.68 + s.dy])
    body(r, True)
    for x, side in [(1.34, -1), (-1.34, 1), (1.34, 1)]:
        w = r + ("/FR" if x < 0 else "/RL" if side < 0 else "/RR")
        group(w, [x, side * 0.824, 0.355], rot("z", np.pi if side > 0 else 0))
        rotor(w)
        wheel(w)
    w = "/World/Hub"
    s.hub = WHEEL + np.array([s.dx, 0, s.dy])
    group(w, s.hub)
    rotor(w)
    s.pitches = bolt_positions(s.angle)
    s.lugs = []
    for i, (x, z) in enumerate(s.pitches):
        cyl(w, [x, -0.013, z], 0.012, 0.068, STEEL, RX)
        n = "/World/Fastener" + str(i)
        t, r0 = group(n, s.hub + [x, -0.094, z])
        cyl(n, [0, 0.008, 0], 0.026, 0.005, "515b65", RX)
        bolt(n, [0, 0, 0], 0.0125, 0.017, "f4a811")
        s.lugs.append((t, r0))
    s.spacing = 0.883
    # Both rim assemblies are indexed to the hub pattern on a dual roller shuttle.
    s.carts = []
    s.rims = []
    for i in range(2):
        n = "/World/" + ("SpareWheel" if i else "OriginalWheel")
        p = s.hub + [-i * s.spacing, -0.528 if i else 0, 0]
        s.rims.append(group(n, p))
        wheel(n, i)
        for x, z in s.pitches:
            cyl(n, [x, -0.079, z], 0.028, 0.003, INK, RX)
            cyl(n, [x, -0.082, z], 0.014, 0.004, "2c3542", RX)
        # Contrasting valve service tags identify original and replacement units.
        shape(n, [0, -0.113, 0.282], [0.066, 0.009, 0.037], TEAL if i else RED)
        c = "/World/Cradle" + str(i)
        s.carts.append(group(c, p))
        for x in [-0.18, 0.18]:
            cyl(c, [x, 0, -0.334], 0.052, 0.261, YELLOW, RX)
            shape(c, [x, 0, -0.39], [0.067, 0.212, 0.084], STEEL)
        shape(c, [0, 0, -0.442], [0.647, 0.25, 0.077], BLUE)
        shape(c, [0, 0, -0.705], [0.173, 0.156, 0.476], STEEL)
        shape(c, [0, 0, -0.94], [0.466, 0.295, 0.111], DARK)
    for x in [-2.223, -1.34, -0.457]:
        shape("/World/Shuttle", [x, -1.115, 0.036], [0.185, 0.93, 0.07], STEEL)
    shape("/World/Shuttle", [-1.34, -1.35, 0.058], [2.31, 0.146, 0.077], BLUE)
