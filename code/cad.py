"""Parametric vehicle and cell CAD. World XYZ, metres. Colours are sRGB."""

from geometry import *
from pxr import UsdGeom, UsdPhysics, Gf, Vt, UsdShade, UsdLux
import math
from itertools import count

DARK = "162638"
INK = "0e1720"
STEEL = "788e9b"
METAL = "b9c7ce"
ALU = "d8e0e3"
TEAL = "00a494"
BLUE = "165ac2"
YELLOW = "ffbb15"
RED = "d32724"
GLASS = "162e41"
WHITE = "f1f5f8"
RUBBER = "242830"
RX = rot("x", np.pi / 2)
RY = rot("y", np.pi / 2)
serial = count()


def v(a):
    return Gf.Vec3d(*map(float, a))


def color(c):
    return Gf.Vec3f(*map(float, (np.array(bytes_to_rgb(c)) / 255.0) ** 2.2))


def bytes_to_rgb(c):
    return tuple(bytes.fromhex(c))


def orient(R):
    return Gf.Quatf(*np.roll(Rot.from_matrix(R).as_quat(), 1).tolist())


def init(stage):
    global S, mats
    S = stage
    mats = {}
    UsdGeom.SetStageMetersPerUnit(S, 1.0)
    UsdGeom.SetStageUpAxis(S, UsdGeom.Tokens.z)
    dome = UsdLux.DomeLight.Define(S, "/World/Skylight")
    dome.CreateIntensityAttr(1750)
    for i, (x, y) in enumerate([(-3, -2), (3, 3)]):
        a = UsdLux.RectLight.Define(S, "/World/Softbox" + str(i))
        a.AddTranslateOp().Set(v([x, y, 5.5]))
        a.CreateIntensityAttr(1080)
        a.CreateWidthAttr(4.0)
        a.CreateHeightAttr(2.0)


def paint(obj, c, shader=False):
    obj.CreateDisplayColorAttr([color(c)])
    if shader or c in (GLASS, STEEL, METAL, ALU, "0a7194", "ef532d", "2a5970"):
        if c not in mats:
            path = "/World/Finish/M" + c
            mat = UsdShade.Material.Define(S, path)
            node = UsdShade.Shader.Define(S, path + "/Surface")
            from pxr import Sdf

            node.CreateIdAttr("UsdPreviewSurface")
            node.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(color(c))
            node.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(
                0.18 if c == GLASS else 0.31
            )
            node.CreateInput("metallic", Sdf.ValueTypeNames.Float).Set(
                0.28 if c == GLASS else 0.48
            )
            mat.CreateSurfaceOutput().ConnectToSource(node.ConnectableAPI(), "surface")
            mats[c] = mat
        UsdShade.MaterialBindingAPI.Apply(obj.GetPrim()).Bind(mats[c])


def group(path, pos=(0, 0, 0), R=np.eye(3)):
    g = UsdGeom.Xform.Define(S, path)
    t = g.AddTranslateOp()
    t.Set(v(pos))
    r = g.AddOrientOp()
    r.Set(orient(R))
    return t, r


def name(path, tag):
    return path + "/" + tag + "_" + str(next(serial))


def shape(root, pos, dim, c, R=None, kind="Cube", tag="Part", solid=False):
    o = getattr(UsdGeom, kind).Define(S, name(root, tag))
    if kind == "Cube":
        o.CreateSizeAttr(1.0)
    elif kind == "Sphere":
        o.CreateRadiusAttr(0.5)
    else:
        o.CreateRadiusAttr(0.5)
        o.CreateHeightAttr(1.0)
    o.AddTranslateOp().Set(v(pos))
    if R is not None:
        o.AddOrientOp().Set(orient(R))
    o.AddScaleOp().Set(Gf.Vec3f(*map(float, dim)))
    paint(o, c)
    if solid:
        UsdPhysics.CollisionAPI.Apply(o.GetPrim())
    return o


def cyl(root, pos, d, h, c, R=None, **kw):
    return shape(root, pos, [d, d, h], c, R, "Cylinder", "Round", **kw)


def span(root, a, b, w, h, c, rounded=False):
    a, b = map(np.array, (a, b))
    u = b - a
    L = np.linalg.norm(u)
    if L < 1e-7:
        return
    z = u / L
    x = np.cross([0, 1, 0] if abs(z[1]) < 0.97 else [1, 0, 0], z)
    x /= np.linalg.norm(x)
    R = np.column_stack([x, np.cross(z, x), z])
    return shape(
        root, (a + b) / 2, [w, h, L], c, R, "Cylinder" if rounded else "Cube", "Beam"
    )


def mesh(root, pts, faces, c, tag="Skin", smooth=False):
    m = UsdGeom.Mesh.Define(S, name(root, tag))
    m.CreatePointsAttr(Vt.Vec3fArray.FromNumpy(np.array(pts, np.float32)))
    m.CreateFaceVertexCountsAttr(
        Vt.IntArray.FromNumpy(np.array([len(f) for f in faces], np.int32))
    )
    m.CreateFaceVertexIndicesAttr(
        Vt.IntArray.FromNumpy(np.array([i for f in faces for i in f], np.int32))
    )
    m.CreateDoubleSidedAttr(True)
    m.CreateSubdivisionSchemeAttr("none")
    if smooth:
        p = np.array(pts)
        n = np.zeros_like(p, dtype=float)
        for f in faces:
            e = np.cross(p[f[1]] - p[f[0]], p[f[-1]] - p[f[0]])
            n[list(f)] += e / (np.linalg.norm(e) + 1e-12)
        n /= np.linalg.norm(n, axis=1, keepdims=True) + 1e-15
        m.CreateNormalsAttr(Vt.Vec3fArray.FromNumpy(n.astype("f")))
        m.SetNormalsInterpolation("vertex")
    paint(m, c, True)
    return m


def grid(root, rows, c, tag="Stamp", smooth=True):
    n, m = len(rows), len(rows[0])
    f = []
    for i in range(n - 1):
        for j in range(m - 1):
            k = i * m + j
            f.append([k, k + m, k + m + 1, k + 1])
    return mesh(root, np.reshape(rows, (-1, 3)), f, c, tag, smooth)


def lathe(root, ctr, profile, c, n=64, tag="Rim"):
    return grid(
        root,
        [
            [np.array(ctr) + [r * np.cos(a), y, r * np.sin(a)] for r, y in profile]
            for a in np.linspace(0, 2 * np.pi, n + 1)
        ],
        c,
        tag,
        False,
    )


def line(root, pts, d, c):
    for a, b in zip(pts, pts[1:]):
        span(root, a, b, d, d, c, True)


def bolt(root, pt, r, h, c, theta=0):
    vert = [
        np.array(pt) + [r * np.cos(t + theta), j, r * np.sin(t + theta)]
        for j in (-h / 2, h / 2)
        for t in np.arange(6) * np.pi / 3
    ]
    mesh(
        root,
        vert,
        [list(range(6)), list(range(6, 12))]
        + [[i, (i + 1) % 6, 6 + (i + 1) % 6, i + 6] for i in range(6)],
        c,
        "Hex",
    )


def hide(obj, yes=True):
    UsdGeom.Imageable(obj.GetPrim()).GetVisibilityAttr().Set(
        "invisible" if yes else "inherited"
    )


def wheel(root, new=False):
    # Shoulder and tread profile, two grooves and a polished rim lip.
    profile = [
        (0.218, -0.09),
        (0.235, -0.104),
        (0.292, -0.111),
        (0.328, -0.103),
        (0.348, -0.085),
        (0.355, -0.065),
        (0.355, -0.038),
        (0.349, -0.036),
        (0.349, -0.031),
        (0.355, -0.029),
        (0.355, 0.029),
        (0.349, 0.031),
        (0.349, 0.036),
        (0.355, 0.038),
        (0.355, 0.065),
        (0.348, 0.085),
        (0.326, 0.103),
        (0.24, 0.105),
        (0.214, 0.092),
        (0.214, -0.09),
    ]
    lathe(root, [0, 0, 0], profile, "22282d" if new else "34383d", 92, "Tyre")
    for radius in (0.247, 0.315):
        lathe(
            root,
            [0, 0, 0],
            [(radius - 0.002, -0.109), (radius, -0.112), (radius + 0.002, -0.109)],
            "151b20",
        )
    lathe(
        root,
        [0, 0, 0],
        [
            (0.205, -0.10),
            (0.218, -0.11),
            (0.231, -0.11),
            (0.235, -0.085),
            (0.229, 0.094),
            (0.204, 0.094),
            (0.205, -0.10),
        ],
        ALU,
    )
    lathe(
        root,
        [0, 0, 0],
        [
            (0.008, -0.079),
            (0.078, -0.079),
            (0.093, -0.070),
            (0.105, -0.045),
            (0.105, 0.035),
            (0.008, 0.035),
        ],
        "526575",
    )
    for j in range(10):
        a = j * np.pi / 5
        for shift in (-1, 1):
            span(
                root,
                [0.080 * np.cos(a), -0.064, 0.080 * np.sin(a)],
                [
                    0.215 * np.cos(a + 0.087 * shift),
                    -0.084,
                    0.215 * np.sin(a + 0.087 * shift),
                ],
                0.019,
                0.025,
                ALU,
            )
    cyl(root, [0, -0.082, 0], 0.064, 0.011, DARK, RX)
    cyl(root, [0, -0.089, 0], 0.039, 0.004, TEAL if new else STEEL, RX)
    # Low-relief chevron tread geometry as a single mesh.
    p = []
    f = []
    for a in np.arange(72) * np.pi / 36:
        for sg in (-1, 1):
            k = len(p)
            for b, y in [
                (a, 0.037),
                (a + 0.009, 0.037),
                (a + 0.034, 0.084),
                (a + 0.025, 0.084),
            ]:
                r = 0.3555 - (y - 0.037) * 0.13
                p.append((r * np.cos(b), sg * y, r * np.sin(b)))
            f.append([k, k + 1, k + 2, k + 3])
    mesh(root, p, f, "13191f", "Tread")


def rotor(root):
    cyl(root, [0, 0.044, 0], 0.344, 0.024, STEEL, RX)
    cyl(root, [0, 0.023, 0], 0.18, 0.033, "45505b", RX)
    cyl(root, [0, -0.004, 0], 0.056, 0.039, METAL, RX)
    shape(root, [0.139, 0.024, 0], [0.062, 0.078, 0.147], RED)
    for a in np.arange(20) * np.pi / 10:
        cyl(root, [0.144 * np.cos(a), 0.031, 0.144 * np.sin(a)], 0.011, 0.003, INK, RX)


def body(root, finished):
    c = "0a7194" if finished else METAL
    # Longitudinal cross sections of a compact crossover, nose at negative X.
    xs = [
        -2.22,
        -2.17,
        -2.04,
        -1.78,
        -1.35,
        -1.16,
        -0.66,
        -0.13,
        0.72,
        1.48,
        1.84,
        2.09,
        2.16,
    ]
    ws = [
        0.62,
        0.787,
        0.874,
        0.907,
        0.924,
        0.918,
        0.902,
        0.9,
        0.896,
        0.924,
        0.903,
        0.859,
        0.735,
    ]
    zs = [
        0.72,
        0.795,
        0.864,
        0.913,
        0.948,
        0.969,
        0.992,
        1.0,
        1.01,
        1.045,
        1.067,
        1.028,
        0.972,
    ]

    def at(x):
        return np.interp(x, xs, ws), np.interp(x, xs, zs)

    xgrid = sorted(
        set(
            xs
            + list(np.linspace(-2.22, 2.16, 85))
            + [
                k + 0.421 * np.cos(a)
                for k in (-1.34, 1.34)
                for a in np.linspace(0, np.pi, 28)
            ]
        )
    )
    shape(root, [0, 0, 0.295], [4.10, 1.32, 0.158], DARK if finished else STEEL)
    for sg in (-1, 1):
        rows = []
        for x in xgrid:
            w, z = at(x)
            q = min(abs(x + 1.34), abs(x - 1.34))
            low = 0.355 + np.sqrt(max(0.0, 0.421**2 - q**2)) if q < 0.42101 else 0.205
            rows.append(
                [
                    [x, sg * y, h]
                    for y, h in [
                        (w - 0.045, low),
                        (w - 0.005, low + 0.02),
                        (w, 0.5 * (low + z)),
                        (w + 0.007, z - 0.097),
                        (w - 0.008, z - 0.046),
                        (w - 0.066, z),
                        (w - 0.139, z + 0.006),
                    ]
                ]
            )
        if finished:
            grid(root, rows, c, "Quarter")
        else:
            grid(root, [row for row in rows if row[0][0] < -0.92], c, "Front")
            grid(root, [row for row in rows if row[0][0] > 0.92], c, "Rear")
            shape(root, [0, sg * 0.84, 0.315], [1.94, 0.142, 0.16], STEEL)
            for dx in [-0.96, 0.13, 0.96]:
                span(
                    root,
                    [dx, sg * 0.83, 0.32],
                    [dx, sg * 0.833, 1.005],
                    0.084,
                    0.092,
                    METAL,
                )
            span(
                root,
                [-0.982, sg * 0.813, 0.826],
                [-1.192, sg * 0.812, 0.961],
                0.108,
                0.089,
                METAL,
            )
        for xc in (-1.34, 1.34):
            rows = []
            for a in np.linspace(0, np.pi, 41):
                rows.append(
                    [
                        [
                            xc + r * np.cos(a),
                            sg * (at(xc + r * np.cos(a))[0] + off),
                            0.355 + r * np.sin(a),
                        ]
                        for r, off in [
                            (0.391, -0.098),
                            (0.398, 0.003),
                            (0.407, 0.017),
                            (0.435, 0.015),
                            (0.445, -0.008),
                        ]
                    ]
                )
            grid(root, rows, INK if finished else STEEL, "Arch")
            if not finished:
                cyl(root, [xc, sg * 0.69, 0.355], 0.76, 0.074, STEEL, RX)
        shape(
            root,
            [0, sg * 0.875, 0.217],
            [1.844, 0.091, 0.10],
            DARK if finished else STEEL,
        )
        span(
            root, [-1.23, sg * 0.806, 0.946], [-0.63, sg * 0.67, 1.515], 0.089, 0.072, c
        )
        span(
            root,
            [0.156, sg * 0.844, 1.002],
            [0.171, sg * 0.669, 1.515],
            0.073,
            0.069,
            INK if finished else STEEL,
        )
        span(root, [0.96, sg * 0.67, 1.515], [1.72, sg * 0.827, 1.01], 0.175, 0.112, c)
        span(
            root, [-0.68, sg * 0.664, 1.509], [1.02, sg * 0.664, 1.509], 0.054, 0.09, c
        )
        if finished:
            for i, k in enumerate(
                [[-1.173, 0.11, 0.118, -0.60], [0.20, 1.632, 0.91, 0.21]]
            ):
                a, b, u, t = k
                q = [
                    [a, sg * 0.827, at(a)[1]],
                    [b, sg * 0.827, at(b)[1]],
                    [u, sg * 0.681, 1.485],
                    [t, sg * 0.681, 1.485],
                ]
                mesh(root, q, [[0, 1, 2, 3]], GLASS, "Window")
                line(root, q + [q[0]], 0.019, INK)
            for x in [-0.894, 0.147, 0.914]:
                line(
                    root,
                    [
                        [x, sg * (at(x)[0] + 0.007), h]
                        for h in (0.28, 0.51, 0.85, at(x)[1] - 0.08)
                    ],
                    0.006,
                    INK,
                )
            for x in (-0.03, 0.757):
                shape(
                    root, [x, sg * (at(x)[0] + 0.016), 0.885], [0.156, 0.022, 0.03], ALU
                )
            span(
                root,
                [-1.008, sg * 0.828, 1.01],
                [-0.934, sg * 0.991, 1.046],
                0.043,
                0.064,
                DARK,
            )
            shape(
                root, [-0.93, sg * 1.01, 1.07], [0.18, 0.202, 0.115], c, None, "Sphere"
            )
        else:
            for x in (-0.97, 0.13, 0.96):
                span(
                    root,
                    [x, sg * 0.798, 0.365],
                    [x, sg * 0.798, 0.963],
                    0.09,
                    0.074,
                    STEEL,
                )
            for x in np.arange(-0.78, 0.9, 0.14):
                cyl(root, [x, sg * 0.925, 0.383], 0.029, 0.018, DARK, RX)
    for a, b in [(-2.22, -1.18), (1.65, 2.16)]:
        grid(
            root,
            [
                [
                    [x, t * (at(x)[0] - 0.075), at(x)[1] + 0.049 * (1 - t * t)]
                    for t in np.linspace(-1, 1, 19)
                ]
                for x in np.linspace(a, b, 21)
            ],
            c,
            "Hood",
        )
    for x in (-2.22, 2.16):
        w, z = at(x)
        sg = np.sign(x)
        grid(
            root,
            [
                [[x - sg * 0.048 * y**2, y * w, h] for y in np.linspace(-1, 1, 17)]
                for h in [0.20, 0.36, z - 0.1, z + 0.02]
            ],
            c,
            "End",
        )
        shape(root, [x, 0, 0.333], [0.082, 1.46, 0.136], DARK if finished else STEEL)
        for y in (-1, 1):
            shape(
                root,
                [x - sg * 0.02, y * 0.59, z - 0.074],
                [0.12, 0.39, 0.109],
                GLASS if finished else DARK,
                rot("z", -sg * y * 0.29),
            )
            if finished:
                shape(
                    root,
                    [x + sg * 0.049, y * 0.59, z - 0.063],
                    [0.026, 0.355, 0.033],
                    WHITE if x < 0 else RED,
                    rot("z", -sg * y * 0.29),
                )
        shape(root, [x + sg * 0.017, 0, 0.52], [0.071, 0.815, 0.249], INK)
        for z1 in np.arange(0.429, 0.64, 0.042):
            shape(root, [x + sg * 0.055, 0, z1], [0.008, 0.8, 0.008], STEEL)
        if finished:
            shape(root, [x + sg * 0.07, 0, 0.442], [0.019, 0.432, 0.098], WHITE)
    if finished:
        for x, y in [(-1.21, -0.63), (1.67, 0.96)]:
            grid(
                root,
                [
                    [
                        [
                            (1 - a) * x + a * y - 0.027 * (1 - t * t) * np.sign(-y),
                            t * (0.815 - 0.15 * a),
                            (1 - a) * (at(x)[1] + 0.048 * (1 - t * t)) + a * 1.512,
                        ]
                        for t in np.linspace(-1, 1, 23)
                    ]
                    for a in np.linspace(0, 1, 8)
                ],
                GLASS,
                "Windshield",
            )
        roof(root, [0.165, 0, 1.524], c)
        shape(root, [1.018, 0, 1.515], [0.166, 1.382, 0.031], INK)
    else:
        for x in (-0.623, 0.95):
            shape(root, [x, 0, 1.492], [0.099, 1.328, 0.046], STEEL)
        for x in np.arange(-1.13, 1.6, 0.19):
            shape(root, [x, 0, 0.396], [0.061, 1.381, 0.056], STEEL)
        for x in [-0.8, 0.45]:
            shape(root, [x, 0, 0.608], [0.12, 0.35, 0.44], METAL)


def roof(root, center, c):
    grid(
        root,
        [
            [
                np.array(center)
                + [0.805 * u, 0.66 * t, 0.047 * (1 - t * t) * (1 - u * u)]
                for t in np.linspace(-1, 1, 29)
            ]
            for u in np.linspace(-1, 1, 25)
        ],
        c,
        "RoofSkin",
    )
    for s in (-1, 1):
        shape(root, np.array(center) + [0, 0.644 * s, -0.003], [1.61, 0.032, 0.009], c)
