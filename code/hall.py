from cad import *
from motion import *


def hall(shop):
    r = "/World/Building"
    shape(r, [0, 0, -0.07], [20, 15, 0.14], "596979" if shop else "73808a", solid=True)
    for y in range(-6, 7, 2):
        shape(r, [0, y, 0.0005], [18, 0.009, 0.001], STEEL)
    for x in range(-8, 9, 2):
        shape(r, [x, 0, 0.0005], [0.009, 14, 0.001], STEEL)
    for s in (-1, 1):
        shape(r, [0, s * 5.9, 2.7], [17, 0.12, 5.4], "b8c4c8")
        shape(r, [0, s * 5.824, 0.60], [17, 0.04, 1.20], DARK)
        shape(r, [0, s * 5.79, 1.24], [17, 0.05, 0.072], TEAL if shop else YELLOW)
        for x in range(-8, 9, 2):
            shape(r, [x, s * 5.74, 2.66], [0.122, 0.18, 5.35], STEEL)
            shape(r, [x, s * 5.78, 3.7], [1.86, 0.05, 1.37], "728c9d")
            shape(r, [x, s * 5.726, 3.7], [1.87, 0.022, 0.052], ALU)
            shape(r, [x, s * 5.726, 3.7], [0.047, 0.02, 1.42], ALU)
        shape(r, [s * 8.4, 0, 2.55], [0.14, 12, 5.1], METAL)
        for i in range(14):
            shape(r, [s * 8.28, 0, 0.132 + 0.22 * i], [0.105, 3.8, 0.20], STEEL)
        for x in range(-6, 7, 3):
            shape(r, [x, s * 3.3, 4.9], [2.36, 0.225, 0.046], WHITE)
    for x in np.arange(-6, 7, 3):
        shape(r, [x, 0, 5.18], [0.155, 11.9, 0.26], STEEL)
    for i in range(3):
        x = i * 1.33 - 2.34
        y = 3.23 if shop else 3.8
        shape(r, [x, y, 0.495], [1.285, 0.68, 0.96], BLUE if shop else ALU)
        shape(r, [x, y, 1.0], [1.317, 0.702, 0.054], INK)
        for j in range(6):
            shape(
                r,
                [x, y - 0.348, 0.125 + j * 0.143],
                [1.167, 0.023, 0.127],
                DARK if shop else STEEL,
            )
            shape(r, [x, y - 0.374, 0.16 + j * 0.143], [0.81, 0.038, 0.014], METAL)
        if shop:
            shape(r, [x, y + 0.27, 1.585], [1.28, 0.06, 1.12], DARK)
            for j in range(8):
                a = x - 0.488 + j * 0.134
                span(
                    r,
                    [a, y + 0.201, 1.76],
                    [a, y + 0.201, 1.43 - j * 0.017],
                    0.024,
                    0.017,
                    METAL,
                )
                cyl(r, [a, y + 0.201, 1.76], 0.053, 0.025, METAL, RX)
                cyl(r, [a, y + 0.182, 1.76], 0.031, 0.015, DARK, RX)
        else:
            shape(r, [x, y, 1.72], [1.295, 0.676, 1.38], ALU)
            shape(r, [x + 0.31, y - 0.35, 1.74], [0.29, 0.04, 0.433], INK)
    for s in (-1, 1):
        shape(r, [0.45, s * 2.52, 0.002], [9.1, 0.065, 0.003], YELLOW)
        shape(r, [s * 4.2, 0, 0.002], [0.061, 5.08, 0.003], YELLOW)
    for i in range(29):
        shape(
            r,
            [-3.76 + i * 0.30, -2.68, 0.003],
            [0.082, 0.264, 0.003],
            YELLOW,
            rot("z", -0.55),
        )
    if shop:
        # Stationary locked two-post lift, angled support arms and pads.
        for s in (-1, 1):
            p = [0.16, s * 1.60, 0]
            for z, dim, c in [
                (0.052, [0.58, 0.62, 0.104], DARK),
                (1.715, [0.27, 0.31, 3.36], BLUE),
                (0.627, [0.345, 0.38, 0.42], DARK),
                (3.35, [0.33, 0.36, 0.18], ALU),
            ]:
                shape(r, [p[0], p[1], z], dim, c)
            for k in (-1, 1):
                a = [0.16, s * 1.57, 0.688]
                b = [k * 0.804, s * 0.745, 0.688]
                span(r, a, b, 0.116, 0.135, YELLOW)
                cyl(r, [*b[:2], 0.774], 0.134, 0.127, DARK)
            for n in range(5):
                shape(
                    r, [0.16, s * 1.60, 1.14 + n * 0.137], [0.283, 0.323, 0.044], YELLOW
                )
        shape(r, [0.16, 0, 3.384], [0.25, 3.4, 0.178], BLUE)
        for j in [-1, 1]:
            for i in range(3):
                a = [3.64, j * 1.52, 0.122 + i * 0.209]
                rr = r + f"/Rack_{j + 1}_{i}"
                group(rr, a, RX)
                lathe(
                    rr,
                    [0, 0, 0],
                    [
                        (0.21, -0.099),
                        (0.307, -0.098),
                        (0.342, -0.075),
                        (0.342, 0.075),
                        (0.308, 0.10),
                        (0.21, 0.10),
                        (0.21, -0.099),
                    ],
                    RUBBER,
                )
        for x in [-3.43, 2.93]:
            shape(r, [x, 0, 0.006], [0.068, 4.01, 0.008], WHITE)
    else:
        for sg in (-1, 1):
            shape(r, [0, sg * 0.554, 0.164], [14.3, 0.194, 0.307], DARK)
            shape(r, [0, sg * 0.554, 0.33], [14.3, 0.141, 0.031], YELLOW)
            for x in np.arange(-6.97, 7.05, 0.244):
                cyl(r, [x, sg * 0.553, 0.332], 0.112, 0.24, STEEL, RX)
            shape(r, [0, sg * 0.546, 0.427], [4.512, 0.15, 0.071], STEEL)
            for x in (-1.81, 1.65):
                shape(r, [x, sg * 0.546, 0.496], [0.196, 0.247, 0.073], YELLOW)
            for x in np.arange(-4.5, 5.6, 1.5):
                shape(r, [x, sg * 2.932, 1.03], [0.076, 0.076, 2.05], YELLOW)
            for z in [0.19, 1.95]:
                shape(r, [0.73, sg * 2.932, z], [10.5, 0.044, 0.064], DARK)
            for x in [-3.54, 4.22]:
                shape(r, [x, sg * 1.786, 1.92], [0.184, 0.184, 3.84], STEEL)
                shape(r, [x, sg * 1.786, 0.34], [0.22, 0.22, 0.68], YELLOW)
            shape(r, [0.34, sg * 1.786, 3.762], [8.11, 0.203, 0.213], DARK)
            shape(r, [0.34, sg * 1.786, 3.876], [8.11, 0.085, 0.037], ALU)
        for x in [-4.94, 5.87]:
            scale = r + ("/Prior" if x < 0 else "/Next")
            group(scale, [x, 0, 0.30])
            body(scale, False)


def mount(name, spec, shop):
    p = spec[0][:3, 3]
    r = "/World/Tools/" + name
    for z, w, h, c in [
        (p[2] / 2, 0.302, p[2] - 0.02, DARK),
        (0.047, 0.496, 0.094, STEEL),
        (p[2] - 0.038, 0.375, 0.076, TEAL),
        (p[2] - 0.188, 0.319, 0.074, YELLOW),
    ]:
        shape(r, [*p[:2], z], [w, w, h], c)
    r = "/World/" + name + "/flange_link/Tool"
    for z, d, h, c in [
        (0.017, 0.132, 0.034, DARK),
        (0.043, 0.116, 0.02, METAL),
        (0.101, 0.092, 0.106, YELLOW if shop else TEAL),
        (0.163, 0.072, 0.025, STEEL),
        (0.192, 0.052, 0.047, INK),
    ]:
        cyl(r, [0, 0, z], d, h, c)
    if not shop:
        cyl(r, [0, 0, 0.236], 0.019, 0.042, "d18c52")
        cyl(r, [0, 0, 0.222], 0.033, 0.02, STEEL)
        shape(r, [0.048, 0, 0.105], [0.028, 0.048, 0.091], DARK)
    else:
        cyl(r, [0, 0, 0.231], 0.034, 0.034, METAL)
        shape(r, [0.056, 0, 0.112], [0.044, 0.061, 0.116], DARK)
        shape(r, [0.081, 0, 0.091], [0.009, 0.037, 0.031], TEAL)


def camera_mount(shop):
    r = "/World/Sensors"
    if not shop:
        # A cantilever holds the camera above the line, below the overhead track.
        span(r, [-3.54, 1.787, 3.57], [-3.54, 0, 3.57], 0.075, 0.072, STEEL)
        span(r, [-3.54, 0, 3.57], [MID, 0, 3.57], 0.079, 0.075, STEEL)
        shape(r, [MID, 0, 3.491], [0.169, 0.117, 0.134], DARK)
        cyl(r, [MID, 0, 3.414], 0.071, 0.021, TEAL)
    else:
        x = WHEEL[0]
        y = -2.59
        shape(r, [x, y, 0.501], [0.06, 0.061, 1.001], STEEL)
        shape(r, [x, y, 0.04], [0.331, 0.287, 0.08], INK)
        shape(r, [x, y, 1.035], [0.225, 0.117, 0.09], DARK)
        for j in [-1, 0, 1]:
            cyl(
                r,
                [x + j * 0.067, y + 0.066, 1.035],
                0.045,
                0.017,
                TEAL if not j else STEEL,
                RX,
            )
