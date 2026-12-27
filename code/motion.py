"""Tool trajectories in metres, flange-local Z is the tool axis."""

from geometry import *
from scipy.interpolate import CubicSpline

TOP = np.diag([1.0, -1.0, -1.0]) @ rot("z", -np.pi / 2)
NOZZLE = 0.257
SOCKET = 0.248
WHEEL = np.array([-1.34, -0.824, 1.035])
ROOF_Z = 1.835
MID = 0.165
SIDE = 0.616
FACING = np.column_stack(([1, 0, 0], [0, 0, -1], [0, 1, 0]))


def roof_arm(side):
    B = T([MID, side * 1.33, 1.805], rot("z", -side * np.pi / 2))
    return B, B[:3, :3] @ TOP, NOZZLE


def shop_arm():
    return T([-0.655, -1.889, 0.879], rot("z", 2.26)), FACING, SOCKET


def solve(spec, p, seed):
    B, R, L = spec
    return ik(inv(B) @ T(np.array(p) - R[:, 2] * L, R), seed)


def smooth(u):
    return u**3 * (10 + u * (-15 + 6 * u))


def route(spec, q0, p0, p1):
    knots = [q0]
    n = max(5, int(np.linalg.norm(np.subtract(p1, p0)) / 0.042) + 1)
    for u in np.linspace(0, 1, n)[1:]:
        knots.append(
            solve(spec, (1 - u) * np.asarray(p0) + u * np.asarray(p1), knots[-1])
        )
    return CubicSpline(np.linspace(0, 1, n), knots)


def tcp(spec, q):
    B, R, L = spec
    return project(B @ fk(q), [0, 0, L])


def initial(spec, p):
    for seed in [
        [0, 0.1, 1.5, 3, -1.45, 0],
        [0, 0.5, 1.25, 0, 1.3, 0],
        [0, 0.1, 1.5, 3, 1.5, 0],
        [0, 1.4, -1.45, 0, 1.1, 0],
    ]:
        try:
            return solve(spec, p, seed)
        except ValueError:
            pass
    raise ValueError("No IK at " + str(p))


def bench():
    for s in [-1, 1, 0]:
        spec = roof_arm(s) if s else shop_arm()
        path = (
            [
                [MID, 1.04 * s, 2.154],
                [-0.565, 0.616 * s, 1.99],
                [-0.565, 0.616 * s, 1.843],
                [0.895, 0.616 * s, 1.843],
                [0.895, 0.616 * s, 2.01],
                [MID, 1.04 * s, 2.154],
            ]
            if s
            else [
                [-0.944, -1.36, 1.488],
                [-1.34, -1.06, 1.094],
                [-1.34, -0.92, 1.094],
                [-1.35, -0.919, 0.98],
                [-1.34, -1.12, 0.982],
                [-0.944, -1.36, 1.488],
            ]
        )
        p = path[0]
        q = initial(spec, p)
        print("branch", s, q)
        for a in path[1:]:
            cur = route(spec, q, p, a)
            p = a
            q = cur(1.0)
            print(np.round(q, 2), np.round(tcp(spec, q), 4))


if __name__ == "__main__":
    bench()
