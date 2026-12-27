"""No USD imports: all estimates use registered RGB and optical Z in metres."""

import numpy as np, cv2


def check(ok, reason):
    if not ok:
        raise ValueError(reason)


def unproject(uv, d, K, eye, C):
    p = np.column_stack([np.asarray(uv) + 0.5, np.ones(len(uv))])
    return (p @ np.linalg.inv(K).T * np.asarray(d).reshape(-1, 1)) @ C.T + eye


def project_world(x, K, eye, C):
    q = (np.asarray(x) - eye) @ C @ K.T
    return q[:, :2] / q[:, 2:] - 0.5


def components(mask, d, K, eye, C, amin, amax):
    n, lab, stats, centroids = cv2.connectedComponentsWithStats(mask.astype("uint8"))
    out = []
    for i in range(1, n):
        x, y, w, h, area = stats[i]
        if not amin <= area <= amax or not 0.66 < w / h < 1.48 or area / (w * h) < 0.43:
            continue
        pix = lab[y : y + h, x : x + w] == i
        depth = np.median(d[y : y + h, x : x + w][pix])
        if not np.isfinite(depth) or depth <= 0.01:
            continue
        xyz = unproject([centroids[i]], [depth], K, eye, C)[0]
        out.append((xyz, centroids[i], int(area)))
    return out


def markers(rgb, d, K, eye, C, roof=False):
    r, g, b = rgb.astype(np.int16).transpose(2, 0, 1)
    mask = (
        ((r - g > 60) & (b - g > 40) & (r > 120))
        if roof
        else ((g - r > 65) & (b - r > 65) & (g > 128) & (b > 130))
    )
    expected_z = 1.870 if roof else 1.8495
    pts = [
        q
        for q in components(mask, d, K, eye, C, 122, 1000)
        if abs(q[0][2] - expected_z) < 0.014
    ]
    check(len(pts) == 4, "Expected four datums, got " + str(pts))
    pts = sorted(pts, key=lambda p: (p[0][1] > 0, p[0][0]))
    xy = np.array([q[0][:2] for q in pts])
    uv = np.array([q[1] for q in pts])
    mid = xy.mean(0)
    dx, dy = (0.612, 0.49) if roof else (0.762, 0.695)
    local = np.array([[x, y] for y in [-dy, dy] for x in [-dx, dx]])
    U, _, V = np.linalg.svd(local.T @ (xy - mid))
    M = U @ V
    res = np.linalg.norm(local @ M + mid - xy, axis=1).max()
    angle = np.arctan2(*M[0, ::-1])
    check(
        res < 0.0025
        and abs(angle) < 0.025
        and np.linalg.norm(mid - [0.165, 0]) < 0.023
        and np.linalg.det(M) > 0.99,
        "Datum geometry unreliable",
    )
    img = rgb.copy()
    cv2.polylines(
        img,
        [np.rint(uv[[0, 1, 3, 2]]).astype(np.int32)],
        True,
        (41, 242, 196),
        3,
        cv2.LINE_AA,
    )
    for u in uv:
        cv2.circle(
            img, tuple(np.rint(u).astype(int)), 20, (255, 205, 23), 4, cv2.LINE_AA
        )
    return dict(xy=mid.tolist(), yaw=float(angle), residual_mm=float(res * 1000)), img


def roof_point(fit, x, y, z):
    t = fit["yaw"]
    c, s = np.cos(t), np.sin(t)
    return np.array([fit["xy"][0] + x * c - y * s, fit["xy"][1] + x * s + y * c, z])


def inspect_beads(fit, rgb, d, K, eye, C):
    # Sample local cross sections every 2 mm. Ignore glints off the reference rail.
    r, g, b = rgb.astype(np.int16).transpose(2, 0, 1)
    red = (
        (r > 128)
        & (r - g > 64)
        & (r - b > 80)
        & np.isfinite(d)
        & (np.abs(eye[2] - d - 1.846) < 0.017)
    )
    img = rgb.copy()
    summary = []
    for side in (-1, 1):
        xs = np.arange(-0.707, 0.709, 0.002)
        axis = np.array([roof_point(fit, x, side * 0.616, 1.847) for x in xs])
        uv = project_world(axis, K, eye, C)
        mat = np.rint(
            uv[:, None, :] + np.array([[0, i] for i in range(-12, 13)])
        ).astype(int)
        m = red[mat[:, :, 1], mat[:, :, 0]]
        widths = m.sum(1) * (eye[2] - 1.847) / K[0, 0] * 1000
        ok = widths > 6.0
        gap = []
        for chunk in np.split(np.arange(len(xs)), np.where(np.diff(ok))[0] + 1):
            valid = ok[chunk[0]]
            a, z = chunk[0], chunk[-1]
            col = (43, 242, 195) if valid else (255, 47, 105)
            cv2.line(
                img,
                tuple(np.rint(uv[a]).astype(int)),
                tuple(np.rint(uv[z]).astype(int)),
                col,
                4,
                cv2.LINE_AA,
            )
            if not valid and len(chunk) > 4:
                gap.append([round(float(xs[a]), 4), round(float(xs[z]), 4)])
                x, y = np.rint(uv[(a + z) // 2]).astype(int)
                cv2.rectangle(img, (x - 54, y - 24), (x + 54, y + 24), col, 5)
        summary.append(
            dict(
                side=side,
                coverage_pct=float(np.mean(ok) * 100),
                median_width_mm=float(np.median(widths)),
                gaps=gap,
            )
        )
    return summary, img


def lug_scan(rgb, d, K, eye, C, holes=False):
    """Find five gold heads or recessed bores in the calibrated wheel ROI."""
    r, g, b = rgb.astype(np.int16).transpose(2, 0, 1)
    y, x = np.indices(d.shape)
    # Restrict the search to the calibrated hub region. Reject spoke relief beyond it.
    roi = (x - 480) ** 2 + (y - 480) ** 2 < 83**2
    if holes:
        # The rim face is 1.5 mm behind the annular seat in this CAD model.
        mask = roi & (np.abs(d - 1.6155) < 0.0008) & (r < 112) & (g < 127)
    else:
        mask = roi & (r > g + 9) & (g > b + 10) & (r > 39) & (d > 1.55) & (d < 1.606)
    pts = components(mask, d, K, eye, C, 196, 1030)
    check(
        len(pts) == 5,
        "Need five distinct "
        + ("bores" if holes else "fasteners")
        + " got "
        + str(pts),
    )
    rows = np.array([q[0] for q in pts])
    centre = rows.mean(0)
    vec = rows - centre
    angle = np.arctan2(vec[:, 2], vec[:, 0])
    order = np.argsort((angle + 0.53) % (2 * np.pi))
    a = angle[order]
    interval = np.diff(np.unwrap(np.r_[a, a[0]]))
    radii = np.linalg.norm(vec[:, [0, 2]], axis=1)
    check(
        np.max(abs(radii - 0.05715)) < 0.0017
        and np.ptp(rows[:, 1]) < 0.002
        and np.max(abs(interval - 2 * np.pi / 5)) < 0.038,
        "Wrong bolt circle",
    )
    check(
        np.linalg.norm((centre - [-1.34, -0.9265, 1.035])[[0, 2]]) < 0.018,
        "Outside wheel station",
    )
    img = rgb.copy()
    for k, ix in enumerate(order):
        x, y = np.rint(pts[ix][1]).astype(int)
        cv2.circle(img, (x, y), 17, (54, 255, 192), 3, cv2.LINE_AA)
        cv2.putText(
            img, str(k + 1), (x - 6, y + 5), 0, 0.51, (245, 255, 255), 2, cv2.LINE_AA
        )
    cv2.drawMarker(
        img,
        tuple(np.rint(project_world([centre], K, eye, C)[0]).astype(int)),
        (255, 205, 33),
        cv2.MARKER_CROSS,
        22,
        3,
    )
    return dict(
        center=centre.tolist(),
        points=rows[order].tolist(),
        pcd=float(np.mean(radii) * 2000),
        yaw=float(a[0]),
        uv=[pts[ix][1].tolist() for ix in order],
    ), img


def finish_tag(rgb):
    y, x = np.indices(rgb.shape[:2])
    r, g, b = rgb.astype(np.int16).transpose(2, 0, 1)
    roi = (abs(x - 480) < 60) & (y < 235) & (y > 123)
    a = int(((r > g + 40) & (r > b + 35) & roi).sum())
    c = int(((g > r + 25) & (b > r + 24) & roi).sum())
    check(max(a, c) > 500 and min(a, c) < 220, "Missing or conflicting service label")
    return "replacement" if c > a else "outgoing"
