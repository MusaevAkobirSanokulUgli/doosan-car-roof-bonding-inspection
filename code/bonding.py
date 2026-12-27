"""Closed-loop roof flange bonding with controlled interruption and localized rework."""

from engine import *
from perception import markers, roof_point, inspect_beads


def gantry(s, target, yaw, duration):
    a = s.headpos.copy()
    a0 = s.headrot
    n = round(duration / DT)
    for i in range(n):
        u = smooth((i + 1) / n)
        p = a + u * (np.array(target) - a)
        s.headrot = a0 + (yaw - a0) * u
        s.speed = (p - s.headpos) / DT
        s.headpos = p
        s.bridge[0].Set(v([*p[:2], 0]))
        s.head[0].Set(v(p))
        s.head[1].Set(orient(rot("z", s.headrot)))
        s.tick()
    s.speed = np.zeros(3)
    s.wait(0.20)


def cycle(s):
    s.phase(
        1, "Locate the body", "Read the four locating pins before either arm enters."
    )
    s.wait(1.7)
    frame = s.snap("datums")
    fit, s.scan_img = markers(*frame)
    s.image("registration", s.scan_img)
    s.event("registered", **fit)
    s.rows = [
        ("Pins", "4 / 4"),
        ("Body yaw", f"{np.degrees(fit['yaw']):+.2f}°"),
        ("Fit residual", f"{fit['residual_mm']:.2f} mm"),
    ]
    s.wait(1.65)
    homes = [a.home for a in s.arms]

    def point(i, x, h):
        return roof_point(fit, x, (-1 if i == 0 else 1) * SIDE, ROOF_Z + h)

    start = [-0.723, 0.723]
    finish = [0.723, -0.723]

    def across(xx, h):
        return [point(i, x, h) for i, x in enumerate(xx)]

    s.phase(
        2,
        "Approach both rails",
        "Move to the two measured flange start points.",
        [("Arm A", "Front to rear"), ("Arm B", "Rear to front"), ("Valve", "Closed")],
    )
    s.view([-2.11, -3.27, 3.29], [0.02, 0, 1.888])
    s.move(across(start, 0.158), 2.35)
    s.move(across(start, 0.010), 0.8)
    s.image("ready")
    s.phase(
        3,
        "Apply adhesive",
        "A simulated flow interruption leaves one gap.",
        [
            ("Flanges", "2 × 1.446 m"),
            ("Standoff", "10 mm"),
            ("Control", "TCP feedback"),
        ],
    )

    def dispense(targets, duration, active, interrupt):
        previous = [None, None]
        distance = [0.0, 0.0]

        def deposit(k, n):
            if k % 8 and k < n:
                return
            for i in active:
                measured = s.arms[i].tip()
                require(
                    abs(measured[2] - ROOF_Z - 0.010) < 0.0035,
                    "Nozzle height unsafe " + str(measured),
                )
                if interrupt and i == 0 and 0.43 < k / n < 0.478:
                    previous[i] = None
                    continue
                p = measured.copy()
                p[2] = ROOF_Z + 0.005
                a = previous[i]
                if a is not None:
                    delta = p - a
                    length = np.linalg.norm(delta)
                    if length < 0.004 and k < n:
                        continue
                    if length > 0.0001:
                        require(length < 0.021, "Flow step too large")
                        delta /= length
                        span(
                            "/World/Beads/" + ("South" if i == 0 else "North"),
                            a - delta * 0.001,
                            p + delta * 0.001,
                            0.014,
                            0.014,
                            "ff3c0a",
                            True,
                        )
                        distance[i] += length
                previous[i] = p

        s.move(targets, duration, deposit)
        s.event("valve_path", lengths_m=distance)

    s.view([-1.53, -2.042, 2.801], [0.04, 0, 1.84])
    dispense(across(finish, 0.010), 8.4, [0, 1], s.args.fault != "clean")
    s.image("adhesive")
    s.move(across(finish, 0.159), 0.8)
    s.move(homes, 2.45)

    def inspect(name):
        frame = s.snap(name)
        report, s.scan_img = inspect_beads(fit, *frame)
        s.image(name, s.scan_img)
        s.event(name, rails=report)
        return report

    s.view([-0.58, -1.239, 3.21], [0.06, -0.055, 1.83])
    raw = inspect("before")
    gaps = [(i, p) for i, r in enumerate(raw) for p in r["gaps"]]
    s.phase(
        4,
        "Inspect both beads",
        "The overhead camera measures adhesive continuity.",
        [
            ("South rail", f"{raw[0]['coverage_pct']:.1f}%"),
            ("North rail", f"{raw[1]['coverage_pct']:.1f}%"),
            ("Gaps found", str(len(gaps))),
        ],
        bool(gaps),
    )
    s.wait(2.5)
    if gaps:
        require(len(gaps) == 1, "Multiple gaps need review")
        idx, (a, b) = gaps[0]
        mm = (b - a) * 1000
        require(12 < mm < 185, "Outside rework envelope")
        s.phase(
            5,
            "Repair one gap",
            "Only the missing section and overlap are reworked.",
            [
                ("Gap length", f"{mm:.0f} mm"),
                ("Overlap", "12 mm per end"),
                ("Roof install", "Interlocked"),
            ],
            True,
        )
        s.view([-0.706, -1.396, 2.493], [0.041, -0.62, 1.869])

        def one(x, h):
            target = [None, None]
            target[idx] = point(idx, x, h)
            return target

        s.move(one(a - 0.012, 0.14), 1.7)
        s.move(one(a - 0.012, 0.01), 0.78)
        if s.args.fault != "blocked":
            dispense(one(b + 0.012, 0.01), 1.72, [idx], False)
        s.image("repair")
        s.move(one(b + 0.012, 0.14), 0.86)
        s.move(homes, 1.73)
    s.view([-1.77, -2.9, 3.109], [0.15, 0, 1.851])
    ok = inspect("after")
    require(
        all(
            not r["gaps"] and r["coverage_pct"] > 99.6 and 8 < r["median_width_mm"] < 23
            for r in ok
        ),
        "Bond line rejected. Roof transfer inhibited.",
    )
    s.phase(
        6,
        "Release the interlock",
        "Both rails passed a second independent camera scan.",
        [
            ("Continuity A", f"{ok[0]['coverage_pct']:.1f}%"),
            ("Continuity B", f"{ok[1]['coverage_pct']:.1f}%"),
            ("Transfer", "Enabled"),
        ],
    )
    s.wait(2.0)
    require(
        all(np.linalg.norm(arm.tip() - arm.home) < 0.003 for arm in s.arms),
        "Arms in portal",
    )
    s.view([3.38, -4.71, 3.21], [1.018, 0, 1.77])
    s.phase(
        7,
        "Install roof panel",
        "The vacuum bridge follows the measured body offset.",
        [("Part", "Roof skin"), ("Load model", "6.4 kg"), ("Vacuum", "Engaged")],
    )
    dest = fit["xy"]
    yaw = fit["yaw"]
    gantry(s, [*dest, 2.418], yaw, 6.55)
    s.image("bridge")
    s.view([-2.35, -3.95, 2.85], [0.15, 0, 1.8])
    gantry(s, [*dest, 1.889], yaw, 2.84)
    gantry(s, [*dest, 1.846], yaw, 1.16)
    require(np.linalg.norm(xyz(pose(s.panel)) - s.headpos) < 0.003, "Bad transfer")
    s.vac = False
    s.event("vacuum_off", observed=xyz(pose(s.panel)).tolist())
    s.rows = [
        ("Vacuum", "Released"),
        ("Support", "Roof rails"),
        ("Bridge", "Retracting"),
    ]
    s.wait(0.93)
    s.image("seated")
    gantry(s, [*dest, 2.418], yaw, 2.75)
    s.wide()
    gantry(s, s.source, 0.0, 5.85)
    frame = s.snap("installed")
    final, s.scan_img = markers(*frame, roof=True)
    s.image("panel_check", s.scan_img)
    actual = pose(s.panel)
    err = float(np.linalg.norm(np.subtract(final["xy"], dest)) * 1000)
    true = float(np.linalg.norm(xyz(actual)[:2] - [MID + s.dx, s.dy]) * 1000)
    z = float(actual[2, 3])
    require(
        err < 3.0
        and true < 3
        and abs(final["yaw"] - yaw) < 0.004
        and abs(z - 1.844) < 0.0025
        and actual[2, 2] > 0.9999,
        "Final seating failed " + str((err, z, true)),
    )
    s.stats.update(
        coverage=[r["coverage_pct"] for r in ok],
        gap_mm=round(mm, 2) if gaps else 0,
        vision_seating_mm=err,
        physical_seating_mm=true,
        seated_z=z,
        fit=fit,
        roof=final,
    )
    s.phase(
        8,
        "Roof seated",
        "Final camera registration and physical seating verified.",
        [
            ("XY deviation", f"{err:.2f} mm"),
            ("Open gaps", "0"),
            ("Disposition", "Vision pass"),
        ],
    )
    s.view([-3.902, -4.47, 3.203], [0.04, 0, 1.516])
    s.image("complete")
    s.wait(3.1)
