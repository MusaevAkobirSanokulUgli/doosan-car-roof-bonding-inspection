"""Stationary-lift service cell. Captive nut magazine and threaded engagement are process models."""

from engine import *
from perception import lug_scan, finish_tag

STAR = [0, 2, 4, 1, 3]
PITCH = 0.0015
TURNS = 10


def scan(s, key, holes=False):
    f = s.snap(key)
    fit, s.scan_img = lug_scan(*f, holes=holes)
    tag = finish_tag(f[0])
    s.image(key, s.scan_img)
    s.event(key, fit=fit, tag=tag)
    return fit, tag


def carriage(s, offsets, duration):
    # Two guided rollers, not a free-body tyre. Motion is interlocked to the spindle park.
    require(
        np.linalg.norm(s.arms[0].tip() - s.arms[0].home) < 0.002, "Retract the spindle"
    )
    require(s.stored == set(range(5)), "Wheel still retained")
    starts = [np.array(x[0].Get()) for x in s.rims]
    n = round(duration / DT)
    for k in range(n):
        u = smooth((k + 1) / n)
        for i in range(2):
            p = starts[i] + u * (offsets[i] - starts[i])
            for a in (s.rims, s.carts):
                a[i][0].Set(v(p))
        s.tick()
    s.wait(0.25)


def operate(s, fit, k, mode):
    a = s.arms[0]
    x, y, z = fit["points"][k]
    if mode == "run_down":
        # Convert the measured bore face to the seated fastener face for this wheel drawing.
        y -= 0.022
    reference = np.array([x, y, z])
    seat = reference + [0, 0.006, 0]
    clear = reference + [0, -0.116, 0]
    start = seat - [0, PITCH * TURNS, 0]
    t, r = s.lugs[k]
    s.thumb = f"Socket {k + 1:02d}"
    s.scan_img = s.pattern.copy()
    uv = tuple(np.rint(fit["uv"][k]).astype(int))
    cv2.circle(s.scan_img, uv, 23, (255, 129, 39), 4, cv2.LINE_AA)

    def info(label, m):
        s.rows = [
            ("Socket", f"{k + 1}   /   5"),
            ("Spindle", label),
            ("Torque model", f"{m:.0f}% ref."),
        ]

    info("Align", 0)
    s.move([clear], 2.04 if s.newpass else 0.525)
    s.newpass = False
    origin = s.hub + np.r_[s.pitches[k, 0], -0.094, s.pitches[k, 1]]

    def socket_follow(j, n):
        if j % 4 == 0 or j == n:
            t.Set(v(a.tip() + [0, 0.0025, 0]))

    if mode == "run_down":
        require(k in s.stored, "Magazine empty")
        t.Set(v(a.tip() + [0, 0.0025, 0]))
        hide(t.GetAttr(), False)
        s.move([start], 0.72, socket_follow)
    else:
        s.move([seat], 0.73)
    actual = a.tip()
    goal = start if mode == "run_down" else seat
    tip_error = float(np.linalg.norm(actual - goal) * 1000)
    align = float(np.linalg.norm((actual - origin)[[0, 2]]) * 1000)
    require(
        tip_error < 1.8 and align < 1.65, "Socket alignment " + str((tip_error, align))
    )
    if s.args.fault == "blocked" and mode == "remove" and k == 2:
        raise ValueError("Spindle jam. Carriage inhibited.")
    torque = []

    def turn(j, n):
        if j % 4 and j != n:
            return
        u = smooth(j / n)
        if mode == "remove":
            rev = -TURNS * u
            m = 6 + 85 * np.exp(-u * 20)
            t.Set(v(origin - [0, PITCH * TURNS * u, 0]))
        elif mode == "run_down":
            rev = TURNS * u
            m = 5 + 15 * max(0, (u - 0.88) / 0.12)
            t.Set(v(origin - [0, PITCH * TURNS * (1 - u), 0]))
        else:
            # Dimensionless torque-angle simulator, not a calibrated transducer.
            rev = 0.067 * u
            m = 20 + 80 * u
        r.Set(orient(rot("y", rev * 2 * np.pi)))
        torque.append([round(s.step * DT, 5), round(float(rev), 4), round(float(m), 3)])
        info("Reverse" if mode == "remove" else "Forward", m)
        require(
            abs(a.tip()[1] - np.array(t.Get())[1] + 0.0025) < 0.002,
            "Spindle lost engagement",
        )

    if mode == "final":
        for i in range(1, 241):
            s.tick()
            turn(i, 240)
        require(99 < torque[-1][-1] < 101, "Outside torque window")
    else:
        s.move([start if mode == "remove" else seat], 1.32, turn)
    if k == 0:
        s.image(mode + "_socket")
    info("Retract", torque[-1][2])
    s.move([clear], 0.675, socket_follow if mode == "remove" else None)
    if mode == "remove":
        hide(t.GetAttr())
        s.stored.add(k)
    elif mode == "run_down":
        s.stored.remove(k)
    s.event(
        "socket",
        operation=mode,
        index=k + 1,
        measured_tcp_mm=(actual * 1000).tolist(),
        tip_error_mm=tip_error,
        radial_mm=align,
        torque_trace=torque,
    )
    s.errors.append(align)


def batch(s, fit, mode):
    s.pattern = s.scan_img.copy()
    s.newpass = True
    for k in STAR:
        if k == 0:
            s.view([-2.01, -1.91, 1.418], [-1.344, -0.971, 1.037])
        if k == 4:
            s.view([-2.69, -2.978, 1.622], [-1.126, -1.025, 1.046])
        if k == 3:
            s.view([-1.805, -1.654, 0.835], [-1.347, -0.953, 1.028])
        operate(s, fit, k, mode)
    s.move([s.arms[0].home], 2.05)
    s.thumb = ""


def cycle(s):
    s.errors = []
    s.stored = set()
    s.locked = True
    s.phase(
        1,
        "Wheel replacement",
        "Vehicle on locked lift. Prebalanced replacement in cradle B.",
        [
            ("Station", "Front left"),
            ("Lift", "Support locked"),
            ("Operator", "Area clear"),
        ],
    )
    s.wait(2.72)
    fit, tag = scan(s, "original")
    require(tag == "outgoing" and s.locked, "Wrong job")
    s.phase(
        2,
        "Find five fasteners",
        "Register the fastener circle from colour and optical depth.",
        [
            ("Service tag", "Red / outgoing"),
            ("Bolt circle", f"{fit['pcd']:.2f} mm"),
            ("Heads found", "5 / 5"),
        ],
    )
    s.view([-3.18, -3.05, 1.963], [-1.386, -0.942, 1.001])
    s.wait(2.54)
    s.phase(
        3,
        "Remove wheel nuts",
        "Back out in a cross pattern. The cradle supports the wheel.",
    )
    batch(s, fit, "remove")
    old, tag = scan(s, "released", True)
    require(tag == "outgoing" and len(s.stored) == 5, "Removal check")
    s.phase(
        4,
        "Withdraw the wheel",
        "Five empty seats verified. The robot is clear of the shuttle.",
        [("Empty seats", "5 / 5"), ("Magazine", "5 retained"), ("Slide", "Unlocked")],
    )
    s.view([-3.235, -2.877, 2.026], [-1.317, -1.09, 1.01])
    s.wait(1.1)
    center = np.array(old["center"]) + [0, 0.0805, 0]
    outside = center - [0, 0.528, 0]
    carriage(s, [outside, outside - [s.spacing, 0, 0]], 2.95)
    s.image("withdraw")
    s.phase(
        5,
        "Index replacement",
        "Swap cradles and align the replacement on the hub.",
        [("Unit A", "Removed"), ("Unit B", "Pre-indexed"), ("Motion", "Guided slide")],
    )
    s.view([-2.262, -3.748, 2.354], [-1.33, -1.02, 0.983])
    carriage(s, [outside + [s.spacing, 0, 0], outside], 3.05)
    s.image("index")
    s.view([-2.36, -2.23, 1.774], [-1.298, -0.918, 1.026])
    carriage(s, [outside + [s.spacing, 0, 0], center], 3.1)
    new, tag = scan(s, "replacement", True)
    residual = (
        np.linalg.norm(np.array(new["points"]) - np.array(old["points"]), axis=1).max()
        * 1000
    )
    require(
        tag == "replacement" and residual < 1.65,
        "Replacement mismatch " + str(residual),
    )
    s.event("seat_check", max_mm=float(residual))
    s.image("new_rim")
    s.wait(1.52)
    s.phase(
        6,
        "Start all five nuts",
        "Verify bore alignment before the low-torque cross pass.",
    )
    batch(s, new, "run_down")
    started, tag = scan(s, "snug")
    require(tag == "replacement" and not s.stored, "Missing hardware")
    s.phase(
        7,
        "Check final torque",
        "Apply a second star pass with a simulated torque-angle curve.",
    )
    batch(s, started, "final")
    final, tag = scan(s, "verified")
    require(tag == "replacement", "Wrong tag")
    delta = float(
        np.linalg.norm(np.subtract(final["points"], fit["points"]), axis=1).max() * 1000
    )
    require(delta < 1.75 and len(s.errors) == 15, "Final geometry rejected")
    s.stats.update(
        max_alignment_mm=max(s.errors),
        seat_delta_mm=float(residual),
        final_delta_mm=delta,
        pcd_mm=final["pcd"],
        operations=len(s.errors),
        release="Technician verification required",
    )
    s.phase(
        8,
        "Ready for inspection",
        "Vehicle stays on the lift for an independent torque check.",
        [
            ("Replacement", "Green tag"),
            ("Fasteners", "5 / 5"),
            ("Road release", "Not authorised"),
        ],
    )
    s.view([-3.67, -3.183, 2.043], [-1.072, -0.806, 1.027])
    s.image("complete")
    s.wait(2.4)
    s.wide()
    s.wait(2.25)
