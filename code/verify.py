"""Offline acceptance tests. Use a separate CPython environment, never install into Kit."""

import sys, json, hashlib, subprocess, zipfile
from pathlib import Path
import numpy as np
from pxr import Usd, UsdGeom, UsdPhysics
from perception import markers, inspect_beads, lug_scan, finish_tag

ROOT = Path(__file__).resolve().parents[1]
R = Path(sys.argv[1]).resolve() if len(sys.argv) > 1 else ROOT


def need(condition, reason):
    if not condition:
        raise ValueError(reason)


def negative(fn):
    try:
        fn()
    except ValueError:
        return
    raise ValueError("Invalid observation was accepted")


def frame(key):
    with np.load(R / "results" / (key + ".npz"), allow_pickle=False) as a:
        return [a[k] for k in ("rgb", "d", "K", "eye", "C")]


def checks():
    log = json.loads((R / "results/events.json").read_text())
    last = log[-1]
    need(last["event"] == "COMPLETE", "Incomplete cycle")
    need(all(a["t"] <= b["t"] for a, b in zip(log, log[1:])), "Time reversed")
    wheel = "operations" in last
    if wheel:
        for i, key in enumerate(
            ["original", "released", "replacement", "snug", "verified"]
        ):
            f = frame(key)
            fit, _ = lug_scan(*f, holes=i in (1, 2))
            need(abs(fit["pcd"] - 114.3) < 1, "Pattern diameter")
            need(
                finish_tag(f[0]) == ("outgoing" if i < 2 else "replacement"),
                "Wrong job",
            )
            logged = next(x["fit"] for x in log if x["event"] == key)
            need(
                np.allclose(fit["points"], logged["points"], atol=0.00005, rtol=0),
                "Sensor replay",
            )
            if key == "verified":
                x, y = np.rint(fit["uv"][0]).astype(int)
                f[0][y - 20 : y + 21, x - 20 : x + 21] = 0
                negative(lambda: lug_scan(*f))
                negative(lambda: finish_tag(np.zeros_like(f[0])))
        ops = [x for x in log if x["event"] == "socket"]
        need(
            [(x["operation"], x["index"]) for x in ops]
            == [
                (mode, k)
                for mode in ("remove", "run_down", "final")
                for k in (1, 3, 5, 2, 4)
            ],
            "Star sequence",
        )
        need(
            all(
                x["tip_error_mm"] < 1.8
                and x["radial_mm"] < 1.65
                and len(x["torque_trace"]) >= 60
                for x in ops
            ),
            "Spindle",
        )
        need(
            all(abs(x["torque_trace"][-1][-1] - 100) < 1 for x in ops[-5:]),
            "Model end point",
        )
        need(
            last["seat_delta_mm"] < 1.65
            and last["final_delta_mm"] < 1.75
            and "required" in last["release"],
            "Handover",
        )
    else:
        f = frame("datums")
        fit, _ = markers(*f)
        negative(lambda: markers(f[0], np.zeros_like(f[1]), *f[2:]))
        for key in ["before", "after"]:
            rails, _ = inspect_beads(fit, *frame(key))
            expected = next(x["rails"] for x in log if x["event"] == key)
            for a, b in zip(rails, expected):
                need(
                    a["gaps"] == b["gaps"]
                    and abs(a["coverage_pct"] - b["coverage_pct"]) < 0.001,
                    "Bead replay",
                )
                if key == "after":
                    need(not a["gaps"] and a["coverage_pct"] > 99.6, "Still open")
        f = frame("after")
        f[0][:, 615:665] = 0
        need(
            all(a["gaps"] for a in inspect_beads(fit, *f)[0]),
            "Artificial gap not detected",
        )
        top, _ = markers(*frame("installed"), roof=True)
        need(
            np.linalg.norm(np.subtract(fit["xy"], top["xy"])) < 0.003
            and last["physical_seating_mm"] < 3,
            "Panel seat",
        )
    print("PASS   RGB-D replay, rejection tests and operation log")
    for key in ("start", "completed"):
        stage = Usd.Stage.Open(str(R / "isaac_sim" / (key + ".usdc")))
        need(
            stage and stage.GetPrimAtPath("/World/Measure").IsA(UsdGeom.Camera),
            "Missing camera",
        )
        prims = list(stage.Traverse())
        joints = sum(p.IsA(UsdPhysics.RevoluteJoint) for p in prims)
        need(joints == (6 if wheel else 12), "Wrong robot joint count")
        need(len(stage.GetRootLayer().GetExternalReferences()) == 0, "External layer")
        if key == "completed":
            path = "/World/SpareWheel" if wheel else "/World/Roof"
            obj = UsdGeom.Xformable(stage.GetPrimAtPath(path))
            xyz = np.array(
                obj.ComputeLocalToWorldTransform(
                    Usd.TimeCode.Default()
                ).ExtractTranslation()
            )
            goal = (
                np.array([-1.34, -0.824, 1.035])
                if wheel
                else np.array([*fit["xy"], 1.844])
            )
            need(
                np.linalg.norm(xyz - goal) < (0.018 if wheel else 0.005),
                "Unexpected final USD pose " + str(xyz),
            )
        print("PASS  ", key, len(prims), "prims,", joints, "robot joints")
    manifest = R / "MANIFEST.json"
    if manifest.is_file():
        for item in json.loads(manifest.read_text())["files"]:
            p = R / item["path"]
            need(
                p.stat().st_size == item["bytes"]
                and hashlib.sha256(p.read_bytes()).hexdigest() == item["sha256"],
                item["path"],
            )
        print("PASS   manifest SHA-256")


if __name__ == "__main__":
    checks()
