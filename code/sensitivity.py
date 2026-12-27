"""Deterministic bench perturbations of recorded images. No physics or hardware commands."""

from pathlib import Path
import numpy as np, json
from perception import markers, lug_scan, finish_tag, inspect_beads

r = Path(__file__).resolve().parents[1] / "results"
wheel = (r / "original.npz").exists()


def frame(key):
    with np.load(r / (key + ".npz")) as data:
        return [data[k] for k in ("rgb", "d", "K", "eye", "C")]


def measure(gain, bias, shift, noise):
    rng = np.random.default_rng(100)

    def sample(key):
        rgb, d, k, eye, c = frame(key)
        if gain != 1:
            rgb = np.clip(rgb.astype("f") * gain, 0, 255).astype("uint8")
        if noise:
            d = d + rng.normal(0, noise / 1000, d.shape).astype("f")
        return rgb, d + bias / 1000, k, eye + np.array([shift / 1000, 0, 0]), c

    if wheel:
        old = sample("original")
        new = sample("replacement")
        if (finish_tag(old[0]), finish_tag(new[0])) != ("outgoing", "replacement"):
            raise ValueError("Tag")
        lug_scan(*new, holes=True)
        return np.array(lug_scan(*old)[0]["center"])
    m = markers(*sample("datums"))[0]
    rows = inspect_beads(m, *sample("after"))[0]
    if any(
        x["gaps"] or x["coverage_pct"] <= 99.6 or not 8 < x["median_width_mm"] < 23
        for x in rows
    ):
        raise ValueError("Coverage")
    return np.array(m["xy"])


def study():
    ref = measure(1.0, 0.0, 0.0, 0.0)
    results = []
    for gain, bias, shift, noise in [
        (1, 0, 0, 0),
        (0.7, 0, 0, 0),
        (1.25, 0, 0, 0),
        (1, 0, 0, 0.25),
        (1, 0, 0, 1),
        (1, 2, 0, 0),
        (1, 5, 0, 0),
        (1, 0, 5, 0),
        (1, 0, 35, 0),
    ]:
        row = dict(
            rgb_gain=gain,
            depth_bias_mm=bias,
            camera_x_error_mm=shift,
            depth_noise_sigma_mm=noise,
        )
        try:
            center = measure(gain, bias, shift, noise)
            row.update(
                vision_accepted=True,
                center_shift_mm=round(float(np.linalg.norm(center - ref) * 1000), 3),
            )
        except ValueError as exc:
            row.update(vision_accepted=False, reason=str(exc).split(" got ")[0])
        results.append(row)
    return results


if __name__ == "__main__":
    print(json.dumps(study(), indent=2))
