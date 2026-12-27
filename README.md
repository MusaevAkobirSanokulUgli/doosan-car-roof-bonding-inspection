# Car Roof Bonding with Vision-Guided Repair

Two Doosan M1013 robots apply adhesive to a car body. A camera inspects the bead, finds a 132 mm gap, one robot repairs only that section, and the roof is installed after re-inspection passes.

[![Demo](media/demo.gif)](https://cdn.jsdelivr.net/gh/MusaevAkobirSanokulUgli/doosan-car-roof-bonding-inspection@main/videos/Cycle.mp4)

**[Watch the full video](https://cdn.jsdelivr.net/gh/MusaevAkobirSanokulUgli/doosan-car-roof-bonding-inspection@main/videos/Cycle.mp4)** · [Isaac Sim window with live sensor panels](https://cdn.jsdelivr.net/gh/MusaevAkobirSanokulUgli/doosan-car-roof-bonding-inspection@main/videos/IsaacSim_Vision.mp4)

![Isaac Sim](https://img.shields.io/badge/Isaac_Sim-4.5-76B900) ![Python](https://img.shields.io/badge/Python-3-3776AB) ![Validation](https://img.shields.io/badge/validation-simulation-555)

## The problem

An adhesive gap hidden under a roof panel becomes a leak or a structural defect. Inspection should trigger the repair automatically, and the line must not continue until the repair is proven.

## How it works

```mermaid
flowchart LR
    S0["Locate car body"] --> S1
    S1["Apply adhesive"] --> S2
    S2["RGB-D bead inspection"] --> S3
    S3["Targeted repair"] --> S4
    S4["Re-inspection"] --> S5
    S5["Roof installation"]
```

## Engineering highlights

- **Body registration.** Four markers are fitted with SVD to recover the body’s XY offset and rotation, and robot paths follow it.
- **Bead metrology.** Color, height and cross-section are checked at 708 stations per rail.
- **Closed-loop repair.** Only the gap is redone, with 12 mm overlap at each end.
- **Hard interlock.** Roof transfer needs coverage above 99.6%, no gaps and a median width of 8–23 mm. A forced fault correctly stopped the cycle.

## Results

| Metric | Result |
|---|---|
| Detected gap | 132 mm |
| Coverage on the affected rail | 90.5% → 100% |
| Final coverage, both rails | 100% |
| Roof seating error (physics) | 0.05 mm |
| Blocked-fault interlock test | stopped as expected |

Perception here is deliberately classical, calibrated computer vision. In a controlled station it gives direct millimeter measurements with no training data; no neural network is used.

All figures come from the logs in the `results` folder.

## Scope and limitations

One recorded cycle, plus a gap-free run and a forced-fault run. Adhesive is a geometric bead with no fluid or curing model. Camera pose comes from the scene, so a 5 mm camera-pose error shifts results by 5 mm without being rejected. No real robot or PLC was connected.

## Running it

**Offline checks (any laptop, no GPU or Isaac Sim)**

```bash
python3.12 -m venv .venv && source .venv/bin/activate
python -m pip install -r requirements-offline.txt
python -B code/verify.py        # recompute measurements from saved RGB-D
python -B code/sensitivity.py   # lighting, depth and camera-error study
```

**Full simulation** needs Ubuntu 22.04, an NVIDIA RTX GPU, Isaac Sim 4.5 standalone and FFmpeg. NumPy, SciPy, OpenCV (with `aruco`) and Pillow must be available in the Isaac Python environment. Developed on an RTX A6000.

```bash
export ISAAC_SIM_ROOT=/path/to/isaac-sim-standalone-4.5.0-linux-x86_64
bash RUN_DEMO.sh --record
bash RUN_DEMO.sh --fault blocked   # must stop with an error
```

## Repository guide

| Path | Contents |
|---|---|
| `code/bonding.py` | Process sequence, dispensing, repair, interlock |
| `code/perception.py` | Registration and bead inspection |
| `code/motion.py, code/geometry.py` | Inverse kinematics and tool paths |
| `code/verify.py` | Independent result check |
| `isaac_sim/` | Start and completed USD scenes |
| `results/` | RGB-D frames, events, sensitivity study |

## Related work

Shares its simulation engine with [doosan-vision-wheel-service](https://github.com/MusaevAkobirSanokulUgli/doosan-vision-wheel-service), which applies it to wheel replacement.

## Third-party components

Robot geometry comes from the official [Doosan Robotics repository](https://github.com/DoosanRobotics/doosan-robot2) under BSD-3-Clause (`isaac_sim/DOOSAN_LICENSE.txt`).

## Author

**Akobir Musaev**, Physical AI and robotics developer. [More projects on GitHub](https://github.com/MusaevAkobirSanokulUgli)
