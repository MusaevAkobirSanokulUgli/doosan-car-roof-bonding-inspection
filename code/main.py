"""Launch via Isaac Sim 4.5 python.sh."""

import argparse, sys, os
from pathlib import Path

parser = argparse.ArgumentParser()
parser.add_argument("--cell", choices=["roof", "wheel"], required=True)
parser.add_argument("--out", type=Path, required=True)
parser.add_argument("--seed", type=int, default=24)
parser.add_argument("--probe", action="store_true")
parser.add_argument("--screen", action="store_true")
parser.add_argument("--record", action="store_true")
parser.add_argument("--fault", choices=["normal", "blocked", "clean"], default="normal")
args = parser.parse_args()
if args.out.exists() and any(args.out.iterdir()):
    parser.error("Choose an empty output directory")
if args.cell == "wheel" and args.fault == "clean":
    parser.error("The clean valve option applies only to the roof cell")
sys.argv = sys.argv[:1]
from isaacsim import SimulationApp

app = SimulationApp(
    {
        "headless": not args.screen,
        "hide_ui": not args.screen,
        "window_width": 1560,
        "window_height": 930,
        "anti_aliasing": 0,
        "extra_args": ["--/app/asyncRendering=false"],
    }
)
import traceback

try:
    from engine import Cell

    cell = Cell(args)
    try:
        cell.run()
    finally:
        cell.close()
except Exception:
    traceback.print_exc()
    print("RUN FAILED", flush=True)
    raise
finally:
    app.close()
