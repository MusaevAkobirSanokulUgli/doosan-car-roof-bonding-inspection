#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"
export OPENBLAS_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1 PYTHONUNBUFFERED=1
sim=${ISAAC_SIM_ROOT:-"$HOME/Downloads/isaac-sim-standalone-4.5.0-linux-x86_64"}
if [[ ! -x "$sim/python.sh" ]]; then
  echo 'Set ISAAC_SIM_ROOT to your standalone Isaac Sim 4.5 directory.' >&2
  exit 2
fi
expect=isaac_sim/completed.usdc
for arg in "$@"; do
  case "$arg" in
    --out*|--cell*) echo 'The project selects its own output and cell.' >&2; exit 2 ;;
    --probe) expect=results/probe.npz ;;
    --screen) : "${DISPLAY:?A working X11 display is required}"; command -v xprop xwininfo ffmpeg >/dev/null ;;
    --record) command -v ffmpeg >/dev/null ;;
  esac
done
mkdir -p runs
run=$(mktemp -d "$PWD/runs/roof_XXXXXXXX")
echo "Output $run"
"$sim/python.sh" code/main.py --cell roof --seed 24 --out "$run" "$@" 2>&1 | tee "$run/kit.log"
if grep -q 'RUN FAILED' "$run/kit.log" || [[ ! -s "$run/$expect" ]]; then
  echo "Cycle halted. Inspect $run/kit.log" >&2
  exit 1
fi
echo "Saved $run"
