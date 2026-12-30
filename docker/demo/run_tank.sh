#!/usr/bin/env bash
# Both tank runs of the authors' single-disk bag (confidences as released, and uniform), then every criterion.
set -euo pipefail
run_real.sh tank_disks single_disk_example.bag gpc tank_gpc
run_real.sh tank_disks single_disk_example.bag gp tank_gp
python3 -u "$DEMO/check_tank.py" "$OUT/tank_gpc" "$OUT/tank_gp"
