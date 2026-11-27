#!/usr/bin/env bash
# Sensitivity of the servo-claw results to the estimated claw parameters (result.md section 20).
# One small_lift session per variant at the tuned jaw commands (A -0.16, B 0.00 rad); only the
# PX4-tree copy of the Armbot model is changed, the repo SDF stays as is, and the stock model is
# synced back at the end (also on Ctrl-C). Each session gets sensitivity.json naming its variant.
#
# usage: ./claw_sensitivity.sh [batteries_per_session=4] [first_seed=301] [variant ...]
#   variant = name:torque_Nm:stiffness_Nm_per_rad; default: the four +-30 % cases below
#   UTIL_DIR (env): the utility/ dir of the checkout whose sim stack and sim_data to use
#   (default: this script's own directory)
set -uo pipefail
UTIL_DIR=${UTIL_DIR:-$(cd "$(dirname "$0")" && pwd)}
cd "$UTIL_DIR"
source ./common.sh
bat=${1:-4}; seed=${2:-301}
[ $# -ge 2 ] && shift 2 || shift $#
variants=("$@")
[ ${#variants[@]} -gt 0 ] || variants=(torque_lo:0.105:0.6 torque_hi:0.195:0.6 stiff_lo:0.15:0.42 stiff_hi:0.15:0.78)
MIN_FREE_GB=2                      # one 40-trial session writes about 0.5 GB
SRC_SDF="$(cd ../.. && pwd)/px4/Tools/simulation/gz/models/Armbot/model.sdf"
DST_SDF="$PX4_DIR/Tools/simulation/gz/models/Armbot/model.sdf"

restore() { ./stop_all.sh >/dev/null 2>&1; ./sync_models.sh >/dev/null && echo "[sens] stock Armbot model restored"; }
trap 'restore; exit 130' INT TERM

for v in "${variants[@]}"; do
  IFS=: read -r name torque stiff <<<"$v"
  free=$(df --output=avail -BG ../sim_data | tail -1 | tr -dc 0-9)
  if [ "$free" -lt "$MIN_FREE_GB" ]; then
    echo "[sens] STOP before $name: only ${free} GB free (need ${MIN_FREE_GB} GB)"; break
  fi
  echo "[sens] === $name: torque $torque N m, stiffness $stiff N m/rad, $bat batteries, seed $seed ==="
  ./stop_all.sh >/dev/null 2>&1; sleep 5
  ./sync_models.sh >/dev/null
  # jaw joints only: their effort limit and controller p_gain / cmd_max / cmd_min (0.15 / 0.6 in stock)
  python3 - "$SRC_SDF" "$DST_SDF" "$torque" "$stiff" <<'EOF'
import sys
src, dst, tq, kp = sys.argv[1:]
s = open(src).read()
n0 = s.count('<effort>0.15</effort>') + s.count('<cmd_max>0.15</cmd_max>') + s.count('<p_gain>0.6</p_gain>')
assert n0 == 6, f'expected 6 jaw parameters in the stock SDF, found {n0}'
s = s.replace('<effort>0.15</effort>', f'<effort>{tq}</effort>')
s = s.replace('<cmd_max>0.15</cmd_max>', f'<cmd_max>{tq}</cmd_max>').replace('<cmd_min>-0.15</cmd_min>', f'<cmd_min>-{tq}</cmd_min>')
s = s.replace('<p_gain>0.6</p_gain>', f'<p_gain>{kp}</p_gain>')
open(dst, 'w').write(s)
EOF
  [ $? -eq 0 ] || { echo "[sens] ABORT: SDF patch failed"; restore; exit 1; }
  before=$(ls -d ../sim_data/*_protocol 2>/dev/null | sort | tail -1)
  ./launch_sim.sh --headless >/dev/null 2>&1 || { echo "[sens] ABORT: sim launch failed"; restore; exit 1; }
  ./experiment.sh protocol --variant small_lift --batteries "$bat" --seed "$seed" || echo "[sens] session exited with an error"
  after=$(ls -d ../sim_data/*_protocol 2>/dev/null | sort | tail -1)
  if [ -n "$after" ] && [ "$after" != "$before" ]; then
    printf '{"variant": "%s", "jaw_torque_limit_nm": %s, "jaw_p_gain_nm_per_rad": %s, "seed": %s, "stock": {"torque": 0.15, "p_gain": 0.6}}\n' \
      "$name" "$torque" "$stiff" "$seed" > "$after/sensitivity.json"
    echo "[sens] $name -> $after"
  fi
  seed=$((seed+1))
done
restore
echo "[sens] done"
