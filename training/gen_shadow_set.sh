#!/usr/bin/env bash
# Generate the shadow training set with `mount-backend.sh gendata` into /scratch/$USER/hive_shadow/gen.
# Needs the sim container with the shadow world running (headless is fine):
#   HIVE_AMBIENT="0.35 0.37 0.40" python3 worlds/generate_hive_base.py     # world with shadows
#   docker/start-stellar.sh --headless --no-drone -w hive_base               # in tmux
# Run it in tmux too (docker exec -it needs a terminal):
#   tmux new -d -s gen 'training/gen_shadow_set.sh > /scratch/$USER/hive_shadow/gen.log 2>&1'
# Resumable: a finished run (DONE file) is skipped, an unfinished one goes on where it stopped,
# and a crashed run is retried up to 30 times. Split by run: s01..s08 train, v01 v02 val,
# t01 t02 test. The test runs keep to a sector of sun azimuths (150-210 degrees) the other
# runs never use, and to different elevations.
# Usage: training/gen_shadow_set.sh [COUNT_TRAIN=500] [COUNT_EVAL=300]
set -u
OUT="${OUT:-/scratch/$USER/hive_shadow/gen}"
TRAIN="${1:-500}"
EVAL="${2:-300}"
cd "$(dirname "$0")/../ros2_ws/src/swarm_backend"
SKIP="--sun-az-skip 150 210"
run() {  # NAME COUNT SEED [extra args]
  local name="$1" count="$2" seed="$3"; shift 3
  for attempt in $(seq 1 30); do
    ./mount-backend.sh gendata --run "$name" --count "$count" --seed "$seed" --out "$OUT" --resume "$@" \
      && [ -e "$OUT/$name/DONE" ] && return 0
    echo "run $name failed (attempt $attempt), retrying"; sleep 20
  done
  echo "run $name could not be finished"; return 1
}
for i in 1 2 3 4 5 6 7 8; do run "s0$i" "$TRAIN" "$((100 + i))" $SKIP; done
for i in 1 2; do run "v0$i" "$EVAL" "$((200 + i))" $SKIP; done
run t01 "$EVAL" 301 --sun-az 150 210 --sun-elev 10 40
run t02 "$EVAL" 302 --sun-az 150 210 --sun-elev 40 75
./mount-backend.sh gendata --yaml --out "$OUT" --val v01 v02 --test t01 t02
echo "all runs done"
