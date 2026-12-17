#!/usr/bin/env bash
# Mapping guard in one command: drone 0 maps an area with the lidar, four defenders guard its
# outline, one hostile flies straight in (swarm_backend/scenarios/mapping_guard.py). Starts
# the defenders and the hostile if they are not running, and explorenode (its log: the run
# folder's logs/explore.log under record.sh, else /tmp/explorenode_mapping_guard.log on the
# host), which it stops again at the end.
#
# By default you drive it from the operator UI (./mount-backend.sh ui, same SWARM_CONFIG,
# http://localhost:8090): Map area tab, draw the area, Send (drone 0 maps it), then Defend
# (the defenders take off and spread evenly on its outline; once they are there the hostile
# flies in). --area config maps and guards the config's circle with no clicks.
#
# Start the sim with the lidar drone as drone 0 first:
#   docker/start-stellar.sh -m gz_x500_lidar_360            (from the repo root)
# then:
#   scenarios/mapping_guard.sh                              wait for Send and Defend in the UI
#   scenarios/mapping_guard.sh --bearing 45 --speed 6       mapping_guard.py's own arguments
#   scenarios/mapping_guard.sh --no-wait                    land once the hostile run is over
#   recording/record.sh --screen --model gz_x500_lidar_360 scenarios/mapping_guard.sh
#                                                           record it (the UI in kiosk mode)
#
# SWARM_CONFIG defaults to scenarios/mapping_guard.yaml. Ctrl-C lands the defenders.
set -e

case "${1:-}" in
  -h|--help) grep '^#' "$0" | tail -n +2 | sed 's/^# \{0,1\}//'; exit 0 ;;
esac

export SWARM_CONFIG="${SWARM_CONFIG:-/workspace/ros2_ws/src/swarm_backend/scenarios/mapping_guard.yaml}"
source "$(dirname "${BASH_SOURCE[0]}")/lib.sh"

require_simulation
refuse_if_busy
"$BACKEND" spawn
IFS='|' read -r _ IDS CAMERAS <<< "$(needed_drones)"
wait_for_drones "$IDS" "$CAMERAS"

EXPLORE_PID=""
if docker exec "$CONTAINER" pgrep -f 'swarm_backend\.explore\.explore_node' >/dev/null; then
  echo "explorenode already runs: using it."
else
  # record.sh gives its run folder (RECORD_DIR): the log goes with the run's other logs.
  LOG="${RECORD_DIR:+$RECORD_DIR/logs/explore.log}"
  LOG="${LOG:-/tmp/explorenode_mapping_guard.log}"
  echo "Starting explorenode (log: $LOG)"
  # Not `mount-backend.sh explorenode`: its docker exec -it needs a terminal.
  run_in_container python3 -m swarm_backend.explore.explore_node > "$LOG" 2>&1 < /dev/null &
  EXPLORE_PID=$!
  for _ in $(seq 90); do
    grep -q 'Waiting for areas' "$LOG" 2>/dev/null && break
    kill -0 "$EXPLORE_PID" 2>/dev/null || { echo "explorenode stopped:"; tail -n 20 "$LOG"; exit 1; }
    sleep 2
  done
  grep -q 'Waiting for areas' "$LOG" || { echo "explorenode not ready after 180 s:"; tail -n 20 "$LOG"; exit 1; }
fi

stop_explore() {
  [ -n "$EXPLORE_PID" ] || return 0
  # Ctrl-C to explorenode in the container: it flies drone 0 back and lands it.
  docker exec "$CONTAINER" pkill -INT -f 'swarm_backend\.explore\.explore_node' 2>/dev/null || true
  for _ in $(seq 30); do kill -0 "$EXPLORE_PID" 2>/dev/null || break; sleep 1; done
  kill "$EXPLORE_PID" 2>/dev/null || true
}
trap stop_explore EXIT

set +e
run_in_container python3 -m swarm_backend.scenarios mapping_guard --config "$SWARM_CONFIG" "$@"
