# Scaled scenario: a half circle, waves of hostile drones

Six gimbal defenders hold a half circle 150 m north of the base, one every 30 degrees (`scenarios/scaled.yaml`), instead of three on a 90 degree arc. Hostile drones 7–12 attack in waves: 1–6 at once, from seeded random bearings anywhere on the half circle, straight at the base. Both setups fly it: `baseline` (blob detector, Confirmer, pure pursuit) and `yolo-bytetrack-mpc`.

It was the whole circle with twelve defenders at first, but twelve cameras and twelve YOLO detectors ran Gazebo at a tenth of real time. The code still flies the whole circle (`arc_deg: 360`, twelve defenders) for a computer that can.

What differs from the arc (`surveillance.yaml`), and nothing else does:

| | |
|---|---|
| Defenders | drones 1–6 (`gz_x500_gimbal_cam20`: the camera renders 20 images/s, what the detectors take, not 30), spawned on the ground right below their slots |
| Hostiles | drones 7–12, parked in the camp; a run starts only the first N |
| Facing | `face_outward`: each defender's nose and lost-target search point straight out from the base along its slot (on the arc: the threat heading) |
| Waves | hostile k sets off k × stagger seconds after the first (0: together); a hit hostile is removed and the others fly on |
| Scoring | every hostile is scored like the arc's single hostile (one line each in `intercept.jsonl`), plus `base_defended`: every hostile hit more than 100 m from the base |

The base station's rules are the arc's (one defender in reserve, sectors widen when one goes off).

## From the dev GUI

```bash
cd ~/Desktop/Hive
tmux new -s devgui 'python3 docker/dev_gui.py'      # open the URL it prints
```

1. **Container**: start it (leave **Gazebo window** off: faster, the results are the same) and wait for the Gazebo light.
2. **Scaled: half circle** card: pick **Hostiles** (1–6), **Stagger** (s) and **Setup**, then
   - **36 runs scaled: baseline** / **YOLO + ByteTrack + MPC**: 4 paths × 3 altitudes × 3 seeds, a wave each (many hours), or
   - **Run single**: one path and altitude, a fresh Gazebo world per run, RViz on drone 3.
   - Tick **--sim** first for a dry run in the fast simulation (seconds, no Gazebo).
3. **Operator UI (scaled)** shows the six defenders and the hostiles (the plain Operator UI button uses `surveillance.yaml`).

The run starts the drones it needs itself (6 defenders + N hostiles). Drones left from another scenario with other models (e.g. the whole circle's) need a fresh container.

## From a terminal

Start the container first (`docker/start-stellar.sh`, wait for `pxh>`), then in tmux:

```bash
cd ~/Desktop/Hive/ros2_ws/src/swarm_backend
scenarios/compare_paths.sh 3 --hostiles 4 --setup baseline            # the 36 waves
scenarios/compare_paths.sh 3 --hostiles 4                              # the same, YOLO + ByteTrack + MPC
scenarios/compare_paths.sh 1 --hostiles 4 --stagger 5 --paths straight --altitude-offsets 0
scenarios/baseline_eval.sh intercept --hostiles 4 --speeds 4 --seeds 0-2 --altitude-offsets 0
scenarios/compare_paths.sh 3 --hostiles 4 --sim                        # fast simulation
```

Results: `data/scaled_compare/<date-time>_<setup>_<N>hostiles/` (`compare.txt`, with a **Defended** column), or `data/scaled_eval[_<setup>]/` for `baseline_eval.sh`.

## Known limits

- With one defender in reserve, six hostiles can pull five of the six defenders off their slots at once.
- In the fast simulation, pure pursuit loses its targets (as on the arc): the baseline's numbers there say little. YOLO + ByteTrack + MPC in the fast simulation, 4 m/s, level, 10 seeds: 20/20 hits with 2 hostiles, 36/40 with 4 (base defended in 6/10 waves).
