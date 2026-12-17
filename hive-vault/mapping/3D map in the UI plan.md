# 3D map in the UI: plan

Status: draft from a brainstorm on 3 Dec 2026. Nothing is built or measured yet.
Related: [[3D mapping plan]]

## Goal

The operator UI shows the 3D map growing while the drone flies. Each cube has the colour the camera saw there.

## How it works today

- The depth camera measures distances. `octomap_server` turns them into cubes, and DAEP uses the cubes to decide where to fly.
- Cubes are **0.1 m (10 cm)** (`mapping.py`, `DEFAULT_RESOLUTION`).
- The map stores only occupied, free or unknown. It has no colour.
- The UI can show a flat picture of the map from above (`scanmap`). It has no 3D view.

## Does cube size affect mapping time?

Yes for computing. How much it changes the total flight time is unknown until measured.

| Cube | Cubes to cover 100 m² of flat surface | Steps along an 18 m ray |
|---|---|---|
| 0.05 m | 40 000 | 360 |
| **0.10 m (now)** | **10 000** | **180** |
| 0.20 m | 2 500 | 90 |
| 0.50 m | 400 | 36 |

- Going from 0.1 to 0.2 m halves the steps per ray, and needs 1/4 of the surface cubes and 1/8 of the cells in the same volume.
- DAEP's collision checks loop over every cell in a volume, so they should benefit most.
- Flying, turning and slow simulation take time that cube size does not change.
- We use every 4th camera pixel each way. At 18 m those points are about 17 cm apart on a surface facing the camera, so 10 cm cubes can leave gaps. At 8 m they are 7 cm apart.
- DAEP treats the drone as a ball of radius 0.4 m. Do not go above 0.2 m without checking flight safety.

Changing the size takes three settings together: `--resolution` in `mapping.py` (the launch file does not pass it yet), and `resolution` and `raycast/dr` in DAEP's `px4_exploration.yaml`.

## Ways to add the picture

| Option | Result | Cost |
|---|---|---|
| **A. One colour per cube (do first)** | Coloured blocks, like Minecraft | Small |
| B. A small picture on each cube face | Sharper, can look patchy between photos | Large |
| C. Photos on a smooth surface | Most realistic, no longer cubes | Largest |

Choose A. Try B only if A is not clear enough.

## Design for A

1. **New colour node.** For each camera frame, find the cube each point hits and blend the point's colour into that cube's average. It keeps its own colour table.
2. **The mapper stays in charge of which cubes exist.** A colour is shown only for an occupied cube. DAEP and its map do not change.
3. **The UI server** sends new and changed cubes, and the removed ones, since the browser's last request. It sends all of them after a restart.
4. **The browser** draws only cubes with an exposed side, using WebGL. Any library is stored in the repo, so it works without internet.

Cubes with no colour yet are coloured by height.

## Steps

1. **Check colour and measure size.**
   - Does `/depth_camera/points` carry real colours? `FreeRays` keeps only x, y, z, so read the original cloud.
   - If not, project each point into the normal camera image, using both cameras' positions and calibration. Use the depth image to avoid colouring things hidden behind others.
   - Fly the same area at 0.1 m and 0.2 m, 3 times each. Record total time, coverage, simulation speed, planning time, CPU and cube count. Compare in simulation time.
   - Done when: we have a colour source and a chosen size.
2. **Make cube size one setting**, passed to the mapper and DAEP. Test that they match.
3. **Colour node**, with tests for point-to-cube, averaging, and moving-camera timing. Done when: the ground, trees and tents have the right colours in the right places.
4. **Data to the UI**, with tests for added, changed and removed cubes.
5. **3D tab in the UI**: rotate, zoom, colour/height switch, drone position. Done when: 200 000 visible cubes run at 30 frames per second on a lab computer.
6. **Save and reload** the colours next to `data/map.bt`, which cannot store them. Flight test in `hive_base`.

## Risks

- **Late pose:** if the photo and drone position are from different moments, colours smear. Match by timestamp.
- **Drone or other moving objects** can colour cubes wrongly. Averaging helps.
- **Large maps:** limit how many cubes are sent per update.
- **Several depth drones** share the topic `/depth_camera`. Version 1 supports one mapping drone.

## Decisions needed

1. Is one colour per cube enough for version 1? Proposed: yes.
2. Live, or only after the flight? Proposed: live, updated about once per second.
3. Cube size? Proposed: keep 0.1 m until step 1 is measured, then use 0.2 m if it is clearly faster and looks good enough.
