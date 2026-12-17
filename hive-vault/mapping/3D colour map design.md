# 3D colour map in the operator UI: design

Status: written 3 Dec 2026, approved 3 Dec 2026, with a sweep at every 3rd stop. Built 3 Dec 2026, not flown and not committed.
Builds on [[3D map in the UI plan]] (the first brainstorm; where they differ, this one counts).

## Why

The operator does not know the area beforehand. The map starts plain grey. While the drone
explores, coloured 3D cubes appear on top of it, so the operator sees the terrain as it is found.

## Goals

- The map starts with grey ground and a grid: no aerial photo, in any tab.
- Cubes appear live, about once a second, on the same map the operator draws areas on.
- A tilt button switches between the top view (draw, send) and 3D (rotate, zoom).
- Each cube has one colour from the gimbal camera. Cubes the camera has not seen are coloured by
  height, muted, so the two cannot be mistaken for each other.

## Not now

- YOLO and markers for fallen drones. Photos on cube faces. Several mapping drones.
- Drawing areas while tilted.

## What would make it a failure

- Mapping or DAEP gets worse: the lidar map and the planner's inputs must not change.
- Colours on the wrong cubes (ground colour on leaves). No colour is better than a wrong one.
- The UI gets slow, or today's drawing tools break.

## Constraints

- Gimbal camera: 1280 x 720, 60 deg wide and about 36 deg high, 10 images/s. Lidar: 5 scans/s.
- Gimbal: PX4 allows pitch -135..45 deg and any yaw. How long a turn takes is NOT measured.
- The browser may have no internet: three.js is stored in the repo and served by the UI itself.
- Measured: 100 000 cubes in a 70 x 70 m map at 30 % coverage.

## Approaches

| Part | Chosen | Also considered |
|---|---|---|
| Where 3D appears | Same map with a tilt button | Separate 3D tab: easier, but not on top of the map. All-3D map: most work, risks today's tools |
| How cubes get colour | Look up each lidar point in a photo from the same moment | Project photos on cubes: more cubes per photo, but gaps give wrong colours. After landing: nothing live |
| Where the camera looks | Full sweep at every 3rd stop (operator's choice) | Down only: misses most tree cubes. One direction per stop: faster |

"For now" was said about how cubes get colour, so keep that part easy to replace.

## Design

1. **Sweep** (`daep_bridge.py`, after the settle time). 6 directions 60 deg apart at 40 deg down,
   then straight down: 7 looks. The bridge waits for the gimbal to arrive (its reported angles),
   at most 2 s a look, then 0.4 s for a scan and a photo. If it does not arrive it goes on to the
   next look. A setting `sweep_every` (default 3) sweeps at every Nth stop, the first one included.
   Only when the sensor sees all around; other drones are unchanged.
2. **Colour node** (`explore/map_colors.py`, started by the launch file). Reads the lidar cloud,
   the photo, `camera_info` and both poses. For each scan:
   - takes the photo nearest in time, at most 60 ms away; otherwise skips the scan;
   - uses only moments when the drone is steady (`Steadiness` in `mapping.py`) and the gimbal
     turns slowly;
   - turns points into photo pixels, and keeps per pixel block only the nearest point;
   - adds the colour to a running average of that point's 0.25 m cube.
3. **Which cubes exist** comes only from `octomap_server`. The colour node reads its compact map
   about once a second, and keeps the cubes with an open side.
4. **To the UI.** The colour node publishes new, changed and removed cubes with a version number.
   The UI server keeps the whole set and serves `/api/cubes?after=VERSION` as binary: 3 x int16
   position, 3 bytes colour, 1 byte flags. The page asks once a second. A new run clears the set.
5. **The page.** A three.js canvas under today's 2D canvas, with the cubes as one `InstancedMesh`. The top view
   uses the 2D canvas's own pan and zoom, so cubes and drawings line up. Tilted: drag rotates,
   wheel zooms; the drones and the area outline are drawn in 3D; the drawing tools are off.
6. **Saved** next to `map.bt` as `map_colors.npz`.

## Calls made by the writer (please check)

- The photo is hidden by default in every tab. `operator_ui --show-photo` brings it back.
- Height colour is muted blue to yellow; camera colours are as photographed.
- The gimbal looks straight down between sweeps.

## Cost of the full sweep

Measured: a round takes about 3.8 s (3.4 flying and settling, 0.4 planning), and stops are 2 m apart.
Estimate: 7 looks at 1 to 1.5 s take 7 to 10 s, so at every 3rd stop about 2 to 3 s a round on average.
At every stop mapping would take about 3 times as long, for nearly the same colours: the lidar sees 24 m.

## Order

1. Check first: gimbal turn time and arrival, camera pose in TF, photo/scan timing, a compact map
   topic. If turning the gimbal fails, start with straight down.
2. Colour node with tests. Done when: ground, road and tents get the right colours in a flight.
3. Sweep in the bridge, with tests.
4. Grey map and cubes in the top view.
5. Tilt and 3D. Done when: 200 000 cubes run at 30 frames/s on a lab computer.
6. Saving the colours.

## Tests

Unit: pixel lookup, nearest point per block, averaging, photo pairing, cube changes, binary format,
sweep steps and timeouts, the UI without a photo. The flights are done by the operator.

## Measured (3 Dec 2026, drone parked, page in a headless browser)

- Photos and lidar scans have the same time stamp: 27 of 27 scans had a photo, gap 0.000 s.
- `camera_link` is in Gazebo's poses; the camera looks along its -x.
- Colour node on live data: 60 scans used, 1 skipped.
- Page: 20 frames/s with 100 cubes and with 200 000, so the headless browser was the limit.
- NOT measured: gimbal turn time, colours in flight, frame rate in a normal browser.

## Changed while building

- The colour node reads Gazebo directly, and the cubes from `octomap_point_cloud_centers`.
- A crash of the colour node does not bring the drone home.
