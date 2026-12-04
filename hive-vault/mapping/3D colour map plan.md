# 3D colour map Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** The operator UI starts plain grey and shows camera-coloured 3D cubes live while the lidar drone explores.

**Architecture:** A new node pairs each lidar scan with a photo, averages a colour per 0.25 m cube, and publishes changed cubes. The UI server keeps the set and serves it as binary; the page draws it with three.js under today's 2D canvas. The bridge sweeps the gimbal at every 3rd stop. Octomap and DAEP are not touched.

**Tech Stack:** Python 3.12, numpy 1.21 API, rclpy (Jazzy), three.js (stored in the repo), pytest. No new Python dependencies.

**Spec:** `hive-vault/mapping/3D colour map design.md`

## Global Constraints

- Paths below are relative to `ros2_ws/src/swarm_backend/`. Run tests there: `python3 -m pytest -q tests/test_*.py`.
- World frame is ENU (x east, y north, z up) everywhere except `ui/model.py` and the page's `toPx`, which use (north, east).
- Cube size 0.25 m (`mapping.DEFAULT_RESOLUTION`). A cube's key is `floor(point / 0.25)` as three int16.
- Photo and scan at most 60 ms apart. Sweep: 6 directions 60 deg apart at pitch -40, then pitch -90; at most 2 s waiting per look, then 0.4 s; `sweep_every` default 3, first stop included.
- Only for drones where `sees_all_around(model)` is true. Nothing from the internet at run time: three.js is one pinned version in `ui/static/vendor/`, with its licence, downloaded once.
- The operator runs the flights and restarts; agents run unit tests and read-only checks. Disk is nearly full (17 GB): no large files.
- Commits: only when the operator asks. Each "Commit" step means: list the files and stop for their OK.

## Review Focus

1. The page is opened or reloaded in the middle of a run: it gets all cubes, not only new ones (Task 5).
2. A new run starts: the last run's cubes and colours are gone, also in an open page (Tasks 3, 5).
3. A cube is removed by the mapper and comes back: it returns with its colour (Task 3).
4. No camera, or photos stop: cubes still appear, coloured by height (Task 3).
5. The browser has no WebGL 2: the 2D map works as today and the tilt button is hidden (Task 7).

## Files

| File | Job |
|---|---|
| `swarm_backend/explore/cube_colors.py` (new) | Maths without ROS: pixels, averages, cube changes, binary format |
| `swarm_backend/explore/map_colors.py` (new) | The ROS node around it |
| `swarm_backend/explore/goal_follower.py` | `GimbalSweep` |
| `swarm_backend/explore/daep_bridge.py`, `launch/daep_exploration.launch.py` | Use the sweep, start the node |
| `swarm_backend/ui/cubes.py` (new) | The server's copy of the cubes |
| `swarm_backend/nodes/operator_ui.py`, `ui/model.py` | `/api/cubes`, `--show-photo` |
| `swarm_backend/ui/static/cubes3d.js` (new), `index.html` | Drawing |
| `swarm_backend/ui/static/vendor/` (new) | three.js, OrbitControls, licence, `README.md` with version and SHA-256 |

---

### Task 1: Check the assumptions (no product code)

Needs the operator's running simulation with the lidar drone in the air.

- [ ] **Step 1:** Write `gimbal_check.py` in the scratch folder: a ROS node that only listens to `gimbal_device_attitude_status`. The operator flies; then, with their OK, it sends 60 deg yaw steps at pitch -40 with `aim_gimbal` and records how long until the reported angles are within 3 deg.
- [ ] **Step 2:** Record photo, scan and `camera_info` stamps for 20 s: rates, and how many scans have a photo within 60 ms. Pass: at least 80 %.
- [ ] **Step 3:** Check that `camera_link` in `/world/hive_base/dynamic_pose/info` moves with the gimbal, and read the camera sensor's `<pose>` in `gimbal_search`. Record the rotation from `camera_link` to the viewing direction.
- [ ] **Step 4:** Time reading one `/mapping/occupied_cells_vis_array` message in Python. Pass: under 0.5 s at 100 000 cubes.
- [ ] **Step 5:** Write the four results in the design under "Measured". Stop and tell the operator if one fails. Fallbacks: gimbal fails -> straight down only (skip Task 4's sweep); markers too slow -> subscribe raw and parse with numpy.

### Task 2: Colour maths

**Files:** Create `swarm_backend/explore/cube_colors.py`, `tests/test_cube_colors.py`

**Interfaces — Produces:**
- `project(points, cam_pos, cam_rot, k, size) -> tuple[ndarray, ndarray, ndarray]`: world points (n,3) to `(u, v, depth)`. `cam_rot` (3,3): columns are the camera's forward, left, up in the world. `k = (fx, fy, cx, cy)`, `size = (w, h)`. Points behind or outside the photo get `depth = nan`.
- `nearest_in_block(u, v, depth, block=8, slack=0.5) -> ndarray[bool]`: True for points no more than `slack` metres behind the nearest point in their pixel block; False for nan.
- `pair(stamp, stamps, limit=0.06) -> int | None`: index of the nearest stamp within `limit`.
- `class ColorTable(resolution=0.25)`: `add(points, rgb)`, `get(keys) -> tuple[ndarray uint8 (n,3), ndarray bool (n,)]`, `clear()`. Each cube keeps a sum and a count, capped at 50 photos' worth so it follows later looks.

- [ ] **Step 1: Write the failing tests**

```python
K, SIZE, EYE = (100.0, 100.0, 50.0, 50.0), (100, 100), np.eye(3)  # looks along +x

def test_project_centre_and_left():
    u, v, d = project(np.array([[10., 0, 0], [10, 1, 0], [10, 0, 1], [-5, 0, 0], [1, 9, 0]]), (0, 0, 0), EYE, K, SIZE)
    assert (u[0], v[0], d[0]) == pytest.approx((50, 50, 10))
    assert u[1] == pytest.approx(40) and v[2] == pytest.approx(40)  # left is smaller u, up smaller v
    assert np.isnan(d[3]) and np.isnan(d[4])

def test_hidden_points_are_dropped():
    u, v = np.array([10., 11, 40]), np.array([10., 11, 40])
    assert nearest_in_block(u, v, np.array([5., 9, 9])).tolist() == [True, False, True]
    assert nearest_in_block(u, v, np.array([5., 5.3, np.nan])).tolist() == [True, True, False]

def test_pair_within_60_ms():
    assert pair(1.0, [0.95, 1.03, 1.2]) == 1
    assert pair(1.0, [0.9, 1.07]) is None and pair(1.0, []) is None

def test_table_averages_per_cube():
    t = ColorTable()
    t.add(np.array([[.1, .1, .1], [.2, .2, .2], [-.1, .1, .1]]), np.array([[100, 0, 0], [200, 0, 0], [0, 9, 0]]))
    rgb, seen = t.get(np.array([[0, 0, 0], [-1, 0, 0], [5, 5, 5]], np.int16))
    assert rgb[0].tolist() == [150, 0, 0] and rgb[1].tolist() == [0, 9, 0]
    assert seen.tolist() == [True, True, False]
    t.clear()
    assert not t.get(np.array([[0, 0, 0]], np.int16))[1].any()
```

- [ ] **Step 2:** Run `python3 -m pytest -q tests/test_cube_colors.py`. Expected: FAIL, no module.
- [ ] **Step 3:** Implement. Group points by key with `np.unique(axis=0, return_inverse=True)`.
- [ ] **Step 4:** Run again. Expected: PASS.
- [ ] **Step 5: Commit** (see Global Constraints).

### Task 3: Cube changes, format and the node

**Files:** Modify `cube_colors.py`; create `swarm_backend/explore/map_colors.py`; modify `launch/daep_exploration.launch.py`; test `tests/test_cube_colors.py`

**Interfaces**
- Consumes: Task 2; `mapping.Steadiness`, `mapping.rotation`, `TFPublisher(..., on_pose=)`, `sees_all_around`.
- Produces:
  - `exposed(keys) -> ndarray`: keys with at least one of 6 neighbours missing.
  - `height_color(z) -> ndarray uint8 (n,3)`: muted blue (70,90,120) at z=0 to muted yellow (170,160,100) at z=20, clamped, linear.
  - `class CubeSet`: `update(keys, table) -> bytes | None` (None: no change), `full() -> bytes`, `version: int`.
  - `encode(version, reset, changed, rgb, seen, removed) -> bytes` and `decode(data) -> Delta` (a dataclass with those six fields). Little endian: `b'HC1\0'`, u32 version, u8 reset, u32 n changed, u32 n removed, then n x (3 int16, 3 uint8, 1 uint8 seen), then removed x 3 int16.
  - ROS: `/mapping/cubes` (`std_msgs/UInt8MultiArray`, reliable, keep last 10) with updates; `/mapping/cubes_full` (latched, every 10 s) with everything.

- [ ] **Step 1: Write the failing tests**

```python
def test_only_open_cubes():
    block = np.array([[x, y, z] for x in range(3) for y in range(3) for z in range(3)], np.int16)
    assert len(exposed(block)) == 26

def test_updates_and_return_of_a_cube():
    t, s, a, b = ColorTable(), CubeSet(), [0, 0, 0], [4, 0, 0]
    t.add(np.array([[.1, .1, .1]]), np.array([[9, 8, 7]]))
    d = decode(s.update(np.array([a, b], np.int16), t))
    assert d.reset and d.version == 1 and d.seen.tolist() == [True, False]
    assert s.update(np.array([a, b], np.int16), t) is None
    assert decode(s.update(np.array([b], np.int16), t)).removed.tolist() == [a]
    d = decode(s.update(np.array([a, b], np.int16), t))
    assert d.changed.tolist() == [a] and d.rgb.tolist() == [[9, 8, 7]] and not d.reset

def test_no_photos_gives_height_colours():
    d = decode(CubeSet().update(np.array([[0, 0, 80]], np.int16), ColorTable()))  # 20 m up
    assert d.rgb.tolist() == [[170, 160, 100]] and not d.seen.any()

def test_full_is_everything():
    s = CubeSet(); s.update(np.array([[0, 0, 0], [4, 0, 0]], np.int16), ColorTable())
    d = decode(s.full())
    assert d.reset and len(d.changed) == 2 and d.version == s.version
```

- [ ] **Step 2:** Run. Expected: FAIL, names missing.
- [ ] **Step 3:** Implement them. A colour change of less than 8 in every channel is not sent.
- [ ] **Step 4:** Run. Expected: PASS.
- [ ] **Step 5:** Implement `map_colors.py` (`python3 -m swarm_backend.explore.map_colors --id 0 --ns mapping --out data/map_colors.npz`): its own bridge for image, camera_info and lidar on `/map_colors_<id>/...`; poses from `TFPublisher` with frames base_link, lidar_link, camera_link; photos and poses kept 2 s; a scan is used when `Steadiness.steady`, `pair` finds a photo, and `camera_link` turned less than 15 deg/s. Occupied cubes come from `/mapping/occupied_cells_vis_array`, at most once a second; a marker larger than 0.25 m is split into 0.25 m cubes. On `/exploration_completed` True it saves `keys`, `rgb`, `seen`. It starts empty in every run because the launch starts it.
- [ ] **Step 6:** In the launch file, start it only when `all_around` is true; prefix `prlimit --as=4000000000`. Check: `python3 -m py_compile` on both files.
- [ ] **Step 7:** The operator flies a small area. Pass: ground, road and tents have the right colours in the saved file (an agent compares it with the world).
- [ ] **Step 8: Commit.**

### Task 4: Gimbal sweep

**Files:** Modify `goal_follower.py`, `daep_bridge.py`, the launch file; test `tests/test_goal_follower.py`

**Interfaces — Produces:** `class GimbalSweep(rate_hz, every=3)` with `looks: list[tuple[float, float]]` (pitch, yaw), `start(stop_number) -> bool`, `step(gimbal) -> tuple[float, float] | None` (the aim now; None when done).

- [ ] **Step 1: Write the failing tests**

```python
def test_sweep_looks_and_stops():
    s = GimbalSweep(10.0)
    assert s.looks == [(-40, 0), (-40, 60), (-40, 120), (-40, 180), (-40, -120), (-40, -60), (-90, 0)]
    assert [s.start(n) for n in range(5)] == [True, False, False, True, False]

def sweep_steps(gimbal_of):
    s = GimbalSweep(10.0); s.start(0); n, aim = 0, s.step(None)
    while aim is not None:
        n += 1; aim = s.step(gimbal_of(aim))
    return n

def test_sweep_waits_for_the_gimbal_but_not_for_ever():
    arrived, never = sweep_steps(lambda a: a), sweep_steps(lambda a: None)
    assert 7 * 4 <= arrived <= 7 * 5 + 1   # 0.4 s a look
    assert 7 * 20 <= never <= 7 * 25 + 1   # 2 s, then 0.4 s
    assert sweep_steps(lambda a: (a[0] + 2, a[1] - 2)) == arrived  # within 3 deg counts; 180 is -180
```

- [ ] **Step 2:** Run. Expected: FAIL. **Step 3:** Implement. **Step 4:** Run. Expected: PASS.
- [ ] **Step 5:** In `Bridge._step`: when `follower.step()` is True and `sweep.start(n)`, hold the position and delay `_ack()` until the sweep is done, sending each aim with `aim_gimbal`; pitch -90, yaw 0 afterwards. `FlightMonitor` must not count this as stuck. Add `--sweep-every` (0 = off, default 0); the launch passes 3 when `all_around`. Add a bridge test with a fake drone if the class can be built without ROS; otherwise the flight in Task 8 covers it.
- [ ] **Step 6:** Run all tests. Expected: PASS. **Step 7: Commit.**

### Task 5: UI server

**Files:** Create `swarm_backend/ui/cubes.py`, `tests/test_ui_cubes.py`; modify `nodes/operator_ui.py`, `ui/model.py`; test `tests/test_operator_ui.py`

**Interfaces**
- Consumes: `encode`, `decode` (Task 3).
- Produces: `class CubeStore`: `apply(data: bytes)`, `since(version: int) -> bytes`. Its own version counter only grows and starts at the server's start time in seconds, so a page from before a restart gets a reset. `GET /api/cubes?after=N` returns `application/octet-stream`.

- [ ] **Step 1: Write the failing tests**

```python
def msg(reset, changed, removed=(), v=1):
    n = len(changed)
    return encode(v, reset, np.array(changed, np.int16).reshape(-1, 3), np.zeros((n, 3), np.uint8),
                  np.ones(n, bool), np.array(removed, np.int16).reshape(-1, 3))

def test_new_page_gets_everything_then_changes():
    s = CubeStore(); s.apply(msg(True, [[0, 0, 0]])); s.apply(msg(False, [[1, 0, 0]], v=2))
    d = decode(s.since(0))
    assert d.reset and len(d.changed) == 2
    s.apply(msg(False, [[2, 0, 0]], [[0, 0, 0]], v=3))
    e = decode(s.since(d.version))
    assert not e.reset and e.changed.tolist() == [[2, 0, 0]] and e.removed.tolist() == [[0, 0, 0]]
    assert len(decode(s.since(e.version)).changed) == 0

def test_new_run_clears_an_open_page():
    s = CubeStore(); s.apply(msg(True, [[0, 0, 0]])); v = decode(s.since(0)).version
    s.apply(msg(True, [[7, 0, 0]]))
    d = decode(s.since(v))
    assert d.reset and d.changed.tolist() == [[7, 0, 0]]

def test_missed_update_waits_for_the_full_set():
    s = CubeStore(); s.apply(msg(True, [[0, 0, 0]])); s.apply(msg(False, [[9, 0, 0]], v=4))
    assert len(decode(s.since(0)).changed) == 1
    s.apply(msg(True, [[0, 0, 0], [9, 0, 0]], v=5))
    assert len(decode(s.since(0)).changed) == 2
```

In `test_operator_ui.py`: `state()['map']` is None unless the server was made with `show_photo=True`.

- [ ] **Step 2:** Run. Expected: FAIL. **Step 3:** Implement; the store keeps the last 120 changes and sends a reset to a page older than that. A repeated full set with the same cubes must not reset open pages. `--show-photo` defaults to off. **Step 4:** Run. Expected: PASS. **Step 5: Commit.**

### Task 6: Grey map and cubes from above

**Files:** Create `ui/static/cubes3d.js`, `ui/static/vendor/`; modify `ui/static/index.html`, `operator_ui.py`, `setup.py` (its `package_data` has only `static/*`; add `static/vendor/*`), `ui/preview.py` (make 5 000 fake cubes); test `tests/test_operator_ui.py`

**Interfaces — Produces (JS, an ES module):** `class Cubes3D(canvas)` with `static supported()`, `apply(ArrayBuffer)`, `draw(camera)`, `count`; `topCamera(view, W, H)`.

- [ ] **Step 1:** Ask the operator before the one download. Put the pinned release's minified module files (with every file they import), `OrbitControls.js`, `LICENSE` and a `README.md` (version, source, SHA-256) in `vendor/`. Check `df -h /` first; expect under 2 MB. An import map in `index.html` points `three` at the local file.
- [ ] **Step 2: Write the failing test** in `test_operator_ui.py`: `GET /vendor/<each .js file>` and `/cubes3d.js` give 200 and `text/javascript`; `/vendor/../operator_ui.py`, `/vendor/%2e%2e/x` and `/vendor/none.js` give 404; no served `.js` or `.html` file imports from `http`. Run: FAIL. Serve only names found by listing the folder. Run: PASS.
- [ ] **Step 3:** Put `<canvas id="gl">` under `#map`. `draw()` clears to transparent instead of filling; the page background is grey `#2b2e31`, and the grid stays. When there is no WebGL, `draw()` fills as today.
- [ ] **Step 4:** Implement decoding of Task 3's format into one `THREE.InstancedMesh` (a box, `instanceColor`, unlit, with vertex colours shading faces 1.0 top, 0.8 and 0.65 sides). Reuse freed slots; grow by doubling into a new mesh. The top view uses an `OrthographicCamera` set from the 2D canvas's `view`.
- [ ] **Step 5:** Ask `/api/cubes?after=version` once a second, only when the last request is finished.
- [ ] **Step 6:** Check with `python3 -m swarm_backend.ui.preview`, with the network off: the fake cubes' edges line up with the grid at three zoom levels, and drawing a polygon and a circle works as before. **Step 7: Commit.**

### Task 7: Tilt and 3D

**Files:** Modify `cubes3d.js`, `index.html`

- [ ] **Step 1:** Add a Tilt button (key `T`), hidden unless `Cubes3D.supported()`. Tilted: the 2D canvas shows only the panels' labels; `OrbitControls` with a `PerspectiveCamera`: drag rotates (pitch 10 to 89 deg), right-drag moves, wheel zooms, drones are cones with their id, and the area is an outline on the ground. Drawing tools are disabled with the hint "Top view to draw".
- [ ] **Step 2:** Add a Colour / Height switch.
- [ ] **Step 3:** In the preview with 200 000 cubes, record the frame rate on the lab computer. Pass: 30 frames/s.
- [ ] **Step 4:** Check without WebGL 2 (disable it in the browser): no button, and the 2D map works. **Step 5: Commit.**

### Task 8: Flight and documents

- [ ] **Step 1:** Run all tests. Expected: PASS.
- [ ] **Step 2:** The operator flies about 20 x 20 m with the page open, reloads it half way, then maps a second area. Pass: Review Focus 1 and 2 hold, and the gimbal sweeps at every 3rd stop.
- [ ] **Step 3:** Compare time and coverage with an earlier run of the same area. Write them in the design.
- [ ] **Step 4:** Update `docker/README.md` and the design's status. **Step 5: Commit.**
