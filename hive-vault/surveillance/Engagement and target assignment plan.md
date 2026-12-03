# Engagement and target assignment plan

How the defenders should go from one hostile drone to the next, and how the base station makes sure that one defender, not several, attacks each hostile drone (D7–D12 in the scaled scenario). Written 3 Dec 2026 after the scaled batches (6 defenders, waves of 6 hostiles). Nothing here is built yet.

Back to [[Home]]. Changes: [[Base surveillance plan]] (sections 3 and 4: messages and the base station's rules).

---

## In short

- **The problem we saw:** after an attack, a defender flies back to its slot even when it sees the next hostile drone. While it returns it looks at nothing, the base cannot give it a target, and back at the slot its camera stands still for 10 s. Hostiles reach the base in the meantime.
- **The second problem:** several defenders can attack the same hostile drone, because the base's target numbers (T3, T4 …) are not tied to the drone a defender actually flies at.
- **The plan:** the base station gives every attack (A1), returning defenders keep looking and can be given a target (A2–A4), the defenders report every track they see (B1), the base keeps one track per hostile drone (B2), an attack order names the hostile drone by where it is (B3), and a second defender helps only by rule (B4).
- **Order:** part A first (small, fixes the slow re-engagement), then B1 → B2 → B3 → B4. Each step is tested and run before the next.
- **Results change:** runs after these changes cannot be compared with the batches before them. Start a new results folder for them.

## How it works today

Each defender is in one of four modes (`swarm/patrol.py` flies them, `swarm/base_station.py` decides):

| Mode | The defender | Leaves when |
|---|---|---|
| PATROL | holds its slot, sweeps its sector, reports what it sees, may start an attack by itself (`may_start`) | it starts an attack, or the base sends ENGAGE |
| ENGAGE | flies at what its own detector has locked on to | hit (`kill` → RETURN), target lost for 3 s (`target_lost` → RETURN), or past the leash (400 m → RETURN) |
| RETURN | flies back to its slot | it reaches the slot (`returned` → PATROL) |
| LOST | out of the fight | it is respawned |

What the base station receives:

| Message | Contents |
|---|---|
| sighting | drone id, **one** target position (world NED), confirmed (10 images in a row) |
| status (2 Hz) | mode, distance from the base, the defender's own position (NED) |
| event | `contact`, `target_lost`, `returned`, `kill`, `respawned` |

What it does not receive:
- velocity
- ByteTrack's track ids, or how many drones a camera sees: the detector publishes only its locked target
- how good a position is: the distance comes from the box size and is rough (it read a neighbour about 40 % too near), the direction is accurate
- message times: the base uses the time a message arrives

Why one hostile drone can get two attackers:
1. Two sightings are the same target only within 15 m (`gate_m`, `swarm/association.py`). Two defenders see one hostile drone from different places, each with its own distance error. At 100–200 m that is easily more than 15 m: the base makes T3 and T4 and gives one to each defender.
2. ENGAGE says "T3", but the defender attacks what its own detector locked on to. Nothing ties T3 to a drone in its image.
3. A patrolling defender starts an attack by itself (`may_start`) before the base has decided. The base calls it back only if it thinks the target is the same, which point 1 often prevents.

---

## Part A: from one hostile drone to the next

### A1. The base station gives every attack (change 1)

- **Today:** a patrolling defender with `may_start` turns on a target by itself (decision 6 of the [[Base surveillance plan]]); the base recalls it when it had no right to (`Dispatcher.on_status`).
- **Change:** a defender never starts an attack by itself. It reports the sighting, and attacks only on an ENGAGE order. To keep the reaction fast, the base answers a sighting at once (it does already: `on_sightings` → `_dispatch`); the cost is one message round trip, well under 0.1 s on one machine.
- **Files:** `swarm/patrol.py` (`_patrol`: no `_begin_engage`), `swarm/base_station.py` (`may_start` is no longer needed in `Order`; keep the field for a while so old logs and the UI still read), `swarm/dispatcher.py` (the recall of a self-started drone stays as a guard).
- **Tests:** `tests/test_patrol*.py`: a sighting in PATROL sends a sighting and does not start an attack. `tests/test_base_station.py`: the first drone that reports a target gets ENGAGE for it.
- **Decision 6 changes:** write it in the [[Base surveillance plan]] when this is built.

### A2. A returning defender keeps looking (pasted point 1)

- **Today:** in RETURN, `PatrolAction.step()` only sweeps and aims. Detections are dropped.
- **Change:** in RETURN, fresh detections are handled as in PATROL: count the hits in a row and send a sighting (confirmed after `confirmed_hits`). With A1 the defender does not turn on the target by itself; the base gives it the target (A3).
- **Careful:**
  - The friendly filter (`is_friendly`) must run on these detections too: a returning defender flies past its neighbours.
  - The camera: in RETURN it sweeps the sector (or holds the slot direction). A target seen while flying home is in the camera's view only if the camera looks outward. Keep the sweep; do not point it at the slot.
  - The detector's lock (`TargetLock`) is still on the hostile drone that was just hit. It is released 1 s after that drone is gone (`LOCK_TIMEOUT_S`); that is fast enough.
- **Files:** `swarm/patrol.py` (`step`, the `Mode.RETURN` branch).
- **Tests:** a detection in RETURN gives a sighting; one that is at another defender's position does not.

### A3. The base gives targets to returning defenders (change 2, pasted point 2)

- **Today:** `_dispatch` picks only from `_patrol_ids()` (drones in PATROL).
- **Change:** a defender in RETURN is available too. Who gets a target, in order:
  1. a defender that has seen it (earliest sighting first, as now), PATROL or RETURN
  2. else the free defender nearest to the target (needs the defender positions, which the status already carries)
- **The leash stays:** a defender past 400 m from the base is called back, whatever it is doing.
- **Not to the same drone twice in a row by accident:** a defender that was just called off a target (lost, leash) may not be given that same target again for a few seconds, or it turns back and forth.
- **Files:** `swarm/base_station.py` (`_patrol_ids` → an `_available_ids` with PATROL and RETURN, `_dispatch`, `_may_take`), `swarm/dispatcher.py` (keep the defender positions from the status).
- **Tests:** a target seen by a returning defender is given to it; a defender past the leash is not given a target; the reserve rule (A4) counts returning defenders.

### A4. The scaled scenario's settings (pasted point 3)

- `resweep_delay_s: 0`: the camera sweeps as soon as a defender is back at its slot, instead of looking straight out for 10 s.
- `reserve: 0`, or keep `reserve: 1` and count returning defenders as available in the reserve rule. With 6 hostile drones against 6 defenders, a defender held back is one hostile drone through.
  - **Suggestion:** `reserve: 0` in `scaled.yaml` only. `surveillance.yaml` (one hostile drone) keeps `reserve: 1`, as its runs are compared over time.
- **Files:** `scenarios/scaled.yaml`. `tests/test_scaled_config.py` checks the values.

### How to see that part A works

- Run the scaled single run (dev GUI, scaled, single, 1 run) and read the log: after `hit`, the next `ENGAGE` of the same defender should come within a few seconds when a hostile drone is in view, without a `returned` in between.
- In the batch results, compare against the batch from 3 Dec: hostiles that reach the base, and the time from a hit to the defender's next ENGAGE.

---

## Part B: one defender per hostile drone

### B1. The defenders report every track they see (change 2)

- **Today:** the detector publishes one target (`target_position`, the locked one) and the defender reports that one.
- **Change:** the detector also publishes every confirmed ByteTrack track that is not friendly, at a lower rate (for example 5 Hz). Each with:
  - its track id on that defender (ByteTrack's, stable while the track lasts)
  - the **direction** to it, as a unit vector in world NED (accurate: from the pixel and the gimbal attitude)
  - the **distance** from the box size, with its uncertainty (the distance is the weak part; for example ±30 %)
  - the time of the image (simulation time), not when it arrives
- The defender forwards these to the base as one sighting message per image with a list of tracks, instead of one sighting per target.
- **Files:**
  - `detect/live.py`: a new message on a new topic (for example `/px4_N/detection/tracks`), sent by `_on_image`
  - `swarm/messages.py`: a `TracksMsg` (keep `SightingMsg` while the old path exists)
  - the defender's ROS node that forwards it (`nodes/patrol_node.py`)
  - `scenarios/sim_surveillance.py`: the fast simulation must produce the same message from its fake detections, or its runs and tests break
- **Cost:** small. A few tracks per image as JSON, at 5 Hz, 6 defenders.
- **Tests:** encode/decode of the new message; the detector sends only confirmed, non-friendly tracks.

### B2. The base station keeps one track per hostile drone (change 3)

- **Today:** `TargetAssociator` joins sightings within 15 m and knows nothing else.
- **Change:** a small tracker at the base, one track per hostile drone:
  - **Matching:** a new report joins the track whose predicted position lies close to the report's **line of sight**: tight across it (the direction is good, a few metres at 200 m), lenient along it (the distance is rough). In practice: a gate on the angle between the report's direction and the direction to the track, and a wide gate on the distance.
  - **Two defenders that see the same drone:** their lines of sight cross near it. The crossing gives a far better position than either box size. Use it when two reports less than ~0.2 s apart match the same track.
  - **A Kalman filter per track** (constant velocity, position and velocity in NED): gives the velocity, the predicted position at any time, and when it reaches the base.
  - **Which defenders see each track,** and their track ids for it: needed for B3.
  - **A track ends** when no one has reported it for `track_expiry_s`, or on `kill` for the attacker's target.
- **What the base then knows per hostile drone:** position, velocity, how sure (the filter's covariance), time to the base, who sees it, who attacks it.
- **Files:** `swarm/association.py` becomes the tracker (or a new `swarm/target_tracker.py`), `swarm/dispatcher.py` uses it.
- **Tests (pure Python, no ROS):**
  - two defenders, one hostile drone, distance errors of ±30 %: one track, not two
  - two hostile drones 20 m apart, seen by one defender: two tracks
  - a track's velocity converges to the true one within a few seconds
  - crossing lines of sight give a better position than either report

### B3. ENGAGE names the hostile drone by where it is (change 4)

- **Today:** ENGAGE says "T3"; the defender attacks what its own lock picks.
- **Change:** the ENGAGE order carries the target's **predicted position and velocity** (from B2), and the defender's own track id for it if the defender has seen it. Resent each second, as orders are now, with the new prediction.
- **On the defender:**
  - the detector's lock (`TargetLock` in `detect/live.py`) takes the order: it locks on to the track with that id, or else the track whose direction is closest to the predicted position, within a gate
  - it must **not** switch to another drone because that one scores higher; today `best_target` picks the highest score when the lock is free
  - when nothing in view matches, the attack searches toward the predicted position (the attack already searches when it loses its target; it gets a better place to look)
- **How the order reaches the detector:** the detector runs in its own process. It subscribes to `/surveillance/assignment` (it already knows its drone id) or the patrol node passes it on a per-drone topic. The first is simpler.
- **Files:** `swarm/base_station.py` (`Order` gets the target's position and velocity), `swarm/messages.py`, `detect/live.py` (`TargetLock`, `_on_image`), `intercept/` (the search start point).
- **Tests:** with two hostile drones in view, the lock stays on the one in the order, also when the other scores higher; an order for a drone not in view does not lock on to another.
- **With A1 and B3, two defenders can no longer attack the same hostile drone on their own.** They still can if B2 makes two tracks of one drone; B2's tests are the guard against that.

### B4. When a second defender helps (change 5)

- **The rule, in order:**
  1. every hostile drone first gets one attacker
  2. a second defender goes to a hostile drone only when every hostile drone has an attacker and a defender is still free, **or** when the hostile drone reaches the base before its attacker can catch it (from B2's time to the base and the attacker's position and speed)
  3. the defender that already sees it goes first, then the nearest
  4. a helper is called off when the first attacker hits, or when a hostile drone without an attacker appears (it then goes to that one)
- **The reserve rule** (`reserve`) works on top of this: the base never sends the last `reserve` free defenders, except at a confirmed target within `close_radius_m`.
- **Files:** `swarm/base_station.py` (`_dispatch`: an owner list per target instead of one `owner`, the helper rule).
- **Tests:** two hostile drones and four free defenders: one attacker each, then one helper each; a new hostile drone appears: a helper is moved to it.
- **To decide as a team:** whether helpers are wanted at all in the scaled runs, or only "one each" (rule 1). Start with rule 1 and measure before adding helpers.

---

## Order of work and what each step needs

| Step | Depends on | Size | Tests |
|---|---|---|---|
| A1 base gives every attack | — | small | patrol, base station |
| A2 returning defender keeps looking | — | small | patrol |
| A3 base gives targets to returning defenders | A1, A2 | small | base station |
| A4 scaled settings | — | config | scaled config |
| B1 report every track | — | medium | messages, detector, fast simulation |
| B2 base tracker | B1 | large | tracker (pure Python) |
| B3 ENGAGE names the drone | B2 | medium | lock, base station |
| B4 helpers | B2, B3 | small | base station |

- After A and after each B step: the full test suite (`tests/test_*.py`, `docker/`), then one scaled single run in Gazebo and one scaled batch.
- The fast simulation (`--sim`) uses the same base station and dispatcher: it must keep working at every step, and is the quick way to see the rules work before a Gazebo run.
- Never while a batch runs: the batch loads the backend code again every wave.

## Still open

- How good the box-size distance really is at 50–250 m: measure it from the truth log (`--truth-log`) before choosing B2's gates.
- Whether ByteTrack's track ids stay stable long enough for B3 when a hostile drone crosses another in the image.
- The help rule (B4): one each only, or helpers too.
