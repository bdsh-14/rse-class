# A4 — SearchForTag waypoint search

An action server, `search_coordinator`, takes an ordered list of waypoints in
the `map` frame. It sends each waypoint to Nav2 as a child `NavigateToPose`
goal. At each waypoint it turns in place for a fixed time (the *dwell*). The
first valid AprilTag observation ends the search with `found=true`, whether
the robot is driving or scanning. If every waypoint is scanned without a
detection, the search ends with `found=false`.

## Submitted files

| What | Path |
|---|---|
| Coordinator | `a4_search/a4_search/search_coordinator.py` |
| Action definition | `a4_interfaces/action/SearchForTag.action` |
| Packages | `a4_search/` (`package.xml`, `setup.py`), `a4_interfaces/` (`package.xml`, `CMakeLists.txt`) |
| Launch files | `a4_search/launch/office.launch.py` (sim + Nav2 + detector), `a4_search/launch/search.launch.py` (coordinator) |
| Routes | `a4_search/config/found_route.yaml`, `a4_search/config/exhausted_route.yaml` |
| Route → goal helper | `a4_search/a4_search/route_goal.py` (`ros2 run a4_search route_goal <route.yaml>`) |
| Evidence capture | `a4_search/submission/capture_run.sh`, `a4_search/submission/timeline_recorder.py` |
| Evidence | `a4_search/submission/evidence/{found,exhausted}/` |

### Action definition (`SearchForTag.action`)

```
# Goal
geometry_msgs/PoseStamped[] waypoints      # every header.frame_id must be "map"
---
# Result
bool found
int32 tag_id
geometry_msgs/PointStamped tag_location    # tag position in map
string message
---
# Feedback
int32 current_waypoint_index
string phase                               # idle | navigating | scanning | stopping | complete | failed | canceled
```

The server rejects a goal if the waypoint list is empty, if any waypoint is
not in `map`, or if a search is already running.

## Detection interface

```
/camera/image_raw + /camera/camera_info          (Gazebo camera, 640x480, 60° HFOV)
        │
  apriltag_ros/apriltag_node  (family 36h11, size 0.24 m, tag 0 → TF frame "tag_0")
        │  publishes the tag pose only on /tf  (camera_optical_frame → tag_0)
        ▼
  rse_perception/apriltag_pose_adapter
        │  geometry_msgs/PoseStamped on /fiducial_pose/camera
        │  header = the TF header (frame camera_optical_frame, stamp = image time)
        ▼
  search_coordinator  (subscribes with sensor-data QoS)
        → freshness check → TF transform into map at the observation stamp
        → publishes /a4/tag_pose (PoseStamped, map) and /a4/tag_marker (Marker)
```

* **Tag size 0.24 m.** The tag model is 0.30 m wide. The texture is 10 cells
  across: an 8-cell black square plus a 1-cell white margin on each side.
  apriltag_ros expects the width of the black square, so 0.30 × 8/10 = 0.24 m.
* **Camera rendering.** The Gazebo sensors plugin uses `ogre2`. Ogre 1 ignores
  the tag model's PBR `albedo_map`, so with Ogre 1 the tag renders as a plain
  black square and is never detected.
* **A valid detection** is a `/fiducial_pose/camera` message that meets all of
  these:
  1. It arrives while the phase is `navigating` or `scanning`. Detections in
     any other phase are ignored.
  2. Its age, `now − header.stamp`, is between 0 and `max_detection_age` (sim time).
  3. Its header has a `frame_id`.
  4. It can be transformed into `map` at its own stamp, so the map position
     uses where the camera was when the image was taken. The detection
     usually arrives a few milliseconds before the robot's TF for that same
     stamp. A detection that fails only for that reason is held and retried
     at 20 Hz until it transforms or becomes older than `max_detection_age`;
     then it is dropped. Rejecting these at once would throw away most
     detections. In testing, about 40% transformed on arrival and 100% within
     0.1 s.

## Configuration (`search.launch.py`)

| Parameter | Value | Meaning |
|---|---|---|
| `scan_angular_z` | **0.35 rad/s** | In-place turn rate while scanning (counter-clockwise) |
| `dwell_duration` | **4.0 s** (sim time) | Scan length per waypoint, about 1.4 rad (≈80°) of turn |
| `cmd_vel_rate` | 10 Hz | Rate of `/cmd_vel` commands while scanning |
| `max_detection_age` | **0.8 s** (sim time) | Freshness limit for a detection |
| `detection_topic` | `/fiducial_pose/camera` | Input from the adapter |
| `cancel_timeout` | 8.0 s | Longest wait for the child Nav2 goal to end before the result is returned |
| `use_sim_time` | `true` | Set for every node |

**Simulation time.** All nodes run with `use_sim_time:=true`: Gazebo bridge,
Nav2, `apriltag` (`office.launch.py`), the adapter (`perception.launch.py`),
`search_coordinator` (`search.launch.py`), and the evidence recorder. The
dwell deadline, the freshness check and all timestamps use the `/clock` time.
Two things use wall time: the 0.2 s feedback/poll loop and the bounded wait
on the cancel. Neither affects behaviour.

## Launch and goal commands

```bash
cd ~/rse_class && colcon build && source install/setup.bash

# Terminal 1: Gazebo office world, Nav2, AprilTag detector
ros2 launch a4_search office.launch.py
# Terminal 2: TF → PoseStamped adapter (and detection marker)
ros2 launch rse_perception perception.launch.py
# Terminal 3: the coordinator
ros2 launch a4_search search.launch.py

# Terminal 4: start this BEFORE sending the goal
ros2 topic echo /a4/tag_pose

# Terminal 5: send a route
ros2 action send_goal --feedback /search_for_tag a4_interfaces/action/SearchForTag \
  "$(ros2 run a4_search route_goal found_route.yaml)"
```

To record a whole run with its evidence, use
`submission/capture_run.sh found found_route.yaml` or
`submission/capture_run.sh exhausted exhausted_route.yaml`. The script first
drives the robot back to the start pad, so each run starts from the same place.

## Routes (reproducible)

The robot starts at (−8.4, 0) facing east. The tag is at (3.39, 3.8), 1.0 m
up, on the west face of the conference room's east wall. The only way into
the conference room is the door at x ∈ (−0.7, 0.7) on y = 1.4. From the west
half of the hall, the north hall wall blocks every line of sight to the tag.

**`found_route.yaml`**: the robot reaches and scans waypoint 0 before the
tag can be seen.

| # | name | x | y | yaw |
|---|---|---|---|---|
| 0 | west_hall_mid | −4.5 | 0.0 | 0 |
| 1 | conference | 0.0 | 2.6 | 0 |
| 2 | east_office | 8.2 | −2.7 | 0 |

**`exhausted_route.yaml`**: no waypoint has a line of sight to the tag.

| # | name | x | y | yaw |
|---|---|---|---|---|
| 0 | west_hall_mid | −4.5 | 0.0 | 0 |
| 1 | start_pad | −8.4 | 0.0 | 0 |

## State machine

```
            goal accepted
   IDLE ───────────────────► NAVIGATING(i) ──Nav2 SUCCEEDED──► SCANNING(i)
                                │   ▲                              │
     Nav2 rejected / ABORTED    │   └──── dwell done, i+1 < N ─────┤
     (not caused by us)         ▼                                  │ dwell done, i+1 == N
                             FAILED → result aborted               ▼
                                                     COMPLETE (found=false, "Route exhausted")

   NAVIGATING or SCANNING ──valid detection──► STOPPING ──child goal ended──► COMPLETE (found=true)
   (any active phase)     ──client cancel───► STOPPING ──child goal ended──► CANCELED
```

| From | Event | Actions | To |
|---|---|---|---|
| IDLE | goal accepted | `search_id += 1`, send waypoint 0 to Nav2 | NAVIGATING |
| NAVIGATING | Nav2 result SUCCEEDED | start scan timer, set dwell deadline | SCANNING |
| NAVIGATING | Nav2 rejected / ABORTED | — | FAILED → `abort()` |
| SCANNING | each tick, before deadline | publish `angular.z = 0.35` | SCANNING |
| SCANNING | deadline, more waypoints | publish **zero**, mark visited, send next waypoint | NAVIGATING |
| SCANNING | deadline, last waypoint | publish **zero**, mark visited | COMPLETE → `found=false` |
| NAVIGATING / SCANNING | valid detection | publish **zero**, publish `/a4/tag_pose` and marker, cancel child goal | STOPPING |
| STOPPING | child goal ended (or `cancel_timeout`) | publish zero again, return result | COMPLETE → `found=true` |
| any active | client cancel | stop scan timer, publish zero, cancel child goal | STOPPING → CANCELED |

The phase changes inside a lock, so only one decision can be made per search.
Without it, two detections, or a detection and the end of a dwell, could both
act at the same moment.

Waypoint marker colours on `/a4/waypoint_markers` (latched):
**orange** = driving to it, **yellow** = scanning there, **gray** = reached
and scanned, **white** = not reached. The tag is a green square on
`/a4/tag_marker` (latched).

## Race conditions

### A tag arrives before Nav2 acknowledges the goal

`send_goal_async()` returns before Nav2 accepts the goal. In that gap the
coordinator has no goal handle yet, so it has nothing to cancel. A detection
in the gap does the following:

1. Moves the search to STOPPING, publishes a zero `/cmd_vel`, and records the
   result. `nav_goal_handle` is `None` but `_nav_goal_pending` is set, so it
   logs *"Nav2 goal not yet acknowledged; it will be canceled on acceptance"*.
2. When the acceptance arrives, `_on_nav_goal_response` sees that the phase
   is no longer NAVIGATING and **cancels the goal at once**. It then tracks
   the goal until it ends.
3. The execute callback keeps the result back until no child goal is active
   or pending (bounded by `cancel_timeout`). So the action does not report
   success while Nav2 could still be driving.

Without step 2, Nav2 would accept the goal afterwards and drive the robot to a
waypoint after the search had already reported the tag. The original code had
exactly this bug: it only cancelled when a handle already existed.

### A late result must not restart motion

Each search gets a number, `search_id`. Every Nav2 callback carries the number
of the search that sent the goal.

* `_on_nav_goal_response` and `_on_nav_result` return straight away if the
  number is not the current one. A goal from an older search is cancelled if
  it is accepted late.
* `_on_nav_result` only starts a scan in phase NAVIGATING with no decided
  result. In STOPPING, COMPLETE, FAILED or CANCELED it only logs
  *"Child Nav2 goal … ended with status CANCELED after the search was decided;
  ignoring it"*. A late SUCCEEDED therefore cannot start a scan or send the
  next waypoint.
* `_scan_tick` stops (publishing zero) unless the phase is SCANNING. It only
  advances when the phase is still SCANNING, checked under the lock.
* The coordinator publishes `/cmd_vel` only while SCANNING. Its last command
  is always zero.

## Evidence

Each run folder in `evidence/` contains the route that was sent, the
`send_goal` output with feedback and result, the `/a4/tag_pose` echo (started
before the goal), `ros2 action info`, and a single sim-time timeline. The
timeline merges the coordinator log, the child Nav2 goal statuses and
`/cmd_vel`.

In the timeline excerpts, `[t]` is simulation time in seconds. `CMD` lines are
`/cmd_vel`. A run of identical commands is collapsed into one line,
`... repeated xN`. Nav2's own driving commands during navigation are left out
of the excerpts; they are in full in `timeline.txt`.

### Found run — `evidence/found/`

**Route:** `found_route.yaml`, sent with:
```bash
ros2 action send_goal --feedback /search_for_tag a4_interfaces/action/SearchForTag \
  "$(ros2 run a4_search route_goal found_route.yaml)"
```
**Waypoint 0 is reached and scanned before discovery.** The robot turns at
0.35 rad/s for 4.0 s, about 40 commands at 10 Hz, then stops. There is no tag
in view, so it moves on:
```
[   87.943] LOG     Search 1 started with 3 waypoints
[   87.945] LOG     Sending Nav2 goal for waypoint 0: (-4.50, 0.00)
[   87.949] LOG     Nav2 accepted goal for waypoint 0
[   97.424] CMD     linear.x=+0.000 angular.z=+0.000 ZERO
[   97.447] NAV2    navigate_to_pose goal ea8737b1: SUCCEEDED
[   97.449] LOG     Arrived at waypoint 0, starting scan
[   97.549] CMD     linear.x=+0.000 angular.z=+0.350
[  101.449] CMD        ... previous command repeated x39
[  101.449] CMD     linear.x=+0.000 angular.z=+0.000 ZERO
[  101.452] LOG     Scan at waypoint 0 finished (4.0s at 0.35 rad/s), no tag; advancing
[  101.454] LOG     Sending Nav2 goal for waypoint 1: (0.00, 2.60)
[  101.455] NAV2    navigate_to_pose goal 96fcedc0: EXECUTING
[  101.459] LOG     Nav2 accepted goal for waypoint 1
```

**Discovery while navigating to waypoint 1.** After the cancel request, the
child Nav2 goal goes from CANCELING to CANCELED. Only then is the result
returned:
```
[  111.008] CMD     linear.x=+0.450 angular.z=+0.466          <- Nav2 still driving
[  111.034] LOG     Valid tag observation (id=0, age=0.02s) during navigating at waypoint 1; map position (2.95, 4.14, 0.85)
[  111.034] TAGPOSE frame=map stamp=111.012000000 x=2.951 y=4.143 z=0.847
[  111.034] CMD     linear.x=+0.000 angular.z=+0.000 ZERO
[  111.035] LOG     Published zero /cmd_vel after discovery
[  111.036] LOG     Canceling active Nav2 goal (waypoint 1) after discovery
[  111.036] NAV2    navigate_to_pose goal 96fcedc0: CANCELING
[  111.060] NAV2    navigate_to_pose goal 96fcedc0: CANCELED
[  111.063] LOG     Child Nav2 goal (waypoint 1) ended with status CANCELED after the search was decided; ignoring it (phase=stopping)
[  111.071] CMD     linear.x=+0.000 angular.z=+0.000 ZERO
[  111.176] CMD        ... previous command repeated x2
[  111.176] LOG     Search 1 result: found=True tag_id=0 message="Found tag 0"
```

**Search feedback** (`goal.txt`): 116 feedback messages at 5 Hz, in this order:

| `current_waypoint_index` | `phase` | messages |
|---|---|---|
| 0 | navigating | 48 |
| 0 | scanning | 20 (= 4.0 s) |
| 1 | navigating | 48 → tag found |

**Action result** (`goal.txt`):
```
Result:
    found: true
tag_id: 0
tag_location:
  header:
    stamp:
      sec: 111
      nanosec: 12000000
    frame_id: map
  point:
    x: 2.950807599440189
    y: 4.142993284784719
    z: 0.8467428578807945
message: Found tag 0

Goal finished with status: SUCCEEDED
```

**Matching `/a4/tag_pose`** (`tag_pose.txt`). The echo was started before the
goal was sent. The stamp and position match `result.tag_location` exactly:
```
header:
  stamp:
    sec: 111
    nanosec: 12000000
  frame_id: map
pose:
  position:
    x: 2.950807599440189
    y: 4.142993284784719
    z: 0.8467428578807945
  orientation:
    x: -0.4806586387742762
    y: -0.518892917904239
    z: 0.5173864501602982
    w: 0.4816935477157747
```
In the world file the tag is at (3.39, 3.80, 1.00). The estimate is off by
about 0.6 m. It comes from a single detection, taken while the robot was
turning at about 0.47 rad/s, about 3.5 m from the tag and at a steep angle.
Small errors in where the robot thinks it is, and in the timing, add up over
that distance.

**Action servers and clients** (`action_info.txt`):
```
$ ros2 action info /search_for_tag
Action: /search_for_tag
Action clients: 0
Action servers: 1
    /search_coordinator

$ ros2 action info /navigate_to_pose
Action: /navigate_to_pose
Action clients: 6
    /search_coordinator
    /bt_navigator
    /rviz2
    /rviz_navigation_dialog_action_client
    /rviz2
    /rviz2
Action servers: 1
    /bt_navigator
```

**RViz:** This screnshot shows the green tag marker at the wall,
waypoint 0 gray (reached and scanned), waypoint 1 white (the search ended
while driving to it), and waypoint 2 white (not reached).

<img width="1633" height="1251" alt="image" src="https://github.com/user-attachments/assets/4fa93d66-9095-4efd-9e3d-921bf6817a94" />


### Route-exhausted run — `evidence/exhausted/`

**Route:** `exhausted_route.yaml`, two waypoints, neither with a line of sight
to the tag:
```bash
ros2 action send_goal --feedback /search_for_tag a4_interfaces/action/SearchForTag \
  "$(ros2 run a4_search route_goal exhausted_route.yaml)"
```

**Dwell at waypoint 0, then advance:**
```
[  170.091] LOG     Arrived at waypoint 0, starting scan
[  170.191] CMD     linear.x=+0.000 angular.z=+0.350
[  174.091] CMD        ... previous command repeated x39
[  174.091] CMD     linear.x=+0.000 angular.z=+0.000 ZERO
[  174.093] LOG     Scan at waypoint 0 finished (4.0s at 0.35 rad/s), no tag; advancing
[  174.096] LOG     Sending Nav2 goal for waypoint 1: (-8.40, 0.00)
[  174.096] NAV2    navigate_to_pose goal 2b09aa46: EXECUTING
[  174.102] LOG     Nav2 accepted goal for waypoint 1
```

**Dwell at waypoint 1, then the final result.** The last waypoint gets its
full scan before the search reports that the route is exhausted:
```
[  188.120] NAV2    navigate_to_pose goal 2b09aa46: SUCCEEDED
[  188.122] LOG     Arrived at waypoint 1, starting scan
[  188.222] CMD     linear.x=+0.000 angular.z=+0.350
[  192.122] CMD        ... previous command repeated x39
[  192.122] CMD     linear.x=+0.000 angular.z=+0.000 ZERO
[  192.123] LOG     Scan at waypoint 1 finished (4.0s at 0.35 rad/s), no tag; advancing
[  192.185] CMD     linear.x=+0.000 angular.z=+0.000 ZERO
[  192.186] LOG     Search 2 result: found=False tag_id=0 message="Route exhausted without finding a tag"
```

**Search feedback:** 159 messages, in this order: waypoint 0 navigating (49),
waypoint 0 scanning (20), waypoint 1 navigating (70), waypoint 1 scanning (20).

**Action result:** status SUCCEEDED, not ABORTED. Both Nav2 goals ended
SUCCEEDED, so this is route exhaustion, not a navigation failure.
`tag_pose.txt` is empty because nothing was published.
```
Result:
    found: false
tag_id: 0
tag_location:
  header:
    stamp:
      sec: 0
      nanosec: 0
    frame_id: ''
  point:
    x: 0.0
    y: 0.0
    z: 0.0
message: Route exhausted without finding a tag

Goal finished with status: SUCCEEDED
```
