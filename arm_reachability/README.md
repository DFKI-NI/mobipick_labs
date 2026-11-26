# arm_reachability

Reachability (capability) map of a serial arm, built from a purely mathematical forward-kinematics model with the real
joint limits (no Gazebo, no MoveIt, no URDF needed). It follows the idea of Vahrenkamp et al. (arXiv 1710.01328): the
workspace is cut into voxels and, per voxel, the tool's approach direction is binned on a sphere (64 Fibonacci points).
Joint configurations are sampled uniformly inside the limits (10 million by default), each sample marks the voxel and
direction bin its tool lands in, and a cell keeps the best **comfort** of its samples (how far the joints stay from their
limits, 0 = a joint on its limit, 1 = all joints mid-range). The **reachability index** of a voxel is the fraction of
direction bins that were reached.

* `src/arm_reachability/fk.py` batch DH forward kinematics, joint limits, comfort; `ur5_model()` is the Mobipick UR5 (UR5 CB3
  DH values, the real limits: shoulder_lift -180..42.4, elbow 0..167.88, wrist_1 -180..0, wrist_3 30..275 deg, TCP 0.243 m).
  It agrees with the Mobipick URDF to < 9 mm when it falls back to the nominal DH values; with the robot description present the kinematics are taken from its joint chain (joint origins and axes, calibrated values included) and agree with an independent chain product to < 1 mm and 0.1 deg (the URDF has the calibrated link values).
* `src/arm_reachability/reachability_map.py` `build_map`, `ReachabilityMap.score_at`, `.line_score`, `.cloud`, `.save/.load`.
* `src/arm_reachability/config.py` config loader; with a URDF string the limits come from the robot description.
* `nodes/arm_reachability_node.py` builds (and caches in `~/.ros`) the map, publishes it to RViz, offers `~line_score`.

Frames: everything is in the arm base link (`ur5_base_link`). The approach direction is the tool's approach axis (the
gripper_tcp x axis = the flange z axis); the roll about it is not part of the map (wrist_3 turns freely over 245 deg).

## Use

    roslaunch arm_reachability arm_reachability.launch namespace:=mobipick

The node (and its `line_score` service) then stands in that namespace, takes the links with the prefix `mobipick/` and reads the
robot description of that namespace; `cache_dir` is the folder the map is kept in.

RViz: add a PointCloud2 on `/arm_reachability/cloud`, Color Transformer RGB8 (colour = reachability index, viridis; the
`index` field holds the number). The last queried line is a coloured line strip on `/arm_reachability/query_line`.

Query a pushing line (tool pointing down, 20 degrees tolerance):

    rosservice call /arm_reachability/line_score "{frame_id: '', start: {x: 0.5, y: -0.2, z: 0.2}, end: {x: 0.5, y: 0.2, z: 0.2},
      axis: {x: 0, y: 0, z: -1}, tolerance_deg: 20, step: 0, min_score: 0}"

From Python without ROS: `ReachabilityMap.load(path).line_score(p0, p1, axis=[0, 0, -1])` returns `LineScore`
(reachable, min/mean score, fraction reachable, first blocked point, per-point scores).

Scores: with an `axis`, the best comfort among the bins within `tolerance_deg` of it (0 = the arm cannot be there with that
approach); without, the voxel's reachability index. A line is "comfortable" when its `min_score` is high.

## Limits (read before trusting a map)
- `reachable=True` is optimistic by up to one voxel (5 cm) and by the angular tolerance plus the half bin width; the map
  knows no body, table, collision or rotation of the gripper about its axis. Use it to rank, never to skip the motion
  planner's check or a table-edge check.
- A tolerance below the bin spacing falls back to the nearest bin, which can be further off than asked.
- `step` of a line query is capped at half a voxel and must be positive (0 in the service means the default).
- A stored map is used only when its saved arm model (limits, tool offset, base yaw, DH values) equals the model in force.

* Joint limits only: no self-collision, no robot body, no camera, no table. A point behind the arm can read reachable
  although the base or the torso is in the way. Use the map to rank lines, and let MoveIt decide feasibility.
* Orientation is the approach axis only (roll about it is free).
* Sampling: a cell can stay empty by chance; two seeds agree on the volume (correlation > 0.95, tested at 600k samples).

## Tests

    python3 -m unittest discover -s test -p 'test_*.py'

`test_node_stubbed.py` runs the node against stub ROS modules (the cloud, the service answers, the cache).

## Path reachability for a planner

`arm_reachability.push_hook.PathReach(map, base_from_planning, axis, tol_deg, tool_offset)` and
`arm_reachability.service_client.ServiceReach(proxy, frame_id, ...)` are callables `reach(approach, end)` for a planner that
ranks straight tool paths: the minimum score along the line (0..1), or None when the arm cannot follow it (also when
there is no map, no service or no transform: `.status` / `.last_error` say so, so a result can state "reachability not
used in the ranking"). The tool points along `axis` (default straight down) and `tool_offset` is the distance from the
touching point back to the scored TCP. The score stays a ranking: it never replaces the motion planner's checks.

`arm_reachability.ranking.reach_for_ranking(reach)` returns `(callable or None, sentence)`: pass the callable as the planner's
`reach=` only when the map or service is there, else `reach=None` and the sentence says "reachability not used in the
ranking"; `after_ranking` names a transform or service error as the cause when every candidate failed because of it.
