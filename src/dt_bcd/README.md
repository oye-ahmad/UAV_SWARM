# dt_bcd: Detection-Triggered BCD (side project, separate from the FYP)

BCD coverage flight whose remaining plan reacts to live YOLO detections:
Rule 1 = low-altitude verification detour for uncertain detections,
Rule 2 = re-order the uncovered cells after a confirmed target.
Design and experiment plan: see the team's proposal doc.

## Nodes

| Node | Status | Job |
| --- | --- | --- |
| `bcd_planner` | Day 1, working | `/map` -> BCD cells -> `/coverage_path` + `/coverage_path_cells` + `/bcd_cells` + CSV |
| `make_map` | Day 1, working | writes PGM + YAML maps with box obstacles |
| `csv_to_mission_params` | Day 1, working | waypoints CSV -> params for `drone_mission/mission_controller` |
| `executor` | Day 1 checker, real node Days 2-4 | flies the path through MAVROS, inserts detours |
| `target_map` | Day 1 checker, real node Days 2-3 | merges geotagged detections, confirmed / candidate / ignored |
| `metrics` | placeholder, Day 5 | metrics from a bag + ground-truth CSV |
| `extra/geotagger.py` | Day 1, standalone script | YOLO boxes + drone pose -> `/yolo/targets` |

## Topic contract (frozen on Day 1)

| Topic | Type | From -> To |
| --- | --- | --- |
| `/map` | nav_msgs/OccupancyGrid | map_server -> bcd_planner, executor |
| `/coverage_path` | nav_msgs/Path | bcd_planner -> executor |
| `/coverage_path_cells` | std_msgs/Int32MultiArray | bcd_planner -> executor (one id per waypoint) |
| `/yolo/detections` | vision_msgs/Detection2DArray | yolo_detector -> geotagger |
| `/yolo/targets` | vision_msgs/Detection3DArray | geotagger -> target_map (map frame, class + score) |
| `/dt_bcd/candidates` | vision_msgs/Detection3DArray | target_map -> executor (Rule 1) |
| `/dt_bcd/events` | std_msgs/String (JSON) | executor, target_map -> rosbag (metrics) |

All parameters live in `config/params.yaml`. Every node is started with
`--ros-args --params-file $(ros2 pkg prefix dt_bcd)/share/dt_bcd/config/params.yaml`.

## Build and run

```bash
cd ~/UAV_SWARM
colcon build --packages-select dt_bcd
source install/setup.bash

# Make a 60 m map with one box obstacle
ros2 run dt_bcd make_map --size 60 --res 0.2 --out ~/dt_maps/test_obstacle --box -5 5 -10 10

# Plan the coverage path (needs /map from nav2 map_server)
ros2 run dt_bcd bcd_planner --ros-args --params-file \
  $(ros2 pkg prefix dt_bcd)/share/dt_bcd/config/params.yaml
```

## Why a new BCD planner?

`coverage_planner/bcd_coverage_node.py` (FYP) keeps a cell going through a split
and flies horizontal rows, so with an obstacle in the middle of the map its rows
cross the obstacle. `dt_bcd/bcd_core.py` starts new cells at every split and
merge, flies vertical lanes inside each cell and uses A* between lanes and cells.
The FYP file is not changed.
