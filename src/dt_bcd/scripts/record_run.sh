#!/bin/bash
# Records every topic DT-BCD needs for metrics.
# Usage: ./record_run.sh <bag_name>     e.g.  ./record_run.sh day1_reference
BAG_NAME=${1:-run_$(date +%Y%m%d_%H%M%S)}
mkdir -p ~/bags
ros2 bag record -o ~/bags/"$BAG_NAME" \
  /mavros/state \
  /mavros/local_position/pose \
  /mavros/global_position/global \
  /mavros/setpoint_velocity/cmd_vel \
  /mavros/setpoint_position/local \
  /coverage_path \
  /coverage_path_cells \
  /yolo/detections \
  /yolo/targets \
  /dt_bcd/candidates \
  /dt_bcd/events \
  /mission/flight_path \
  /clock
