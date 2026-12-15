#!/bin/bash
# Планувальник маршруту (симуляція і SLAM мають бути запущені через start_sim.sh)
# Використання:
#   ./run_planner.sh                       # параметри з config/mission_params.yaml
#   ./run_planner.sh smoothing:=one_pass   # none | one_pass | until_stable
#   ./run_planner.sh route_file:=/шлях/до/маршруту.yaml
DIR="$(cd "$(dirname "$0")" && pwd)"
source "$DIR/setup.sh" || exit 1
ros2 launch fpv_coursework planner.launch.py "$@"
