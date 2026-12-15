#!/bin/bash
# Запуск місії (симуляція має бути вже запущена через start_sim.sh)
# Використання:
#   ./run_mission.sh                               # config/mission_params.yaml
#   ./run_mission.sh params_file:=/шлях/до/файлу.yaml

DIR="$(cd "$(dirname "$0")" && pwd)"
source "$DIR/setup.sh" || exit 1
ros2 launch fpv_coursework mission.launch.py "$@"
