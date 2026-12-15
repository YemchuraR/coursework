#!/bin/bash
# Запуск симуляції однією командою (Gazebo + SITL + DDS + міст ROS 2 + RViz)
# Використання:
#   ./start_sim.sh                        # світ iris_maze, 2D LiDAR, вікно Gazebo і RViz
#   ./start_sim.sh iris_runway            # інший світ
#   SIM_GUI=0 ./start_sim.sh              # без вікна Gazebo (найшвидше)
#   SIM_RVIZ=0 ./start_sim.sh             # без RViz
#   SIM_SOFTWARE_GL=0 ./start_sim.sh      # машина з нормальним GPU
#   ./start_sim.sh iris_maze x:=1.0       # додаткові аргументи для ros2 launch

LAUNCH_NAME="${1:-iris_maze}"
shift
DIR="$(cd "$(dirname "$0")" && pwd)"

"$DIR/stop_sim.sh" >/dev/null 2>&1
sleep 1

# Службові файли SITL (mav.parm, eeprom.bin, mav.tlog) лишаються тут, а не в проєкті
mkdir -p "$HOME/sim_run" && cd "$HOME/sim_run" || exit 1

source "$DIR/setup.sh" || exit 1

# Вікно Gazebo і RViz запускаються окремо з апаратним OpenGL;
# по завершенні скрипта (Ctrl+C) вони закриваються разом із симуляцією.
VIEWER_PIDS=()
cleanup() {
    for pid in "${VIEWER_PIDS[@]}"; do
        kill "$pid" 2>/dev/null
    done
}
trap cleanup EXIT

if [ "${SIM_GUI:-1}" = "1" ]; then
    gz sim -v2 -g >/dev/null 2>&1 &
    VIEWER_PIDS+=($!)
fi

if [ "${SIM_RVIZ:-1}" = "1" ]; then
    RVIZ_CONFIG="$(ros2 pkg prefix ardupilot_gz_bringup)/share/ardupilot_gz_bringup/rviz/iris_with_lidar.rviz"
    rviz2 -d "$RVIZ_CONFIG" >/dev/null 2>&1 &
    VIEWER_PIDS+=($!)
fi

# У VirtualBox (VMware SVGA) апаратний OpenGL не повертає глибину для gpu_lidar:
# усі промені /scan дорівнюють range_min (0.08 м). Тому сервер Gazebo, який
# рендерить сенсори, працює з програмним OpenGL Mesa (llvmpipe). Змінна діє
# лише на процеси ros2 launch, вікна вище її не успадковують.
if [ "${SIM_SOFTWARE_GL:-1}" = "1" ]; then
    export LIBGL_ALWAYS_SOFTWARE=1
    echo "Сервер Gazebo: програмний OpenGL (SIM_SOFTWARE_GL=0 щоб вимкнути)"
fi

# lidar_dim:=2: плаский LiDAR, тема /scan (LaserScan) для 2D-карти
ros2 launch ardupilot_gz_bringup "${LAUNCH_NAME}.launch.py" \
    lidar_dim:=2 use_gz_sim_gui:=false rviz:=false "$@"
