#!/bin/bash
# Запуск симуляції однією командою: Gazebo + SITL + DDS + міст ROS 2 + SLAM + RViz
# Використання:
#   ./start_sim.sh                        # світ iris_maze, 2D LiDAR, вікно Gazebo, SLAM, RViz
#   ./start_sim.sh iris_runway            # інший світ
#   SIM_GUI=0 ./start_sim.sh              # без вікна Gazebo (найшвидше)
#   SIM_RVIZ=0 ./start_sim.sh             # без RViz
#   SIM_SLAM=0 ./start_sim.sh             # без SLAM (немає /map і map -> odom)
#   ./start_sim.sh iris_maze x:=1.0 y:=0  # інша точка старту / аргументи ros2 launch
#
# Типовий старт у iris_maze: (2.0; 4.5) - з нього всі точки R03 щонайменше
# 0.70 м від стін (перевірка: scripts/check_route.py, docs/world_and_start.md)
#
# OpenGL (1 - програмний Mesa llvmpipe, 0 - апаратний):
#   SIM_SOFTWARE_GL        сервер Gazebo (рендер LiDAR)
#   SIM_GUI_SOFTWARE_GL    вікно Gazebo
#   SIM_RVIZ_SOFTWARE_GL   RViz (типово 0)
# У віртуальній машині (VirtualBox: VMware SVGA) апаратний OpenGL ламає gpu_lidar
# (усі промені /scan = range_min) і дає чорне вікно Gazebo, тому там перші два
# типово 1. На фізичній машині з GPU - типово 0.

LAUNCH_NAME="${1:-iris_maze}"
shift
DIR="$(cd "$(dirname "$0")" && pwd)"

if [ "$(systemd-detect-virt 2>/dev/null || echo none)" != "none" ]; then
    DEFAULT_SOFTWARE_GL=1
else
    DEFAULT_SOFTWARE_GL=0
fi
SIM_SOFTWARE_GL="${SIM_SOFTWARE_GL:-$DEFAULT_SOFTWARE_GL}"
SIM_GUI_SOFTWARE_GL="${SIM_GUI_SOFTWARE_GL:-$DEFAULT_SOFTWARE_GL}"
SIM_RVIZ_SOFTWARE_GL="${SIM_RVIZ_SOFTWARE_GL:-0}"

"$DIR/stop_sim.sh" >/dev/null 2>&1
sleep 1

# Службові файли SITL (mav.parm, eeprom.bin, mav.tlog) лишаються тут, а не в проєкті
mkdir -p "$HOME/sim_run" && cd "$HOME/sim_run" || exit 1

source "$DIR/setup.sh" || exit 1

# Допоміжні процеси (вікно, RViz, SLAM) закриваються разом зі скриптом (Ctrl+C)
HELPER_PIDS=()
cleanup() {
    for pid in "${HELPER_PIDS[@]}"; do
        kill -INT "$pid" 2>/dev/null
    done
}
trap cleanup EXIT

# Запуск команди з потрібним режимом OpenGL: $1 = 1|0, далі команда
run_with_gl() {
    local software=$1
    shift
    if [ "$software" = "1" ]; then
        LIBGL_ALWAYS_SOFTWARE=1 "$@"
    else
        env -u LIBGL_ALWAYS_SOFTWARE "$@"
    fi
}

if [ "${SIM_GUI:-1}" = "1" ]; then
    run_with_gl "$SIM_GUI_SOFTWARE_GL" gz sim -v2 -g >/dev/null 2>&1 &
    HELPER_PIDS+=($!)
    # Камера вікна - згори на весь лабіринт (20 x 20 м, x вправо, y вгору).
    # Сервіс з'являється раніше за сцену, тому виклик повторюється
    if [ "$LAUNCH_NAME" = "iris_maze" ]; then
        (
            for _ in $(seq 60); do
                gz service -l 2>/dev/null | grep -q '^/gui/move_to/pose$' && break
                sleep 2
            done
            for _ in 1 2 3; do
                sleep 5
                gz service -s /gui/move_to/pose --reqtype gz.msgs.GUICamera \
                    --reptype gz.msgs.Boolean --timeout 2000 \
                    --req 'pose: {position: {x: 0, y: 0, z: 15},
                           orientation: {w: 0.5, x: -0.5, y: 0.5, z: 0.5}}'
            done
        ) >/dev/null 2>&1 &
    fi
fi

if [ "${SIM_SLAM:-1}" = "1" ] && ! ros2 pkg prefix slam_toolbox >/dev/null 2>&1; then
    echo "УВАГА: slam_toolbox не встановлено, SLAM вимкнено"
    echo "       (sudo apt install ros-humble-slam-toolbox)"
    SIM_SLAM=0
fi
if [ "${SIM_SLAM:-1}" = "1" ]; then
    ros2 launch fpv_coursework slam.launch.py > "$HOME/sim_run/slam.log" 2>&1 &
    HELPER_PIDS+=($!)
    echo "SLAM (slam_toolbox): журнал у ~/sim_run/slam.log"
fi

if [ "${SIM_RVIZ:-1}" = "1" ]; then
    RVIZ_CONFIG="$(ros2 pkg prefix fpv_coursework)/share/fpv_coursework/config/coursework.rviz"
    run_with_gl "$SIM_RVIZ_SOFTWARE_GL" rviz2 -d "$RVIZ_CONFIG" \
        --ros-args -p use_sim_time:=true >/dev/null 2>&1 &
    HELPER_PIDS+=($!)
fi

if [ "$SIM_SOFTWARE_GL" = "1" ]; then
    echo "Сервер Gazebo: програмний OpenGL (SIM_SOFTWARE_GL=0 щоб вимкнути)"
fi

# Типова точка старту для iris_maze, якщо x:=/y:= не задано явно
SPAWN_ARGS=()
if [ "$LAUNCH_NAME" = "iris_maze" ] && ! [[ " $* " =~ \ [xy]:= ]]; then
    SPAWN_ARGS=(x:=2.0 y:=4.5)
fi

# lidar_dim:=2: плаский LiDAR, тема /scan (LaserScan) для 2D-карти
run_with_gl "$SIM_SOFTWARE_GL" ros2 launch ardupilot_gz_bringup "${LAUNCH_NAME}.launch.py" \
    lidar_dim:=2 use_gz_sim_gui:=false rviz:=false "${SPAWN_ARGS[@]}" "$@"
