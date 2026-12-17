#!/bin/bash
# Зупинка всього, що запускає start_sim.sh: сам скрипт, ros2 launch, Gazebo, SITL
# (arducopter, MAVProxy), DDS-агент, міст і ретранслятор /tf, SLAM, RViz.
# Спершу SIGINT (ros2 launch коректно закриває свої процеси), далі SIGTERM, SIGKILL.
# Предки цього скрипта не зупиняються: start_sim.sh викликає його на початку,
# а оболонка, з якої його запущено, може мати в командному рядку назви процесів.
# QGroundControl закривайте вручну (щоб коректно зберегти журнали).
PATTERNS=(
    "^/bin/bash .*start_sim\.sh"
    "ros2 launch ardupilot_gz_bringup" "ros2 launch fpv_coursework slam"
    "gz sim" "sim_vehicle.py" "arducopter" "mavproxy" "micro_ros_agent" "micro-xrce-dds-agent"
    "parameter_bridge" "topic_tools/relay" "robot_state_publisher"
    "async_slam_toolbox_node" "rviz2"
)

ANCESTORS=" "
pid=$$
while [ -n "$pid" ] && [ "$pid" -gt 1 ]; do
    ANCESTORS+="$pid "
    pid=$(ps -o ppid= -p "$pid" | tr -d ' ')
done

targets() {
    for pattern in "${PATTERNS[@]}"; do
        pgrep -f -- "$pattern"
    done | sort -u | while read -r p; do
        [[ "$ANCESTORS" == *" $p "* ]] || echo "$p"
    done
}

for signal in INT TERM KILL; do
    pids=$(targets)
    [ -z "$pids" ] && break
    kill -"$signal" $pids 2>/dev/null
    for _ in $(seq 1 20); do   # до 5 с на завершення
        sleep 0.25
        [ -z "$(targets)" ] && break 2
    done
done

left=$(targets)
if [ -n "$left" ]; then
    echo "Не зупинено: $(echo $left)" >&2
    exit 1
fi
echo "Усі процеси симуляції зупинено."
