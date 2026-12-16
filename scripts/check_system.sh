#!/bin/bash
# Тест Т1: перевірка готовності симуляції до місії.
# Запускати в окремому терміналі, коли start_sim.sh уже працює.
# SIM_SLAM=0 - не перевіряти карту і map -> odom.

DIR="$(cd "$(dirname "$0")" && pwd)"
source "$DIR/setup.sh" >/dev/null || exit 1

TOPICS=(/ap/v1/status /ap/v1/cmd_vel /odometry /scan /tf /tf_static /clock)
SERVICES=(/ap/v1/prearm_check /ap/v1/mode_switch /ap/v1/arm_motors /ap/v1/experimental/takeoff)
DATA_TOPICS=(/ap/v1/status /odometry /scan /tf)

FAILED=0
ok()   { echo "  [OK]      $1"; }
miss() { echo "  [MISSING] $1"; FAILED=1; }

echo "Теми:"
TOPIC_LIST=$(ros2 topic list)
for t in "${TOPICS[@]}"; do
    grep -qx "$t" <<<"$TOPIC_LIST" && ok "$t" || miss "$t"
done

echo "Сервіси:"
SERVICE_LIST=$(ros2 service list)
for s in "${SERVICES[@]}"; do
    grep -qx "$s" <<<"$SERVICE_LIST" && ok "$s" || miss "$s"
done

echo "Дані (одне повідомлення за 10 с):"
for t in "${DATA_TOPICS[@]}"; do
    if timeout 10 ros2 topic echo --once "$t" >/dev/null 2>&1; then
        ok "$t"
    else
        miss "$t (немає повідомлень)"
    fi
done

if [ "${SIM_SLAM:-1}" = "1" ]; then
    echo "SLAM:"
    MAP_INFO=$(timeout 15 ros2 topic echo --once --qos-durability transient_local \
        --field info /map 2>/dev/null)
    if [ -n "$MAP_INFO" ]; then
        W=$(grep -m1 "width" <<<"$MAP_INFO" | awk '{print $2}')
        H=$(grep -m1 "height" <<<"$MAP_INFO" | awk '{print $2}')
        ok "/map: ${W}x${H} клітинок"
    else
        miss "/map (немає карти; SLAM запущено? див. ~/sim_run/slam.log)"
    fi
fi

echo "LiDAR і TF:"
while read -r status rest; do
    [ "$status" = "OK" ] && ok "$rest" || miss "$rest"
done < <(python3 "$DIR/check_sensors.py")

echo
if [ $FAILED -eq 0 ]; then
    echo "Т1: система готова до виконання місії"
else
    echo "Т1: є проблеми, див. [MISSING] вище"
fi
exit $FAILED
