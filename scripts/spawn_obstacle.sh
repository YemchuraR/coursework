#!/bin/bash
# Додає в запущений Gazebo перешкоду - вертикальний циліндр (видно 2D LiDAR на висоті польоту).
#
#   ./scripts/spawn_obstacle.sh X Y [радіус=0.3] [назва=obstacle] [світ=maze]
#
# X, Y - координати світу Gazebo (м). Кілька перешкод - різні назви.
# Прибрати: ./scripts/remove_obstacle.sh [назва]
# Перевірити заздалегідь, чи маршрут лишається прохідним:
#   python3 scripts/check_route_world.py 2.0 4.5 --obstacle X Y [радіус]
set -e

if [ $# -lt 2 ]; then
    sed -n '2,9p' "$0"
    exit 1
fi
X=$1; Y=$2; RADIUS=${3:-0.3}; NAME=${4:-obstacle}; WORLD=${5:-maze}
HEIGHT=4.0

for v in "$X" "$Y" "$RADIUS"; do
    [[ "$v" =~ ^-?[0-9]+([.][0-9]+)?$ ]] || { echo "Не число: $v" >&2; exit 1; }
done
[[ "$NAME" =~ ^[A-Za-z0-9_]+$ ]] || { echo "Назва: лише A-Z a-z 0-9 _" >&2; exit 1; }

GEOMETRY="<geometry><cylinder><radius>$RADIUS</radius><length>$HEIGHT</length></cylinder></geometry>"
SDF="<sdf version='1.9'><model name='$NAME'><static>true</static>\
<pose>$X $Y $(awk "BEGIN {print $HEIGHT / 2}") 0 0 0</pose><link name='link'>\
<collision name='collision'>$GEOMETRY</collision>\
<visual name='visual'>$GEOMETRY<material><ambient>0.8 0.1 0.1 1</ambient>\
<diffuse>0.8 0.1 0.1 1</diffuse></material></visual></link></model></sdf>"

REPLY=$(gz service -s "/world/$WORLD/create" --reqtype gz.msgs.EntityFactory \
    --reptype gz.msgs.Boolean --timeout 5000 \
    --req "sdf: \"$SDF\" allow_renaming: false" 2>&1)
if [[ "$REPLY" == *"data: true"* ]]; then
    echo "Перешкода '$NAME': циліндр R=$RADIUS м у ($X; $Y)"
else
    echo "Не вдалося створити '$NAME' (світ '$WORLD' запущено? така назва вже є?): $REPLY" >&2
    exit 1
fi
