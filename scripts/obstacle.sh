#!/bin/bash
# Перешкода в запущеному Gazebo - вертикальний циліндр (видно 2D LiDAR на висоті польоту).
#
#   ./scripts/obstacle.sh add X Y [радіус=0.3] [назва=obstacle]   # поставити
#   ./scripts/obstacle.sh remove [назва=obstacle]                 # прибрати
#
# X, Y - координати світу Gazebo (м). Кілька перешкод - різні назви. Світ - WORLD (maze).
# Перевірити заздалегідь, чи маршрут лишається прохідним:
#   python3 scripts/check_route.py 2.0 4.5 --obstacle X Y [радіус]
set -e
usage() { sed -n '2,9p' "$0"; exit 1; }
WORLD=${WORLD:-maze}
CMD=$1; shift || usage

case "$CMD" in
    add)
        [ $# -ge 2 ] || usage
        X=$1; Y=$2; RADIUS=${3:-0.3}; NAME=${4:-obstacle}; HEIGHT=4.0
        for v in "$X" "$Y" "$RADIUS"; do
            [[ "$v" =~ ^-?[0-9]+([.][0-9]+)?$ ]] || { echo "Не число: $v" >&2; exit 1; }
        done
        ;;
    remove) NAME=${1:-obstacle} ;;
    *) usage ;;
esac
[[ "$NAME" =~ ^[A-Za-z0-9_]+$ ]] || { echo "Назва: лише A-Z a-z 0-9 _" >&2; exit 1; }

if [ "$CMD" = add ]; then
    GEOMETRY="<geometry><cylinder><radius>$RADIUS</radius><length>$HEIGHT</length></cylinder></geometry>"
    SDF="<sdf version='1.9'><model name='$NAME'><static>true</static>\
<pose>$X $Y $(awk "BEGIN {print $HEIGHT / 2}") 0 0 0</pose><link name='link'>\
<collision name='collision'>$GEOMETRY</collision>\
<visual name='visual'>$GEOMETRY<material><ambient>0.8 0.1 0.1 1</ambient>\
<diffuse>0.8 0.1 0.1 1</diffuse></material></visual></link></model></sdf>"
    REPLY=$(gz service -s "/world/$WORLD/create" --reqtype gz.msgs.EntityFactory \
        --reptype gz.msgs.Boolean --timeout 5000 \
        --req "sdf: \"$SDF\" allow_renaming: false" 2>&1) || true
    DONE="Перешкода '$NAME': циліндр R=$RADIUS м у ($X; $Y)"
    FAIL="Не вдалося створити '$NAME' (світ '$WORLD' запущено? така назва вже є?)"
else
    REPLY=$(gz service -s "/world/$WORLD/remove" --reqtype gz.msgs.Entity \
        --reptype gz.msgs.Boolean --timeout 5000 \
        --req "name: \"$NAME\" type: MODEL" 2>&1) || true
    DONE="Перешкоду '$NAME' прибрано"
    FAIL="Не вдалося прибрати '$NAME' (світ '$WORLD' запущено? така назва є?)"
fi
if [[ "$REPLY" == *"data: true"* ]]; then
    echo "$DONE"
else
    echo "$FAIL: $REPLY" >&2
    exit 1
fi
