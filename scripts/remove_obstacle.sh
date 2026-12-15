#!/bin/bash
# Прибирає перешкоду, додану spawn_obstacle.sh.
#
#   ./scripts/remove_obstacle.sh [назва=obstacle] [світ=maze]
set -e
NAME=${1:-obstacle}; WORLD=${2:-maze}
[[ "$NAME" =~ ^[A-Za-z0-9_]+$ ]] || { echo "Назва: лише A-Z a-z 0-9 _" >&2; exit 1; }

REPLY=$(gz service -s "/world/$WORLD/remove" --reqtype gz.msgs.Entity \
    --reptype gz.msgs.Boolean --timeout 5000 \
    --req "name: \"$NAME\" type: MODEL" 2>&1)
if [[ "$REPLY" == *"data: true"* ]]; then
    echo "Перешкоду '$NAME' прибрано"
else
    echo "Не вдалося прибрати '$NAME': $REPLY" >&2
    exit 1
fi
