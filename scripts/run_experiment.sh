#!/bin/bash
# Один експериментальний політ за однакових умов (розділ 9 методички, Т2/Т5):
# свіжа симуляція (нова карта SLAM, дрон у типовому старті) -> місія -> зупинка.
#
#   ./scripts/run_experiment.sh РЕЖИМ НАЗВА [ще аргументи run_mission.sh]
#   ./scripts/run_experiment.sh until_stable T5_until_stable_1
#
# РЕЖИМ - згладжування: none | one_pass | until_stable.
# Результати: experiments/runs/НАЗВА.json (метрики) і НАЗВА.log (журнал).
# Симуляція без вікон (SIM_GUI=0 SIM_RVIZ=0), щоб умови (RTF) були однакові.
# Зведення: python3 scripts/collect_results.py
set -e
if [ $# -lt 2 ]; then sed -n '2,11p' "$0"; exit 1; fi
MODE=$1; NAME=$2; shift 2
SCRIPTS="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
RUNS="${RUNS_DIR:-$(dirname "$SCRIPTS")/experiments/runs}"  # RUNS_DIR - інша папка
mkdir -p "$RUNS"
SIM_LOG="$RUNS/$NAME.sim.log"

"$SCRIPTS/stop_sim.sh" >/dev/null 2>&1 || true
sleep 2
source "$SCRIPTS/setup.sh" >/dev/null
SIM_GUI=0 SIM_RVIZ=0 setsid "$SCRIPTS/start_sim.sh" > "$SIM_LOG" 2>&1 &
SIM_PID=$!
cleanup() {
    kill -INT -- "-$SIM_PID" 2>/dev/null || true
    sleep 3
    "$SCRIPTS/stop_sim.sh" >/dev/null 2>&1 || true
}
trap cleanup EXIT

echo "[$NAME] очікування симуляції..."
for _ in $(seq 1 60); do
    if timeout 5 ros2 topic echo --once /odometry --field pose.pose.position.x \
            >/dev/null 2>&1; then
        break
    fi
    sleep 3
done
sleep 5  # перші скани і карта SLAM
echo "[$NAME] місія, згладжування $MODE"
set +e
timeout -s INT 1500 "$SCRIPTS/run_mission.sh" smoothing:="$MODE" \
    results_file:="$RUNS/$NAME.json" "$@" > "$RUNS/$NAME.log" 2>&1
code=$?
set -e
grep -E "Route completed|Mission (completed|aborted)|Results saved" "$RUNS/$NAME.log" \
    | sed -E 's/^.*\]: //' || true
rm -f "$SIM_LOG"
echo "[$NAME] завершено (код $code)"
