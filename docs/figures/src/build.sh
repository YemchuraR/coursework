#!/bin/bash
# Перегенерація ілюстрацій docs/figures/ (без симуляції): схеми Graphviz, карти, вивід тестів.
#   ./docs/figures/src/build.sh
set -e
SRC="$(cd "$(dirname "$0")" && pwd)"
FIG="$(dirname "$SRC")"
ROOT="$(dirname "$(dirname "$FIG")")"
for f in "$SRC"/*.dot; do
    name=$(basename "$f" .dot)
    [ "$name" = frames ] || dot -Tpng -Gdpi=200 "$f" -o "$FIG/$name.png"
done
python3 "$SRC/make_maps.py"
"$ROOT/scripts/run_tests.sh" > "$FIG/tests_output.txt" 2>&1
python3 "$SRC/text_to_png.py" "$FIG/tests_output.txt" "$FIG/09_tests_coverage.png"
python3 "$SRC/text_to_png.py" "$FIG/t1_check_system.txt" "$FIG/10_t1_check_system.png"
echo "Готово: $FIG"
