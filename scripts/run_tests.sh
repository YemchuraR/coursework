#!/bin/bash
# Усі автоматизовані тести однією командою (без симулятора):
#   модульні тести tests/ з покриттям власного коду + flake8/pep257 пакета
DIR="$(cd "$(dirname "$0")" && pwd)"
ROOT="$(dirname "$DIR")"
source "$DIR/setup.sh" >/dev/null || exit 1

cd "$ROOT" || exit 1
python3 -m pytest tests --cov=fpv_coursework --cov-report=term-missing "$@" || exit 1
cd "$ROOT/src/fpv_coursework" && python3 -m pytest -q test
