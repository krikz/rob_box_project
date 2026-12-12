#!/usr/bin/env bash
# Стенд разворотов в HIL (#4377, #4475): таблица — по TURNS_REPS прогонов каждой сцены, затем сводка кода.
#
#   TURNS_OUT=<каталог> scripts/hil/turns/run_table.sh [сцена ...]
#     без аргументов — сцены таблицы §10.1: spin turn_out back_in turn90 door_turn
#
# HIL уже включён (scripts/hil/hil.sh on); выключает его тоже оператор. Сбой стенда (сим не поднялся,
# в result.json нет исхода) — не исход манёвра: такой прогон повторяется один раз и в сводку не идёт.
# Сводку печатает scripts/hil/turns/turn_summary.py: считает только то, что лежит в result.json.
set -uo pipefail
export MSYS_NO_PATHCONV=1 PYTHONIOENCODING=utf-8

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
: "${TURNS_OUT:?TURNS_OUT — каталог результатов на машине оператора}"
: "${TURNS_REPS:=3}"
: "${PY:=python}"
scenes=("$@")
if [ ${#scenes[@]} -eq 0 ]; then
    scenes=(spin turn_out back_in turn90 door_turn)
fi
py_path() { cygpath -m "$1" 2>/dev/null || printf '%s' "$1"; }

mkdir -p "$TURNS_OUT"
for scene in "${scenes[@]}"; do
    for rep in $(seq 1 "$TURNS_REPS"); do
        rc=0
        bash "$HERE/run_turn.sh" "$scene" "$rep" || rc=$?
        case "$rc" in
            0) ;;
            2 | 3 | 7)
                # HIL выключен, поднялся ros2-control робота или в графе второй контроллер: дальше нельзя.
                printf '[turns] %s %s: код %s — таблица остановлена\n' "$scene" "$rep" "$rc" | tee -a "$TURNS_OUT/table.log"
                exit "$rc" ;;
            *)
                printf '[turns] %s %s: сбой стенда (код %s) — один повтор\n' "$scene" "$rep" "$rc" | tee -a "$TURNS_OUT/table.log"
                rm -rf "$TURNS_OUT/${scene}_${rep}.failed"
                mv "$TURNS_OUT/${scene}_${rep}" "$TURNS_OUT/${scene}_${rep}.failed" 2>/dev/null || true
                rc=0
                bash "$HERE/run_turn.sh" "$scene" "$rep" || rc=$?
                if [ "$rc" -ne 0 ]; then
                    printf '[turns] %s %s: повтор тоже не прошёл (код %s) — прогона нет\n' "$scene" "$rep" "$rc" | tee -a "$TURNS_OUT/table.log"
                fi ;;
        esac
    done
done
"$PY" -X utf8 "$(py_path "$HERE/turn_summary.py")" "$(py_path "$TURNS_OUT")" | tee "$TURNS_OUT/summary.md"
