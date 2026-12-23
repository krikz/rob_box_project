#!/bin/bash
# Обход склада Depot «пылесосом» одной командой (#4560, #4607): карта → обход → отчёт. Без робота и без стенда HIL —
# Gazebo, rtabmap и Nav2 на одной amd64-машине, с конфигами робота (docker/sim/compose.yaml).
#
# Из корня чекаута, образ собран (docker build -f docker/sim/Dockerfile -t rob_box_sim:local .):
#   SIM_DRI_CARD=/dev/dri/card1 docker/sim/run_coverage.sh
# Аргументы уходят в scripts/hil/video/coverage_run.py: --plan-only, --max-poses 40, --perimeter …
#
#   1. Картография: rtabmap с пустой базой, route.py по depot_map.goals.yaml → maps/rtabmap.db.
#   2. Обход: новый стек в localization на этой базе, coverage_run.py → coverage.log, coverage/.
#   3. Отчёт: summary.txt (план и итог, зазор до предметов склада), clearance.json, run.gif, logs/.
#
# Остановить с итогом по пройденному: docker kill -s INT <SIM_PREFIX>-coverage
#
# Переменные (кроме SIM_IMAGE, SIM_DRI_* из compose.yaml):
#   SIM_COVERAGE_OUT    каталог прогонов             (docker/sim/coverage)
#   SIM_COVERAGE_LABEL  каталог этого прогона в нём  (время старта, UTC)
#   SIM_COVERAGE_MAP    готовая база rtabmap: фаза 1 не нужна, обход сразу по ней
#   SIM_DEPOT_FUEL      каталог модели Depot         ($SIM_COVERAGE_OUT/fuel; скачивается один раз, 82 МБ)
#   SIM_SPEED_OVERLAY   /config/nav2/speed_025.yaml — ехать 0.25 м/с (пусто — 0.15)
#   SIM_PROJECT         compose-проект               (rob_box_sim_coverage)
#   SIM_PREFIX          префикс контейнеров          (rob-box-sim-coverage)
#   SIM_UP_TIMEOUT      сколько ждать nav2, с        (240)
set -euo pipefail

here="$(cd "$(dirname "$0")" && pwd)"
repo="$(cd "$here/../.." && pwd)"
root="${SIM_COVERAGE_OUT:-$here/coverage}"
label="${SIM_COVERAGE_LABEL:-$(date -u +%Y%m%dT%H%M%SZ)}"
project="${SIM_PROJECT:-rob_box_sim_coverage}"
fuel="${SIM_DEPOT_FUEL:-$root/fuel}"
export SIM_PREFIX="${SIM_PREFIX:-rob-box-sim-coverage}"
export SIM_UID="${SIM_UID:-$(id -u)}" SIM_GID="${SIM_GID:-$(id -g)}"
mkdir -p "$fuel" "$root/$label/world" "$root/$label/maps" "$root/$label/logs"
out="$(cd "$root/$label" && pwd)"
fuel="$(cd "$fuel" && pwd)"
export SIM_COVERAGE_DIR="$out" SIM_DEPOT_FUEL="$fuel" SIM_RESULTS_DIR="$out"
compose=(-f "$here/compose.yaml" -f "$here/compose.depot.yaml")
runner=coverage
runner_path=/cov
# shellcheck source=docker/sim/stand_lib.sh
source "$here/stand_lib.sh"

take_lock "$root/.$project.lock" обход
trap 'save_logs; down' EXIT

fetch_depot() {
    [ ! -f "$fuel/Depot_vid/model.sdf" ] || return 0
    if [ ! -f "$fuel/Depot/model.sdf" ]; then
        echo "Depot из Fuel (Open Robotics, CC-BY 4.0) → $fuel"
        mkdir -p "$fuel/Depot"
        curl -fsSL -m 600 -o "$fuel/Depot.zip" https://fuel.gazebosim.org/1.0/OpenRobotics/models/Depot/6/Depot.zip
        unzip -oq "$fuel/Depot.zip" -d "$fuel/Depot"
        rm "$fuel/Depot.zip"
    fi
    python3 "$repo/scripts/hil/video/trim_depot.py" "$fuel"
}

map_depot() {
    up mapping
    in_stand python3 -u /hil_video/route.py 2>&1 | quiet > "$out/map.log" || true
    grep 'ПРИЁМКА' "$out/map.log" || die "картография не доехала до конца ($out/map.log)"
    save_map
}

# Обход кончен, а зазоры по всему складу считаются минутами: Gazebo на это время гасим, остальное без него стоит.
report() {
    docker stop "$SIM_PREFIX-gazebo" > /dev/null
    # shellcheck disable=SC2016
    in_stand bash -c 'set -- $DEPOT_POSE; exec python3 -m rob_box_sim.mesh_clearance /fuel/Depot_vid \
        /sim_video/coverage.log --pose "$1" "$2" "$6" --out /sim_video/clearance.json' 2> "$out/logs/clearance.log" \
        | quiet | tail -n 1 > "$out/clearance.txt" || echo "⚠️  зазоры не посчитались ($out/logs/clearance.log)"
    in_stand python3 -m rob_box_sim.coverage_anim /sim_video/coverage/plan_map.npz /sim_video/coverage.log \
        /sim_video/run.gif --plan /sim_video/coverage/plan.json --title Depot > "$out/logs/anim.log" 2>&1 \
        || echo "⚠️  гифка не собралась ($out/logs/anim.log)"
}

plan_only=0
for arg in "$@"; do
    case "$arg" in
        --plan-only) plan_only=1 ;;
        # Путь у стены — FollowPath без родительской цели: сторож сирот (#6753) гасит такой через orphan_timeout_s.
        --perimeter | --perimeter-only) export SIM_ORPHAN_TIMEOUT_S="${SIM_ORPHAN_TIMEOUT_S:-600.0}" ;;
    esac
done

fetch_depot
down
if [ -n "${SIM_COVERAGE_MAP:-}" ]; then
    cp "$SIM_COVERAGE_MAP" "$out/maps/rtabmap.db"
else
    map_depot
fi

up localization
seat_robot
in_stand python3 -u /hil_video/coverage_run.py --out /sim_video/coverage "$@" 2>&1 | quiet > "$out/coverage.log" \
    || { tail -n 5 "$out/coverage.log" >&2; die "обход упал ($out/coverage.log)"; }
dead="$(fallen)"
if [ "$plan_only" = 0 ]; then
    grep ' COVERAGE_DONE ' "$out/coverage.log" > /dev/null || die "обход оборвался без итога ($out/coverage.log)"
    report
fi
grep -E ' (PLAN axis|PERIMETER_PLAN|PERIMETER_DONE|COVERAGE_DONE)' "$out/coverage.log" > "$out/summary.txt"
if [ "$plan_only" = 0 ]; then cat "$out/clearance.txt" >> "$out/summary.txt"; fi
[ -z "$dead" ] || echo "⚠️  за обход упали: $dead — числа не робота (журналы — $out/logs)" >> "$out/summary.txt"
echo "=== итог ($(stamp)) → $out"
cat "$out/summary.txt"
