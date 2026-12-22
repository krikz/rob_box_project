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
phase=start

dc() { docker compose -p "$project" -f "$here/compose.yaml" -f "$here/compose.depot.yaml" "$@"; }
stamp() { date -u +%FT%TZ; }
die() { echo "❌ $*" >&2; exit 1; }
quiet() { grep --line-buffered -v -i -E 'zenoh|^\s*$' || true; }

# Второй прогон с тем же проектом снёс бы стек первого: down ниже чистит то, что осталось от убитого прогона.
exec 9> "$root/.$project.lock"
flock -n 9 || die "в проекте $project обход уже идёт (рядом — с другими SIM_PROJECT и SIM_PREFIX)"

# Журналы фазы. Контейнера уже нет — записанное раньше не трогаем: ошибка после down зовёт save_logs второй раз.
save_logs() {
    for service in gazebo rtabmap nav2 followpath-watchdog proximity-guard twist-mux; do
        docker inspect "$SIM_PREFIX-$service" > /dev/null 2>&1 || continue
        docker logs -t "$SIM_PREFIX-$service" > "$out/logs/$phase-$service.log" 2>&1 || true
    done
}

# Только свой проект: рядом на машине могут идти другие стенды.
down() { dc --profile bench down -v --remove-orphans > /dev/null 2>&1 || true; }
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

# Службы стека, которые уже не работают. Nav2 healthy ещё не значит, что стек цел: без followpath-watchdog нет
# финального подъезда к цели (YawAtGoal) и сторожа сирот, без proximity-guard — стопа у препятствия. Робот так не ездит.
fallen() { dc ps -a --status exited --status dead --services 2> /dev/null | paste -sd ' '; }

# Команда в сервисе coverage; rob_box_sim — из чекаута: /ws/install образа стоит в PYTHONPATH впереди, пока не
# отработал вход контейнера.
in_coverage() {
    # shellcheck disable=SC2016
    dc run --rm --no-deps -T --name "$SIM_PREFIX-coverage" coverage /ros_scripts/ros_with_namespace.sh \
        bash -c 'PYTHONPATH=/cov:$PYTHONPATH exec "$@"' _ "$@"
}

up() {  # <mapping|localization>
    phase="$1"
    echo "=== $phase ($(stamp)) → $out"
    SIM_RTABMAP_MODE="$phase" dc up -d --no-build > "$out/logs/$phase-up.log" 2>&1 \
        || { tail -n 20 "$out/logs/$phase-up.log" >&2; die "стек не поднялся ($out/logs/$phase-up.log)"; }
    local dead health
    for _ in $(seq 1 "$(( ${SIM_UP_TIMEOUT:-240} / 5 ))"); do
        dead="$(fallen)"
        [ -z "$dead" ] || die "стек не цел, упали: $dead (журналы — $out/logs)"
        health="$(docker inspect -f '{{.State.Health.Status}}' "$SIM_PREFIX-nav2" 2>/dev/null || true)"
        [ "$health" != healthy ] || return 0
        sleep 5
    done
    dc ps -a
    die "nav2 не стал healthy за ${SIM_UP_TIMEOUT:-240} с (журналы — $out/logs)"
}

map_depot() {
    up mapping
    in_coverage python3 -u /hil_video/route.py 2>&1 | quiet > "$out/map.log" || true
    grep 'ПРИЁМКА' "$out/map.log" || die "картография не доехала до конца ($out/map.log)"
    docker stop -t 150 "$SIM_PREFIX-rtabmap" > /dev/null  # базу rtabmap пишет при остановке
    save_logs
    down
    [ -s "$out/maps/rtabmap.db" ] || die "rtabmap не записал базу ($out/logs/mapping-rtabmap.log)"
}

# В localization стоящий робот карты не получает, пока rtabmap не знает позы. На роботе позу шлёт pose_keeper, здесь
# она известна: спавн (0, 0, 0) — начало карты.
seat_robot() {
    in_coverage /ros_scripts/ros_tool.sh -t 30 ros2 topic pub --once -w 1 /rtabmap/initialpose \
        geometry_msgs/msg/PoseWithCovarianceStamped \
        '{header: {frame_id: map}, pose: {pose: {orientation: {w: 1.0}}}}' > /dev/null 2>&1 || true
    for _ in $(seq 1 12); do
        sleep 5
        # grep без -q: с pipefail ранний выход grep обрывает docker logs, и найденная строка читается как «нет».
        if docker logs "$SIM_PREFIX-nav2" 2>&1 | grep -a 'StaticLayer: Resizing' > /dev/null; then return 0; fi
    done
    die "Nav2 не получил карту из базы ($out/logs)"
}

# Обход кончен, а зазоры по всему складу считаются минутами: Gazebo на это время гасим, остальное без него стоит.
report() {
    docker stop "$SIM_PREFIX-gazebo" > /dev/null
    # shellcheck disable=SC2016
    in_coverage bash -c 'set -- $DEPOT_POSE; exec python3 -m rob_box_sim.mesh_clearance /fuel/Depot_vid \
        /sim_video/coverage.log --pose "$1" "$2" "$6" --out /sim_video/clearance.json' 2> "$out/logs/clearance.log" \
        | quiet | tail -n 1 > "$out/clearance.txt" || echo "⚠️  зазоры не посчитались ($out/logs/clearance.log)"
    in_coverage python3 -m rob_box_sim.coverage_anim /sim_video/coverage/plan_map.npz /sim_video/coverage.log \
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
in_coverage python3 -u /hil_video/coverage_run.py --out /sim_video/coverage "$@" 2>&1 | quiet > "$out/coverage.log" \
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
