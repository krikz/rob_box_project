#!/bin/bash
# Слежение за человеком в чистом симе (#6080): насколько робот отстаёт на разных скоростях и где встаёт перед
# человеком. Gazebo, rtabmap и Nav2 на одной amd64-машине, с конфигами робота (docker/sim/compose.yaml).
#
# Из корня чекаута, образ собран (docker build -f docker/sim/Dockerfile -t rob_box_sim:local .):
#   SIM_DRI_CARD=/dev/dri/card1 docker/sim/run_follow_bench.sh       все сцены и скорости, в конце таблицы
#   … docker/sim/run_follow_bench.sh one doors 0.15 0.25 1           один прогон: сцена, робот, человек, повтор
#   … docker/sim/run_follow_bench.sh one doors 0.15 0.25 1 noisy     он же с шумной камерой
#   … docker/sim/run_follow_bench.sh brake                           торможение сторожа перед стоящим человеком
#
# Каждый прогон — чистый стек на готовой карте мира; карта снимается один раз (maps/<мир>.db). Прогон, у которого есть
# run.json, пропускается: прерванную матрицу продолжает та же команда.
#
# Переменные (кроме SIM_IMAGE, SIM_DRI_* из compose.yaml):
#   FOLLOW_OUT      каталог прогонов              (docker/sim/follow)
#   FOLLOW_SCENES   сцены scenarios/follow.yaml   (doors corner back room)
#   FOLLOW_ROBOT    скорости робота, м/с          (0.15 0.25 0.4)
#   FOLLOW_PERSON   скорости человека, м/с        (0.25 0.5)
#   FOLLOW_CAMERA   камеры: exact — без ошибок, noisy — с шумом и провалами, как на роботе (exact)
#   FOLLOW_REPEAT   сколько раз каждое сочетание  (3)
#   SIM_PROJECT     compose-проект                (rob_box_sim_follow)
#   SIM_PREFIX      префикс контейнеров           (rob-box-sim-follow)
#   SIM_UP_TIMEOUT  сколько ждать nav2, с         (240)
set -euo pipefail

here="$(cd "$(dirname "$0")" && pwd)"
repo="$(cd "$here/../.." && pwd)"
root="${FOLLOW_OUT:-$here/follow}"
mkdir -p "$root/maps"
root="$(cd "$root" && pwd)"
project="${SIM_PROJECT:-rob_box_sim_follow}"
export SIM_PREFIX="${SIM_PREFIX:-rob-box-sim-follow}"
export SIM_UID="${SIM_UID:-$(id -u)}" SIM_GID="${SIM_GID:-$(id -g)}"
compose=(-f "$here/compose.yaml" -f "$here/compose.follow.yaml")
runner=follow
runner_path=/follow
# shellcheck source=docker/sim/stand_lib.sh
source "$here/stand_lib.sh"

world_of() {  # <сцена>
    local world
    world="$(sed -n "s/^  $1: {world: \([^,]*\),.*/\1/p" "$repo/src/rob_box_sim/scenarios/follow.yaml")"
    [ -n "$world" ] || die "сцены $1 нет в src/rob_box_sim/scenarios/follow.yaml"
    echo "$world"
}

# Оверлей скорости Nav2; у 0.15 его нет — это скорость робота.
overlay_of() {  # <скорость робота>
    case "$1" in
        0.15) ;;
        0.25) echo /config/nav2/speed_025.yaml ;;
        0.4) echo /config/nav2/speed_follow_040.yaml ;;  # быстрее только «за мной»
        *) die "у Nav2 нет оверлея на $1 м/с (есть 0.15, 0.25, 0.4)" ;;
    esac
}

# Свой каталог и чистый проект; дальше стек гасится при любом исходе.
open_run() {  # <каталог> <мир>
    out="$root/$1"
    mkdir -p "$out/maps" "$out/logs"
    export SIM_RESULTS_DIR="$out" SIM_WORLD="$2"
    trap 'save_logs; down' EXIT
    down
}

# Карта мира без человека: проезд туда и обратно.
map_world() {  # <мир>
    open_run "map_$1" "$1"
    up mapping
    in_stand python3 -u -m rob_box_sim.nav_bench --world "$1" --scenarios /follow/scenarios/mapping.yaml \
        --out /results 2>&1 | quiet > "$out/bench.log" || die "картография упала ($out/bench.log)"
    if grep '^\[bench\] {' "$out/bench.log" | grep -v '"status": "SUCCEEDED"' > /dev/null; then
        die "картография не доехала до конца ($out/bench.log)"
    fi
    save_map
    mv "$out/maps/rtabmap.db" "$root/maps/$1.db"
}

# Отдельный процесс: сбой картографии или прогона остаётся в нём, вместе с его стеком.
again() { bash "$here/run_follow_bench.sh" "$@"; }
need_map() { [ -s "$root/maps/$1.db" ] || again map "$1"; }  # <мир>

# Замер rob_box_sim.follow_bench на готовой карте; человек стоит там, откуда начинаются маршруты сцен.
measure() {  # <run|brake> [его параметры]
    rm -f "$out/$1.json"
    cp "$root/maps/$SIM_WORLD.db" "$out/maps/rtabmap.db"
    export SIM_PERSON=1.5,0
    up localization
    seat_robot
    in_stand python3 -u -m rob_box_sim.follow_bench "$@" 2>&1 | quiet > "$out/bench.log" \
        || { tail -n 5 "$out/bench.log" >&2; die "замер упал ($out/bench.log)"; }
    local dead
    dead="$(fallen)"
    if [ -n "$dead" ]; then
        mv "$out/$1.json" "$out/$1.fallen.json"
        die "за прогон упали: $dead — числа не робота ($out/logs)"
    fi
    grep '^\[follow\] ' "$out/bench.log"
}

# Имя прогона; точная камера в нём не названа.
name_of() {  # <сцена> <робот> <человек> <повтор> <камера>
    case "$5" in
        exact) echo "$1_r$2_p$3_$4" ;;
        noisy) echo "$1_r$2_p$3_noisy_$4" ;;
        *) die "камеры $5 нет (есть exact, noisy)" ;;
    esac
}

# Повтор — ещё и зерно шумной камеры: какие кадры она пропустит.
follow_one() {  # <сцена> <робот> <человек> <повтор> [камера]
    local world overlay name camera="${5:-exact}"
    world="$(world_of "$1")"
    overlay="$(overlay_of "$2")"
    name="$(name_of "${@:1:4}" "$camera")"
    need_map "$world"
    open_run "$name" "$world"
    export SIM_SPEED_OVERLAY="$overlay"
    measure run --scene "$1" --robot "$2" --person "$3" --camera "$camera" --seed "$4"
}

# Повтор — внешний цикл: прерванная матрица — это все сочетания по разу, а не одно трижды.
follow_all() {
    local scenes="${FOLLOW_SCENES:-doors corner back room}" scene world robot person camera n name failed=()
    for scene in $scenes; do
        world="$(world_of "$scene")"
        need_map "$world"
    done
    for n in $(seq 1 "${FOLLOW_REPEAT:-3}"); do
        for scene in $scenes; do
            for robot in ${FOLLOW_ROBOT:-0.15 0.25 0.4}; do
                for person in ${FOLLOW_PERSON:-0.25 0.5}; do
                    for camera in ${FOLLOW_CAMERA:-exact}; do
                        name="$(name_of "$scene" "$robot" "$person" "$n" "$camera")"
                        [ ! -s "$root/$name/run.json" ] || continue
                        again one "$scene" "$robot" "$person" "$n" "$camera" || failed+=("$name")
                    done
                done
            done
        done
    done
    PYTHONPATH="$repo/src/rob_box_sim" python3 -m rob_box_sim.follow_metrics "$root" | tee "$root/report.md"
    [ "${#failed[@]}" -eq 0 ] || die "не вышли прогоны: ${failed[*]}"
}

take_lock "$root/.$project.lock" "замер слежения"
case "${1:-all}:$#" in
    all:0) follow_all ;;
    one:5 | one:6) follow_one "${@:2}" ;;
    brake:1)
        need_map polygon
        open_run brake polygon
        measure brake
        ;;
    map:2) map_world "$2" ;;
    *) die "usage: $0 [one <сцена> <робот> <человек> <повтор> [камера] | brake | map <мир>]" ;;
esac
