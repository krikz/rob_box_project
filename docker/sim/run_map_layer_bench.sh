#!/bin/bash
# Слой карты в чистом симе (#4369, ADR-0169 §7.2): находит ли робот предметы в кабинетах, помнит ли их после
# перезапуска, замечает ли перестановку, молчит ли, когда сам не знает, где он, и подъезжает ли к предмету по слову.
# Gazebo, rtabmap, Nav2 и узел слоя на одной amd64-машине, с конфигами робота (docker/sim/compose.yaml).
#
# Из корня чекаута, образ собран (docker build -f docker/sim/Dockerfile -t rob_box_sim:local .):
#   SIM_DRI_CARD=/dev/dri/card1 docker/sim/run_map_layer_bench.sh       карта, если её нет, проезды, поездки, таблицы
#   … docker/sim/run_map_layer_bench.sh trips                           одни поездки: карта и слой — с прошлого прогона
#   … docker/sim/run_map_layer_bench.sh patrol                          «обойди дом»: тул patrol по той же карте
#   … docker/sim/run_map_layer_bench.sh map                             снять карту этажа заново
#   … docker/sim/run_map_layer_bench.sh rooms                           съёмка, на которой комнаты называют по дороге
#
# Карта этажа остаётся в building.db. Проезды идут подряд на одной её копии и с одним слоем, стек между ними — как
# робот между включениями:
#   включение 1   S1 — все кабинеты;
#   включение 2   S2 — они же после перезапуска; S4 — робота перенесли в другой кабинет, а он об этом не знает;
#   включение 3   S3 — мебель переставили, три проезда.
# Поездки (S5) — отдельным включением, со слоем, каким он был после S2: мебель ещё на своих местах. Слой этот лежит
# рядом с картой, в layer/. Возит робота его же тул go_to_map_item (rob_box_sim.map_item_trips).
# Обход слоя не касается, ему нужны только карта и тулы: пять мест у входа, на каждом круг из шести снимков, и назад
# (rob_box_sim.patrol_ride, планки - там же).
# Съёмка с названиями комнат - свой прогон: точку ставит тул save_waypoint посреди съёмки, на место её переставляет
# finish_mapping (rob_box_sim.name_rooms_ride). Готовую карту этажа она не трогает.
#
# Переменные (кроме SIM_IMAGE, SIM_DRI_* из compose.yaml):
#   MAP_LAYER_OUT   каталог карты и прогонов      (docker/sim/map_layer)
#   SIM_CORE_DIR    чекаут rob_box_dialog_core    (скачать тот же, что в образе узла слоя на роботе)
#   SIM_PROJECT     compose-проект                (rob_box_sim_map_layer)
#   SIM_PREFIX      префикс контейнеров           (rob-box-sim-map-layer)
#   SIM_UP_TIMEOUT  сколько ждать nav2, с         (240)
# На хосте нужен python3 с numpy: им считается таблица.
set -euo pipefail

here="$(cd "$(dirname "$0")" && pwd)"
repo="$(cd "$here/../.." && pwd)"
root="${MAP_LAYER_OUT:-$here/map_layer}"
mkdir -p "$root"
root="$(cd "$root" && pwd)"
project="${SIM_PROJECT:-rob_box_sim_map_layer}"
export SIM_PREFIX="${SIM_PREFIX:-rob-box-sim-map-layer}"
export SIM_UID="${SIM_UID:-$(id -u)}" SIM_GID="${SIM_GID:-$(id -g)}"
export SIM_WORLD=building
compose=(-f "$here/compose.yaml" -f "$here/compose.map_layer.yaml")
runner=lap
runner_path=/lap
# shellcheck source=docker/sim/stand_lib.sh
source "$here/stand_lib.sh"

# rob_box_core — тот, на котором узел слоя работает на роботе. Наполовину скачанный каталог за готовый не сойдёт.
need_core() {
    local image=docker/main/perception/Dockerfile pin fresh
    if [ -z "${SIM_CORE_DIR:-}" ]; then
        pin="$(grep -m 1 -oE 'rob_box_dialog_core@[A-Za-z0-9._-]+' "$repo/$image")" || die "в $image нет версии ядра"
        pin="${pin#*@}"
        SIM_CORE_DIR="$root/core/$pin"
        if [ ! -d "$SIM_CORE_DIR" ]; then
            mkdir -p "$root/core"
            fresh="$(mktemp -d "$root/core/.fresh.XXXXXX")"
            curl -fsSL "https://github.com/krikz/rob_box_dialog_core/archive/refs/tags/$pin.tar.gz" \
                | tar -xz --strip-components=1 -C "$fresh" || die "ядро диалога $pin не скачалось"
            mv "$fresh" "$SIM_CORE_DIR"
        fi
    fi
    [ -d "$SIM_CORE_DIR/src/rob_box_core" ] || die "нет $SIM_CORE_DIR/src/rob_box_core"
    export SIM_CORE_DIR
}

# Код чекаута без ROS, на хосте.
on_host() {
    local src="$repo/src"
    PYTHONPATH="$src/rob_box_sim:$src/rob_box_perception:$src/rob_box_nav_common:$SIM_CORE_DIR/src/rob_box_core" \
        python3 "$@"
}

# Свой каталог и чистый проект; дальше стек гасится при любом исходе.
open_run() {  # <каталог>
    out="$root/$1"
    rm -rf "$out"
    mkdir -p "$out"/{maps,logs,layer}
    export SIM_RESULTS_DIR="$out"
    trap 'save_logs; down' EXIT
    down
}

# Карта этажа: проезд по кабинетам, пока rtabmap её снимает.
map_floor() {
    open_run map
    up mapping
    in_stand python3 -u -m rob_box_sim.map_layer_bench map 2>&1 | quiet > "$out/bench.log" \
        || { tail -n 5 "$out/bench.log" >&2; die "съёмка карты не доехала до конца ($out/bench.log)"; }
    save_map
    mv "$out/maps/rtabmap.db" "$root/building.db"
}

# Робот включился: карта и слой — те, что остались с прошлого раза, стоит он на старте.
turn_on() {  # <включение>
    up localization "$1"
    seat_robot
}

turn_off() {
    save_logs
    down
}

# Одна езда стенда: запись — $out/<имя>.json, журнал — $out/logs/<имя>.log.
ride() {  # <имя> <модуль rob_box_sim и его слова>
    local name="$1" dead
    shift
    echo "=== $name ($(stamp))"
    in_stand python3 -u -m "$@" --out "/results/$name.json" 2>&1 \
        | quiet > "$out/logs/$name.log" \
        || { tail -n 5 "$out/logs/$name.log" >&2; die "езда $name сорвалась ($out/logs/$name.log)"; }
    dead="$(fallen)"
    if [ -n "$dead" ]; then
        mv "$out/$name.json" "$out/$name.fallen"
        die "за езду $name упали: $dead — числа не робота ($out/logs)"
    fi
}

# Проезд сценария. Его номер — ещё и зерно ошибок детектора.
lap() {  # <номер> <сценарий>
    ride "$1-${2,,}" rob_box_sim.map_layer_bench lap "$2" --seed "$1"
}

# Таблица прогона и приговор.
judge() {
    on_host -m rob_box_sim.map_layer_metrics "$out" | tee "$out/report.md" || die "взяты не все планки ADR-0169 §7.2"
}

# Перенести робота туда, откуда начинается S4.
carry_away() {
    local place
    place="$(on_host -c '
from rob_box_sim.map_layer_scene import RIDES
to = RIDES["S4"].carried_to
print(to.x, to.y, to.yaw)')"
    # shellcheck disable=SC2086  # x, y и yaw — три слова
    bash "$here/teleport.sh" "$SIM_PREFIX-gazebo" "$SIM_WORLD" $place > "$out/logs/teleport.log" 2>&1 \
        || die "робота не перенести ($out/logs/teleport.log)"
}

all_laps() {
    [ -s "$root/building.db" ] || map_floor
    open_run laps
    cp "$root/building.db" "$out/maps/rtabmap.db"
    turn_on on-1
    lap 1 S1
    turn_off
    turn_on on-2
    lap 2 S2
    rm -rf "$root/layer"
    cp -r "$out/layer" "$root/layer"
    carry_away
    lap 3 S4
    turn_off
    turn_on on-3
    lap 4 S3
    lap 5 S3
    lap 6 S3
    turn_off
    judge
}

# S5: пять поездок к предметам, которые слой нашёл сам.
all_trips() {
    [ -s "$root/building.db" ] && [ -d "$root/layer" ] || die "нет карты со слоем — сначала полный прогон ($root)"
    open_run trips
    cp "$root/building.db" "$out/maps/rtabmap.db"
    cp "$root/layer/"* "$out/layer/"
    turn_on on
    ride trips rob_box_sim.map_item_trips
    turn_off
    judge
}

patrol() {
    [ -s "$root/building.db" ] || map_floor
    open_run patrol
    cp "$root/building.db" "$out/maps/rtabmap.db"
    turn_on on
    ride patrol rob_box_sim.patrol_ride
    turn_off
    grep -a '^\[patrol\]' "$out/logs/patrol.log"
}

# Съёмка этажа, в каждом кабинете — «это аудитория 205».
name_rooms() {
    open_run rooms
    up mapping
    ride rooms rob_box_sim.name_rooms_ride
    turn_off
    grep -a '^\[rooms\]' "$out/logs/rooms.log"
}

take_lock "$root/.$project.lock" "прогон слоя карты"
need_core
case "${1:-all}:$#" in
    all:0)
        all_laps
        all_trips
        ;;
    map:1) map_floor ;;
    trips:1) all_trips ;;
    patrol:1) patrol ;;
    rooms:1) name_rooms ;;
    *) die "usage: $0 [map | rooms | trips | patrol]" ;;
esac
