#!/bin/bash
# На песочнице: исполнитель шагов прогона здания (#4468) в rob-box-hil-gazebo. Зовёт run_building.sh по ssh.
#
#   building_remote.sh push                     route.py, building_step.py и pylib/rob_box_sim → в контейнер;
#                                               в режиме server — заново поднять сервер шагов (код мог смениться)
#   building_remote.sh start <метка> <арг…>     шаг в фоне: лог out/building/steps/<метка>.log, код выхода —
#                                               out/building/steps/<метка>.rc (по нему ждёт оркестр)
#   building_remote.sh server_up | server_down  поднять / остановить сервер шагов (журнал — out/building/server.log)
#   building_remote.sh maprec_start <каталог> [карта: 1|0]   рекордер поз (и снимков /rtabmap/map при 1)
#   building_remote.sh maprec_stop              SIGINT рекордеру: дописывает poses.csv и meta.json
#   building_remote.sh pack [прогон]            tar в stdout: out/building (шаги) + /tmp/building из контейнера;
#                                               с прогоном — из шагов только его журналы (<прогон>_*)
#
# Режим шагов — BUILDING_STEP_MODE (#5317):
#   server   (по умолчанию) один процесс ROS на блок — building_step.py serve. Новый процесс ROS в контейнере сима
#            задерживает сканы у робота на 0.2–0.75 с (маршрут этажа t03: 24 задержки из 25 — у старта целей), а сторож
#            локализации снимает цели при молчании /odom дольше 0.5 с. Команду шага start кладёт файлом в очередь
#            контейнера через docker cp: в контейнере при этом не стартует ни один процесс. Вывод сервера идёт
#            в demux, тот раскладывает его по тем же файлам steps/<метка>.log и .rc. Протокол —
#            src/rob_box_sim/rob_box_sim/step_spool.py.
#   process  процесс building_step.py на каждый шаг, как до #5317.
# SIGINT (pkill -INT -f /building_step.py) прерывает идущий шаг в обоих режимах; сервер после этого живёт дальше
# и снимает цели Nav2 прерванного шага. Сервер умирает с контейнером (hil.sh off).
#
# Переменные: BUILDING_DIR (каталог копии, по умолчанию — где лежит скрипт), G (rob-box-hil-gazebo),
# BUILDING_STEP_MODE (server | process). Шум zenoh из логов отрезается, как в runvideo.sh. Модули rob_box_sim — из
# pylib копии (PYTHONPATH=/cov): образ сима собран раньше, чем появились building_floor и building_run.
set -uo pipefail
D="${BUILDING_DIR:-$(cd "$(dirname "$0")" && pwd)}"
G="${G:-rob-box-hil-gazebo}"
# Команда ROS в контейнере сима идёт через ros_tool.sh (#5242): её узел не публикует в /parameter_events, и очередь
# у процессов робота со слушателем TF не растёт (ADR-0179 §4, опыт Э7). Ключ -m peer: режим сессии прежний.
SIM_TOOL=(/ros_scripts/ros_tool.sh -m peer /entrypoint.sh)
GOALS="${ROUTE_GOALS_FILE:-/sim_worlds/building.goals.yaml}"
# #6825: точки этажа стоят на карте — приёмка route.py по позе карты, расхождение карты с истиной — отдельно (loc).
ACCEPT_FRAME="${ROUTE_ACCEPT_FRAME:-map}"
STEPS="$D/out/building/steps"
MODE="${BUILDING_STEP_MODE:-server}"
# Сервер шагов (#5317). Значения — те же, что в rob_box_sim/step_spool.py (сверяет тест test_sim_step_spool.py).
SPOOL=/tmp/building/spool             # очередь команд в контейнере
SPOOL_HEADER="building-step/1"        # step_spool.HEADER
SPOOL_END=".end"                      # step_spool.END
STEP_TAG="@@STEP@@"                   # step_spool.TAG
STEP_BEGIN="@@BEGIN@@"                # step_spool.BEGIN
STEP_RC="@@RC@@"                      # step_spool.RC
SERVER_LOG="$D/out/building/server.log"
SERVER_PID="$D/out/step_server.pid"   # вне out/building: pack его не уносит
SERVER_READY_S="${BUILDING_SERVER_READY_S:-90}"

server_alive() {
    local pid
    pid=$(cat "$SERVER_PID" 2>/dev/null) || return 1
    [ -n "$pid" ] && kill -0 "$pid" 2>/dev/null
}

server_down() {  # остановить сервер: SIGTERM в контейнере (и сироте прежнего запуска), затем ждать конца канала
    local pid i
    docker exec "$G" pkill -TERM -f '/building_step.py serve' >/dev/null 2>&1 || true
    pid=$(cat "$SERVER_PID" 2>/dev/null || true)
    if [ -n "$pid" ]; then
        for i in $(seq 1 20); do
            kill -0 "$pid" 2>/dev/null || break
            [ "$i" -lt 20 ] && sleep 0.5
        done
        if kill -0 "$pid" 2>/dev/null; then
            kill -- "-$pid" 2>/dev/null || kill "$pid" 2>/dev/null
        fi
    fi
    rm -f "$SERVER_PID"
}

server_up() {  # поднять сервер, если не жив, и ждать SERVER_READY с меткой этого запуска
    local token i
    server_alive && return 0
    server_down
    mkdir -p "$STEPS" "$(dirname "$SERVER_LOG")"
    token="$(date +%s%N)-$$"
    # Своя сессия: обрыв ssh оркестра сервер не трогает, а server_down гасит весь канал одной группой.
    if command -v setsid > /dev/null 2>&1; then
        setsid nohup bash "$0" serve "$token" > /dev/null 2>&1 < /dev/null &
    else
        nohup bash "$0" serve "$token" > /dev/null 2>&1 < /dev/null &
    fi
    for i in $(seq 1 "$SERVER_READY_S"); do
        if grep -q "^SERVER_READY $token " "$SERVER_LOG" 2>/dev/null; then
            echo "сервер шагов готов: $(grep "^SERVER_READY $token " "$SERVER_LOG" | tail -n 1)"
            return 0
        fi
        if [ "$i" -gt 5 ] && ! server_alive; then
            break
        fi
        sleep 1
    done
    echo "❌ сервер шагов не поднялся (метка $token) — хвост $SERVER_LOG:" >&2
    tail -n 20 "$SERVER_LOG" >&2 2>/dev/null
    server_down
    return 1
}

queue() {  # queue <метка> <арг…>: команда шага — файлом в очередь сервера (docker cp: процесса в контейнере нет)
    local label="$1" tmp arg rc
    shift
    case "$label" in "" | *[!0-9A-Za-z_.-]*) echo "❌ метка шага '$label': нужны буквы, цифры, _ . -" >&2; return 2 ;; esac
    tmp=$(mktemp) || return 1
    {
        printf '%s\n' "$SPOOL_HEADER" "$label"
        for arg in "$@"; do printf '%s\n' "$arg"; done
        printf '%s\n' "$SPOOL_END"
    } > "$tmp"
    chmod 644 "$tmp"
    docker cp "$tmp" "$G:$SPOOL/$label.cmd" > /dev/null
    rc=$?
    rm -f "$tmp"
    return "$rc"
}

demux() {  # stdin — вывод сервера: строки шага → steps/<метка>.log, итог → <метка>.rc, прочее → server.log
    local line rest label body current=""
    mkdir -p "$STEPS"
    while IFS= read -r line || [ -n "$line" ]; do
        line="${line%$'\r'}"
        case "$line" in
            "$STEP_TAG"$'\t'*$'\t'*)
                rest="${line#*$'\t'}"
                label="${rest%%$'\t'*}"
                body="${rest#*$'\t'}"
                case "$label" in
                    "" | *[!0-9A-Za-z_.-]*)
                        printf '%s\n' "$line" >> "$SERVER_LOG"
                        continue
                        ;;
                esac
                case "$body" in
                    "$STEP_BEGIN")
                        : > "$STEPS/$label.log"
                        current="$label"
                        ;;
                    "$STEP_RC"*)
                        printf '%s\n' "${body#"$STEP_RC"}" > "$STEPS/$label.rc"
                        current=""
                        ;;
                    *[![:space:]]*) printf '%s\n' "$body" >> "$STEPS/$label.log" ;;
                esac
                ;;
            *) printf '%s\n' "$line" >> "$SERVER_LOG" ;;
        esac
    done
    # Сервер вышел посреди шага: оркестр ждёт .rc — отдаём код сразу, а не тишину до потолка шага.
    if [ -n "$current" ]; then
        printf '%s\n' "$(date -u +%H:%M:%S) сервер шагов вышел посреди шага" >> "$STEPS/$current.log"
        printf '125\n' > "$STEPS/$current.rc"
    fi
}

case "${1:-}" in
    push)
        docker cp "$D/route.py" "$G:/route.py" \
            && docker cp "$D/building_step.py" "$G:/building_step.py" \
            && docker exec "$G" mkdir -p /cov /tmp/building "$SPOOL" \
            && docker cp "$D/pylib/rob_box_sim" "$G:/cov/" || exit 1
        # Подписчики камер прогона Depot (video_top, video_chase) держат рендер - гасим их. Подписчика камеры съёмки
        # (/sim/video/chase, его держит sim.launch.py) не трогаем: без него камера молчит, а после возврата сенсор
        # догоняет счёт кадров, и sim-время стенда стоит (14.12.2026: 48 с на 1340 кадров, #5773).
        docker exec "$G" pkill -f 'gz-transport-topic .*/sim/video/video_' || true
        docker exec "$G" test -f /cov/rob_box_sim/building_run.py || exit 1
        if [ "$MODE" = server ]; then
            # Новый код шагов — новый сервер. Старт процесса ROS здесь, до первой цели блока, а не на каждом шаге.
            server_down
            server_up || exit 1
        fi
        ;;
    run)  # run <метка> <арг…> — синхронно (его зовёт start в фоне в режиме process)
        label="$2"
        shift 2
        mkdir -p "$STEPS"
        # shellcheck disable=SC2016
        docker exec -e ROUTE_GOALS_FILE="$GOALS" -e ROUTE_ACCEPT_FRAME="$ACCEPT_FRAME" "$G" "${SIM_TOOL[@]}" bash -c \
            'PYTHONPATH=/cov:$PYTHONPATH exec python3 -u /building_step.py "$@"' _ "$@" 2>&1 \
            | grep --line-buffered -v -i -E "zenoh|^\s*$" > "$STEPS/$label.log"
        echo "${PIPESTATUS[0]}" > "$STEPS/$label.rc"
        ;;
    start)
        mkdir -p "$STEPS"
        rm -f "$STEPS/$2.rc"
        case "$MODE" in
            process)
                nohup bash "$0" run "${@:2}" > /dev/null 2>&1 < /dev/null &
                echo "started $2 pid=$!"
                ;;
            server)
                server_up || exit 1
                queue "${@:2}" || { echo "❌ шаг $2 не положен в очередь $G:$SPOOL" >&2; exit 1; }
                echo "queued $2"
                ;;
            *)
                echo "❌ BUILDING_STEP_MODE='$MODE': нужно server или process" >&2
                exit 2
                ;;
        esac
        ;;
    serve)  # serve <метка запуска> — сервер шагов на переднем плане (его зовёт server_up в фоне через setsid)
        mkdir -p "$STEPS"
        echo "$$" > "$SERVER_PID"
        printf '%s server start token=%s\n' "$(date -u +%FT%TZ)" "${2:?метка запуска}" >> "$SERVER_LOG"
        # shellcheck disable=SC2016
        docker exec -e ROUTE_GOALS_FILE="$GOALS" -e ROUTE_ACCEPT_FRAME="$ACCEPT_FRAME" "$G" "${SIM_TOOL[@]}" bash -c \
            'PYTHONPATH=/cov:$PYTHONPATH exec python3 -u /building_step.py serve "$1" "$2"' _ "$SPOOL" "$2" 2>&1 \
            | bash "$0" demux
        printf '%s server exit token=%s rc=%s\n' "$(date -u +%FT%TZ)" "$2" "${PIPESTATUS[0]}" >> "$SERVER_LOG"
        [ "$(cat "$SERVER_PID" 2>/dev/null)" != "$$" ] || rm -f "$SERVER_PID"
        ;;
    demux) demux ;;
    server_up) server_up ;;
    server_down) server_down ;;
    maprec_start)  # уже пишет (блоки по одному) — второй не нужен: два рекордера дали бы два ряда поз
        if docker exec "$G" pgrep -f rob_box_sim.map_recorder > /dev/null; then
            echo "maprec уже пишет"
            exit 0
        fi
        dir="/tmp/building/${2:?каталог}"
        topic=/rtabmap/map
        [ "${3:-1}" = 1 ] || topic=/building/no_map  # только позы: снимки карты здания за часы — сотни МБ
        # shellcheck disable=SC2016
        docker exec -d "$G" "${SIM_TOOL[@]}" bash -c \
            'PYTHONPATH=/cov:$PYTHONPATH exec python3 -m rob_box_sim.map_recorder --out "$1" --rate 10 --map-topic "$2"' \
            _ "$dir" "$topic"
        ;;
    maprec_stop)
        docker exec "$G" pkill -INT -f rob_box_sim.map_recorder || true
        sleep 8
        ;;
    pack)  # pack [прогон]: каталог шагов общий для всех прогонов — с прогоном уносим только его журналы
        tmp="$D/out/building/container"
        rm -rf "$tmp" && mkdir -p "$tmp"
        docker cp "$G:/tmp/building/." "$tmp/" >/dev/null 2>&1 || echo "pack: /tmp/building в контейнере нет" >&2
        rm -rf "$tmp/spool"  # очередь сервера шагов — служебная
        run="${2:-}"
        if [ -z "$run" ]; then
            tar cf - -C "$D/out/building" .
            exit
        fi
        case "$run" in *[!0-9A-Za-z_.-]*) echo "❌ pack: прогон '$run': нужны буквы, цифры, _ . -" >&2; exit 2 ;; esac
        cd "$D/out/building" || exit 1
        shopt -s nullglob
        picked=(steps/"$run"_*)
        others=()
        for entry in *; do
            [ "$entry" = steps ] || others+=("$entry")
        done
        tar cf - "${others[@]}" "${picked[@]}"
        ;;
    *)
        sed -n '2,10p' "$0"
        exit 2
        ;;
esac
