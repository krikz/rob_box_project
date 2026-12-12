#!/usr/bin/env bash
# Стенд разворотов в HIL (#4377, #4475): один прогон одной сцены со свежего спавна.
# Разбор и первая таблица: docs/research/2026-11-05-nav2-hil-tuning.md §10. Runbook: docs/runbooks/hil-turns.md.
#
#   TURNS_OUT=<каталог> scripts/hil/turns/run_turn.sh <сцена> <повтор>
#     spin       dead_end, спавн (0, 0, 0): Spin 180° в тупике 1.1 м
#     turn_out   dead_end, спавн (0, 0, 0) → цель (−2.5, 0, π): разворот к выходу из тупика
#     back_in    dead_end, спавн (−2.5, 0, π) → цель (0, 0, 0): заезд в тупик
#     turn90     turn90,   спавн (0, 0, 0) → цель (3.6, 4.0, π/2): Г-поворот
#     door_turn  polygon,  спавн (1.24, 0, π) → цель (3, 0, 0): разворот в 0.76 м от проёма 0.90
#     back_up    polygon,  спавн (0, 0, 0) → цель (−0.8, 0, 0): «сдай назад» — цель позади, курс тот же
#     open_spin  polygon,  спавн (0, 0, 0): Spin 360° в открытом месте (центр вращения, дрейф одометрии)
#
# HIL уже включён (scripts/hil/hil.sh on). Сброс позы: gazebo пересоздаётся со спавном сцены, на Main Pi
# пересоздаются сервисы контура с sim time — свежая карта rtabmap в своём каталоге и свежие costmap.
# Поэтому map = поза спавна, а цель в мире пересчитывает turnbench.py.
# Настройки линка песочница ↔ робот читаются с работающего роутера песочницы: каким HIL включили
# (провод или Wi-Fi), таким gazebo и пересоздаётся — роутер compose при этом не трогает.
# Пишет $TURNS_OUT/<сцена>_<повтор>/: result.json, track.csv, scans.csv, cmd.csv, bench.out, guard.log,
# nav2.log, rtabmap.log, run.log. Кадры costmap (frames.npz) остаются на песочнице в $TURNS_SANDBOX_RES.
# TURNS_EXTRA_OVERLAYS='a.yaml b.yaml' — локальные оверлеи параметров Nav2 на этот прогон (сравнение настроек без деплоя).
# TURNS_MAIN_COMPOSE='a.yaml b.yaml' — локальные compose-файлы поверх контура Main Pi на этот прогон: опыт с кодом
# без сборки образа и без деплоя (том с правленым пакетом поверх образа nav2). Сам каталог тома на Main Pi кладёт
# оператор, под $HIL_REMOTE_DIR; hil.sh off пересоздаёт сервисы без этих файлов.
# TURNS_WATCH=<локальный .py> — необязательный слушатель на время прогона (например scripts/hil/turns/planwatch.py:
# план и дерево поведения): исполняется в контейнере gazebo рядом с turnbench.py, его вывод — в watch.log.
# TURNS_WATCH_ARGS — его ключи после числа секунд (planwatch.py: --eval — оценки DWB). Каталог прогона в контейнере
# слушатель получает в TURNS_WATCH_OUT; в конце прогона ему шлётся SIGTERM и до 90 с ждётся выход. Файлы
# eval_event_* из этого каталога приезжают оператору вместе с остальным сырьём.
# Только ключи (BatchMode), пароли не используются.
set -uo pipefail
export MSYS_NO_PATHCONV=1 PYTHONIOENCODING=utf-8

scene="${1:?сцена: spin | turn_out | back_in | turn90 | door_turn | back_up | open_spin}"
rep="${2:?повтор: номер прогона}"
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "$HERE/../../.." && pwd)"
if [ -n "${HIL_CONF:-}" ]; then
    # shellcheck source=/dev/null
    . "$HIL_CONF"
fi
# shellcheck source=scripts/hil/hil.conf
. "$REPO_ROOT/scripts/hil/hil.conf"

: "${TURNS_OUT:?TURNS_OUT — каталог результатов на машине оператора}"
: "${TURNS_MAPS_ROOT:=/home/ros2/rob_box_hil/maps_turns}"
: "${TURNS_SANDBOX_RES:=/home/ros2/hil_turns/res}"
: "${TURNS_BENCH_TIMEOUT:=420}"
G="$HIL_SIM_PREFIX-gazebo"
# Команда ROS в контейнере сима идёт через ros_tool.sh (#5242): её узел не публикует в /parameter_events, и очередь
# у процессов робота со слушателем TF не растёт (ADR-0179 §4, опыт Э7). Ключ -m peer: режим сессии прежний.
SIM_TOOL="/ros_scripts/ros_tool.sh -m peer /entrypoint.sh"
ROUTER="$HIL_SIM_PREFIX-zenoh-router"
REMOTE_OVERLAY=/tmp/hil_turns/sim_spawn.compose.yaml
MAINSVC="robot-state-publisher twist-mux proximity-guard followpath-watchdog rtabmap imu-filter nav2"

# ── сцена: мир сима, спавн (мир), задачи turnbench ──
case "$scene" in
    spin)      world=dead_end; spawn="0 0 0";           tasks="s:3.1416@60" ;;
    turn_out)  world=dead_end; spawn="0 0 0";           tasks="g:-2.5,0,3.1416@100" ;;
    back_in)   world=dead_end; spawn="-2.5 0 3.1416";   tasks="g:0,0,0@100" ;;
    turn90)    world=turn90;   spawn="0 0 0";           tasks="g:3.6,4.0,1.5708@150" ;;
    door_turn) world=polygon;  spawn="1.24 0 3.1416";   tasks="g:3,0,0@150" ;;
    back_up)   world=polygon;  spawn="0 0 0";           tasks="g:-0.8,0,0@60" ;;
    open_spin) world=polygon;  spawn="0 0 0";           tasks="s:6.2832@60" ;;
    *) echo "сцена '$scene': spin | turn_out | back_in | turn90 | door_turn | back_up | open_spin" >&2; exit 2 ;;
esac
read -r SX SY SYAW <<<"$spawn"
label="${scene}_${rep}"
RES="$TURNS_OUT/$label"
mkdir -p "$RES"
# На песочнице серия лежит в своём каталоге (имя TURNS_OUT): прогоны разных серий с одной меткой друг друга не затирают.
SANDBOX_RES="$TURNS_SANDBOX_RES/$(basename "$TURNS_OUT")"

SSHO=(-o BatchMode=yes -o ConnectTimeout=10 -o ServerAliveInterval=5 -o ServerAliveCountMax=6)
log() { printf '[turns %s %s] %s\n' "$label" "$(date -u +%H:%M:%SZ)" "$*" | tee -a "$RES/run.log"; }
# Команды для песочницы и Main Pi собираются здесь, на машине оператора: раскрытие на этой стороне — намеренное.
# shellcheck disable=SC2029
sb() { ssh "${SSHO[@]}" "$HIL_SANDBOX_HOST" "$*" </dev/null; }
# shellcheck disable=SC2029
mn() { ssh "${SSHO[@]}" "$HIL_MAIN_HOST" "$*" </dev/null; }

mn "test -f $HIL_LOCK" || { log "❌ HIL не включён ($HIL_LOCK на Main Pi нет): сначала scripts/hil/hil.sh on"; exit 2; }

# ── линк: те же настройки, что у работающего роутера песочницы ──
router_env=$(sb "docker inspect -f '{{range .Config.Env}}{{println .}}{{end}}' $ROUTER 2>/dev/null") || router_env=""
env_of() { printf '%s\n' "$router_env" | sed -n "s/^$1=//p" | tail -n 1; }
robot_id=$(env_of ROBOT_ID)
listen_ip=$(env_of ZENOH_LISTEN_IP)
connect=$(env_of ZENOH_CONNECT_ENDPOINTS)
if [ -z "$robot_id" ] || [ -z "$listen_ip" ] || [ -z "$connect" ]; then
    log "❌ роутер песочницы $ROUTER не отдал ROBOT_ID / ZENOH_LISTEN_IP / ZENOH_CONNECT_ENDPOINTS — HIL включён не полностью"
    exit 2
fi
sim_cmd="exec /hil_run.sh world:=/sim_worlds/$world.sdf x:=$SX y:=$SY yaw:=$SYAW"
SIMENV="HIL_ROBOT_ID='$robot_id' HIL_SANDBOX_IP='$listen_ip' HIL_ZENOH_CONNECT='$connect' SIM_IMAGE='$HIL_SIM_IMAGE' SIM_PREFIX='$HIL_SIM_PREFIX' SIM_WORLD='$HIL_SIM_WORLD' SIM_DRI_CARD='$HIL_SIM_DRI_CARD' SIM_DRI_RENDER='$HIL_SIM_DRI_RENDER' SPEED_SIM_CMD='$sim_cmd'"
SIMDC="cd $HIL_SANDBOX_REPO && $SIMENV docker compose -p $HIL_SIM_PROJECT -f docker/sim/compose.yaml -f docker/sim/compose.hil.yaml -f $REMOTE_OVERLAY"

# CRLF из чекаута на Windows срезается на той стороне (tr -d '\r').
# shellcheck disable=SC2029
ssh "${SSHO[@]}" "$HIL_SANDBOX_HOST" "mkdir -p $(dirname "$REMOTE_OVERLAY") $SANDBOX_RES && tr -d '\r' > $REMOTE_OVERLAY" \
    <"$REPO_ROOT/scripts/hil/speed/sim_spawn.compose.yaml" || { log "❌ оверлей спавна не доставлен на песочницу"; exit 4; }

log "старт: сцена $scene мир $world спавн ($spawn) задачи '$tasks'; линк $listen_ip → $connect"

# 1. сим вниз (роутер остаётся)
sb "$SIMDC rm -sf gazebo" >>"$RES/run.log" 2>&1

# 2. Main: свежий контур с sim time и своей пустой картой
st=$(mn "docker inspect -f '{{.State.Status}}' ros2-control 2>/dev/null || echo absent")
case "$st" in running*) log "❌ ros2-control робота работает ($st) — стоп"; exit 3 ;; esac
# Оверлеи параметров Nav2 (docs/research/2026-11-05-nav2-hil-tuning.md §5): локальные yaml → /tmp/hil/nav2tune на
# Main Pi, Nav2 кладёт их поверх боевого nav2_params.yaml. Без TURNS_EXTRA_OVERLAYS nav2 пересоздаётся без оверлеев.
overlay=""
extra=""
for f in ${TURNS_EXTRA_OVERLAYS:-}; do
    [ -f "$f" ] || { log "❌ оверлей Nav2 '$f' не найден (TURNS_EXTRA_OVERLAYS)"; exit 2; }
    base=$(basename "$f")
    # shellcheck disable=SC2029
    ssh "${SSHO[@]}" "$HIL_MAIN_HOST" "mkdir -p /tmp/hil/nav2tune && tr -d '\r' > /tmp/hil/nav2tune/$base" <"$f" \
        || { log "❌ оверлей Nav2 '$f' не доставлен на Main Pi"; exit 4; }
    overlay="$overlay /nav2tune/$base"
done
overlay="${overlay# }"
if [ -n "$overlay" ]; then
    # shellcheck disable=SC2029
    ssh "${SSHO[@]}" "$HIL_MAIN_HOST" "tr -d '\r' > /tmp/hil/nav2tune.compose.yaml" <"$REPO_ROOT/scripts/hil/speed/nav2tune.compose.yaml" \
        || { log "❌ nav2tune.compose.yaml не доставлен на Main Pi"; exit 4; }
    extra="-f /tmp/hil/nav2tune.compose.yaml"
    log "оверлеи Nav2: $overlay"
fi
# Compose-файлы оператора поверх контура Main (TURNS_MAIN_COMPOSE): последними, чтобы их тома и окружение
# перекрывали боевые и HIL-файлы.
for f in ${TURNS_MAIN_COMPOSE:-}; do
    [ -f "$f" ] || { log "❌ compose-файл '$f' не найден (TURNS_MAIN_COMPOSE)"; exit 2; }
    base=$(basename "$f")
    # shellcheck disable=SC2029
    ssh "${SSHO[@]}" "$HIL_MAIN_HOST" "mkdir -p $HIL_REMOTE_DIR/turns_compose && tr -d '\r' > $HIL_REMOTE_DIR/turns_compose/$base" <"$f" \
        || { log "❌ compose-файл '$f' не доставлен на Main Pi"; exit 4; }
    extra="$extra -f $HIL_REMOTE_DIR/turns_compose/$base"
    log "compose Main: $base"
done
maps="$TURNS_MAPS_ROOT/${label}_$(date -u +%m%d_%H%M%S)"
T0=$(mn "date -u +%Y-%m-%dT%H:%M:%SZ")
# shellcheck disable=SC2086
mn "mkdir -p $maps && cd $HIL_MAIN_DIR && HIL_MAPS_DIR=$maps HIL_RTABMAP_MODE=mapping HIL_GUARD_SOUND=off NAV2TUNE_OVERLAYS='$overlay' docker compose -f docker-compose.yaml -f $HIL_REMOTE_DIR/main.images.yaml -f $HIL_REMOTE_DIR/main.hil.yaml $extra up -d --no-deps --pull never --force-recreate $MAINSVC" >>"$RES/run.log" 2>&1 \
    || { log "❌ Main: пересоздание контура не прошло (run.log)"; exit 4; }
# Что на самом деле получил nav2: без оверлея строки нет вовсе.
mn "docker inspect -f '{{range .Config.Env}}{{println .}}{{end}}' nav2 | grep -E '^NAV2_PARAMS_OVERLAYS=' || echo 'NAV2_PARAMS_OVERLAYS не задан'" >>"$RES/run.log" 2>&1
if [ -n "${TURNS_MAIN_COMPOSE:-}" ]; then
    # Тома nav2 как их видит docker: по ним в журнале прогона видно, с каким кодом шёл опыт.
    mn "docker inspect -f '{{range .Mounts}}{{.Source}} -> {{.Destination}}{{println}}{{end}}' nav2" >>"$RES/run.log" 2>&1
fi

# 3. сим вверх со спавном сцены: ровно один /controller_manager и оба контроллера активны.
# Сторож gazebo отказывает, пока не видит /robot_state_publisher робота (Main только что пересоздан), —
# тогда gazebo выходит, и подъём повторяется.
sim_active_count() {
    sb "docker exec $G $SIM_TOOL bash -lc 'ros2 control list_controllers --controller-manager /controller_manager 2>/dev/null'" \
        | awk '/active/ && !/inactive/ { n++ } END { print n + 0 }'
}
sim_controllers_ok() {
    local n
    for _ in $(seq 1 12); do
        n=$(sim_active_count)
        [ "${n:-0}" -ge 2 ] && return 0
        sleep 5
    done
    log "контроллеры сима не активны за 60 с — пересоздаю сим"
    return 1
}
sim_up() {
    local gz cm
    st=$(mn "docker inspect -f '{{.State.Status}}' ros2-control 2>/dev/null || echo absent")
    case "$st" in running*) log "❌ ros2-control робота работает ($st) — сим не поднимаю"; exit 3 ;; esac
    sb "$SIMDC up -d --no-build --no-deps gazebo" >>"$RES/run.log" 2>&1 || { log "❌ gazebo up (run.log)"; exit 5; }
    for _ in $(seq 1 36); do
        gz=$(sb "docker inspect -f '{{.State.Status}}' $G 2>/dev/null || echo absent")
        case "$gz" in
            running*) ;;
            *) log "gazebo не работает ($gz)"; sb "docker logs --tail 5 $G" >>"$RES/run.log" 2>&1; return 1 ;;
        esac
        cm=$(sb "timeout $HIL_PROBE_TIMEOUT_S docker exec $G $SIM_TOOL python3 -m rob_box_sim.hil count --settle 3 2>/dev/null | grep -E '^[0-9]+$' | tail -n 1")
        if [ "$cm" = 1 ]; then
            sim_controllers_ok
            return $?
        fi
        if [ -n "$cm" ] && [ "$cm" != 0 ]; then
            log "❌ /controller_manager=$cm — гашу сим"
            sb "$SIMDC rm -sf gazebo" >>"$RES/run.log" 2>&1
            exit 7
        fi
        sleep 5
    done
    log "❌ контроллер Gazebo не появился за 3 мин"
    return 1
}
sleep 15
up=0
for attempt in 1 2 3 4; do
    if sim_up; then up=1; break; fi
    sb "docker logs --timestamps $G" >"$RES/gazebo_attempt_${attempt}.log" 2>&1 || true
    log "повтор подъёма сима ($attempt)"
    sb "$SIMDC rm -sf gazebo" >>"$RES/run.log" 2>&1
    sleep 10
done
[ "$up" = 1 ] || { log "❌ сим не поднялся за 4 попытки"; exit 6; }
log "сим поднят, /controller_manager=1"

# 4. прогон
# shellcheck disable=SC2029
ssh "${SSHO[@]}" "$HIL_SANDBOX_HOST" "docker exec -i $G sh -c 'tr -d \"\\\\r\" > /tmp/turnbench.py'" <"$HERE/turnbench.py" \
    || { log "❌ turnbench.py не доставлен в $G"; exit 4; }
if [ -n "${TURNS_WATCH:-}" ]; then
    # shellcheck disable=SC2029
    ssh "${SSHO[@]}" "$HIL_SANDBOX_HOST" "docker exec -i $G sh -c 'tr -d \"\\\\r\" > /tmp/turnwatch.py'" <"$TURNS_WATCH" \
        || { log "❌ слушатель $TURNS_WATCH не доставлен в $G"; exit 4; }
    sb "docker exec -d -e TURNS_WATCH_OUT=/tmp/tb/$label $G bash -c 'mkdir -p /tmp/tb/$label && $SIM_TOOL timeout $TURNS_BENCH_TIMEOUT python3 -u /tmp/turnwatch.py $TURNS_BENCH_TIMEOUT ${TURNS_WATCH_ARGS:-} > /tmp/tb/$label/watch.log 2>&1'" >>"$RES/run.log" 2>&1
    log "слушатель запущен: $TURNS_WATCH → watch.log"
fi
sb "docker exec $G $SIM_TOOL timeout $TURNS_BENCH_TIMEOUT python3 -u /tmp/turnbench.py --world $world --spawn $SX $SY $SYAW --tasks '$tasks' --label $label --out /tmp/tb/$label" >"$RES/bench.out" 2>&1
log "bench rc=$?"
if [ -n "${TURNS_WATCH:-}" ]; then
    # SIGTERM и ожидание выхода: слушатель дописывает разбор собранного (planwatch.py — такты событий DWB).
    # [t] в образце — чтобы pgrep не находил сам этот bash -c.
    sb "docker exec $G bash -c 'pkill -TERM -f \"[t]urnwatch.py\"; for _ in \$(seq 1 90); do pgrep -f \"[t]urnwatch.py\" >/dev/null || exit 0; sleep 1; done; pkill -KILL -f \"[t]urnwatch.py\"; exit 1'" >>"$RES/run.log" 2>&1 \
        || log "⚠️  слушатель не вышел за 90 с после SIGTERM — снят, его разбор может быть неполным"
    sb "docker exec $G cat /tmp/tb/$label/watch.log" 2>/dev/null | grep -v -i -E 'zenoh|^\s*$' >"$RES/watch.log" || true
fi

# 5. сырьё: мелкие файлы — оператору, каталог с кадрами costmap — на диск песочницы
for f in result.json track.csv scans.csv cmd.csv; do
    sb "docker exec $G cat /tmp/tb/$label/$f" >"$RES/$f" 2>/dev/null
done
# Файлы событий слушателя (planwatch.py --eval): образцы DWB по тактам и кадры локального costmap.
for f in $(sb "docker exec $G sh -c 'cd /tmp/tb/$label 2>/dev/null && ls' | grep -E '^eval_event_[0-9A-Za-z_.]+$'"); do
    sb "docker exec $G cat /tmp/tb/$label/$f" >"$RES/$f" 2>/dev/null
done
sb "rm -rf $SANDBOX_RES/$label && docker cp $G:/tmp/tb/$label $SANDBOX_RES/$label" >>"$RES/run.log" 2>&1 \
    || log "⚠️  каталог прогона не скопирован на песочницу ($SANDBOX_RES/$label)"
sleep 3
mn "docker logs --since $T0 proximity-guard 2>&1" >"$RES/guard.log"
mn "docker logs --since $T0 nav2 2>&1 | grep -vE 'missed its desired rate|missed desired rate|Behavior Tree tick rate'" >"$RES/nav2.log"
mn "docker logs --since $T0 nav2 2>&1 | grep -cE 'missed its desired rate|missed desired rate|Behavior Tree tick rate'" >"$RES/nav2_skips.txt"
mn "docker logs --since $T0 rtabmap 2>&1 | tail -100" >"$RES/rtabmap.log"
if ! grep -q '"status"' "$RES/result.json" 2>/dev/null; then
    log "❌ стенд: в result.json нет исхода — прогон не засчитан (bench.out)"
    exit 9
fi
log "итог: $(grep -o '"status": "[A-Z_()0-9]*"' "$RES/result.json" | head -n 1); стопов защиты (→ stop): $(grep -c '→ stop' "$RES/guard.log"); пропусков такта Nav2: $(cat "$RES/nav2_skips.txt")"
