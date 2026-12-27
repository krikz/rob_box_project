#!/usr/bin/env bash
# Ступень 12 раздела 4.5 на стенде HIL — сторож «вслепую» (#6614, #6456): едет вперёд → скан пропадает → прямо
# назад → скан вернулся. Норма и разбор — docs/runbooks/lyrical-first-trial.md §4.5, вердикт — blind_verdict.py.
#
#   scripts/hil/blind/run_blind_step.sh [--out <каталог>]
#
# Стенд уже поднят (scripts/hil/hil.sh on), робот в мире сима, впереди свободно не меньше 1 м. Скрипт:
#   0. проверяет замок HIL на Main и изоляцию (lib/isolation.sh): боевой ros2-control не работает, gazebo
#      работает, в графе ровно один /controller_manager, у команд контроллера один подписчик, на can0 нет командных
#      кадров VESC. Нет — выход 2 до первой команды;
#   1. пробник blind_probe.py в twist-mux (только подписки);
#   2. /cmd_vel_web +0,10 м/с 10 Гц (пульт через twist_mux) — едет вперёд;
#   3. на песочнице `gz service /scan/set_rate` 0.05 — кадр раз в 20 с (ноль и больше 10 сервис отвергает);
#   4. вперёд снят, /cmd_vel_web −0,10 м/с — назад;
#   5. set_rate 10 — кадры пойдут, когда выйдет уже назначенный срок (до 20 с);
#   6. запись пробника и журнал proximity-guard — в каталог --out, вердикт blind_verdict.py туда же.
# Частота скана возвращается и издатели пульта гасятся trap'ом при любом выходе после шага 2.
# Выход: 0 — все проверки PASS; 1 — есть FAIL; 2 — отказ до команд (изоляция) или сбой стенда.
set -uo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "$HERE/../../.." && pwd)"
# Python под Windows путь MSYS («/d/…») не откроет: из Git Bash вердикт падал уже после удачного прогона.
pypath() { if command -v cygpath >/dev/null 2>&1; then cygpath -m "$1"; else printf '%s' "$1"; fi; }
if [ -n "${HIL_CONF:-}" ]; then
    # shellcheck source=/dev/null
    . "$HIL_CONF"
fi
# shellcheck disable=SC1091
. "$REPO_ROOT/scripts/hil/hil.conf"

: "${HIL_BLIND_OUT:=$PWD/hil_blind_$(date -u +%Y%m%dT%H%M%SZ)}"
# Паузы сценария, с: до команды вперёд (пробник подписался), езда вперёд до слепоты, слепота до команды назад,
# езда назад до возврата скана, ожидание возврата (назначенный кадр — до 20 с, плюс строка сторожа).
: "${HIL_BLIND_LEAD_S:=4}"
: "${HIL_BLIND_FORWARD_S:=7}"
: "${HIL_BLIND_BLIND_S:=6}"
: "${HIL_BLIND_BACK_S:=9}"
: "${HIL_BLIND_RESTORE_WAIT_S:=28}"
: "${HIL_BLIND_CAN_SECS:=2}"
: "${HIL_BLIND_SPEED:=0.10}"
: "${PYTHON:=python3}"

while [ "$#" -gt 0 ]; do
    case "$1" in
        --out) HIL_BLIND_OUT="${2:?--out без каталога}"; shift 2 ;;
        *) sed -n '2,19p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//' >&2; exit 2 ;;
    esac
done

MUX=twist-mux
GUARD=proximity-guard
REMOTE_PROBE_DIR="$HIL_REMOTE_DIR/blind"
PUB_PATTERN="topic pub -r 10 /cmd_vel_web"

FORWARD_PUB_S=$((HIL_BLIND_FORWARD_S + HIL_BLIND_BLIND_S + 10))
PROBE_S=$((HIL_BLIND_LEAD_S + HIL_BLIND_FORWARD_S + HIL_BLIND_BLIND_S + HIL_BLIND_BACK_S + HIL_BLIND_RESTORE_WAIT_S + 8))

fail() { printf 'blind-step: %s\n' "$*" >&2; exit 2; }
log() { printf '[blind %s] %s\n' "$(date -u +%H:%M:%SZ)" "$*"; }
# shellcheck disable=SC1091
. "$REPO_ROOT/scripts/hil/lib/isolation.sh"

gz_rate() {
    # Вывод gz service (в т.ч. «Error setting socket option (IP_ADD_MEMBERSHIP)» поиска мультикастом в контейнере
    # сима — безвредно) — в gz.log каталога записи; решает код возврата.
    rsh "$HIL_SANDBOX_HOST" "docker exec '$GZ' bash -c 'source /opt/ros/$HIL_ROS_DISTRO/setup.bash; gz service -s /scan/set_rate --reqtype gz.msgs.Double --reptype gz.msgs.Empty --timeout 2000 --req \"data: $1\"'" \
        >>"$HIL_BLIND_OUT/gz.log" 2>&1
}

mux_pub() {  # $1 — скорость, $2 — срок, с
    rsh "$HIL_MAIN_HOST" "docker exec -d $MUX /ros_scripts/ros_tool.sh -t $2 ros2 topic pub -r 10 /cmd_vel_web geometry_msgs/msg/Twist '{linear: {x: $1}}'"
}

stop_pubs() { rsh "$HIL_MAIN_HOST" "docker exec $MUX pkill -INT -f '$PUB_PATTERN' || true" >/dev/null 2>&1; }

PUBS_STARTED=0
SCAN_CUT=0
cleanup() {
    if [ "$PUBS_STARTED" = 1 ]; then
        stop_pubs
    fi
    if [ "$SCAN_CUT" = 1 ]; then
        gz_rate 10 >/dev/null 2>&1 || printf 'blind-step: частота /scan НЕ возвращена — верни руками: gz service /scan/set_rate data: 10\n' >&2
    fi
}
trap cleanup EXIT

main() {
    mkdir -p "$HIL_BLIND_OUT" || fail "не создать $HIL_BLIND_OUT"
    stand_locked
    stand_isolation "$HIL_BLIND_CAN_SECS"

    since=$(rsh "$HIL_MAIN_HOST" "date +%s") || fail "время Main не прочитано"
    # shellcheck disable=SC2029
    ssh "${SSHO[@]}" "$HIL_MAIN_HOST" "mkdir -p '$REMOTE_PROBE_DIR' && cat > '$REMOTE_PROBE_DIR/blind_probe.py'" \
        <"$HERE/blind_probe.py" || fail "пробник не скопирован на Main"
    rsh "$HIL_MAIN_HOST" "docker cp '$REMOTE_PROBE_DIR/blind_probe.py' $MUX:/tmp/blind_probe.py && docker exec $MUX rm -f /tmp/blind_probe.log && docker exec -d $MUX /ros_scripts/ros_tool.sh -t $((PROBE_S + 10)) python3 /tmp/blind_probe.py $PROBE_S /tmp/blind_probe.log" \
        || fail "пробник не запущен в $MUX"
    log "пробник на $PROBE_S с"
    sleep "$HIL_BLIND_LEAD_S"

    PUBS_STARTED=1
    mux_pub "$HIL_BLIND_SPEED" "$FORWARD_PUB_S" || fail "команда вперёд не запущена"
    log "вперёд +$HIL_BLIND_SPEED м/с"
    sleep "$HIL_BLIND_FORWARD_S"

    SCAN_CUT=1
    gz_rate 0.05 || fail "set_rate 0.05 не принят — слепоты нет"
    log "скан: кадр раз в 20 с"
    sleep "$HIL_BLIND_BLIND_S"

    stop_pubs
    sleep 1
    mux_pub "-$HIL_BLIND_SPEED" "$HIL_BLIND_BACK_S" || fail "команда назад не запущена"
    log "назад -$HIL_BLIND_SPEED м/с"
    sleep "$HIL_BLIND_BACK_S"

    stop_pubs
    PUBS_STARTED=0
    gz_rate 10 || fail "set_rate 10 не принят — верни скан руками"
    SCAN_CUT=0
    log "скан: 10 Гц (кадры — когда выйдет назначенный срок, до 20 с); жду $HIL_BLIND_RESTORE_WAIT_S с"
    sleep "$HIL_BLIND_RESTORE_WAIT_S"

    rsh "$HIL_MAIN_HOST" "docker exec $MUX cat /tmp/blind_probe.log" >"$HIL_BLIND_OUT/probe.log" \
        || fail "запись пробника не забрана"
    rsh "$HIL_MAIN_HOST" "docker logs -t --since $since $GUARD 2>&1" >"$HIL_BLIND_OUT/guard.log" \
        || fail "журнал $GUARD не забран"
    "$PYTHON" "$(pypath "$HERE/blind_verdict.py")" --probe "$(pypath "$HIL_BLIND_OUT/probe.log")" \
        --guard "$(pypath "$HIL_BLIND_OUT/guard.log")" \
        | tee "$HIL_BLIND_OUT/verdict.txt"
    rc=${PIPESTATUS[0]}
    log "запись: $HIL_BLIND_OUT"
    return "$rc"
}

main
