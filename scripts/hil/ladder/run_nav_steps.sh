#!/usr/bin/env bash
# Ступени 4–7 раздела 4.5 на стенде HIL одной командой: две прямые цели подряд, пропуски такта, доля ядра контроллера.
# Норма и разбор — docs/runbooks/lyrical-first-trial.md §4.5, вердикт — nav_steps_verdict.py.
#
#   scripts/hil/ladder/run_nav_steps.sh [--out <каталог>]
#
# Стенд уже поднят (scripts/hil/hil.sh on) в мире polygon, робот у точки старта: цели стоят за проёмами 0,90 и 0,95 м.
# Другой мир — свои цели в HIL_NAV_STEPS_GOALS. Скрипт:
#   0. проверяет замок HIL на Main и изоляцию (lib/isolation.sh). Нет — выход 2 до первой цели;
#   1. кладёт пробу checks/probe.py в контейнер gazebo;
#   2. снимает процессы Nav2 на Main: номера controller_server и bt_navigator и такты процессора у первого;
#   3. шлёт две цели, вторую — сразу за итогом первой, и снимает процессы ещё раз;
#   4. забирает журналы nav2 и followpath-watchdog за это время. Записи и вердикт — в каталоге --out.
# Выход: 0 — отказов нет; 1 — есть FAIL; 2 — отказ до команд (изоляция) или сбой стенда.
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

: "${HIL_NAV_STEPS_OUT:=$PWD/hil_nav_steps_$(date -u +%Y%m%dT%H%M%SZ)}"
: "${HIL_NAV_STEPS_GOALS:=3.0,0.0,0 5.0,0.0,0}"
: "${HIL_NAV_STEPS_TIMEOUT_S:=150}"
: "${HIL_NAV_STEPS_CAN_SECS:=2}"
: "${PYTHON:=python3}"

while [ "$#" -gt 0 ]; do
    case "$1" in
        --out) HIL_NAV_STEPS_OUT="${2:?--out без каталога}"; shift 2 ;;
        *) sed -n '2,15p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//' >&2; exit 2 ;;
    esac
done

fail() { printf 'nav-steps: %s\n' "$*" >&2; exit 2; }
log() { printf '[nav-steps %s] %s\n' "$(date -u +%H:%M:%SZ)" "$*"; }
# shellcheck disable=SC1091
. "$REPO_ROOT/scripts/hil/lib/isolation.sh"

push_probe() {
    # shellcheck disable=SC2029
    tr -d '\r' <"$REPO_ROOT/scripts/hil/checks/probe.py" | ssh "${SSHO[@]}" "$HIL_SANDBOX_HOST" \
        "mkdir -p '$HIL_REMOTE_DIR/ladder' && cat > '$HIL_REMOTE_DIR/ladder/probe.py' && docker cp '$HIL_REMOTE_DIR/ladder/probe.py' '$GZ:/hil_probe.py'"
}

# Процессы контейнера видны хозяину платы: номера и такты процессора берём у него.
nav2_processes() {  # nav2_processes <файл>
    ssh "${SSHO[@]}" "$HIL_MAIN_HOST" bash -s >"$HIL_NAV_STEPS_OUT/$1" <<'REMOTE' || fail "процессы Nav2 на Main не прочитаны"
controller=$(pgrep -o -f 'lib/nav2_controller/controller_server')
navigator=$(pgrep -o -f 'lib/nav2_bt_navigator/bt_navigator')
echo "controller_server ${controller:-absent} $(awk '{print $14 + $15}' "/proc/$controller/stat" 2>/dev/null)"
echo "bt_navigator ${navigator:-absent}"
echo "clock $(date +%s.%N) $(getconf CLK_TCK)"
REMOTE
}

send_goal() {  # send_goal <номер> <x,y,курс°>: ждёт итог; шум zenoh отрезан
    log "цель $1: $2, срок $HIL_NAV_STEPS_TIMEOUT_S с"
    rsh "$HIL_SANDBOX_HOST" "docker exec '$GZ' $SIM_TOOL python3 -u /hil_probe.py nav --goal $2 --timeout $HIL_NAV_STEPS_TIMEOUT_S" 2>&1 \
        | grep -v -i -E 'zenoh|^\s*$' >"$HIL_NAV_STEPS_OUT/goal_$1.txt"
    log "цель $1: $(grep -E ' (NAV_RESULT|ERROR) ' "$HIL_NAV_STEPS_OUT/goal_$1.txt" | tail -n 1)"
}

take_log() {  # take_log <контейнер> <с какого времени> <файл>
    rsh "$HIL_MAIN_HOST" "docker logs -t --since $2 $1 2>&1" >"$HIL_NAV_STEPS_OUT/$3" || fail "журнал $1 не забран"
}

main() {
    local goals since goal number=0
    read -r -a goals <<<"$HIL_NAV_STEPS_GOALS"
    [ "${#goals[@]}" -eq 2 ] || fail "HIL_NAV_STEPS_GOALS: целей ${#goals[@]}, нужны две — вторая проверяет, что bt_navigator пережил первую"
    mkdir -p "$HIL_NAV_STEPS_OUT" || fail "не создать $HIL_NAV_STEPS_OUT"
    stand_locked
    stand_isolation "$HIL_NAV_STEPS_CAN_SECS"
    push_probe || fail "проба не скопирована в $GZ"

    since=$(rsh "$HIL_MAIN_HOST" "date +%s") || fail "время Main не прочитано"
    nav2_processes processes_before.txt
    for goal in "${goals[@]}"; do
        number=$((number + 1))
        send_goal "$number" "$goal"
    done
    nav2_processes processes_after.txt
    take_log nav2 "$since" nav2.log
    take_log followpath-watchdog "$since" watchdog.log

    "$PYTHON" "$(pypath "$HERE/nav_steps_verdict.py")" "$(pypath "$HIL_NAV_STEPS_OUT")" | tee "$HIL_NAV_STEPS_OUT/verdict.txt"
    local rc=${PIPESTATUS[0]}
    log "запись: $HIL_NAV_STEPS_OUT"
    return "$rc"
}

main
