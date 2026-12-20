#!/usr/bin/env bash
# ============================================================================
# distro_switch.sh — смена дистрибутива ROS одним шагом для трёх плат (issue #6302).
#
# Плата берёт дистрибутив из чекаута: docker/<плата>/.env (ROS_DISTRO) и compose. Выкатка с ветки другого
# дистрибутива и есть переключение, отдельного механизма нет. Узлы разных дистрибутивов друг друга не слышат:
# ключ темы несёт хеш типа сообщения, и сообщения теряются молча. Обычная выкатка с restart_scope=all переводит
# платы по очереди, Vision → Sound → Main: около 40 с граф смешанный (прогон 49896574508: стоп и старт Vision
# 20:26:01–20:26:16, Main поднят в 20:26:52). С restart_scope=changed смешанный граф мог бы остаться надолго.
#
#   distro_switch.sh check <restart_scope> <плата>=<адрес>...
#       Зовётся до первого изменения на роботе. Сравнивает дистрибутив работающих контейнеров каждой платы
#       (переменная ROS_DISTRO контейнера) с дистрибутивом чекаута раннера (docker/<плата>/.env) и печатает
#       таблицу. Дистрибутив меняется, а restart_scope не all — отказ. Плата не ответила или дистрибутив
#       чекаута не прочитан — тоже отказ: решать не по чему. В $GITHUB_OUTPUT пишет switching=true|false,
#       при смене ещё from= и to=.
#   distro_switch.sh stop [--snapshot <имя>] <плата>=<адрес>...
#       Снимает стеки названных плат в названном порядке: `compose down`, затем по метке проекта то, что он
#       оставил (сервисы профилей). Сверяет, что контейнеров стека не осталось. Зовётся при switching=true:
#       после Pull на всех платах и до первого старта. Плата не сняла стек — отказ на ней, следующие платы
#       не трогаются.
#       С --snapshot после остановки каждой платы снимается копия её данных (scripts/deploy/data_snapshot.sh,
#       снимок <имя>/<плата> на самой плате): программы нового дистрибутива могут переписать файл так, что
#       прежние его не откроют. Снимок не снят — отказ на этой плате.
#
#   пример: DISTRO_SWITCH_SSH="sshpass -p open ssh $SSH_OPTS" \
#             distro_switch.sh check all main=ros2@10.1.1.10 sound=ros2@10.1.1.12 vision=ros2@10.1.1.11
#
# Платы: main, sound, vision — это и каталог docker/<плата>, и проект compose. Порядок остановки задаёт
# вызывающий: Main первой — на ней моторы.
#
# Окружение:
#   DISTRO_SWITCH_SSH   команда до платы, слова через пробел; адрес и команда платы добавляются в конец
#                       (по умолчанию ssh)
#   DISTRO_SWITCH_ROOT  корень чекаута раннера (по умолчанию — от места скрипта); для тестов
#   DISTRO_SWITCH_SUDO_PASSWORD  пароль sudo на плате для снимка данных (файлы данных принадлежат root)
#
# Коды возврата: 0 — можно продолжать; 1 — отказ, причина в строке ::error; 2 — скрипт вызван неверно.
# Тесты: scripts/deploy/tests/test_distro_switch.py, шаги выкатки — scripts/ci/tests/test_deploy_distro_switch_step.py.
# ============================================================================

set -uo pipefail

ROOT="${DISTRO_SWITCH_ROOT:-$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)}"
read -r -a ssh_command <<< "${DISTRO_SWITCH_SSH:-ssh}"

usage() {
    echo "distro_switch.sh: $1" >&2
    echo "  distro_switch.sh check <restart_scope> <плата>=<адрес>..." >&2
    echo "  distro_switch.sh stop [--snapshot <имя>] <плата>=<адрес>..." >&2
    exit 2
}

refuse() {
    echo "::error title=Смена дистрибутива ROS (#6302)::$*"
    exit 1
}

label_of() {
    case "$1" in
        main) echo "Main Pi" ;;
        sound) echo "Sound Pi" ;;
        vision) echo "Vision Pi" ;;
        *) return 1 ;;
    esac
}

# Пары <плата>=<адрес> разбираются один раз: имя платы уходит в команду оболочки на плате.
roles=()
addresses=()
parse_boards() {
    local pair role address
    [ "$#" -gt 0 ] || usage "не названа ни одна плата"
    for pair in "$@"; do
        role="${pair%%=*}"
        address="${pair#*=}"
        if [ "$role" = "$pair" ] || [ -z "$address" ]; then
            usage "'$pair' — нужно <плата>=<адрес>"
        fi
        label_of "$role" > /dev/null || usage "'$role' — плата main, sound или vision"
        roles+=("$role")
        addresses+=("$address")
    done
}

# on_board <адрес> <команда на плате>: печатает её вывод; код возврата — код команды до платы.
# Ввод закрыт: ssh читает stdin и забрал бы его у вызывающего (например, остаток скрипта, поданного через bash -s).
on_board() {
    "${ssh_command[@]}" "$1" "$2" < /dev/null 2>&1
}

# Дистрибутив чекаута раннера для платы; пусто — не прочитан.
target_distro() {
    sed -n 's/^ROS_DISTRO=//p' "$ROOT/docker/$1/.env" 2> /dev/null | tail -n 1 | tr -d '\r"'"'"
}

# Команда на плате: дистрибутивы работающих контейнеров стека через запятую или none.
# Сторонние контейнеры (роутер zenoh, мониторинг) переменной ROS_DISTRO не несут и в счёт не идут.
running_command() {
    # shellcheck disable=SC2016  # $ids, ${found} и шаблон Go разбирает плата
    local template='ids=$(docker ps -q --filter label=com.docker.compose.project=ROLE) || exit 1
if [ -z "$ids" ]; then echo DISTRO_RUNNING=none; exit 0; fi
found=$(docker inspect -f "{{range .Config.Env}}{{println .}}{{end}}" $ids \
  | sed -n "s/^ROS_DISTRO=//p" | sort -u | paste -sd, -)
echo "DISTRO_RUNNING=${found:-none}"'
    printf '%s' "${template//ROLE/$1}"
}

# Команда на плате: снять стек тем же вызовом, что шаг «Stop Containers», убрать то, что `compose down` оставил,
# и сказать, сколько контейнеров стека ещё работает. `compose down` не трогает сервисы профилей: на платах это
# cadvisor и promtail, а на Sound Pi ещё sensor-bridge — узел ROS на образе perception (замер 20.12.2026). Он
# остался бы на прежнем дистрибутиве рядом с поднятыми платами, поэтому остаток снимается по метке проекта.
#
# Со снимком (третий параметр — имя): каталоги данных называют контейнеры, поэтому их список берётся ДО остановки,
# а копия снимается ПОСЛЕ — файлы уже никто не пишет, и базам не нужны блокировки (scripts/deploy/data_snapshot.sh).
stop_command() {
    # shellcheck disable=SC2016  # $(...), $rest, $left и $dirs разбирает плата
    local template='cd ~/rob_box_project/docker/@ROLE@ || exit 1
dirs=""
if [ -n "@SNAP@" ]; then
  [ -f ../../scripts/deploy/data_snapshot.sh ] || { echo DISTRO_SNAPSHOT=noscript; exit 1; }
  dirs=$(bash ../../scripts/deploy/data_snapshot.sh dirs @ROLE@ | tr "\n" " ")
fi
bash ../../scripts/deploy/stop_report.sh --label "@LABEL@" run \
  docker compose down --remove-orphans --timeout 20
rest=$(docker ps -aq --filter label=com.docker.compose.project=@ROLE@)
if [ -n "$rest" ]; then
  echo "DISTRO_FORCED=$(echo "$rest" | wc -l)"
  docker rm -f $rest > /dev/null
fi
left=$(docker ps -q --filter label=com.docker.compose.project=@ROLE@ | wc -l)
echo "DISTRO_LEFT=$left"
if [ -n "@SNAP@" ] && [ "$left" -eq 0 ]; then
  if [ -z "$(echo $dirs)" ]; then
    echo DISTRO_SNAPSHOT=none
  elif SUDO_PASSWORD="@PASS@" DATA_SNAPSHOT_DIRS="$dirs" \
    bash ../../scripts/deploy/data_snapshot.sh take @SNAP@ @ROLE@; then
    echo DISTRO_SNAPSHOT=taken
  else
    echo DISTRO_SNAPSHOT=failed
  fi
fi'
    template="${template//@ROLE@/$1}"
    template="${template//@LABEL@/$2}"
    template="${template//@SNAP@/${3:-}}"
    printf '%s' "${template//@PASS@/${DISTRO_SWITCH_SUDO_PASSWORD:-}}"
}

check() {
    local scope="$1" index role address label target running answer verdict
    local switching=false from="" to=""
    shift
    parse_boards "$@"
    echo "Дистрибутив ROS: работающие контейнеры платы против чекаута выкатки"
    for index in "${!roles[@]}"; do
        role="${roles[$index]}"
        address="${addresses[$index]}"
        label="$(label_of "$role")"
        target="$(target_distro "$role")"
        [ -n "$target" ] \
            || refuse "в docker/$role/.env чекаута выкатки нет ROS_DISTRO: сравнивать не с чем." \
                "На роботе ничего не тронуто"
        answer="$(on_board "$address" "$(running_command "$role")")"
        running="$(sed -n 's/^DISTRO_RUNNING=//p' <<< "$answer" | tail -n 1)"
        if [ -z "$running" ]; then
            printf '%s\n' "$answer"
            refuse "$label не назвала дистрибутив работающих контейнеров (ssh или docker): решать не по чему." \
                "На роботе ничего не тронуто"
        fi
        if [ "$running" = none ]; then
            verdict="стек не работает"
        elif [ "$running" = "$target" ]; then
            verdict="совпадает"
        else
            verdict="СМЕНА"
            switching=true
            from="$running"
            to="$target"
        fi
        printf '  %-9s  работает: %-16s  чекаут: %-8s  %s\n' "$label" "$running" "$target" "$verdict"
    done
    if [ -n "${GITHUB_OUTPUT:-}" ]; then
        {
            echo "switching=$switching"
            echo "from=$from"
            echo "to=$to"
        } >> "$GITHUB_OUTPUT"
    fi
    if [ "$switching" != true ]; then
        echo "Смены дистрибутива нет."
        return 0
    fi
    if [ "$scope" != all ]; then
        refuse "выкатка меняет дистрибутив ROS ($from → $to), а restart_scope=$scope. Узлы разных дистрибутивов" \
            "друг друга не слышат: платы переводятся только вместе. Запустите выкатку с restart_scope=all." \
            "На роботе ничего не тронуто"
    fi
    echo "Смена дистрибутива: $from → $to. Стеки всех плат будут сняты до первого старта."
}

stop() {
    local index role address label answer left forced snapshot="" taken
    if [ "${1:-}" = "--snapshot" ]; then
        [ "$#" -ge 2 ] || usage "stop --snapshot: нужно имя снимка"
        # Имя уходит в команду оболочки на плате и в имя каталога: только строчные буквы, цифры, точка, дефис.
        snapshot="$(printf '%s' "$2" | tr '[:upper:]' '[:lower:]' | tr -c 'a-z0-9._-' '-')"
        [[ "$snapshot" =~ ^[a-z0-9] ]] || usage "stop --snapshot: имя снимка '$2' начинается не с буквы или цифры"
        [[ "${DISTRO_SWITCH_SUDO_PASSWORD:-}" =~ ^[A-Za-z0-9._@%+=:,-]*$ ]] \
            || usage "DISTRO_SWITCH_SUDO_PASSWORD: только буквы, цифры и знаки . _ @ % + = : , -"
        shift 2
    fi
    parse_boards "$@"
    for index in "${!roles[@]}"; do
        role="${roles[$index]}"
        address="${addresses[$index]}"
        label="$(label_of "$role")"
        echo "━━ $label: снимаю стек до старта плат на новом дистрибутиве"
        answer="$(on_board "$address" "$(stop_command "$role" "$label" "$snapshot")")"
        printf '%s\n' "$answer"
        forced="$(sed -n 's/^DISTRO_FORCED=//p' <<< "$answer" | tail -n 1 | tr -d '[:space:]')"
        [ -z "$forced" ] || echo "$label: вне профилей compose по умолчанию сняты по метке проекта: $forced"
        left="$(sed -n 's/^DISTRO_LEFT=//p' <<< "$answer" | tail -n 1 | tr -d '[:space:]')"
        taken="$(sed -n 's/^DISTRO_SNAPSHOT=//p' <<< "$answer" | tail -n 1 | tr -d '[:space:]')"
        if [ "$taken" = noscript ]; then
            refuse "$label: в чекауте платы нет scripts/deploy/data_snapshot.sh — снимок данных снять нечем." \
                "Стек $label не тронут. Выкатка остановлена"
        fi
        if [ "$left" != 0 ]; then
            refuse "$label не сняла стек (контейнеров осталось: ${left:-плата не ответила}). Выкатка остановлена:" \
                "платы на новом дистрибутиве не подняты. Повторите выкатку или верните прежний дистрибутив" \
                "выкаткой с точки возврата"
        fi
        [ -n "$snapshot" ] || continue
        case "$taken" in
            taken) echo "$label: снимок данных $snapshot/$role снят при остановленном стеке" ;;
            none) echo "$label: каталогов данных на запись у стека не было — снимать нечего" ;;
            *)
                refuse "$label: снимок данных $snapshot/$role не снят (${taken:-плата не ответила}). Без снимка" \
                    "откат не вернёт данные. Выкатка остановлена: стек $label снят, платы на новом дистрибутиве" \
                    "не подняты. Повторите выкатку или верните прежний дистрибутив выкаткой с точки возврата"
                ;;
        esac
    done
    echo "Стеки сняты: ${roles[*]}."
}

mode="${1:-}"
[ "$#" -gt 0 ] && shift
case "$mode" in
    check)
        [ "$#" -ge 2 ] || usage "check: нужны restart_scope и платы"
        check "$@"
        ;;
    stop)
        stop "$@"
        ;;
    *) usage "первый аргумент — check или stop" ;;
esac
