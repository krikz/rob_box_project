#!/bin/bash
# Короткоживущая команда ROS в работающем контейнере: проба деплоя, CLI, сценарий стенда (#5242, ADR-0179 §2 п. 8).
#
#   docker exec <контейнер> /ros_scripts/ros_tool.sh ros2 topic list
#   docker exec <контейнер> /ros_scripts/ros_tool.sh -t 9 ros2 topic hz /scan
#   docker exec <контейнер> /ros_scripts/ros_tool.sh python3 /tmp/probe.py
#
# Узел службы живёт часами и работает в режиме peer: его запускает ros_with_namespace.sh. Команда-инструмент живёт
# секунды. Запущенная как служба, она оставляет память в долгоживущих узлах платы. Робот, 11.12.2026, 50 таких
# узлов подряд на Main Pi: +44 МиБ в процессах ROS платы. Причин две:
#   1. Режим peer. Узел открывает прямой линк к каждому узлу платы, и у каждого остаётся около 25 КиБ.
#   2. Сообщение в /parameter_events, которое публикует каждый новый узел. У процессов со слушателем TF (серверы
#      nav2, rtabmap, icp_odometry) есть скрытый узел, который никто не крутит. Его подписка копит до 1000
#      сообщений, и каждое сообщение держит приёмный буфер zenoh 64 КиБ.
#
# Скрипт запускает команду с ZENOH_CONFIG_OVERRIDE (rmw_zenoh 0.1.11 читает эту переменную):
#   mode="client"    сессия только с роутером платы, прямых линков к узлам нет;
#   access_control   сообщения этой команды в /parameter_events из её сессии не выходят.
# С этой переменной те же 50 узлов оставляют в процессах ROS платы от 1,7 до 4,9 МиБ (три серии). Граф, темы
# и сервисы команда видит как прежде: данные идут через роутер платы. Файл конфига сессии не меняется, узлы служб
# читают его в режиме peer.
#
# Ограничения. Команда, которая сама публикует в /parameter_events, через этот скрипт данные не отправит.
# Роутер платы недоступен — команда завершается с кодом 1 за 3 с; как служба она показала бы пустой граф с кодом 0.
#
# -m peer       режим сессии не менять: только запрет своих сообщений в /parameter_events. Для команды на другом
#               хосте, чем платы робота, — пробы стенда в контейнере сима на песочнице. Прямых линков к узлам плат
#               у неё нет и в режиме peer, а путь данных от сима (/clock, правда Gazebo) остаётся прямым.
#               По умолчанию -m client.
# -t <секунды>  остановить команду по времени: SIGINT всей группе процессов команды, через 5 с — SIGKILL. Код
#               возврата 124 — остановлена по времени, 137 — пришлось убить. Причина ключа: `timeout N ros2 topic hz`
#               шлёт SIGTERM, узел CLI от него не завершается и остаётся в контейнере после выхода docker exec.
#               Время считает сам скрипт (python3), а не `timeout`: `timeout -s INT -k 5` из uutils coreutils
#               (Ubuntu 26.04) убивает команду сразу, без SIGINT.
#
# Запас памяти (#5743). Команда живёт в cgroup контейнера и делит лимит памяти с его службой. Робот, 14.12.2026:
# две команды `ros2 topic bw` в `sensor-bridge` (лимит 128 МиБ, служба занимает 58) — 7 OOM-kill за две минуты,
# ядро трижды убило сам мост платы датчиков. Процесс `ros2` занимает 37–39 МиБ, демон ros2, которого он поднимает, —
# ещё около 40 и остаётся в контейнере на два часа. Поэтому при запасе меньше ROS_TOOL_MIN_FREE_MB (по умолчанию
# 96 МиБ) команда не запускается: код возврата 3. Занятое — memory.current без страничного кэша файлов (file − shmem
# из memory.stat): кэш ядро отдаёт само. Лимита нет (memory.max = max, так на Main Pi) или файлы cgroup v2 не
# читаются — проверки нет. ROS_TOOL_MIN_FREE_MB=0 отключает проверку.
#
# Конфиг сессии берётся готовый: ZENOH_SESSION_CONFIG_URI контейнера, его при старте службы создал
# ros_with_namespace.sh. Если файла нет (новый контейнер `docker compose run`), скрипт создаёт его тем же
# ros_with_namespace.sh, без вывода. Свой вывод скрипт не печатает: stdout — только вывод команды.
#
# Журнал zenoh команды — только ошибки (RUST_LOG=zenoh=error). Службы работают с zenoh=info, и zenoh пишет журнал
# в stdout: у команды со своим узлом это пять лишних строк перед ответом. Другой уровень: ROS_TOOL_RUST_LOG.
#
# ROS_TOOL_RMW_LIBRARY, ROS_TOOL_CGROUP_ROOT и ROS_TOOL_SETUP_ROOT переопределяются только для проверки вне контейнера.

set -e

usage() {
    echo "ros_tool.sh: $1" >&2
    echo "  ros_tool.sh [-m peer|client] [-t <секунды>] <команда> [аргументы]" >&2
    echo "  пример: ros_tool.sh -t 9 ros2 topic hz /scan" >&2
    exit 2
}

TOOL_TIMEOUT=""
TOOL_MODE="client"
while [ $# -gt 0 ]; do
    case "$1" in
        -m)
            [ $# -ge 2 ] || usage "ключу -m нужен режим: peer или client"
            TOOL_MODE="$2"
            case "$TOOL_MODE" in
                peer | client) ;;
                *) usage "-m '$TOOL_MODE' — нужен режим peer или client" ;;
            esac
            shift 2
            ;;
        -t)
            [ $# -ge 2 ] || usage "ключу -t нужно число секунд"
            TOOL_TIMEOUT="$2"
            case "$TOOL_TIMEOUT" in
                "" | *[!0-9]*) usage "-t '$TOOL_TIMEOUT' — нужно целое число секунд" ;;
            esac
            shift 2
            ;;
        --)
            shift
            break
            ;;
        -*) usage "неизвестный ключ '$1'" ;;
        *) break ;;
    esac
done
[ $# -gt 0 ] || usage "нужна команда"

# Запас памяти контейнера (#5743): описание — в шапке. Проверка идёт до всего остального: команда, которой нет места,
# не должна тратить память даже на окружение ROS.
TOOL_MIN_FREE_MB="${ROS_TOOL_MIN_FREE_MB:-96}"
case "$TOOL_MIN_FREE_MB" in
    "" | *[!0-9]*) usage "ROS_TOOL_MIN_FREE_MB='$TOOL_MIN_FREE_MB' — нужно целое число МиБ" ;;
esac

is_number() {
    case "$1" in
        "" | *[!0-9]*) return 1 ;;
    esac
}

check_memory_headroom() {
    local root="${ROS_TOOL_CGROUP_ROOT:-/sys/fs/cgroup}" limit current file=0 shmem=0 key value
    [ "$TOOL_MIN_FREE_MB" -gt 0 ] || return 0
    [ -r "$root/memory.max" ] && [ -r "$root/memory.current" ] || return 0
    limit=$(<"$root/memory.max")
    current=$(<"$root/memory.current")
    # memory.max = max — лимита нет. Нечисловое значение — формат незнакомый, проверять нечем.
    is_number "$limit" && is_number "$current" || return 0
    if [ -r "$root/memory.stat" ]; then
        while read -r key value || [ -n "$key" ]; do
            case "$key" in
                file) file="$value" ;;
                shmem) shmem="$value" ;;
            esac
        done <"$root/memory.stat"
    fi
    is_number "$file" && is_number "$shmem" && [ "$file" -ge "$shmem" ] || file=0 shmem=0
    local mib=1048576
    local limit_mb=$((limit / mib)) used_mb=$(((current - file + shmem) / mib))
    local free_mb=$((limit_mb - used_mb))
    if [ "$free_mb" -lt "$TOOL_MIN_FREE_MB" ]; then
        echo "ros_tool.sh: команда не запущена: до лимита памяти контейнера $free_mb МиБ" \
            "(лимит $limit_mb, занято $used_mb), нужно не меньше $TOOL_MIN_FREE_MB." >&2
        echo "  Вместе со службой команда вышла бы за лимит, и ядро убило бы процесс службы (#5743)." >&2
        echo "  Запусти команду в контейнере с запасом: docker stats --no-stream <имя>." >&2
        echo "  Порог меняет ROS_TOOL_MIN_FREE_MB (МиБ); 0 — без проверки." >&2
        exit 3
    fi
}
check_memory_headroom

# Правило доступа zenoh: put этой сессии в ключи .../parameter_events/... наружу не уходит. Остальное разрешено.
# Точка с запятой внутри значения запрещена: rmw_zenoh делит ZENOH_CONFIG_OVERRIDE на пары по ней.
TOOL_ACCESS_CONTROL='access_control={enabled:true,default_permission:"allow",'
TOOL_ACCESS_CONTROL+='rules:[{id:"no_parameter_events",messages:["put"],flows:["egress"],permission:"deny",'
TOOL_ACCESS_CONTROL+='key_exprs:["**/parameter_events/**"]}],'
TOOL_ACCESS_CONTROL+='subjects:[{id:"any"}],policies:[{rules:["no_parameter_events"],subjects:["any"]}]}'
TOOL_OVERRIDE="$TOOL_ACCESS_CONTROL"
if [ "$TOOL_MODE" = client ]; then
    TOOL_OVERRIDE="mode=\"client\";$TOOL_OVERRIDE"
fi
# Переменная вызывающего сохраняется. Пары скрипта идут последними: при совпадении ключа действует последняя.
export ZENOH_CONFIG_OVERRIDE="${ZENOH_CONFIG_OVERRIDE:+$ZENOH_CONFIG_OVERRIDE;}$TOOL_OVERRIDE"
export RUST_LOG="${ROS_TOOL_RUST_LOG:-zenoh=error}"

# Окружение ROS: docker exec не проходит через точку входа образа. Признак готового окружения — AMENT_PREFIX_PATH,
# его выставляет setup.bash. `ros2` в PATH признаком не служит: в образах Lyrical обёртка ros2 стоит в PATH самого
# образа (/opt/robbox-venv/bin, #6392) и без окружения падает на `import ros2cli`.
if [ -z "${AMENT_PREFIX_PATH:-}" ]; then
    for setup in "${ROS_TOOL_SETUP_ROOT:-}/opt/ros/${ROS_DISTRO:-lyrical}/setup.bash" \
        "${ROS_TOOL_SETUP_ROOT:-}/ws/install/setup.bash"; do
        if [ -f "$setup" ]; then
            set +e
            # shellcheck disable=SC1090  # путь зависит от образа
            . "$setup"
            set -e
        fi
    done
fi

# Старый rmw_zenoh переменную не читает и молча запустил бы команду в режиме peer. Молчать об этом нельзя.
RMW_LIBRARY="${ROS_TOOL_RMW_LIBRARY:-/opt/ros/${ROS_DISTRO:-lyrical}/lib/librmw_zenoh_cpp.so}"
if [ -f "$RMW_LIBRARY" ] && ! grep -q -a ZENOH_CONFIG_OVERRIDE "$RMW_LIBRARY"; then
    echo "ros_tool.sh: rmw_zenoh этого образа не читает ZENOH_CONFIG_OVERRIDE — команда идёт в режиме peer" >&2
fi

SESSION_CONFIG="${ZENOH_SESSION_CONFIG_URI:-/tmp/zenoh_session_config.json5}"
if [ ! -s "$SESSION_CONFIG" ]; then
    if ! render_log=$(ZENOH_SESSION_CONFIG_OUT="$SESSION_CONFIG" "$(dirname "$0")/ros_with_namespace.sh" true 2>&1); then
        echo "ros_tool.sh: конфиг сессии $SESSION_CONFIG не создан:" >&2
        echo "$render_log" >&2
        exit 1
    fi
fi
export ZENOH_SESSION_CONFIG_URI="$SESSION_CONFIG"

if [ -z "$TOOL_TIMEOUT" ]; then
    exec "$@"
fi

# Ограничение по времени. Команда получает свою группу процессов: SIGINT приходит и обёртке `ros2 run`, и узлу,
# как по Ctrl-C в терминале. Зомби в счёт не идут: в контейнере без init их никто не убирает. Код таймера python3
# читает с дескриптора 3: в `docker top` остаётся строка `python3 /dev/fd/3 <секунды> <команда>`.
exec python3 /dev/fd/3 "$TOOL_TIMEOUT" "$@" 3<<'PY'
import os
import signal
import subprocess
import sys
import time

limit, command = float(sys.argv[1]), sys.argv[2:]
# Обработчики ставятся до запуска команды. Скрипт, запущенный в фоне, наследует SIGINT в состоянии «игнорировать»;
# команда унаследовала бы его и на SIGINT не ответила. Обработчик при exec сбрасывается в действие по умолчанию.
asked = []
for number in (signal.SIGINT, signal.SIGTERM):
    signal.signal(number, lambda received, frame: asked.append(received))
try:
    child = subprocess.Popen(command, start_new_session=True)
except OSError as error:
    print(f"ros_tool.sh: {command[0]}: {error.strerror}", file=sys.stderr)
    sys.exit(127 if isinstance(error, FileNotFoundError) else 126)


def running():
    """Число живых процессов в группе команды."""
    count = 0
    for entry in os.listdir("/proc"):
        if not entry.isdigit():
            continue
        try:
            with open(f"/proc/{entry}/stat", "rb") as source:
                state, _parent, group = source.read().rsplit(b")", 1)[1].split()[:3]
        except (OSError, ValueError, IndexError):
            continue
        if int(group) == child.pid and state != b"Z":
            count += 1
    return count


def send(number):
    try:
        os.killpg(child.pid, number)
    except ProcessLookupError:
        pass


deadline = time.monotonic() + limit
while child.poll() is None and time.monotonic() < deadline and not asked:
    time.sleep(0.05)
if child.poll() is not None and not asked:
    sys.exit(child.returncode if child.returncode >= 0 else 128 - child.returncode)

# Время вышло, или скрипт сам получил SIGINT или SIGTERM: команде — SIGINT, через 5 с — SIGKILL.
send(signal.SIGINT)
deadline = time.monotonic() + 5.0
while time.monotonic() < deadline and (child.poll() is None or running()):
    time.sleep(0.05)
if child.poll() is None or running():
    send(signal.SIGKILL)
    child.wait()
    sys.exit(137)
sys.exit(128 + asked[0] if asked else 124)
PY
