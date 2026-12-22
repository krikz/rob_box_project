#!/usr/bin/env bash
# Запись тем для замеров пробы Э1 (docs/runbooks/quest-site-probe.md, раздел 4). Запускать на Main Pi.
#
#   probe_record.sh start <секунд>      запустить рекордер в контейнере на <секунд>
#   probe_record.sh status              идёт ли запись и что рекордер напечатал
#   probe_record.sh fetch <файл.csv>    забрать запись; можно, пока рекордер пишет
#   probe_record.sh stop                остановить рекордер и убрать его файлы из контейнера
#
# Рекордер только слушает темы (scripts/quest/probe_recorder.py). Разбор записи —
# scripts/quest/probe_stop_times.py. Контейнер задаёт PROBE_CONTAINER; по умолчанию nav2: в нём есть rclpy,
# geometry_msgs и sensor_msgs.
set -euo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
CONTAINER="${PROBE_CONTAINER:-nav2}"
DIR=/tmp/quest_probe
# Скобки в образце: pkill -f и pgrep -f смотрят и на строку оболочки, в которой запущены сами. Образец со
# скобками совпадает с процессом рекордера и не совпадает со своей записью в этой строке.
RECORDER_PATTERN="$DIR/[p]robe_recorder.py"
START_WAIT_S=20

usage() {
    sed -n '2,7p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//' >&2
    exit 2
}

in_container() {
    docker exec "$CONTAINER" bash -c "$1"
}

case "${1:-}" in
    start)
        seconds="${2:-}"
        case "$seconds" in
            '' | *[!0-9]*)
                echo "probe_record.sh start: секунд — целое число, пришло '${seconds}'" >&2
                exit 2
                ;;
        esac
        in_container "pkill -INT -f '$RECORDER_PATTERN'; rm -rf $DIR; mkdir -p $DIR"
        for file in probe_recorder.py probe_stop_times.py; do
            docker exec -i "$CONTAINER" bash -c "cat > $DIR/$file" <"$HERE/$file"
        done
        # ZENOH_SESSION_CONFIG_OUT: обёртка пишет конфиг сессии рекордера в свой файл и не трогает конфиг узлов
        # контейнера. Срок timeout длиннее записи: рекордер кончает сам, timeout — на случай, если он завис.
        docker exec -d -e ZENOH_SESSION_CONFIG_OUT="$DIR/session.json5" "$CONTAINER" \
            /ros_scripts/ros_with_namespace.sh bash -c \
            "source /opt/ros/\${ROS_DISTRO:?в контейнере не задан ROS_DISTRO}/setup.bash; exec timeout -s INT $((seconds + 15)) python3 $DIR/probe_recorder.py $DIR/record.csv $seconds >$DIR/recorder.log 2>&1"
        for _ in $(seq "$((START_WAIT_S * 2))"); do
            if in_container "grep -q 'RECORDER пишет' $DIR/recorder.log 2>/dev/null"; then
                in_container "grep RECORDER $DIR/recorder.log"
                exit 0
            fi
            sleep 0.5
        done
        echo "probe_record.sh start: рекордер не начал запись за ${START_WAIT_S} с. Его журнал:" >&2
        in_container "tail -n 20 $DIR/recorder.log 2>&1" >&2 || true
        exit 1
        ;;
    status)
        in_container "pgrep -af '$RECORDER_PATTERN' || echo 'рекордер не запущен'; grep RECORDER $DIR/recorder.log 2>/dev/null; wc -l $DIR/record.csv 2>/dev/null || true"
        ;;
    fetch)
        target="${2:-}"
        [ -n "$target" ] || usage
        docker exec "$CONTAINER" cat "$DIR/record.csv" >"$target"
        echo "$target: строк $(wc -l <"$target")"
        ;;
    stop)
        in_container "pkill -INT -f '$RECORDER_PATTERN'; sleep 1; grep RECORDER $DIR/recorder.log 2>/dev/null; rm -rf $DIR"
        echo "рекордер остановлен, $DIR в контейнере $CONTAINER убран"
        ;;
    *)
        usage
        ;;
esac
