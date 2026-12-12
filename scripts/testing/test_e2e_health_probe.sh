#!/usr/bin/env bash
# Advisory health probe contract: failures are represented in JSON and never
# become the functional e2e exit status.
# set -e обязателен: без него `printf 'health probe contract: PASS'` в конце
# выполнялся ВСЕГДА — в том числе когда python3 недоступен и обе питоновские
# части свалились. Тест печатал PASS, ничего не проверив (наблюдалось на
# dev-машине под Windows 22.09.2026). Это ровно тот «красивый PASS», против
# которого ADR-0018.
set -eu
ROOT="$(cd "$(dirname "$0")/../.." && pwd)"
command -v python3 >/dev/null 2>&1 || {
    printf 'health probe contract: SKIP — нет python3 (проба его требует)\n' >&2
    exit 1
}
source "$ROOT/scripts/ci/e2e/e2e_voice_lib.sh"
probe="$(ROBOT_SSH=true observe_step unit 2>&1)"
python3 - "$probe" <<'PY'
import json, sys
snapshot = json.loads(sys.argv[1])
assert snapshot["step"] == "unit"
assert "raw" in snapshot
assert snapshot["hz"] == {}, snapshot  # замера не было — ключей тем нет (ADR-0018)
PY

# --- Частота тем: команда идёт в контейнер через ros_tool.sh -----------------
# До 12.12.2026 проба звала `timeout 8 ros2 topic hz` на ХОСТЕ платы, где ros2 нет: rc=127 и ни одной частоты
# (запуск 48901399348). Здесь строка пробы проходит те же три оболочки, что на роботе:
#   поддельный ssh     исполняет её как оболочка платы:  bash -c "<строка>";
#   поддельный docker  исполняет скрипт из `docker exec voice-assistant bash -c '<скрипт>'` как оболочка контейнера,
#                      подменив в нём только путь /ros_scripts/ros_tool.sh на поддельный инструмент.
# Так проверяются и кавычки: $topic обязан раскрыться в третьей оболочке, а не в первой.
work="$(mktemp -d)"
trap 'rm -rf "$work"' EXIT
cat > "$work/ssh" <<'SH'
#!/usr/bin/env bash
printf '%s\n' "$1" >> "$FAKE_SSH_LOG"
PATH="$FAKE_BIN:$PATH" bash -c "$1"
SH
cat > "$work/docker" <<'SH'
#!/usr/bin/env bash
case "$1" in
    ps) printf 'voice-assistant|Up 2 hours (healthy)\n' ;;
    exec)
        if [ "$2" != "voice-assistant" ] || [ "$3" != "bash" ] || [ "$4" != "-c" ] || [ $# -ne 5 ]; then
            echo "docker: неожиданный вызов: $*" >&2
            exit 64
        fi
        bash -c "${5//\/ros_scripts\/ros_tool.sh/$FAKE_BIN/ros_tool}"
        ;;
    *)
        echo "docker: неожиданный вызов: $*" >&2
        exit 64
        ;;
esac
SH
cat > "$work/ros_tool" <<'SH'
#!/usr/bin/env bash
# ros_tool.sh -t <секунды> ros2 topic hz <тема> --window 3: тема — шестой аргумент. Код 124 — остановлен по сроку.
printf '%s\n' "$*" >> "$FAKE_TOOL_LOG"
case "$6" in
    /scan) printf 'average rate: 10.211\n\tmin: 0.099s max: 0.101s std dev: 0.00050s window: 3\naverage rate: 9.98\n' ;;
    /odom) printf 'average rate: 49.7\n' ;;
esac
exit 124
SH
chmod +x "$work/ssh" "$work/docker" "$work/ros_tool"
export FAKE_BIN="$work" FAKE_SSH_LOG="$work/ssh.log" FAKE_TOOL_LOG="$work/tool.log"
: > "$FAKE_SSH_LOG"
: > "$FAKE_TOOL_LOG"
probe="$(ROBOT_SSH="$work/ssh" observe_step unit 2>&1)"
python3 - "$probe" "$FAKE_SSH_LOG" "$FAKE_TOOL_LOG" <<'PY'
import json, sys
snapshot = json.loads(sys.argv[1])
ssh_log = open(sys.argv[2], encoding="utf-8").read()
tool_log = sorted(open(sys.argv[3], encoding="utf-8").read().splitlines())
assert snapshot["probe_rc"] == 0, snapshot
# Последняя «average rate» по теме: первая строка /scan (10.211) перекрыта второй.
assert snapshot["hz"] == {"/scan": 9.98, "/odom": 49.7}, snapshot
assert snapshot["hz_from"] == "voice-assistant", snapshot  # откуда мерили: не с Main Pi, а через роутеры плат
assert "voice-assistant|Up 2 hours" in snapshot["raw"], snapshot
assert "hz /scan: average rate: 9.98" in snapshot["raw"], snapshot
# Команда ROS идёт в контейнер, а не на хост платы.
ros_lines = [line for line in ssh_log.splitlines() if "ros2" in line]
assert ros_lines, ssh_log
assert all(line.startswith("docker exec voice-assistant ") for line in ros_lines), ssh_log
# Срок считает ros_tool.sh -t (SIGINT), а не timeout (SIGTERM узел CLI не останавливает, #5242).
assert "timeout " not in ssh_log, ssh_log
assert tool_log == ["-t 8 ros2 topic hz /odom --window 3", "-t 8 ros2 topic hz /scan --window 3"], tool_log
PY

# Срок пробы задаёт E2E_HEALTH_HZ_SEC.
: > "$FAKE_TOOL_LOG"
E2E_HEALTH_HZ_SEC=5 ROBOT_SSH="$work/ssh" observe_step unit > /dev/null 2>&1
grep -q -- '^-t 5 ros2 topic hz /scan --window 3$' "$FAKE_TOOL_LOG" || {
    printf 'health probe contract: FAIL — E2E_HEALTH_HZ_SEC=5 не дошёл до ros_tool.sh:\n' >&2
    cat "$FAKE_TOOL_LOG" >&2
    exit 1
}
printf 'health probe contract: PASS\n'
