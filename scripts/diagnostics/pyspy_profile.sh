#!/usr/bin/env bash
# pyspy_profile.sh — где питоновский узел на плате тратит ядро: профиль py-spy только чтением (#6925).
#
#   scripts/diagnostics/pyspy_profile.sh <main|vision|sound> <контейнер> [--node <образец>] [--seconds 30]
#       [--rate 50] [--out <каталог>] [--host ros2@<адрес>]
#
# На плате (ssh, scripts/diagnostics/pyspy_board.sh): py-spy с PyPI (sha256 сверяется) во временный каталог, запись из
# одноразового контейнера на образе узла (`--pid=container:<узел> --cap-add SYS_PTRACE --network none`,
# `record --nonblocking --threads --format raw`), каталог убирается при любом исходе. В контейнер узла ничего не
# кладётся, узел не останавливается, sudo не нужен. На ПК: профиль в --out и сводка
# scripts/diagnostics/pyspy_summary.py — всего активных, по потокам, листья, «включительно», % одного ядра.
#
# --node — регулярное выражение по командной строке процесса (как `pgrep -f`): `lib/nav2_planner/planner_server `,
# `proximity_guard_node`; без --node — единственный python в контейнере (обёртки `ros2 run` не в счёт).
# Когда можно и сколько стоит — docs/runbooks/python-node-profiling.md.
#
# Коды: 0 — профиль на ПК; 2 — неверные аргументы; 3 — контейнера нет или он не работает; 4 — процесс не найден или
# их несколько; 5 — py-spy не скачался или не записал; 124 — срок; 255 — ssh.
set -euo pipefail

PYSPY_VERSION="${PYSPY_VERSION:-0.4.4}"
PYSPY_INDEX="${PYSPY_INDEX:-https://pypi.org/pypi}"
SSH_OPTS=(-o BatchMode=yes -o ConnectTimeout=15 -o ServerAliveInterval=10 -o ServerAliveCountMax=3)
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

usage() {
    sed -n '2,18p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//' >&2
    exit 2
}

[ "$#" -ge 2 ] || usage
board="$1"
container="$2"
shift 2
node=""
seconds=30
rate=50
out_dir="."
host=""
while [ "$#" -gt 0 ]; do
    [ "$#" -ge 2 ] || usage
    case "$1" in
        --node) node="$2" ;;
        --seconds) seconds="$2" ;;
        --rate) rate="$2" ;;
        --out) out_dir="$2" ;;
        --host) host="$2" ;;
        *) echo "pyspy_profile: непонятный ключ $1" >&2; usage ;;
    esac
    shift 2
done

case "$board" in
    main) default_host="ros2@10.1.1.10" ;;
    vision) default_host="ros2@10.1.1.21" ;;
    sound) default_host="ros2@10.1.1.22" ;;
    *) echo "pyspy_profile: плата — main, vision или sound, а не «$board»" >&2; exit 2 ;;
esac
host="${host:-$default_host}"
if ! [[ "$container" =~ ^[A-Za-z0-9][A-Za-z0-9_.-]*$ ]]; then
    echo "pyspy_profile: имя контейнера «$container»" >&2
    exit 2
fi
if ! [[ "$seconds" =~ ^[0-9]+$ ]] || [ "$seconds" -lt 1 ] || [ "$seconds" -gt 300 ]; then
    echo "pyspy_profile: --seconds 1…300, а не «$seconds»" >&2
    exit 2
fi
if ! [[ "$rate" =~ ^[0-9]+$ ]] || [ "$rate" -lt 1 ] || [ "$rate" -gt 250 ]; then
    echo "pyspy_profile: --rate 1…250, а не «$rate»" >&2
    exit 2
fi
mkdir -p "$out_dir"

raw="$out_dir/pyspy_${board}_${container}_$(date -u +%Y%m%dT%H%M%SZ).txt"
env_line=$(printf 'PYSPY_CONTAINER=%q PYSPY_NODE=%q PYSPY_SECONDS=%q PYSPY_RATE=%q PYSPY_VERSION=%q PYSPY_INDEX=%q' \
    "$container" "$node" "$seconds" "$rate" "$PYSPY_VERSION" "$PYSPY_INDEX")
code=0
timeout $((seconds + 240)) ssh "${SSH_OPTS[@]}" "$host" "$env_line bash -s" <"$HERE/pyspy_board.sh" >"$raw" || code=$?
if [ "$code" -ne 0 ]; then
    rm -f "$raw"
    echo "pyspy_profile: на $host не вышло (код $code) — причина выше" >&2
    exit "$code"
fi
echo "профиль: $raw" >&2
# Сводка — первым python, который действительно запускается (на Windows `python3` бывает заглушкой магазина).
for python_bin in python3 python py; do
    if "$python_bin" -c "import sys" >/dev/null 2>&1; then
        "$python_bin" "$HERE/pyspy_summary.py" "$raw" --seconds "$seconds" --rate "$rate" \
            || echo "pyspy_profile: сводка не вышла — профиль на месте" >&2
        exit 0
    fi
done
echo "pyspy_profile: python не нашёлся; сводка — pyspy_summary.py $raw --seconds $seconds --rate $rate" >&2
