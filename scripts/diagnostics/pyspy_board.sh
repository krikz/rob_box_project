#!/usr/bin/env bash
# pyspy_board.sh — плата: py-spy снимает профиль процесса узла и печатает его (raw) в stdout (#6925).
#
# Зовёт scripts/diagnostics/pyspy_profile.sh с ПК (`ssh <плата> bash -s < pyspy_board.sh`); руками не нужен.
# Параметры — окружением: PYSPY_CONTAINER, PYSPY_NODE (регулярное выражение по командной строке, пусто — единственный
# python), PYSPY_SECONDS, PYSPY_RATE, PYSPY_VERSION, PYSPY_INDEX. Журнал — в stderr.
#
# Только чтение: бинарь py-spy — во временном каталоге /tmp/pyspy.XXXXXX (убирается trap'ом при любом исходе), запись —
# из одноразового контейнера на образе узла в пространстве PID узла (`--pid=container:<узел> --cap-add SYS_PTRACE
# --network none`), `--nonblocking`: узел не останавливается. В контейнер узла ничего не кладётся.
#
# Коды: 3 — контейнера нет или он не работает; 4 — процесс не найден или их несколько; 5 — py-spy не скачался или не
# записал.
set -euo pipefail

: "${PYSPY_CONTAINER:?}" "${PYSPY_SECONDS:?}" "${PYSPY_RATE:?}" "${PYSPY_VERSION:?}" "${PYSPY_INDEX:?}"
PYSPY_NODE="${PYSPY_NODE:-}"
PROC_ROOT="${PYSPY_PROC_ROOT:-/proc}"

log() { printf '[pyspy %s] %s\n' "$(hostname)" "$*" >&2; }

dir=$(mktemp -d "${TMPDIR:-/tmp}/pyspy.XXXXXX")
trap 'rm -rf "$dir"' EXIT

state=$(docker inspect -f '{{.State.Status}}|{{.Config.Image}}' "$PYSPY_CONTAINER" 2>/dev/null) \
    || { log "контейнера $PYSPY_CONTAINER нет"; exit 3; }
[ "${state%%|*}" = running ] || { log "$PYSPY_CONTAINER в состоянии ${state%%|*}"; exit 3; }
image="${state#*|}"

# Процессы контейнера: PID хоста и командная строка (docker top). PID внутри контейнера — последнее поле NSpid.
listing=$(docker top "$PYSPY_CONTAINER" -eo pid,args | tail -n +2)
if [ -n "$PYSPY_NODE" ]; then
    found=$(PATTERN="$PYSPY_NODE" awk '{pid = $1; $1 = ""; sub(/^ /, ""); if ($0 ~ ENVIRON["PATTERN"]) print pid}' \
        <<<"$listing")
else
    # Единственный python, кроме обёрток `ros2 run` / `ros2 launch`.
    found=$(awk '{exe = $2; sub(/.*\//, "", exe)}
        exe ~ /^python3?[0-9.]*$/ && $0 !~ /\/ros2 (run|launch) / {print $1}' <<<"$listing")
fi
count=$(grep -c . <<<"$found" || true)
if [ "$count" -gt 1 ]; then
    # Образец по имени узла ловит и обёртку `ros2 run <пакет> <узел>`: её профиль узла не покажет — без обёрток.
    found=$(awk 'NR == FNR {keep[$1] = 1; next} ($1 in keep) && $0 !~ /\/ros2 (run|launch) / {print $1}' \
        <(printf '%s\n' "$found") <(printf '%s\n' "$listing"))
    count=$(grep -c . <<<"$found" || true)
fi
if [ "$count" -gt 1 ] && [ -n "$PYSPY_NODE" ]; then
    # Имя узла бывает и в аргументах чужого процесса (`process_guard.py run rtabmap icp_odometry odom_tf_ahead`, Мотор
    # 22.12): тогда — тот, у кого образец в самой программе (бинарь, скрипт python или модуль `-m`).
    found=$(PATTERN="$PYSPY_NODE" awk '
        NR == FNR {keep[$1] = 1; next}
        !($1 in keep) {next}
        {
            program = $2
            if (program ~ /(^|\/)python3?[0-9.]*$/) {
                for (i = 3; i <= NF; i++) {
                    if ($i == "-m") { program = $(i + 1); break }
                    if ($i !~ /^-/) { program = $i; break }
                }
            }
            if (program ~ ENVIRON["PATTERN"]) print $1
        }' <(printf '%s\n' "$found") <(printf '%s\n' "$listing"))
    count=$(grep -c . <<<"$found" || true)
fi
if [ "$count" -ne 1 ]; then
    log "процесс «${PYSPY_NODE:-python}» в $PYSPY_CONTAINER: нашлось $count, нужен ровно один (--node <образец>):"
    printf '%s\n' "$listing" | cut -c1-200 >&2
    exit 4
fi
host_pid="$found"
inner_pid=$(awk '/^NSpid:/ {print $NF}' "$PROC_ROOT/$host_pid/status" 2>/dev/null || true)
[[ "$inner_pid" =~ ^[0-9]+$ ]] || { log "PID $host_pid: NSpid не прочитан"; exit 4; }
command_line=$(awk -v p="$host_pid" '$1 == p {$1 = ""; print substr($0, 2, 160)}' <<<"$listing")
log "процесс: PID $host_pid (в контейнере $inner_pid): $command_line"

# py-spy с PyPI: колесо manylinux этой архитектуры; sha256 — из ответа PyPI.
python3 - "$PYSPY_INDEX" "$PYSPY_VERSION" "$(uname -m)" "$dir" <<'PY' || exit 5
import hashlib
import json
import os
import sys
import urllib.request
import zipfile

index, version, arch, out = sys.argv[1:5]
meta = json.load(urllib.request.urlopen(f"{index}/py-spy/{version}/json", timeout=30))
wheels = [
    item for item in meta["urls"]
    if item["packagetype"] == "bdist_wheel" and "manylinux" in item["filename"] and arch in item["filename"]
]
if not wheels:
    sys.exit(f"py-spy {version}: колеса manylinux {arch} нет")
wheel = wheels[0]
data = urllib.request.urlopen(wheel["url"], timeout=120).read()
if hashlib.sha256(data).hexdigest() != wheel["digests"]["sha256"]:
    sys.exit(f"{wheel['filename']}: sha256 не сходится с PyPI")
archive = os.path.join(out, "wheel.zip")
with open(archive, "wb") as handle:
    handle.write(data)
with zipfile.ZipFile(archive) as unpacked:
    member = next((name for name in unpacked.namelist() if name.endswith(".data/scripts/py-spy")), None)
    if member is None:
        sys.exit(f"{wheel['filename']}: бинаря py-spy в колесе нет")
    with open(os.path.join(out, "py-spy"), "wb") as binary:
        binary.write(unpacked.read(member))
os.chmod(os.path.join(out, "py-spy"), 0o755)
os.remove(archive)
print(f"py-spy: {wheel['filename']}", file=sys.stderr)
PY

# Запись: файлы — владельцу каталога (иначе они root и trap их не уберёт).
log "записываю ${PYSPY_SECONDS} с × ${PYSPY_RATE} Гц"
# shellcheck disable=SC2016 # переменные — внутри одноразового контейнера
record='/pyspy/py-spy record --pid "$1" --duration "$2" --rate "$3" --nonblocking --threads --format raw'
record+=' -o /pyspy/out.txt >/pyspy/record.log 2>&1; code=$?; chown -R "$4" /pyspy; exit $code'
if ! docker run --rm --pid="container:$PYSPY_CONTAINER" --cap-add SYS_PTRACE --network none \
    -v "$dir:/pyspy" --entrypoint /bin/sh "$image" -c "$record" \
    sh "$inner_pid" "$PYSPY_SECONDS" "$PYSPY_RATE" "$(id -u):$(id -g)" >&2; then
    log "py-spy не записал: $(tail -n 3 "$dir/record.log" 2>/dev/null | tr '\n' ' ')"
    exit 5
fi
[ -s "$dir/out.txt" ] || { log "профиль пустой: процесс всё окно спал или py-spy его не видит"; exit 5; }
cat "$dir/out.txt"
