#!/usr/bin/env bash
# ============================================================================
# set_katana_address.sh — перевести плату на новый адрес katana (issue #4375).
#
# Зачем. Три настройки хоста на плате указывают на сборочную машину katana, и
# деплой их не меняет (замер 09.12.2026, все три Pi):
#   /etc/docker/daemon.json         insecure-registries — у всех; registry-mirrors — у Main Pi
#   /etc/chuangong/chuangong.env    CHUANGONG_REGISTRY — у всех
#   /etc/apt/apt.conf.d/02proxy     прокси apt — у Main Pi
# Когда katana уйдёт из сети робота или получит имя, плата без этой правки не
# скачает образы, агент обновлений не увидит релиз, а apt на Main Pi встанет.
#
# Что делает. Заменяет адрес katana в этих трёх файлах, сохраняя порты:
#   set_katana_address.sh --from 10.1.1.249 --to katana.lab.in.robbox.tech
# Без --apply только печатает, что изменилось бы (diff по каждому файлу), и
# ничего не пишет. В обоих режимах проверяет, что по новому адресу отвечают
# реестр и прокси apt: адрес с опечаткой отрезал бы плату от образов.
# С --apply записывает файлы через sudo и перечитывает настройки docker
# сигналом (`systemctl reload docker`): контейнеры при этом не перезапускаются.
# Затем сверяет по `docker info`, что docker называет те же адреса, что файл.
# Повторный вызов доводит дело до конца: если файл уже записан, а docker его
# ещё не перечитал (прошлый вызов оборвался), перечитывание делается сейчас.
#
# В insecure-registries новый адрес добавляется рядом со старым: пока
# репозиторий не переведён на новый адрес, деплой и откат скачивают образы по
# старому имени, и docker должен по-прежнему пускать к старому реестру.
# Убрать старый — тот же вызов с --drop-old.
# В registry-mirrors, CHUANGONG_REGISTRY и прокси apt адрес заменяется сразу:
# недоступный адрес там означает ожидание до таймаута.
#
# Откат — тот же вызов с переставленными --from и --to.
# Порядок переезда целиком — docs/runbooks/katana-address-move.md.
#
# Параметры:
#   --from <адрес>   нынешний адрес katana (IP или имя, без порта и схемы)
#   --to <адрес>     новый адрес katana (IP или имя, без порта и схемы)
#   --apply          записать (нужен sudo); без него — только показать
#   --drop-old       убрать старый адрес и из insecure-registries
#   --no-probe       не проверять, отвечает ли новый адрес (katana ещё не переехала)
#   --root <каталог> корень, под которым лежит /etc (для тестов)
# Переменная SET_KATANA_SUDO — команда повышения прав (по умолчанию sudo).
#
# Коды возврата: 0 — сделано или менять нечего; 1 — файл не разобран, новый
# адрес не отвечает, запись не прошла либо docker после перечитывания называет
# не те адреса, что файл; 2 — неверные параметры.
# ============================================================================

set -uo pipefail

old=""
new=""
apply=0
drop_old=0
probe=1
root=""
sudo_cmd="${SET_KATANA_SUDO-sudo}"

# Справка — шапка этого файла. Скрипт, поданный через `bash -s`, своего файла не видит.
usage() {
    local first=""
    if [ -r "$0" ] && read -r first < "$0" && [[ "$first" == '#!'* ]]; then
        awk 'NR > 2 && /^# ====/ { exit } NR > 2 { sub(/^# ?/, ""); print }' "$0"
    else
        echo "set_katana_address.sh --from <адрес> --to <адрес> [--apply] [--drop-old] [--no-probe]"
    fi
}

while [ "$#" -gt 0 ]; do
    case "$1" in
        --from)
            old="${2:-}"
            shift 2 || { usage >&2; exit 2; }
            ;;
        --to)
            new="${2:-}"
            shift 2 || { usage >&2; exit 2; }
            ;;
        --apply)
            apply=1
            shift
            ;;
        --drop-old)
            drop_old=1
            shift
            ;;
        --no-probe)
            probe=0
            shift
            ;;
        --root)
            root="${2:-}"
            shift 2 || { usage >&2; exit 2; }
            ;;
        -h | --help)
            usage
            exit 0
            ;;
        *)
            echo "set_katana_address: неизвестный параметр: $1" >&2
            usage >&2
            exit 2
            ;;
    esac
done

# Адрес — имя или IP без порта, схемы и пути: порты у реестра и прокси разные и остаются прежними.
valid_host() { [[ "$1" =~ ^[A-Za-z0-9]([A-Za-z0-9.-]*[A-Za-z0-9])?$ ]]; }
if ! valid_host "$old" || ! valid_host "$new"; then
    echo "set_katana_address: нужны --from и --to — имя или IP без порта и схемы (получено: '$old' → '$new')" >&2
    exit 2
fi
if [ "$old" = "$new" ]; then
    echo "set_katana_address: --from и --to совпадают ('$old') — менять нечего" >&2
    exit 2
fi
if ! command -v python3 > /dev/null 2>&1; then
    echo "set_katana_address: нет python3 — файлы не разобрать" >&2
    exit 1
fi

DAEMON_JSON="$root/etc/docker/daemon.json"
CHUANGONG_ENV="$root/etc/chuangong/chuangong.env"
APT_PROXY="$root/etc/apt/apt.conf.d/02proxy"

work="$(mktemp -d)"
trap 'rm -rf "$work"' EXIT

# Новое содержимое каждого файла считает python: daemon.json — как JSON (чужие ключи
# не трогаются, битый файл — отказ), остальные два — заменой адреса как отдельного слова.
# Строки плана:
#   changed|same|absent|broken <путь> [<новый файл>|<причина>]   — состояние файла
#   probe <url>                — что должно отвечать по новому адресу
#   docker <адрес> yes|no      — должен ли docker называть адрес после записи
#   note <текст>               — старый адрес остался там, где скрипт его не меняет
plan="$(
    python3 - "$old" "$new" "$drop_old" "$work" "$DAEMON_JSON" "$CHUANGONG_ENV" "$APT_PROXY" << 'PYEOF'
import json
import os
import re
import sys

old, new, drop_old, work = sys.argv[1], sys.argv[2], sys.argv[3] == "1", sys.argv[4]
daemon_json, chuangong_env, apt_proxy = sys.argv[5:8]
EDGE = r"[0-9A-Za-z.-]"
REGISTRY_KEYS = ("insecure-registries", "registry-mirrors")
probes, notes, docker_wants = [], [], []


def word(host):
    return re.compile(rf"(?<!{EDGE}){re.escape(host)}(?!{EDGE})")


def swap(text):
    return word(old).sub(new, text)


def unique(items):
    seen, out = set(), []
    for item in items:
        if item not in seen:
            seen.add(item)
            out.append(item)
    return out


def registry_url(entry):
    """Запись реестра (`хост:порт` или URL) → адрес его API."""
    base = entry if "://" in entry else "http://" + entry
    return base.rstrip("/") + "/v2/"


def plan_daemon(raw):
    config = json.loads(raw) if raw.strip() else {}
    if not isinstance(config, dict):
        raise ValueError("ожидался объект JSON")
    before = json.dumps(config, sort_keys=True)
    found = []
    for key in REGISTRY_KEYS:
        entries = config.get(key)
        if not isinstance(entries, list):
            continue
        moved_entries = []
        for entry in entries:
            moved = swap(entry) if isinstance(entry, str) else entry
            if moved != entry:
                found.append(registry_url(moved))
                # Старый реестр остаётся разрешённым, пока его не уберут явно; зеркало заменяется сразу.
                if key == "insecure-registries" and not drop_old:
                    moved_entries.append(entry)
            moved_entries.append(moved)
        config[key] = unique(moved_entries)
    named = " ".join(str(entry) for key in REGISTRY_KEYS for entry in config.get(key) or [])
    docker_wants.extend((host, "yes" if word(host).search(named) else "no") for host in (new, old))
    others = json.dumps({key: value for key, value in config.items() if key not in REGISTRY_KEYS})
    if word(old).search(others):
        notes.append(f"{daemon_json}: адрес {old} назван и вне insecure-registries/registry-mirrors — поправьте сами")
    if json.dumps(config, sort_keys=True) == before:
        return raw, []  # по смыслу то же — файл не переписываем ради другого форматирования
    return json.dumps(config, indent=2, ensure_ascii=False) + "\n", found


def plan_env(raw):
    found, lines = [], []
    for line in raw.splitlines(keepends=True):
        if line.startswith("CHUANGONG_REGISTRY="):
            moved = swap(line)
            if moved != line:
                found.append(registry_url(moved.split("=", 1)[1].strip()))
            line = moved
        elif not line.lstrip().startswith("#") and word(old).search(line):
            notes.append(f"{chuangong_env}: адрес {old} назван и в строке {line.split('=', 1)[0].strip()} — поправьте сами")
        lines.append(line)
    return "".join(lines), found


def plan_apt(raw):
    moved = swap(raw)
    urls = re.findall(rf"https?://{re.escape(new)}(?!{EDGE})[^\s\"';]*", moved)
    return moved, ([] if moved == raw else urls)


for index, (path, planner) in enumerate(((daemon_json, plan_daemon), (chuangong_env, plan_env), (apt_proxy, plan_apt))):
    if not os.path.isfile(path):
        print("absent", path)
        continue
    try:
        with open(path, encoding="utf-8") as handle:
            before = handle.read()
        after, found = planner(before)
    except (OSError, ValueError) as exc:
        print("broken", path, f"({exc})")
        continue
    if after == before:
        print("same", path)
        continue
    with open(os.path.join(work, f"{index}.new"), "w", encoding="utf-8", newline="") as handle:
        handle.write(after)
    print("changed", path, os.path.join(work, f"{index}.new"))
    probes += found
for url in unique(probes):
    print("probe", url)
for host, wanted in docker_wants:
    print("docker", host, wanted)
for text in notes:
    print("note", text)
PYEOF
)" || {
    echo "set_katana_address: разбор файлов не удался" >&2
    exit 1
}

changed=0
broken=0
daemon_planned=0
probes=()
docker_wants=()
# Первый проход — показать. Запись идёт вторым проходом и только если разобраны все файлы:
# плата не должна остаться с наполовину заменённым адресом.
while read -r state path extra; do
    case "$state" in
        absent) echo "— $path: файла нет, пропуск" ;;
        same) echo "= $path: адреса $old нет или он уже заменён — без изменений" ;;
        broken)
            echo "✗ $path: не разобран $extra — не трогаю" >&2
            broken=1
            ;;
        changed)
            changed=$((changed + 1))
            if [ "$path" = "$DAEMON_JSON" ]; then
                daemon_planned=1
            fi
            echo "~ $path:"
            diff -u "$path" "$extra" | sed -e '1,2d' -e 's/^/    /'
            ;;
        probe) probes+=("$path") ;;
        docker) docker_wants+=("$path=$extra") ;;
        note) echo "! $path $extra" >&2 ;;
    esac
done <<< "$plan"

if [ "$broken" -ne 0 ]; then
    echo "set_katana_address: есть неразобранный файл — ни один файл не изменён" >&2
    exit 1
fi
if [ "$changed" -eq 0 ] && [ "$apply" -ne 1 ]; then
    echo "set_katana_address: менять нечего"
    exit 0
fi

# Отвечает ли новый адрес. Любой ответ HTTP годится: прокси apt на «/» отвечает кодом 4xx.
dead=0
if [ "$probe" -eq 1 ] && [ "${#probes[@]}" -gt 0 ]; then
    if ! command -v curl > /dev/null 2>&1; then
        echo "✗ нет curl — новый адрес не проверен" >&2
        dead=1
    else
        for url in "${probes[@]}"; do
            if reason="$(curl -sS -m 5 -o /dev/null "$url" 2>&1)"; then
                echo "✓ отвечает $url"
            else
                echo "✗ не отвечает $url: ${reason//$'\n'/ }" >&2
                dead=1
            fi
        done
    fi
fi

if [ "$apply" -ne 1 ]; then
    if [ "$dead" -ne 0 ]; then
        echo "set_katana_address: с --apply будет отказ, пока новый адрес не ответит (или добавьте --no-probe)" >&2
    fi
    echo "set_katana_address: это показ. Файлов к изменению: $changed. Записать — тот же вызов с --apply"
    exit 0
fi
if [ "$dead" -ne 0 ]; then
    echo "set_katana_address: новый адрес не отвечает — ни один файл не изменён." >&2
    echo "  Если katana ещё не переехала и это ожидаемо, повторите с --no-probe" >&2
    exit 1
fi

# План читается с дескриптора 3: stdin остаётся команде повышения прав (`sudo -S` берёт с него пароль).
written=0
daemon_written=0
while read -r state path extra <&3; do
    [ "$state" = changed ] || continue
    # shellcheck disable=SC2086  # команда повышения прав может быть пустой или из двух слов
    if ! $sudo_cmd install -m 0644 "$extra" "$path"; then
        echo "✗ $path: запись не удалась" >&2
        break
    fi
    echo "записан $path"
    written=$((written + 1))
    if [ "$path" = "$DAEMON_JSON" ]; then
        daemon_written=1
    fi
done 3<<< "$plan"

# Работающий docker должен называть оба адреса так же, как daemon.json: новый — если он там есть,
# старый — если он там остался. Адрес ищется как отдельное слово (10.1.1.24 не находится в 10.1.1.249)
# и без конвейера: `printf | grep -q` при pipefail изредка даёт 141 (grep выходит на первой строке,
# printf получает SIGPIPE), и успешный переезд назывался бы сбоем.
docker_seen=""
read_docker() {
    docker_seen="$(docker info --format '{{range $name, $cfg := .RegistryConfig.IndexConfigs}}{{$name}} {{$cfg.Mirrors}}{{println}}{{end}}' 2> /dev/null)"
}
# Чем docker расходится с файлом: по строке на адрес; пусто — расхождений нет.
docker_mismatch() {
    local pair host edge='[^0-9A-Za-z.-]'
    for pair in "${docker_wants[@]}"; do
        host="${pair%=*}"
        if [[ "$docker_seen" =~ (^|$edge)"$host"($edge|$) ]]; then
            [ "${pair##*=}" = yes ] || echo "всё ещё называет $host среди реестров"
        else
            [ "${pair##*=}" = no ] || echo "не называет $host среди реестров"
        fi
    done
}

# Если daemon.json записать не удалось, docker спрашивать не о чем: ошибку назовёт счёт записанных файлов.
if [ "${#docker_wants[@]}" -gt 0 ] && { [ "$daemon_planned" -eq 0 ] || [ "$daemon_written" -eq 1 ]; }; then
    read_docker
    if [ "$daemon_written" -eq 1 ] || [ -n "$(docker_mismatch)" ]; then
        # SIGHUP: docker перечитывает insecure-registries и registry-mirrors, контейнеры не трогает.
        # shellcheck disable=SC2086
        if ! $sudo_cmd systemctl reload docker; then
            echo "✗ systemctl reload docker не удался — настройки docker записаны, но не перечитаны. Повторите вызов" >&2
            exit 1
        fi
        read_docker
        mismatch="$(docker_mismatch)"
        if [ -n "$mismatch" ]; then
            while read -r line; do
                echo "✗ docker после перечитывания $line" >&2
            done <<< "$mismatch"
            echo "  docker называет:" >&2
            printf '%s\n' "$docker_seen" | sed 's/^/    /' >&2
            echo "  Перезапуск docker (остановит контейнеры платы) — только в окно обслуживания: sudo systemctl restart docker" >&2
            exit 1
        fi
        echo "docker перечитал настройки, реестры: $(printf '%s' "$docker_seen" | tr '\n' ';')"
    fi
fi

if [ "$written" -ne "$changed" ]; then
    echo "✗ записано файлов: $written из $changed — адрес заменён не везде. Повторите вызов" >&2
    exit 1
fi
if [ "$changed" -eq 0 ]; then
    echo "set_katana_address: менять нечего"
else
    echo "set_katana_address: записано файлов: $written"
fi
