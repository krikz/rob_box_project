#!/usr/bin/env bash
# ============================================================================
# cleanup_daemon_images.sh — копии образов сборок в docker-демоне сборочной
# машины (katana), которые никто не убирает.
#
# Зачем. Сборка делает `buildx --load` в демон, потом `docker push` в
# локальный реестр (scripts/build/buildx_build.sh). Загруженные копии остаются
# в демоне навсегда. cleanup_registry.sh чистит только реестр. 20.12.2026 на
# katana такие копии держали около 27 ГБ собственных слоёв (диск 91 %):
# `localhost:5000/krikz/rob_box` — 109 образов, `ghcr.io/krikz/rob_box` — 35.
# Демону они нужны только в том же прогоне сборки (update-image-versions делает
# `docker tag` из демона). Обычно они лежат и в реестре, но не всегда: уборка реестра
# (`cleanup_registry.sh --keep 5`) снимает старые теги раньше, и копия в демоне
# остаётся последней. Первый запуск 21.12.2026: из 181 удалённого тега 64 были такими —
# ни одна ветка и точка возврата их не закрепляла. Закреплённые пинами образы держат
# теги `hold-*` в реестре и удержания на платах (image_hold.sh), а не демон.
#
# Что удаляется: тег образа из списка репозиториев (REPOS), если
#   * образ старше MIN_AGE_HOURS — по времени, когда тег появился в демоне
#     (Metadata.LastTagTime), а если демон его не знает — по Created;
#   * на образ не ссылается ни один контейнер, запущенный или остановленный;
#   * тег не подходит ни под один шаблон KEEP (по умолчанию `quest-*` и
#     `zenoh-router-*`: стек площадки на katana берёт консоль и роутер из
#     демона по имени, а шаг консоли ищет откатные консоли сначала в демоне).
#     Образы `quest-*-amd64` старше недели снимает сама сборка консоли —
#     scripts/ci/build_site_image.py (#7349).
# Удаление — `docker rmi <репозиторий:тег>` без `-f`: тег, который держит
# контейнер, демон не отдаст. Образ с другими тегами остаётся под ними.
# Чужие образы (не из REPOS) скрипт не видит.
#
# По умолчанию — только показать (`--apply` — удалить). Сбой docker — отказ без
# удаления, код 1.
#
# Использование (на katana):
#   docker/build/scripts/cleanup_daemon_images.sh                 # что было бы удалено
#   docker/build/scripts/cleanup_daemon_images.sh --apply         # удалить
#   docker/build/scripts/cleanup_daemon_images.sh --min-age-hours 72
#
# Окружение:
#   DAEMON_CLEANUP_REPOS   репозитории через пробел (по умолчанию — четыре наших, см. ниже)
#   DAEMON_CLEANUP_KEEP    шаблоны тегов (glob bash) через пробел, которые не трогаем
#   DAEMON_CLEANUP_NOW     «сейчас» в секундах Unix — для тестов
# Тесты: tests/unit/scripts/test_cleanup_daemon_images.py.
# ============================================================================

set -uo pipefail

REPOS="${DAEMON_CLEANUP_REPOS:-localhost:5000/krikz/rob_box localhost:5000/krikz/rob_box_base ghcr.io/krikz/rob_box ghcr.io/krikz/rob_box_base}"
KEEP="${DAEMON_CLEANUP_KEEP:-quest-* zenoh-router-*}"
min_age_hours=48
apply=0

usage() {
    echo "usage: $(basename "$0") [--apply] [--min-age-hours N]" >&2
    exit 2
}

while [ "$#" -gt 0 ]; do
    case "$1" in
        --apply) apply=1 ;;
        --min-age-hours)
            [ "$#" -ge 2 ] || usage
            min_age_hours="$2"
            shift
            ;;
        --min-age-hours=*) min_age_hours="${1#*=}" ;;
        -h | --help) sed -n '2,42p' "$0"; exit 0 ;;
        *) usage ;;
    esac
    shift
done
[[ "$min_age_hours" =~ ^[0-9]+$ ]] || { echo "--min-age-hours: нужно целое число часов, а не '$min_age_hours'" >&2; exit 2; }

now="${DAEMON_CLEANUP_NOW:-$(date +%s)}"
min_age_seconds=$((min_age_hours * 3600))

# Свободное место там, где демон держит образы, — чтобы итог назвал, сколько вернула уборка.
docker_root="$(docker info -f '{{.DockerRootDir}}' 2>/dev/null)" || docker_root=""
[ -d "$docker_root" ] || docker_root="/"
free_bytes() { df -P -B1 "$docker_root" 2>/dev/null | awk 'NR == 2 {print $4}'; }
free_before="$(free_bytes)"

# --- образы, на которые ссылается любой контейнер ----------------------------
containers="$(docker ps -aq --no-trunc 2>/dev/null)" || {
    echo "cleanup_daemon_images: docker ps не ответил — ничего не удаляю" >&2
    exit 1
}
in_use=""
if [ -n "$containers" ]; then
    # shellcheck disable=SC2086 # список ID контейнеров — отдельные аргументы
    in_use="$(docker inspect -f '{{.Image}}' $containers 2>/dev/null)" || {
        echo "cleanup_daemon_images: docker inspect контейнеров не ответил — ничего не удаляю" >&2
        exit 1
    }
fi

listing="$(docker image ls --no-trunc --format '{{.Repository}} {{.Tag}} {{.ID}}' 2>/dev/null)" || {
    echo "cleanup_daemon_images: docker image ls не ответил — ничего не удаляю" >&2
    exit 1
}

in_list() {
    local word="$1" item
    shift
    for item in "$@"; do
        [ "$word" = "$item" ] && return 0
    done
    return 1
}

kept_by_pattern() {
    local tag="$1" pattern
    for pattern in $KEEP; do
        # shellcheck disable=SC2053 # шаблон — glob намеренно
        [[ "$tag" == $pattern ]] && return 0
    done
    return 1
}

# image_age <id>: возраст в секундах по LastTagTime (или Created); пусто — не прочитать.
# LastTagTime демон печатает в своём часовом поясе: «2026-12-20 06:51:33.001219904 +0300 MSK». Имя пояса после
# смещения GNU date не понимает, поэтому берутся три первых поля: дата, время, смещение.
image_age() {
    local stamps last created when epoch day clock offset
    stamps="$(docker image inspect -f '{{.Metadata.LastTagTime}}|{{.Created}}' "$1" < /dev/null 2>/dev/null)" || return 0
    last="${stamps%%|*}"
    created="${stamps#*|}"
    when="$last"
    case "$when" in
        "" | 0001-01-01*) when="$created" ;;
        *)
            read -r day clock offset _ <<< "$when"
            when="$day $clock $offset"
            ;;
    esac
    epoch="$(date -u -d "$when" +%s 2>/dev/null)" || return 0
    echo $((now - epoch))
}

read -r -a repos <<< "$REPOS"
# shellcheck disable=SC2206 # ID образов из docker inspect — по одному на строку
in_use_ids=($in_use)

candidates=0
removed=0
failed=0
skipped_in_use=0
skipped_kept=0
skipped_young=0
skipped_unknown=0
while read -r repo tag id; do
    [ -n "${repo:-}" ] || continue
    in_list "$repo" "${repos[@]}" || continue
    [ "$tag" != "<none>" ] || continue
    if kept_by_pattern "$tag"; then
        skipped_kept=$((skipped_kept + 1))
        continue
    fi
    if in_list "$id" "${in_use_ids[@]}"; then
        skipped_in_use=$((skipped_in_use + 1))
        continue
    fi
    age="$(image_age "$id")"
    if [ -z "$age" ]; then
        skipped_unknown=$((skipped_unknown + 1))
        echo "оставлен $repo:$tag — время тега не прочитано"
        continue
    fi
    if [ "$age" -lt "$min_age_seconds" ]; then
        skipped_young=$((skipped_young + 1))
        continue
    fi
    candidates=$((candidates + 1))
    ref="$repo:$tag"
    if [ "$apply" -eq 1 ]; then
        if docker rmi "$ref" < /dev/null > /dev/null 2>&1; then
            removed=$((removed + 1))
            echo "удалён $ref ($((age / 3600)) ч)"
        else
            failed=$((failed + 1))
            echo "не удалён $ref — docker rmi отказал (тег держит контейнер?)"
        fi
    else
        echo "удалил бы $ref ($((age / 3600)) ч)"
    fi
done <<< "$listing"

echo "итог: кандидатов $candidates; оставлены — контейнер $skipped_in_use, шаблон $skipped_kept, моложе ${min_age_hours} ч $skipped_young, время не прочитано $skipped_unknown"
if [ "$apply" -eq 1 ]; then
    free_after="$(free_bytes)"
    freed="?"
    if [[ "$free_before" =~ ^[0-9]+$ ]] && [[ "$free_after" =~ ^[0-9]+$ ]]; then
        freed="$(awk -v a="$free_after" -v b="$free_before" 'BEGIN {printf "%.1f", (a - b) / 1e9}')"
    fi
    echo "удалено $removed, отказов $failed; свободно на $docker_root: было $((free_before / 1000000000)) ГБ, стало $((${free_after:-0} / 1000000000)) ГБ (+$freed ГБ)"
else
    echo "только показ: ничего не удалено (--apply — удалить)"
fi
exit 0
