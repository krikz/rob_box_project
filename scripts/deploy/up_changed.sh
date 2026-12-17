#!/usr/bin/env bash
# ============================================================================
# up_changed.sh — выкатка пересоздаёт только изменившиеся контейнеры роли.
#
# Зачем. Выкатка снимала весь стек платы (`compose down`) и поднимала его
# заново (`up --force-recreate`), даже когда менялись 2 образа из 15
# (17.12.2026). Вместе с ними каждый раз перезапускались `rtabmap` (скачок
# локализации после перезапуска, #5882), лидар, моторы и роутеры zenoh.
#
# Запуск на плате из каталога compose-проекта (docker/<роль>), в окружении
# выкатки (IMAGE_TAG, SERVICE_IMAGE_PREFIX и *_TAG из .image-versions уже
# экспортированы):
#   up_changed.sh [--label "Sound Pi"]
#
# Порядок:
#   1. plan_recreate.py env --restore-tags: для образов, у которых под новым
#      тегом тот же ID, переменной-пину возвращается прежний тег (compose такой
#      контейнер не трогает); список сервисов, которые пересоздать принудительно
#      (файлы из git под их bind-томами новее контейнера; контейнер старше суток);
#   2. deployed_env.sh record — окружение с прежними тегами: после перезагрузки
#      юнит robbox-<роль> тоже ничего лишнего не пересоздаст;
#   3. под stop_report.sh: `docker compose up -d --pull never --remove-orphans`
#      (сменился образ или настройки — compose пересоздаёт сам), затем
#      `--force-recreate --no-deps` для списка из п. 1;
#   4. отчёт: какие контейнеры пересозданы, сколько не тронуто.
#
# Коды возврата: 0 — стек поднят; 3 — план не составлен, контейнеры не
# трогались (выкатка тогда перезапускает стек целиком, как раньше); иначе —
# код compose: контейнеры могли поменяться частично.
#
# Тесты подставляют свои docker и python3 через PATH.
# ============================================================================

set -uo pipefail

label=""
while [ $# -gt 0 ]; do
    case "$1" in
        --label)
            label="${2:-}"
            shift 2
            ;;
        -h | --help)
            sed -n '2,33p' "$0"
            exit 0
            ;;
        *)
            echo "up_changed: неизвестный аргумент: $1 (ожидалось: [--label имя])" >&2
            exit 2
            ;;
    esac
done

prefix="up_changed"
[ -z "$label" ] || prefix="up_changed [$label]"
here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

if ! plan="$(python3 "$here/plan_recreate.py" env --restore-tags)"; then
    echo "$prefix: план не составлен — контейнеры не тронуты, выкатка перезапустит стек целиком"
    exit 3
fi
printf '%s\n' "$plan" | grep '^#' || true
exports="$(printf '%s\n' "$plan" | grep '^export ' || true)"
# Строки печатает plan_recreate.py: имена и значения проверены там же (только [A-Za-z0-9._-]).
eval "$exports"
project="${ROBBOX_COMPOSE_PROJECT:-$(basename "$PWD")}"

bash "$here/deployed_env.sh" record \
    || echo "::warning title=Deploy env record (#5324)::окружение деплоя не записано — после перезагрузки юнит возьмёт .image-versions из чекаута"

before="$(docker ps --no-trunc --filter "label=com.docker.compose.project=$project" --format '{{.ID}} {{.Names}}' 2> /dev/null)" || before=""

# shellcheck disable=SC2016  # переменные раскрывает внутренний bash
bash "$here/stop_report.sh" --label "$label" run bash -c '
    docker compose up -d --pull never --remove-orphans || exit $?
    if [ -n "${ROBBOX_FORCE_RECREATE:-}" ]; then
        # shellcheck disable=SC2086  # список сервисов через пробел
        docker compose --profile "*" up -d --force-recreate --no-deps --pull never $ROBBOX_FORCE_RECREATE || exit $?
    fi'
rc=$?

after="$(docker ps --no-trunc --filter "label=com.docker.compose.project=$project" --format '{{.ID}} {{.Names}}' 2> /dev/null)" || after=""
recreated=""
kept=0
while read -r id name; do
    [ -n "${id:-}" ] || continue
    if printf '%s\n' "$before" | grep -q "^$id "; then
        kept=$((kept + 1))
    else
        recreated="$recreated $name"
    fi
done <<< "$after"
if [ -n "$recreated" ]; then
    echo "$prefix: пересозданы:$recreated; не тронуто: $kept"
else
    echo "$prefix: ничего не пересоздано; не тронуто: $kept"
fi
exit "$rc"
