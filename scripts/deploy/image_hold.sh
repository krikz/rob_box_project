#!/usr/bin/env bash
# ============================================================================
# image_hold.sh — образы на плате, которые уборка выкатки не удаляет (issue #6302).
#
# Зачем. Шаг выкатки «Cleanup Docker Artifacts» (scripts/deploy/docker_prune_safe.sh) удаляет с платы образы, на
# которые не ссылается ни один контейнер. При смене дистрибутива ROS под это попадают два набора:
#   * прежний — после перевода плат его контейнеров нет. Уборка унесла бы 8–12 ГБ на плату (замер 20.12.2026),
#     и откат качал бы их с реестра заново: десятки минут вместо секунд;
#   * новый, скачанный заранее, — до перевода плат его контейнеров ещё нет. Любая выкатка между предзагрузкой
#     и переводом его удалила бы.
# Уборка не трогает образы, названные по digest в <корень>/<имя>/<плата>/.chuangong-images: это договор агента
# обновления (#4375), по нему плата держит скачанный заранее релиз. Скрипт пишет такие списки. Свои каталоги он
# метит файлом .image-hold и снимает только их: каталог настоящего релиза агента он не тронет.
#
# Запуск — на плате. Чекаут платы не нужен, скрипт можно подать по ssh:
#   ssh ros2@<плата> 'bash -s -- running rollback-humble main' < scripts/deploy/image_hold.sh
#
#   image_hold.sh running <имя> <плата>   удержать образы всех контейнеров стека платы — точка возврата
#   image_hold.sh pull <имя> <плата>      скачать образы, названные в stdin по одному в строке, и удержать их
#   image_hold.sh list                    что удерживается и сколько образов каждого списка лежит на плате
#   image_hold.sh release <имя>           снять удержание: образы без контейнеров уберёт следующая уборка
#
# <имя> — строчные латинские буквы, цифры, точка, дефис и подчёркивание. <плата> — main, sound или vision:
# это и проект compose.
#
# Окружение:
#   CHUANGONG_RELEASES_ROOT   корень списков (по умолчанию /opt/rob_box/releases — тот же, что читает уборка)
#   IMAGE_HOLD_PULL_ATTEMPTS  сколько раз скачивать один образ (по умолчанию 3)
#   IMAGE_HOLD_PULL_PAUSE_S   пауза между попытками, с (по умолчанию 10)
#
# Коды возврата: 0 — список записан полностью (или показан, или снят); 1 — часть образов не удержана, причина
# в выводе, остальные удержаны; 2 — скрипт вызван неверно.
# Тесты: scripts/deploy/tests/test_image_hold.py.
# ============================================================================

set -uo pipefail

ROOT="${CHUANGONG_RELEASES_ROOT:-/opt/rob_box/releases}"
LIST_NAME=".chuangong-images"
MARKER=".image-hold"
pull_attempts="${IMAGE_HOLD_PULL_ATTEMPTS:-3}"
pull_pause_s="${IMAGE_HOLD_PULL_PAUSE_S:-10}"

usage() {
    echo "image_hold.sh: $1" >&2
    echo "  image_hold.sh running <имя> <плата> | pull <имя> <плата> | list | release <имя>" >&2
    exit 2
}

check_name() {
    [[ "$1" =~ ^[a-z0-9][a-z0-9._-]*$ ]] \
        || usage "'$1' — имя из строчных латинских букв, цифр, точки, дефиса и подчёркивания"
}

check_board() {
    case "$1" in
        main | sound | vision) ;;
        *) usage "'$1' — плата main, sound или vision" ;;
    esac
}

# digest_ref <образ> [<репозиторий>]: ссылка по digest (репозиторий@sha256:…) или пусто. У образа их может быть
# несколько, по одной на реестр: берётся ссылка названного репозитория, иначе первая.
digest_ref() {
    local digests wanted
    digests="$(docker image inspect -f '{{range .RepoDigests}}{{println .}}{{end}}' "$1" 2> /dev/null | sed '/^$/d')"
    [ -n "$digests" ] || return 0
    if [ -n "${2:-}" ]; then
        wanted="$(grep -F -- "$2@sha256:" <<< "$digests" | head -n 1)"
        [ -z "$wanted" ] || { echo "$wanted"; return 0; }
    fi
    head -n 1 <<< "$digests"
}

# write_list <имя> <плата>: список из stdin → файл удержания; пишется рядом и переименовывается.
write_list() {
    local dir="$ROOT/$1/$2"
    mkdir -p "$dir" || return 1
    : > "$ROOT/$1/$MARKER" || return 1
    sort -u > "$dir/$LIST_NAME.new" || return 1
    mv "$dir/$LIST_NAME.new" "$dir/$LIST_NAME"
}

hold_running() {
    local name="$1" board="$2" containers container image_id ref refs="" missing=0 total=0
    containers="$(docker ps -aq --filter "label=com.docker.compose.project=$board")" || {
        echo "image_hold: docker не ответил — список не записан"
        return 1
    }
    if [ -z "$containers" ]; then
        echo "image_hold: у стека $board нет контейнеров — удерживать нечего, список не записан"
        return 1
    fi
    for container in $containers; do
        total=$((total + 1))
        image_id="$(docker inspect -f '{{.Image}}' "$container" 2> /dev/null)"
        ref="$(digest_ref "$image_id")"
        if [ -z "$ref" ]; then
            echo "image_hold: у образа контейнера $container нет ссылки по digest (образ не из реестра?) — не удержан"
            missing=$((missing + 1))
            continue
        fi
        refs+="$ref"$'\n'
    done
    printf '%s' "$refs" | write_list "$name" "$board" || {
        echo "image_hold: список $ROOT/$name/$board/$LIST_NAME не записан"
        return 1
    }
    echo "image_hold: $name/$board — контейнеров $total, образов удержано $(wc -l < "$ROOT/$name/$board/$LIST_NAME")"
    [ "$missing" -eq 0 ]
}

pull_one() {
    local ref="$1" attempt=1
    while :; do
        if docker pull --quiet "$ref" > /dev/null; then
            return 0
        fi
        [ "$attempt" -lt "$pull_attempts" ] || return 1
        echo "image_hold: $ref не скачан (попытка $attempt из $pull_attempts), повтор через ${pull_pause_s} с"
        sleep "$pull_pause_s"
        attempt=$((attempt + 1))
    done
}

hold_pulled() {
    local name="$1" board="$2" line ref held refs="" failed=0 total=0
    while IFS= read -r line || [ -n "$line" ]; do
        line="${line%%#*}"
        ref="$(tr -d '[:space:]' <<< "$line")"
        [ -n "$ref" ] || continue
        total=$((total + 1))
        if ! pull_one "$ref"; then
            echo "image_hold: $ref не скачан за $pull_attempts попытки — не удержан"
            failed=$((failed + 1))
            continue
        fi
        case "$ref" in
            *@sha256:*) held="$ref" ;;
            *) held="$(digest_ref "$ref" "${ref%:*}")" ;;
        esac
        if [ -z "$held" ]; then
            echo "image_hold: у $ref после скачивания нет ссылки по digest — не удержан"
            failed=$((failed + 1))
            continue
        fi
        refs+="$held"$'\n'
    done
    if [ "$total" -eq 0 ]; then
        echo "image_hold: в stdin нет ни одного образа — список не записан"
        return 1
    fi
    printf '%s' "$refs" | write_list "$name" "$board" || {
        echo "image_hold: список $ROOT/$name/$board/$LIST_NAME не записан"
        return 1
    }
    echo "image_hold: $name/$board — названо $total, скачано и удержано $(wc -l < "$ROOT/$name/$board/$LIST_NAME")"
    [ "$failed" -eq 0 ]
}

show_lists() {
    local list dir name board total present ref kind found=0
    for list in "$ROOT"/*/*/"$LIST_NAME"; do
        [ -f "$list" ] || continue
        found=1
        dir="${list%/*}"
        board="${dir##*/}"
        name="${dir%/*}"
        name="${name##*/}"
        total=0
        present=0
        while IFS= read -r ref || [ -n "$ref" ]; do
            [ -n "$ref" ] || continue
            total=$((total + 1))
            ! docker image inspect "$ref" > /dev/null 2>&1 || present=$((present + 1))
        done < "$list"
        kind="список этого скрипта"
        [ -e "$ROOT/$name/$MARKER" ] || kind="релиз агента обновления"
        [ ! -e "$dir/.chuangong-cancelled" ] || kind="$kind, отменён: уборка его не держит"
        echo "$name/$board: образов в списке $total, на плате $present ($kind)"
    done
    [ "$found" -eq 1 ] || echo "image_hold: списков удержания нет ($ROOT)"
}

release_hold() {
    local name="$1" dir="$ROOT/$1"
    if [ ! -d "$dir" ]; then
        echo "image_hold: удержания $name нет"
        return 0
    fi
    if [ ! -e "$dir/$MARKER" ]; then
        echo "image_hold: $dir создан не этим скриптом (нет $MARKER) — не трогаю"
        return 1
    fi
    rm -rf -- "$dir" || return 1
    echo "image_hold: удержание $name снято"
}

mode="${1:-}"
case "$mode" in
    running | pull)
        [ "$#" -eq 3 ] || usage "$mode: нужны имя и плата"
        check_name "$2"
        check_board "$3"
        if [ "$mode" = running ]; then hold_running "$2" "$3"; else hold_pulled "$2" "$3"; fi
        ;;
    list)
        [ "$#" -eq 1 ] || usage "list: без параметров"
        show_lists
        ;;
    release)
        [ "$#" -eq 2 ] || usage "release: нужно имя"
        check_name "$2"
        release_hold "$2"
        ;;
    *) usage "первый аргумент — running, pull, list или release" ;;
esac
