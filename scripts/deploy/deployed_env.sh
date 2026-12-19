#!/usr/bin/env bash
# ============================================================================
# deployed_env.sh — окружение compose, с которым деплой поднял стек роли (issue #5324).
#
# Зачем. Деплой поднимает стек так: export IMAGE_TAG, SERVICE_IMAGE_PREFIX и
# *_TAG из .image-versions.<IMAGE_TAG>, потом `docker compose up`. Эти значения
# жили только в оболочке шага. Юнит robbox-<роль>.service после перезагрузки
# читал один .env и собирал имена образов с голым тегом канала
# (…:voice-assistant-humble-dev вместо …-dev-31dca63). Таких образов на плате
# нет, `--pull never` скачать их не даёт: «No such image», роль без контейнеров
# (Sound Pi 09.12.2026, сырые данные в #5324).
#
# Запускается из каталога compose-проекта (docker/<роль>):
#   deployed_env.sh record       записать окружение текущей оболочки в .deployed.env
#                                (зовёт деплой перед `compose up`);
#   deployed_env.sh exec <cmd…>  выбрать окружение и выполнить в нём команду
#                                (зовёт юнит: … exec docker compose up -d --pull never);
#   deployed_env.sh show         напечатать выбранное окружение и причину, ничего не запуская.
#
# Откуда `exec` берёт окружение — кандидаты по порядку:
#   record    .deployed.env, если он есть и читается;
#   versions  .image-versions.<IMAGE_TAG из .env> — то же, что деплой берёт для ветки чекаута;
#   env       только .env (так юнит работал раньше).
# Запись сделана не на том коммите, что сейчас в чекауте (код обновили без
# деплоя или стек ставил workflow без записи) — тогда versions идёт первым,
# запись второй. Берётся первый кандидат, все образы которого лежат на плате
# (`docker compose config --images` + `docker image inspect`) — ровно то, что
# потребует `compose up --pull never`. Такого нет — берётся первый по порядку:
# compose упадёт и назовёт недостающий образ.
#
# Сбой самой проверки (нет docker, `compose config` упал) команду не отменяет:
# она запускается с первым кандидатом. Файлы разбираются построчно, без source:
# значение — только символы тега и имени образа.
#
# Переменная ROBBOX_DEPLOYED_ENV_FILE задаёт другой путь записи (тесты).
# Коды возврата: record — 0 записано, 1 не записано (старая запись удалена);
# exec — код команды, 2 — команда не задана; show — 0.
# ============================================================================

set -uo pipefail

RECORD_FILE="${ROBBOX_DEPLOYED_ENV_FILE:-.deployed.env}"
# Что деплой экспортирует всегда; имена *_TAG добавляются из файла версий.
BASE_KEYS=(IMAGE_TAG SERVICE_IMAGE_PREFIX)

CHOSEN=""
REASON=""

log() { echo "deployed_env: $*" >&2; }

valid_key() { [[ "$1" =~ ^[A-Z][A-Z0-9_]*$ ]]; }
valid_value() { [[ "$1" =~ ^[A-Za-z0-9._:/@-]*$ ]]; }

# read_pairs <файл> — строки ИМЯ=значение файла, без комментариев и пустых строк.
# Код 1 — файла нет; код 2 — есть строка другого вида (файл не берётся целиком).
read_pairs() {
    local file="$1" line key value
    [ -f "$file" ] || return 1
    while IFS= read -r line || [ -n "$line" ]; do
        line="${line%$'\r'}"
        [[ "$line" =~ ^[[:space:]]*(#.*)?$ ]] && continue
        key="${line%%=*}"
        value="${line#*=}"
        if [ "$key" = "$line" ] || ! valid_key "$key" || ! valid_value "$value"; then
            log "$file: строка не вида ИМЯ=значение: $line"
            return 2
        fi
        printf '%s=%s\n' "$key" "$value"
    done < "$file"
}

# env_file_value <файл> <ИМЯ> — последнее значение ИМЯ=… из env-файла, без кавычек.
env_file_value() {
    local file="$1" name="$2" value=""
    [ -f "$file" ] || return 0
    value="$(sed -n "s/^[[:space:]]*${name}=//p" "$file" | tail -n 1)"
    value="${value%$'\r'}"
    value="${value%\"}"
    value="${value#\"}"
    value="${value%\'}"
    value="${value#\'}"
    printf '%s' "$value"
}

# Файл версий ветки чекаута: тег — из оболочки, иначе из .env (как у compose).
versions_file() {
    local tag="${IMAGE_TAG:-}"
    [ -n "$tag" ] || tag="$(env_file_value .env IMAGE_TAG)"
    printf '.image-versions.%s' "$tag"
}

git_head() { git rev-parse HEAD 2>/dev/null || echo unknown; }

record_meta() { sed -n "s/^# $1: //p" "$RECORD_FILE" 2>/dev/null | tail -n 1; }

# pairs_of <кандидат> — строки ИМЯ=значение кандидата; у env их нет.
pairs_of() {
    case "$1" in
        record) read_pairs "$RECORD_FILE" ;;
        versions) read_pairs "$(versions_file)" ;;
        env) return 0 ;;
        *) return 2 ;;
    esac
}

describe() {
    local head
    case "$1" in
        record)
            head="$(record_meta git_head)"
            echo "запись деплоя $RECORD_FILE (от $(record_meta recorded_at), коммит ${head:0:9})"
            ;;
        versions) echo "$(versions_file) из чекаута" ;;
        *) echo "только .env" ;;
    esac
}

# missing_images <кандидат> — образы кандидата, которых нет на плате, по строке.
# Код 0 — проверка состоялась (пусто = все на месте); код 2 — проверить не удалось.
missing_images() {
    local pairs images image
    pairs="$(pairs_of "$1")" || return 2
    images="$(
        while IFS= read -r pair; do
            [ -n "$pair" ] && export "${pair?}"
        done <<< "$pairs"
        docker compose config --images 2> /dev/null
    )" || return 2
    [ -n "$images" ] || return 2
    while IFS= read -r image; do
        [ -n "$image" ] || continue
        docker image inspect "$image" > /dev/null 2>&1 || printf '%s\n' "$image"
    done < <(printf '%s\n' "$images" | sort -u)
    return 0
}

# Порядок кандидатов: запись своя для этого коммита — первой, чужая — после versions.
candidate_order() {
    local head record_head record_place=""
    if pairs_of record > /dev/null; then
        head="$(git_head)"
        record_head="$(record_meta git_head)"
        if [ "$head" = unknown ] || [ -z "$record_head" ] || [ "$record_head" = unknown ] \
            || [ "$head" = "$record_head" ]; then
            record_place=first
        else
            log "запись $RECORD_FILE сделана на коммите ${record_head:0:9}, в чекауте ${head:0:9}: сначала $(versions_file)"
            record_place=second
        fi
    fi
    [ "$record_place" = first ] && echo record
    [ -f "$(versions_file)" ] && echo versions
    [ "$record_place" = second ] && echo record
    echo env
}

# choose — заполняет CHOSEN и REASON.
choose() {
    local order=() candidate missing rc
    mapfile -t order < <(candidate_order)
    for candidate in "${order[@]}"; do
        missing="$(missing_images "$candidate")"
        rc=$?
        if [ "$rc" -eq 0 ] && [ -z "$missing" ]; then
            CHOSEN="$candidate"
            REASON="все образы на плате"
            return 0
        fi
        if [ "$rc" -ne 0 ]; then
            log "$(describe "$candidate"): образы проверить не удалось"
        else
            log "$(describe "$candidate"): на плате нет $(printf '%s' "$missing" | tr '\n' ' ')"
        fi
    done
    CHOSEN="${order[0]}"
    REASON="полного набора образов нет ни у одного окружения, команда назовёт недостающий"
}

# apply <кандидат> — экспортирует его переменные в эту оболочку.
apply() {
    local pairs pair
    pairs="$(pairs_of "$1")" || pairs=""
    while IFS= read -r pair; do
        [ -n "$pair" ] && export "${pair?}"
    done <<< "$pairs"
}

cmd_record() {
    local versions key value tmp seen=" " bad=""
    local keys=("${BASE_KEYS[@]}")
    versions="$(versions_file)"
    if [ -f "$versions" ]; then
        while IFS= read -r key; do
            keys+=("$key")
        done < <(sed -n 's/^[[:space:]]*\([A-Z][A-Z0-9_]*\)=.*/\1/p' "$versions")
    fi
    if ! tmp="$(mktemp "${RECORD_FILE}.XXXXXX")"; then
        rm -f -- "$RECORD_FILE"
        log "не создал временный файл рядом с $RECORD_FILE — запись не сделана, старая удалена"
        return 1
    fi
    {
        echo "# Окружение compose, с которым деплой поднял стек (scripts/deploy/deployed_env.sh record, #5324)."
        echo "# Руками не править: файл переписывает каждый деплой. Читает юнит robbox-<роль>.service."
        echo "# recorded_at: $(date -u +%Y-%m-%dT%H:%M:%SZ)"
        echo "# git_head: $(git_head)"
        for key in "${keys[@]}"; do
            case "$seen" in *" $key "*) continue ;; esac
            seen+="$key "
            # Не задана в оболочке — compose возьмёт её из .env; в запись не идёт.
            [ -n "${!key+set}" ] || continue
            value="${!key}"
            if ! valid_value "$value"; then
                bad="$key"
                break
            fi
            printf '%s=%s\n' "$key" "$value"
        done
    } > "$tmp"
    if [ -n "$bad" ]; then
        rm -f -- "$tmp" "$RECORD_FILE"
        log "$bad: в значении символы не из тега и имени образа — запись не сделана, старая удалена"
        return 1
    fi
    if ! mv -f -- "$tmp" "$RECORD_FILE"; then
        rm -f -- "$tmp" "$RECORD_FILE"
        log "не переименовал $tmp в $RECORD_FILE — запись не сделана, старая удалена"
        return 1
    fi
    log "записано $RECORD_FILE: $(grep -c '^[A-Z]' "$RECORD_FILE") переменных, коммит $(record_meta git_head | cut -c1-9)"
}

cmd_exec() {
    if [ "$#" -eq 0 ]; then
        log "exec: не задана команда"
        return 2
    fi
    choose
    log "окружение: $(describe "$CHOSEN") — $REASON"
    apply "$CHOSEN"
    exec "$@"
}

cmd_show() {
    choose
    echo "окружение: $(describe "$CHOSEN") — $REASON"
    pairs_of "$CHOSEN" || true
}

case "${1:-}" in
    record)
        cmd_record
        ;;
    exec)
        shift
        cmd_exec "$@"
        ;;
    show)
        cmd_show
        ;;
    *)
        sed -n '2,38p' "$0" >&2
        exit 2
        ;;
esac
