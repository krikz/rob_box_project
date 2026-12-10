#!/usr/bin/env bash
# Фейковый docker для test_docker_prune_safe.sh. Не демон: состояние — файлы
# $FAKE_STATE (images.tsv, containers.tsv, rmi.log, tag.log). Вызывается
# обёрткой $WORK/bin/docker, которая умеет ронять `docker ps`.
#
# images.tsv: <id>\t<имя>. Имя — тег (repo:tag), digest-ссылка (repo@sha256:…)
# или "-" (образ без имени). rmi.log — аргументы rmi по строке, в порядке вызова.
# FAKE_RMI_FAIL="<аргумент> <аргумент>" — rmi этих аргументов отказывает текстом
# FAKE_RMI_FAIL_TEXT (проверка честного предупреждения).
state="${FAKE_STATE:?FAKE_STATE is required}"
images="$state/images.tsv"
containers="$state/containers.tsv"

if [ "${1:-}" = "ps" ]; then
    awk -F '\t' '{ print $1 }' "$containers"
    exit 0
fi

if [ "${1:-}" = "inspect" ]; then
    fmt=""
    cid=""
    while [ $# -gt 0 ]; do
        case "$1" in
            -f) fmt="$2"; shift 2 ;;
            inspect) shift ;;
            *) cid="$1"; shift ;;
        esac
    done
    line="$(awk -F '\t' -v cid="$cid" '$1 == cid { print; exit }' "$containers")"
    if [ -z "$line" ]; then
        echo "Error: No such object: $cid" >&2
        exit 1
    fi
    image_id="$(printf '%s' "$line" | awk -F '\t' '{ print $2 }')"
    config_image="$(printf '%s' "$line" | awk -F '\t' '{ print $3 }')"
    service="$(printf '%s' "$line" | awk -F '\t' '{ print $4 }')"
    case "$fmt" in
        '{{.Image}}') printf '%s\n' "$image_id" ;;
        '{{.Config.Image}}') printf '%s\n' "$config_image" ;;
        *com.docker.compose.service*) printf '%s\n' "$service" ;;
        *) echo "fake docker: unknown inspect format: $fmt" >&2; exit 1 ;;
    esac
    exit 0
fi

if [ "${1:-}" = "images" ]; then
    # Живой docker 29.8.2 (замерено, только чтение):
    #   docker images -aq            → 12 hex без префикса
    #   docker images -aq --no-trunc → sha256: + 64 hex
    # inspect .Image печатает тот же sha256:+64hex. Точное сравнение
    # короткого с полным никогда не сходится — фейк обязан врать так же,
    # иначе тест (а) зелёный на скрипте, который зовёт rmi на in-use.
    no_trunc=0
    shift
    while [ $# -gt 0 ]; do
        case "$1" in
            --no-trunc) no_trunc=1 ;;
        esac
        shift
    done
    if [ "$no_trunc" -eq 1 ]; then
        awk -F '\t' '{ print $1 }' "$images"
    else
        awk -F '\t' '{ id=$1; sub(/^sha256:/, "", id); print substr(id, 1, 12) }' "$images"
    fi
    exit 0
fi

# Канонический ID: sha256: + 64 hex. Короткий (12 hex) и полный — один образ.
canonical_id() {
    local id="$1"
    id="${id#sha256:}"
    printf 'sha256:%s' "$id"
}

# Аргумент — ID образа (sha256:+hex или голый hex) или имя (тег, digest-ссылка).
is_id() {
    case "${1#sha256:}" in
        "" | *[!0-9a-f]*) return 1 ;;
        *) return 0 ;;
    esac
}

# resolve_id <ID или имя> — полный ID образа; код 1, если такого нет.
# Короткий ID (12 hex) находит образ по началу, как живой daemon.
resolve_id() {
    local arg="$1" found
    if is_id "$arg"; then
        found="$(awk -F '\t' -v id="sha256:${arg#sha256:}" 'index($1, id) == 1 { print $1; exit }' "$images")"
    else
        found="$(awk -F '\t' -v ref="$arg" '$2 == ref { print $1; exit }' "$images")"
    fi
    [ -n "$found" ] || return 1
    printf '%s\n' "$found"
}

# names_count <ID> — сколько у образа имён (строка "-" — образ без имени).
names_count() { awk -F '\t' -v id="$1" '$1 == id && $2 != "-" { n++ } END { print n + 0 }' "$images"; }

# container_using <ID> — контейнер (running или stopped), созданный из образа.
container_using() { awk -F '\t' -v id="$1" '$2 == id { print $1; found=1; exit } END { exit !found }' "$containers"; }

# repository_of <имя> — имя без тега и без digest: 10.1.1.249:5000/krikz/rob_box:x → 10.1.1.249:5000/krikz/rob_box.
repository_of() {
    local name="${1%%@*}"
    case "${name##*/}" in
        *:*) name="${name%:*}" ;;
    esac
    printf '%s' "$name"
}

if [ "${1:-}" = "image" ] && [ "${2:-}" = "inspect" ]; then
    shift 2
    fmt=""
    target=""
    while [ $# -gt 0 ]; do
        case "$1" in
            -f) fmt="$2"; shift 2 ;;
            *) target="$1"; shift ;;
        esac
    done
    if ! id="$(resolve_id "$target")"; then
        echo "Error response from daemon: No such image: $target" >&2
        exit 1
    fi
    case "$fmt" in
        "") ;;
        '{{.Id}}') printf '%s\n' "$id" ;;
        *RepoTags*) awk -F '\t' -v id="$id" '$1 == id && $2 != "-" && $2 !~ /@sha256:/ { print $2 }' "$images" ;;
        *RepoDigests*) awk -F '\t' -v id="$id" '$1 == id && $2 ~ /@sha256:/ { print $2 }' "$images" ;;
        *) echo "fake docker: unknown image inspect format: $fmt" >&2; exit 1 ;;
    esac
    exit 0
fi

# rmi без -f, как живой daemon (замер 10.12.2026, docker 27.3.1, #5347):
#   rmi <id>   образ с двумя и более именами — отказ «image is referenced in
#              multiple repositories»; с одним именем или без имён — удаление;
#   rmi <имя>  снимает одно имя. Последнее имя удаляет образ; последнее имя
#              образа, занятого контейнером, — отказ. НЕ последнее имя занятого
#              образа снимается молча: это и есть поломка #5089.
#   Снят последний тег репозитория — уходят и digest-ссылки этого репозитория.
# Аргументов может быть несколько; код 1, если отказ был хотя бы по одному.
if [ "${1:-}" = "rmi" ]; then
    shift
    rc=0
    for arg in "$@"; do
        # Лог — до отказа демона, ровно переданный аргумент.
        printf '%s\n' "$arg" >> "$state/rmi.log"
        case " ${FAKE_RMI_FAIL:-} " in
            *" $arg "*)
                echo "Error response from daemon: ${FAKE_RMI_FAIL_TEXT:-device or resource busy}" >&2
                rc=1
                continue
                ;;
        esac
        if ! id="$(resolve_id "$arg")"; then
            echo "Error response from daemon: No such image: $arg" >&2
            rc=1
            continue
        fi
        short="${id#sha256:}"
        short="${short:0:12}"
        if is_id "$arg"; then
            if cid="$(container_using "$id")"; then
                echo "Error response from daemon: conflict: unable to delete $short (must be forced) - image is being used by stopped container $cid" >&2
                rc=1
                continue
            fi
            if [ "$(names_count "$id")" -gt 1 ]; then
                echo "Error response from daemon: conflict: unable to delete $short (must be forced) - image is referenced in multiple repositories" >&2
                rc=1
                continue
            fi
            awk -F '\t' -v id="$id" '$1 != id' "$images" > "$images.tmp"
            mv "$images.tmp" "$images"
            continue
        fi
        if [ "$(names_count "$id")" -le 1 ] && cid="$(container_using "$id")"; then
            echo "Error response from daemon: conflict: unable to remove repository reference \"$arg\" (must force) - container $cid is using its referenced image $short" >&2
            rc=1
            continue
        fi
        awk -F '\t' -v id="$id" -v ref="$arg" '!($1 == id && $2 == ref)' "$images" > "$images.tmp"
        mv "$images.tmp" "$images"
        repo="$(repository_of "$arg")"
        tags_left="$(awk -F '\t' -v id="$id" -v repo="$repo" '
            $1 == id && $2 !~ /@sha256:/ && (index($2, repo ":") == 1 || $2 == repo) { n++ } END { print n + 0 }' "$images")"
        if [ "$tags_left" -eq 0 ]; then
            awk -F '\t' -v id="$id" -v repo="$repo" '!($1 == id && index($2, repo "@sha256:") == 1)' "$images" > "$images.tmp"
            mv "$images.tmp" "$images"
        fi
    done
    exit "$rc"
fi

if [ "${1:-}" = "tag" ]; then
    id="${2:-}"
    ref="${3:-}"
    full="$(canonical_id "$id")"
    if ! awk -F '\t' -v id="$full" '$1 == id { found=1 } END { exit !found }' "$images"; then
        echo "Error: No such image: $id" >&2
        exit 1
    fi
    id="$full"
    # Тег уже есть на другом ID — снимаем его оттуда (как живой daemon) и
    # вешаем на id контейнера.
    awk -F '\t' -v ref="$ref" '$2 != ref' "$images" > "$images.tmp"
    mv "$images.tmp" "$images"
    printf '%s\t%s\n' "$id" "$ref" >> "$images"
    printf '%s %s\n' "$id" "$ref" >> "$state/tag.log"
    exit 0
fi

if [ "${1:-}" = "compose" ] && [ "${2:-}" = "config" ]; then
    if [ "${FAKE_COMPOSE_RC:-0}" -ne 0 ]; then
        echo "no compose file" >&2
        exit 1
    fi
    if [ "${3:-}" = "--images" ]; then
        printf '%s\n' "${FAKE_COMPOSE_IMAGES:-}"
    fi
    exit 0
fi

echo "fake docker: unexpected invocation: $*" >&2
exit 1
