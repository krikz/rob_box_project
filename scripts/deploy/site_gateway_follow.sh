#!/usr/bin/env bash
# ============================================================================
# site_gateway_follow.sh — шлюз площадки следует за чекаутом (#6207, ADR-0178 §2.2).
#
# Зачем. Шлюз «робот — площадка» (zenoh-site-gateway) — отдельный проект
# compose на Main Pi (docker/main/compose.site-gateway.yaml). Выкатка его не
# поднимает и не останавливает: на этапе Э1 его включают руками. Конфиг шлюза
# собирается один раз, при старте контейнера. Правки белого списка 17.12 (#6172)
# и 18.12 (#6183) после выкаток применяли руками.
#
# Подкоманды:
#   sessions
#       На сборочной машине, в шаге раннера (раннер в сети хоста): сколько
#       сеансов открыто в консоли площадки (шлем, браузер) — по её же
#       /healthz, поле sessions_active. По соединениям считать нельзя:
#       страница, отпустившая связь (шлем снят, #6221), раз в минуту сверяет
#       сборку и держит TCP на 443 — выкатка 23.12 ждала такую вместо сеанса.
#       Соединения есть, а сеансов 0 — спрашивает ещё дважды: связь шлема
#       могла оборваться на секунды. Консоль не ответила — число установленных
#       TCP-соединений на портах 443 и 8443 (127.0.0.0/8 и ::1 не в счёт), а
#       нет и файлов /proc/net/tcp* — unknown.
#   follow --headset-sessions <N|unknown>
#       На Main Pi. Конфиг из чекаута собирается тем же стартовым скриптом
#       шлюза (ZENOH_RENDER_ONLY=1) с окружением работающего контейнера и
#       сравнивается по sha256 с /tmp/zenoh_site_gateway.json5 в контейнере.
#       Время файлов не сравнивается: оно меняется и без правки (клон, checkout).
#       Образ из чекаута (`docker compose ... config --images`) сравнивается с
#       образом контейнера: шлюз переводили со штатного zenoh на образ роутера
#       платы (#6211), конфиг при этом тот же. Образ из чекаута не прочитан —
#       сверяется только конфиг.
#       Конфиг или образ другой и сеансов 0 — шлюз пересоздаётся с прежним
#       окружением, потом проверка: healthy, в контейнере конфиг и образ из чекаута.
#       Сеанс есть или число неизвестно — шлюз ждёт: пересоздание рвёт связь
#       консоли площадки с роботом на 10–15 с.
#
# Шлюза нет или он остановлен — ничего. Итог выкатки скрипт не красит: сбой —
# строка `::warning`, код 0. Код 2 — неверные аргументы.
#
# Тесты подставляют docker и curl через PATH, файлы /proc/net/tcp* — через
# SITE_SESSIONS_PROC_FILES, паузу между вопросами консоли — через
# SITE_SESSIONS_POLL_S, ожидание healthy — через SITE_GATEWAY_HEALTH_TIMEOUT_S
# и SITE_GATEWAY_POLL_S.
# ============================================================================

set -uo pipefail

CONTAINER="zenoh-site-gateway"
COMPOSE_PROJECT="site-gateway"
COMPOSE_FILE="compose.site-gateway.yaml"
RUNNING_CONFIG="/tmp/zenoh_site_gateway.json5"
# Узел консоли на петлевом адресе машины (docker/site/compose.site.yaml, QUEST_WS_PORT).
CONSOLE_HEALTH_URL="http://127.0.0.1:8766/healthz"

here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
repo="$(cd "$here/../.." && pwd)"
project_dir="$repo/docker/main"
render_script="$repo/docker/common/scripts/zenoh-router/start_zenoh_site_gateway.sh"
config_src="$project_dir/config/site_gateway/zenoh_site_gateway.json5"
health_timeout_s="${SITE_GATEWAY_HEALTH_TIMEOUT_S:-90}"
poll_s="${SITE_GATEWAY_POLL_S:-5}"
sessions_poll_s="${SITE_SESSIONS_POLL_S:-5}"

note() {
    echo "шлюз площадки: $*"
}

warn() {
    echo "::warning title=Шлюз площадки (#6207)::$*"
}

usage() {
    sed -n '2,38p' "$0"
}

# Сколько сеансов открыто по словам самой консоли; пусто — не ответила.
console_sessions() {
    curl -fsS --max-time 5 "$CONSOLE_HEALTH_URL" 2> /dev/null \
        | sed -n 's/.*"sessions_active": *\([0-9][0-9]*\).*/\1/p'
}

count_sessions() {
    local connections open attempt
    connections="$(count_connections)"
    for attempt in 1 2 3; do
        [ "$attempt" = 1 ] || sleep "$sessions_poll_s"
        open="$(console_sessions)"
        if [ "$open" != 0 ]; then
            echo "${open:-$connections}"
            return 0
        fi
        [ "$connections" != 0 ] || break
    done
    echo 0
}

# Число соединений ESTABLISHED (состояние 01) с локальным портом 443 (01BB) или 8443 (20FB).
# Адреса в /proc/net/tcp* — шестнадцатеричные слова в порядке байтов машины: 127.0.0.1 — 0100007F.
count_connections() {
    local files=() file out
    for file in ${SITE_SESSIONS_PROC_FILES:-/proc/net/tcp /proc/net/tcp6}; do
        [ -r "$file" ] && files+=("$file")
    done
    if [ "${#files[@]}" -eq 0 ]; then
        echo unknown
        return 0
    fi
    out="$(awk '
        FNR == 1 { next }
        $4 != "01" { next }
        {
            n = split($2, local_part, ":")
            port = local_part[n]
            if (port != "01BB" && port != "20FB") next
            split($3, remote_part, ":")
            peer = remote_part[1]
            if (length(peer) == 8 && substr(peer, 7, 2) == "7F") next
            if (peer == "00000000000000000000000001000000") next
            if (substr(peer, 1, 24) == "0000000000000000FFFF0000" && substr(peer, 31, 2) == "7F") next
            sessions++
        }
        END { print sessions + 0 }
    ' "${files[@]}")" || out=""
    case "$out" in
        '' | *[!0-9]*) echo unknown ;;
        *) echo "$out" ;;
    esac
}

short_hash() {
    sha256sum "$1" | cut -c1-12
}

follow() {
    local sessions="$1"
    local status envs endpoint listen_ip workdir new_hash old_hash after_hash health waited
    local image_now image_want image_after changes

    if ! status="$(docker inspect -f '{{.State.Status}}' "$CONTAINER" 2> /dev/null)"; then
        note "контейнера $CONTAINER нет — не трогаю (на этапе Э1 шлюз включают руками)"
        return 0
    fi
    if [ "$status" != running ]; then
        note "$CONTAINER в состоянии $status — не трогаю"
        return 0
    fi
    if ! envs="$(docker inspect -f '{{range .Config.Env}}{{println .}}{{end}}' "$CONTAINER")"; then
        warn "окружение $CONTAINER не прочитано — шлюз не трогаю"
        return 0
    fi
    endpoint="$(printf '%s\n' "$envs" | sed -n 's/^ZENOH_SITE_ENDPOINT=//p')"
    listen_ip="$(printf '%s\n' "$envs" | sed -n 's/^ZENOH_LISTEN_IP=//p')"
    if [ -z "$endpoint" ] || [ -z "$listen_ip" ]; then
        warn "в окружении $CONTAINER нет ZENOH_SITE_ENDPOINT или ZENOH_LISTEN_IP — шлюз не трогаю"
        return 0
    fi

    workdir="$(mktemp -d)"
    # shellcheck disable=SC2064  # каталог известен сейчас
    trap "rm -rf '$workdir'" EXIT
    if ! ZENOH_LISTEN_IP="$listen_ip" ZENOH_SITE_ENDPOINT="$endpoint" \
        ZENOH_SITE_GATEWAY_CONFIG="$config_src" ZENOH_SITE_GATEWAY_CONFIG_OUT="$workdir/new.json5" \
        ZENOH_RENDER_ONLY=1 sh "$render_script" > "$workdir/render.log" 2>&1; then
        warn "конфиг из чекаута не собрался: $(tail -n 1 "$workdir/render.log") — шлюз не трогаю"
        return 0
    fi
    if ! docker exec "$CONTAINER" cat "$RUNNING_CONFIG" > "$workdir/running.json5" 2> /dev/null; then
        warn "$RUNNING_CONFIG в $CONTAINER не прочитан — шлюз не трогаю"
        return 0
    fi
    new_hash="$(short_hash "$workdir/new.json5")"
    old_hash="$(short_hash "$workdir/running.json5")"
    image_now="$(docker inspect -f '{{.Config.Image}}' "$CONTAINER" 2> /dev/null)" || image_now=""
    image_want="$(cd "$project_dir" \
        && ZENOH_SITE_ENDPOINT="$endpoint" ZENOH_LISTEN_IP="$listen_ip" \
            docker compose -p "$COMPOSE_PROJECT" -f "$COMPOSE_FILE" config --images 2> /dev/null | sed -n '1p')" || image_want=""
    changes=""
    [ "$new_hash" = "$old_hash" ] || changes="конфиг $old_hash → $new_hash"
    if [ -n "$image_want" ] && [ "$image_want" != "$image_now" ]; then
        changes="${changes:+$changes, }образ ${image_now:-?} → $image_want"
    fi
    if [ -z "$changes" ]; then
        if [ -n "$image_want" ]; then
            note "конфиг тот же ($new_hash), образ тот же ($image_want) — не трогаю"
        else
            note "конфиг тот же ($new_hash) — не трогаю (образ из чекаута не прочитан, сверен только конфиг)"
        fi
        return 0
    fi

    case "$sessions" in
        0) ;;
        '' | *[!0-9]*)
            warn "шлюз ждёт: число сеансов консоли площадки неизвестно; $changes. Пересоздаст следующая выкатка или человек руками (docs/deployment/DEPLOYMENT_WORKFLOW.md)"
            return 0
            ;;
        *)
            warn "шлюз ждёт: в консоли площадки сеансов: $sessions (шлем); $changes. Пересоздаст следующая выкатка или человек руками (docs/deployment/DEPLOYMENT_WORKFLOW.md)"
            return 0
            ;;
    esac

    note "сменилось: $changes; сеансов в консоли площадки нет — пересоздаю"
    if ! (cd "$project_dir" \
        && ZENOH_SITE_ENDPOINT="$endpoint" ZENOH_LISTEN_IP="$listen_ip" \
            docker compose -p "$COMPOSE_PROJECT" -f "$COMPOSE_FILE" up -d --force-recreate --pull never); then
        warn "пересоздание не прошло — проверьте шлюз руками: docker ps --filter name=$CONTAINER"
        return 0
    fi

    waited=0
    health=""
    while :; do
        health="$(docker inspect -f '{{if .State.Health}}{{.State.Health.Status}}{{end}}' "$CONTAINER" 2> /dev/null)" || health=""
        [ "$health" = healthy ] && break
        [ "$waited" -ge "$health_timeout_s" ] && break
        sleep "$poll_s"
        waited=$((waited + poll_s))
    done
    if [ "$health" != healthy ]; then
        warn "пересоздан, но не healthy за $waited с (сейчас: ${health:-нет данных}) — журнал: docker logs --tail 50 $CONTAINER"
        return 0
    fi
    if ! docker exec "$CONTAINER" cat "$RUNNING_CONFIG" > "$workdir/after.json5" 2> /dev/null; then
        warn "пересоздан и healthy, но $RUNNING_CONFIG не прочитан — сверьте конфиг руками"
        return 0
    fi
    after_hash="$(short_hash "$workdir/after.json5")"
    if [ "$after_hash" != "$new_hash" ]; then
        warn "пересоздан и healthy, но конфиг в контейнере $after_hash, а из чекаута $new_hash"
        return 0
    fi
    image_after="$(docker inspect -f '{{.Config.Image}}' "$CONTAINER" 2> /dev/null)" || image_after=""
    if [ -n "$image_want" ] && [ "$image_after" != "$image_want" ]; then
        warn "пересоздан и healthy, но образ в контейнере ${image_after:-?}, а из чекаута $image_want"
        return 0
    fi
    note "пересоздан: $changes, healthy за $waited с"
}

command="${1:-}"
[ $# -gt 0 ] && shift
case "$command" in
    sessions)
        if [ $# -gt 0 ]; then
            echo "site_gateway_follow: sessions без аргументов, получено: $*" >&2
            exit 2
        fi
        count_sessions
        ;;
    follow)
        sessions="unknown"
        while [ $# -gt 0 ]; do
            case "$1" in
                --headset-sessions)
                    if [ $# -lt 2 ]; then
                        echo "site_gateway_follow: --headset-sessions без значения" >&2
                        exit 2
                    fi
                    sessions="$2"
                    shift 2
                    ;;
                *)
                    echo "site_gateway_follow: неизвестный аргумент: $1 (ожидалось: --headset-sessions N|unknown)" >&2
                    exit 2
                    ;;
            esac
        done
        follow "$sessions"
        ;;
    -h | --help)
        usage
        ;;
    *)
        echo "site_gateway_follow: подкоманда sessions или follow --headset-sessions N|unknown" >&2
        exit 2
        ;;
esac
