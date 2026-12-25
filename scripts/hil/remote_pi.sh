#!/usr/bin/env bash
# Помощник hil.sh на стороне Pi (Main или Vision). hil.sh копирует его в /tmp/hil/
# и вызывает по ssh одной подкомандой — так в ssh не уходят многоэтажные кавычки.
# План: docs/research/2026-11-04-hil-robot-on-gazebo-data.md §1.3, эпик #4371.
#
#   remote_pi.sh lock-take <файл> <текст>    атомарно создать замок; есть — код 4
#   remote_pi.sh lock-show <файл>            содержимое замка или «нет»
#   remote_pi.sh lock-release <файл>         снять замок
#   remote_pi.sh pin <compose-каталог> <out> [пометка] оверлей image: <образ контейнера> для всех
#                                            сервисов compose-проекта этого каталога
#   remote_pi.sh stop <контейнер>...         docker stop; проверка, что не работает
#   remote_pi.sh state <контейнер>...        «имя running|exited|absent USE_SIM_TIME=…»
#   remote_pi.sh health <контейнер>          docker inspect JSON (State) на stdout;
#                                            нет контейнера — объект Status=absent, код 0
#   remote_pi.sh compose <каталог> <args>... docker compose в каталоге
#   remote_pi.sh env <контейнер> <ПЕРЕМЕННАЯ> значение env контейнера или «unset»
#   remote_pi.sh maps-dump <контейнер> <БД>  SELECT * FROM maps ORDER BY id (строки a|b|c)
#                                            из SQLite внутри контейнера, ТОЛЬКО чтение
#                                            (mode=ro); нет таблицы/файла — код 7
#   remote_pi.sh tree-print <каталог>        отпечаток каталога одной строкой: «файлов N sha256 H»,
#                                            H — хеш списка «размер время путь»; нет каталога —
#                                            «нет каталога»; ТОЛЬКО чтение
#
# Боевые данные (/data, ./maps) скрипт не пишет. Читает два: maps-dump — боевой реестр
# карт Sound Pi для сверки «до on / после off» (#4392), открывается только на чтение;
# tree-print — боевая галерея лиц Vision Pi для такой же сверки (#5801): имена, размеры и
# время файлов, содержимое не читается.
set -euo pipefail

cmd="${1:-}"
shift || true

state_of() {
    local name="$1" st
    st=$(docker inspect -f '{{.State.Status}}' "$name" 2>/dev/null) || st=absent
    local simt=""
    if [ "$st" != absent ]; then
        simt=$(docker inspect -f '{{range .Config.Env}}{{println .}}{{end}}' "$name" \
            | sed -n 's/^USE_SIM_TIME=//p' | tail -n 1)
    fi
    echo "$name $st USE_SIM_TIME=${simt:-unset}"
}

# Health контейнера целиком: hil.sh off судит готовность по свежему Health.Log
# этого запуска, не по одному слову Status (#5170). Контейнера нет — absent.
health_of() {
    local name="$1" raw
    raw=$(docker inspect "$name" 2>/dev/null) || raw=""
    if [ -z "$raw" ] || [ "$raw" = "[]" ]; then
        printf '%s\n' '{"Name":"'"$name"'","State":{"Status":"absent"}}'
        return 0
    fi
    printf '%s\n' "$raw"
}

case "$cmd" in
    lock-take)
        lock="$1"; text="$2"
        if ! ( set -C; printf '%s\n' "$text" > "$lock" ) 2>/dev/null; then
            echo "замок $lock уже есть: $(cat "$lock" 2>/dev/null)" >&2
            exit 4
        fi
        echo "замок $lock взят"
        ;;
    lock-show)
        if [ -e "$1" ]; then cat "$1"; else echo "нет"; fi
        ;;
    lock-release)
        rm -f -- "$1"
        echo "замок $1 снят"
        ;;
    pin)
        # Один ключ на сервис: docker ps -a может отдать несколько контейнеров
        # с одним com.docker.compose.service (осиротевший recreate, hash-префикс
        # в имени) — повтор ключа ломает compose («mapping key already defined»)
        # и оставляет замок HIL (#4371). Первый выигрывает (ps: newest first).
        # Образ — ссылка, с которой контейнер создан ({{.Config.Image}}): с тегом или digest (#5325).
        # Колонка .Image из docker ps для контейнера, созданного по digest, печатает имя без тега и
        # без digest; compose читает его как :latest, и возврат из HIL падал на «No such image».
        # Третий аргумент — пометка сеанса: первой строкой файла. По ней off узнаёт закрепление
        # своего on и не закрепляет заново по HIL-контейнерам.
        dir="$1"; out="$2"; note="${3:-}"
        mkdir -p "$(dirname "$out")"
        {
            [ -z "$note" ] || printf '# hil-lock: %s\n' "$note"
            echo "services:"
            docker ps -a --filter "label=com.docker.compose.project.working_dir=$dir" \
                --format '{{.Label "com.docker.compose.service"}} {{.ID}}' \
                | while read -r service id; do
                    if [ -z "$service" ] || [ -z "$id" ]; then continue; fi
                    image=$(docker inspect -f '{{.Config.Image}}' "$id" 2>/dev/null) || continue
                    [ -n "$image" ] || continue
                    printf '%s %s\n' "$service" "$image"
                done \
                | awk 'NF == 2 && !seen[$1]++ { printf "  %s:\n    image: \"%s\"\n", $1, $2 }'
        } > "$out"
        n=$(grep -c 'image:' "$out" || true)
        if [ "$n" -eq 0 ]; then
            echo "в $dir нет контейнеров compose — нечего закреплять (стек не поднят?)" >&2
            exit 5
        fi
        echo "закреплено образов: $n ($out)"
        ;;
    stop)
        for name in "$@"; do
            docker stop --time 20 "$name" >/dev/null 2>&1 || true
            st=$(docker inspect -f '{{.State.Running}}' "$name" 2>/dev/null || echo absent)
            if [ "$st" = true ]; then
                echo "❌ $name всё ещё работает после docker stop" >&2
                exit 6
            fi
            echo "$name остановлен ($st)"
        done
        ;;
    state)
        for name in "$@"; do state_of "$name"; done
        ;;
    health)
        [ "$#" -eq 1 ] || { echo "health: нужно ровно одно имя контейнера" >&2; exit 2; }
        health_of "$1"
        ;;
    compose)
        dir="$1"; shift
        cd "$dir"
        docker compose "$@"
        ;;
    env)
        name="$1"; var="$2"
        val=$(docker inspect -f '{{range .Config.Env}}{{println .}}{{end}}' "$name" 2>/dev/null \
            | sed -n "s/^$var=//p" | tail -n 1)
        echo "${val:-unset}"
        ;;
    maps-dump)
        name="$1"; db="$2"
        # Файла нет — sqlite в mode=ro не создаёт его, а падает: «нечего сверять» не путается с «пусто».
        if ! docker exec "$name" python3 -c '
import sqlite3, sys
conn = sqlite3.connect("file:" + sys.argv[1] + "?mode=ro", uri=True)
for row in conn.execute("SELECT * FROM maps ORDER BY id"):
    print("|".join("" if v is None else str(v) for v in row))
' "$db"; then
            echo "❌ maps-dump: не прочитал maps из $db в $name" >&2
            exit 7
        fi
        ;;
    tree-print)
        dir="$1"
        if [ ! -d "$dir" ]; then
            echo "нет каталога"
            exit 0
        fi
        # Список «размер время путь» от корня каталога, порядок строк от локали не зависит.
        list=$(cd "$dir" && find . -type f -printf '%s %T@ %p\n' | LC_ALL=C sort)
        n=$(printf '%s' "$list" | grep -c . || true)
        echo "файлов $n sha256 $(printf '%s\n' "$list" | sha256sum | cut -c1-64)"
        ;;
    *)
        sed -n '2,23p' "$0" >&2
        exit 2
        ;;
esac
