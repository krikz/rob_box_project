#!/usr/bin/env bash
# Плановый перезапуск роутера zenoh, который занял слишком много памяти (#5242).
#
# Зачем. Каждый узел ROS, который появился и исчез на любой плате, оставляет в каждом роутере робота
# 200–300 КиБ: ошибка zenoh eclipse-zenoh/zenoh#2825, релиза с исправлением нет. Лимит роутера на Vision Pi
# и Sound Pi — 128 МиБ. У лимита ядро убивает роутер в случайный момент, посреди серии стенда или поездки.
# Скрипт делает то же самое в момент, который выбрал оператор.
#
# Запускайте на плате, когда робот стоит: перезапуск рвёт связь между платами на несколько секунд.
# Узлы той же платы связаны напрямую и роутер не ждут; к новому роутеру они подключаются сами.
#
#   restart_bloated_router.sh                    перезапустить, если роутер занял 80 МиБ и больше
#   restart_bloated_router.sh --threshold-mib 60 свой порог
#   restart_bloated_router.sh --dry-run          только показать память и решение
#   restart_bloated_router.sh --force            перезапустить при любой памяти
#   restart_bloated_router.sh --container ИМЯ    роутер не под именем zenoh-router*
#   restart_bloated_router.sh --health-timeout 120
#
# Код возврата: 0 — перезапуск не нужен либо выполнен и роутер здоров;
#               1 — роутер перезапущен, но не стал healthy за срок;
#               2 — ошибка вызова, роутер не найден или его память прочитать не удалось.
set -euo pipefail

THRESHOLD_MIB=80
HEALTH_TIMEOUT=90
DRY_RUN=0
FORCE=0
CONTAINER=""
PROC_ROOT="${RESTART_ROUTER_PROC_ROOT:-/proc}"

err() { echo "restart_bloated_router: $*" >&2; }

while [ "$#" -gt 0 ]; do
    case "$1" in
        --threshold-mib) THRESHOLD_MIB="${2:-}"; shift 2 ;;
        --health-timeout) HEALTH_TIMEOUT="${2:-}"; shift 2 ;;
        --container) CONTAINER="${2:-}"; shift 2 ;;
        --dry-run) DRY_RUN=1; shift ;;
        --force) FORCE=1; shift ;;
        -h | --help) sed -n '2,/^set -euo pipefail$/p' "$0" | sed '$d' | sed 's/^# \{0,1\}//'; exit 0 ;;
        *) err "неизвестный аргумент '$1' (см. --help)"; exit 2 ;;
    esac
done

case "$THRESHOLD_MIB" in
    "" | *[!0-9]*)
        err "--threshold-mib: нужно целое число МиБ, получено '$THRESHOLD_MIB'"
        exit 2
        ;;
esac
case "$HEALTH_TIMEOUT" in
    "" | *[!0-9]*)
        err "--health-timeout: нужно целое число секунд, получено '$HEALTH_TIMEOUT'"
        exit 2
        ;;
esac

if [ -z "$CONTAINER" ]; then
    # Имена роутеров на платах: zenoh-router (Main), zenoh-router-vision, zenoh-router-sound.
    names="$(docker ps --format '{{.Names}}')"
    found="$(grep -E '^zenoh-router(-[a-z0-9]+)?$' <<< "$names" || true)"
    count="$(grep -c . <<< "$found" || true)"
    if [ "$count" -eq 0 ]; then
        err "работающего контейнера zenoh-router* нет (docker ps)"
        exit 2
    fi
    if [ "$count" -gt 1 ]; then
        err "роутеров несколько, назовите нужный через --container: $(tr '\n' ' ' <<< "$found")"
        exit 2
    fi
    CONTAINER="$found"
fi

# Память, КиБ. Сначала то, по чему ядро считает лимит (docker stats). На плате без учёта памяти контейнеров
# docker stats отдаёт 0 — тогда резидентная память процесса роутера.
# Число docker stats переводит сам bash, целыми. awk тут нельзя: mawk читает дробь по локали, и при русской
# локали «1.5GiB» становилось 1 ГиБ (песочница стенда, 11.12.2026).
to_kib() {  # "71.15MiB" → 72857, "1.5GiB" → 1572864, "512KiB" → 512
    local value="$1" number unit whole fraction per_unit
    number="${value%%[A-Za-z]*}"
    unit="${value#"$number"}"
    case "$number" in "" | *[!0-9.]* | *.*.* | .) echo -1; return 0 ;; esac
    case "$unit" in
        GiB) per_unit=1048576 ;;
        MiB) per_unit=1024 ;;
        KiB) per_unit=1 ;;
        B) per_unit=0 ;;
        *) echo -1; return 0 ;;
    esac
    whole="${number%%.*}"
    fraction=""
    [ "$number" = "$whole" ] || fraction="${number#*.}"
    fraction="${fraction}000"
    fraction="${fraction:0:3}"
    if [ "$per_unit" -eq 0 ]; then
        echo $((10#${whole:-0} / 1024))
        return 0
    fi
    # 10# — число с ведущим нулём bash иначе читает как восьмеричное.
    echo $(((10#${whole:-0} * 1000 + 10#$fraction) * per_unit / 1000))
}

memory_kib() {
    local usage stats_kib pid rss_kib
    usage="$(docker stats --no-stream --format '{{.MemUsage}}' "$CONTAINER" 2>/dev/null || true)"
    stats_kib="$(to_kib "${usage%% *}")"
    if [ "${stats_kib:--1}" -gt 0 ]; then
        echo "$stats_kib"
        return 0
    fi
    pid="$(docker inspect -f '{{.State.Pid}}' "$CONTAINER" 2>/dev/null || true)"
    rss_kib="$(awk '/^VmRSS:/ { print $2 }' "$PROC_ROOT/$pid/status" 2>/dev/null || true)"
    case "$rss_kib" in "" | *[!0-9]*) return 1 ;; esac
    echo "$rss_kib"
}

if ! before_kib="$(memory_kib)"; then
    err "память контейнера $CONTAINER прочитать не удалось (docker stats и $PROC_ROOT/<pid>/status)"
    exit 2
fi
before_mib=$((before_kib / 1024))
echo "роутер $CONTAINER: занято ${before_mib} МиБ, порог ${THRESHOLD_MIB} МиБ"

if [ "$FORCE" -eq 0 ] && [ "$before_mib" -lt "$THRESHOLD_MIB" ]; then
    echo "перезапуск не нужен"
    exit 0
fi
if [ "$DRY_RUN" -eq 1 ]; then
    echo "DRY-RUN: перезапустил бы $CONTAINER"
    exit 0
fi

echo "перезапускаю $CONTAINER"
docker restart -t 10 "$CONTAINER" > /dev/null

# Здоровье: у роутера проекта есть healthcheck (REST на порту 8000). Без healthcheck хватает «running».
HEALTH_FORMAT='{{if .State.Health}}{{.State.Health.Status}}{{else}}{{.State.Status}}{{end}}'
SECONDS=0
status=""
while [ "$SECONDS" -lt "$HEALTH_TIMEOUT" ]; do
    status="$(docker inspect -f "$HEALTH_FORMAT" "$CONTAINER" 2>/dev/null || true)"
    case "$status" in healthy | running) break ;; esac
    sleep 1
done
case "$status" in
    healthy | running) ;;
    *)
        err "$CONTAINER не стал healthy за ${HEALTH_TIMEOUT} с (состояние: ${status:-неизвестно})." \
            "Смотрите: docker logs --tail 50 $CONTAINER"
        exit 1
        ;;
esac
after_kib="$(memory_kib || echo 0)"
echo "роутер $CONTAINER: $status через ${SECONDS} с, занято $((after_kib / 1024)) МиБ (было ${before_mib})"
