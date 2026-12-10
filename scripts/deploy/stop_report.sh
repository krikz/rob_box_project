#!/usr/bin/env bash
# ============================================================================
# stop_report.sh — кто из контейнеров не вышел по сигналу остановки (issue #5340).
#
# Зачем. `docker stop` и `compose down` шлют контейнеру сигнал и ждут. Не вышел
# за срок — docker убивает его SIGKILL и молчит об этом: в выводе compose
# остановка по сигналу и убийство выглядят одинаково. Замер 09.12.2026: деплой
# убивал 23 контейнера из 29, шаг остановки шёл 42-63 с на плату, и по логу
# деплоя этого не было видно. Скрипт называет таких поимённо.
#
# Использование (на плате):
#   stop_report.sh [--label "Vision Pi"] run <команда остановки…>
#
# Перед командой запоминает контейнеры (ID и имя) и время, выполняет команду,
# затем читает журнал dockerd за это время. Строка
#   Container failed to exit within 20s of signal 2 - using the force
# значит: контейнер сигнал получил (или не услышал) и не вышел. Печатает одно из:
#   stop: все N контейнеров вышли по сигналу
#   stop: убито по таймауту K из N: имя (сигнал 2, срок 20s), …
#   stop: не проверено — <причина>
# При K > 0 печатает ещё строку `::warning …::` — GitHub Actions показывает её
# в сводке запуска.
#
# Код возврата — код команды остановки. Отчёт его не меняет и команду не
# отменяет: нет journalctl, нет прав на журнал — «не проверено».
#
# Тесты подставляют свои `docker` и `journalctl` через PATH.
# ============================================================================

set -uo pipefail

label=""
while [ $# -gt 0 ]; do
    case "$1" in
        --label)
            label="${2:-}"
            shift 2
            ;;
        run)
            shift
            break
            ;;
        -h | --help)
            sed -n '2,29p' "$0"
            exit 0
            ;;
        *)
            echo "stop_report: неизвестный аргумент: $1 (ожидалось: [--label имя] run <команда…>)" >&2
            exit 2
            ;;
    esac
done
if [ $# -eq 0 ]; then
    echo "stop_report: команда остановки не задана" >&2
    exit 2
fi

prefix="stop"
[ -z "$label" ] || prefix="stop [$label]"

# Контейнеры до остановки: после `compose down` их уже нет, имя по ID не узнать.
known="$(docker ps -a --no-trunc --format '{{.ID}} {{.Names}}' 2> /dev/null)" || known=""
total="$(printf '%s\n' "$known" | grep -c . || true)"
since="$(date +%s)"

"$@"
rc=$?

read_journal() {
    command -v journalctl > /dev/null 2>&1 || return 3
    # -1 с: строка dockerd может лечь в ту же секунду, что и снимок.
    journalctl -u docker --since "@$((since - 1))" --no-pager -o cat 2> /dev/null
}

journal="$(read_journal)"
journal_rc=$?
if [ "$journal_rc" -ne 0 ]; then
    echo "$prefix: не проверено — журнал dockerd не читается (код $journal_rc)"
    exit "$rc"
fi
if [ "$total" -eq 0 ]; then
    echo "$prefix: не проверено — список контейнеров до остановки пуст"
    exit "$rc"
fi

# «<id> <сигнал> <срок>» по строке на убитый контейнер.
killed="$(printf '%s\n' "$journal" \
    | sed -n 's/.*Container failed to exit within \([0-9a-z.]*\) of signal \([0-9]*\) - using the force.*container=\([0-9a-f]\{12,64\}\).*/\3 \2 \1/p')"

names=""
count=0
while read -r id signal grace; do
    [ -n "$id" ] || continue
    name="$(printf '%s\n' "$known" | awk -v id="$id" 'index($1, id) == 1 { print $2; exit }')"
    # Чужой контейнер (не из снимка) — не наша остановка.
    [ -n "$name" ] || continue
    count=$((count + 1))
    names="${names:+$names, }$name (сигнал $signal, срок $grace)"
done <<< "$killed"

if [ "$count" -eq 0 ]; then
    echo "$prefix: все $total контейнеров вышли по сигналу"
else
    echo "$prefix: убито по таймауту $count из $total: $names"
    echo "::warning title=Контейнеры убиты по таймауту${label:+ ($label)}::$count из $total не вышли по сигналу остановки: $names"
fi
exit "$rc"
