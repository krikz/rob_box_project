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
# Перед командой запоминает работающие контейнеры (ID и имя) и время, выполняет
# команду, затем читает журнал dockerd за это время. Строка
#   Container failed to exit within 20s of signal 2 - using the force
# значит: контейнер сигнал получил (или не услышал) и не вышел. Печатает одно из:
#   stop: все N контейнеров вышли по сигналу
#   stop: убито по таймауту K из N: имя (сигнал 2, срок 20s), …
#   stop: не проверено — <причина>
# N — контейнеры, которые команда остановила: работали до неё и не работают
# после. Те, кого команда не трогает (в деплое это cadvisor и promtail), в счёт
# не идут. При K > 0 печатает ещё строку `::warning …::` — GitHub Actions
# показывает её в сводке запуска.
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

# Работающие контейнеры до остановки: после `compose down` их уже нет, имя по ID не узнать.
known="$(docker ps --no-trunc --format '{{.ID}} {{.Names}}' 2> /dev/null)" || known=""
since="$(date +%s)"

"$@"
rc=$?

# Кто работает после команды. Список не получен — счёта остановленных нет, отчёт честно говорит об этом.
if ! running_after="$(docker ps --no-trunc --format '{{.ID}}' 2> /dev/null)"; then
    echo "$prefix: не проверено — список контейнеров после остановки не получен"
    exit "$rc"
fi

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
# Без конвейера: при `pipefail` связка `printf | grep -q` изредка даёт 141 - grep выходит на первой строке,
# а printf ещё пишет. Тогда отчёт сказал бы «не работал ни один контейнер» про плату с полным стеком.
if [ -z "${known//[[:space:]]/}" ]; then
    echo "$prefix: не проверено — до остановки не работал ни один контейнер"
    exit "$rc"
fi

# «<id> <сигнал> <срок>» по строке на убитый контейнер.
killed="$(printf '%s\n' "$journal" \
    | sed -n 's/.*Container failed to exit within \([0-9a-z.]*\) of signal \([0-9]*\) - using the force.*container=\([0-9a-f]\{12,64\}\).*/\3 \2 \1/p')"

names=""
count=0
killed_ids=""
while read -r id signal grace; do
    [ -n "$id" ] || continue
    name="$(printf '%s\n' "$known" | awk -v id="$id" 'index($1, id) == 1 { print $2; exit }')"
    # Чужой контейнер (не из снимка) — не наша остановка.
    [ -n "$name" ] || continue
    count=$((count + 1))
    killed_ids="$killed_ids $id"
    names="${names:+$names, }$name (сигнал $signal, срок $grace)"
done <<< "$killed"

# Остановленные: работали до команды и не работают после. Убитый считается остановленным и тогда,
# когда он снова работает (`docker restart`: ID тот же).
# Списки ID идут в awk одной строкой через пробел: перевод строки в значении `-v` не каждый awk принимает.
total="$(printf '%s\n' "$known" | awk -v after="$(printf '%s' "$running_after" | tr '\n' ' ')" -v killed="$killed_ids" '
    BEGIN {
        count_after = split(after, ids, " ")
        for (i = 1; i <= count_after; i++) alive[ids[i]] = 1
        count_killed = split(killed, ids, " ")
        for (i = 1; i <= count_killed; i++) dead[ids[i]] = 1
    }
    NF {
        stopped = !($1 in alive)
        for (id in dead) if (index($1, id) == 1) stopped = 1
        if (stopped) total++
    }
    END { print total + 0 }')"

if [ "$total" -eq 0 ]; then
    echo "$prefix: не проверено — команда не остановила ни одного контейнера"
elif [ "$count" -eq 0 ]; then
    echo "$prefix: все $total контейнеров вышли по сигналу"
else
    echo "$prefix: убито по таймауту $count из $total: $names"
    echo "::warning title=Контейнеры убиты по таймауту${label:+ ($label)}::$count из $total не вышли по сигналу остановки: $names"
fi
exit "$rc"
