#!/usr/bin/env bash
# Замок выкаток на роботе (#6302): файл на Main Pi называет ветки, с которых выкатка разрешена.
#
# Зачем. После испытания Lyrical робот живёт на ветке испытания (trial/lyrical-<коммит>) до решения владельца.
# Выкатку develop с restart_scope=changed останавливает шаг «Distro switch check», а с restart_scope=all
# она штатно вернула бы робота на Humble. Правило «выкатывать только с ветки испытания или отката» держалось
# договорённостью (доска 20.12.2026 14:09Z); этот шаг держит его на роботе.
#
# Замок — файл /etc/rob_box/deploy-freeze на Main Pi (root; переживает перезагрузку, в отличие от
# /tmp/hil.lock — тот снимает `hil.sh off`, и это замок стенда, а не выкаток). Строки файла:
#   reason: <почему и по чьему слову>   печатается в отказе; строк может быть несколько
#   allow: <шаблон ветки>               ветка запуска, с которой выкатка разрешена; шаблон bash: trial/lyrical-*
# Пустые строки и строки с # пропускаются. Файл без строк allow: запрещает выкатку с любой ветки.
# Снять замок — удалить файл, разрешить ветку — дописать строку allow: (по слову владельца или координатора).
# Выкатки с веток, созданных до этого шага, замок не останавливает: шаг идёт из чекаута ветки запуска.
#
#   check_deploy_freeze.sh <ветка запуска> <команда до Main Pi>...
#   пример: check_deploy_freeze.sh develop ssh -o BatchMode=yes ros2@10.1.1.10
# Последним аргументом команде добавляется чтение файла на стороне Pi. Ветка на Pi не уходит: сравнение — здесь.
#
# Выход: 0 — замка нет или ветка разрешена; 1 — замок, ветка не разрешена (намеренный отказ);
#        2 — Main Pi не ответил или вызов неверный (тоже стоп: состояние неизвестно, деплоить вслепую нельзя).
set -uo pipefail

FREEZE="${DEPLOY_FREEZE_FILE:-/etc/rob_box/deploy-freeze}"
if [ "$#" -lt 2 ]; then
    echo "usage: $0 <ветка запуска> <команда до Main Pi>..." >&2
    exit 2
fi
ref="$1"
shift
if [ -z "$ref" ]; then
    echo "::error::Замок выкаток: не передана ветка запуска"
    exit 2
fi

errf=$(mktemp)
trap 'rm -f "$errf"' EXIT
# stderr (ssh: «Permanently added ... known hosts») отдельно от stdout: ответ Pi читаем только из stdout,
# маркер ищем построчно — предупреждение ssh может прийти и строкой в stdout.
out=$("$@" "if [ -e '$FREEZE' ]; then echo FREEZE_SET; cat '$FREEZE'; else echo FREEZE_NONE; fi" 2>"$errf")
rc=$?
err=$(cat "$errf")
marker=$(grep -m1 -xE 'FREEZE_(SET|NONE)' <<<"$out")

case "$marker" in
    FREEZE_NONE)
        echo "✅ Замка выкаток нет: файла $FREEZE на Main Pi нет"
        exit 0
        ;;
    FREEZE_SET)
        # \r — файл могли править в Windows-редакторе.
        body=$(sed -n '/^FREEZE_SET$/,$p' <<<"$out" | tail -n +2 | tr -d '\r')
        reasons=$(sed -n 's/^[[:space:]]*reason:[[:space:]]*//p' <<<"$body" | sed 's/[[:space:]]*$//' \
            | awk 'NF { printf "%s%s", sep, $0; sep = "; " }')
        allows=()
        while IFS= read -r pattern; do
            [ -n "$pattern" ] && allows+=("$pattern")
        done < <(sed -n 's/^[[:space:]]*allow:[[:space:]]*//p' <<<"$body" | sed 's/[[:space:]]*$//')
        for pattern in ${allows[@]+"${allows[@]}"}; do
            # shellcheck disable=SC2053  # шаблон без кавычек намеренно: это glob (trial/lyrical-*)
            if [[ "$ref" == $pattern ]]; then
                echo "✅ Замок выкаток стоит, ветка '$ref' разрешена (allow: $pattern)"
                if [ -n "$reasons" ]; then
                    echo "   Причина замка: $reasons"
                fi
                exit 0
            fi
        done
        echo "::error title=Замок выкаток (#6302)::Ветка '$ref' не разрешена замком $FREEZE на Main Pi.${reasons:+ Причина: $reasons}"
        echo "❌ Деплой остановлен до каких-либо действий на Pi."
        if [ "${#allows[@]}" -gt 0 ]; then
            echo "   Разрешены ветки: ${allows[*]}"
        else
            echo "   Разрешённых веток в замке нет: выкатка закрыта с любой ветки."
        fi
        echo "   Снять замок или разрешить ветку — по слову владельца или координатора: правка $FREEZE на Main Pi."
        exit 1
        ;;
    *)
        echo "::error::Не удалось прочитать замок выкаток на Main Pi (rc=$rc): ${out:-<пусто>} ${err:+| stderr: $err}"
        exit 2
        ;;
esac
