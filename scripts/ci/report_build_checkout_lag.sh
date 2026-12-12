#!/usr/bin/env bash
# ============================================================================
# report_build_checkout_lag.sh — деплой показывает, что сборочная машина ещё не применила влитые
# правки docker/build и docker/monitoring (issue #5381).
#
# Читает файл состояния, который на сборочной машине пишет docker/build/scripts/checkout_lag.sh
# (cron, раз в полчаса; /tmp машины подключён в контейнеры раннеров). Ничего не чинит и деплой не
# останавливает: код возврата всегда 0. Предупреждения идут в журнал шага и в итог запуска.
#
#   report_build_checkout_lag.sh [файл состояния]
#
# Переменные:
#   ROBBOX_CHECKOUT_LAG_MAX_AGE_S   старше — данные считаются старыми (по умолчанию 7200 с: четыре запуска cron)
#   ROBBOX_NOW_EPOCH                «сейчас» в секундах эпохи (для тестов)
#   GITHUB_STEP_SUMMARY             файл итога запуска (задаёт GitHub Actions)
# ============================================================================

set -uo pipefail

file="${1:-/tmp/robbox_build_checkout_lag.env}"
max_age="${ROBBOX_CHECKOUT_LAG_MAX_AGE_S:-7200}"
now="${ROBBOX_NOW_EPOCH:-$(date -u +%s)}"
title="Build machine checkout (#5381)"

summary() {
    if [ -n "${GITHUB_STEP_SUMMARY:-}" ]; then
        echo "$1" >> "$GITHUB_STEP_SUMMARY"
    fi
}

if [ ! -r "$file" ]; then
    echo "::notice title=$title::Файла $file нет: сторож отставания чекаута на сборочной машине не установлен (docker/build/README.md, раздел «Обновление инфраструктуры»)."
    exit 0
fi

# Значения читаются как данные, файл не исполняется: только известные ключи и только безопасные знаки.
declare -A state=()
while IFS='=' read -r key value; do
    case "$key" in
        checked_at | checked_epoch | fetch | branch | checkout_branch | head | upstream | behind_total | behind_build | behind_monitoring | changed_by_hand)
            if [[ "$value" =~ ^[A-Za-z0-9._:/-]*$ ]]; then
                state[$key]="$value"
            fi
            ;;
    esac
done < "$file"

number() {
    local value="${state[$1]:-}"
    if [[ "$value" =~ ^[0-9]+$ ]]; then echo "$value"; else echo -1; fi
}

checked_epoch="$(number checked_epoch)"
behind_total="$(number behind_total)"
behind_build="$(number behind_build)"
behind_monitoring="$(number behind_monitoring)"
changed_by_hand="$(number changed_by_hand)"
head_commit="${state[head]:-?}"
upstream="${state[upstream]:-?}"
checked_at="${state[checked_at]:-?}"

if [ "$checked_epoch" -lt 0 ] || [ "$behind_build" -lt 0 ] || [ "$behind_monitoring" -lt 0 ]; then
    echo "::warning title=$title::Файл $file не читается как состояние чекаута: отстала ли сборочная машина, неизвестно."
    summary "⚠️ Сборочная машина: файл состояния чекаута не читается — отставание неизвестно (#5381)"
    exit 0
fi

age=$((now - checked_epoch))
if [ "$age" -gt "$max_age" ]; then
    echo "::warning title=$title::Сторож отставания чекаута молчит $((age / 3600)) ч $(((age % 3600) / 60)) мин (последняя запись $checked_at): отстала ли сборочная машина сейчас, неизвестно."
    summary "⚠️ Сборочная машина: сторож отставания чекаута молчит с $checked_at (#5381)"
fi

if [ "${state[fetch]:-}" = failed ]; then
    echo "::notice title=$title::Сборочная машина не смогла спросить origin ($checked_at): сравнение идёт с последним известным origin/${state[branch]:-develop}."
fi

if [ "$behind_build" -gt 0 ] || [ "$behind_monitoring" -gt 0 ]; then
    echo "::warning title=$title::Чекаут сборочной машины отстал ($head_commit → $upstream). Коммитов позади: docker/build — $behind_build, docker/monitoring — $behind_monitoring. Влитые правки этих каталогов не действуют, пока на машине не выполнят git pull и docker compose up -d."
    summary "⚠️ Сборочная машина отстала ($head_commit → $upstream). Коммитов позади: docker/build — $behind_build, docker/monitoring — $behind_monitoring (#5381)"
else
    echo "✅ Чекаут сборочной машины не отстаёт по docker/build и docker/monitoring ($head_commit, всего позади $behind_total, проверено $checked_at)"
fi

if [ "$changed_by_hand" -gt 0 ]; then
    echo "::warning title=$title::На сборочной машине руками изменено файлов в docker/build и docker/monitoring: $changed_by_hand. git pull их не обновит."
    summary "⚠️ Сборочная машина: $changed_by_hand файлов docker/build и docker/monitoring изменены руками (#5381)"
fi
exit 0
