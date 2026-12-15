#!/usr/bin/env bash
# ============================================================================
# checkout_lag.sh — насколько чекаут сборочной машины отстал от develop (issue #5381).
#
# Зачем. Из чекаута сборочной машины работают оба стека compose (docker/build, docker/monitoring) и ночная
# очистка реестра. Правка, влитая в develop, на машине не действует, пока чекаут не обновят и стек не
# применят. 10.12.2026 чекаут отставал на 3330 коммитов: четыре влитые правки не действовали от суток до
# 73 дней, и этого не было видно нигде.
#
# Что делает. Сам ничего не обновляет и не применяет. Пишет файл состояния; деплой читает его
# (scripts/ci/report_build_checkout_lag.sh) и показывает предупреждение.
#
# Запуск — из cron сборочной машины, раз в полчаса:
#   */30 * * * * bash $HOME/rob_box_project/docker/build/scripts/checkout_lag.sh >/dev/null 2>&1
#
# Файл состояния — строки `ключ=значение` без кавычек:
#   checked_at, checked_epoch   когда проверено (UTC)
#   fetch                       ok | failed — удалось ли спросить origin
#   branch                      ветка, с которой сравниваем (develop)
#   checkout_branch             ветка, которая выбрана в чекауте
#   head, upstream              короткие коммиты чекаута и origin/<branch>
#   behind_total                на сколько коммитов чекаут отстал
#   behind_build                из них меняют docker/build (кроме *.md)
#   behind_monitoring           из них меняют docker/monitoring (кроме *.md)
#   changed_by_hand             сколько отслеживаемых файлов в этих каталогах изменено на машине руками
#
# Переменные (для тестов):
#   ROBBOX_BUILD_CHECKOUT     чекаут (по умолчанию $HOME/rob_box_project)
#   ROBBOX_CHECKOUT_LAG_FILE  файл состояния (по умолчанию /tmp/robbox_build_checkout_lag.env: /tmp машины
#                             подключён во все контейнеры раннеров)
#   ROBBOX_CHECKOUT_BRANCH    ветка (по умолчанию develop)
#
# Коды возврата: 0 — файл записан; 2 — чекаута нет или это не git.
# ============================================================================

set -uo pipefail

checkout="${ROBBOX_BUILD_CHECKOUT:-$HOME/rob_box_project}"
out="${ROBBOX_CHECKOUT_LAG_FILE:-/tmp/robbox_build_checkout_lag.env}"
branch="${ROBBOX_CHECKOUT_BRANCH:-develop}"

if ! git -C "$checkout" rev-parse --git-dir > /dev/null 2>&1; then
    echo "checkout_lag: $checkout — не чекаут git" >&2
    exit 2
fi

fetch=ok
git -C "$checkout" fetch --quiet origin "$branch" > /dev/null 2>&1 || fetch=failed

count() {
    # Число коммитов HEAD..origin/<ветка>, которые меняют заданные пути (без путей — все).
    git -C "$checkout" rev-list --count "HEAD..origin/$branch" -- "$@" 2> /dev/null || echo 0
}

# Документация на работающие стеки не влияет. Коммит, который меняет в каталоге только *.md, в счёт не идёт:
# 13.12.2026 деплой предупреждал об отставании docker/monitoring на три коммита, и все три правили README.
not_docs=':(exclude,glob)**/*.md'

head_commit="$(git -C "$checkout" rev-parse --short=9 HEAD 2> /dev/null || echo unknown)"
upstream="$(git -C "$checkout" rev-parse --short=9 "origin/$branch" 2> /dev/null || echo unknown)"
checkout_branch="$(git -C "$checkout" rev-parse --abbrev-ref HEAD 2> /dev/null || echo unknown)"
changed_by_hand="$(git -C "$checkout" status --porcelain --untracked-files=no -- docker/build docker/monitoring 2> /dev/null | wc -l)"

tmp="$out.tmp.$$"
{
    echo "checked_at=$(date -u +%Y-%m-%dT%H:%M:%SZ)"
    echo "checked_epoch=$(date -u +%s)"
    echo "fetch=$fetch"
    echo "branch=$branch"
    echo "checkout_branch=$checkout_branch"
    echo "head=$head_commit"
    echo "upstream=$upstream"
    echo "behind_total=$(count)"
    echo "behind_build=$(count docker/build "$not_docs")"
    echo "behind_monitoring=$(count docker/monitoring "$not_docs")"
    echo "changed_by_hand=$((changed_by_hand))"
} > "$tmp" && mv -f "$tmp" "$out"
