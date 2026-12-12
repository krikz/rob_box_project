#!/usr/bin/env bash
# Чекаут платы закреплён на коммит запуска деплоя (#5459).
#
# До этого скрипта шаг «Update Code» делал на плате `git reset --hard origin/<ветка>`: каждая плата брала голову
# ветки в момент своего шага. Деплой 48776641119 (11.12.2026): за две минуты в develop влили три PR. Vision Pi
# получила f21ec34be, Sound Pi и Main Pi — 091f3b0b4, а запуск был создан на d42dc4f6d. Все три попытки шага
# могли не пройти — и деплой шёл дальше на прежнем чекауте, молча.
#
#   pin_checkout.sh fetch <sha> <команда до платы>...
#       Коммит запуска есть в репозитории платы. Шаг идёт для трёх плат ДО первого изменения на роботе:
#       плата без коммита останавливает деплой, пока ни один контейнер не тронут.
#   pin_checkout.sh checkout <ветка> <sha> <команда до платы>...
#       Чекаут платы = коммит запуска: `git checkout -f <ветка>`, `git reset --hard <sha>`, сверка HEAD,
#       затем сабмодули. Сеть нужна только сабмодулям: коммит уже на плате после fetch.
#
#   пример: pin_checkout.sh checkout develop "$GITHUB_SHA" sshpass -p open ssh $SSH_OPTS ros2@10.1.1.21
#
# Последним аргументом команде до платы добавляется команда на стороне платы.
#
# Выход: 0 — готово; 1 — плата не на коммите запуска, причина в выводе; 2 — скрипт вызван неверно.
# Сабмодули (#4579): не обновились за все попытки — предупреждение, не отказ. Их сверяет отдельный шаг деплоя.
#
# PIN_REPO, PIN_ATTEMPTS, PIN_RETRY_WAIT_S переопределяются только для проверки вне робота.
set -uo pipefail

REPO="${PIN_REPO:-\$HOME/rob_box_project}"
ATTEMPTS="${PIN_ATTEMPTS:-3}"
RETRY_WAIT_S="${PIN_RETRY_WAIT_S:-5}"

usage() {
    echo "pin_checkout.sh: $1" >&2
    echo "  pin_checkout.sh fetch <sha> <команда до платы>..." >&2
    echo "  pin_checkout.sh checkout <ветка> <sha> <команда до платы>..." >&2
    exit 2
}

mode="${1:-}"
[ "$#" -gt 0 ] && shift
branch=""
case "$mode" in
    fetch)
        [ "$#" -ge 2 ] || usage "fetch: нужны sha и команда до платы"
        sha="$1"
        shift
        ;;
    checkout)
        [ "$#" -ge 3 ] || usage "checkout: нужны ветка, sha и команда до платы"
        branch="$1"
        sha="$2"
        shift 2
        ;;
    *) usage "первый аргумент — fetch или checkout" ;;
esac
# Оба значения уходят в команду оболочки на плате: только полный sha и только символы имени ветки.
[[ "$sha" =~ ^[0-9a-f]{40}$ ]] || usage "'$sha' — нужен полный sha коммита запуска (40 знаков)"
if [ "$mode" = checkout ]; then
    [[ "$branch" =~ ^[A-Za-z0-9][A-Za-z0-9._/-]*$ ]] || usage "'$branch' — нужно имя ветки"
fi
short="${sha:0:9}"

# on_board <команда на плате>: печатает её вывод; код возврата — код команды до платы.
on_board() {
    "${board[@]}" "$1" 2>&1
}
board=("$@")

# attempt_until <метка успеха> <команда на плате>: до ATTEMPTS попыток; вывод последней — в LAST_OUTPUT.
LAST_OUTPUT=""
attempt_until() {
    local marker="$1" command="$2" attempt
    for attempt in $(seq 1 "$ATTEMPTS"); do
        LAST_OUTPUT="$(on_board "$command")"
        if grep -qx "$marker" <<<"$LAST_OUTPUT"; then
            return 0
        fi
        if [ "$attempt" -lt "$ATTEMPTS" ]; then
            echo "⚠️  попытка $attempt из $ATTEMPTS не прошла, повтор через $RETRY_WAIT_S с"
            sleep "$RETRY_WAIT_S"
        fi
    done
    return 1
}

if [ "$mode" = fetch ]; then
    # `git fetch origin` приносит коммит, если он достижим из веток. Ветку могли переписать после запуска:
    # тогда коммит запрашивается по sha.
    command="cd $REPO && git fetch origin && { git cat-file -e $sha^{commit} 2>/dev/null || git fetch origin $sha; }"
    command+=" && git cat-file -e $sha^{commit} && echo PIN_COMMIT_PRESENT"
    if attempt_until PIN_COMMIT_PRESENT "$command"; then
        echo "✅ коммит запуска $short есть на плате"
        exit 0
    fi
    echo "$LAST_OUTPUT"
    echo "::error title=Deploy pin (#5459)::На плате нет коммита запуска $sha: git fetch не прошёл за $ATTEMPTS попытки. Деплой остановлен до изменений на роботе"
    exit 1
fi

# checkout -f и reset --hard: это робот, а не рабочая станция, правки руками в чекауте не сохраняются.
command="cd $REPO && git checkout -f $branch && git reset --hard $sha"
command+=" && test \"\$(git rev-parse HEAD)\" = $sha && echo PIN_HEAD_OK"
if ! attempt_until PIN_HEAD_OK "$command"; then
    echo "$LAST_OUTPUT"
    echo "::error title=Deploy pin (#5459)::Чекаут платы не на коммите запуска $sha (ветка $branch). Деплой остановлен: контейнеры этой платы не тронуты"
    exit 1
fi
grep -v -x PIN_HEAD_OK <<<"$LAST_OUTPUT"
echo "✅ чекаут платы на коммите запуска $short (ветка $branch)"

# #4579: reset --hard сабмодули не двигает.
command="cd $REPO && git submodule sync --recursive && git submodule update --init --recursive && echo PIN_SUBMODULES_OK"
if attempt_until PIN_SUBMODULES_OK "$command"; then
    grep -v -x PIN_SUBMODULES_OK <<<"$LAST_OUTPUT"
    exit 0
fi
echo "$LAST_OUTPUT"
echo "::warning title=Deploy pin (#5459)::Сабмодули платы не обновились за $ATTEMPTS попытки (#4579). Чекаут на коммите запуска $short"
exit 0
