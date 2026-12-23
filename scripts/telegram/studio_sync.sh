#!/bin/bash
# Студия обновляет свой код сама: fast-forward живого клона до origin/develop.
#
# Зачем (ADR-0172, issue #4703). У студии два источника материала разной
# свежести: факты и медиа берутся из worktree origin/develop (он обновляется
# сам), а ИСПОЛНЯЕМЫЙ КОД — из живого клона /home/builder/hermes-share/
# rob_box_project, который обновлялся ТОЛЬКО вручную. Итог: факты свежие,
# логика старая, ошибок нет — сервис активен, просто считает по старому коду.
# 13.11 сессия в 03:00 UTC отработала кодом от 11.11, хотя merge #4701 был
# в 08:58 того же дня.
#
# Что делает:
#   fetch origin develop → сравнить с HEAD → если отстал: fast-forward
#   (git merge --ff-only) → перезапуск studio-watch (только если изменился код
#   студии — пути STUDIO_CODE_PATHS, #6306).
#   Агент студии работает над просьбой, а в develop новый код студии — обновление
#   ждёт следующего прохода: перезапуск оборвал бы до 25 минут работы (#7045).
#
# Чего НЕ делает и почему:
#   * git stash — stash прячет несохранённую работу и потом требует ручного
#     stash pop: это ровно тот класс «решение есть, а код не доехал»,
#     который здесь и чинится;
#   * git reset --hard поверх несохранённого — затирает чужую работу;
#   * обновление в начале сессии студии — синхронизация отдельным таймером
#     (ADR-0172 §3): ещё одна точка обновления — ещё одно место, где можно
#     забыть перезапустить сервис.
#
# Если в клоне изменён tracked-файл — обновления НЕТ, файл не тронут,
# в журнал пишется причина и возвращается ненулевой код.
# Untracked-файлы студии (docs/channel/queue/*.md, docs/channel/infographics/
# *.json) не трогаются: если develop принёс файл с тем же путём, скрипт
# останавливается и пишет причину, а не удаляет чужое.
#
# Переменные окружения (для тестов и нестандартных раскладок):
#   STUDIO_REPO               — корень живого клона
#   STUDIO_SYNC_REMOTE        — remote (по умолчанию origin)
#   STUDIO_SYNC_BRANCH        — ветка (по умолчанию develop)
#   STUDIO_SYNC_RESTART_CMD   — команда перезапуска studio-watch
#   STUDIO_SYNC_BOTS_RESTART_CMD — команда перезапуска ботов других каналов (studio-channel-bots, #6310);
#                               по умолчанию try-restart: сервис не включён — не запускается
#   STUDIO_SYNC_STATE_DIR     — каталог состояния студии (run/)
#   STUDIO_SYNC_LOCK_FILE     — файл блокировки от параллельного запуска
set -euo pipefail

STUDIO_REPO="${STUDIO_REPO:-/home/builder/hermes-share/rob_box_project}"
SYNC_REMOTE="${STUDIO_SYNC_REMOTE:-origin}"
SYNC_BRANCH="${STUDIO_SYNC_BRANCH:-develop}"
RESTART_CMD="${STUDIO_SYNC_RESTART_CMD:-systemctl --user restart studio-watch.service}"
BOTS_RESTART_CMD="${STUDIO_SYNC_BOTS_RESTART_CMD:-systemctl --user try-restart studio-channel-bots.service}"
STATE_DIR="${STUDIO_SYNC_STATE_DIR:-$STUDIO_REPO/docker/studio/run}"
LOCK_FILE="${STUDIO_SYNC_LOCK_FILE:-/tmp/studio-sync.lock}"
STATE_FILE="$STATE_DIR/studio_sync.json"

# Что исполняет studio-watch в своём процессе. Рестарт нужен, только если
# изменились эти пути (#6306): в develop ~90 влитых PR в сутки, и рестарт на
# каждый коммит (85–133 в сутки на 15–18.12) рвал long-poll и убивал идущую
# работу кнопки — сборку ролика, текст модели. scripts/hil/video — оттуда
# studio_render.py грузит рисование кадров (pose_anim.py) в тот же процесс.
STUDIO_CODE_PATHS=(scripts/telegram scripts/studio scripts/hil/video docker/studio assets/fonts)

# Замок агента студии (studio_agent.at_work): взят, пока агент работает над просьбой Шифу (#7045). Умер процесс —
# замок снят. Время изменения файла — начало задачи: задача с правкой поста — до 50 минут, дольше AGENT_BUSY_MIN
# минут её не ждём, иначе зависшая навсегда остановила бы выкатку.
AGENT_LOCK="$STATE_DIR/agent.lock"
AGENT_BUSY_MIN=90

# --------------------------------------------------------------------------
# Самозащита: скрипт обновляет репозиторий, в котором сам лежит.
#
# git при merge переписывает изменённые файлы НА МЕСТЕ (тот же inode), а bash
# читает скрипт по мере исполнения, по смещению в файле. Если merge изменит
# studio_sync.sh, пока он работает, bash продолжит читать новый файл со
# старого смещения и выполнит мусор — синхронизация сломает саму себя.
#
# Поэтому работаем НЕ из файла в репозитории, а из приватной копии во
# временном каталоге: её merge не касается, а удаляется на выходе.
# --------------------------------------------------------------------------
if [ -z "${STUDIO_SYNC_COPY:-}" ]; then
    STUDIO_SYNC_COPY="$(mktemp "${TMPDIR:-/tmp}/studio_sync.XXXXXX.sh")"
    cp -- "${BASH_SOURCE[0]}" "$STUDIO_SYNC_COPY"
    chmod +x "$STUDIO_SYNC_COPY"
    export STUDIO_SYNC_COPY
    # exec: процесс подменяется копией, оригинал не нужен.
    exec bash "$STUDIO_SYNC_COPY" "$@"
fi
# shellcheck disable=SC2329  # вызывается через trap ... EXIT
cleanup() { rm -f -- "$STUDIO_SYNC_COPY"; }
trap cleanup EXIT

log() { printf '[studio-sync] %s\n' "$*"; }

# Путь, из которого реально работает bash. Показываем его в журнал: по нему
# видно, что исполняется приватная копия, а не файл в репозитории (который
# merge переписывает на месте).
log "работаю из копии: $STUDIO_SYNC_COPY"

# Состояние синхронизации: какой коммит запущен и на сколько клон отставал
# от origin/develop ДО и ПОСЛЕ. Пишем честно, включая причину отказа.
#
# JSON собирает python3 (json.dumps), а не heredoc: в reason попадает имя
# изменённого файла, а там могут быть кавычки и переводы строк — ручное
# подставляние в шаблон ломало бы JSON (state-файл тогда не прочитать).
# Значения передаём через окружение: так в них безопасно попадает любой текст.
write_state() {
    local result="$1" commit_before="$2" commit_after="$3"
    local behind_before="$4" behind_after="$5" restarted="$6" reason="$7"

    mkdir -p "$STATE_DIR"
    SYNC_RESULT="$result" \
    SYNC_COMMIT_BEFORE="$commit_before" \
    SYNC_COMMIT_AFTER="$commit_after" \
    SYNC_BEHIND_BEFORE="$behind_before" \
    SYNC_BEHIND_AFTER="$behind_after" \
    SYNC_RESTARTED="$restarted" \
    SYNC_REASON="$reason" \
    SYNC_UPDATED_AT="$(date -u +%Y-%m-%dT%H:%M:%SZ)" \
    python3 - "$STATE_FILE.tmp.$$" <<'PY'
import json
import os
import sys

state = {
    "updated_at": os.environ["SYNC_UPDATED_AT"],
    "result": os.environ["SYNC_RESULT"],
    "commit_before": os.environ["SYNC_COMMIT_BEFORE"],
    "commit_after": os.environ["SYNC_COMMIT_AFTER"],
    "behind_before": int(os.environ["SYNC_BEHIND_BEFORE"]),
    "behind_after": int(os.environ["SYNC_BEHIND_AFTER"]),
    "restarted": os.environ["SYNC_RESTARTED"] == "true",
    "reason": os.environ["SYNC_REASON"],
}
with open(sys.argv[1], "w", encoding="utf-8") as handle:
    json.dump(state, handle, ensure_ascii=False, indent=2)
    handle.write("\n")
PY
    mv -f "$STATE_FILE.tmp.$$" "$STATE_FILE"
}

if [ ! -d "$STUDIO_REPO/.git" ]; then
    log "FATAL: нет git-репозитория: $STUDIO_REPO"
    exit 1
fi

cd "$STUDIO_REPO"

# flock: две копии одновременно не должны мешать друг другу. Вторая честно
# говорит «уже обновляется» и выходит, не трогая клон.
mkdir -p "$(dirname "$LOCK_FILE")"
exec 9>"$LOCK_FILE"
if ! flock -n 9; then
    log "уже обновляется: другая копия синхронизации работает, пропускаю"
    exit 0
fi

COMMIT_BEFORE="$(git rev-parse HEAD)"
log "клон: $STUDIO_REPO, коммит: ${COMMIT_BEFORE:0:9}"

# fetch: обновляем refs/remotes/$REMOTE/$BRANCH. FETCH_HEAD не годится —
# он перезаписывается следующим fetch и теряет принадлежность к ветке.
if ! git fetch --quiet "$SYNC_REMOTE" "+refs/heads/$SYNC_BRANCH:refs/remotes/$SYNC_REMOTE/$SYNC_BRANCH"; then
    log "FATAL: fetch $SYNC_REMOTE/$SYNC_BRANCH не удался (сеть или remote недоступен)"
    write_state "fetch-failed" "$COMMIT_BEFORE" "$COMMIT_BEFORE" 0 0 false "fetch не удался"
    exit 1
fi

REMOTE_REF="refs/remotes/$SYNC_REMOTE/$SYNC_BRANCH"
# Проверяем, что ветка на remote вообще есть: иначе считать отставание не от чего.
if ! git rev-parse --verify --quiet "$REMOTE_REF" >/dev/null; then
    log "FATAL: нет $REMOTE_REF — ветка $SYNC_BRANCH на remote не найдена"
    write_state "no-remote-branch" "$COMMIT_BEFORE" "$COMMIT_BEFORE" 0 0 false "нет $REMOTE_REF"
    exit 1
fi

# На сколько клон отстал: число коммитов, которых нет в HEAD.
BEHIND_BEFORE="$(git rev-list --count "HEAD..$REMOTE_REF")"

if [ "$BEHIND_BEFORE" -eq 0 ]; then
    log "актуально: отставание 0, перезапуск не нужен"
    write_state "up-to-date" "$COMMIT_BEFORE" "$COMMIT_BEFORE" 0 0 false "отставание 0"
    exit 0
fi

log "отстаёт от $SYNC_REMOTE/$SYNC_BRANCH на $BEHIND_BEFORE коммит(ов)"

# Чужая работа в клоне: изменённые tracked-файлы НЕ затираем и обновление
# не делаем (ADR-0172). Untracked-файлы (материал студии) — не помеха:
# они игнорируются намеренно.
#
# --ignore-submodules=all обязателен. Рабочая копия сабмодуля после
# fast-forward остаётся на старом коммите (merge обновляет указатель, но не
# рабочее дерево сабмодуля), и status начинает показывать " M src/...".
# Без этого флага синхронизация залипала бы навсегда: каждый следующий
# запуск видел бы «изменённый файл» и отказывался обновлять клон. Сабмодули
# студии не нужны (студия живёт на scripts/telegram), поэтому их состояние —
# не повод блокировать обновление кода студии.
DIRTY="$(git status --porcelain --untracked-files=no --ignore-submodules=all)"
if [ -n "$DIRTY" ]; then
    log "изменены tracked-файлы — обновление пропущено, чужую работу не трогаю:"
    printf '%s\n' "$DIRTY" | sed 's/^/[studio-sync]   /'
    # В reason — только первая строка и не длиннее 200 символов: полный
    # вывод status в state-файл не нужен, а раздувать его незачем.
    write_state "refused-dirty" "$COMMIT_BEFORE" "$COMMIT_BEFORE" "$BEHIND_BEFORE" "$BEHIND_BEFORE" false \
        "изменены tracked-файлы: $(printf '%s' "$DIRTY" | head -n 1 | cut -c1-200)"
    exit 2
fi

# Клон ушёл с линии ветки: HEAD не предок $REMOTE_REF (локальный коммит, ручной перевод клона на другую ветку).
# Fast-forward так не пройдёт никогда, и untracked-файлы тут ни при чём. 09.12 клон вручную перевели на tip main,
# и полтора часа журнал писал «конфликт с локальным untracked-файлом» (#5322) — причину называем как есть.
# Клон не трогаем: вернуть его в линию ветки — решение человека (runbook channel-studio.md).
if ! git merge-base --is-ancestor HEAD "$REMOTE_REF"; then
    MERGE_BASE="$(git merge-base HEAD "$REMOTE_REF" 2>/dev/null || true)"
    BASE_SHORT="${MERGE_BASE:0:9}"
    log "fast-forward невозможен: клон ушёл с линии $SYNC_REMOTE/$SYNC_BRANCH — HEAD ${COMMIT_BEFORE:0:9} не её предок" \
        "(общий предок: ${BASE_SHORT:-нет}); клон не трогаю, вернуть в линию ветки — вручную"
    write_state "diverged" "$COMMIT_BEFORE" "$COMMIT_BEFORE" "$BEHIND_BEFORE" "$BEHIND_BEFORE" false \
        "клон ушёл с линии $SYNC_BRANCH: HEAD ${COMMIT_BEFORE:0:9} не предок $REMOTE_REF, общий предок ${BASE_SHORT:-нет}"
    exit 3
fi

# Агент работает над просьбой Шифу, а в develop новый код студии: ждём конца задачи. Клон не двигаем целиком, а не
# «обновили без рестарта»: следующий проход увидел бы отставание 0 и нового кода сервис не получил бы никогда.
agent_busy() {
    [ -n "$(find "$AGENT_LOCK" -mmin "-$AGENT_BUSY_MIN" 2>/dev/null)" ] && ! flock -n "$AGENT_LOCK" true
}
if [ -n "$(git diff --name-only HEAD "$REMOTE_REF" -- "${STUDIO_CODE_PATHS[@]}")" ] && agent_busy; then
    log "агент студии работает над просьбой — код студии обновлю, когда он закончит; клон не трогаю"
    write_state "agent-busy" "$COMMIT_BEFORE" "$COMMIT_BEFORE" "$BEHIND_BEFORE" "$BEHIND_BEFORE" false \
        "агент студии работает над просьбой: обновление ждёт конца задачи"
    exit 0
fi

# Fast-forward. Если develop принёс файл, который в клоне есть как
# untracked, git сам откажется сливать (untracked-файл would be overwritten)
# и НЕ удалит его — мы только честно пишем причину и имя файла.
MERGE_OUT=""
if ! MERGE_OUT="$(git merge --ff-only "$REMOTE_REF" 2>&1)"; then
    if [ -n "$MERGE_OUT" ]; then
        printf '%s\n' "$MERGE_OUT" | sed 's/^/[studio-sync] /'
    fi
    # git перечисляет мешающие файлы строками с табуляцией в начале.
    BLOCKER="$(printf '%s\n' "$MERGE_OUT" | sed -n 's/^\t//p' | head -n 1)"
    if [ -n "$BLOCKER" ]; then
        REASON="fast-forward не удался: untracked-файл $BLOCKER — $SYNC_BRANCH принёс файл с тем же путём"
    else
        REASON="fast-forward не удался: причина — в выводе git в журнале"
    fi
    log "$REASON; клон не трогаю"
    write_state "merge-conflict" "$COMMIT_BEFORE" "$COMMIT_BEFORE" "$BEHIND_BEFORE" "$BEHIND_BEFORE" false "$REASON"
    exit 3
fi
if [ -n "$MERGE_OUT" ]; then
    printf '%s\n' "$MERGE_OUT" | sed 's/^/[studio-sync] /'
fi

COMMIT_AFTER="$(git rev-parse HEAD)"
BEHIND_AFTER="$(git rev-list --count "HEAD..$REMOTE_REF")"
log "обновлено: ${COMMIT_BEFORE:0:9} → ${COMMIT_AFTER:0:9}, отставание теперь $BEHIND_AFTER"

# Перезапуск ТОЛЬКО если изменился код студии: сервис загружает модули
# Python один раз на старте, а длиннополлер студии рвать на каждый чужой
# коммит без причины нельзя — рвётся и идущая работа кнопки (#6306).
# Список файлов берём целиком и режем sed, а не head: head под pipefail
# уронил бы скрипт по SIGPIPE на длинном списке.
RESTARTED=false
STUDIO_CHANGED=""
if [ "$COMMIT_AFTER" != "$COMMIT_BEFORE" ]; then
    STUDIO_CHANGED="$(git diff --name-only "$COMMIT_BEFORE" "$COMMIT_AFTER" -- "${STUDIO_CODE_PATHS[@]}")"
fi
if [ -z "$STUDIO_CHANGED" ]; then
    log "код студии не изменился (${STUDIO_CODE_PATHS[*]}) — studio-watch не перезапускаю"
else
    log "код студии изменился — перезапускаю studio-watch:"
    printf '%s\n' "$STUDIO_CHANGED" | sed -n '1,20p' | sed 's/^/[studio-sync]   /'
    if bash -c "$RESTART_CMD" >/dev/null 2>&1; then
        RESTARTED=true
        log "studio-watch перезапущен"
    else
        log "FATAL: не удалось перезапустить studio-watch (команда: $RESTART_CMD)"
        write_state "restart-failed" "$COMMIT_BEFORE" "$COMMIT_AFTER" "$BEHIND_BEFORE" "$BEHIND_AFTER" false \
            "код обновлён, но рестарт studio-watch не удался"
        exit 4
    fi
    # Боты других каналов исполняют тот же код студии. Их сбой рестарта не роняет синхронизацию:
    # кнопки РОББОКСа уже на новом коде, а причина остаётся в журнале.
    if bash -c "$BOTS_RESTART_CMD" >/dev/null 2>&1; then
        log "боты других каналов перезапущены (если сервис studio-channel-bots включён)"
    else
        log "ВНИМАНИЕ: боты других каналов не перезапущены (команда: $BOTS_RESTART_CMD) — проверь studio-channel-bots"
    fi
fi

write_state "updated" "$COMMIT_BEFORE" "$COMMIT_AFTER" "$BEHIND_BEFORE" "$BEHIND_AFTER" "$RESTARTED" "ok"
log "готово: запущен коммит ${COMMIT_AFTER:0:9}"
exit 0
