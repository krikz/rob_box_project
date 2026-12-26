#!/bin/bash
# Публикация поста в канал @robbox_project по слоту (вторник, четверг, суббота, 11:00 GMT+1).
#
# Cron (no-agent): правило 48 ч и время слота проверяет channel_post.py, модель тут не участвует.
# Публикует только approved-пост, у которого наступил not_before.
#
# Секреты — из docker/studio/.env.secrets (в git не попадает).
set -euo pipefail

# Системный Python хоста, а не интерпретатор крона Hermes (studio_env.sh): на нём работают studio-watch
# и тесты, и только у него есть numpy (подложка карты в роликах прогонов).
# shellcheck source=scripts/telegram/studio_env.sh
. "$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/studio_env.sh"

STUDIO_REPO="${STUDIO_REPO:-/home/builder/hermes-share/rob_box_project}"
SECRETS="$STUDIO_REPO/docker/studio/.env.secrets"

if [ ! -f "$SECRETS" ]; then
    echo "[studio-publish] FATAL: нет файла секретов: $SECRETS" >&2
    exit 1
fi

set +e
# set -a: переменные из файла секретов должны попасть в ОКРУЖЕНИЕ дочерних процессов.
# Без него python3 внутри скрипта не видит TG_STUDIO_BOT_TOKEN — ровно так и падал опрос.
set -a
# shellcheck disable=SC1090
. "$SECRETS"
set +a
set -e

if [ -z "${TG_STUDIO_BOT_TOKEN:-}" ]; then
    echo "[studio-publish] FATAL: TG_STUDIO_BOT_TOKEN пуст в $SECRETS" >&2
    exit 1
fi

cd "$STUDIO_REPO"

# Публикация идёт в канал — два процесса одновременно опубликуют два поста.
#
# Замок ждём, а не бросаем сразу: его же на доли секунды берёт перестановка очереди (studio_queue.py), а крон
# публикации приходит один раз за слот — совпади они, слот пропал бы. Второй запуск публикации, дождавшись первого,
# лишнего не выпустит: channel_post.py видит свежую отметку posted и держит паузу 48 ч.
LOCK="${STUDIO_PUBLISH_LOCK:-/tmp/studio-publish.lock}"
exec 9>"$LOCK"
if ! flock -w 60 9; then
    echo "[studio-publish] публикация уже идёт, пропускаю"
    exit 0
fi

PUBLISH_RC=0
# set -e убьёт скрипт на ненулевом коде до записи в PUBLISH_RC — ловим явно.
"$STUDIO_PYTHON" scripts/telegram/channel_post.py --transport direct || PUBLISH_RC=$?

# Код возврата скрипта — это код публикации, и только он (его видит крон). Блок ниже — отчёт об очереди,
# на код возврата он не влияет.
#
# Разбор 27.11 (#5251): здесь стоял коммит очереди, и перед ним проверка
#   git diff --cached --name-only | grep -v "^docs/channel/queue/" | wc -l
# На чистом индексе grep -v получает пустой ввод и возвращает 1; с `set -o pipefail` и `set -e` скрипт
# умирал с кодом 1 уже ПОСЛЕ публикации. Крон шесть раз подряд показал failed, хотя публикатор отработал
# верно (17.11 пост вышел в канал, а статус — failed).
#
# Коммита здесь больше нет — намеренно. Клон студии обновляется только fast-forward до origin/develop
# (studio_sync.sh, ADR-0172). Локальный коммит уводит клон в сторону от develop, и следующий же
# fast-forward не проходит («Not possible to fast-forward», код 3): студия перестаёт получать свой код.
# До сих пор коммит не случился ни разу (сначала мешало условие «дерево чистое кроме очереди», потом
# падение на grep) — только поэтому синхронизация жива. Сторож: test_telegram_studio_sync.py.
#
# Отметка posted не теряется: публикатор уже записал её в файл очереди (status, message_id, posted_at).
# Посты студии (900-…) в клоне не отслеживаются git, fast-forward их не трогает.
#
# Опасен другой случай — публикатор пометил posted файл, который пришёл из develop (tracked): пока он
# изменён, studio-sync отказывается обновлять клон (refused-dirty). Об этом говорим прямо.
if [ "$PUBLISH_RC" = "0" ]; then
    if CHANGED=$(git -C "$STUDIO_REPO" status --porcelain --untracked-files=no -- docs/channel/queue 2>&1); then
        if [ -n "$CHANGED" ]; then
            echo "[studio-publish] ВНИМАНИЕ: отметка posted записана в файл очереди, который пришёл из develop:"
            printf '%s\n' "$CHANGED" | sed 's/^/[studio-publish]   /'
            echo "[studio-publish] Пока файл изменён, studio-sync не обновляет код студии (refused-dirty)."
            echo "[studio-publish] Нужен координатор: перенести отметку в develop — порядок в"
            echo "[studio-publish] docs/runbooks/channel-studio.md, раздел «Отметка posted и синхронизация клона»."
        fi
    else
        echo "[studio-publish] состояние очереди в git не прочитал: $CHANGED"
    fi
fi

exit $PUBLISH_RC
