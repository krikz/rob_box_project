#!/bin/bash
# Выпуск студии для другого канала (#6380): ролик из его медиатеки -> черновик Шифу с кнопками.
#
#   studio_reel.sh <канал> [--dry-run] [--replace] [--key КЛЮЧ] [--pick клипы] [--title заголовок]
#
# Канал — запись в docker/studio/channels.json. Ролик собирает движок feed-studio закреплённой версии
# (docker/studio/feed-studio.json); в канал выпуск уходит только кнопкой «Опубликовать в <канал>».
# Нет материала — слот без черновика, код 0. Секреты — из docker/studio/.env.secrets, в вывод не печатаются.
set -euo pipefail

REPO_ROOT="${REPO_ROOT:-$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)}"
SECRETS="${STUDIO_SECRETS:-$REPO_ROOT/docker/studio/.env.secrets}"

if [ "$#" -lt 1 ]; then
    echo "[studio-issue] укажи канал: studio_reel.sh <канал> [--dry-run]" >&2
    exit 2
fi
if [ ! -f "$SECRETS" ]; then
    echo "[studio-issue] FATAL: нет файла секретов $SECRETS" >&2
    exit 1
fi
set -a
# shellcheck disable=SC1090
. "$SECRETS"
set +a

cd "$REPO_ROOT"
# Системный Python хоста, а не интерпретатор крона Hermes (studio_env.sh).
# shellcheck source=scripts/telegram/studio_env.sh
. scripts/telegram/studio_env.sh
exec "$STUDIO_PYTHON" scripts/telegram/studio_channel_issue.py run "$@"
