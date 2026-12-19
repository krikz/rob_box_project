#!/bin/bash
# Медиатека сюжетов студии (крон «studio: медиатека», раз в час): новые записи в медиатеке на хосте
# (`incoming/` в `media` из docker/studio/feed-studio.json) -> клипы на проверку -> лист кадров Шифу
# с кнопками «показывать» / «нет». В сюжет клип идёт только после «показывать». Эпик #6310.
#
# Секреты — из docker/studio/.env.secrets (в git не попадает), в вывод не печатаются.
set -euo pipefail

REPO_ROOT="${REPO_ROOT:-$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)}"
SECRETS="${STUDIO_SECRETS:-$REPO_ROOT/docker/studio/.env.secrets}"

if [ ! -f "$SECRETS" ]; then
    echo "[studio-library] FATAL: нет файла секретов $SECRETS" >&2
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
exec "$STUDIO_PYTHON" scripts/telegram/studio_library.py scan
