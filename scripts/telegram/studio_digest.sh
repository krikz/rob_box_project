#!/bin/bash
# Дайджест недели студии: лента проекта → сюжеты → ролик → черновик Шифу с кнопками.
#
# Слово Шифу 19.12 (эпик #6310, тема поста — #6307): студия сама собирает пост, который
# отражает суть ленты; по субботам — видео-дайджест недели. Всё тяжёлое делает движок
# feed-studio (отдельный репозиторий, версия закреплена в docker/studio/feed-studio.json):
#   digest  — события GitHub за N дней → сюжеты (кухня отброшена) → раскадровка;
#             тексты пишет модель (MiniMax), проверяет код feed-studio;
#   render  — моушн-ролик MP4 (тема оформления чередуется сама);
# дальше — формат студии: studio_digest_post.py проверяет черновик тем же валидатором,
# что и публикатор, и channel_studio.py post присылает его Шифу с кнопками.
# Публикация в канал — только кнопкой «Опубликовать» (правило 06.11 в силе).
#
# Переменные (для тестов и другой раскладки):
#   STUDIO_DIGEST_CONFIG   — конфиг движка (по умолчанию docker/studio/feed-studio.json)
#   STUDIO_SECRETS         — секреты студии (по умолчанию docker/studio/.env.secrets)
#   STUDIO_RUN_DIR         — рабочий каталог студии (по умолчанию docker/studio/run)
#   STUDIO_DEVELOP_WORKTREE — worktree develop, откуда берутся медиа (лицо робота)
#   STUDIO_DIGEST_DRY_RUN=1 — собрать ролик и черновик, но Шифу не отправлять
set -euo pipefail

REPO_ROOT="${REPO_ROOT:-$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)}"
CONFIG="${STUDIO_DIGEST_CONFIG:-$REPO_ROOT/docker/studio/feed-studio.json}"
SECRETS="${STUDIO_SECRETS:-$REPO_ROOT/docker/studio/.env.secrets}"
RUN_DIR="${STUDIO_RUN_DIR:-$REPO_ROOT/docker/studio/run}"
DEVELOP="${STUDIO_DEVELOP_WORKTREE:-$(dirname "$REPO_ROOT")/rob_box_develop}"

log() { printf '[studio-digest] %s\n' "$*"; }

cfg() { python3 -c 'import json,sys; print(json.load(open(sys.argv[1], encoding="utf-8"))[sys.argv[2]])' "$CONFIG" "$1"; }

FS_REPO="$(cfg repo)"
FS_REF="$(cfg ref)"
FS_DIR="$(cfg dir)"
PROFILE="$(cfg profile)"
BRAND="$(cfg brand)"
ASSETS="$DEVELOP/$(cfg assets)"
DAYS="$(cfg days)"
WORKERS="$(cfg workers)"

# 1. Движок ровно той версии, что закреплена в репозитории (как пин ядра).
if [ ! -d "$FS_DIR/.git" ]; then
    log "клонирую движок: $FS_REPO → $FS_DIR"
    git clone -q "$FS_REPO" "$FS_DIR"
fi
git -C "$FS_DIR" fetch -q origin
git -C "$FS_DIR" checkout -q --detach "$FS_REF"
log "движок feed-studio: ${FS_REF:0:9}"

# 2. Секреты — только в окружение этого процесса, в вывод не попадают.
if [ ! -f "$SECRETS" ]; then
    log "FATAL: нет файла секретов $SECRETS"
    exit 1
fi
set -a
# shellcheck disable=SC1090
. "$SECRETS"
set +a

# 3. Окно — последние DAYS суток до текущего момента (UTC); каталог — по ISO-неделе.
UNTIL="$(date -u +%Y-%m-%dT%H:%M:%SZ)"
SINCE="$(date -u -d "-$DAYS days" +%Y-%m-%dT%H:%M:%SZ)"
OUT="$RUN_DIR/media/digest/$(date -u +%G-W%V)"
mkdir -p "$OUT"
log "окно: $SINCE … $UNTIL → $OUT"

cd "$FS_DIR"
python3 -m feedstudio.cli digest --profile "$PROFILE" --since "$SINCE" --until "$UNTIL" \
    --out "$OUT/board.json" --events "$OUT/events-$(date -u +%Y%m%dT%H%M%SZ).jsonl" --write

# 4. Музыка — треки, которые Шифу прислал студии (только его чат, docker/studio/run/media/inbox):
#    движок чередует их по неделе и сам берёт самый громкий отрезок длинной песни.
#    Треков нет — последний принятый (state.music); нет и его — ролик без звука.
MUSIC=""
if ls "$RUN_DIR/media/inbox/"*.mp3 >/dev/null 2>&1; then
    MUSIC="$RUN_DIR/media/inbox"
else
    MUSIC="$(python3 - "$RUN_DIR/../state.json" <<'PY'
import json
import sys
from pathlib import Path

try:
    path = (json.load(open(sys.argv[1], encoding="utf-8")).get("music") or {}).get("path") or ""
except (OSError, ValueError):
    path = ""
print(path if path and Path(path).is_file() else "")
PY
)"
fi
RENDER_ARGS=(render "$OUT/board.json" "$OUT/digest.mp4" --brand "$BRAND" --assets "$ASSETS" --workers "$WORKERS" --crf 22)
if [ -n "$MUSIC" ]; then
    RENDER_ARGS+=(--music "$MUSIC")
else
    log "трека нет — ролик без звука"
fi
python3 -m feedstudio.cli "${RENDER_ARGS[@]}"

# 5. Черновик студии: проверка валидатором публикатора, затем Шифу с кнопками.
python3 "$REPO_ROOT/scripts/telegram/studio_digest_post.py" "$OUT/board.json" "$OUT/digest.mp4" --out "$OUT/post.json"
if [ "${STUDIO_DIGEST_DRY_RUN:-0}" = "1" ]; then
    log "dry-run: Шифу не отправляю, черновик — $OUT/post.json"
    exit 0
fi
python3 "$REPO_ROOT/scripts/telegram/channel_studio.py" post "$OUT/post.json"
log "готово: черновик дайджеста у Шифу"
