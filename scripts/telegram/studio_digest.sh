#!/bin/bash
# Ролики студии по ленте проекта: лента → сюжеты → ролик → черновик Шифу с кнопками.
#
#   studio_digest.sh [digest]  — дайджест недели (сб): 3 сильнейших сюжета за 7 суток;
#   studio_digest.sh story     — сюжетный пост (вт/чт, обёртка studio_story.sh): один сюжет вглубь,
#                                клипы из медиатеки по теме, без повтора показанного (журнал).
#
# Слово Шифу 19.12 (эпик #6310, тема поста — #6307): студия сама собирает пост, который
# отражает суть ленты; по субботам — видео-дайджест недели, по вт/чт — сюжет. Всё тяжёлое делает
# движок feed-studio (отдельный репозиторий, версия закреплена в docker/studio/feed-studio.json):
#   digest/story — события GitHub за N дней → сюжеты (кухня отброшена) → раскадровка;
#                  тексты пишет модель (MiniMax), проверяет код feed-studio;
#   render       — моушн-ролик MP4 (тема оформления чередуется сама);
# дальше — формат студии: studio_digest_post.py проверяет черновик тем же валидатором,
# что и публикатор, и channel_studio.py post присылает его Шифу с кнопками.
# Показы берём из подтверждённых публикаций очереди; недавний черновик даёт только короткую паузу.
# Публикация в канал — только кнопкой «Опубликовать» (правило 06.11 в силе).
#
# Переменные (для тестов и другой раскладки):
#   STUDIO_DIGEST_CONFIG   — конфиг движка (по умолчанию docker/studio/feed-studio.json)
#   STUDIO_SECRETS         — секреты студии (по умолчанию docker/studio/.env.secrets)
#   STUDIO_RUN_DIR         — рабочий каталог студии (по умолчанию docker/studio/run)
#   STUDIO_DEVELOP_WORKTREE — worktree develop, откуда берутся медиа (лицо робота)
#   STUDIO_DIGEST_DRY_RUN=1 — собрать локальные файлы, но не отправлять и не менять очередь/состояние
set -euo pipefail

KIND="${1:-digest}"
case "$KIND" in
    digest | story) ;;
    *)
        echo "[studio-digest] неизвестный вид ролика: $KIND (digest | story)" >&2
        exit 2
        ;;
esac

REPO_ROOT="${REPO_ROOT:-$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)}"
CONFIG="${STUDIO_DIGEST_CONFIG:-$REPO_ROOT/docker/studio/feed-studio.json}"
SECRETS="${STUDIO_SECRETS:-$REPO_ROOT/docker/studio/.env.secrets}"
RUN_DIR="${STUDIO_RUN_DIR:-$REPO_ROOT/docker/studio/run}"
DEVELOP="${STUDIO_DEVELOP_WORKTREE:-$(dirname "$REPO_ROOT")/rob_box_develop}"

log() { printf '[studio-%s] %s\n' "$KIND" "$*"; }

# Системный Python хоста, а не интерпретатор крона Hermes (studio_env.sh).
# shellcheck source=scripts/telegram/studio_env.sh
. "$REPO_ROOT/scripts/telegram/studio_env.sh"

# Сбой слота — не тишина: Шифу ждёт черновик к слоту и должен знать, почему его нет (#6310).
# Пустая неделя (код 3 движка) — не сбой: выход 0 без сообщения. Сухой прогон никому не пишет.
OUT=""
notify_failure() {
    local code=$?
    if [ "$code" = "0" ] || [ "${STUDIO_DIGEST_DRY_RUN:-0}" = "1" ]; then
        return
    fi
    local what="сюжет"
    if [ "$KIND" = "digest" ]; then
        what="дайджест недели"
    fi
    local detail=""
    if [ -n "$OUT" ] && [ -s "$OUT/problems.txt" ]; then
        detail="$(head -c 800 "$OUT/problems.txt")"
    fi
    log "сбой (код $code): сообщаю Шифу"
    "$STUDIO_PYTHON" "$REPO_ROOT/scripts/telegram/channel_studio.py" say \
        "Студия: ${what} не собран (код ${code}).${detail:+ Текст не прошёл проверку:
${detail}}
Черновика с кнопкой не будет — Визуал разберёт." >/dev/null 2>&1 || log "сообщить Шифу не удалось"
}
trap notify_failure EXIT

cfg() { "$STUDIO_PYTHON" -c 'import json,sys; print(json.load(open(sys.argv[1], encoding="utf-8")).get(sys.argv[2], ""))' "$CONFIG" "$1"; }

FS_REPO="$(cfg repo)"
FS_REF="$(cfg ref)"
FS_DIR="$(cfg dir)"
PROFILE="$(cfg profile)"
BRAND="$(cfg brand)"
ASSETS="$DEVELOP/$(cfg assets)"
DAYS="$(cfg days)"
WORKERS="$(cfg workers)"
MEDIA_ROOT="$(cfg media)"
LEDGER_NAME="$(cfg ledger)"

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

# 3. Окно — последние DAYS суток до текущего момента (UTC); каталог — по ISO-неделе (дайджест)
#    или по дню (сюжет).
UNTIL="$(date -u +%Y-%m-%dT%H:%M:%SZ)"
SINCE="$(date -u -d "-$DAYS days" +%Y-%m-%dT%H:%M:%SZ)"
if [ "$KIND" = "digest" ]; then
    PERIOD_DIR="$RUN_DIR/media/digest/$(date -u +%G-W%V)"
else
    PERIOD_DIR="$RUN_DIR/media/story/$(date -u +%Y-%m-%d)"
fi
mkdir -p "$PERIOD_DIR"
# Повторная сборка за тот же период не меняет ролик, который уже одобрили или поставили в очередь.
OUT="$(mktemp -d "$PERIOD_DIR/run-XXXXXXXX")"
log "окно: $SINCE … $UNTIL → $OUT"

cd "$FS_DIR"
LEDGER="$OUT/${LEDGER_NAME:-feed-studio-ledger.json}"
"$STUDIO_PYTHON" "$REPO_ROOT/scripts/telegram/studio_feed_ledger.py" \
    --queue "${STUDIO_QUEUE_DIR:-$REPO_ROOT/docs/channel/queue}" \
    --state "${STUDIO_STATE:-$REPO_ROOT/docker/studio/state.json}" --profile "$PROFILE" --out "$LEDGER"
EVENTS="$OUT/events-$(date -u +%Y%m%dT%H%M%SZ).jsonl"
MEDIA_ARGS=()
if [ -n "$MEDIA_ROOT" ] && [ -d "$MEDIA_ROOT" ]; then
    MEDIA_ARGS=(--media "$MEDIA_ROOT")
else
    log "медиатеки нет ($MEDIA_ROOT) — сцены по ленте без клипов"
fi
code=0
if [ "$KIND" = "digest" ]; then
    # Дайджест: сцены сюжетов — на клипах медиатеки, где они есть; показанные клипы не повторяются (журнал).
    "$STUDIO_PYTHON" -m feedstudio.cli digest --profile "$PROFILE" --since "$SINCE" --until "$UNTIL" \
        --out "$OUT/board.json" --events "$EVENTS" --ledger "$LEDGER" "${MEDIA_ARGS[@]}" --write || code=$?
else
    # Сюжет: сильнейший с учётом журнала показанного; клипы — из медиатеки (privacy ok, звук не берётся).
    STORY_ARGS=(story --profile "$PROFILE" --since "$SINCE" --until "$UNTIL" --out "$OUT/board.json" --events "$EVENTS"
        --ledger "$LEDGER" "${MEDIA_ARGS[@]}" --write)
    "$STUDIO_PYTHON" -m feedstudio.cli "${STORY_ARGS[@]}" || code=$?
fi
if [ "$code" = "3" ]; then
    log "в окне нет данных для выпуска — слот без черновика"
    exit 0
fi
[ "$code" = "0" ] || exit "$code"

# 4. Музыка — треки, которые Шифу прислал студии (только его чат, docker/studio/run/media/inbox):
#    движок чередует их по ключу ролика (неделя или день сюжета) и сам берёт самый громкий
#    отрезок длинной песни.
#    Треков нет — последний принятый (state.music); нет и его — ролик без звука.
MUSIC=""
if ls "$RUN_DIR/media/inbox/"*.mp3 >/dev/null 2>&1; then
    MUSIC="$RUN_DIR/media/inbox"
else
    MUSIC="$("$STUDIO_PYTHON" - "$RUN_DIR/../state.json" <<'PY'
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
RENDER_ARGS=(render "$OUT/board.json" "$OUT/$KIND.mp4" --brand "$BRAND" --assets "$ASSETS" --workers "$WORKERS" --crf 22)
if [ -n "$MUSIC" ]; then
    RENDER_ARGS+=(--music "$MUSIC")
else
    log "трека нет — ролик без звука"
fi
"$STUDIO_PYTHON" -m feedstudio.cli "${RENDER_ARGS[@]}"

# 5. Черновик студии: проверка валидатором публикатора, затем Шифу с кнопками.
"$STUDIO_PYTHON" "$REPO_ROOT/scripts/telegram/studio_digest_post.py" "$OUT/board.json" "$OUT/$KIND.mp4" --out "$OUT/post.json"
if [ "${STUDIO_DIGEST_DRY_RUN:-0}" = "1" ]; then
    log "dry-run: не отправляю и не меняю состояние, черновик — $OUT/post.json"
    exit 0
fi
"$STUDIO_PYTHON" "$REPO_ROOT/scripts/telegram/channel_studio.py" post "$OUT/post.json"
log "готово: черновик у Шифу; публикация ещё не подтверждена"
