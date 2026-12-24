#!/usr/bin/env bash
# Смотритель логов раз в сутки (#4033): счётчики и кейсы из Loki — в журнал, что повторяется — в одну карточку
# GitHub (log_card.py). В Telegram не пишет. Runbook: docs/runbooks/log-watch.md.
#
# Ставится на машину, которая всегда включена и видит Loki katana: хост студии (таймер docker/studio/log-watch.timer).
# Детекторы берут таблицы ядра диалога (rob_box_dialog.knowledge), а копии ядра в монорепо с 22.12 нет (#4932, #6858):
# ядро ставится пакетом пина в свой venv, тем же скриптом, что в CI (scripts/testing/install_dialog_core.sh), и
# переставляется, когда пин в Dockerfile голоса сменился.
#
#   LOG_WATCH_DIR   каталог итогов вне репо (по умолчанию ~/log-watcher): json/<дата>.json, journal/, daily.log
#   LOG_WATCH_VENV  venv с ядром (по умолчанию $LOG_WATCH_DIR/venv)
#   LOG_WATCH_HOURS окно, ч (по умолчанию 24); кейсы берут на час больше: случай на стыке суток не потеряется,
#                   а два раза его не посчитает log_card.py (время каждого случая — одно)
#   LOG_WATCH_CARD  off — карточку не трогать (по умолчанию on; нужен gh с доступом к репозиторию)
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
OUT="${LOG_WATCH_DIR:-$HOME/log-watcher}"
VENV="${LOG_WATCH_VENV:-$OUT/venv}"
HOURS="${LOG_WATCH_HOURS:-24}"
DAY="$(date -u +%F)"
mkdir -p "$OUT/json" "$OUT/journal"

log() { printf '[log-watch] %s %s\n' "$(date -u +%FT%TZ)" "$*" | tee -a "$OUT/daily.log"; }

if [ ! -x "$VENV/bin/python3" ]; then
    log "venv: $VENV"
    python3 -m venv "$VENV"
fi
# shellcheck disable=SC1091
. "$VENV/bin/activate"

PIN="$(grep -oE "rob_box_dialog_core@[A-Za-z0-9._-]+" "$ROOT/docker/sound/voice_assistant/Dockerfile" | head -1 | cut -d@ -f2)"
HAVE="$(python3 -c 'from importlib import metadata; print(metadata.version("rob-box-dialog-core"))' 2>/dev/null || true)"
if [ -z "$PIN" ]; then
    log "пин ядра не найден в Dockerfile голоса — сводки не будет"
    exit 1
fi
if [ "v${HAVE}" != "$PIN" ] && [ "${HAVE}" != "$PIN" ]; then
    log "ядро диалога: ${HAVE:-нет} → $PIN"
    bash "$ROOT/scripts/testing/install_dialog_core.sh" >>"$OUT/daily.log" 2>&1
fi

cd "$ROOT"
code=0
python3 -X utf8 scripts/observability/log_watch.py --hours "$HOURS" --json "$OUT/json/$DAY.json" \
    >>"$OUT/daily.log" 2>&1 || code=$?
python3 -X utf8 scripts/observability/log_watch.py --cases --hours "$((HOURS + 1))" --journal-dir "$OUT/journal" \
    >>"$OUT/daily.log" 2>&1 || code=$?
if [ "${LOG_WATCH_CARD:-on}" != "off" ]; then
    python3 -X utf8 scripts/observability/log_card.py --journal-dir "$OUT/journal" --apply \
        >>"$OUT/daily.log" 2>&1 || code=$?
fi
log "готово: $OUT/json/$DAY.json, журнал $OUT/journal (код $code)"
exit "$code"
