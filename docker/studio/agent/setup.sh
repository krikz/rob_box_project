#!/bin/bash
# Агент чата студии (#6765, ADR-0177 фаза 2): образ песочницы и профиль Hermes studioagent на хосте студии.
#
#   bash docker/studio/agent/setup.sh          — собрать образ, создать/обновить профиль (ключ модели — из профиля studio)
#   bash docker/studio/agent/setup.sh enable   — то же и включить агента в studio-watch (STUDIO_AGENT=1, drop-in)
#   bash docker/studio/agent/setup.sh disable  — выключить агента: разговор снова идёт старым ответчиком
#
# Профиль studioagent: терминал только в контейнере robbox-studio-agent:dev без сети; в .env — только ключ модели.
# Токены ботов и .env.secrets студии в профиль и в контейнер не попадают. Включение — STUDIO_AGENT=1 у studio-watch.
set -euo pipefail

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../../.." && pwd)"
HERMES="${HERMES:-$HOME/.local/bin/hermes}"
PROFILE_DIR="$HOME/.hermes/profiles/studioagent"
SOURCE_ENV="$HOME/.hermes/profiles/studio/.env"
IMAGE="robbox-studio-agent:dev"
DROPIN="$HOME/.config/systemd/user/studio-watch.service.d/agent.conf"
ACTION="${1:-}"

log() { printf '[studio-agent-setup] %s\n' "$*"; }

if [ "$ACTION" = "disable" ]; then
    rm -f "$DROPIN"
    systemctl --user daemon-reload
    systemctl --user restart studio-watch.service
    log "агент выключен: studio-watch без STUDIO_AGENT"
    exit 0
fi

log "образ $IMAGE"
# контекст сборки — только Dockerfile и шрифт: весь репозиторий в docker build не отправляется
CONTEXT="$(mktemp -d)"
trap 'rm -rf "$CONTEXT"' EXIT
cp "$REPO_ROOT/docker/studio/agent/Dockerfile" "$REPO_ROOT/assets/fonts/PTSans-Bold.ttf" "$CONTEXT/"
docker build -q -t "$IMAGE" "$CONTEXT" >/dev/null

if [ ! -d "$PROFILE_DIR" ]; then
    log "профиль studioagent"
    "$HERMES" profile create studioagent --no-alias --no-credentials --no-skills \
        --description "Агент чата студии канала (#6765): терминал только в песочнице, без токенов" >/dev/null
fi
mkdir -p "$HOME/studio-agent/jobs"
HOME_ESCAPED="$(printf '%s' "$HOME" | sed 's/[\/&]/\\&/g')"
sed "s/\${HOME}/$HOME_ESCAPED/g" "$REPO_ROOT/docker/studio/agent/config.yaml.in" > "$PROFILE_DIR/config.yaml"
chmod 600 "$PROFILE_DIR/config.yaml"

# В .env профиля — только ключ модели. Значение не печатается.
if ! grep -q '^MINIMAX_API_KEY=' "$PROFILE_DIR/.env" 2>/dev/null; then
    grep -E '^(export )?MINIMAX_API_KEY=' "$SOURCE_ENV" | tail -1 | sed 's/^export //' >> "$PROFILE_DIR/.env"
fi
chmod 600 "$PROFILE_DIR/.env"
extra="$(sed -n 's/^\(export \)\{0,1\}\([A-Z0-9_]*\)=.*/\2/p' "$PROFILE_DIR/.env" | grep -v '^MINIMAX_API_KEY$' || true)"
if [ -n "$extra" ]; then
    log "ВНИМАНИЕ: в .env профиля лишние переменные: $extra"
    exit 1
fi
if [ "$ACTION" = "enable" ]; then
    mkdir -p "$(dirname "$DROPIN")"
    printf '[Service]\nEnvironment=STUDIO_AGENT=1\n' > "$DROPIN"
    systemctl --user daemon-reload
    systemctl --user restart studio-watch.service
    log "агент включён в studio-watch ($DROPIN)"
fi
log "готово: профиль studioagent, образ $IMAGE, задачи — $HOME/studio-agent/jobs"
