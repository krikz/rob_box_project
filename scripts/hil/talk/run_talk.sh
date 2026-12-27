#!/usr/bin/env bash
# Разговор в пути на стенде HIL: фразы роботу, вердикт — по журналу голоса и по позе модели в Gazebo. Сцены — talk_stand.py.
#
#   scripts/hil/talk/run_talk.sh [--scene <имя>]… [--repeat N] [--out <каталог>]     --list — какие сцены есть
#
# Стенд уже поднят (scripts/hil/hil.sh on): мир этажа, карта «этаж полный», зрение и глубина (docs/runbooks/hil-vision.md §2) — без
# них сцене «чтение» читать нечего. Робот отвечает вслух: с 08:00 до 22:00 МСК. Сначала — замок HIL и изоляция (lib/isolation.sh).
# Выход: 0 — отказов нет; 1 — есть FAIL; 2 — отказ до команд (изоляция) или стенд не отвечает.
set -uo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "$HERE/../../.." && pwd)"
# Python под Windows путь MSYS («/d/…») не откроет.
pypath() { if command -v cygpath >/dev/null 2>&1; then cygpath -m "$1"; else printf '%s' "$1"; fi; }
if [ -n "${HIL_CONF:-}" ]; then
    # shellcheck source=/dev/null
    . "$HIL_CONF"
fi
# shellcheck disable=SC1091
. "$REPO_ROOT/scripts/hil/hil.conf"

: "${HIL_TALK_OUT:=$PWD/hil_talk_$(date -u +%Y%m%dT%H%M%SZ)}"
: "${HIL_TALK_CAN_SECS:=2}"
: "${PYTHON:=python3}"

fail() { printf 'hil-talk: %s\n' "$*" >&2; exit 2; }
log() { printf '[hil-talk %s] %s\n' "$(date -u +%H:%M:%SZ)" "$*"; }
# shellcheck disable=SC1091
. "$REPO_ROOT/scripts/hil/lib/isolation.sh"

case " $* " in
    *" --list "*) ;;
    *) stand_locked; stand_isolation "$HIL_TALK_CAN_SECS" ;;
esac
export HIL_SOUND_HOST HIL_SANDBOX_HOST HIL_SIM_PREFIX PYTHONUTF8=1
"$PYTHON" "$(pypath "$HERE/talk_stand.py")" --out "$(pypath "$HIL_TALK_OUT")" "$@"
