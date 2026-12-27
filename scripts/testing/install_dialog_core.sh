#!/usr/bin/env bash
# Ставит ядро диалога (krikz/rob_box_dialog_core) по тегу из Dockerfile голоса в тот python3, которым идут тесты,
# - как образ voice-assistant (`pip3 install "rob-box-dialog-core @ git+…@vX"`, шаг 10.5 Dockerfile).
#
# #4932, шаг 1 (слово владельца 15.12.2026: копию ядра из монорепо убрать, тесты - на пакете ядра): тесты
# пакетов робота берут ядро пакетом пина, а не копией src/rob_box_{core,llm,harness,dialog,dialog_host,music}.
# В CI задания G-Run Tests зовут скрипт в контейнере rob-box-ci:humble (root, системный pip - как в образе).
# Локально - в своём venv: `python3 -m venv .venv && . .venv/bin/activate && scripts/testing/install_dialog_core.sh`.
#
# Версия пина уже стоит (venv смотрителя логов, раннер e2e) - ставить нечего, остаётся проверка в конце: ядро
# импортируется не из src/ этого чекаута - иначе тесты молча шли бы на копии.
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
DOCKERFILE="$ROOT/docker/sound/voice_assistant/Dockerfile"
PIN="$(grep -oE "rob_box_dialog_core@[A-Za-z0-9._-]+" "$DOCKERFILE" | head -1 | cut -d@ -f2)"
if [ -z "$PIN" ]; then
  echo "❌ пин rob_box_dialog_core@ не найден в $DOCKERFILE" >&2
  exit 1
fi

# Клон ядра с GitHub иногда виснет: 19.12.2026 01:40Z шаг стоял 14 мин до таймаута задания (15 мин), вершина develop
# покраснела и задержала выкатку (прогон 50426636442, после перезапуска — 5 с). Обычно шаг идёт 5–6 с. Поэтому:
# у каждой попытки свой срок, git обрывает клон, если данные почти не идут, и попытка повторяется.
#   DIALOG_CORE_PIP_ATTEMPTS  попыток (по умолчанию 3)
#   DIALOG_CORE_PIP_TIMEOUT   срок одной попытки, с (по умолчанию 180; код 124 — срок вышел)
#   DIALOG_CORE_PIP_BACKOFF   пауза перед повтором, с, умножается на номер попытки (по умолчанию 10)
PIP_ATTEMPTS="${DIALOG_CORE_PIP_ATTEMPTS:-3}"
PIP_TIMEOUT="${DIALOG_CORE_PIP_TIMEOUT:-180}"
PIP_BACKOFF="${DIALOG_CORE_PIP_BACKOFF:-10}"
export GIT_HTTP_LOW_SPEED_LIMIT="${GIT_HTTP_LOW_SPEED_LIMIT:-1000}"
export GIT_HTTP_LOW_SPEED_TIME="${GIT_HTTP_LOW_SPEED_TIME:-30}"

HAVE="$(python3 -c 'from importlib import metadata; print(metadata.version("rob-box-dialog-core"))' 2>/dev/null || true)"
attempt=1
while [ "v$HAVE" != "$PIN" ]; do
  rc=0
  timeout --kill-after=10 "$PIP_TIMEOUT" \
    python3 -m pip install --no-cache-dir --retries 3 --timeout 30 \
    "rob-box-dialog-core @ git+https://github.com/krikz/rob_box_dialog_core@${PIN}" || rc=$?
  if [ "$rc" -eq 0 ]; then
    break
  fi
  if [ "$attempt" -ge "$PIP_ATTEMPTS" ]; then
    echo "❌ ядро диалога ${PIN} не встало за ${PIP_ATTEMPTS} попыток (код ${rc}; 124 — срок попытки ${PIP_TIMEOUT} с вышел)" >&2
    exit "$rc"
  fi
  echo "⚠️  попытка ${attempt} из ${PIP_ATTEMPTS}: pip install вернул ${rc} (124 — срок ${PIP_TIMEOUT} с вышел), повтор через $((attempt * PIP_BACKOFF)) с" >&2
  sleep "$((attempt * PIP_BACKOFF))"
  attempt=$((attempt + 1))
done
( cd / && python3 - "$ROOT" "$PIN" <<'EOF'
import sys
from importlib import metadata

import rob_box_core
import rob_box_dialog
import rob_box_dialog_host

root, pin = sys.argv[1], sys.argv[2]
for module in (rob_box_core, rob_box_dialog, rob_box_dialog_host):
    if module.__file__.startswith(root):
        sys.exit(f"❌ {module.__name__} импортируется из чекаута ({module.__file__}), а не из пакета пина")
    print(module.__name__, "->", module.__file__)
version = metadata.version("rob-box-dialog-core")
if f"v{version}" != pin:
    sys.exit(f"❌ стоит rob-box-dialog-core {version}, а пин Dockerfile - {pin}")
print(f"✅ ядро диалога {pin} из пакета")
EOF
)
