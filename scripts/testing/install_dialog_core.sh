#!/usr/bin/env bash
# Ставит ядро диалога (krikz/rob_box_dialog_core) по тегу из Dockerfile голоса в тот python3, которым идут тесты,
# - как образ voice-assistant (`pip3 install "rob-box-dialog-core @ git+…@vX"`, шаг 10.5 Dockerfile).
#
# #4932, шаг 1 (слово владельца 15.12.2026: копию ядра из монорепо убрать, тесты - на пакете ядра): тесты
# пакетов робота берут ядро пакетом пина, а не копией src/rob_box_{core,llm,harness,dialog,dialog_host,music}.
# В CI задания G-Run Tests зовут скрипт в контейнере rob-box-ci:humble (root, системный pip - как в образе).
# Локально - в своём venv: `python3 -m venv .venv && . .venv/bin/activate && scripts/testing/install_dialog_core.sh`.
#
# Проверка в конце: ядро импортируется не из src/ этого чекаута - иначе тесты молча шли бы на копии.
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
DOCKERFILE="$ROOT/docker/sound/voice_assistant/Dockerfile"
PIN="$(grep -oE "rob_box_dialog_core@[A-Za-z0-9._-]+" "$DOCKERFILE" | head -1 | cut -d@ -f2)"
if [ -z "$PIN" ]; then
  echo "❌ пин rob_box_dialog_core@ не найден в $DOCKERFILE" >&2
  exit 1
fi

python3 -m pip install --no-cache-dir "rob-box-dialog-core @ git+https://github.com/krikz/rob_box_dialog_core@${PIN}"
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
