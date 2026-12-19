#!/usr/bin/env bash
# Прогон юнит-тестов src/rob_box_music/test/ - один и тот же скрипт в CI (G-Run Tests.yml, задание
# «Unit Tests (rob_box_music)») и локально.
#
# Зачем отдельное задание. rob_box_music - чистый Python: пакет импортирует только себя и стандартную
# библиотеку, colcon build ему не нужен. До 13.12.2026 его тесты шли внутри задания «Unit Tests (ROS2
# Humble)»: 107 с из 253 с шага тестов, и то задание было самым долгим в PR (373 с). Теперь пакет идёт
# рядом, своим заданием (#5628).
#
# Соседи. Одному файлу тестов (test_theme.py) нужна библиотека мелодий из rob_box_mcp_tools: каталог
# пакета он добавляет в sys.path сам, а библиотека импортирует rob_box_core.
#
# Ядро (#4932 шаг 1). rob_box_music и rob_box_core - пакеты ядра диалога: код берётся из пакета по пину
# Dockerfile голоса (scripts/testing/install_dialog_core.sh, в CI - шаг задания), тесты - отсюда. Копию
# src/rob_box_music и src/rob_box_core на пути не кладём: pytest запускается из корня репозитория, а не из
# каталога пакета (`python3 -m pytest` добавляет текущий каталог в sys.path, и копия перекрыла бы пакет пина).
#
# Как гоняем:
#   * из каталога пакета в checkout'е, без копии в test_ws: тесты ходят вверх до src/ и до корня
#     репозитория (test_theme.py, test_sample_pack_catalogs.py, gen_hook_golden.py);
#   * одним pytest с xdist, MUSIC_XDIST_N процессов (по умолчанию 4 - столько vCPU у раннера);
#     addopts берутся из pytest.ini пакета, как и раньше;
#   * код 5 (ни одного теста не собрано) - провал: пустой прогон не должен выглядеть зелёным.
#
# Использование:
#   [MUSIC_XDIST_N=4] [MUSIC_TIMEOUT=240] scripts/testing/run_music_unit_tests.sh [каталог-для-junitxml]
#   MUSIC_XDIST_N=0 - без xdist, одним процессом (около 5 минут на 4 ядрах).
#   MUSIC_PKG_DIR   - другой каталог пакета; нужен только тестам самого скрипта.
#
# Нужно: python3 с pytest (>=8); для MUSIC_XDIST_N больше нуля - pytest-xdist.

set -uo pipefail

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
PKG_DIR="${MUSIC_PKG_DIR:-$REPO_ROOT/src/rob_box_music}"
JUNIT_DIR="${1:-}"
WORKERS="${MUSIC_XDIST_N:-4}"
TIMEOUT="${MUSIC_TIMEOUT:-240}"

if [ ! -d "$PKG_DIR/test" ]; then
  echo "❌ rob_box_music: нет каталога $PKG_DIR/test"
  exit 1
fi

extra_args=()
if [ -n "$JUNIT_DIR" ]; then
  mkdir -p "$JUNIT_DIR"
  extra_args+=(--junitxml "$(cd "$JUNIT_DIR" && pwd)/pytest.xml")
fi
if [ "$WORKERS" != "0" ]; then
  extra_args+=(-n "$WORKERS")
fi

echo "=== pytest: rob_box_music (timeout ${TIMEOUT}s) ==="
rc=0
# Настоящий прогон пакета (MUSIC_PKG_DIR не задан) без ядра в окружении - громкий провал, а не тесты на чём попало.
if [ -z "${MUSIC_PKG_DIR:-}" ] && ! ( cd / && python3 -c "import rob_box_music, rob_box_core" ) 2>/dev/null; then
  echo "❌ rob_box_music: ядра диалога нет в окружении - поставьте его по пину: scripts/testing/install_dialog_core.sh"
  exit 1
fi
ini_args=()
if [ -f "$PKG_DIR/pytest.ini" ]; then
  ini_args=(-c "$PKG_DIR/pytest.ini")
fi
# -p no:* - плагины pytest из apt-пакетов ROS, собранные под pytest 6, роняют pytest 9. Без ROS-окружения
# их нет, и ключи ничего не делают.
( cd "$REPO_ROOT" && timeout "$TIMEOUT" python3 -m pytest \
    "${ini_args[@]}" --rootdir "$PKG_DIR" \
    -p no:launch_testing -p no:launch_ros \
    -p no:ament_flake8 -p no:ament_pep257 \
    -p no:ament_copyright -p no:ament_xmllint \
    -p no:ament_lint -p no:colcon_core \
    -p no:cacheprovider \
    --tb=short --no-header -q --durations=15 \
    "${extra_args[@]}" \
    "$PKG_DIR/test" ) || rc=$?

case "$rc" in
  0) echo "✅ rob_box_music passed" ;;
  5) echo "❌ rob_box_music: ни одного теста не собрано (exit 5)"; exit 1 ;;
  124) echo "❌ rob_box_music: timeout ${TIMEOUT}s"; exit 1 ;;
  *) echo "❌ rob_box_music FAILED (exit $rc)"; exit 1 ;;
esac
