#!/bin/bash
# nav2_plugin_fresh.sh — nav2 в чистом симе стартует, только если плагин дерева поведения в образе собран из
# исходников этого чекаута (#5484). Зовёт боевой docker/main/scripts/nav2/start_nav2_direct.sh, когда задана
# NAV2_BT_PLUGIN_CHECK (её ставит docker/sim/compose.yaml). Код 0 — свежий, 78 — нет.
#
# Дерево (docker/main/config/nav2/*.xml) приходит из чекаута томом, плагин
# librob_box_would_spin_on_stall_bt_node.so — из образа сима. Образ старше дерева: bt_navigator не загружает дерево
# с узлом, которого в плагине нет, и не активируется — без строки о причине. 11.12.2026 так встал чистый сим с
# образом от 25.11: в плагине не было узла TurnSpin (#4475), пришлось собирать свой образ, чтобы это понять.
#
# Образ хранит sha256 исходников плагина (docker/sim/Dockerfile → /opt/rob_box/nav2_bt_plugin.sha256). Здесь те же
# файлы чекаута сверяются с отметкой. Расходятся или отметки нет — nav2 не стартует, в журнале причина и команда
# пересборки. На роботе и в ступени B стенда (compose.prod-nav2.yaml) nav2 идёт из образа робота: плагин собран
# его же сборкой, переменная пуста, проверка не зовётся.
#
#   SIM_STALE_NAV2_PLUGIN=allow   стартовать с несвежим плагином (предупреждение остаётся в журнале)
#   NAV2_PLUGIN_MARKER, NAV2_PLUGIN_SOURCES — пути отметки и исходников (умолчания ниже; меняют тесты)
set -uo pipefail

marker="${NAV2_PLUGIN_MARKER:-/opt/rob_box/nav2_bt_plugin.sha256}"
sources="${NAV2_PLUGIN_SOURCES:-/checkout_nav2}"
rebuild="docker build -f docker/sim/Dockerfile -t <тег образа сима> .   (из корня чекаута; docs/runbooks/hil-turns.md)"

stale() {
    echo "❌ nav2 в симе: $1" >&2
    echo "   Дерево поведения берётся из чекаута, плагин дерева — из образа. Пересобери образ сима:" >&2
    echo "   $rebuild" >&2
    if [ "${SIM_STALE_NAV2_PLUGIN:-}" = allow ]; then
        echo "⚠️  SIM_STALE_NAV2_PLUGIN=allow: стартую с несвежим плагином — дерево может не загрузиться" >&2
        return 0
    fi
    exit 78
}

if [ ! -d "$sources" ]; then
    stale "исходников плагина дерева в контейнере нет ($sources) — сверить образ с чекаутом нечем"
elif [ ! -s "$marker" ]; then
    stale "в образе нет отметки исходников плагина дерева ($marker) — образ собран до #5484, его возраст неизвестен"
else
    # sha256sum --check сверяет ровно те файлы, что названы в отметке: список живёт в одном месте — в Dockerfile.
    report=$(cd "$sources" && LC_ALL=C sha256sum --check --quiet "$marker" 2>&1)
    code=$?
    if [ "$code" -ne 0 ]; then
        changed=$(printf '%s\n' "$report" | grep ': FAILED' | cut -d: -f1 | sort -u | tr '\n' ' ')
        stale "плагин дерева в образе собран из других исходников, чем в чекауте: ${changed:-$report}"
    fi
fi
exit 0
