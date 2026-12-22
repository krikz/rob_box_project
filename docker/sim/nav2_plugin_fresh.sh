#!/bin/bash
# nav2_plugin_fresh.sh — nav2 в чистом симе стартует, только если образ собран из Nav2 этого чекаута: плагин дерева
# поведения — из его исходников (#5484), сам Nav2 — с его патчами (#4560). Зовёт боевой
# docker/main/scripts/nav2/start_nav2_direct.sh, когда задана NAV2_BT_PLUGIN_CHECK (её ставит
# docker/sim/compose.yaml). Код 0 — свежий, 78 — нет.
#
# Дерево (docker/main/config/nav2/*.xml) приходит из чекаута томом, плагин
# librob_box_would_spin_on_stall_bt_node.so — из образа сима. Образ старше дерева: bt_navigator не загружает дерево
# с узлом, которого в плагине нет, и не активируется — без строки о причине. 11.12.2026 так встал чистый сим с
# образом от 25.11: в плагине не было узла TurnSpin (#4475), пришлось собирать свой образ, чтобы это понять.
# Патчи Nav2 робота (docker/main/nav2/*.patch) — тоже из образа: с другими сим поедет, но не так, как робот, и
# прогон ничего о роботе не скажет.
#
# Образ хранит две отметки (docker/sim/Dockerfile): sha256 исходников плагина — /opt/rob_box/nav2_bt_plugin.sha256 —
# и sha256 патчей с шагами их сборки — /opt/rob_box/nav2_patches.sha256. Здесь с ними сверяется чекаут. Расходятся
# или отметки нет — nav2 не стартует, в журнале причина и команда пересборки. На роботе и в ступени B стенда
# (compose.prod-nav2.yaml) nav2 идёт из образа робота: всё собрано его же сборкой, переменная пуста, проверка не
# зовётся.
#
#   SIM_STALE_NAV2_PLUGIN=allow   стартовать с несвежим образом (предупреждение остаётся в журнале)
#   NAV2_PLUGIN_MARKER, NAV2_PATCHES_MARKER, NAV2_PLUGIN_SOURCES, NAV2_PATCHES_TOOL — пути отметок, исходников и
#   проверки патчей (умолчания ниже; меняют тесты)
set -uo pipefail

marker="${NAV2_PLUGIN_MARKER:-/opt/rob_box/nav2_bt_plugin.sha256}"
patches_marker="${NAV2_PATCHES_MARKER:-/opt/rob_box/nav2_patches.sha256}"
sources="${NAV2_PLUGIN_SOURCES:-/checkout_nav2}"
patches_tool="${NAV2_PATCHES_TOOL:-/sim_checks/robot_nav2_patches.py}"
rebuild="docker build -f docker/sim/Dockerfile -t <тег образа сима> .   (из корня чекаута; docs/runbooks/hil-turns.md)"

# stale <причина> <что с чем не сходится> <чем грозит запуск>
stale() {
    echo "❌ nav2 в симе: $1" >&2
    echo "   $2 Пересобери образ сима:" >&2
    echo "   $rebuild" >&2
    if [ "${SIM_STALE_NAV2_PLUGIN:-}" = allow ]; then
        echo "⚠️  SIM_STALE_NAV2_PLUGIN=allow: стартую с несвежим образом — $3" >&2
        return 0
    fi
    exit 78
}

stale_plugin() {
    stale "$1" "Дерево поведения берётся из чекаута, плагин дерева — из образа." "дерево может не загрузиться"
}

stale_patches() {
    stale "$1" "Патчи Nav2 робота берутся из образа." "Nav2 в симе не тот, что на роботе"
}

if [ ! -d "$sources" ]; then
    stale_plugin "исходников Nav2 робота в контейнере нет ($sources) — сверить образ с чекаутом нечем"
    exit 0
fi

if [ ! -s "$marker" ]; then
    stale_plugin "в образе нет отметки исходников плагина дерева ($marker) — образ собран до #5484, его возраст неизвестен"
else
    # sha256sum --check сверяет ровно те файлы, что названы в отметке: список живёт в одном месте — в Dockerfile.
    report=$(cd "$sources" && LC_ALL=C sha256sum --check --quiet "$marker" 2>&1)
    code=$?
    if [ "$code" -ne 0 ]; then
        changed=$(printf '%s\n' "$report" | grep ': FAILED' | cut -d: -f1 | sort -u | tr '\n' ' ')
        stale_plugin "плагин дерева в образе собран из других исходников, чем в чекауте: ${changed:-$report}"
    fi
fi

if [ ! -s "$patches_marker" ]; then
    stale_patches "в образе нет отметки патчей Nav2 ($patches_marker) — образ собран до #4560, Nav2 в нём без патчей робота"
elif ! report=$(python3 "$patches_tool" check "$sources" --mark "$patches_marker" 2>&1); then
    stale_patches "Nav2 в образе собран с другими патчами, чем в чекауте: $report"
fi
exit 0
