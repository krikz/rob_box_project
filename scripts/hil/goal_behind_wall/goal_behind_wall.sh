#!/usr/bin/env bash
# Сценарий HIL «цель за стеной» (#5003).
#
#   scripts/hil/goal_behind_wall/goal_behind_wall.sh
#
# Мир — штатный dead_end (worlds_catalog): спавн (0, 0) лицом в торец (+X),
# зазор до торца 0.25 м. Цель — сразу за торцом, (0.75, 0), курс 0: внутри
# стены, не в 3 м пустоты за ней. Это не карман
# 0.05 м: назад от спавна 4.5 м коридора, боковой зазор корпуса на спавне
# 0.2475 м (выше stop_m 0.20 и выше проекции BackUp 0.05 м).
#
# Скрипт цель не шлёт и Gazebo не поднимает. Он только проверяет изоляцию и,
# если она есть, печатает команду прогона. Иначе выход 2, до любой цели:
#   * мир не Gazebo (HIL_SIM_WORLD не dead_end, контейнер gazebo не running,
#     в графе не ровно один /controller_manager, у команд контроллера
#     /diff_drive_controller/cmd_vel не 1 подписчик) — боевой контроллер ещё в графе;
#   * боевой ros2-control работает;
#   * на can0 есть командный кадр VESC (команда 0..8). Чтение candump, ничего
#     не шлёт. Кадров нет (candump пуст или его нет) — тоже выход 2: «ноль
#     команд» без чтения шины не доказан.
#
# HIL включает scripts/hil/hil.sh, не этот скрипт. Живой прогон — отдельное
# окно, не этот файл.
set -uo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "$HERE/../../.." && pwd)"
if [ -n "${HIL_CONF:-}" ]; then
    # shellcheck source=/dev/null
    . "$HIL_CONF"
fi
# shellcheck disable=SC1091
. "$REPO_ROOT/scripts/hil/hil.conf"

: "${HIL_GBW_CAN_SECS:=2}"
: "${HIL_GBW_GOAL_X:=0.75}"
: "${HIL_GBW_GOAL_Y:=0.0}"
: "${HIL_GBW_GOAL_YAW:=0.0}"
: "${HIL_GBW_SPAWN:=0 0 0}"

log() { printf 'goal-behind-wall: %s\n' "$*"; }
fail() { printf 'goal-behind-wall: %s\n' "$*" >&2; exit 2; }
# shellcheck disable=SC1091
. "$REPO_ROOT/scripts/hil/lib/isolation.sh"

main() {
    [ "${HIL_SIM_WORLD}" = "dead_end" ] \
        || fail "мир HIL_SIM_WORLD=${HIL_SIM_WORLD}, ждали dead_end (не polygon и не карман 0.05 м)"

    stand_isolation "$HIL_GBW_CAN_SECS"

    read -r sx sy syaw <<<"$HIL_GBW_SPAWN"
    printf 'мир: dead_end, спавн %s %s %s, цель за торцом %s %s %s\n' "$sx" "$sy" "$syaw" \
        "$HIL_GBW_GOAL_X" "$HIL_GBW_GOAL_Y" "$HIL_GBW_GOAL_YAW"
    printf 'прогон (этот скрипт его не запускает):\n'
    printf '  HIL_SIM_WORLD=dead_end scripts/hil/hil.sh on\n'
    printf '  # gazebo: world:=/sim_worlds/dead_end.sdf x:=%s y:=%s yaw:=%s\n' "$sx" "$sy" "$syaw"
    printf '  # цель NavigateToPose (%s, %s, yaw %s) — за торцом, не в кармане\n' \
        "$HIL_GBW_GOAL_X" "$HIL_GBW_GOAL_Y" "$HIL_GBW_GOAL_YAW"
    return 0
}

main "$@"
