#!/bin/bash
# Сторож «сирот» FollowPath (#4458): гасит цель controller_server, если родительская цель уже завершена.
# Логика — rob_box_teleop.followpath_orphan. Сервис followpath-watchdog всегда в стеке main.
set -e

source /opt/ros/${ROS_DISTRO}/setup.bash
source /workspace/install/setup.bash
# USE_SIM_TIME=true только в HIL/sim; на роботе пусто.
source /ros_scripts/use_sim_time.sh

# Сторож локализации (#5379, шаг 2): пока /odom или поза узла карты молчат, цели навигации снимаются.
# LOCALIZATION_GUARD=off — без него, как раньше (запасной выход на роботе: .env и пересоздать сервис).
case "${LOCALIZATION_GUARD:-on}" in
    on) guard=true ;;
    off) guard=false ;;
    *)
        echo "❌ ОШИБКА: LOCALIZATION_GUARD='${LOCALIZATION_GUARD}' — допустимо on или off" >&2
        exit 1
        ;;
esac

echo "Starting followpath_watchdog_node (orphan_timeout_s=${ORPHAN_TIMEOUT_S:-1.5}, localization_guard=${guard})..."
# Без `ros2 run`: нода сама PID 1 и выходит по SIGTERM (как proximity_guard_node).
# Финальный подъезд к цели (#4694) живёт в той же ноде, не вторым процессом.
# Код — в образе teleop (colcon), не в томе: том пакета подменил бы и соседние
# ноды, которым нужен speech_client. Деплой конфигов разворот не привозит.
exec python3 -m rob_box_teleop.followpath_watchdog_node --ros-args \
    "${SIM_TIME_ROS_ARGS[@]}" \
    -p orphan_timeout_s:="${ORPHAN_TIMEOUT_S:-1.5}" \
    -p localization_guard_enabled:="${guard}" \
    --log-level info
