#!/bin/bash
# twist_mux startup script
# Multiplexes velocity commands with prioritization

set -e

echo "═══════════════════════════════════════════════════════════"
echo "  🎮 Starting twist_mux (Velocity Command Multiplexer)"
echo "═══════════════════════════════════════════════════════════"

# Colors
RED='\033[0;31m'
GREEN='\033[0;32m'
YELLOW='\033[1;33m'
NC='\033[0m'

# Check ROS_DISTRO
if [ -z "$ROS_DISTRO" ]; then
    echo -e "${RED}❌ ERROR: ROS_DISTRO not set!${NC}"
    exit 1
fi

echo -e "${GREEN}✓${NC} ROS2 Distro: $ROS_DISTRO"

# Source ROS2
source /opt/ros/$ROS_DISTRO/setup.bash
echo -e "${GREEN}✓${NC} ROS2 sourced"

# USE_SIM_TIME=true только в профиле docker/sim (Gazebo); на роботе false.
source /ros_scripts/use_sim_time.sh

# Check config file
CONFIG_FILE="/config/twist_mux/twist_mux.yaml"
if [ ! -f "$CONFIG_FILE" ]; then
    echo -e "${RED}❌ ERROR: Config file not found: $CONFIG_FILE${NC}"
    exit 1
fi

echo -e "${GREEN}✓${NC} Config file: $CONFIG_FILE"

echo ""
echo "═══════════════════════════════════════════════════════════"
echo "  🚀 Launching twist_mux"
echo "═══════════════════════════════════════════════════════════"
echo ""
echo "Input topics (in priority order):"
echo "  1. /cmd_vel_emergency (priority: 255) - Emergency stop"
echo "  2. /cmd_vel_joy       (priority: 100) - Joystick/gamepad"
echo "  2.5 /cmd_vel_quest    (priority:  90) - Quest/WebXR teleop (ADR-0081 Q1)"
echo "  3. /cmd_vel_web       (priority:  50) - Web UI"
echo "  4. /cmd_vel_voice     (priority:  25) - Voice commands"
echo "  5. /cmd_vel           (priority:  10) - Nav2 navigation"
echo ""
echo "Lock topics (block sources with strictly lower priority, ADR-0081 §5.1):"
echo "  L1. /joystick_lock    (priority:  51, sticky timeout 0.0) - joystick_control_node"
echo "  L2. /teleop_lock      (priority:  90, sticky timeout 0.0) - avatar_arbiter (ADR-0081 R1/R3)"
echo ""
echo "Output topic:"
echo "  → /diff_drive_controller/cmd_vel_unstamped (Twist) → twist_stamper → /diff_drive_controller/cmd_vel (TwistStamped)"
echo ""
echo "Logic:"
echo "  • Emergency stop → blocks everything"
echo "  • cmd_vel_joy active → blocks Web/Voice/Nav2 (priority 100). joystick_lock=True глушит только источники < 51, шлем (90) жив"
echo "  • /teleop_lock=True → blocks Web/Voice/Nav2 (Quest kept alive at equal priority)"
echo "  • Lock priority < joystick(100) → joystick(100) still controls if its lock is False"
echo "  • Higher-or-equal priority lock or input → keeps owning the floor (ADR-0081 §5.1)"
echo ""
echo "═══════════════════════════════════════════════════════════"
echo ""

# Launch twist_mux
# HIL: TWIST_MUX_CONFIG подменяет боевой файл целиком (отсоединить вход yaw).
# Пусто — боевой /config/twist_mux/twist_mux.yaml, команда как была.
if [ -n "${TWIST_MUX_CONFIG:-}" ]; then
    if [ ! -f "$TWIST_MUX_CONFIG" ]; then
        echo "TWIST_MUX_CONFIG=$TWIST_MUX_CONFIG не найден" >&2
        exit 1
    fi
    CONFIG_FILE="$TWIST_MUX_CONFIG"
fi

# Lyrical (#6302): diff_drive_controller 6.x слушает только ~/cmd_vel с TwistStamped (use_stamped_vel больше нет),
# а источники команд (пульт, шлем, голос, доворот, Nav2 с enable_stamped_cmd_vel: false) пишут Twist. Поэтому
# twist_mux остаётся на Twist (use_stamped:=false — у twist_mux 4.x по умолчанию true; задаём здесь, чтобы и
# подменный файл HIL его получил), а штамп времени ставит twist_stamper на выходе. Тема выхода mux прежняя —
# её читают наблюдатели. Часы у штампа те же, что у контроллера (use_sim_time): по возрасту штампа контроллер
# тормозит по cmd_vel_timeout.
# Оба процесса — в этом контейнере. Упал любой — гасим второй и выходим: docker поднимет контейнер заново
# (restart: unless-stopped), а пока его нет, контроллер остановит колёса по cmd_vel_timeout.
# Остановка (#5340): tini шлёт SIGINT всей группе — узлы rclpy/rclcpp и обёртки `ros2 run` ставят свой
# обработчик и выходят. Ловушка нужна, чтобы оболочка не умерла первой: без неё bash по SIGINT выходит сразу,
# tini завершает контейнер, и детей добивает SIGKILL. С ловушкой wait прерывается, оболочка пересылает SIGINT
# (по SIGTERM узел rclpy на rmw_zenoh остаётся в spin, #5340) и ждёт обоих.
children=()
stop_children() {
    trap - INT TERM
    kill -INT "${children[@]}" 2>/dev/null
}
trap stop_children INT TERM
ros2 run twist_stamper twist_stamper \
    --ros-args \
    -r cmd_vel_in:=/diff_drive_controller/cmd_vel_unstamped \
    -r cmd_vel_out:=/diff_drive_controller/cmd_vel \
    -p frame_id:=base_link \
    -p use_sim_time:="$USE_SIM_TIME" &
children+=("$!")
ros2 run twist_mux twist_mux \
    --ros-args \
    --params-file "$CONFIG_FILE" \
    -r cmd_vel_out:=/diff_drive_controller/cmd_vel_unstamped \
    -p use_stamped:=false \
    -p use_sim_time:="$USE_SIM_TIME" &
children+=("$!")
set +e
wait -n "${children[@]}"
code=$?
echo "twist_mux/twist_stamper: процесс вышел (код $code) — останавливаю второй" >&2
stop_children
wait
exit "$code"
