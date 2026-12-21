#!/bin/bash
# Spawn Controllers for ros2_control
# Загружает и активирует контроллеры для дифференциального привода

set -e

echo "Waiting for controller_manager to be ready..."
sleep 5

# Source ROS2
source /opt/ros/lyrical/setup.bash

echo "Loading and activating controllers..."

# Lyrical (#6302): controller_manager 6.x создаёт узел контроллера без глобальных аргументов и не отдаёт ему свой
# --params-file. Файл параметров контроллерам называет spawner (--param-file) — тот же, что у ros2_control_node
# (start_ros2_control.sh передаёт путь первым аргументом: после DIFF_DRIVE_OPEN_LOOP это отрисованная копия).
# Без него diff_drive_controller не инициализируется: wheel_separation = 0.
CONTROLLER_PARAMS="${1:?путь к файлу параметров контроллеров (CONTROLLER_CONFIG из start_ros2_control.sh)}"

# 1. Joint State Broadcaster - публикует /joint_states
echo "Spawning joint_state_broadcaster..."
ros2 run controller_manager spawner joint_state_broadcaster --param-file "$CONTROLLER_PARAMS"

# 2. Differential Drive Controller - управляет колесами
echo "Spawning diff_drive_controller..."
ros2 run controller_manager spawner diff_drive_controller --param-file "$CONTROLLER_PARAMS"

# 3. Battery State Broadcaster - напряжение батареи (sensor_msgs/BatteryState) для battery_state_node. В Lyrical
# joint_state_broadcaster не публикует /dynamic_joint_states, откуда оно шло на Humble (#6302). Сбой не роняет запуск:
# колёса уже под управлением, а «заряд неизвестен» видно в /battery_state (present=false).
echo "Spawning battery_state_broadcaster..."
ros2 run controller_manager spawner battery_state_broadcaster --param-file "$CONTROLLER_PARAMS" \
    || echo "⚠️  battery_state_broadcaster не поднялся (exit code $?): /battery_state будет present=false"

echo "✅ All controllers spawned and activated!"

# Проверяем статус. Команда `ros2 control list_controllers` для этого не годится: она ходит через демон ros2 и
# запускает его, а ключа --no-daemon у неё нет. Демон оставался в контейнере до его пересоздания (робот,
# 12.12.2026: 66 МиБ, #5516). Тот же сервис controller_manager читает команда-инструмент: свой узел, режим client,
# без демона. Сбой чтения запуск не роняет: контроллеры уже активны, строки spawner об этом стоят выше.
echo ""
echo "Controller status:"
/ros_scripts/ros_tool.sh -t 15 ros2 service call /controller_manager/list_controllers \
    controller_manager_msgs/srv/ListControllers \
    || echo "⚠️  Controller status not read (exit code $?)"

echo ""
echo "Controllers are ready to receive commands on /cmd_vel"
