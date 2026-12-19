#!/bin/bash
# Spawn Controllers for ros2_control
# Загружает и активирует контроллеры для дифференциального привода

set -e

echo "Waiting for controller_manager to be ready..."
sleep 5

# Source ROS2
source /opt/ros/lyrical/setup.bash

echo "Loading and activating controllers..."

# 1. Joint State Broadcaster - публикует /joint_states
echo "Spawning joint_state_broadcaster..."
ros2 run controller_manager spawner joint_state_broadcaster

# 2. Differential Drive Controller - управляет колесами
echo "Spawning diff_drive_controller..."
ros2 run controller_manager spawner diff_drive_controller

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
