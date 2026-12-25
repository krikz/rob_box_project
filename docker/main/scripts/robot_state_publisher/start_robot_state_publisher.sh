#!/bin/bash
set -e

# Source ROS 2
source /opt/ros/lyrical/setup.bash

# USE_SIM_TIME=true только в профиле docker/sim (Gazebo); на роботе false.
source /ros_scripts/use_sim_time.sh

# URDF_SIM=true (профиль docker/sim): xacro с sim:=true — колёса gz_ros2_control,
# лидар/IMU Gazebo (src/rob_box_description/urdf/rob_box.xacro). На роботе не задан.
URDF_SIM="${URDF_SIM:-false}"
XACRO_ARGS=()
case "$URDF_SIM" in
    false) ;;
    true) XACRO_ARGS=(sim:=true) ;;
    *)
        echo "ERROR: URDF_SIM='$URDF_SIM' — допустимо только true или false" >&2
        exit 1
        ;;
esac
# TOF_SENSORS (#6972) — сколько дальномеров у пола стоит на роботе (docker/main/.env): их звенья tof_* в URDF, без них
# облака датчиков в картах не к чему привязать. Незнакомое значение отвергает сам rob_box.xacro, и запуск на этом встаёт.
if [ "${TOF_SENSORS:-0}" != 0 ]; then
    XACRO_ARGS+=("tof_sensors:=$TOF_SENSORS")
fi

# Генерируем URDF из xacro
echo "Generating URDF from xacro..."
xacro /workspace/src/rob_box_description/urdf/rob_box.xacro "${XACRO_ARGS[@]}" > /tmp/rob_box.urdf

# Проверяем, что URDF создан
if [ ! -s /tmp/rob_box.urdf ]; then
    echo "ERROR: Failed to generate URDF!"
    exit 1
fi

echo "URDF generated successfully ($(wc -l < /tmp/rob_box.urdf) lines)"

# Создаем yaml файл с параметрами для robot_state_publisher
cat > /tmp/robot_state_publisher_params.yaml << EOF
robot_state_publisher:
  ros__parameters:
    robot_description: |
$(cat /tmp/rob_box.urdf | sed 's/^/      /')
    use_sim_time: ${USE_SIM_TIME}
    publish_frequency: 30.0
EOF

# Запускаем robot_state_publisher с параметрами из файла
echo "Starting robot_state_publisher with params from YAML file..."
exec ros2 run robot_state_publisher robot_state_publisher \
    --ros-args --params-file /tmp/robot_state_publisher_params.yaml
