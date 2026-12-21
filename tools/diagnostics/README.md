# Diagnostics Tools

Набор скриптов для диагностики ROS 2 топиков и данных робота.

## Скрипты

### check_joints.py
Проверка публикации данных `/joint_states` от VESC моторов.
```bash
cd /home/ros2/rob_box_project
source install/setup.bash
python3 tools/diagnostics/check_joints.py
```

### check_odom.py
Проверка публикации одометрии `/odom` от колес.
```bash
python3 tools/diagnostics/check_odom.py
```

### compare_odom.py
Сравнение одометрии от VESC с другими источниками (RTAB-Map, IMU).
```bash
python3 tools/diagnostics/compare_odom.py
```

### vesc_can_plot.py
Телеметрия моторов из журнала CAN (#4283): графики скорости колеса, тока мотора, duty (статус и команда)
и тока от батареи по четырём колёсам + таблица по ступеням команды. ROS не нужен, только Python 3
(matplotlib — для `--png`). Колёса, полюса и передача — из `rob_box_ros2_control.xacro`, радиус — из
`controller_manager.yaml`.
```bash
# на Main Pi, только чтение шины
timeout 60 candump -L can0 > /tmp/can_$(date -u +%H%M)Z.log
# на ПК
python3 tools/diagnostics/vesc_can_plot.py can_1506Z.log.gz --png wheels.png --csv steps.csv
```

## Требования
- ROS 2 Lyrical
- Активное окружение: `source install/setup.bash`
