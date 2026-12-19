#!/bin/bash
set -e

# Source ROS 2
source /opt/ros/lyrical/setup.bash
source /ws/install/setup.bash

# Zenoh настраивается через ZENOH_CONFIG_OVERRIDE в docker-compose;
# RMW сам ждёт router через ZENOH_ROUTER_CHECK_ATTEMPTS.

# >>> порт лидара (#5677)
# Порт ищется по USB-номеру адаптера, а не по номеру ttyACM: номер ядро выдаёт по порядку, в котором нашло
# устройства, и третье USB-устройство на плате после перезагрузки его сдвигает (13.12.2026: плата датчиков в Main Pi).
#   LSLIDAR_SERIAL_PORT - порт задан явно, поиска нет;
#   LSLIDAR_USB_ID      - VID:PID адаптера лидара (задаёт compose);
#   LSLIDAR_USB_SERIAL  - серийный номер адаптера, если с таким VID:PID на плате их два;
#   LSLIDAR_USB_WAIT    - сколько секунд ждать адаптер (30).
# Адаптера нет или их несколько - скрипт выходит: чужой порт драйвер не открывает (он в него ещё и пишет), а restart
# поднимает контейнер заново. У privileged-контейнера /dev - снимок на старте, так что подключённый позже лидар
# виден только новому контейнеру. Сам помощник не отработал (нет файла, упал) - порт прежний, /dev/ttyACM0.
USB_SERIAL_PORT_TOOL="${USB_SERIAL_PORT_TOOL:-/ros_scripts/usb_serial_port.py}"
LSLIDAR_LEGACY_PORT=/dev/ttyACM0
if [ -n "${LSLIDAR_SERIAL_PORT:-}" ]; then
    echo "LSLIDAR port: $LSLIDAR_SERIAL_PORT (задан LSLIDAR_SERIAL_PORT)"
elif [ -n "${LSLIDAR_USB_ID:-}" ]; then
    find_status=0
    LSLIDAR_SERIAL_PORT="$(python3 "$USB_SERIAL_PORT_TOOL" find "$LSLIDAR_USB_ID" \
        --serial "${LSLIDAR_USB_SERIAL:-}" --wait "${LSLIDAR_USB_WAIT:-30}")" || find_status=$?
    case "$find_status" in
        0)
            echo "LSLIDAR port: $LSLIDAR_SERIAL_PORT (адаптер USB $LSLIDAR_USB_ID)"
            ;;
        3 | 4)
            echo "ERROR: адаптер лидара USB $LSLIDAR_USB_ID не найден или их несколько - драйвер не запускаю" >&2
            exit 1
            ;;
        *)
            LSLIDAR_SERIAL_PORT="$LSLIDAR_LEGACY_PORT"
            echo "WARNING: usb_serial_port.py не отработал (код $find_status) - порт $LSLIDAR_SERIAL_PORT, как до #5677" >&2
            ;;
    esac
else
    LSLIDAR_SERIAL_PORT="$LSLIDAR_LEGACY_PORT"
    echo "WARNING: LSLIDAR_USB_ID не задан - порт $LSLIDAR_SERIAL_PORT, номер зависит от порядка устройств" >&2
fi
export LSLIDAR_SERIAL_PORT
# <<< порт лидара

echo "Starting LSLIDAR N10 driver..."

# Запуск LSLIDAR драйвера (headless режим, без RViz2)
# Используем кастомный headless launch файл без RViz2; порт он берёт из LSLIDAR_SERIAL_PORT
exec ros2 launch /config/lslidar/lslidar_headless_launch.py
