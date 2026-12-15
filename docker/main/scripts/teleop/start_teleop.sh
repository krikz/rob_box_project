#!/bin/bash
set -e

echo "🎮 Starting Teleoperation Service..."

# Source ROS 2 и workspace
source /opt/ros/${ROS_DISTRO}/setup.bash
source /workspace/install/setup.bash

# Load parameters
PARAMS_FILE="/config/teleop/joystick_params.yaml"
if [ -f "$PARAMS_FILE" ]; then
    echo "   Loading parameters from: $PARAMS_FILE"
    
    # Check if SBUS mode is enabled
    USE_SBUS=$(grep -A 1 "use_sbus:" "$PARAMS_FILE" | grep "true" || echo "")
    SERIAL_PORT=$(grep "serial_port:" "$PARAMS_FILE" | awk '{print $2}' | tr -d '"' || echo "")
    
    if [ -n "$USE_SBUS" ] && [ -n "$SERIAL_PORT" ]; then
        echo "📡 SBUS Serial mode enabled - configured port: $SERIAL_PORT"
        echo "   No joy_node needed"
        
        # >>> порт приёмника (#5677)
        # Порт ищется по USB-номеру адаптера приёмника, а не по номеру ttyACM: номер ядро выдаёт по порядку, в
        # котором нашло устройства. Раньше скрипт при отсутствии порта из конфига брал последний найденный
        # ttyACM* - чей бы он ни был: на Main Pi это порт лидара или платы датчиков.
        #   SBUS_SERIAL_PORT - порт задан явно, поиска нет;
        #   SBUS_USB_ID      - VID:PID адаптера приёмника (задаёт compose);
        #   SBUS_USB_SERIAL  - серийный номер адаптера, если с таким VID:PID на плате их два;
        #   SBUS_USB_WAIT    - сколько секунд ждать адаптер (30).
        # Скрипт из-за порта не выходит: узел сам пробует открыть порт раз в 5 с. Чужой порт узел не получает:
        # адаптера нет, а порт из конфига занят другим устройством - узлу отдаётся путь, которого нет
        # (SBUS_ABSENT_PORT). Почему выбран порт, пишет сам помощник.
        # Пока порт не открыт, узел не публикует /joystick_lock, и тулы навигации отвечают «не вижу замок»: без
        # приёмника пульта робот по голосу не едет (проба на роботе 13.12.2026). До #5677 в таком случае открывался
        # чужой порт, и замок публиковался как «свободен».
        # Порт, найденный здесь, - только первый ответ (#5720). Перед каждой попыткой открыть порт узел сам зовёт
        # того же помощника с теми же SBUS_USB_ID и SBUS_USB_SERIAL, а значение отсюда отдаёт ему запасным
        # (--fallback). Приёмник, вставленный после старта контейнера или сменивший номер ttyACM, узел находит сам;
        # приёмник вынули на ходу - узел закрывает порт и перестаёт публиковать замок, пока приёмник не вернётся.
        USB_SERIAL_PORT_TOOL="${USB_SERIAL_PORT_TOOL:-/ros_scripts/usb_serial_port.py}"
        SBUS_ABSENT_PORT="${SBUS_ABSENT_PORT:-/dev/rc_receiver_absent}"
        if [ -n "${SBUS_SERIAL_PORT:-}" ]; then
            SERIAL_PORT="$SBUS_SERIAL_PORT"
            echo "   SBUS port: $SERIAL_PORT (задан SBUS_SERIAL_PORT)"
        elif [ -n "${SBUS_USB_ID:-}" ]; then
            if PICKED_PORT="$(python3 "$USB_SERIAL_PORT_TOOL" pick "$SBUS_USB_ID" --serial "${SBUS_USB_SERIAL:-}" \
                --fallback "$SERIAL_PORT" --absent "$SBUS_ABSENT_PORT" --wait "${SBUS_USB_WAIT:-30}")" \
                && [ -n "$PICKED_PORT" ]; then
                SERIAL_PORT="$PICKED_PORT"
                echo "   SBUS port: $SERIAL_PORT (поиск по адаптеру USB $SBUS_USB_ID)"
            else
                echo "⚠️  usb_serial_port.py не отработал - порт из конфига $SERIAL_PORT, как до #5677"
            fi
        else
            echo "⚠️  SBUS_USB_ID не задан - порт из конфига $SERIAL_PORT, номер зависит от порядка устройств"
        fi
        if [ -e "$SERIAL_PORT" ]; then
            echo "✅ Serial port found: $SERIAL_PORT"
        else
            echo "❌ Порта $SERIAL_PORT нет: узел стартует и ждёт его; до тех пор нет ни пульта, ни /joystick_lock"
        fi
        SERIAL_PORT_OVERRIDE="$SERIAL_PORT"
        # <<< порт приёмника
    else
        echo "🎮 HID mode - will use joy_linux_node with /dev/input/event* devices"
    fi
else
    echo "⚠️  Warning: Config file not found: $PARAMS_FILE"
    PARAMS_FILE=""
    USE_SBUS=""
fi

# Start joy_node ONLY if NOT using SBUS mode
if [ -z "$USE_SBUS" ]; then
    echo "🚀 Starting joy_linux_node..."
    
    # Wait for joystick device (with timeout)
    echo "   Waiting for joystick device /dev/input/js0..."
    TIMEOUT=30
    ELAPSED=0
    while [ ! -e /dev/input/js0 ] && [ $ELAPSED -lt $TIMEOUT ]; do
        sleep 1
        ELAPSED=$((ELAPSED + 1))
    done

    if [ ! -e /dev/input/js0 ]; then
        echo "⚠️  Warning: Joystick not found after ${TIMEOUT}s"
    else
        echo "✅ Joystick device found: /dev/input/js0"
    fi

    # Start joy_node (reads /dev/input/event* and publishes to /joy topic)
    ros2 run joy joy_linux_node --ros-args \
        --log-level info \
        -p device_name:="ExpressLRS Joystick" \
        -p deadzone:=0.05 \
        -p autorepeat_rate:=20.0 &

    JOY_PID=$!
    echo "   joy_linux_node started (PID: $JOY_PID)"
    sleep 2
fi

echo "🚀 Starting joystick_control_node..."

# Start joystick_control_node.
# Package build_type is ament_python — setup.py console_scripts generate
# `joystick_control_node` (no .py) in lib/rob_box_teleop/ and register it in
# the ament index, so `ros2 run` resolves the name without extension.
if [ -n "$PARAMS_FILE" ]; then
    # Add serial port override if port was auto-detected
    EXTRA_ARGS=""
    if [ -n "$SERIAL_PORT_OVERRIDE" ]; then
        EXTRA_ARGS="-p serial_port:=$SERIAL_PORT_OVERRIDE"
        echo "   Overriding serial_port to: $SERIAL_PORT_OVERRIDE"
    fi
    ros2 run rob_box_teleop joystick_control_node --ros-args \
        --params-file "$PARAMS_FILE" \
        $EXTRA_ARGS \
        --log-level info &
else
    ros2 run rob_box_teleop joystick_control_node --ros-args \
        --log-level info &
fi

CONTROL_PID=$!
echo "   joystick_control_node started (PID: $CONTROL_PID)"

# Wait for process to exit
if [ -n "$USE_BLE" ]; then
    # BLE mode - only wait for control node
    wait $CONTROL_PID
else
    # HID mode - wait for either process
    wait -n
    # If one exits, kill the other
    echo "❌ One process exited, stopping all..."
    kill $JOY_PID $CONTROL_PID 2>/dev/null || true
fi

exit 1
