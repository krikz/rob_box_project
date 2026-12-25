#!/bin/bash
# Nav2 Direct Launch - запуск нодов напрямую без navigation_launch.py

set -e

echo "Starting Nav2 nodes directly..."

# Source ROS2
source /opt/ros/lyrical/setup.bash
# #4475: WouldSpinOnStall зовёт rob_box_teleop.turn_in_place.turn_before_follow — тот файл,
# что проверяет pytest. Том compose кладёт пакет в /opt/rob_box/teleop.
if [ -d /opt/rob_box/teleop/rob_box_teleop ]; then
    export PYTHONPATH="/opt/rob_box/teleop${PYTHONPATH:+:}${PYTHONPATH}"
fi

# USE_SIM_TIME=true только в профиле docker/sim (Gazebo): тогда каждому узлу
# добавляется -p use_sim_time:=true поверх nav2_params.yaml. На роботе пусто.
source /ros_scripts/use_sim_time.sh

PARAMS="/config/nav2/nav2_params.yaml"

#   NAV2_PARAMS_OVERLAYS — только профиль docker/sim (шаг 6 плана Gazebo), на роботе пусто.
#     yaml через пробел, кладутся --params-file ПОСЛЕ nav2_params.yaml: одноимённые
#     параметры оверлея сильнее. Копии nav2_params.yaml под сим нет — оверлей меняет
#     только то, что сравнивают.
#   NAV2_SMOOTH_CMD_VEL=true — сглаживатель в цепочке команды, как в nav2_bringup
#     navigation_launch.py: controller_server и behavior_server → cmd_vel_nav →
#     velocity_smoother → cmd_vel (twist_mux). На роботе её ставит compose (#5455, решение
#     владельца 11.12.2026): DWB меняет команду скачками, колёсная одометрия open_loop
#     интегрирует команду до ограничителя шасси и уходит от корпуса — на стенде до 7.6° за
#     0.3 с. Spin и BackUp идут тем же путём: штатный Spin стартует ступенькой с нуля до
#     max_rotational_vel. Без переменной (или false) smoother слушает тот же cmd_vel и
#     пишет в никуда, а контроллер и поведения пишут в mux сами.
#   NAV2_BT_PLUGIN_CHECK — только профиль docker/sim (#5484), на роботе пусто. Дерево поведения приходит из
#     чекаута, плагин дерева в чистом симе — из образа сима. Образ старше дерева — bt_navigator не загружает
#     дерево с незнакомым узлом и не активируется, без строки о причине. Скрипт по этому пути сверяет отметку
#     образа с исходниками чекаута (docker/sim/nav2_plugin_fresh.sh): не сошлось — узлы не стартуют.
if [ -n "${NAV2_BT_PLUGIN_CHECK:-}" ]; then
    bash "$NAV2_BT_PLUGIN_CHECK"
fi
PARAMS_ARGS=(--params-file "$PARAMS")
read -r -a OVERLAYS <<< "${NAV2_PARAMS_OVERLAYS:-}"
for overlay in "${OVERLAYS[@]}"; do
    if [ ! -f "$overlay" ]; then
        echo "❌ ОШИБКА: оверлей параметров Nav2 '$overlay' не найден" >&2
        exit 1
    fi
    PARAMS_ARGS+=(--params-file "$overlay")
done
# Зоны скорости (решение Шифу 10.11): штатный SpeedFilter Nav2 — оверлей
# /config/nav2/speed_zones.yaml плюс публикаторы маски (ниже). Только когда задан
# NAV2_SPEED_MASK_YAML — путь к yaml маски внутри контейнера. Генератор маски:
# python3 -m rob_box_sim.speed_zones (маска пересчитывается после смены карты).
# Маски нет, а переменная задана — не стартуем: ехать на базовой скорости без
# ограничений зон небезопасно, и это должно быть видно, а не молчаливо.
SPEED_ZONES_ON=false
case "${NAV2_SPEED_MASK_YAML:-}" in
    "") ;;
    *)
        if [ ! -f "$NAV2_SPEED_MASK_YAML" ]; then
            echo "❌ ОШИБКА: NAV2_SPEED_MASK_YAML='$NAV2_SPEED_MASK_YAML' не найден в контейнере" >&2
            exit 1
        fi
        SPEED_ZONES_ON=true
        PARAMS_ARGS+=(--params-file /config/nav2/speed_zones.yaml)
        echo "Зоны скорости: маска '$NAV2_SPEED_MASK_YAML' + оверлей /config/nav2/speed_zones.yaml"
        ;;
esac
# TOF_SENSORS (#6972) — сколько дальномеров у пола стоит на роботе: 0 (или пусто) | 2 | 4 | 8. На роботе её ставит
#   compose из docker/main/.env, в симе — SIM_TOF. Не ноль — карты читают их облака (/config/nav2/tof.yaml, что и почему
#   — в шапке файла), а tof_forget.py (ниже) даёт их меткам срок жизни. Кладётся после оверлеев сима: список слоёв
#   глобальной карты в нём полный. Незнакомое значение — не стартуем: поехать без датчиков, которые заказали, молча нельзя.
TOF_ON=false
case "${TOF_SENSORS:-0}" in
    0) ;;
    2|4|8)
        TOF_ON=true
        PARAMS_ARGS+=(--params-file /config/nav2/tof.yaml)
        echo "Дальномеры у пола: $TOF_SENSORS, оверлей /config/nav2/tof.yaml"
        ;;
    *)
        echo "❌ ОШИБКА: TOF_SENSORS='$TOF_SENSORS' — только 0, 2, 4 или 8" >&2
        exit 1
        ;;
esac
# NAV2_SPEED_OVERLAY (вопрос владельца 20.12.2026 о скорости, #6302) — путь к оверлею скорости в контейнере, например
#   /config/nav2/speed_025.yaml: все DWB и сглаживатель быстрее, или speed_follow_040.yaml: то же и «за мной» до 0.4
#   (что и почему — в шапках файлов). Кладётся последним --params-file, после всех остальных оверлеев: его ключи
#   главнее. Пусто (по умолчанию) — скорость из nav2_params.yaml, команды узлов как до 20.12. Задан, а файла нет — не
#   стартуем: ехать не с той скоростью, что заказали, молча нельзя. Включение на полу — строкой в .env и перезапуском
#   одного nav2, без пересборки.
case "${NAV2_SPEED_OVERLAY:-}" in
    "") ;;
    *)
        if [ ! -f "$NAV2_SPEED_OVERLAY" ]; then
            echo "❌ ОШИБКА: NAV2_SPEED_OVERLAY='$NAV2_SPEED_OVERLAY' не найден в контейнере" >&2
            exit 1
        fi
        PARAMS_ARGS+=(--params-file "$NAV2_SPEED_OVERLAY")
        echo "Скорость: оверлей '$NAV2_SPEED_OVERLAY' поверх nav2_params.yaml"
        ;;
esac
CONTROLLER_REMAP=()
BEHAVIOR_REMAP=()
SMOOTHER_REMAP=()
case "${NAV2_SMOOTH_CMD_VEL:-false}" in
    false) ;;
    true)
        CONTROLLER_REMAP=(-r cmd_vel:=cmd_vel_nav)
        BEHAVIOR_REMAP=(-r cmd_vel:=cmd_vel_nav)
        SMOOTHER_REMAP=(-r cmd_vel:=cmd_vel_nav -r cmd_vel_smoothed:=cmd_vel)
        echo "velocity_smoother в цепочке: controller_server и behavior_server → cmd_vel_nav → cmd_vel"
        ;;
    *)
        echo "❌ ОШИБКА: NAV2_SMOOTH_CMD_VEL='$NAV2_SMOOTH_CMD_VEL' — только true или false" >&2
        exit 1
        ;;
esac

# NAV2_BEHAVIOR_BARE_FOOTPRINT=true (#6302, опыт «тупик» 20.12.2026) — Spin, BackUp и DriveOnHeading проверяют
#   столкновение по контуру корпуса БЕЗ footprint_padding. Карта и DWB свой запас 0.03 сохраняют. Контур публикует
#   behavior_footprint.py из тех же файлов параметров (footprint локальной карты), сервер поведений получает его тему.
#   Зачем — в docstring behavior_footprint.py: в тупике проверка с запасом на клетках 5 см запирает все отъезды.
#   Контур не прочитан — поведения остаются на контуре карты, как без переменной: ехать можно, только с прежним
#   тупиком. Без переменной (или false) — как до 20.12. На роботе её ставит compose (по умолчанию true), в симе —
#   SIM_BEHAVIOR_BARE_FOOTPRINT.
BEHAVIOR_FOOTPRINT_ARGS=()
case "${NAV2_BEHAVIOR_BARE_FOOTPRINT:-false}" in
    false) ;;
    true)
        if BARE_FOOTPRINT="$(python3 /scripts/behavior_footprint.py --print "$PARAMS" "${OVERLAYS[@]}")"; then
            BEHAVIOR_FOOTPRINT_ARGS=(-p local_footprint_topic:=behavior_footprint)
            echo "Поведениям — контур корпуса без footprint_padding: $BARE_FOOTPRINT"
        else
            echo "ВНИМАНИЕ: голый контур поведениям не прочитан — Spin/BackUp/DriveOnHeading на контуре карты с запасом"
        fi
        ;;
    *)
        echo "❌ ОШИБКА: NAV2_BEHAVIOR_BARE_FOOTPRINT='$NAV2_BEHAVIOR_BARE_FOOTPRINT' — только true или false" >&2
        exit 1
        ;;
esac

# Ожидание готовности одометрии (топик /odom публикуется diff_drive_controller
# одновременно с TF odom → base_footprint). Без этого local_costmap при
# активации логирует "Invalid frame ID \"odom\" ... frame does not exist" —
# известный startup race, который деплой-воркфлоу ловит как critical_log.
# На таймауте продолжаем с warning (Nav2 всё равно стартует), чтобы не
# уходить в restart-loop: отсутствие odometry останется видимым в логах.
# Список тем читает команда-инструмент без демона ros2 (#5516). Простой `ros2 topic list` запускал в контейнере
# демон ros2, и тот жил до пересоздания контейнера: на роботе 12.12.2026 — 68 МиБ через 5 минут после старта.
# Команда идёт через ros_tool.sh: режим client и без своих сообщений в /parameter_events (#5242).
# stderr закрыт: пока роутер платы не поднялся, инструмент пишет ошибку zenoh, а проверка журналов деплоя
# считает такие строки отказом. Чтобы «список не прочитан» не выглядел как «темы нет», функция различает их
# кодом: 0 — /odom в списке; 1 — список прочитан, темы нет; 2 — список прочитать не удалось.
odom_topic_listed() {
    local topics
    if ! topics="$(/ros_scripts/ros_tool.sh ros2 topic list --no-daemon 2>/dev/null)" || [ -z "$topics" ]; then
        return 2
    fi
    grep -q "^/odom$" <<<"$topics"
}
echo "Waiting for /odom topic (odometry readiness)..."
# Срок считается по часам, а не по числу попыток: одна попытка без демона идёт на роботе 1,7–1,9 с (замер
# 12.12.2026, 217 тем; через демон 1,1 с), а при недоступном роутере платы — до трёх.
# NAV2_ODOM_WAIT_S меняет срок (для тестов); на роботе не задаётся.
TIMEOUT="${NAV2_ODOM_WAIT_S:-30}"
ODOM_DEADLINE=$((SECONDS + TIMEOUT))
while true; do
    ODOM_CHECK=0
    odom_topic_listed || ODOM_CHECK=$?
    if [ "$ODOM_CHECK" -eq 0 ]; then
        echo "✓ /odom topic found"
        break
    fi
    if [ "$SECONDS" -ge "$ODOM_DEADLINE" ]; then
        echo "WARNING: /odom topic not found after ${TIMEOUT}s — starting Nav2 anyway"
        if [ "$ODOM_CHECK" -eq 2 ]; then
            echo "WARNING: список тем не прочитан: ros_tool.sh вернул отказ или пустой вывод — проверь роутер zenoh платы"
        fi
        break
    fi
    sleep 1
done

# Штатная остановка (#5321). docker stop шлёт SIGTERM этому скрипту: он PID 1 контейнера, а PID 1 без
# обработчика сигнал не получает вовсе. Узлы работали до SIGKILL по сроку docker (на роботе 10 с, в HIL —
# все 150 с) и не проходили deactivate/cleanup.
# Сигнал уходит самим узлам: каждый — ребёнок обёртки `ros2 run`, а обёртка Humble ребёнку его не передаёт.
# rclcpp ловит SIGTERM и завершает узел штатно; обёртка выходит следом, её и ждёт wait. Обёртку не трогаем:
# убитая раньше узла, она осиротила бы его, wait вернулся бы сразу, и контейнер вышел бы посреди остановки.
# Обёртка без детей (узел запущен без неё) получает сигнал сама.
# Ждём узлы свой срок, а не срок docker (#5360). Обычно они выходят за 0.7–1.3 с (Loki, 17 остановок
# 09–10.12.2026). Узел, не закрывший сессию zenoh, сам не выходит никогда: controller_server в двух деплоях из
# девятнадцати остановок — его убивал docker через 10–20 с, и в журнале не оставалось, кто это был. По сроку
# оставшимся уходит SIGKILL, а их имена — в журнал. Срок меньше 10 с, которые docker stop даёт контейнеру.
NAV2_STOP_WAIT_S="${NAV2_STOP_WAIT_S:-6}"

# Имена узлов под обёрткой `ros2 run`: имя исполняемого файла из командной строки ребёнка.
node_names() {
    local child
    for child in $(pgrep -P "$1" 2>/dev/null || true); do
        basename "$(tr '\0' '\n' <"/proc/$child/cmdline" 2>/dev/null | head -n 1)" 2>/dev/null || true
    done
}

stop_nodes() {
    trap '' TERM INT
    echo "[start_nav2_direct.sh] остановка: SIGTERM узлам Nav2, жду их выхода" >&2
    local wrapper
    for wrapper in $(jobs -p); do
        if ! pkill -TERM -P "$wrapper" 2>/dev/null; then
            kill -TERM "$wrapper" 2>/dev/null || true
        fi
    done
    local deadline=$((SECONDS + NAV2_STOP_WAIT_S)) left="" names=""
    while [ -n "$(jobs -pr)" ] && [ "$SECONDS" -lt "$deadline" ]; do
        sleep 0.2
    done
    left=$(jobs -pr)
    if [ -z "$left" ]; then
        wait
        echo "[start_nav2_direct.sh] узлы Nav2 вышли" >&2
        exit 143
    fi
    names=$(for wrapper in $left; do node_names "$wrapper"; done | sort | tr '\n' ' ')
    echo "[start_nav2_direct.sh] не вышли за $NAV2_STOP_WAIT_S с после SIGTERM: ${names% } — SIGKILL" >&2
    for wrapper in $left; do
        pkill -KILL -P "$wrapper" 2>/dev/null || true
        kill -KILL "$wrapper" 2>/dev/null || true
    done
    wait
    exit 143
}
trap stop_nodes TERM INT

# Запуск lifecycle manager в фоне
ros2 run nav2_lifecycle_manager lifecycle_manager \
    --ros-args \
    "${PARAMS_ARGS[@]}" \
    "${SIM_TIME_ROS_ARGS[@]}" \
    -r __node:=lifecycle_manager_navigation &

sleep 2

# Запуск остальных нод
ros2 run nav2_controller controller_server \
    --ros-args \
    "${PARAMS_ARGS[@]}" \
    "${SIM_TIME_ROS_ARGS[@]}" \
    "${CONTROLLER_REMAP[@]}" \
    -r /tf:=tf \
    -r /tf_static:=tf_static &

ros2 run nav2_planner planner_server \
    --ros-args \
    "${PARAMS_ARGS[@]}" \
    "${SIM_TIME_ROS_ARGS[@]}" \
    -r __node:=planner_server \
    -r /tf:=tf \
    -r /tf_static:=tf_static &

ros2 run nav2_bt_navigator bt_navigator \
    --ros-args \
    "${PARAMS_ARGS[@]}" \
    "${SIM_TIME_ROS_ARGS[@]}" \
    -r __node:=bt_navigator \
    -r /tf:=tf \
    -r /tf_static:=tf_static &

# Голый контур поведениям (NAV2_BEHAVIOR_BARE_FOOTPRINT выше) — до сервера поведений, чтобы контур уже шёл, когда
# тот подпишется. Узел живёт столько же, сколько узлы Nav2, и останавливается тем же stop_nodes.
if [ "${#BEHAVIOR_FOOTPRINT_ARGS[@]}" -gt 0 ]; then
    python3 /scripts/behavior_footprint.py "$PARAMS" "${OVERLAYS[@]}" \
        --ros-args \
        "${SIM_TIME_ROS_ARGS[@]}" \
        -r __node:=behavior_footprint &
fi

ros2 run nav2_behaviors behavior_server \
    --ros-args \
    "${PARAMS_ARGS[@]}" \
    "${SIM_TIME_ROS_ARGS[@]}" \
    "${BEHAVIOR_REMAP[@]}" \
    "${BEHAVIOR_FOOTPRINT_ARGS[@]}" \
    -r __node:=behavior_server \
    -r /tf:=tf \
    -r /tf_static:=tf_static &

ros2 run nav2_waypoint_follower waypoint_follower \
    --ros-args \
    "${PARAMS_ARGS[@]}" \
    "${SIM_TIME_ROS_ARGS[@]}" \
    -r __node:=waypoint_follower \
    -r /tf:=tf \
    -r /tf_static:=tf_static &

ros2 run nav2_velocity_smoother velocity_smoother \
    --ros-args \
    "${PARAMS_ARGS[@]}" \
    "${SIM_TIME_ROS_ARGS[@]}" \
    "${SMOOTHER_REMAP[@]}" \
    -r __node:=velocity_smoother \
    -r /tf:=tf \
    -r /tf_static:=tf_static &

ros2 run nav2_smoother smoother_server \
    --ros-args \
    "${PARAMS_ARGS[@]}" \
    "${SIM_TIME_ROS_ARGS[@]}" \
    -r __node:=smoother_server \
    -r /tf:=tf \
    -r /tf_static:=tf_static &

# Срок жизни меток дальномеров в глобальной карте (TOF_SENSORS выше). Узел живёт столько же, сколько узлы Nav2, и
# останавливается тем же stop_nodes.
if [ "$TOF_ON" = true ]; then
    python3 /scripts/tof_forget.py \
        --ros-args \
        "${SIM_TIME_ROS_ARGS[@]}" \
        -r __node:=tof_forget &
fi

# Публикаторы маски зон скорости: map_server (маска как «карта», mode scale в yaml)
# и costmap_filter_info_server (type=SPEED_FILTER_ABSOLUTE, base 0.0, multiplier 0.01).
# Оба узла lifecycle — поднимает свой lifecycle_manager (autostart).
if [ "$SPEED_ZONES_ON" = true ]; then
    # Пульс bond — как у серверов в nav2_params.yaml (#5301, Lyrical: параметр bond_heartbeat_period, #6302).
    NAV2_BOND_HEARTBEAT_S=0.5
    ros2 run nav2_map_server map_server \
        --ros-args \
        "${SIM_TIME_ROS_ARGS[@]}" \
        -r __node:=speed_mask_server \
        -p bond_heartbeat_period:="$NAV2_BOND_HEARTBEAT_S" \
        -r map:=speed_filter_mask \
        -r /tf:=tf \
        -r /tf_static:=tf_static \
        -p yaml_filename:="$NAV2_SPEED_MASK_YAML" &
    ros2 run nav2_map_server costmap_filter_info_server \
        --ros-args \
        "${SIM_TIME_ROS_ARGS[@]}" \
        -r __node:=costmap_filter_info_server \
        -p bond_heartbeat_period:="$NAV2_BOND_HEARTBEAT_S" \
        -p type:=2 \
        -p base:=0.0 \
        -p multiplier:=0.01 \
        -p mask_topic:=/speed_filter_mask \
        -p filter_info_topic:=/costmap_filter_info &
    ros2 run nav2_lifecycle_manager lifecycle_manager \
        --ros-args \
        "${SIM_TIME_ROS_ARGS[@]}" \
        -r __node:=lifecycle_manager_speed_mask \
        -p bond_heartbeat_period:="$NAV2_BOND_HEARTBEAT_S" \
        -p autostart:=true \
        -p node_names:=[speed_mask_server,costmap_filter_info_server] &
fi

# Сторож lifecycle для healthcheck (#5242): один узел на всю жизнь контейнера
# вместо нового узла на каждую проверку. Итог читает /scripts/healthcheck.sh.
# disown — чтобы wait ниже ждал только узлы Nav2: обвязка сторожа вечная, и с
# ней контейнер не завершился бы, даже когда все узлы умерли. `|| true`: голый
# disown под set -e роняет скрипт, если сторож уже завершился («no such job»),
# а сторож, который не запустился, должен покрасить healthcheck, а не убить Nav2.
python3 /scripts/lifecycle_probe.py --supervise &
disown "$!" 2>/dev/null || true

# Держим скрипт живым
wait
