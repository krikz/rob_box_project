# shellcheck shell=bash
# Изоляция стенда HIL (#5003, #6614): можно ли слать команды — моторы робота стоять не будут, едет только Gazebo.
# Подключают сценарии, которые едут сами или готовят поездку: blind/run_blind_step.sh, ladder/run_nav_steps.sh,
# goal_behind_wall/goal_behind_wall.sh.
#
# До подключения сценарий читает hil.conf и заводит две функции: log — строка хода, fail — причина в stderr и выход 2.
#
#   stand_locked          на Main лежит замок HIL. Нет — стенд не поднят
#   stand_isolation <с>   боевой ros2-control не работает; gazebo работает; в графе ровно один /controller_manager, и у
#                         команд контроллера ровно один подписчик; за <с> секунд чтения can0 кадры есть, а команд VESC
#                         среди них нет. Что не доказано — отказ

GZ="${HIL_SIM_PREFIX}-gazebo"
# Команда ROS в контейнере сима идёт через ros_tool.sh (#5242): её узел не публикует в /parameter_events, и очередь у
# процессов робота со слушателем TF не растёт (ADR-0179 §4, опыт Э7). Ключ -m peer: режим сессии прежний.
SIM_TOOL="/ros_scripts/ros_tool.sh -m peer /entrypoint.sh"
# Та же тема, что в гейте §5.1 hil.sh. Lyrical (#6302): контроллеры слушают TwistStamped в ней; выход twist_mux
# cmd_vel_unstamped слушает штамповщик twist_stamper, второй контроллер по нему не виден.
CMD_VEL_DRIVE="/diff_drive_controller/cmd_vel"
SSHO=(-o BatchMode=yes -o ConnectTimeout=10)

# $2 — текст команды для удалённой стороны; кавычки вокруг неё не дают локальному shell раскрыть $() внутри.
# shellcheck disable=SC2029
rsh() { ssh "${SSHO[@]}" "$1" "$2" </dev/null; }

container_state() {  # container_state <host> <контейнер>: running | exited | absent | …
    rsh "$1" "docker inspect -f '{{.State.Status}}' '$2' 2>/dev/null || echo absent"
}

# candump -L: «(t) if id#data». Команда VESC — старший байт id: 0..8 — команда на мотор, 9 и выше — статус; порог тот
# же, что в speed/can_watch.py. mawk strtonum не знает, поэтому hex считает python.
vesc_command_frames() {
    "${PYTHON:-python3}" -c '
import sys
n = 0
for line in sys.stdin:
    ident = next((p for p in line.split() if "#" in p), "")
    if not ident:
        continue
    try:
        cmd = (int(ident.split("#", 1)[0], 16) >> 8) & 0xFF
    except ValueError:
        continue
    if cmd < 9:
        n += 1
print(n)
'
}

stand_locked() {
    local lock
    lock=$(rsh "$HIL_MAIN_HOST" "test -e '$HIL_LOCK' && echo locked || echo free") || fail "нет ssh до $HIL_MAIN_HOST"
    [ "$lock" = "locked" ] || fail "замка $HIL_LOCK на Main нет — стенд не поднят (scripts/hil/hil.sh on)"
}

stand_isolation() {
    local can_secs="$1" control gazebo graph managers subscribers sample commands
    control=$(container_state "$HIL_MAIN_HOST" ros2-control) || fail "нет ssh до $HIL_MAIN_HOST, состояние ros2-control не проверено"
    case "$control" in
        exited | absent) ;;
        running*) fail "боевой ros2-control работает ($control) — команда ушла бы на моторы" ;;
        *) fail "состояние ros2-control не доказано ($control)" ;;
    esac

    gazebo=$(container_state "$HIL_SANDBOX_HOST" "$GZ") || fail "нет ssh до $HIL_SANDBOX_HOST, gazebo не проверен"
    [ "$gazebo" = "running" ] || fail "gazebo не работает ($gazebo) — контроллер сима не единственный"

    graph=$(rsh "$HIL_SANDBOX_HOST" \
        "docker exec '$GZ' $SIM_TOOL ros2 topic info '$CMD_VEL_DRIVE' --verbose 2>/dev/null; echo CM_MARK; docker exec '$GZ' $SIM_TOOL ros2 node list 2>/dev/null" \
        ) || fail "проба графа gazebo не ответила"
    managers=$(printf '%s\n' "$graph" | awk '/^CM_MARK$/{p=1;next} p && $0=="/controller_manager"{n++} END{print n+0}')
    [ "$managers" = "1" ] || fail "/controller_manager в графе: $managers (ждали 1, иначе боевой контроллер ещё здесь)"
    subscribers=$(printf '%s\n' "$graph" | sed -n '1,/^CM_MARK$/p' | awk '/Subscription count:/{print $3; exit}')
    [ "$subscribers" = "1" ] || fail "$CMD_VEL_DRIVE подписчиков: ${subscribers:-нет} (ждали 1)"

    # Только чтение. Кадров нет — ноль команд не доказан: шина молчит и при выдернутом адаптере.
    sample=$(rsh "$HIL_MAIN_HOST" "timeout '$can_secs' candump -t a -L can0 2>/dev/null || true") \
        || fail "can0 не прочитан (ssh до $HIL_MAIN_HOST не ответил)"
    [ -n "$sample" ] || fail "can0 пуст за $can_secs с — ноль команд VESC не доказан"
    commands=$(printf '%s\n' "$sample" | vesc_command_frames)
    [ "$commands" = "0" ] || fail "на can0 $commands командных кадров VESC (команда 0..8) — команд не шлю"
    log "изоляция есть: ros2-control $control, gazebo running, /controller_manager 1, подписчик команд 1, VESC команд 0"
}
