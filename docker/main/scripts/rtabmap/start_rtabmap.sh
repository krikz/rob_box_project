#!/bin/bash
# Wrapper для запуска LiDAR-only rtabmap на Main Pi.

source /opt/ros/lyrical/setup.bash

# USE_SIM_TIME=true только в профиле docker/sim (Gazebo): use_sim_time:=true
# дописывается ПОСЛЕ аргументов compose и перекрывает их use_sim_time:=false.
# На роботе массив пустой.
source /ros_scripts/use_sim_time.sh

# ── Режим старта: localization (робот) | mapping (только профиль docker/sim) ──
# RTABMAP_START_MODE ставит только docker/sim/compose.yaml (SIM_RTABMAP_MODE).
# На роботе переменной нет → localization, команда та же, что раньше
# (tests/unit/docker/test_main_scripts_use_sim_time.py). mapping — как StartMapping
# с new_location=true (rob_box_mcp_tools/tools/mapping.py): localization:=false
# (Mem/IncrementalMemory=true) и пустая база (--delete_db_on_start).
#
# Базу стирает только первый старт контейнера (#5341). Перезапуск того же контейнера — сторож процессов уронил
# скрипт, `docker start` после остановки — приходит с тем же окружением и стёр бы карту идущей съёмки (стенд HIL
# 09.12.2026: 637 узлов). Метка первого старта лежит в файловой системе контейнера, не на томе карт: новый
# контейнер (`compose up --force-recreate`, `hil.sh on`) её не видит и начинает карту заново.
RTABMAP_START_MODE="${RTABMAP_START_MODE:-localization}"
MAPPING_STARTED_MARK="${RTABMAP_MAPPING_STARTED_MARK:-/var/tmp/rtabmap_mapping_started}"
case "$RTABMAP_START_MODE" in
    localization) MODE_LAUNCH_ARGS=("localization:=true") ;;
    mapping)
        if [ "$USE_SIM_TIME" != "true" ]; then
            # Стереть боевую карту стартом контейнера нельзя: mapping — только в симе.
            echo "❌ ОШИБКА: RTABMAP_START_MODE=mapping допустим только с USE_SIM_TIME=true (сим)" >&2
            exit 1
        fi
        if [ -e "$MAPPING_STARTED_MARK" ]; then
            MODE_LAUNCH_ARGS=("localization:=false")
            echo "[start_rtabmap.sh] контейнер перезапущен в mapping: база съёмки не стирается (метка $MAPPING_STARTED_MARK)"
        else
            MODE_LAUNCH_ARGS=("localization:=false" "args:=--delete_db_on_start")
        fi
        ;;
    *)
        echo "❌ ОШИБКА: RTABMAP_START_MODE='$RTABMAP_START_MODE' — допустимо localization или mapping" >&2
        exit 1
        ;;
esac

# ── Mapping Lifecycle: always start in localization mode ───────────────────
# На роботе rtabmap ВСЕГДА стартует в localization:=true.
#
# Причина удаления state file: mapping_state.json на Main Pi — отдельный volume
# от Vision Pi. MCP tools пишут файл на Vision Pi, а start_rtabmap.sh читал
# другой файл на Main Pi — стейт расходился и вызывал краши.
#
# Переключение в mapping mode происходит через ROS2 сервис set_mode_mapping,
# который вызывает StartMappingTool после старта rtabmap. Это надёжнее чем
# читать stale файл при старте контейнера.
echo "[start_rtabmap.sh] Starting in $RTABMAP_START_MODE mode (robot: always localization)"

# Patch rtabmap.launch.py to inject explicit LiDAR-only ROS2 parameters.
python3 /scripts/patch_rtabmap_launch.py || echo "[start_rtabmap.sh] WARN: patch_rtabmap_launch.py failed"

# ── IMU (решение Шифу 04.11) ────────────────────────────────────────────────
# RTABMAP_IMU_TOPIC задаёт docker-compose.yaml: по умолчанию пусто (IMU выключен);
# включение — RTABMAP_IMU_TOPIC=/imu/data (выход imu_filter_madgwick, сервис imu-filter).
#   * включено: wait_imu_to_init:=true — без него icp_odometry на IMU даже не
#     подписывается (замер в симе 04.11: подписчик /imu/data только /rtabmap/rtabmap,
#     а там IMU нужен лишь для гравитации, и та выключена Optimizer/GravitySigma=0).
#     Цена: пока нет ни одного сообщения IMU, ICP-одометрия не стартует.
#   * пусто (по умолчанию): IMU выключен, как до 04.11 — мёртвое имя /camera/imu/data и
#     wait_imu_to_init:=false. Пустой imu_topic:= не передаём: пустой remap роняет узел.
if [ -n "${RTABMAP_IMU_TOPIC:-}" ]; then
    IMU_ARGS=("imu_topic:=$RTABMAP_IMU_TOPIC" "wait_imu_to_init:=true")
    echo "[start_rtabmap.sh] IMU on: ${IMU_ARGS[*]}"
else
    IMU_ARGS=("imu_topic:=/camera/imu/data" "wait_imu_to_init:=false")
    echo "[start_rtabmap.sh] IMU off (RTABMAP_IMU_TOPIC пуст): ${IMU_ARGS[*]}"
fi

# ── Журнал узла одометрии (#5361) ────────────────────────────────────────────
# На INFO icp_odometry печатает «Odom: ratio=… delay=…» на каждый скан: 104 из 116 КБ журнала контейнера в минуту,
# 150 МБ в сутки на карту памяти (робот, 10.12.2026). По умолчанию — warn. info возвращают, когда задержки одометрии
# разбирают по журналу (#5317): RTABMAP_ODOM_LOG_LEVEL=info в окружении сервиса. Неизвестное значение launch принял
# бы молча и оставил узел без журнала вовсе — поэтому сверяем здесь.
ODOM_LOG_LEVEL="${RTABMAP_ODOM_LOG_LEVEL:-warn}"
case "$ODOM_LOG_LEVEL" in
    debug | info | warn | error) ;;
    *)
        echo "[start_rtabmap.sh] WARN: RTABMAP_ODOM_LOG_LEVEL='$ODOM_LOG_LEVEL' — не уровень журнала, беру warn" >&2
        ODOM_LOG_LEVEL=warn
        ;;
esac
ODOM_LOG_ARGS=("odom_log_level:=$ODOM_LOG_LEVEL")

# ── Вес метки-ориентира в графе (#4346, #5729) ──────────────────────────────
# Launch-аргументы tag_linear_variance и tag_angular_variance → landmark_linear_variance и
# landmark_angular_variance узла rtabmap. Умолчания rtabmap.launch.py — 0.0001 м² (σ = 1 см) и 9999
# (ориентация метки не используется).
#   RTABMAP_SIM_TAG_LINEAR_VARIANCE  м², ставит только docker/sim (SIM_TAG_LINEAR_VARIANCE); на роботе
#                                    переменной нет, команда прежняя.
#   RTABMAP_TAG_ANGULAR_VARIANCE     рад², робот и сим; пусто — умолчание launch (9999), команда прежняя.
#                                    В compose робота и сима умолчание — 0.03.
# С 9999 RTAB-Map 0.25.2 в localization поворачивает позу робота вокруг единственной метки в кадре: стенд
# 09.12.2026 — 2.62 м и 79° после переноса; живой робот 14.12.2026 — 168 скачков на 11–25° за 11 ч стоянки
# (#5729). С 0.03 рад² на стенде метки работают. Карта, снятая при 9999, с 0.03 в localization проверена на
# роботе 14.12.2026: поза сходится со сканом лидара (98 % лучей против 48 % при 9999), отказов привязки нет.
# Толчок у скачков — перевёрнутый кадр метки (ложное решение позы плоской метки, 17–19°): конечный вес делает
# скачок меньше (9–13°), убирает его проверка позы в заслонке меток. Новую карту снимать уже с 0.03.
TAG_ARGS=()
if [ -n "${RTABMAP_SIM_TAG_LINEAR_VARIANCE:-}" ]; then
    if [ "$USE_SIM_TIME" != "true" ]; then
        echo "❌ ОШИБКА: RTABMAP_SIM_TAG_LINEAR_VARIANCE допустим только с USE_SIM_TIME=true (сим)" >&2
        exit 1
    fi
    if ! [[ "$RTABMAP_SIM_TAG_LINEAR_VARIANCE" =~ ^[0-9]+([.][0-9]+)?([eE][-+]?[0-9]+)?$ ]]; then
        echo "❌ ОШИБКА: RTABMAP_SIM_TAG_LINEAR_VARIANCE='$RTABMAP_SIM_TAG_LINEAR_VARIANCE' — нужно число" >&2
        exit 1
    fi
    TAG_ARGS=("tag_linear_variance:=$RTABMAP_SIM_TAG_LINEAR_VARIANCE")
    echo "[start_rtabmap.sh] Sim tag variance: ${TAG_ARGS[*]}"
fi
if [ -n "${RTABMAP_TAG_ANGULAR_VARIANCE:-}" ]; then
    # Число больше нуля: с нулевой дисперсией вес связи в графе бесконечен.
    if ! [[ "$RTABMAP_TAG_ANGULAR_VARIANCE" =~ ^[0-9]+([.][0-9]+)?([eE][-+]?[0-9]+)?$ ]] ||
        [[ "$RTABMAP_TAG_ANGULAR_VARIANCE" =~ ^0*([.]0*)?([eE][-+]?[0-9]+)?$ ]]; then
        echo "❌ ОШИБКА: RTABMAP_TAG_ANGULAR_VARIANCE='$RTABMAP_TAG_ANGULAR_VARIANCE' — нужно число больше нуля (рад²)" >&2
        exit 1
    fi
    TAG_ARGS+=("tag_angular_variance:=$RTABMAP_TAG_ANGULAR_VARIANCE")
    echo "[start_rtabmap.sh] Tag angular variance: tag_angular_variance:=$RTABMAP_TAG_ANGULAR_VARIANCE"
fi

# ── Последняя загруженная база (#4346) ──────────────────────────────────────
# В команде сервиса всегда database_path:=/maps/rtabmap.db. Базу на ходу меняет сервис load_database
# (тулы start_mapping и load_map), и после перезапуска контейнера узел поднял бы базу из compose, а не ту,
# в которой работал. Какая база загружена, узел сообщает только в журнале — его читает active_db.py record
# (ниже, на выводе launch) и пишет путь в файл состояния на томе карт. Здесь этот путь подставляется в
# команду, если база на месте. Только для localization: mapping в симе стартует с --delete_db_on_start,
# и подставлять туда базу места значило бы стереть её.
ACTIVE_DB_STATE="${RTABMAP_ACTIVE_DB_STATE:-/maps/.active_db}"
LAUNCH_ARGS=("$@")
if [ "$RTABMAP_START_MODE" = "localization" ]; then
    for index in "${!LAUNCH_ARGS[@]}"; do
        case "${LAUNCH_ARGS[index]}" in
            database_path:=*)
                compose_db="${LAUNCH_ARGS[index]#database_path:=}"
                active_db="$(python3 /scripts/active_db.py resolve --state "$ACTIVE_DB_STATE" --default "$compose_db")"
                # Ответ проверяется ещё раз здесь: в команду узла идёт только путь базы на томе карт.
                if [[ "$active_db" =~ ^/maps/[A-Za-z0-9_./-]+\.db$ && "$active_db" != *..* \
                    && "$active_db" != "$compose_db" ]]; then
                    echo "[start_rtabmap.sh] база с прошлого запуска: $active_db (в команде сервиса: $compose_db)"
                    LAUNCH_ARGS[index]="database_path:=$active_db"
                fi
                ;;
        esac
    done
fi

# ── Поза после обрыва питания (#5323) ───────────────────────────────────────
# Узел пишет последнюю позу в базу только при своём закрытии: после обрыва питания он поднялся бы там, где его
# в последний раз остановили штатно. pose_keeper.py в работе пишет позу в файл рядом с картой (узел сторожа
# запускается ниже, рядом с launch). Здесь, до запуска узла: если записи можно верить — файл базы с момента
# записи не менялся, то есть узел был оборван, — поза уходит узлу аргументом launch initial_pose, и он с первого
# обновления стоит где надо. Позже, через тему, было бы хуже: пока узел стоит в старой позе, Nav2 рисует
# препятствия в глобальной карте стоимости не там. Ответ проверяется ещё раз: в команду идут только шесть чисел.
POSE_STATE="${RTABMAP_POSE_STATE:-/maps/.last_pose.json}"
POSE_KEEPER_ARGS=(--state "$POSE_STATE" --start-mode "$RTABMAP_START_MODE" --active-db-state "$ACTIVE_DB_STATE")
for launch_arg in "${LAUNCH_ARGS[@]}"; do
    case "$launch_arg" in
        database_path:=*) POSE_KEEPER_ARGS+=(--default-db "${launch_arg#database_path:=}") ;;
    esac
done
if [ "$RTABMAP_START_MODE" = "localization" ]; then
    start_pose="$(python3 /scripts/pose_keeper.py start-pose "${POSE_KEEPER_ARGS[@]}")"
    start_pose_format='^-?[0-9]+\.[0-9]+( -?[0-9]+\.[0-9]+){5}$'
    if [[ "$start_pose" =~ $start_pose_format ]]; then
        echo "[start_rtabmap.sh] узел был оборван — начальная поза из записи сторожа: $start_pose"
        LAUNCH_ARGS+=("initial_pose:=$start_pose")
    fi
fi

# ── Заслонка меток (#5404) ───────────────────────────────────────────────────
# В режиме съёмки узел с меткой rtabmap оставляет в карте всегда, как бы мало робот ни сдвинулся: стоянка в виду
# метки — узел в секунду (живой робот, 10.12.2026: 223 узла за 243 с из одной точки). Обнаружения меток идут в
# узел через заслонку в узле сторожа позы (tag_gate.py): в съёмке — окнами, по окну на порог сдвига, в
# localization — все. Узел подписывается на выход заслонки, только когда она точно запустится: иначе меток он не
# увидел бы вовсе. Поэтому проверка — здесь, до launch; не прошла — команда прежняя, узел слушает детектор сам.
# RTABMAP_TAG_GATE=off — то же по воле оператора (сравнение на стенде, запасной выход на роботе).
# Стоит после start-pose: ключи заслонки понимают только команды supervise и run сторожа.
# Имя темы — не /rtabmap/tag_detections (#5462): узел rtabmap подписан и на устаревшее имя входа tag_detections,
# в его пространстве имён это та самая тема. Заслонка, пишущая в неё, кормила узел дважды — через новый вход
# apriltag/detections (launch переназначает его на tag_topic) и через устаревший, с WARN «"tag_detections" input
# topic name for apriltag_msgs is deprecated» в журнале.
TAG_GATE_TOPIC=/rtabmap/apriltag/detections
case "${RTABMAP_TAG_POSE_CHECK:-on}" in
    on | off) ;;
    *)
        echo "❌ ОШИБКА: RTABMAP_TAG_POSE_CHECK='$RTABMAP_TAG_POSE_CHECK' — допустимо on или off" >&2
        exit 1
        ;;
esac
case "${RTABMAP_TAG_GATE:-on}" in
    on)
        if python3 /scripts/pose_keeper.py selftest --tag-gate >/dev/null 2>&1; then
            tag_gate_on=false
            for index in "${!LAUNCH_ARGS[@]}"; do
                case "${LAUNCH_ARGS[index]}" in
                    tag_topic:=*)
                        POSE_KEEPER_ARGS+=(--tags-in "${LAUNCH_ARGS[index]#tag_topic:=}" --tags-out "$TAG_GATE_TOPIC")
                        LAUNCH_ARGS[index]="tag_topic:=$TAG_GATE_TOPIC"
                        tag_gate_on=true
                        echo "[start_rtabmap.sh] заслонка меток: узел слушает $TAG_GATE_TOPIC, детектор — через узел сторожа"
                        ;;
                esac
            done
            # Сдвиг робота заслонка меряет по той же одометрии, что и узел: тема — из его же команды.
            if [ "$tag_gate_on" = true ]; then
                for launch_arg in "${LAUNCH_ARGS[@]}"; do
                    case "$launch_arg" in
                        odom_topic:=*) POSE_KEEPER_ARGS+=(--tags-odom "${launch_arg#odom_topic:=}") ;;
                    esac
                done
                # Проверка позы метки (#5729): кадр, где детектор отдал метку перевёрнутой, в узел не идёт.
                # RTABMAP_TAG_POSE_CHECK=off — заслонка без неё, как до #5729 (сравнение, запасной выход).
                if [ "${RTABMAP_TAG_POSE_CHECK:-on}" = off ]; then
                    POSE_KEEPER_ARGS+=(--tags-pose-check off)
                    echo "[start_rtabmap.sh] проверка позы метки выключена (RTABMAP_TAG_POSE_CHECK=off)"
                fi
                # Ориентиры графа (#6760): по умолчанию метки 0–99 (стены), потолок 100+ в граф не идёт —
                # tag_gate.LANDMARK_TAG_IDS. RTABMAP_TAG_IDS — другой набор («0-99,150», «all»).
                if [ -n "${RTABMAP_TAG_IDS:-}" ]; then
                    POSE_KEEPER_ARGS+=(--tags-ids "$RTABMAP_TAG_IDS")
                    echo "[start_rtabmap.sh] ориентиры карты — метки $RTABMAP_TAG_IDS (RTABMAP_TAG_IDS)"
                fi
            fi
        else
            echo "[start_rtabmap.sh] WARN: заслонка меток не запускается — узел слушает детектор сам, стоянка у метки в съёмке плодит узлы" >&2
        fi
        ;;
    off)
        echo "[start_rtabmap.sh] заслонка меток выключена (RTABMAP_TAG_GATE=off): узел слушает детектор сам"
        ;;
    *)
        echo "❌ ОШИБКА: RTABMAP_TAG_GATE='$RTABMAP_TAG_GATE' — допустимо on или off" >&2
        exit 1
        ;;
esac

# ── База, которую узел не успел закрыть (#5397) ──────────────────────────────
# Оборванная съёмка (кнопка питания, KILL) оставляет связи графа в базе односторонними — от нового узла к
# старому; обратные строки узел дописывает, когда закрывает съёмку. По такой базе продолжение съёмки теряет
# почти весь граф (стенд HIL 10.12.2026: 4 узла из 65), а после обрыва при продолжении карты узел поднимает
# старый кэш графа (32 узла из 64). repair_unclosed_db.py дописывает обратные строки и сбрасывает кэш; базу,
# закрытую штатно, он на запись не открывает. Стоит ПОСЛЕ решения сторожа о позе: починка меняет файл базы,
# а сторож сверяет его отметку. Сбой починки старту не мешает: без неё узел работает как раньше.
#
# По той же причине запись сторожа после починки переносится на новую отметку файла (restamp): позу в базе
# починка не трогает, запись верна, но с прежней отметкой ей не поверили бы на следующем старте. Сторож пишет
# позу заново только с первым обновлением узла (робот, 10.12.2026: через 16 с после починки) — обрыв питания
# в этом окне вернул бы робота в позу из базы. Переносится только запись, которой сторож верил перед починкой:
# отметка берётся прямо перед ней (stamp), и restamp сверяет с ней запись.
if [ "$RTABMAP_START_MODE" = "localization" ]; then
    for launch_arg in "${LAUNCH_ARGS[@]}"; do
        case "$launch_arg" in
            database_path:=*)
                repair_db="${launch_arg#database_path:=}"
                stamp_before="$(python3 /scripts/pose_keeper.py stamp "$repair_db" 2>/dev/null)"
                python3 /scripts/repair_unclosed_db.py repair "$repair_db" \
                    || echo "[start_rtabmap.sh] WARN: repair_unclosed_db.py: база не достроена, узел стартует с ней как есть" >&2
                python3 /scripts/pose_keeper.py restamp --state "$POSE_STATE" --db "$repair_db" --was "$stamp_before" \
                    || echo "[start_rtabmap.sh] WARN: pose_keeper.py restamp: запись позы не перенесена" >&2
                ;;
        esac
    done
fi

echo "[start_rtabmap.sh] Launching with ${MODE_LAUNCH_ARGS[*]}: ${LAUNCH_ARGS[*]}"

# ── Штатная остановка (#5312) ───────────────────────────────────────────────
# Узел rtabmap пишет в базу хвост карты и последнюю позу только при своём закрытии. ros2 launch (Humble)
# гасит узлы по SIGINT и только по нему: SIGTERM он не ловит, и узлы погибали от SIGKILL при выходе
# контейнера — последняя поза в базу не попадала никогда, после перезапуска rtabmap ставил робота туда,
# где закончили съёмку карты. Сроки launch: через sigterm_timeout после SIGINT он шлёт узлу SIGTERM
# (у rtabmap обработчики к этому времени сняты — запись оборвётся), ещё через sigkill_timeout — SIGKILL.
# RTABMAP_STOP_SAVE_S — запас на запись большой карты. stop_grace_period сервиса rtabmap
# (docker-compose.yaml) обязан быть больше суммы сроков: tests/unit/docker/test_rtabmap_graceful_stop.py.
RTABMAP_STOP_SAVE_S=120
RTABMAP_STOP_KILL_S=10
STOP_LAUNCH_ARGS=("sigterm_timeout:=$RTABMAP_STOP_SAVE_S" "sigkill_timeout:=$RTABMAP_STOP_KILL_S")

# ── Сторож процессов (#5255) ────────────────────────────────────────────────
# ros2 launch переживает смерть своего узла: 28.11.2026 icp_odometry упал на утверждении
# апстрима, а контейнер девять суток оставался Up без одометрии. Поэтому launch идёт в
# фоне, рядом — сторож обязательных процессов (читает /proc, ROS-узел не создаёт).
# Выходит первый из двух — останавливаем второго и выходим: `restart: unless-stopped` поднимает
# контейнер заново. Тот же список процессов — в healthcheck сервиса rtabmap
# (docker-compose.yaml); их согласие держит tests/unit/docker/test_rtabmap_process_guard.py.
REQUIRED_PROCESSES=(rtabmap)
for launch_arg in "${LAUNCH_ARGS[@]}"; do
    if [ "$launch_arg" = "icp_odometry:=true" ]; then
        REQUIRED_PROCESSES+=(icp_odometry)
    fi
done

# ── Поправка icp_odom → odom «сейчас + δ» (#6302) ──────────────────────────
# Nav2 1.5 (Lyrical) ждёт звено icp_odom → odom на штамп позы робота до transform_tolerance, а icp_odometry шлёт его
# со штампом скана — с отставанием одометрии (0,07–0,64 с на роботе, #5315): контур управления в симе шёл 4,7 Гц
# вместо 20. С publish_tf_odom:=false в команде сервиса звено шлёт odom_tf_ahead.py — та же поправка со штампом
# «сейчас + δ», а при мёртвой одометрии молчит (описание — в самом скрипте). Он обязательный процесс: без него нет
# звена, без звена нет навигации, поэтому его ждут сторож процессов и healthcheck сервиса.
TF_AHEAD_ARGS=()
TF_AHEAD=""
for launch_arg in "${LAUNCH_ARGS[@]}"; do
    case "$launch_arg" in
        publish_tf_odom:=false) TF_AHEAD=1 ;;
        odom_topic:=*) TF_AHEAD_ARGS+=(--odom-topic "${launch_arg#odom_topic:=}") ;;
        odom_guess_frame_id:=*) TF_AHEAD_ARGS+=(--guess-frame "${launch_arg#odom_guess_frame_id:=}") ;;
    esac
done
if [ -n "$TF_AHEAD" ]; then
    REQUIRED_PROCESSES+=(odom_tf_ahead)
fi
# Позу колёс узел берёт из колёсной одометрии, а не из всего /tf (≈120 сообщений в секунду на роботе; 4.1 второго
# захода 20.12: узел ел 19 % ядра Main Pi). RTABMAP_WHEEL_ODOM_TOPIC=off — как у сторожа позы ниже: звенья из /tf.
case "${RTABMAP_WHEEL_ODOM_TOPIC:-/diff_drive_controller/odom}" in
    off) TF_AHEAD_ARGS+=(--wheel-odom-topic "") ;;
    *) TF_AHEAD_ARGS+=(--wheel-odom-topic "${RTABMAP_WHEEL_ODOM_TOPIC:-/diff_drive_controller/odom}") ;;
esac

# Вывод launch идёт через active_db.py record: строки дальше как есть, путь подтверждённой загрузки — в
# файл состояния. Только stdout: узлы пишут через launch именно туда. Подстановка процесса, а не конвейер:
# $! остаётся PID самого launch — его ждёт wait -n и ему уходит SIGINT. Скрипт не запускается (старый
# чекаут, ошибка в файле) — launch идёт без записи: без неё робот работает, без launch — нет.
# env --default-signal=INT: фоновой задаче неинтерактивный bash ставит SIGINT в «игнорировать», и launch,
# унаследовав это, сигнала остановки не услышал бы. env возвращает действие по умолчанию и делает exec.
if [ "$RTABMAP_START_MODE" = "mapping" ] && ! : >"$MAPPING_STARTED_MARK"; then
    echo "[start_rtabmap.sh] WARN: метка $MAPPING_STARTED_MARK не ставится — перезапуск контейнера сотрёт карту съёмки" >&2
fi
LAUNCH_COMMAND=(
    env --default-signal=INT
    "${LAUNCH_ARGS[@]}" "${IMU_ARGS[@]}" "${MODE_LAUNCH_ARGS[@]}" "${TAG_ARGS[@]}" "${SIM_TIME_LAUNCH_ARGS[@]}"
    "${STOP_LAUNCH_ARGS[@]}" "${ODOM_LOG_ARGS[@]}"
)
if python3 /scripts/active_db.py selftest >/dev/null 2>&1; then
    "${LAUNCH_COMMAND[@]}" > >(python3 /scripts/active_db.py record --state "$ACTIVE_DB_STATE") &
else
    echo "[start_rtabmap.sh] WARN: active_db.py не запускается — загруженная база не запоминается" >&2
    "${LAUNCH_COMMAND[@]}" &
fi
LAUNCH_PID=$!
TF_AHEAD_PID=""
if [ -n "$TF_AHEAD" ]; then
    if [ "${#SIM_TIME_ROS_ARGS[@]}" -gt 0 ]; then
        TF_AHEAD_ARGS+=(--ros-args "${SIM_TIME_ROS_ARGS[@]}")
    fi
    # Своя сессия zenoh — свой файл конфига: общий файл launch wrapper не перезаписывает. exec в wrapper — $! = узел.
    ZENOH_SESSION_CONFIG_OUT=/tmp/zenoh_session_config_odom_tf_ahead.json5 \
        /ros_scripts/ros_with_namespace.sh python3 /scripts/odom_tf_ahead.py run "${TF_AHEAD_ARGS[@]}" &
    TF_AHEAD_PID=$!
fi
python3 /ros_scripts/process_guard.py run "${REQUIRED_PROCESSES[@]}" &
GUARD_PID=$!

# ── Узел сторожа позы (#5323) ───────────────────────────────────────────────
# Пишет позу в файл рядом с картой, пока rtabmap работает (что с записью делается на старте — выше, у
# initial_pose). Если узел всё же поднялся не в записанной позе, отдаёт её через /rtabmap/initialpose.
# supervise — обвязка: держит узел сторожа живым. Обязательным процессом сторож не считается: без него rtabmap
# работает как раньше, и перезапускать из-за него контейнер незачем. Запуск — после launch и сторожа процессов:
# выше $! должен остаться их PID.
# Счисление по колёсам (#5379): на старте сторож сдвигает записанную позу на то, что колёсная одометрия насчитала,
# пока узел не работал. RTABMAP_WHEEL_ODOM_TOPIC - её тема; off - без счисления (запасной выход на роботе).
# Ключ понимают только supervise и run, поэтому он добавляется после start-pose.
case "${RTABMAP_WHEEL_ODOM_TOPIC:-/diff_drive_controller/odom}" in
    off) POSE_KEEPER_ARGS+=(--wheel-odom-topic "") ;;
    *) POSE_KEEPER_ARGS+=(--wheel-odom-topic "${RTABMAP_WHEEL_ODOM_TOPIC:-/diff_drive_controller/odom}") ;;
esac
# Сцепление колёс (#5379): счислению сторож верит, только пока колёсная одометрия сходится с лидарной - той, по
# которой работает узел (odom_topic из команды сервиса; без ключа сторож берёт /odom). На подставках колёса крутятся,
# а робот стоит: без сверки перезапуск узла сдвинул бы его позу на путь, которого не было.
for launch_arg in "${LAUNCH_ARGS[@]}"; do
    case "$launch_arg" in
        odom_topic:=*) POSE_KEEPER_ARGS+=(--lidar-odom-topic "${launch_arg#odom_topic:=}") ;;
    esac
done
if [ "${#SIM_TIME_ROS_ARGS[@]}" -gt 0 ]; then
    POSE_KEEPER_ARGS+=(--ros-args "${SIM_TIME_ROS_ARGS[@]}")
fi
POSE_KEEPER_PID=""
if python3 /scripts/pose_keeper.py selftest >/dev/null 2>&1; then
    # Узлу сторожа — своя сессия zenoh с малым пулом приёма (#4307). С пулом 16 МБ на линк он держал около 130 МБ
    # памяти ради одного сообщения в секунду: замер на роботе — RSS 136 МБ. С #5242 малый пул — общее умолчание;
    # значение названо явно, чтобы сторож не зависел от настройки контейнера rtabmap.
    # Общий wrapper пишет конфиг сессии в отдельный файл и делает exec: $! остаётся PID обвязки.
    ZENOH_RX_BUFFER_SIZE=65535 ZENOH_SESSION_CONFIG_OUT=/tmp/zenoh_session_config_pose_keeper.json5 \
        /ros_scripts/ros_with_namespace.sh python3 /scripts/pose_keeper.py supervise "${POSE_KEEPER_ARGS[@]}" &
    POSE_KEEPER_PID=$!
else
    echo "[start_rtabmap.sh] WARN: pose_keeper.py не запускается — после обрыва питания поза не восстановится" >&2
fi

# Остановить launch штатно и дождаться его: он выходит, когда rtabmap дописал базу. Сторож гасится первым —
# icp_odometry выходит раньше rtabmap, и сторож принял бы это за отказ. Таймер — на случай, когда launch
# не выходит и после собственных сроков: тогда SIGKILL, иначе перезапуск по отказу узла ждал бы вечно.
# Таймер — один процесс sleep, а не подоболочка: после kill от него не остаётся сироты. Сторож позы гасится
# тут же и без ожидания: его запись — файл целиком через rename, оборвать её нельзя.
stop_launch() {
    local limit=$((RTABMAP_STOP_SAVE_S + RTABMAP_STOP_KILL_S + 10)) timer_pid finished=""
    kill -TERM "$GUARD_PID" 2>/dev/null
    if [ -n "$POSE_KEEPER_PID" ]; then
        kill -TERM "$POSE_KEEPER_PID" 2>/dev/null
    fi
    # Поправку больше никто не ждёт: узел выходит по SIGTERM сам, без ожидания (записывать ему нечего).
    if [ -n "$TF_AHEAD_PID" ]; then
        kill -TERM "$TF_AHEAD_PID" 2>/dev/null
    fi
    # Launch уже вышел сам (упали все его узлы, ошибка в аргументах), и основной wait забрал его статус: ждать
    # некого. Без этой проверки wait ниже остался бы с одним таймером, и контейнер без узлов стоял бы весь срок
    # записи базы: робот, 10.12.2026 — 140 с без локализации (#5355).
    if ! kill -0 "$LAUNCH_PID" 2>/dev/null; then
        return 0
    fi
    kill -INT "$LAUNCH_PID" 2>/dev/null
    sleep "$limit" &
    timer_pid=$!
    # Кто вышел первым — launch или таймер: wait -p (bash 5.1+) пишет его PID в finished.
    wait -n -p finished "$LAUNCH_PID" "$timer_pid" 2>/dev/null
    if [ "$finished" = "$timer_pid" ]; then
        echo "[start_rtabmap.sh] launch не вышел за $limit с после SIGINT — SIGKILL" >&2
        kill -KILL "$LAUNCH_PID" 2>/dev/null
    fi
    kill -TERM "$timer_pid" 2>/dev/null
    wait "$LAUNCH_PID" 2>/dev/null
}

# docker stop шлёт SIGTERM нам (PID 1): без обработчика ядро его PID 1 не доставит, ждали бы SIGKILL.
trap 'echo "[start_rtabmap.sh] остановка: SIGINT в launch, жду запись базы" >&2; stop_launch; exit 143' TERM INT

# Любой выход, включая 0 у launch, — повод перезапуска контейнера.
wait -n "$LAUNCH_PID" "$GUARD_PID"
STATUS=$?
echo "[start_rtabmap.sh] launch или сторож процессов завершились (код $STATUS), перезапуск контейнера" >&2
stop_launch
exit "$STATUS"
