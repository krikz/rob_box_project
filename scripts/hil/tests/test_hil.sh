#!/usr/bin/env bash
# Регресс-тест scripts/hil/hil.sh и замка HIL в деплое (эпик #4371).
#
# Ни робота, ни docker не нужно: ssh и docker подменены фейками в PATH.
# Фейковый ssh выполняет «удалённую» команду локально (в том же фейковом docker),
# поэтому проверяется настоящий путь hil.sh → ssh → remote_pi.sh → docker.
#
# Что проверяется:
#   1. bash -n всех скриптов HIL;
#   2. hil.sh не трогает боевые пути: HIL_MAPS_DIR = ./maps Main Pi, /maps, /data,
#      относительный путь — отказ ДО первого ssh; в командах `on` нет /data и
#      боевого ./maps, карта rtabmap — HIL_MAPS_DIR;
#   3. on: замок → stop ros2-control/lslidar → stop oak-d/ceiling-camera и узлов зрения
#      vision-hailo/vision-face (#5412) → пересоздание шести сервисов с compose.hil.yaml и
#      --no-deps → сим; ID робота из .env Main Pi; Zenoh-endpoint'ы с #iface;
#   3b. линк песочница ↔ робот (#5270): пустой HIL_SANDBOX_IFACE остаётся пустым (endpoint'ы без
#      #iface); интерфейс без несущей, без адреса или отсутствующий — отказ ДО замка; сим-образ не
#      видит /robot_state_publisher робота — отказ после замка и ДО остановки моторов: замок снят,
#      пробный роутер погашен, на Pi ничего не менялось;
#   4. on при существующем замке — отказ, моторы не трогаются;
#   5. on, если в графе два /controller_manager — сим гасится, выход 1;
#   5b. on, если у /diff_drive_controller/cmd_vel (команды контроллера, TwistStamped) два подписчика
#      или у /diff_drive_controller/cmd_vel_unstamped (выход twist_mux) не ровно один штамповщик
#      twist_stamper (§5.1, Lyrical #6302) — сим гасится, выход 1;
#   5c. таймаут /controller_manager (#5138): три разные причины и сырьё в выводе —
#      (а) контейнер перезапускался, (б) жив, но нет ни /clock, ни /sim/ground_truth/odom,
#      (в) модель есть (/clock и ground_truth), а /diff_drive_controller/odom нет.
#      Голого /odom в симе нет — фейк его не кормит, иначе тест проверяет фикстуру, не граф.
#   5d. проба не ответила / контейнер не стартовал / compose завис на Creating —
#      у каждой своя строка; после отказа гейта робот возвращён в бой, на успехе off не звался;
#   5e. текст длиннее буфера конвейера (#5387): список из 6002 тем даёт гейту ту же причину,
#      wait_log находит первую строку журнала в 360 КБ, в hil.sh и hil/checks нет «printf | grep -q»;
#   5f. контроллеры сима (#5295): гейт не объявляет «HIL включён», пока joint_state_broadcaster и
#      diff_drive_controller не active; выключенный включается сам; не включился или проба молчит —
#      отказ, робот возвращён в бой;
#   6b. образы возврата (#5325): pin пишет ссылку, с которой контейнер создан (тег или digest), и пометку
#      замка; off берёт закрепление своего on и не закрепляет заново по HIL-контейнерам; чужая пометка —
#      закрепление по тому, что стоит;
#   6. off: сим гаснет ДО возврата ros2-control; замок снимается последним из шагов возврата;
#   6c. роутеры zenoh после off (#5242): скрипт перезапуска доставлен на плату и зовётся на трёх платах ПОСЛЕ
#      снятия замка; роутер выше порога перезапускается, ниже — нет; порог из HIL_ROUTER_RESTART_MIB,
#      0 — не трогать; роутер не найден — строка ⚠️, а выход off и «робот в боевом режиме» те же;
#   7. scripts/deploy/check_hil_lock.sh: свободно / замок / нет ответа;
#   8. реестр карт и точек (#4392): on снимает снапшот боевого maps и пересоздаёт
#      voice-assistant на Sound Pi с WAYPOINT_DB_PATH=/data/hil/…; off возвращает боевой
#      и сверяет maps со снапшотом (изменился — выход 3 и diff); плохой HIL_WAYPOINT_DB —
#      отказ до ssh; HIL_PROD_TOOLS_DB = rob_box_core.tools_db.TOOLS_DB_DEFAULT;
#      шаг замка в деплое стоит до первой остановки контейнеров;
#   9. e2e-режим робота (#4686): on читает e2e_mode /speaker_id_node read-only пробой
#      до любых записей на Pi — продолжает ТОЛЬКО по достоверному false; true, пустой/
#      битый ответ и ненулевая проба — отказ без lock/motor/compose и без «cat >» на Pi;
#      off только предупреждает — restore возвращает моторы, его не блокируем.
#   10. зрение на кадре камеры сима (#5801): HIL_SIM_VISION=true без камеры сима и с плохой галереей —
#      отказ до ssh; on поднимает декодер после сима, узлы зрения — после первого кадра декодера, с
#      оверлеем и галереей лиц стенда; декодер молчит или галерея осталась боевой — отказ и возврат в
#      бой; off убирает декодер и сверяет боевую галерею лиц с отпечатком on (изменилась — выход 3);
#      без флага узлы зрения остановлены, как раньше;
#   13. потолочная камера на кадре сима (#5877): негодные значения — отказ до ssh; чекаут песочницы или образ
#      сима без неё — отказ до замка; on поднимает ceiling-camera с оверлеем после сима и ждёт выдачу детектора
#      меток; оверлей не лёг или детектор молчит — отказ и возврат в бой; off возвращает боевую ceiling-camera.
#   15. голос стенда на e2e-базах (#6053 п.2): негодные значения — отказ до ssh; без флага режим не трогается;
#      с флагом on после пересоздания voice-assistant включает e2e_mode владельцу и ждёт e2e_mode_applied
#      последователей, замок помечен voice=e2e; владелец молчит, не включил режим, режим уже был включён или
#      последователь не применил — отказ и возврат в бой; off снимает режим своего on до пересоздания без
#      «чужого прогона», с токеном запуска замок остаётся своим.
#   16. перелокализация по меткам потолка (#5896): негодные значения и HIL_CEILING_RELOC без потолочной камеры —
#      отказ до ssh; образ perception без узла — отказ до замка; без флага стенд perception не трогает; с флагом on
#      поднимает его с оверлеем последним, после потолочной камеры, и ждёт строку узла, замок помечен reloc=ceiling;
#      restart perception — только в таком сеансе; оверлей не лёг или узел не встал — отказ и возврат в бой; off
#      возвращает боевой perception по пометке замка, а без замка — по USE_SIM_TIME контейнера.
#   17. образ кандидата на стенде (#5896): негодные значения — отказ до ssh; чужой образ, образа нет в реестре или
#      кандидат не знает узла — отказ до замка; on поднимает сервис из кандидата, закрепление помнит боевой образ,
#      restart берёт кандидата из замка; off возвращает боевой образ и сверяет ссылку и ID, не сошлось — отказ, замок
#      стоит; без настройки команды те же, что раньше.
#   18. срок сироты FollowPath (#4607): без настройки compose Main получает 1.5, как на роботе; число без точки и другие
#      негодные значения — отказ до ssh; restart followpath-watchdog на работающем стенде доносит новый срок.
#
# Запуск: bash scripts/hil/tests/test_hil.sh
#
# Файл идёт четырьмя долями разом: каждая доля — свой процесс bash со своим каталогом $WORK и своими фейками,
# доли друг друга не видят. Почти всё время файла — запуск процессов (один `hil.sh on` — это 80 вызовов фейкового ssh
# и 145 фейкового docker), а запусков `hil.sh` в файле больше сотни: подряд на CI это 280 с из 337 с задания
# «Shell Scripts». Вывод долей печатается по порядку, строки PASS/FAIL и строка «итог» — те же, что раньше.
#   TEST_HIL_PART=all  — все доли подряд в одном процессе, как было до долей (отладка);
#   TEST_HIL_PART=2    — одна доля.
# Новый раздел дописывается в конец последней доли либо в ту долю, где лежат его соседи. Доля стартует с чистого
# $WORK, порядок разделов внутри доли прежний. Границу доли ставить только перед разделом, который начинается с
# reset_state и не читает ни переменные, ни файлы прежнего раздела (6c, например, читает ssh.log раздела 6 —
# между ними границы быть не может).

# check «имя» '<выражение>' вычисляет выражение через eval в момент проверки:
# одинарные кавычки и «неиспользуемые» L_*/W_* здесь намеренные.
# shellcheck disable=SC2016,SC2034
set -uo pipefail

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../../.." && pwd)"
HIL="$REPO_ROOT/scripts/hil/hil.sh"
LOCKCHK="$REPO_ROOT/scripts/deploy/check_hil_lock.sh"
WORKFLOW="$REPO_ROOT/.github/workflows/L-Deploy and Verify.yml"

# ── доли ──────────────────────────────────────────────────────────────────
TEST_HIL_PARTS=4
TEST_HIL_PART="${TEST_HIL_PART:-}"
if [ -z "$TEST_HIL_PART" ]; then
    PARTS_LOG="$(mktemp -d)"
    trap 'rm -rf "$PARTS_LOG"' EXIT
    part_pids=()
    for part in $(seq 1 "$TEST_HIL_PARTS"); do
        TEST_HIL_PART="$part" bash "${BASH_SOURCE[0]}" > "$PARTS_LOG/$part.log" 2>&1 &
        part_pids+=("$!")
    done
    broken=0
    for part in $(seq 1 "$TEST_HIL_PARTS"); do
        wait "${part_pids[part - 1]}"
        part_rc=$?
        cat "$PARTS_LOG/$part.log"
        # Доля без своей строки итога оборвалась (ошибка bash, kill): молчание — не PASS.
        if ! grep -q "^итог доли $part: " "$PARTS_LOG/$part.log"; then
            echo "FAIL: доля $part оборвалась без строки итога (rc=$part_rc)"
            broken=$((broken + 1))
        fi
    done
    pass=$(cat "$PARTS_LOG"/*.log | grep -c '^PASS: ')
    failures=$(( $(cat "$PARTS_LOG"/*.log | grep -c '^FAIL: ') + broken ))
    echo
    echo "итог: $pass PASS, $failures FAIL"
    [ "$failures" -eq 0 ]
    exit
fi
case "$TEST_HIL_PART" in
    all | 1 | 2 | 3 | 4) ;;
    *) echo "TEST_HIL_PART=$TEST_HIL_PART: жду all или номер доли 1–$TEST_HIL_PARTS" >&2; exit 2 ;;
esac

WORK="$(mktemp -d)"
trap 'rm -rf "$WORK"' EXIT

pass=0
failures=0
ok() { echo "PASS: $1"; pass=$((pass + 1)); }
ko() { echo "FAIL: $1"; failures=$((failures + 1)); }
check() { if eval "$2"; then ok "$1"; else ko "$1"; fi; }

# ── 1. синтаксис (в первой доле) ──────────────────────────────────────────
if [ "$TEST_HIL_PART" = all ] || [ "$TEST_HIL_PART" = 1 ]; then
for f in scripts/hil/hil.sh scripts/hil/remote_pi.sh scripts/hil/hil.conf \
         scripts/hil/video/fix_crlf.sh scripts/hil/video/runvideo.sh scripts/hil/video/runcoverage.sh \
         scripts/hil/video/sandbox_prep.sh scripts/hil/video/run_depot.sh \
         scripts/hil/building/run_building.sh scripts/hil/building/building_remote.sh \
         scripts/deploy/check_hil_lock.sh docker/sim/hil_run.sh; do
    if bash -n "$REPO_ROOT/$f"; then ok "bash -n $f"; else ko "bash -n $f"; fi
done
fi

# ── фейки ─────────────────────────────────────────────────────────────────
mkdir -p "$WORK/bin" "$WORK/state"
cat > "$WORK/bin/ssh" <<'EOF'
#!/usr/bin/env bash
# Фейковый ssh: пропускает -o опции, пишет host|cmd в лог и выполняет cmd локально. Первое ConnectTimeout вызова
# (у ssh побеждает первое значение опции) — в журнал $FAKE_SSH_LOG.timeouts строкой host|ConnectTimeout=N.
first_timeout=""
while [ "$#" -gt 0 ]; do
    case "$1" in
        -o) case "$2" in ConnectTimeout=*) [ -n "$first_timeout" ] || first_timeout="$2" ;; esac; shift 2 ;;
        *) break ;;
    esac
done
host="$1"; shift
echo "$host|$*" >> "$FAKE_SSH_LOG"
echo "$host|$first_timeout" >> "$FAKE_SSH_LOG.timeouts"
[ -n "${FAKE_SSH_DOWN:-}" ] && [ "$host" = "$FAKE_SSH_DOWN" ] && exit 255
# hil.sh on читает копию Compose до подъёма Gazebo (гейт Depot, #4694).
case "$*" in
    *"cat '"*"compose.hil.yaml'"*)
        [ -f "$HIL_SANDBOX_REPO/docker/sim/compose.hil.yaml" ] || exit 1
        cat "$HIL_SANDBOX_REPO/docker/sim/compose.hil.yaml"
        exit 0 ;;
esac
exec bash -c "$*"
EOF
cat > "$WORK/bin/docker" <<'EOF'
#!/usr/bin/env bash
# Фейковый docker: состояние контейнеров — файлы $FAKE_STATE/<имя> (status) и <имя>.simt.
echo "docker $*" >> "$FAKE_DOCKER_LOG"
# Камера (#5790): xacro робота (exec в robot-state-publisher) и сима (run образа) печатают camera_joint. FAKE_CAM_MAIN и
# FAKE_CAM_SIM — origin камеры у каждого (по умолчанию одинаковый, на проставке); __NONE__ — xacro ничего не дал.
CAM_DEFAULT='rpy="0 -0.2617993877991494 0" xyz="-0.1079 -0.0002 0.4413"'
cam_joint() {
    [ "$1" = __NONE__ ] && exit 1
    printf '  <joint name="camera_joint" type="fixed">\n    <parent link="base_link"/>\n    <child link="camera_link"/>\n    <origin %s/>\n  </joint>\n' "$1"
}
# Лидар (#6715): тот же xacro печатает и lslidar_n10_joint. FAKE_LIDAR_MAIN и FAKE_LIDAR_SIM — origin у робота (с
# LIDAR_MOUNT_YAW_DEG из оверлея) и у сима. По умолчанию одинаковы по числам, но записаны по-разному («0» и «0.0»), как
# у робота с прежним xacro и образа сима после #6729.
LIDAR_MAIN_DEFAULT='rpy="0 0 0" xyz="-0.170806 -0.000331 0.4765"'
LIDAR_SIM_DEFAULT='rpy="0 0 0.0" xyz="-0.170806 -0.000331 0.4765"'
lidar_joint() {
    printf '  <joint name="lslidar_n10_joint" type="fixed">\n    <parent link="base_link"/>\n    <child link="lslidar_n10"/>\n    <origin %s/>\n  </joint>\n' "$1"
}
S="$FAKE_STATE"
st() { cat "$S/$1" 2>/dev/null || echo "${FAKE_DEFAULT_STATUS:-running}"; }
last() { printf '%s' "${@: -1}"; }
case "$1" in
    stop) echo exited > "$S/$(last "$@")" ;;
    rm) rm -f "$S/$(last "$@")" ;;
    inspect)
        name=$(last "$@")
        # bare docker inspect (без -f): JSON для hil.sh off (#5170).
        # Health — только файл $S/$name.health. Нет файла = нет HEALTHCHECK.
        _fmt=0
        for _a in "$@"; do [ "$_a" = -f ] && _fmt=1; done
        if [ "$_fmt" = 0 ]; then
            # FAKE_INSPECT_BLANK — inspect молчит (контейнер уже мёртв, #5138).
            # Пустой ответ — не absent: absent только явный Status=absent.
            if [ -n "${FAKE_INSPECT_BLANK:-}" ] && [ "$name" = "${SIM_PREFIX:-t-hil}-gazebo" ]; then echo; exit 1; fi
            # Файла нет — контейнер ещё не создан фейком, не «absent».
            # absent только явный Status=absent. Иначе on до compose up пишет ложный absent.
            [ -f "$S/$name" ] || { printf '{"Name":"/%s","State":{"Status":"%s","StartedAt":"%s"}}\n' "$name" "$(st "$name")" "$(date -u +%Y-%m-%dT%H:%M:%SZ)"; exit 0; }
            _st=$(st "$name")
            _started=$(cat "$S/$name.started" 2>/dev/null || date -u +%Y-%m-%dT%H:%M:%SZ)
            if [ -f "$S/$name.health" ]; then
                printf '{"Name":"/%s","State":{"Status":"%s","StartedAt":"%s","Health":%s}}\n' \
                    "$name" "$_st" "$_started" "$(cat "$S/$name.health")"
            else
                printf '{"Name":"/%s","State":{"Status":"%s","StartedAt":"%s"}}\n' \
                    "$name" "$_st" "$_started"
            fi
            exit 0
        fi
        case "$*" in
            *"State.Status}} {{.State.ExitCode"*)
                [ -f "$S/$name" ] || { [ -n "${FAKE_INSPECT_BLANK:-}" ] && echo; exit 1; }; echo "$(cat "$S/$name") 0" ;;
            *"RestartCount="*)
                # #5138: сырьё гейта. FAKE_INSPECT_BLANK — inspect молчит (контейнер уже мёртв).
                # FAKE_GZ_STATUS/EXIT/RESTART/STARTED перебивают файл состояния.
                [ -n "${FAKE_INSPECT_BLANK:-}" ] && { echo; exit 1; }
                [ -f "$S/$name" ] || { echo; exit 1; }
                echo "Status=${FAKE_GZ_STATUS:-$(cat "$S/$name")} RestartCount=${FAKE_GZ_RESTART:-0} StartedAt=${FAKE_GZ_STARTED:-2026-11-22T19:36:19Z} ExitCode=${FAKE_GZ_EXIT:-0}" ;;
            *"State.Status"*) echo "$(st "$name")" ;;
            *"State.Running"*) [ "$(st "$name")" = running ] && echo true || echo false ;;
            *"Config.Env"*) [ -f "$S/$name.simt" ] && echo "USE_SIM_TIME=$(cat "$S/$name.simt")"
                            [ -f "$S/$name.wpdb" ] && echo "WAYPOINT_DB_PATH=$(cat "$S/$name.wpdb")"
                            [ -f "$S/$name.facestore" ] && echo "FACE_STORE_ROOT=$(cat "$S/$name.facestore")"
                            [ -f "$S/$name.ceilsrc" ] && echo "HIL_CEILING_SOURCE=$(cat "$S/$name.ceilsrc")"
                            # Боевой perception (#5896) переменную тоже несёт: false из docker-compose.yaml.
                            [ "$name" = perception ] && echo "CEILING_RELOCALIZATION_ENABLED=$(cat "$S/$name.reloc" 2>/dev/null || echo false)"
                            echo PATH=/x ;;
            *"join .Args"*) [ -f "$S/$name.args" ] && cat "$S/$name.args" || true ;;
            *".Mounts"*) [ -f "$S/$name.mounts" ] && cat "$S/$name.mounts" || true ;;
            # Ссылка и ID вместе (#5896). ID — хеш ссылки; FAKE_IMAGE_ID_SALT — под той же ссылкой уже другая сборка.
            *".Config.Image}} {{.Image"*)
                ref=$(cat "$S/$name.cimage" 2>/dev/null || echo "ghcr.io/krikz/rob_box:$name-humble-dev-abc")
                echo "$ref sha256:$(printf '%s' "$ref${FAKE_IMAGE_ID_SALT:-}" | cksum | cut -d ' ' -f 1)" ;;
            # pin (#5325): ссылка, с которой контейнер создан. Файл $S/<имя>.cimage — образ, подменённый
            # в сеансе (compose с image: по digest); нет файла — образ из ветки develop.
            *".Config.Image"*) [ -f "$S/$name.cimage" ] && cat "$S/$name.cimage" || echo "ghcr.io/krikz/rob_box:$name-humble-dev-abc" ;;
            *".Image"*) [ -f "$S/$name.image" ] && cat "$S/$name.image" || echo sha256:fake ;;
        esac ;;
    # FAKE_NO_IMAGE=<имя> — такого образа на машине нет (docker image inspect <имя> отвечает 1).
    image) [ -n "${FAKE_NO_IMAGE:-}" ] && [ "$(last "$@")" = "$FAKE_NO_IMAGE" ] && exit 1; exit 0 ;;
    # FAKE_PULL_FAILS — такой сборки нет в реестре (#5896).
    pull) if [ -n "${FAKE_PULL_FAILS:-}" ]; then echo "manifest unknown: $(last "$@")" >&2; exit 1; fi; last "$@" ;;
    # Память роутера, как её печатает docker stats (#5242). FAKE_ROUTER_USAGE перебивает.
    stats) echo "${FAKE_ROUTER_USAGE:-30MiB / 128MiB}" ;;
    restart) : ;;
    # docker run образа сима (#5790): xacro его URDF — camera_joint с origin FAKE_CAM_SIM.
    # Потолочная камера (#5877): xacro образа с SIM_CEILING_CAMERA=true печатает её сенсор; FAKE_SIM_NO_CEILING — образ
    # сима до #5877, сенсора нет.
    # Кандидат perception (#5896): FAKE_CANDIDATE_NO_RELOC — узла перелокализации в его образе нет.
    run) case "$*" in
            *"grep -q CEILING_RELOCALIZATION_ENABLED"*) [ -z "${FAKE_CANDIDATE_NO_RELOC:-}" ] || exit 1 ;;
            *"SIM_CEILING_CAMERA=true"*"xacro"*) [ -n "${FAKE_SIM_NO_CEILING:-}" ] || printf '    <sensor name="ceiling_camera_sensor" type="camera">\n' ;;
            # Глубина сима (#7302): так же, FAKE_SIM_NO_DEPTH — образ собран до неё.
            *"SIM_DEPTH=true"*"xacro"*) [ -n "${FAKE_SIM_NO_DEPTH:-}" ] || printf '    <sensor name="oak_depth_sensor" type="depth_camera">\n' ;;
            *"xacro"*) cam_joint "${FAKE_CAM_SIM-$CAM_DEFAULT}"; lidar_joint "${FAKE_LIDAR_SIM-$LIDAR_SIM_DEFAULT}" ;;
            *) : ;;
         esac ;;
    logs)
        # Декодер камеры сима (#5801): по строке «первый кадр» hil.sh понимает, что узлам зрения есть что читать.
        # FAKE_DECODER_LOGS перебивает журнал (пусто или без этой строки — декодер кадра не отдал).
        # Узел перелокализации (#5896): строка о подписках, потом раскладка от сима. FAKE_RELOC_LOGS перебивает журнал
        # perception (пусто — узел не встал).
        case "$(last "$@")" in
            perception) printf '%s\n' "${FAKE_RELOC_LOGS-[INFO] [ceiling_relocalization]: ceiling_relocalization: порог 15 см / 3°, 3 кадра подряд, пауза 10 с; жду раскладку
[INFO] [ceiling_relocalization]: раскладка меток: 100 в кадре map}" ;;
            hil-camera-decoder) printf '%s\n' "${FAKE_DECODER_LOGS-[INFO] [hil_camera_decoder]: первый кадр: 1280x720 camera_color_optical_frame, не чаще 5 Гц}" ;;
            *) printf '%s\n' "${FAKE_GZ_LOGS:-fake gazebo log line}" ;;
        esac ;;
    exec)
        case "$*" in
            # #5896: знает ли образ perception узел перелокализации. FAKE_NO_RELOC — образ старый.
            *"grep -q CEILING_RELOCALIZATION_ENABLED"*) [ -z "${FAKE_NO_RELOC:-}" ] || exit 1 ;;
            *"apriltag/detections"*)  # #5877: первая выдача детектора меток потолка; __NONE__ — молчит до срока ros_tool.sh
                [ "${FAKE_CEILING_DETECTIONS:-}" = __NONE__ ] && exit 124
                printf '%s\n' "${FAKE_CEILING_DETECTIONS:-header:
  stamp:
    sec: 120
    nanosec: 0
  frame_id: ceiling_camera_optical_frame
detections:
- family: 36h11
  id: 108
  hamming: 0
---}" ;;
            *"topic info /ceiling_camera/image_raw/compressed"*)  # #5887: JPEG потолка от republish оверлея
                # FAKE_CEILING_JPEG_PUBS — издателей темы (умолч. 1; 0 — republish не поднялся).
                echo "Type: sensor_msgs/msg/CompressedImage"
                echo "Publisher count: ${FAKE_CEILING_JPEG_PUBS:-1}"
                echo "Subscription count: 0" ;;
            *"xacro"*)  # #5790: xacro робота в robot-state-publisher — camera_joint с origin FAKE_CAM_MAIN (+ лидар, #6715)
                cam_joint "${FAKE_CAM_MAIN-$CAM_DEFAULT}"; lidar_joint "${FAKE_LIDAR_MAIN-$LIDAR_MAIN_DEFAULT}" ;;
            *"python3 -c"*)  # maps-dump: боевой maps — файл $FAKE_STATE/prod_maps; нет файла — sqlite падает
                [ "$(last "$@")" = "${FAKE_PROD_DB:-/data/voice_memory.db}" ] || exit 1
                [ -f "$S/prod_maps" ] || exit 1
                cat "$S/prod_maps" ;;
            *"param set /speaker_id_node e2e_mode "*)  # #6053: запись режима владельцу голоса стенда
                # Режим — файл $S/voice-assistant.e2e (True|False), пересоздание контейнера его стирает: узел встаёт с
                # false. FAKE_E2E_SET_IGNORED — колбэк узла отказал, а ros2cli всё равно вышел с 0.
                if [ -n "${FAKE_E2E_SET_IGNORED:-}" ]; then echo "Setting parameter failed"; exit 0; fi
                case "$*" in *"e2e_mode true "*) echo True > "$S/voice-assistant.e2e" ;; *) echo False > "$S/voice-assistant.e2e" ;; esac
                echo "Set parameter successful" ;;
            *"e2e_mode_applied"*)  # #6053: последователь (#3904) применил режим владельца. FAKE_E2E_STUCK=<узел> — не применил
                applied=False
                [ -f "$S/voice-assistant.e2e" ] && applied=$(cat "$S/voice-assistant.e2e")
                case "$*" in *"param get ${FAKE_E2E_STUCK:-нет-такого} "*) applied=False ;; esac
                case "$applied" in True) printf true ;; *) printf false ;; esac ;;
            *"e2e_mode"*)  # эмулирует удалённый скрипт пробы (#4686): raw-вывод узла
                # FAKE_E2E_MODE → true|false; пусто/бито — exit 9; __PROBE_FAIL__ — rc≠0.
                raw="${FAKE_E2E_MODE-unset}"
                [ "$raw" = unset ] && raw='Boolean value is: False'
                # #6053: под оверлеем HIL (контейнер пересоздан с реестром стенда) ответ узла — FAKE_E2E_MODE_IN_HIL,
                # __SILENT__ — узлы голоса ещё не встали; записанный в сеансе режим важнее обоих.
                if [ -f "$S/voice-assistant.wpdb" ] && [ -n "${FAKE_E2E_MODE_IN_HIL:-}" ]; then
                    [ "$FAKE_E2E_MODE_IN_HIL" = __SILENT__ ] && exit 9
                    raw="$FAKE_E2E_MODE_IN_HIL"
                fi
                [ -f "$S/voice-assistant.e2e" ] && raw="Boolean value is: $(cat "$S/voice-assistant.e2e")"
                [ "$raw" = "__PROBE_FAIL__" ] && exit 3
                out=$(printf '%s\n' "$raw" | grep -aoE 'Boolean value is: (True|False)' | tail -1)
                [ -n "$out" ] || exit 9
                case "$out" in *True*) printf true ;; *) printf false ;; esac ;;
            *"cat "*) [ -f "${FAKE_GAZEBO_SDF:-}" ] && cat "$FAKE_GAZEBO_SDF" || true ;;
            *"topic list"*)  # #5138: список топиков сима (FAKE_TOPICS, по строке; __NONE__ — пусто)
                [ -n "${FAKE_TOPIC_HANG:-}" ] && sleep "$FAKE_TOPIC_HANG"
                case "${FAKE_TOPICS-__DEFAULT__}" in
                    # Реальный граф сима (#5138): /clock, мост /sim/ground_truth/odom,
                    # контроллер /diff_drive_controller/odom. Голого /odom в симе нет.
                    __DEFAULT__) printf '%s\n' /clock /sim/ground_truth/odom /diff_drive_controller/odom ;;
                    __NONE__) ;;
                    # #5387: список длиннее буфера конвейера (64 КиБ), темы мира стоят первыми.
                    __BIG__)
                        printf '%s\n' /clock /sim/ground_truth/odom
                        seq -f '/filler/topic_%05g/with/a/reasonably/long/name' 1 6000 ;;
                    *) printf '%s\n' "$FAKE_TOPICS" ;;
                esac ;;
            *"topic info"*"cmd_vel_unstamped"*)  # §5.1: выход twist_mux слушает штамповщик (FAKE_STAMPER_SUBS, умолч. 1)
                [ -n "${FAKE_ZENOH_LOG:-}" ] && echo "INFO zenoh::net::runtime: Using ZID: 1a2b3c"
                echo "Type: geometry_msgs/msg/Twist"
                echo "Publisher count: 1"
                echo "Subscription count: ${FAKE_STAMPER_SUBS:-1}" ;;
            *"topic info"*)  # §5.1: команды контроллера /diff_drive_controller/cmd_vel (FAKE_CMD_VEL_SUBS, умолч. 1)
                [ -n "${FAKE_ZENOH_LOG:-}" ] && echo "INFO zenoh::net::runtime: Using ZID: 1a2b3c"
                echo "Type: geometry_msgs/msg/TwistStamped"
                echo "Publisher count: 1"
                echo "Subscription count: ${FAKE_CMD_VEL_SUBS:-1}" ;;
            *"control list_controllers"*)  # #5295: состояние контроллеров сима
                # FAKE_CONTROLLERS — «имя состояние» через «;» (по умолчанию оба active); контроллер, которого
                # в списке нет, не печатается. Включённые через switch_controller — в $S/controllers.activated.
                # FAKE_CONTROLLERS_HANG — проба не отвечает.
                [ -n "${FAKE_CONTROLLERS_HANG:-}" ] && sleep "$FAKE_CONTROLLERS_HANG"
                printf '%s\n' "${FAKE_CONTROLLERS:-joint_state_broadcaster active;diff_drive_controller active}" | tr ';' '\n' \
                    | while read -r cname cstate; do
                        [ -n "$cname" ] || continue
                        grep -qx "$cname" "$S/controllers.activated" 2>/dev/null && cstate=active
                        # Вывод Humble: «имя[тип] состояние», с цветом.
                        printf '\033[92m%s[%s/Type] %s\033[0m\n' "$cname" "$cname" "$cstate"
                    done ;;
            *"switch_controller"*)  # #5295: включить контроллеры из activate_controllers: [a, b]
                # FAKE_CONTROLLERS_STUCK — сервис отвечает, состояние не меняется.
                [ -n "${FAKE_CONTROLLERS_STUCK:-}" ] && exit 0
                printf '%s\n' "$*" | sed -n 's/.*activate_controllers: \[\([^]]*\)\].*/\1/p' | tr ',' '\n' | tr -d ' ' >> "$S/controllers.activated" ;;
            *)  # счёт /controller_manager. FAKE_CM_HANG — проба не отвечает (зависший exec, #5138).
                [ -n "${FAKE_CM_HANG:-}" ] && sleep "$FAKE_CM_HANG"
                [ -n "${FAKE_ZENOH_LOG:-}" ] && echo "INFO zenoh::net::runtime: Using ZID: 1a2b3c"
                echo "${FAKE_CM:-1}"; echo /controller_manager ;;
        esac ;;
    ps)
        case "$*" in
            # Имена работающих контейнеров платы: по ним restart_bloated_router.sh находит роутер (#5242).
            # FAKE_NO_ROUTER — роутера на плате нет.
            "ps --format {{.Names}}") [ -n "${FAKE_NO_ROUTER:-}" ] || echo zenoh-router ;;
            # «сервис идентификатор»: образ pin берёт отдельно, из Config.Image (#5325).
            *working_dir=*) for s in ros2-control lslidar robot-state-publisher twist-mux proximity-guard followpath-watchdog rtabmap imu-filter nav2 perception oak-d ceiling-camera vision-hailo vision-face voice-assistant; do
                                echo "$s $s"; done ;;
        esac ;;
    compose)
        shift
        hil=0; sim=0; snd=0; vis=0; ceil=0; verb=""; svcs=(); image_files=()
        while [ "$#" -gt 0 ]; do
            case "$1" in
                # FAKE_CANDIDATE_IGNORED — image: в оверлее стенда не лёг, образ остался из закрепления (#5896).
                -f) case "$2" in
                        *main.images.yaml) image_files+=("$2") ;;
                        *main.hil.yaml) [ -n "${FAKE_CANDIDATE_IGNORED:-}" ] || image_files+=("$2") ;;
                    esac
                    case "$2" in *main.hil.yaml) hil=1 ;; *sound.hil.yaml) snd=1 ;; *vision.hil.yaml) vis=1 ;; *vision.hil-ceiling.yaml) ceil=1 ;; *compose.hil.yaml) sim=1 ;; esac; shift 2 ;;
                -p) shift 2 ;;
                --pull) shift 2 ;;
                up | down | run) verb="$1"; shift ;;
                -*) shift ;;
                *) svcs+=("$1"); shift ;;
            esac
        done
        if [ "$sim" = 1 ]; then
            if [ "$verb" = run ]; then
                # Проба линка (#5270): снимок графа сим-образом, робот ещё в бою (его контроллер жив).
                # FAKE_NO_LINK — робота в графе нет: линк Zenoh не встал.
                echo 1; echo /controller_manager
                [ -n "${FAKE_NO_LINK:-}" ] || echo /robot_state_publisher
            elif [ "$verb" = up ] && [ "${svcs[*]}" = zenoh-router ]; then
                # Один роутер (проба линка): gazebo при этом не создаётся.
                echo running > "$S/${SIM_PREFIX}-zenoh-router"
                # Образ роутера песочницы (#5242) — из HIL_ROUTER_IMAGE, как его читает compose.hil.yaml.
                # FAKE_SANDBOX_ROUTER_IMAGE — чекаут песочницы со старым compose.hil.yaml: настройку не читает.
                printf '%s\n' "${FAKE_SANDBOX_ROUTER_IMAGE:-${HIL_ROUTER_IMAGE:-образ-не-передан}}" > "$S/${SIM_PREFIX}-zenoh-router.cimage"
            elif [ "$verb" = up ]; then
                # FAKE_COMPOSE_CREATED: compose завис на Creating — контейнер создан, не запущен, up падает.
                if [ -n "${FAKE_COMPOSE_CREATED:-}" ]; then echo created > "$S/${SIM_PREFIX}-gazebo"; exit 1; fi
                # FAKE_COMPOSE_STAYS_CREATED: up «прошёл», но контейнер так и остался Created.
                if [ -n "${FAKE_COMPOSE_STAYS_CREATED:-}" ]; then echo created > "$S/${SIM_PREFIX}-gazebo"; exit 0; fi
                echo running > "$S/${SIM_PREFIX}-gazebo"
            elif [ "$(cat "$S/${SIM_PREFIX}-gazebo" 2>/dev/null)" = created ]; then
                rm -f "$S/${SIM_PREFIX}-zenoh-router"
                : # down не снимает Created: контейнер, не дошедший до старта, остаётся (#5138)
            else rm -f "$S/${SIM_PREFIX}-gazebo" "$S/${SIM_PREFIX}-zenoh-router" "$S/${SIM_PREFIX}-zenoh-router.cimage"; fi
        elif [ "$verb" = up ]; then
            # Образ сервисов Main (#5896) — из последнего -f, где он назван, как у настоящего compose.
            if [ "${#image_files[@]}" -gt 0 ]; then
                awk -v svcs="${svcs[*]}" -v dir="$S" '
                    BEGIN { n = split(svcs, list, " "); for (i = 1; i <= n; i++) want[list[i]] = 1 }
                    /^  [a-z0-9-]+:/ { service = $1; sub(/:.*/, "", service) }
                    /^    image:/ && service in want { gsub(/"/, "", $2); image[service] = $2 }
                    END { for (service in image) print image[service] > (dir "/" service ".cimage") }
                ' "${image_files[@]}"
            fi
            for s in "${svcs[@]}"; do
                if [ -f "$S/$s.broken" ]; then echo restarting > "$S/$s"; else echo running > "$S/$s"; fi
                if [ ! -f "$S/$s.started" ]; then date -u +%Y-%m-%dT%H:%M:%SZ > "$S/$s.started"; fi
                if [ "$hil" = 1 ]; then echo true > "$S/$s.simt"; else rm -f "$S/$s.simt"; fi
                if [ "$snd" = 1 ]; then printf '%s\n' "${HIL_WAYPOINT_DB:?compose.hil.yaml Sound без HIL_WAYPOINT_DB}" > "$S/$s.wpdb"; else rm -f "$S/$s.wpdb"; fi
                # Режим e2e живёт в памяти узлов голоса (#6053): пересозданный контейнер встаёт с e2e_mode=false.
                rm -f "$S/$s.e2e"
                # Оверлей зрения (#5801): без трёх переменных compose падает, как настоящий. Галерея лиц — из
                # HIL_FACE_STORE (FAKE_FACE_STORE_IGNORED — узел остался на боевой); декодер — из образа закрепления.
                if [ "$vis" = 1 ]; then
                    : "${HIL_VISION_IMAGE:?compose.hil.yaml Vision без HIL_VISION_IMAGE}" "${HIL_DECODER_SCRIPT:?compose.hil.yaml Vision без HIL_DECODER_SCRIPT}"
                    if [ -z "${FAKE_FACE_STORE_IGNORED:-}" ]; then printf '%s\n' "${HIL_FACE_STORE:?compose.hil.yaml Vision без HIL_FACE_STORE}" > "$S/$s.facestore"; fi
                    if [ "$s" = hil-camera-decoder ]; then printf '%s\n' "$HIL_VISION_IMAGE" > "$S/$s.cimage"; fi
                else rm -f "$S/$s.facestore"; fi
                # Оверлей потолочной камеры (#5877): метка HIL_CEILING_SOURCE=sim (FAKE_CEILING_SOURCE_IGNORED — оверлей
                # не лёг, поднялась боевая камера); боевой compose метку снимает.
                if [ "$ceil" = 1 ] && [ -z "${FAKE_CEILING_SOURCE_IGNORED:-}" ]; then printf 'sim\n' > "$S/$s.ceilsrc"; else rm -f "$S/$s.ceilsrc"; fi
                # Перелокализация (#5896): узел включает оверлей Main (FAKE_RELOC_IGNORED — не лёг, узел выключен).
                if [ "$hil" = 1 ] && [ "$s" = perception ] && [ -z "${FAKE_RELOC_IGNORED:-}" ]; then echo true > "$S/$s.reloc"; else rm -f "$S/$s.reloc"; fi
            done
        fi ;;
esac
exit 0
EOF
cat > "$WORK/bin/ip" <<'EOF'
#!/usr/bin/env bash
# Фейковый ip «песочницы» (#5270): `ip -o link show dev <iface>`, `ip -o -4 addr show [dev <iface>]`, `ip -br addr`.
# На машине один интерфейс FAKE_IFACE (enp2s0) с флагами FAKE_IFACE_FLAGS (без LOWER_UP — нет несущей)
# и адресом FAKE_IFACE_ADDR (10.1.1.30/32; пусто — адреса нет). Чужое имя после dev — «нет интерфейса».
iface="${FAKE_IFACE:-enp2s0}"
flags="${FAKE_IFACE_FLAGS:-BROADCAST,MULTICAST,UP,LOWER_UP}"
addr="${FAKE_IFACE_ADDR-10.1.1.30/32}"
want=""
prev=""
for a in "$@"; do
    [ "$prev" = dev ] && want="$a"
    prev="$a"
done
if [ -n "$want" ] && [ "$want" != "$iface" ]; then
    echo "Device \"$want\" does not exist." >&2
    exit 1
fi
case " $* " in
    *" link "*) echo "2: $iface: <$flags> mtu 1500 qdisc fq_codel state UP mode DEFAULT group default qlen 1000" ;;
    *" addr "*) [ -z "$addr" ] || echo "2: $iface    inet $addr scope global $iface" ;;
esac
exit 0
EOF
chmod +x "$WORK/bin/ssh" "$WORK/bin/docker" "$WORK/bin/ip"

mkdir -p "$WORK/main" "$WORK/vision" "$WORK/sound" "$WORK/sbx/docker/sim"
echo "ROBOT_ID=RBXTEST01" > "$WORK/main/.env"
# Чекаут песочницы передаёт добавочный наклон камеры (#5790): при угле больше 0 hil.sh on проверяет это до замка.
TILT_SBX_LINE='# CAMERA_TILT_UP_DEG: ${SIM_CAMERA_TILT_UP_DEG:-0}'
printf '%s\n' "$TILT_SBX_LINE" > "$WORK/sbx/docker/sim/compose.hil.yaml"
# ros_tool.sh (#5242): предпроверка `hil.sh on` ищет его в чекауте песочницы и рядом с каталогами compose плат
# ($WORK/main/.. и $WORK/sound/.. — один каталог $WORK).
TOOL_SBX="$WORK/sbx/docker/common/scripts/ros_tool.sh"
TOOL_PI="$WORK/common/scripts/ros_tool.sh"
put_tools() {
    mkdir -p "$(dirname "$TOOL_SBX")" "$(dirname "$TOOL_PI")"
    printf '#!/bin/sh\n' > "$TOOL_SBX"
    printf '#!/bin/sh\n' > "$TOOL_PI"
    chmod +x "$TOOL_SBX" "$TOOL_PI"
}
put_tools

PROD_MAPS='1|aaaa-1111|мастерская|1793000000.0|1
2|bbbb-2222|хил-офис|1793100000.0|0'
reset_state() {
    rm -rf "$WORK/state" "$WORK/remote" "$WORK/tmp" "$WORK/sndstate"
    mkdir -p "$WORK/state" "$WORK/tmp"
    printf '%s\n' "$PROD_MAPS" > "$WORK/state/prod_maps"
    : > "$WORK/ssh.log"; : > "$WORK/ssh.log.timeouts"; : > "$WORK/docker.log"
}

run_hil() {  # run_hil "<cmd> [аргументы]" [VAR=val ...]
    local cmd=()
    read -r -a cmd <<<"$1"  # «restart rtabmap» — команда и аргументы
    shift
    env PATH="$WORK/bin:$PATH" FAKE_SSH_LOG="$WORK/ssh.log" FAKE_DOCKER_LOG="$WORK/docker.log" \
        FAKE_STATE="$WORK/state" SIM_PREFIX=t-hil \
        HIL_MAIN_HOST=main HIL_VISION_HOST=vision HIL_SOUND_HOST=sound HIL_SANDBOX_HOST=sbx \
        HIL_MAIN_DIR="$WORK/main" HIL_VISION_DIR="$WORK/vision" HIL_SOUND_DIR="$WORK/sound" HIL_SANDBOX_REPO="$WORK/sbx" \
        HIL_MAPS_SNAPSHOT="$WORK/sndstate/prod_maps.before.txt" \
        HIL_LOCK="$WORK/tmp/hil.lock" HIL_REMOTE_DIR="$WORK/remote" HIL_MAPS_DIR="$WORK/hilmaps" \
        HIL_SIM_PREFIX=t-hil HIL_WAIT_CM_S=5 HIL_PROBE_TIMEOUT_S=1 HIL_CONTROLLERS_SETTLE_S=0 \
        "$@" bash "$HIL" "${cmd[@]}" > "$WORK/out.log" 2>&1
}
line_of() { grep -n -m1 -- "$1" "$2" | cut -d: -f1; }

part_1() {
# ── 2. боевые пути — отказ до ssh ─────────────────────────────────────────
for bad in "$WORK/main/maps" "$WORK/main/maps/sub" /maps /data/hil relative/maps "$WORK/x/../main/maps"; do
    reset_state
    run_hil on HIL_MAPS_DIR="$bad"; rc=$?
    check "on отказывает при HIL_MAPS_DIR=$bad (rc=$rc), ssh не вызывался" \
        '[ "$rc" -ne 0 ] && [ ! -s "$WORK/ssh.log" ]'
done

# ── 3. on — порядок и содержимое ──────────────────────────────────────────
reset_state
run_hil on; rc=$?
check "on: выход 0 (rc=$rc)" '[ "$rc" -eq 0 ]' || cat "$WORK/out.log"
check "on: замок взят" '[ -f "$WORK/tmp/hil.lock" ] && grep -q "HIL on since" "$WORK/tmp/hil.lock"'
# Роутер песочницы — образ с исправлением zenoh (#5242, ADR-0179).
ROUTER_IMAGE="rob_box_zenoh_router:1.10.2-pr2835"
L_ROUTER_IMG=$(line_of "sbx|docker image inspect '$ROUTER_IMAGE'" "$WORK/ssh.log")
L_LOCK_TAKE=$(line_of "lock-take" "$WORK/ssh.log")
check "on: образ роутера песочницы проверен на песочнице до замка (#5242)" \
    '[ -n "$L_ROUTER_IMG" ] && [ -n "$L_LOCK_TAKE" ] && [ "$L_ROUTER_IMG" -lt "$L_LOCK_TAKE" ]'
N_SIM_COMPOSE=$(grep -c "docker compose .*docker/sim/compose.hil.yaml" "$WORK/ssh.log")
N_SIM_COMPOSE_IMG=$(grep "docker compose .*docker/sim/compose.hil.yaml" "$WORK/ssh.log" | grep -c "HIL_ROUTER_IMAGE='$ROUTER_IMAGE' ")
check "on: compose песочницы получает HIL_ROUTER_IMAGE при каждом вызове ($N_SIM_COMPOSE_IMG из $N_SIM_COMPOSE, #5242)" \
    '[ "$N_SIM_COMPOSE" -gt 0 ] && [ "$N_SIM_COMPOSE" -eq "$N_SIM_COMPOSE_IMG" ]'
check "on: в журнале назван образ, из которого поднят роутер песочницы (#5242)" \
    'grep -q "роутер песочницы: образ $ROUTER_IMAGE" "$WORK/out.log"'
# Камера сима (шаг 2b плана HIL): без настройки выключена, и compose песочницы знает об этом при каждом вызове.
N_SIM_COMPOSE_CAM=$(grep "docker compose .*docker/sim/compose.hil.yaml" "$WORK/ssh.log" | grep -c " SIM_CAMERA='false' SIM_CAMERA_HZ='5' SIM_CAMERA_WIDTH='640' SIM_CAMERA_HEIGHT='360' SIM_CAMERA_STREAM_HZ='5' SIM_CAMERA_STREAM_QUALITY='70' ")
check "on: камера сима по умолчанию выключена — compose песочницы получает SIM_CAMERA=false ($N_SIM_COMPOSE_CAM из $N_SIM_COMPOSE)" \
    '[ "$N_SIM_COMPOSE" -gt 0 ] && [ "$N_SIM_COMPOSE" -eq "$N_SIM_COMPOSE_CAM" ] && ! grep -q "камера сима включена" "$WORK/out.log"'
# Наклон камеры (#5790): добавочный угол к проставке по умолчанию 0 — тот же уходит в compose песочницы (URDF сима) при
# каждом вызове и в compose Main (URDF робота у robot-state-publisher); оверлей Main без него берёт 0.
N_SIM_COMPOSE_TILT=$(grep "docker compose .*docker/sim/compose.hil.yaml" "$WORK/ssh.log" | grep -c " SIM_CAMERA_TILT_UP_DEG='0'")
check "on: добавочный наклон камеры по умолчанию 0 — compose песочницы получает его при каждом вызове ($N_SIM_COMPOSE_TILT из $N_SIM_COMPOSE, #5790)" \
    '[ "$N_SIM_COMPOSE" -gt 0 ] && [ "$N_SIM_COMPOSE" -eq "$N_SIM_COMPOSE_TILT" ]'
N_MAIN_UP=$(grep "^main|" "$WORK/ssh.log" | grep -c "main.hil.yaml.* up ")
N_MAIN_UP_TILT=$(grep "^main|" "$WORK/ssh.log" | grep "main.hil.yaml.* up " | grep -c "HIL_CAMERA_TILT_UP_DEG='0' ")
check "on: тот же угол получает compose Main — URDF робота у robot-state-publisher ($N_MAIN_UP_TILT из $N_MAIN_UP, #5790)" \
    '[ "$N_MAIN_UP" -gt 0 ] && [ "$N_MAIN_UP" -eq "$N_MAIN_UP_TILT" ] && grep -qF "CAMERA_TILT_UP_DEG=\${HIL_CAMERA_TILT_UP_DEG:-0}" "$REPO_ROOT/docker/main/compose.hil.yaml"'
N_MAIN_UP_ORPHAN=$(grep "^main|" "$WORK/ssh.log" | grep "main.hil.yaml.* up " | grep -c "HIL_ORPHAN_TIMEOUT_S='1.5' ")
check "on: срок сироты FollowPath по умолчанию как на роботе, 1.5 с ($N_MAIN_UP_ORPHAN из $N_MAIN_UP, #4607)" \
    '[ "$N_MAIN_UP" -gt 0 ] && [ "$N_MAIN_UP" -eq "$N_MAIN_UP_ORPHAN" ]'
# Камера в URDF робота и сима сверена до замка: оба xacro с тем же углом, camera_joint совпал.
L_CAM_PROBE=$(line_of "docker run --rm -e CAMERA_TILT_UP_DEG=" "$WORK/ssh.log")
L_LOCK_TAKE=$(line_of "lock-take" "$WORK/ssh.log")
check "on: камера в URDF робота и сима сверена до замка — camera_joint один, угол 0 в обоих xacro (#5790)" \
    'grep -qF "камера в URDF робота и сима одна: <origin rpy=\"0 -0.2617993877991494 0\" xyz=\"-0.1079 -0.0002 0.4413\"/> (добавочный наклон 0°)" "$WORK/out.log" && grep -q "^main|docker exec -e CAMERA_TILT_UP_DEG='"'"'0'"'"' robot-state-publisher bash -c " "$WORK/ssh.log" && [ -n "$L_CAM_PROBE" ] && [ -n "$L_LOCK_TAKE" ] && [ "$L_CAM_PROBE" -lt "$L_LOCK_TAKE" ] && ! grep -q "^sbx|grep -q SIM_CAMERA_TILT_UP_DEG" "$WORK/ssh.log"'
# Лидар в URDF робота и сима сверен до замка (#6715): xacro робота с LIDAR_MOUNT_YAW_DEG из оверлея, origin совпал по числам.
L_LIDAR_PROBE=$(line_of "docker exec -e LIDAR_MOUNT_YAW_DEG='0' robot-state-publisher" "$WORK/ssh.log")
check "on: лидар в URDF робота и сима сверен до замка — LIDAR_MOUNT_YAW_DEG=0 из оверлея, «0» и «0.0» равны (#6715)" \
    'grep -qF "лидар в URDF робота и сима один: <origin rpy=\"0 0 0\" xyz=\"-0.170806 -0.000331 0.4765\"/> (LIDAR_MOUNT_YAW_DEG=0 на время HIL)" "$WORK/out.log" && [ -n "$L_LIDAR_PROBE" ] && [ -n "$L_LOCK_TAKE" ] && [ "$L_LIDAR_PROBE" -lt "$L_LOCK_TAKE" ]'
# Съёмка (#5773): без настройки третьего файла compose нет, каталог кадров и камера за роботом песочнице не названы.
N_SIM_COMPOSE_STAGE=$(grep "docker compose .*docker/sim/compose.hil.yaml" "$WORK/ssh.log" | grep -c -E "compose\.stage\.yaml|SIM_STAGE_DIR=|SIM_CHASE_CAMERA")
check "on: съёмка по умолчанию выключена — оверлея камеры за роботом и каталога кадров в командах песочницы нет ($N_SIM_COMPOSE_STAGE)" \
    '[ "$N_SIM_COMPOSE" -gt 0 ] && [ "$N_SIM_COMPOSE_STAGE" -eq 0 ] && ! grep -q "съёмка включена" "$WORK/out.log"'
# Команды ROS стенда идут через ros_tool.sh (#5242): узел пробы не публикует в /parameter_events робота.
L_TOOL_SBX=$(line_of "sbx|test -x '$TOOL_SBX'" "$WORK/ssh.log")
L_TOOL_MAIN=$(line_of "main|test -x '$WORK/main/../common/scripts/ros_tool.sh'" "$WORK/ssh.log")
L_TOOL_SOUND=$(line_of "sound|test -x '$WORK/sound/../common/scripts/ros_tool.sh'" "$WORK/ssh.log")
check "on: ros_tool.sh проверен в чекауте песочницы и на Main и Sound до замка (#5242)" \
    '[ -n "$L_TOOL_SBX" ] && [ -n "$L_TOOL_MAIN" ] && [ -n "$L_TOOL_SOUND" ] && [ "$L_TOOL_SBX" -lt "$L_LOCK_TAKE" ] && [ "$L_TOOL_MAIN" -lt "$L_LOCK_TAKE" ] && [ "$L_TOOL_SOUND" -lt "$L_LOCK_TAKE" ]'
N_SIM_ROS=$(grep -c -E "docker exec .?t-hil-gazebo.? .*(ros2 |rob_box_sim\.hil )" "$WORK/ssh.log")
N_SIM_ROS_TOOL=$(grep -E "docker exec .?t-hil-gazebo.? .*(ros2 |rob_box_sim\.hil )" "$WORK/ssh.log" | grep -c -F "/ros_scripts/ros_tool.sh -m peer /entrypoint.sh ")
check "on: каждая команда ROS в контейнере сима идёт через ros_tool.sh -m peer ($N_SIM_ROS_TOOL из $N_SIM_ROS, #5242)" \
    '[ "$N_SIM_ROS" -gt 0 ] && [ "$N_SIM_ROS" -eq "$N_SIM_ROS_TOOL" ]'
check "on: проба линка в новом контейнере идёт через ros_tool.sh -m peer, обёртка службы в ней не зовётся (#5242)" \
    'grep -q "run --rm --no-deps -T gazebo /ros_scripts/ros_tool.sh -m peer python3 -m rob_box_sim.hil count --settle" "$WORK/ssh.log" && ! grep -q "gazebo /ros_scripts/ros_with_namespace.sh python3" "$WORK/ssh.log"'
check "on: проба e2e_mode на Sound Pi идёт через ros_tool.sh (#5242)" \
    'grep -q "^sound|docker exec .* /ros_scripts/ros_tool.sh bash -c .*ros2 param get /speaker_id_node e2e_mode" "$WORK/ssh.log"'
L_LOCK=$(line_of "lock-take" "$WORK/ssh.log")
L_STOPSSH=$(line_of "remote_pi.sh 'stop'" "$WORK/ssh.log")
L_STOPM=$(line_of "docker stop --time 20 ros2-control" "$WORK/docker.log")
check "on: ros2-control и lslidar остановлены" 'grep -q "stop --time 20 ros2-control" "$WORK/docker.log" && grep -q "stop --time 20 lslidar" "$WORK/docker.log"'
check "on: oak-d и ceiling-camera остановлены" 'grep -q "stop --time 20 oak-d" "$WORK/docker.log" && grep -q "stop --time 20 ceiling-camera" "$WORK/docker.log"'
check "on: узлы зрения vision-hailo и vision-face остановлены (#5412)" \
    'grep -q "stop --time 20 vision-hailo" "$WORK/docker.log" && grep -q "stop --time 20 vision-face" "$WORK/docker.log"'
check "on: контроллеры сима проверены до «HIL включён» (#5295)" \
    '[ "$(line_of "контроллеры сима active: joint_state_broadcaster diff_drive_controller" "$WORK/out.log")" -lt "$(line_of "HIL включён" "$WORK/out.log")" ] && ! grep -q "switch_controller" "$WORK/docker.log"'
L_SIMTIME=$(line_of "main.hil.yaml up -d --no-deps --pull never robot-state-publisher twist-mux proximity-guard followpath-watchdog rtabmap imu-filter nav2" "$WORK/docker.log")
L_SIMUP=$(line_of "compose.hil.yaml up -d --no-build zenoh-router gazebo" "$WORK/docker.log")
check "on: шесть сервисов пересозданы с compose.hil.yaml и --no-deps" '[ -n "$L_SIMTIME" ]'
check "on: порядок замок → stop моторов → sim time → сим" \
    '[ -n "$L_LOCK" ] && [ -n "$L_STOPM" ] && [ -n "$L_SIMUP" ] && [ "$L_STOPM" -lt "$L_SIMTIME" ] && [ "$L_SIMTIME" -lt "$L_SIMUP" ] && [ "$L_LOCK" -lt "$L_STOPSSH" ]'
# Ранний /hil/state (#6904): после замка и до остановки моторов, в teleop (его on не пересоздаёт), со сроком ros_tool.sh.
# Мир раннего /hil/state (#6905): Depot (HIL_EXPECT_WORLD) — без поля world, иначе имя файла без каталога и .sdf.
EARLY_FN=$(sed -n '/^early_state_msg() {/,/^}/p' "$REPO_ROOT/scripts/hil/hil.sh")
check "on: ранний /hil/state — для Depot без world, иначе имя файла мира (#6905)" \
    '[ "$(HIL_EXPECT_WORLD=depot HIL_SIM_WORLD=polygon bash -c "$EARLY_FN; early_state_msg")" = "{\"v\": 1, \"on\": true}" ] && [ "$(HIL_EXPECT_WORLD= HIL_SIM_WORLD=local/building_people.sdf bash -c "$EARLY_FN; early_state_msg")" = "{\"v\": 1, \"on\": true, \"world\": \"building_people\"}" ]'
L_EARLY=$(line_of "docker exec -d 'teleop' /ros_scripts/ros_tool.sh -t '240' ros2 topic pub -r 0.5 /hil/state std_msgs/msg/String" "$WORK/ssh.log")
check "on: ранний /hil/state — после замка, до остановки ros2-control, мир polygon, срок 240 с (#6904)" \
    '[ -n "$L_EARLY" ] && [ "$L_LOCK" -lt "$L_EARLY" ] && [ "$L_EARLY" -lt "$L_STOPSSH" ] && grep -qF "{\"v\": 1, \"on\": true, \"world\": \"polygon\"}" "$WORK/ssh.log" && grep -q "ранний /hil/state для консоли площадки (teleop, до 240 с)" "$WORK/out.log"'
check "on: USE_SIM_TIME=true у nav2 и rtabmap" '[ "$(cat "$WORK/state/nav2.simt")" = true ] && [ "$(cat "$WORK/state/rtabmap.simt")" = true ]'
check "on: ros2-control не поднимался" '! grep -E "up .*ros2-control" "$WORK/docker.log" && [ "$(cat "$WORK/state/ros2-control")" = exited ]'
check "on без HIL_CEILING_RELOC: perception не остановлен и не пересоздан, замок без пометки (#5896)" \
    '! grep -q -E "(up|stop) .*perception" "$WORK/docker.log" && ! grep -q "reloc=" "$WORK/tmp/hil.lock"'
EXPECT_SIM_ENV="HIL_ROBOT_ID='RBXTEST01' HIL_SANDBOX_IP='10.1.1.30' HIL_ZENOH_CONNECT='tcp/10.1.1.10:7447#iface=enp2s0,tcp/10.1.1.11:7447#iface=enp2s0,tcp/10.1.1.12:7447#iface=enp2s0'"
check "on: ROBOT_ID робота из .env Main Pi и провод с #iface" \
    'grep -qF "$EXPECT_SIM_ENV" "$WORK/ssh.log"'
EXPECT_MAPS="HIL_MAPS_DIR='$WORK/hilmaps'"
check "on: карта rtabmap — HIL_MAPS_DIR" 'grep -qF "$EXPECT_MAPS" "$WORK/ssh.log" && [ -d "$WORK/hilmaps" ]'
check "on: ни одна команда Main/Vision/песочницы не трогает /data и боевой ./maps" \
    '! grep -v "^sound|" "$WORK/ssh.log" | grep -E "/data|$WORK/main/maps|rtabmap\.db"'
check "on: Sound видит /data только как HIL-реестр и чтение боевого maps (maps-dump)" \
    '! grep "^sound|" "$WORK/ssh.log" | grep "/data" | grep -vE "maps-dump.*/data/voice_memory\.db|HIL_WAYPOINT_DB=./data/hil/waypoints\.db."'
# Оверлей, который применяется на Main Pi, тоже не ссылается на боевые пути.
check "compose.hil.yaml Main: /maps только из HIL_MAPS_DIR" \
    '! grep -E "^\s*- \./maps|/data" "$REPO_ROOT/docker/main/compose.hil.yaml" && [ "$(grep -c "HIL_MAPS_DIR:?" "$REPO_ROOT/docker/main/compose.hil.yaml")" -eq 4 ]'
check "compose.hil.yaml Main: nav2 сохраняет том free_spin (#4475)" \
    'grep -q "/home/ros2/rob_box_project/src/rob_box_teleop/rob_box_teleop:/opt/rob_box/teleop/rob_box_teleop:ro" "$REPO_ROOT/docker/main/compose.hil.yaml"'

# ── 3b. линк песочница ↔ робот — до остановки моторов (#5270) ─────────────
# Пустой HIL_SANDBOX_IFACE остаётся пустым: запас по Wi-Fi из документации — endpoint'ы без #iface.
reset_state
run_hil on HIL_SANDBOX_IP=10.1.1.250 HIL_SANDBOX_IFACE= FAKE_IFACE=wlo1 FAKE_IFACE_ADDR=10.1.1.250/24; rc=$?
EXPECT_WIFI_ENV="HIL_SANDBOX_IP='10.1.1.250' HIL_ZENOH_CONNECT='tcp/10.1.1.10:7447,tcp/10.1.1.11:7447,tcp/10.1.1.12:7447'"
check "on: пустой HIL_SANDBOX_IFACE — линк без привязки к интерфейсу (rc=$rc)" \
    '[ "$rc" -eq 0 ] && grep -qF "$EXPECT_WIFI_ENV" "$WORK/ssh.log" && ! grep -q "iface=" "$WORK/ssh.log"'
# Провод без несущей: отказ до замка, на роботе ничего не тронуто.
reset_state
run_hil on FAKE_IFACE_FLAGS=NO-CARRIER,BROADCAST,MULTICAST,UP; rc=$?
check "on: у интерфейса песочницы нет несущей — отказ до замка, робот не тронут (rc=$rc)" \
    '[ "$rc" -ne 0 ] && grep -q "у enp2s0 нет несущей" "$WORK/out.log" && [ ! -e "$WORK/tmp/hil.lock" ] && ! grep -q "lock-take" "$WORK/ssh.log" && ! grep -q "docker stop" "$WORK/docker.log" && ! grep -q "compose" "$WORK/docker.log"'
reset_state
run_hil on HIL_SANDBOX_IFACE=eth9; rc=$?
check "on: интерфейса песочницы нет — отказ до замка (rc=$rc)" \
    '[ "$rc" -ne 0 ] && grep -q "интерфейса eth9 нет" "$WORK/out.log" && [ ! -e "$WORK/tmp/hil.lock" ] && ! grep -q "lock-take" "$WORK/ssh.log"'
reset_state
run_hil on FAKE_IFACE_ADDR=; rc=$?
check "on: на интерфейсе нет адреса HIL_SANDBOX_IP — отказ до замка (rc=$rc)" \
    '[ "$rc" -ne 0 ] && grep -q "на enp2s0 нет адреса 10.1.1.30" "$WORK/out.log" && [ ! -e "$WORK/tmp/hil.lock" ] && ! grep -q "lock-take" "$WORK/ssh.log"'
reset_state
run_hil on HIL_SANDBOX_IP=10.1.1.250 HIL_SANDBOX_IFACE=; rc=$?
check "on: без привязки, адреса HIL_SANDBOX_IP нет ни на одном интерфейсе — отказ до замка (rc=$rc)" \
    '[ "$rc" -ne 0 ] && grep -q "адреса 10.1.1.250 нет ни на одном интерфейсе" "$WORK/out.log" && [ ! -e "$WORK/tmp/hil.lock" ]'
# Сим-образ не видит RSP робота: замок снят, моторы и контур не тронуты, пробный роутер погашен.
reset_state
run_hil on FAKE_NO_LINK=1; rc=$?
check "on: песочница не видит RSP робота — отказ, робот не тронут (rc=$rc)" \
    '[ "$rc" -ne 0 ] && grep -q "песочница не видит /robot_state_publisher робота" "$WORK/out.log" && grep -q "Робот не тронут, замок снят" "$WORK/out.log" && [ ! -e "$WORK/tmp/hil.lock" ] && ! grep -q "docker stop" "$WORK/docker.log" && ! grep -q "main.hil.yaml" "$WORK/docker.log" && ! grep -q "sound.hil.yaml" "$WORK/docker.log"'
check "on: отказ пробы линка — пробный роутер погашен, сырьё песочницы в выводе, штатный off не звался" \
    'grep -q "compose.hil.yaml down" "$WORK/docker.log" && [ ! -f "$WORK/state/t-hil-zenoh-router" ] && grep -q "сырьё линка: HIL_SANDBOX_IP=10.1.1.30 HIL_SANDBOX_IFACE=enp2s0" "$WORK/out.log" && ! grep -q "возвращаю робота в бой" "$WORK/out.log" && ! grep -q "HIL выключен" "$WORK/out.log"'
check "on: отказ пробы линка — снимков графа сделано HIL_LINK_PROBE_TRIES (3)" \
    '[ "$(grep -c "rob_box_sim.hil count --settle" "$WORK/ssh.log")" -eq 3 ]'
# Образа роутера на песочнице нет (#5242): отказ до замка, с командой сборки.
reset_state
run_hil on FAKE_NO_IMAGE="$ROUTER_IMAGE"; rc=$?
check "on: нет образа роутера песочницы — отказ до замка, названа команда сборки (rc=$rc)" \
    '[ "$rc" -ne 0 ] && grep -q "на песочнице нет образа роутера $ROUTER_IMAGE" "$WORK/out.log" && grep -q "docker build -t $ROUTER_IMAGE docker/common/zenoh-router" "$WORK/out.log" && [ ! -e "$WORK/tmp/hil.lock" ] && ! grep -q "lock-take" "$WORK/ssh.log" && ! grep -q "docker stop" "$WORK/docker.log"'
# Чекаут песочницы со старым compose.hil.yaml настройку не читает: роутер поднялся бы штатный.
reset_state
run_hil on FAKE_SANDBOX_ROUTER_IMAGE=eclipse/zenoh:1.10.2; rc=$?
check "on: роутер песочницы поднят не из HIL_ROUTER_IMAGE — отказ, робот не тронут (rc=$rc)" \
    '[ "$rc" -ne 0 ] && grep -q "роутер песочницы запущен из образа .eclipse/zenoh:1.10.2., а настроен $ROUTER_IMAGE" "$WORK/out.log" && grep -q "роутер песочницы не из образа $ROUTER_IMAGE" "$WORK/out.log" && grep -q "Робот не тронут, замок снят" "$WORK/out.log" && [ ! -e "$WORK/tmp/hil.lock" ] && ! grep -q "docker stop" "$WORK/docker.log"'
check "on: чужой образ роутера песочницы — пробный роутер погашен, граф не снимался, причина названа верно" \
    'grep -q "compose.hil.yaml down" "$WORK/docker.log" && [ ! -f "$WORK/state/t-hil-zenoh-router" ] && ! grep -q "rob_box_sim.hil count --settle" "$WORK/ssh.log" && ! grep -q "песочница не видит" "$WORK/out.log"'
# Камера (#5790): URDF робота и сима ставят её по-разному или не собираются — отказ до замка, робот не тронут.
OLD_CAM='rpy="0 0 0" xyz="-0.115772 -0.000238 0.4595"'
for cam_case in "FAKE_CAM_SIM=$OLD_CAM|стоит по-разному" "FAKE_CAM_MAIN=$OLD_CAM|стоит по-разному" \
                "FAKE_CAM_MAIN=__NONE__|URDF робота не собран" "FAKE_CAM_SIM=__NONE__|URDF сима не собран"; do
    reset_state
    run_hil on "${cam_case%%|*}"; rc=$?
    check "on: ${cam_case%%|*} — отказ до замка, робот не тронут (rc=$rc, #5790)" \
        '[ "$rc" -ne 0 ] && grep -q "камера.*${cam_case#*|}" "$WORK/out.log" && [ ! -e "$WORK/tmp/hil.lock" ] && ! grep -q "lock-take" "$WORK/ssh.log" && ! grep -q "docker stop" "$WORK/docker.log"'
done
reset_state
run_hil on FAKE_CAM_SIM="$OLD_CAM"; rc=$?
check "on: камера по-разному — в отказе обе позы и что обновить (rc=$rc, #5790)" \
    'grep -qF "робот <origin rpy=\"0 -0.2617993877991494 0\"" "$WORK/out.log" && grep -qF "сим <origin rpy=\"0 0 0\" xyz=\"-0.115772" "$WORK/out.log" && grep -q "Обнови отстающую сторону" "$WORK/out.log"'
# Лидар (#6715): чекаут робота с #6728 без #6729 (−7,7° без условия) или xacro не собран — отказ до замка, робот не тронут.
LIDAR_YAWED='rpy="0 0 -0.13439035240356337" xyz="-0.170806 -0.000331 0.4765"'
for lidar_case in "FAKE_LIDAR_MAIN=$LIDAR_YAWED|стоит по-разному" "FAKE_LIDAR_SIM=$LIDAR_YAWED|стоит по-разному"; do
    reset_state
    run_hil on "${lidar_case%%|*}"; rc=$?
    check "on: ${lidar_case%%|*} — отказ до замка, робот не тронут (rc=$rc, #6715)" \
        '[ "$rc" -ne 0 ] && grep -q "лидар.*${lidar_case#*|}" "$WORK/out.log" && [ ! -e "$WORK/tmp/hil.lock" ] && ! grep -q "lock-take" "$WORK/ssh.log" && ! grep -q "docker stop" "$WORK/docker.log"'
done
# Добавочный наклон 15°: тот же угол уходит в оба xacro; compose песочницы обязан его передавать.
reset_state
run_hil on HIL_CAMERA_TILT_UP_DEG=15; rc=$?
check "on: добавочный наклон 15° — оба xacro собраны с ним, compose песочницы проверен, стенд включён (rc=$rc, #5790)" \
    '[ "$rc" -eq 0 ] && grep -q "^main|docker exec -e CAMERA_TILT_UP_DEG='"'"'15'"'"' robot-state-publisher" "$WORK/ssh.log" && grep -q "^sbx|docker run --rm -e CAMERA_TILT_UP_DEG='"'"'15'"'"' " "$WORK/ssh.log" && grep -q "^sbx|grep -q SIM_CAMERA_TILT_UP_DEG " "$WORK/ssh.log" && grep -qF "(добавочный наклон 15°)" "$WORK/out.log"'
run_hil off
reset_state
printf '%s\n' '# чекаут песочницы до #5790' > "$WORK/sbx/docker/sim/compose.hil.yaml"
run_hil on HIL_CAMERA_TILT_UP_DEG=15; rc=$?
check "on: добавочный наклон 15°, compose песочницы его не передаёт — отказ до замка (rc=$rc, #5790)" \
    '[ "$rc" -ne 0 ] && grep -q "добавочный наклон камеры 15°: compose песочницы" "$WORK/out.log" && [ ! -e "$WORK/tmp/hil.lock" ] && ! grep -q "lock-take" "$WORK/ssh.log" && ! grep -q "docker stop" "$WORK/docker.log"'
# При нуле compose песочницы не проверяется: чекаут песочницы до #5790 стенду не мешает.
reset_state
run_hil on; rc=$?
check "on: добавочный наклон 0 — compose песочницы не проверяется, старый чекаут песочницы не мешает (rc=$rc, #5790)" \
    '[ "$rc" -eq 0 ] && ! grep -q "^sbx|grep -q SIM_CAMERA_TILT_UP_DEG" "$WORK/ssh.log"'
run_hil off
printf '%s\n' "$TILT_SBX_LINE" > "$WORK/sbx/docker/sim/compose.hil.yaml"
# Чекаут песочницы или плата без ros_tool.sh (#5242): отказ до замка, робот не тронут.
reset_state
rm -f "$TOOL_SBX"
run_hil on; rc=$?
put_tools
check "on: в чекауте песочницы нет ros_tool.sh — отказ до замка, ни одна служба робота не остановлена (rc=$rc)" \
    '[ "$rc" -ne 0 ] && grep -q "в чекауте песочницы .* нет docker/common/scripts/ros_tool.sh — обнови его до develop" "$WORK/out.log" && ! grep -q "lock-take" "$WORK/ssh.log" && [ ! -f "$WORK/tmp/hil.lock" ] && ! grep -q "stop" "$WORK/docker.log"'
reset_state
rm -f "$TOOL_PI"
run_hil on; rc=$?
put_tools
check "on: на плате нет ros_tool.sh — отказ до замка с подсказкой про деплой (rc=$rc)" \
    '[ "$rc" -ne 0 ] && grep -q "на main нет .*common/scripts/ros_tool.sh — на плате нужен деплой develop" "$WORK/out.log" && ! grep -q "lock-take" "$WORK/ssh.log" && [ ! -f "$WORK/tmp/hil.lock" ]'
# Образ роутера задаётся настройкой: штатный — для сравнения.
reset_state
run_hil on HIL_ROUTER_IMAGE=eclipse/zenoh:1.10.2; rc=$?
check "on: HIL_ROUTER_IMAGE=eclipse/zenoh:1.10.2 — стенд поднят со штатным роутером песочницы (rc=$rc)" \
    '[ "$rc" -eq 0 ] && grep -q "sbx|docker image inspect .eclipse/zenoh:1.10.2." "$WORK/ssh.log" && grep -q "роутер песочницы: образ eclipse/zenoh:1.10.2" "$WORK/out.log" && ! grep -q "$ROUTER_IMAGE" "$WORK/ssh.log"'
run_hil off; rc=$?
check "off после on со штатным роутером песочницы: выход 0 (rc=$rc)" '[ "$rc" -eq 0 ]'
# Имя образа уходит в команду на песочнице: чужие символы — отказ до ssh.
for bad in "bad image" "x;reboot" '$(id)' "-rf"; do
    reset_state
    run_hil on HIL_ROUTER_IMAGE="$bad"; rc=$?
    check "on отказывает при HIL_ROUTER_IMAGE='$bad' (rc=$rc), ssh не вызывался" \
        '[ "$rc" -ne 0 ] && grep -q "HIL_ROUTER_IMAGE=" "$WORK/out.log" && [ ! -s "$WORK/ssh.log" ]'
done
# Камера сима включается настройкой: размер, частота и качество доходят до compose песочницы и названы в журнале.
reset_state
run_hil on HIL_SIM_CAMERA=true HIL_SIM_CAMERA_HZ=8 HIL_SIM_CAMERA_WIDTH=320 HIL_SIM_CAMERA_HEIGHT=180 HIL_SIM_CAMERA_QUALITY=60 HIL_CAMERA_TILT_UP_DEG=0; rc=$?
N_SIM_COMPOSE=$(grep -c "docker compose .*docker/sim/compose.hil.yaml" "$WORK/ssh.log")
N_SIM_COMPOSE_CAM=$(grep "docker compose .*docker/sim/compose.hil.yaml" "$WORK/ssh.log" | grep -c " SIM_CAMERA='true' SIM_CAMERA_HZ='8' SIM_CAMERA_WIDTH='320' SIM_CAMERA_HEIGHT='180' SIM_CAMERA_STREAM_HZ='8' SIM_CAMERA_STREAM_QUALITY='60' ")
check "on: HIL_SIM_CAMERA=true — compose песочницы получает камеру при каждом вызове ($N_SIM_COMPOSE_CAM из $N_SIM_COMPOSE, rc=$rc)" \
    '[ "$rc" -eq 0 ] && [ "$N_SIM_COMPOSE" -gt 0 ] && [ "$N_SIM_COMPOSE" -eq "$N_SIM_COMPOSE_CAM" ]'
check "on: HIL_SIM_CAMERA=true — в журнале размер, частота, качество и тема потока" \
    'grep -q "камера сима включена: 320x180, 8 кадров в секунду, JPEG 60 → /camera/camera/color/image_raw/compressed" "$WORK/out.log"'
check "on: HIL_CAMERA_TILT_UP_DEG=0 — без добавочного наклона и в симе, и в URDF робота (#5790)" \
    '! grep "docker compose .*docker/sim/compose.hil.yaml" "$WORK/ssh.log" | grep -v -q " SIM_CAMERA_TILT_UP_DEG='"'"'0'"'"'" && grep "^main|" "$WORK/ssh.log" | grep "main.hil.yaml.* up " | grep -q "HIL_CAMERA_TILT_UP_DEG='"'"'0'"'"' "'
run_hil off; rc=$?
check "off после on с камерой сима: выход 0 (rc=$rc)" '[ "$rc" -eq 0 ]'
# Значения камеры уходят в команду на песочнице и в URDF: не true/false и не целое в пределах — отказ до ssh.
for bad in "HIL_SIM_CAMERA=yes" "HIL_SIM_CAMERA=true;reboot" "HIL_SIM_CAMERA_HZ=0" "HIL_SIM_CAMERA_HZ=31" "HIL_SIM_CAMERA_HZ=5.5" \
           "HIL_SIM_CAMERA_WIDTH=1281" 'HIL_SIM_CAMERA_WIDTH=$(id)' "HIL_SIM_CAMERA_HEIGHT=89" "HIL_SIM_CAMERA_QUALITY=101" "HIL_SIM_CAMERA_QUALITY=-1" \
           "HIL_CAMERA_TILT_UP_DEG=31" "HIL_CAMERA_TILT_UP_DEG=-5" "HIL_CAMERA_TILT_UP_DEG=7.5" 'HIL_CAMERA_TILT_UP_DEG=15;id'; do
    reset_state
    run_hil on "$bad"; rc=$?
    check "on отказывает при $bad (rc=$rc), ssh не вызывался" \
        '[ "$rc" -ne 0 ] && grep -q "${bad%%=*}=" "$WORK/out.log" && [ ! -s "$WORK/ssh.log" ]'
done
# Срок сироты (#4607) — дробный параметр узла: на число без точки сторож упал бы при старте. Отказ до ssh.
for bad in 600 0.5 "1,5" "600.0;id"; do
    reset_state
    run_hil on HIL_ORPHAN_TIMEOUT_S="$bad"; rc=$?
    check "on отказывает при HIL_ORPHAN_TIMEOUT_S='$bad' (rc=$rc), ssh не вызывался" \
        '[ "$rc" -ne 0 ] && grep -q "HIL_ORPHAN_TIMEOUT_S=" "$WORK/out.log" && [ ! -s "$WORK/ssh.log" ]'
done
# Съёмка (#5773): флаг добавляет третий файл compose, каталог кадров и размеры камеры за роботом; каталог создаётся
# на песочнице до подъёма сима, в журнале — размер, частота и куда пишутся кадры.
reset_state
rm -rf "$WORK/stage_x"
run_hil on HIL_SIM_STAGE=true HIL_SIM_STAGE_DIR="$WORK/stage_x" HIL_SIM_STAGE_HZ=12 HIL_SIM_STAGE_WIDTH=960 HIL_SIM_STAGE_HEIGHT=540; rc=$?
STAGE_ENV=" SIM_STAGE_DIR='$WORK/stage_x' SIM_CHASE_CAMERA_HZ='12' SIM_CHASE_CAMERA_WIDTH='960' SIM_CHASE_CAMERA_HEIGHT='540' "
N_SIM_COMPOSE=$(grep -c "docker compose .*docker/sim/compose.hil.yaml" "$WORK/ssh.log")
N_SIM_COMPOSE_ENV=$(grep "docker compose .*docker/sim/compose.hil.yaml" "$WORK/ssh.log" | grep -c -F -- "$STAGE_ENV")
N_SIM_UP=$(grep "docker compose .*docker/sim/compose.hil.yaml" "$WORK/ssh.log" | grep -c " up -d ")
N_SIM_UP_STAGE=$(grep "docker compose .*docker/sim/compose.hil.yaml" "$WORK/ssh.log" | grep -c -- "-f docker/sim/compose.hil.yaml -f docker/sim/compose.stage.yaml up -d ")
check "on: HIL_SIM_STAGE=true — каталог кадров и размеры камеры за роботом получает каждый вызов compose песочницы ($N_SIM_COMPOSE_ENV из $N_SIM_COMPOSE, rc=$rc)" \
    '[ "$rc" -eq 0 ] && [ "$N_SIM_COMPOSE" -gt 0 ] && [ "$N_SIM_COMPOSE" -eq "$N_SIM_COMPOSE_ENV" ]'
check "on: HIL_SIM_STAGE=true — сим поднят с оверлеем съёмки третьим файлом ($N_SIM_UP_STAGE из $N_SIM_UP)" \
    '[ "$N_SIM_UP" -gt 0 ] && [ "$N_SIM_UP" -eq "$N_SIM_UP_STAGE" ]'
L_STAGE_DIR=$(line_of "sbx|mkdir -p '$WORK/stage_x'" "$WORK/ssh.log")
L_GAZEBO_UP=$(line_of "compose.stage.yaml up -d --no-build zenoh-router gazebo" "$WORK/ssh.log")
check "on: HIL_SIM_STAGE=true — каталог кадров создан на песочнице до подъёма gazebo" \
    '[ -d "$WORK/stage_x" ] && [ -n "$L_STAGE_DIR" ] && [ -n "$L_GAZEBO_UP" ] && [ "$L_STAGE_DIR" -lt "$L_GAZEBO_UP" ]'
check "on: HIL_SIM_STAGE=true — в журнале размер, частота и каталог кадров" \
    'grep -q "съёмка включена: камера за роботом 960x540, 12 кадров в секунду → sbx:$WORK/stage_x/frames/chase" "$WORK/out.log"'
run_hil off; rc=$?
check "off после on со съёмкой: выход 0 без флага съёмки (rc=$rc)" '[ "$rc" -eq 0 ]'
# Каталог кадров уходит в команду на песочнице и в том контейнера: не абсолютный путь из разрешённых символов,
# . и .. в пути, размеры и частота не целые в пределах — отказ до ssh.
for bad in "HIL_SIM_STAGE=yes" "HIL_SIM_STAGE=true;reboot" "HIL_SIM_STAGE_DIR=stage" 'HIL_SIM_STAGE_DIR=/tmp/$(id)' \
           "HIL_SIM_STAGE_DIR=/tmp/a b" "HIL_SIM_STAGE_DIR=/tmp/../etc" "HIL_SIM_STAGE_DIR=/tmp/./x" "HIL_SIM_STAGE_HZ=0" \
           "HIL_SIM_STAGE_HZ=31" "HIL_SIM_STAGE_HZ=7.5" "HIL_SIM_STAGE_WIDTH=1921" "HIL_SIM_STAGE_HEIGHT=89"; do
    reset_state
    run_hil on HIL_SIM_STAGE=true "$bad"; rc=$?
    check "on отказывает при HIL_SIM_STAGE=true и $bad (rc=$rc), ssh не вызывался" \
        '[ "$rc" -ne 0 ] && grep -q "${bad%%=*}=" "$WORK/out.log" && [ ! -s "$WORK/ssh.log" ]'
done
# ── 10. зрение на кадре камеры сима (#5801) ───────────────────────────────
# Без флага узлы зрения в HIL стоят, как раньше (#5412): ни оверлея, ни декодера, ни отпечатка галереи.
reset_state
run_hil on HIL_SIM_CAMERA=true; rc=$?
N_VISION_OVERLAY=$(grep -c -E "vision\.hil\.yaml'? .*(up|run)|hil-camera-decoder'? *$|tree-print" "$WORK/ssh.log")
check "on без HIL_SIM_VISION: оверлей зрения не применяется, декодера и отпечатка галереи нет ($N_VISION_OVERLAY, rc=$rc)" \
    '[ "$rc" -eq 0 ] && [ "$N_VISION_OVERLAY" -eq 0 ] && [ "$(cat "$WORK/state/vision-face")" = exited ] && [ "$(cat "$WORK/state/vision-hailo")" = exited ] && [ ! -e "$WORK/state/hil-camera-decoder" ]'
run_hil off; rc=$?
check "off после on без зрения: выход 0, про галерею лиц ни строки (rc=$rc)" \
    '[ "$rc" -eq 0 ] && ! grep -q "галере" "$WORK/out.log"'
# Флаг без камеры сима и негодные значения — отказ до ssh: значения уходят в команду compose на Vision Pi.
reset_state
run_hil on HIL_SIM_VISION=true; rc=$?
check "on отказывает при HIL_SIM_VISION=true без камеры сима (rc=$rc), ssh не вызывался" \
    '[ "$rc" -ne 0 ] && grep -q "HIL_SIM_VISION=true без HIL_SIM_CAMERA=true" "$WORK/out.log" && [ ! -s "$WORK/ssh.log" ]'
for bad in "HIL_SIM_VISION=yes" "HIL_SIM_VISION=true;reboot" "HIL_SIM_VISION_HZ=0" "HIL_SIM_VISION_HZ=31" "HIL_SIM_VISION_HZ=2.5" \
           "HIL_FACE_STORE=/data/faces" "HIL_FACE_STORE=/data/faces/hil" "HIL_FACE_STORE=faces_hil" "HIL_FACE_STORE=/data/a b" \
           'HIL_FACE_STORE=/data/$(id)' "HIL_FACE_STORE=/data/.." "HIL_FACE_STORE=/tmp/faces" "HIL_VISION_READY_S=soon" \
           "HIL_VISION_FRAME_S=-1"; do
    reset_state
    run_hil on HIL_SIM_CAMERA=true HIL_SIM_VISION=true "$bad"; rc=$?
    check "on отказывает при HIL_SIM_VISION=true и $bad (rc=$rc), ssh не вызывался" \
        '[ "$rc" -ne 0 ] && grep -q "${bad%%=*}=" "$WORK/out.log" && [ ! -s "$WORK/ssh.log" ]'
done
# Успех. Порядок: узлы зрения остановлены → образы закреплены, отпечаток боевой галереи снят → сим →
# декодер → его первый кадр → узлы зрения с оверлеем. Декодер получает образ узлов зрения из закрепления.
reset_state
rm -rf "$WORK/vision/data"; mkdir -p "$WORK/vision/data/faces/p1"
echo '{"name": "Денчик"}' > "$WORK/vision/data/faces/p1/meta.json"
run_hil on HIL_SIM_CAMERA=true HIL_SIM_VISION=true HIL_SIM_VISION_HZ=4 HIL_FACE_STORE=/data/faces_stand; rc=$?
check "on со зрением: выход 0 (rc=$rc)" '[ "$rc" -eq 0 ]' || cat "$WORK/out.log"
VISION_FILES="-f docker-compose.yaml -f '$WORK/remote/vision.images.yaml' -f '$WORK/remote/vision.hil.yaml'"
VISION_ENV="HIL_VISION_IMAGE='ghcr.io/krikz/rob_box:vision-hailo-humble-dev-abc' HIL_FACE_STORE='/data/faces_stand' HIL_DECODER_SCRIPT='$WORK/remote/camera_decoder.py' HIL_SIM_VISION_HZ='4' HIL_SIM_DEPTH='false'"
L_VISION_STOP=$(line_of "vision|.*remote_pi.sh 'stop' 'oak-d' 'ceiling-camera' 'vision-hailo' 'vision-face'" "$WORK/ssh.log")
L_VISION_PIN=$(line_of "vision|.*remote_pi.sh 'pin' '$WORK/vision' '$WORK/remote/vision.images.yaml' 'HIL on since" "$WORK/ssh.log")
L_FACES_BEFORE=$(line_of "vision|.*remote_pi.sh tree-print '$WORK/vision/data/faces'" "$WORK/ssh.log")
L_GAZEBO_UP=$(line_of "up -d --no-build zenoh-router gazebo" "$WORK/ssh.log")
L_DECODER_UP=$(grep -n -F -- "$VISION_ENV docker compose $VISION_FILES up -d --no-deps --pull never hil-camera-decoder" "$WORK/ssh.log" | head -n 1 | cut -d: -f1)
L_DECODER_LOGS=$(line_of "vision|docker logs 'hil-camera-decoder'" "$WORK/ssh.log")
L_NODES_UP=$(grep -n -F -- "$VISION_ENV docker compose $VISION_FILES up -d --no-deps --pull never vision-hailo vision-face" "$WORK/ssh.log" | head -n 1 | cut -d: -f1)
check "on со зрением: узлы зрения остановлены → образы закреплены с пометкой замка → отпечаток боевой галереи → сим" \
    '[ -n "$L_VISION_STOP" ] && [ -n "$L_VISION_PIN" ] && [ -n "$L_FACES_BEFORE" ] && [ -n "$L_GAZEBO_UP" ] && [ "$L_VISION_STOP" -lt "$L_VISION_PIN" ] && [ "$L_VISION_PIN" -lt "$L_FACES_BEFORE" ] && [ "$L_FACES_BEFORE" -lt "$L_GAZEBO_UP" ]'
check "on со зрением: сим → декодер (образ из закрепления, галерея, частота) → его журнал → узлы зрения с тем же оверлеем" \
    '[ -n "$L_DECODER_UP" ] && [ -n "$L_DECODER_LOGS" ] && [ -n "$L_NODES_UP" ] && [ "$L_GAZEBO_UP" -lt "$L_DECODER_UP" ] && [ "$L_DECODER_UP" -lt "$L_DECODER_LOGS" ] && [ "$L_DECODER_LOGS" -lt "$L_NODES_UP" ]'
check "on со зрением: оверлей и декодер доставлены на Vision Pi такими, как в репозитории" \
    'cmp -s "$REPO_ROOT/docker/vision/compose.hil.yaml" "$WORK/remote/vision.hil.yaml" && cmp -s "$REPO_ROOT/scripts/hil/vision/camera_decoder.py" "$WORK/remote/camera_decoder.py"'
check "on со зрением: узлы зрения работают на галерее стенда, камеры робота стоят, декодер из образа узлов зрения" \
    '[ "$(cat "$WORK/state/vision-face.facestore")" = /data/faces_stand ] && [ "$(cat "$WORK/state/vision-face")" = running ] && [ "$(cat "$WORK/state/vision-hailo")" = running ] && [ "$(cat "$WORK/state/oak-d")" = exited ] && [ "$(cat "$WORK/state/ceiling-camera")" = exited ] && [ "$(cat "$WORK/state/hil-camera-decoder.cimage")" = "ghcr.io/krikz/rob_box:vision-hailo-humble-dev-abc" ]'
L_VISION_OK=$(line_of "зрение работает на кадре камеры сима: vision-hailo vision-face готовы, галерея лиц стенда /data/faces_stand" "$WORK/out.log")
L_HIL_ON=$(line_of "HIL включён" "$WORK/out.log")
check "on со зрением: «зрение работает» сказано до «HIL включён», первый кадр декодера назван" \
    '[ -n "$L_VISION_OK" ] && [ -n "$L_HIL_ON" ] && [ "$L_VISION_OK" -lt "$L_HIL_ON" ] && grep -q "декодер отдал кадр: первый кадр: 1280x720 camera_color_optical_frame" "$WORK/out.log"'
check "on со зрением: отпечаток боевой галереи лиц лежит на Vision Pi (один файл)" \
    'grep -q "^файлов 1 sha256 [0-9a-f]\{64\}$" "$WORK/remote/vision.faces.before"'
# off — без флага (как и после съёмки): декодер убран до закрепления, узлы зрения остановлены до сверки, галерея
# сверена до их возврата, образы — из закрепления on, узлы зрения возвращены без оверлея.
: > "$WORK/ssh.log"
run_hil off; rc=$?
L_DECODER_RM=$(line_of "vision|docker rm -f 'hil-camera-decoder'" "$WORK/ssh.log")
L_NODES_STOP=$(line_of "vision|.*remote_pi.sh 'stop' 'vision-hailo' 'vision-face'" "$WORK/ssh.log")
L_FACES_AFTER=$(line_of "vision|.*remote_pi.sh 'tree-print' '$WORK/vision/data/faces'" "$WORK/ssh.log")
L_VISION_BACK=$(line_of "vision|.*remote_pi.sh 'compose' '$WORK/vision' '-f' 'docker-compose.yaml' '-f' '$WORK/remote/vision.images.yaml' 'up' '-d' '--no-deps' '--pull' 'never' 'oak-d' 'ceiling-camera' 'vision-hailo' 'vision-face'" "$WORK/ssh.log")
check "off после зрения: выход 0 (rc=$rc), декодер убран → узлы зрения остановлены → галерея сверена → узлы возвращены без оверлея" \
    '[ "$rc" -eq 0 ] && [ -n "$L_DECODER_RM" ] && [ -n "$L_NODES_STOP" ] && [ -n "$L_FACES_AFTER" ] && [ -n "$L_VISION_BACK" ] && [ "$L_DECODER_RM" -lt "$L_NODES_STOP" ] && [ "$L_NODES_STOP" -lt "$L_FACES_AFTER" ] && [ "$L_FACES_AFTER" -lt "$L_VISION_BACK" ]'
check "off после зрения: образы Vision взяты из закрепления on, заново не закреплялись" \
    'grep -q "образы — из закрепления on ($WORK/remote/vision.images.yaml)" "$WORK/out.log" && ! grep -q "vision|.*remote_pi.sh '"'"'pin'"'"'" "$WORK/ssh.log"'
check "off после зрения: галерея лиц не изменилась — сказано, отпечаток убран, узел лиц снова на боевой галерее, декодера нет" \
    'grep -q "боевая галерея лиц за HIL не изменилась (файлов 1 sha256 " "$WORK/out.log" && [ ! -e "$WORK/remote/vision.faces.before" ] && [ ! -e "$WORK/state/vision-face.facestore" ] && [ ! -e "$WORK/state/hil-camera-decoder" ] && grep -q "HIL выключен, робот в боевом режиме" "$WORK/out.log"'
# Глубина сима (#7302): без зрения и негодное значение — отказ до ssh; старый образ сима — отказ до замка; включена —
# сенсор песочнице и флаг узлам зрения уходят одним и тем же решением.
for bad in "HIL_SIM_DEPTH=true" "HIL_SIM_VISION=true HIL_SIM_DEPTH=yes"; do
    reset_state
    # shellcheck disable=SC2086
    run_hil on HIL_SIM_CAMERA=true $bad; rc=$?
    check "on отказывает при $bad (rc=$rc), ssh не вызывался" \
        '[ "$rc" -ne 0 ] && grep -q "HIL_SIM_DEPTH=" "$WORK/out.log" && [ ! -s "$WORK/ssh.log" ]'
done
reset_state
printf '%s\n' '# чекаут песочницы до #7302' > "$WORK/sbx/docker/sim/compose.yaml"
run_hil on HIL_SIM_CAMERA=true HIL_SIM_VISION=true HIL_SIM_DEPTH=true; rc=$?
check "on с глубиной: compose песочницы её не передаёт — отказ (rc=$rc) до замка и остановки моторов" \
    '[ "$rc" -ne 0 ] && grep -q "не передаёт SIM_DEPTH" "$WORK/out.log" && ! grep -q "lock-take" "$WORK/ssh.log" && ! grep -q "remote_pi.sh .stop." "$WORK/ssh.log"'
cp "$REPO_ROOT/docker/sim/compose.yaml" "$WORK/sbx/docker/sim/compose.yaml"
reset_state
run_hil on HIL_SIM_CAMERA=true HIL_SIM_VISION=true HIL_SIM_DEPTH=true FAKE_SIM_NO_DEPTH=1; rc=$?
check "on с глубиной: образ сима её не знает — отказ (rc=$rc) до замка и остановки моторов" \
    '[ "$rc" -ne 0 ] && grep -q "нет сенсора oak_depth_sensor" "$WORK/out.log" && ! grep -q "lock-take" "$WORK/ssh.log" && ! grep -q "remote_pi.sh .stop." "$WORK/ssh.log"'
reset_state
run_hil on HIL_SIM_CAMERA=true HIL_SIM_VISION=true HIL_SIM_VISION_HZ=4 HIL_SIM_DEPTH=true; rc=$?
N_DEPTH_SBX=$(grep "docker compose .*docker/sim/compose.hil.yaml" "$WORK/ssh.log" | grep -c " SIM_DEPTH='true' SIM_DEPTH_HZ='4'")
N_DEPTH_NODES=$(grep -c "HIL_SIM_DEPTH='true' docker compose .*vision.hil.yaml' up -d --no-deps --pull never vision-hailo vision-face" "$WORK/ssh.log")
check "on с глубиной: сенсор песочнице ($N_DEPTH_SBX), флаг узлам зрения ($N_DEPTH_NODES), rc=$rc" \
    '[ "$rc" -eq 0 ] && [ "$N_DEPTH_SBX" -ge 1 ] && [ "$N_DEPTH_NODES" -eq 1 ] && grep -q "глубина сима: true, галерея лиц стенда" "$WORK/out.log"'
run_hil off >/dev/null 2>&1
# Боевая галерея изменилась за HIL — off возвращает робота, говорит об этом и выходит с кодом 3; отпечаток остаётся.
reset_state
rm -rf "$WORK/vision/data"; mkdir -p "$WORK/vision/data/faces/p1"
echo '{"name": "Денчик"}' > "$WORK/vision/data/faces/p1/meta.json"
run_hil on HIL_SIM_CAMERA=true HIL_SIM_VISION=true; rc=$?
mkdir -p "$WORK/vision/data/faces/p2"; echo '{"name": null}' > "$WORK/vision/data/faces/p2/meta.json"
run_hil off; rc_off=$?
check "off: боевая галерея лиц изменилась за HIL — выход 3 (on rc=$rc, off rc=$rc_off), робот возвращён, отпечаток оставлен" \
    '[ "$rc" -eq 0 ] && [ "$rc_off" -eq 3 ] && grep -q "боевая галерея лиц за HIL ИЗМЕНИЛАСЬ: до on — файлов 1 sha256 .*; сейчас — файлов 2 sha256 " "$WORK/out.log" && grep -q "HIL выключен, робот в боевом режиме, НО боевая галерея лиц изменилась за HIL" "$WORK/out.log" && [ -f "$WORK/remote/vision.faces.before" ] && [ ! -e "$WORK/tmp/hil.lock" ] && [ "$(cat "$WORK/state/vision-face")" = running ]'
rm -rf "$WORK/vision/data"
# Декодер не отдал кадр (камера сима не идёт) — отказ, узлы зрения не поднимались, робот возвращён в бой.
reset_state
run_hil on HIL_SIM_CAMERA=true HIL_SIM_VISION=true HIL_VISION_FRAME_S=1 FAKE_DECODER_LOGS="[INFO] узел запущен"; rc=$?
N_NODES_UP=$(grep -c "vision.hil.yaml' up -d --no-deps --pull never vision-hailo vision-face" "$WORK/ssh.log")
check "on со зрением: декодер молчит — отказ (rc=$rc), узлы зрения с оверлеем не поднимались ($N_NODES_UP), журнал декодера показан" \
    '[ "$rc" -ne 0 ] && [ "$N_NODES_UP" -eq 0 ] && grep -q "за 1 с декодер не отдал ни одного кадра" "$WORK/out.log" && grep -q "узел запущен" "$WORK/out.log"'
check "on со зрением: после отказа робот возвращён — замка нет, декодера нет, узлы зрения работают без оверлея" \
    '[ ! -e "$WORK/tmp/hil.lock" ] && [ ! -e "$WORK/state/hil-camera-decoder" ] && [ "$(cat "$WORK/state/vision-face")" = running ] && [ ! -e "$WORK/state/vision-face.facestore" ] && ! grep -q "HIL включён" "$WORK/out.log"'
# Узел лиц поднялся, но галерея у него не стенда — отказ: боевую галерею стенд не пишет.
reset_state
run_hil on HIL_SIM_CAMERA=true HIL_SIM_VISION=true FAKE_FACE_STORE_IGNORED=1; rc=$?
check "on со зрением: у vision-face галерея не стенда — отказ (rc=$rc), робот возвращён" \
    '[ "$rc" -ne 0 ] && grep -q "у vision-face FACE_STORE_ROOT=.unset., ждали ./data/faces_hil. — галерея боевая" "$WORK/out.log" && [ ! -e "$WORK/tmp/hil.lock" ] && ! grep -q "HIL включён" "$WORK/out.log"'
# Успех: проба идёт после замка и до остановки моторов.
reset_state
run_hil on; rc=$?
L_LOCK=$(line_of "lock-take" "$WORK/ssh.log")
L_PROBE=$(line_of "rob_box_sim.hil count --settle '8'" "$WORK/ssh.log")
L_STOPSSH=$(line_of "remote_pi.sh 'stop'" "$WORK/ssh.log")
check "on: проба линка после замка и до остановки моторов (rc=$rc)" \
    '[ "$rc" -eq 0 ] && [ -n "$L_LOCK" ] && [ -n "$L_PROBE" ] && [ -n "$L_STOPSSH" ] && [ "$L_LOCK" -lt "$L_PROBE" ] && [ "$L_PROBE" -lt "$L_STOPSSH" ] && grep -q "линк есть: песочница видит /robot_state_publisher робота" "$WORK/out.log"'

# ── 4. замок уже есть ─────────────────────────────────────────────────────
reset_state
echo "HIL on since earlier" > "$WORK/tmp/hil.lock"
run_hil on; rc=$?
check "on при замке: отказ (rc=$rc), моторы и сим не тронуты" \
    '[ "$rc" -ne 0 ] && ! grep -q "stop" "$WORK/docker.log" && ! grep -q "compose" "$WORK/docker.log"'

# ── 4a. два запуска с одной картой ────────────────────────────────────────
reset_state
token_a=0123456789abcdef0123456789abcdef
token_b=abcdef0123456789abcdef0123456789
run_hil on HIL_RUN_TOKEN="invalid token"; rc=$?
check "on: некорректный токен отклонён до ssh" '[ "$rc" -ne 0 ] && [ ! -s "$WORK/ssh.log" ]'
run_hil on HIL_RUN_TOKEN="$token_a"; rc=$?
check "on: токен записан в полученный замок перед maps" \
    '[ "$rc" -eq 0 ] && grep -qF " token=$token_a maps=$WORK/hilmaps" "$WORK/tmp/hil.lock"'
: > "$WORK/docker.log"
run_hil on HIL_RUN_TOKEN="$token_b"; rc=$?
check "on: второй запуск с той же картой не меняет замок и сервисы" \
    '[ "$rc" -ne 0 ] && grep -qF " token=$token_a maps=$WORK/hilmaps" "$WORK/tmp/hil.lock" && ! grep -Eq "^(stop|compose)" "$WORK/docker.log"'
: > "$WORK/docker.log"
run_hil off HIL_RUN_TOKEN="$token_b"; rc=$?
check "off: чужой токен отклонён при той же карте до Docker" \
    '[ "$rc" -ne 0 ] && grep -qF " token=$token_a maps=$WORK/hilmaps" "$WORK/tmp/hil.lock" && [ ! -s "$WORK/docker.log" ]'
run_hil off HIL_RUN_TOKEN="$token_a"; rc=$?
check "off: владелец освобождает замок" '[ "$rc" -eq 0 ] && [ ! -e "$WORK/tmp/hil.lock" ]'

# ── 5. два контроллера ────────────────────────────────────────────────────
reset_state
run_hil on FAKE_CM=2; rc=$?
check "on при двух /controller_manager: выход 1, сим погашен" \
    '[ "$rc" -eq 1 ] && grep -q "compose.hil.yaml down" "$WORK/docker.log" && [ ! -f "$WORK/state/t-hil-gazebo" ]'

# ── 5b. подписчики тем команд (§5.1, Lyrical #6302) ───────────────────────
# Контроллеры слушают /diff_drive_controller/cmd_vel (TwistStamped): два подписчика — рядом с Gazebo ещё
# слушает ros2-control робота. По cmd_vel_unstamped второй контроллер не виден: её слушает twist_stamper.
reset_state
run_hil on FAKE_CMD_VEL_SUBS=2; rc=$?
check "on при двух подписчиках команд контроллера: выход 1, сим погашен" \
    '[ "$rc" -eq 1 ] && grep -q "compose.hil.yaml down" "$WORK/docker.log" && [ ! -f "$WORK/state/t-hil-gazebo" ] && grep -q "/diff_drive_controller/cmd_vel подписчиков: 2 (ждали 1)" "$WORK/out.log"'
reset_state
run_hil on >/dev/null
run_hil status; rc=$?
check "status: по одному подписчику команд контроллера и выхода twist_mux (rc=$rc)" \
    'grep -qE "/diff_drive_controller/cmd_vel подписчиков: 1 \(норма" "$WORK/out.log" && grep -qE "cmd_vel_unstamped подписчиков: 1 \(норма" "$WORK/out.log"'
reset_state
run_hil on FAKE_ZENOH_LOG=1 FAKE_CMD_VEL_SUBS=2 >/dev/null; rc=$?
check "on: два подписчика команд контроллера ловятся и при zenoh-логе (rc=$rc)" \
    '[ "$rc" -eq 1 ] && grep -q "/diff_drive_controller/cmd_vel подписчиков: 2" "$WORK/out.log"'
# Один контроллер, но штамповщиков два: каждая команда пришла бы контроллеру дважды.
reset_state
run_hil on FAKE_STAMPER_SUBS=2; rc=$?
check "on при двух штамповщиках на выходе twist_mux: выход 1, сим погашен (rc=$rc)" \
    '[ "$rc" -eq 1 ] && grep -q "compose.hil.yaml down" "$WORK/docker.log" && [ ! -f "$WORK/state/t-hil-gazebo" ] && grep -q "cmd_vel_unstamped подписчиков: 2 (ждали 1 — штамповщик twist_stamper)" "$WORK/out.log"'
# Штамповщика нет: гейт ждёт срок и называет причину — команды до сима не дойдут.
reset_state
run_hil on FAKE_STAMPER_SUBS=0; rc=$?
check "on без штамповщика на выходе twist_mux: выход 1, причина названа (rc=$rc)" \
    '[ "$rc" -eq 1 ] && [ ! -f "$WORK/state/t-hil-gazebo" ] && grep -q "штамповщик twist_stamper робота не слушает выход twist_mux" "$WORK/out.log"'
# Норма: по одному подписчику обеих тем — в строке успеха названы обе.
reset_state
run_hil on FAKE_CMD_VEL_SUBS=1 FAKE_STAMPER_SUBS=1; rc=$?
check "on: по одному подписчику обеих тем — гейт пройден (rc=$rc)" \
    '[ "$rc" -eq 0 ] && grep -q "/diff_drive_controller/cmd_vel подписчиков: 1, /diff_drive_controller/cmd_vel_unstamped подписчиков: 1 (twist_stamper)" "$WORK/out.log"'

# ── 5c. таймаут гейта контроллера называет причину и оставляет сырьё (#5138) ──
# FAKE_CM=0: счётчик не становится 1, за HIL_WAIT_CM_S=5 гейт истекает.
# (а) контейнер перезапускался — RestartCount>0, код выхода в строке die.
reset_state
run_hil on FAKE_CM=0 FAKE_GZ_RESTART=2 FAKE_GZ_EXIT=137 FAKE_GZ_STATUS=running \
    FAKE_GZ_LOGS='gzserver: killed' FAKE_TOPICS='/clock'; rc=$?
check "гейт (а): перезапуск — ExitCode=137 в причине, rc=$rc, сим погашен" \
    '[ "$rc" -eq 1 ] && grep -q "Gazebo перезапускался (RestartCount=2, ExitCode=137, Status=running)" "$WORK/out.log" && grep -q "compose.hil.yaml down" "$WORK/docker.log" && [ ! -f "$WORK/state/t-hil-gazebo" ]'
check "гейт (а): сырьё inspect, лог и топики в выводе" \
    'grep -q "сырьё gazebo inspect: Status=running RestartCount=2" "$WORK/out.log" && grep -q "gzserver: killed" "$WORK/out.log" && grep -q "сырьё sim: /clock есть, /sim/ground_truth/odom нет, /diff_drive_controller/odom нет, топиков 1; /odom здесь не проверяем: его в симе нет" "$WORK/out.log"'
# (б) контейнер жив, нет ни /clock, ни /sim/ground_truth/odom — модель/плагин не поднялись.
# Голый /odom в графе нарочно есть: старый код по нему соврал бы «мир идёт».
reset_state
run_hil on FAKE_CM=0 FAKE_GZ_STATUS=running FAKE_GZ_EXIT=0 FAKE_GZ_RESTART=0 \
    FAKE_TOPICS='/rosout
/scan
/odom'; rc=$?
check "гейт (б): жив без /clock и ground_truth — причина про модель/плагин, rc=$rc, сим погашен" \
    '[ "$rc" -eq 1 ] && grep -q "Gazebo жив, но кадр odom не публикуется: модель/плагин не поднялись (нет /sim/ground_truth/odom и /clock)" "$WORK/out.log" && [ ! -f "$WORK/state/t-hil-gazebo" ]'
check "гейт (б): сырьё говорит, что /clock и ground_truth нет, и /odom не проверяем" \
    'grep -q "сырьё gazebo inspect: Status=running RestartCount=0" "$WORK/out.log" && grep -q "сырьё sim: /clock нет, /sim/ground_truth/odom нет, /diff_drive_controller/odom нет, топиков 3; /odom здесь не проверяем: его в симе нет" "$WORK/out.log"'
# (в) /clock и /sim/ground_truth/odom есть, /diff_drive_controller/odom нет —
# модель поднята, контроллера нет. Голого /odom нет: это реальный граф сима.
reset_state
run_hil on FAKE_CM=0 FAKE_GZ_STATUS=running FAKE_GZ_EXIT=0 FAKE_GZ_RESTART=0 \
    FAKE_TOPICS='/clock
/sim/ground_truth/odom
/scan'; rc=$?
check "гейт (в): /clock и ground_truth есть, diff_drive odom нет — причина про ros2_control, rc=$rc, сим погашен" \
    '[ "$rc" -eq 1 ] && grep -q "мир идёт, ros2_control не поднял контроллеры (нет /diff_drive_controller/odom)" "$WORK/out.log" && ! grep -q "модель/плагин не поднялись" "$WORK/out.log" && [ ! -f "$WORK/state/t-hil-gazebo" ]'
check "гейт (в): сырьё говорит clock и ground_truth есть, diff_drive нет, /odom не проверяем" \
    'grep -q "сырьё sim: /clock есть, /sim/ground_truth/odom есть, /diff_drive_controller/odom нет, топиков 3; /odom здесь не проверяем: его в симе нет" "$WORK/out.log" && grep -q "сырьё gazebo logs" "$WORK/out.log"'
# (г) определить не удалось: inspect пуст, топиков нет — прежнее сообщение, сырьё честно пустое.
reset_state
run_hil on FAKE_CM=0 FAKE_INSPECT_BLANK=1 FAKE_TOPICS=__NONE__; rc=$?
check "гейт (г): сырья нет — прежнее сообщение, rc=$rc, сим погашен" \
    '[ "$rc" -eq 1 ] && grep -q "за 5 с контроллер Gazebo не появился" "$WORK/out.log" && ! grep -q "модель/плагин" "$WORK/out.log" && [ ! -f "$WORK/state/t-hil-gazebo" ]'
check "гейт (г): сырьё говорит, что inspect и topic list не ответили, и /odom не проверяем" \
    'grep -q "сырьё gazebo inspect: inspect не ответил" "$WORK/out.log" && grep -q "ros2 topic list пуст или не ответил (/clock нет, /sim/ground_truth/odom нет, /diff_drive_controller/odom нет, топиков 0); /odom здесь не проверяем: его в симе нет" "$WORK/out.log"'
}

part_2() {
# ── 5e. текст длиннее буфера конвейера (#5387) ────────────────────────────
# Проверка «строка есть» конвейером printf → grep -q под pipefail отвечает «нет» про строку, которая
# есть: grep выходит на первом совпадении, printf не успевает дописать текст длиннее 64 КиБ и получает
# SIGPIPE, конвейер возвращает 141.
# (д) 6002 темы, /clock и ground_truth стоят первыми. Причина должна быть та же, что в (в). Прежний
# код здесь называл причину (б) «модель/плагин не поднялись» про мир, который идёт.
reset_state
run_hil on FAKE_CM=0 FAKE_GZ_STATUS=running FAKE_GZ_EXIT=0 FAKE_GZ_RESTART=0 FAKE_TOPICS=__BIG__; rc=$?
check "гейт (д): 6002 темы — причина про ros2_control, как в (в), rc=$rc" \
    '[ "$rc" -eq 1 ] && grep -q "мир идёт, ros2_control не поднял контроллеры (нет /diff_drive_controller/odom)" "$WORK/out.log" && ! grep -q "модель/плагин не поднялись" "$WORK/out.log"'
check "гейт (д): сырьё видит /clock и ground_truth в списке из 6002 тем" \
    'grep -q "сырьё sim: /clock есть, /sim/ground_truth/odom есть, /diff_drive_controller/odom нет, топиков 6002; /odom здесь не проверяем: его в симе нет" "$WORK/out.log"'
# wait_log из run_checks.sh: журнал в 360 КБ, искомая строка — первая. Функция берётся из скрипта
# как есть, rsh и sleep подменены. Прежний код отвечал «строки нет» и ждал до таймаута.
{
    echo "[proximity-guard] зона под контролем"
    seq -f '[nav2] %05g строка журнала после искомой, чтобы текст не уместился в буфер конвейера' 1 2500
} > "$WORK/big.log"
WAIT_LOG_SRC=$(sed -n '/^wait_log() {/,/^}/p' "$REPO_ROOT/scripts/hil/checks/run_checks.sh")
check "wait_log найдена в run_checks.sh" '[ -n "$WAIT_LOG_SRC" ]'
cat > "$WORK/wait_log_driver.sh" <<'EOF'
#!/usr/bin/env bash
# Гоняет wait_log из run_checks.sh под теми же set, что у скрипта. $1 — регекс.
set -euo pipefail
rsh() { cat "$BIG_LOG"; }
sleep() { :; }
eval "$WAIT_LOG_SRC"
wait_log main proximity-guard 2026-01-01T00:00:00Z "$1" 1
EOF
WAIT_LOG_SRC="$WAIT_LOG_SRC" BIG_LOG="$WORK/big.log" bash "$WORK/wait_log_driver.sh" 'зона под контролем'; wl_rc=$?
check "wait_log: первая строка журнала в $(wc -c < "$WORK/big.log") байт найдена (rc=$wl_rc)" '[ "$wl_rc" -eq 0 ]'
WAIT_LOG_SRC="$WAIT_LOG_SRC" BIG_LOG="$WORK/big.log" bash "$WORK/wait_log_driver.sh" 'такой строки в журнале нет'; wl_rc=$?
check "wait_log: строки в журнале нет — честное «нет» (rc=$wl_rc)" '[ "$wl_rc" -eq 1 ]'
# Ни в одном из трёх скриптов «есть ли строка» не решает конвейер printf → grep -q (комментарии не в счёт).
for f in scripts/hil/hil.sh scripts/hil/checks/run_checks.sh scripts/hil/checks/run_cancel_matrix.sh; do
    check "$f: нет конвейера printf → grep -q" \
        '! grep -nE "printf .*\| *grep +(-[A-Za-z]* +)*-[A-Za-z]*q" "$REPO_ROOT/$f" | grep -v "^[0-9]*:[[:space:]]*#"'
done
# Успешный путь не задет: контроллер есть — причины таймаута в выводе нет,
# и штатный off не звался (моторы остановлены, sim time стоит, замок держится).
reset_state
run_hil on; rc=$?
check "гейт: успешный on не печатает причину таймаута (rc=$rc)" \
    '[ "$rc" -eq 0 ] && ! grep -q "сырьё gazebo" "$WORK/out.log"'
check "гейт: успешный on не возвращает робота в бой" \
    '[ "$rc" -eq 0 ] && ! grep -q "возвращаю робота в бой" "$WORK/out.log" && ! grep -q "HIL выключен" "$WORK/out.log" && [ -f "$WORK/tmp/hil.lock" ] && [ "$(cat "$WORK/state/ros2-control")" = exited ] && [ "$(cat "$WORK/state/nav2.simt")" = true ]'

# ── 5d. проба / старт / Creating — разные строки; отказ гейта возвращает робота (#5138) ──
# Проба не ответила: контейнер жив, docker exec висит дольше срока пробы.
reset_state
run_hil on FAKE_CM_HANG=30; rc=$?
check "гейт: проба не ответила — своя строка, rc=$rc, контейнера не осталось" \
    '[ "$rc" -eq 1 ] && grep -q "контейнер gazebo жив, проба контроллера не ответила за 1 с" "$WORK/out.log" && [ ! -f "$WORK/state/t-hil-gazebo" ]'
check "гейт: проба не ответила — робот возвращён (sim time снят, моторы подняты, замок снят)" \
    '[ ! -f "$WORK/state/nav2.simt" ] && [ "$(cat "$WORK/state/ros2-control")" = running ] && [ "$(cat "$WORK/state/lslidar")" = running ] && [ ! -e "$WORK/tmp/hil.lock" ] && grep -q "HIL выключен, робот в боевом режиме" "$WORK/out.log"'
# Проба ответила 0 при живой модели — это не «не ответила» и не «модель не поднялась».
reset_state
run_hil on FAKE_CM=0 FAKE_GZ_STATUS=running FAKE_GZ_EXIT=0 FAKE_GZ_RESTART=0 \
    FAKE_TOPICS='/clock
/sim/ground_truth/odom
/scan'; rc=$?
check "гейт: проба ответила 0 — не путается с «проба не ответила» (rc=$rc)" \
    '[ "$rc" -eq 1 ] && grep -q "мир идёт, ros2_control не поднял контроллеры (нет /diff_drive_controller/odom)" "$WORK/out.log" && ! grep -q "проба контроллера не ответила" "$WORK/out.log" && ! grep -q "модель/плагин не поднялись" "$WORK/out.log"'
check "гейт: проба ответила 0 — робот тоже возвращён" \
    '[ ! -f "$WORK/state/nav2.simt" ] && [ "$(cat "$WORK/state/ros2-control")" = running ] && [ ! -e "$WORK/tmp/hil.lock" ]'
# Контейнер создан и не стартовал: пробы не было, строка своя.
reset_state
run_hil on FAKE_COMPOSE_STAYS_CREATED=1 FAKE_GZ_STATUS=created; rc=$?
check "гейт: контейнер не стартовал — своя строка, rc=$rc, контейнера не осталось" \
    '[ "$rc" -eq 1 ] && grep -q "контейнер gazebo не стартовал (created 0): пробы контроллера не было" "$WORK/out.log" && [ ! -f "$WORK/state/t-hil-gazebo" ]'
check "гейт: контейнер не стартовал — робот возвращён" \
    '[ ! -f "$WORK/state/nav2.simt" ] && [ "$(cat "$WORK/state/ros2-control")" = running ] && [ ! -e "$WORK/tmp/hil.lock" ]'
# compose завис на Creating: up падает, контейнер создан и не запущен, down его не снимает.
reset_state
run_hil on FAKE_COMPOSE_CREATED=1; rc=$?
check "гейт: Creating — своя строка, не общее «compose up не прошёл» (rc=$rc)" \
    '[ "$rc" -eq 1 ] && grep -q "gazebo создан и не стартовал (compose завис на Creating" "$WORK/out.log" && ! grep -q "compose up не прошёл" "$WORK/out.log"'
check "гейт: Creating — контейнер снят, робот возвращён (sim time снят, моторы подняты, замок снят)" \
    '[ ! -f "$WORK/state/t-hil-gazebo" ] && [ ! -f "$WORK/state/nav2.simt" ] && [ "$(cat "$WORK/state/ros2-control")" = running ] && [ ! -e "$WORK/tmp/hil.lock" ]'

# ── 5f. контроллеры сима: «HIL включён» только с active (#5295) ───────────
# Гейт §5.1 проходит и с выключенными контроллерами: /controller_manager один, подписку на cmd_vel
# diff_drive_controller создаёт на configure. Depot 09.12.2026: «HIL включён», а TF odom нет.
# Один контроллер выключен — включается сам, и только он.
reset_state
run_hil on FAKE_CONTROLLERS='joint_state_broadcaster inactive;diff_drive_controller active'; rc=$?
check "контроллеры: выключенный joint_state_broadcaster включён, on прошёл (rc=$rc)" \
    '[ "$rc" -eq 0 ] && grep -q "контроллеры сима не active (проба 1 из 4): joint_state_broadcaster;" "$WORK/out.log" && grep -q "контроллеры сима active: joint_state_broadcaster diff_drive_controller" "$WORK/out.log" && grep -q "HIL включён" "$WORK/out.log"'
check "контроллеры: включался только выключенный" \
    'grep -q "switch_controller.*activate_controllers: \[joint_state_broadcaster\]" "$WORK/docker.log" && ! grep -q "activate_controllers: \[.*diff_drive_controller" "$WORK/docker.log"'
# Оба выключены (spawner не дождался) — включаются одним вызовом.
reset_state
run_hil on FAKE_CONTROLLERS='joint_state_broadcaster inactive;diff_drive_controller inactive'; rc=$?
check "контроллеры: оба выключены — включены одним вызовом, on прошёл (rc=$rc)" \
    '[ "$rc" -eq 0 ] && grep -q "activate_controllers: \[joint_state_broadcaster, diff_drive_controller\]" "$WORK/docker.log" && [ "$(grep -c "switch_controller" "$WORK/docker.log")" -eq 1 ]'
# Контроллера нет в списке вовсе (не загружен) — это тоже «не active».
reset_state
run_hil on FAKE_CONTROLLERS='joint_state_broadcaster active' FAKE_CONTROLLERS_STUCK=1; rc=$?
check "контроллеры: diff_drive_controller не загружен — отказ с именем, rc=$rc" \
    '[ "$rc" -eq 1 ] && grep -q "контроллеры сима не включились за 4 проб: diff_drive_controller — одометрии и TF odom в симе нет" "$WORK/out.log" && ! grep -q "HIL включён" "$WORK/out.log"'
# Не включаются — отказ после HIL_CONTROLLERS_TRIES проб, робот возвращён в бой.
reset_state
run_hil on FAKE_CONTROLLERS='joint_state_broadcaster inactive;diff_drive_controller unconfigured' FAKE_CONTROLLERS_STUCK=1; rc=$?
check "контроллеры: не включились — отказ, три попытки включения на четыре пробы (rc=$rc)" \
    '[ "$rc" -eq 1 ] && grep -q "контроллеры сима не включились за 4 проб: joint_state_broadcaster diff_drive_controller" "$WORK/out.log" && [ "$(grep -c "switch_controller" "$WORK/docker.log")" -eq 3 ] && ! grep -q "HIL включён" "$WORK/out.log"'
check "контроллеры: не включились — сим погашен, робот возвращён (sim time снят, моторы подняты, замок снят)" \
    '[ ! -f "$WORK/state/t-hil-gazebo" ] && [ ! -f "$WORK/state/nav2.simt" ] && [ "$(cat "$WORK/state/ros2-control")" = running ] && [ ! -e "$WORK/tmp/hil.lock" ] && grep -q "HIL выключен, робот в боевом режиме" "$WORK/out.log"'
# Проба контроллеров не ответила — своя строка, не «не включились».
reset_state
run_hil on FAKE_CONTROLLERS_HANG=30; rc=$?
check "контроллеры: проба не ответила — своя строка, rc=$rc, робот возвращён" \
    '[ "$rc" -eq 1 ] && grep -q "контейнер gazebo жив, проба контроллеров не ответила за 1 с" "$WORK/out.log" && ! grep -q "не включились" "$WORK/out.log" && [ "$(cat "$WORK/state/ros2-control")" = running ] && [ ! -e "$WORK/tmp/hil.lock" ]'

# ── 6. off ────────────────────────────────────────────────────────────────
reset_state
run_hil on >/dev/null
: > "$WORK/docker.log"; : > "$WORK/ssh.log"
run_hil off; rc=$?
check "off: выход 0 (rc=$rc)" '[ "$rc" -eq 0 ]' || cat "$WORK/out.log"
L_DOWN=$(line_of "compose.hil.yaml down" "$WORK/docker.log")
L_BACK=$(line_of "up -d --no-deps --pull never robot-state-publisher twist-mux proximity-guard followpath-watchdog rtabmap imu-filter nav2 ros2-control lslidar" "$WORK/docker.log")
check "off: сим гаснет до возврата ros2-control" '[ -n "$L_DOWN" ] && [ -n "$L_BACK" ] && [ "$L_DOWN" -lt "$L_BACK" ]'
L_EARLY_STOP=$(line_of "docker exec 'teleop' pkill -INT -f 'topic pub -r 0.5 /hil/state'" "$WORK/ssh.log")
L_DOWN_SSH=$(line_of "compose.hil.yaml.* down" "$WORK/ssh.log")
check "off: ранний /hil/state гасится до сима (#6904)" \
    '[ -n "$L_EARLY_STOP" ] && { [ -z "$L_DOWN_SSH" ] || [ "$L_EARLY_STOP" -lt "$L_DOWN_SSH" ]; }'
check "off: возврат без compose.hil.yaml, sim time снят" \
    '! grep -E "main.hil.yaml up" "$WORK/docker.log" && [ ! -f "$WORK/state/nav2.simt" ] && [ "$(cat "$WORK/state/ros2-control")" = running ]'
check "off: oak-d и ceiling-camera подняты" '[ "$(cat "$WORK/state/oak-d")" = running ] && [ "$(cat "$WORK/state/ceiling-camera")" = running ]'
check "off без перелокализации: боевой perception не пересоздан (#5896)" '! grep -q -E "(up|stop) .*perception" "$WORK/docker.log"'
check "off: замок снят последним из шагов возврата" \
    '[ ! -e "$WORK/tmp/hil.lock" ] && [ "$(grep -v restart_bloated_router "$WORK/ssh.log" | tail -n 1 | grep -c lock-release)" -eq 1 ]'

# ── 6c. роутеры zenoh после off (#5242) ───────────────────────────────────
L_UNLOCK=$(line_of "lock-release" "$WORK/ssh.log")
L_ROUTER=$(line_of "restart_bloated_router.sh' --threshold-mib '80'" "$WORK/ssh.log")
check "off: скрипт перезапуска роутера доставлен на плату без правок" \
    'cmp -s "$REPO_ROOT/scripts/maintenance/restart_bloated_router.sh" "$WORK/remote/restart_bloated_router.sh"'
check "off: роутеры спрошены на трёх платах, после снятия замка, порог 80" \
    '[ -n "$L_UNLOCK" ] && [ -n "$L_ROUTER" ] && [ "$L_UNLOCK" -lt "$L_ROUTER" ] && [ "$(grep -c "restart_bloated_router.sh. --threshold-mib .80." "$WORK/ssh.log")" -eq 3 ] && grep -q "^main|.*restart_bloated_router" "$WORK/ssh.log" && grep -q "^vision|.*restart_bloated_router" "$WORK/ssh.log" && grep -q "^sound|.*restart_bloated_router" "$WORK/ssh.log"'
check "off: роутер ниже порога не перезапущен" \
    '! grep -q "^docker restart" "$WORK/docker.log" && [ "$(grep -c "занято 30 МиБ, порог 80 МиБ; перезапуск не нужен" "$WORK/out.log")" -eq 3 ]'

reset_state
run_hil on >/dev/null
: > "$WORK/docker.log"; : > "$WORK/ssh.log"
run_hil off FAKE_ROUTER_USAGE="96MiB / 128MiB"; rc=$?
check "off: роутер выше порога перезапущен на каждой плате, off — выход 0 (rc=$rc)" \
    '[ "$rc" -eq 0 ] && [ "$(grep -c "^docker restart -t 10 zenoh-router$" "$WORK/docker.log")" -eq 3 ] && [ "$(grep -c "роутер zenoh-router: running через" "$WORK/out.log")" -eq 3 ] && grep -q "HIL выключен, робот в боевом режиме" "$WORK/out.log"' || cat "$WORK/out.log"

reset_state
run_hil on >/dev/null
: > "$WORK/docker.log"; : > "$WORK/ssh.log"
run_hil off FAKE_ROUTER_USAGE="96MiB / 128MiB" HIL_ROUTER_RESTART_MIB=0; rc=$?
check "off: HIL_ROUTER_RESTART_MIB=0 — роутеры не трогаются и не спрашиваются (rc=$rc)" \
    '[ "$rc" -eq 0 ] && ! grep -q "restart_bloated_router.sh. --threshold" "$WORK/ssh.log" && ! grep -q "^docker restart" "$WORK/docker.log" && grep -q "роутеры zenoh не трогаю (HIL_ROUTER_RESTART_MIB=0)" "$WORK/out.log"'

reset_state
run_hil on >/dev/null
: > "$WORK/docker.log"; : > "$WORK/ssh.log"
run_hil off FAKE_ROUTER_USAGE="60MiB / 128MiB" HIL_ROUTER_RESTART_MIB=50; rc=$?
check "off: порог берётся из HIL_ROUTER_RESTART_MIB (rc=$rc)" \
    '[ "$rc" -eq 0 ] && [ "$(grep -c "restart_bloated_router.sh. --threshold-mib .50." "$WORK/ssh.log")" -eq 3 ] && [ "$(grep -c "^docker restart -t 10 zenoh-router$" "$WORK/docker.log")" -eq 3 ]'

reset_state
run_hil on >/dev/null
: > "$WORK/docker.log"; : > "$WORK/ssh.log"
run_hil off HIL_ROUTER_RESTART_MIB=много; rc=$?
check "off: порог не число — ⚠️, роутеры не трогаются, возврат робота тот же (rc=$rc)" \
    '[ "$rc" -eq 0 ] && grep -q "⚠️  HIL_ROUTER_RESTART_MIB=.много. — не целое число МиБ" "$WORK/out.log" && ! grep -q "restart_bloated_router.sh. --threshold" "$WORK/ssh.log" && grep -q "HIL выключен, робот в боевом режиме" "$WORK/out.log"'

# Роутера на плате нет (или он не поднялся): это не отказ возврата робота.
reset_state
run_hil on >/dev/null
: > "$WORK/docker.log"; : > "$WORK/ssh.log"
run_hil off FAKE_NO_ROUTER=1; rc=$?
check "off: роутер не найден — три строки ⚠️, выход off 0 и «робот в боевом режиме» (rc=$rc)" \
    '[ "$rc" -eq 0 ] && [ "$(grep -c "⚠️  .*: роутер zenoh не перезапущен или не поднялся — проверь руками" "$WORK/out.log")" -eq 3 ] && grep -q "работающего контейнера zenoh-router\* нет" "$WORK/out.log" && grep -q "✅ HIL выключен, робот в боевом режиме" "$WORK/out.log" && [ ! -e "$WORK/tmp/hil.lock" ]' || cat "$WORK/out.log"

}

part_3() {
# ── 6b. status: лог zenoh в stdout перед числом; docker inspect без контейнера ──
reset_state
run_hil on >/dev/null
run_hil status FAKE_ZENOH_LOG=1; rc=$?
check "status: число /controller_manager при zenoh-логе перед ним (rc=$rc)" \
    'grep -qE "controller_manager в графе.*: 1 \(норма" "$WORK/out.log"'
reset_state
run_hil on FAKE_ZENOH_LOG=1 FAKE_CM=2 >/dev/null; rc=$?
check "on: два /controller_manager ловится и при zenoh-логе (rc=$rc)" '[ "$rc" -eq 1 ]'
reset_state
run_hil on FAKE_ZENOH_LOG=1 >/dev/null; rc=$?
check "on: zenoh-лог в stdout счёта не ломает (rc=$rc)" '[ "$rc" -eq 0 ]'
reset_state
run_hil status FAKE_INSPECT_BLANK=1; rc=$?
check "status: контейнера gazebo нет (docker inspect печатает пустую строку) -> absent -" \
    'grep -qx "── gazebo: absent -" "$WORK/out.log"'
# off после упавшего on: gazebo нет, замок есть — робот должен вернуться.
reset_state
echo "HIL on since earlier" > "$WORK/tmp/hil.lock"
echo exited > "$WORK/state/ros2-control"
run_hil off FAKE_INSPECT_BLANK=1; rc=$?
check "off после упавшего on (gazebo нет, пустой inspect): ros2-control вернулся, замок снят (rc=$rc)" \
    '[ "$rc" -eq 0 ] && [ "$(cat "$WORK/state/ros2-control")" = running ] && [ ! -e "$WORK/tmp/hil.lock" ]'
# status: helper не доставлен != нет ssh.
reset_state
run_hil status; rc=$?
check "status сам доставляет helper (rc=$rc)" '[ -f "$WORK/remote/remote_pi.sh" ] && ! grep -q "нет ssh" "$WORK/out.log"'
reset_state
run_hil status FAKE_SSH_DOWN=vision; rc=$?
check "status: ssh до Vision лежит -> нет ssh до vision" 'grep -q "нет ssh до vision" "$WORK/out.log"'
check "vision ssh в hil.conf 10.1.1.21, zenoh-роутеры не тронуты" \
    'grep -q "HIL_VISION_HOST:=ros2@10.1.1.21}" "$REPO_ROOT/scripts/hil/hil.conf" && grep -q "HIL_ROBOT_ROUTERS:=10.1.1.10 10.1.1.11 10.1.1.12}" "$REPO_ROOT/scripts/hil/hil.conf"'

# ── 8. реестр карт и точек на Sound Pi (#4392) ────────────────────────────
for bad in /data/voice_memory.db /data/hil.db /data/hil/../voice_memory.db /data/hil/ relative/hil.db /data/hil/x.txt /maps/hil/x.db; do
    for c in on off; do
        reset_state
        run_hil "$c" HIL_WAYPOINT_DB="$bad"; rc=$?
        check "$c отказывает при HIL_WAYPOINT_DB=$bad (rc=$rc), ssh не вызывался" \
            '[ "$rc" -ne 0 ] && [ ! -s "$WORK/ssh.log" ]'
    done
done
reset_state
run_hil on HIL_PROD_TOOLS_DB=/data/hil/waypoints.db; rc=$?
check "on: HIL_WAYPOINT_DB = HIL_PROD_TOOLS_DB — отказ до ssh (rc=$rc)" '[ "$rc" -ne 0 ] && [ ! -s "$WORK/ssh.log" ]'

reset_state
run_hil on; rc=$?
check "on (реестр): выход 0 (rc=$rc)" '[ "$rc" -eq 0 ]' || cat "$WORK/out.log"
check "on: voice-assistant пересоздан с sound.hil.yaml и --no-deps" \
    'grep -q "sound.hil.yaml up -d --no-deps --pull never voice-assistant" "$WORK/docker.log"'
check "on: у voice-assistant WAYPOINT_DB_PATH=/data/hil/waypoints.db" \
    '[ "$(cat "$WORK/state/voice-assistant.wpdb")" = /data/hil/waypoints.db ]'
check "on: снапшот боевого maps снят и равен SELECT * FROM maps" \
    '[ "$(cat "$WORK/sndstate/prod_maps.before.txt")" = "$PROD_MAPS" ] && [ ! -e "$WORK/sndstate/prod_maps.before.txt.part" ]'
L_SNAP=$(line_of "maps-dump" "$WORK/ssh.log")
L_SWITCH=$(line_of "sound.hil.yaml' up -d" "$WORK/ssh.log")
L_LOCK=$(line_of "lock-take" "$WORK/ssh.log")
# Сим — это подъём gazebo: роутер песочницы один раз поднимается раньше, пробой линка (#5270).
L_SIMUP=$(line_of "compose.hil.yaml up -d --no-build zenoh-router gazebo" "$WORK/docker.log")
L_SNDUP=$(line_of "sound.hil.yaml up" "$WORK/docker.log")
check "on: порядок замок → снапшот → переключение реестра → сим" \
    '[ -n "$L_SNAP" ] && [ -n "$L_SWITCH" ] && [ "$L_LOCK" -lt "$L_SNAP" ] && [ "$L_SNAP" -lt "$L_SWITCH" ] && [ "$L_SNDUP" -lt "$L_SIMUP" ]'
check "on: на Sound пересоздан только voice-assistant" \
    '[ "$(grep "^sound|" "$WORK/ssh.log" | grep -c "docker compose")" -eq 1 ] && ! grep "^sound|" "$WORK/ssh.log" | grep -E "docker (stop|rm)|supercollider"'
check "compose.hil.yaml Sound: только WAYPOINT_DB_PATH из обязательного HIL_WAYPOINT_DB" \
    'grep -q "WAYPOINT_DB_PATH=\${HIL_WAYPOINT_DB:?" "$REPO_ROOT/docker/sound/compose.hil.yaml" && [ "$(grep -cE "^\s+- " "$REPO_ROOT/docker/sound/compose.hil.yaml")" -eq 1 ] && ! grep -E "VOICE_MEMORY_DB_PATH|volumes:" "$REPO_ROOT/docker/sound/compose.hil.yaml"'
run_hil status; rc=$?
check "status: Sound показывает WAYPOINT_DB_PATH в HIL" 'grep -q "WAYPOINT_DB_PATH=/data/hil/waypoints.db" "$WORK/out.log"'

: > "$WORK/docker.log"; : > "$WORK/ssh.log"
run_hil off; rc=$?
check "off (реестр): выход 0 (rc=$rc)" '[ "$rc" -eq 0 ]' || cat "$WORK/out.log"
check "off: voice-assistant без sound.hil.yaml, WAYPOINT_DB_PATH снят" \
    'grep -q "up -d --no-deps --pull never voice-assistant" "$WORK/docker.log" && ! grep -q "sound.hil.yaml up" "$WORK/docker.log" && [ ! -f "$WORK/state/voice-assistant.wpdb" ]'
check "off: в логе сверка «реестр не изменился» и строки до/после" \
    'grep -q "боевой реестр карт (SELECT \* FROM maps) за HIL не изменился" "$WORK/out.log" && grep -q "до    1|aaaa-1111|мастерская" "$WORK/out.log" && grep -q "после 2|bbbb-2222|хил-офис" "$WORK/out.log"'
check "off: снапшот после успешной сверки убран, замок снят последним" \
    '[ ! -e "$WORK/sndstate/prod_maps.before.txt" ] && [ ! -e "$WORK/tmp/hil.lock" ] && [ "$(grep -v restart_bloated_router "$WORK/ssh.log" | tail -n 1 | grep -c lock-release)" -eq 1 ]'

# Боевой maps изменился за HIL (кто-то переключил is_active) — off возвращает робота, но выход 3 и diff.
reset_state
run_hil on >/dev/null
printf '%s\n' '1|aaaa-1111|мастерская|1793000000.0|0' '2|bbbb-2222|хил-офис|1793100000.0|1' > "$WORK/state/prod_maps"
run_hil off; rc=$?
check "off при изменённом боевом maps: выход 3 (rc=$rc), робот вернулся, замок снят" \
    '[ "$rc" -eq 3 ] && [ "$(cat "$WORK/state/ros2-control")" = running ] && [ ! -f "$WORK/state/voice-assistant.wpdb" ] && [ ! -e "$WORK/tmp/hil.lock" ]'
check "off при изменённом maps: diff в логе, снапшот оставлен" \
    'grep -q "ИЗМЕНИЛСЯ" "$WORK/out.log" && grep -qE "^ +< 1\|aaaa-1111\|мастерская\|1793000000.0\|1" "$WORK/out.log" && grep -qE "^ +> 1\|aaaa-1111\|мастерская\|1793000000.0\|0" "$WORK/out.log" && [ -f "$WORK/sndstate/prod_maps.before.txt" ]'

# Боевой maps не читается — on не переключает реестр.
reset_state
rm -f "$WORK/state/prod_maps"
run_hil on; rc=$?
check "on: боевой maps не прочитан — выход ≠0 (rc=$rc), voice-assistant не пересоздан, сим не поднят" \
    '[ "$rc" -ne 0 ] && ! grep -q "sound.hil.yaml up" "$WORK/docker.log" && [ ! -f "$WORK/state/t-hil-gazebo" ]'

# off после on, упавшего до Sound (снапшота нет): робот возвращается, сверка честно «не сверен».
reset_state
echo "HIL on since earlier" > "$WORK/tmp/hil.lock"
run_hil off; rc=$?
check "off без снапшота: выход 0 (rc=$rc), в логе «НЕ сверен», замок снят" \
    '[ "$rc" -eq 0 ] && grep -q "снапшота .* нет" "$WORK/out.log" && grep -q "НЕ сверен" "$WORK/out.log" && [ ! -e "$WORK/tmp/hil.lock" ]'

# off, а voice-assistant остался на HIL-реестре (compose не снял env) — замок не снимается.
reset_state
run_hil on >/dev/null
mkdir -p "$WORK/bin2"
cat > "$WORK/bin2/docker" <<'EOF'
#!/usr/bin/env bash
# Фейк поверх фейка: compose up на Sound без оверлея «забывает» снять WAYPOINT_DB_PATH.
real="$(dirname "$0")/../bin/docker"
case "$*" in
    *"sound.images.yaml up"*) echo "docker $*" >> "$FAKE_DOCKER_LOG"; echo running > "$FAKE_STATE/voice-assistant"; exit 0 ;;
esac
exec "$real" "$@"
EOF
chmod +x "$WORK/bin2/docker"
run_hil off PATH="$WORK/bin2:$WORK/bin:$PATH"; rc=$?
check "off: voice-assistant остался с WAYPOINT_DB_PATH — отказ (rc=$rc), замок оставлен" \
    '[ "$rc" -ne 0 ] && [ -e "$WORK/tmp/hil.lock" ] && grep -q "WAYPOINT_DB_PATH=/data/hil/waypoints.db" "$WORK/out.log"'

# rob_box_core.tools_db - ядро диалога, пакет пина (#4932): копии src/rob_box_core в монорепо нет. Файл - из
# поставленного пакета, а без него (задание shellcheck без python-ядра) - тот же файл тега пина с GitHub, как
# speech_segmentation.yaml в G-Bridge-Protocol-Drift. Не скачался - пустой файл, проверки ниже краснеют; GitHub
# отвечает 503 минутами (27.12.2026, #7353), поэтому повторы - с паузами до минуты.
TOOLS_DB_PY=$(python3 -c 'import importlib.util as u, os; s = u.find_spec("rob_box_core"); print(os.path.join(list(s.submodule_search_locations)[0], "tools_db.py") if s else "")' 2>/dev/null || true)
if [ -z "$TOOLS_DB_PY" ] || [ ! -f "$TOOLS_DB_PY" ]; then
    CORE_PIN=$(grep -oE 'rob_box_dialog_core@v[0-9.]+' "$REPO_ROOT/docker/sound/voice_assistant/Dockerfile" | head -1 | cut -d@ -f2)
    TOOLS_DB_PY="$WORK/tools_db.py"
    curl -fsSL --retry 6 --retry-all-errors "https://raw.githubusercontent.com/krikz/rob_box_dialog_core/${CORE_PIN}/src/rob_box_core/rob_box_core/tools_db.py" \
        -o "$TOOLS_DB_PY" || : > "$TOOLS_DB_PY"
fi
TOOLS_DEFAULT=$(sed -n 's/^TOOLS_DB_DEFAULT = "\(.*\)"$/\1/p' "$TOOLS_DB_PY" | tr -d '\r')
check "hil.conf: HIL_PROD_TOOLS_DB = TOOLS_DB_DEFAULT из rob_box_core.tools_db ($TOOLS_DEFAULT)" \
    '[ -n "$TOOLS_DEFAULT" ] && grep -qF "HIL_PROD_TOOLS_DB:=$TOOLS_DEFAULT}" "$REPO_ROOT/scripts/hil/hil.conf"'
check "hil.conf: Sound Pi ssh ros2@10.1.1.22, реестр HIL под /data/hil/" \
    'grep -q "HIL_SOUND_HOST:=ros2@10.1.1.22}" "$REPO_ROOT/scripts/hil/hil.conf" && grep -q "HIL_WAYPOINT_DB:=/data/hil/waypoints.db}" "$REPO_ROOT/scripts/hil/hil.conf"'
check "env WAYPOINT_DB_PATH — то же имя, что rob_box_core.tools_db.WAYPOINT_DB_ENV" \
    'grep -q "^WAYPOINT_DB_ENV = \"WAYPOINT_DB_PATH\"" "$TOOLS_DB_PY"'

# ── 9. off: сервис сломан ещё до on (followpath-watchdog в Restarting) ────────
broken_before() {  # broken_before <сервис>: Restarting и до on, и после compose up
    echo restarting > "$WORK/state/$1"; : > "$WORK/state/$1.broken"
}
reset_state
broken_before followpath-watchdog
run_hil on; rc=$?
check "on со сломанным followpath-watchdog: выход 0 (rc=$rc), состояние «до» записано" \
    '[ "$rc" -eq 0 ] && grep -qx "followpath-watchdog restarting:none" "$WORK/remote/pre_on_state.txt" && grep -qx "nav2 running:none" "$WORK/remote/pre_on_state.txt" && grep -qx "voice-assistant running:none" "$WORK/remote/pre_on_state.txt" && grep -qx "oak-d running:none" "$WORK/remote/pre_on_state.txt"'
run_hil off; rc=$?
check "off: сервис сломан и до on — предупреждение, выход 0 (rc=$rc), замок снят, реестр сверен" \
    '[ "$rc" -eq 0 ] && grep -q "followpath-watchdog restarting.*⚠️.*до on было: restarting" "$WORK/out.log" && grep -q "нерабочих и до on: 1" "$WORK/out.log" && [ ! -e "$WORK/tmp/hil.lock" ] && grep -q "SELECT \* FROM maps) за HIL не изменился" "$WORK/out.log" && [ ! -e "$WORK/remote/pre_on_state.txt" ]'
# сервис работал до on, после off не работает — провал, замок остаётся, реестр всё равно сверен
reset_state
run_hil on >/dev/null
: > "$WORK/state/nav2.broken"
run_hil off; rc=$?
check "off: nav2 работал до on, после off Restarting — провал (rc=$rc), замок оставлен, реестр сверен" \
    '[ "$rc" -ne 0 ] && grep -q "nav2 restarting.*❌" "$WORK/out.log" && [ -e "$WORK/tmp/hil.lock" ] && grep -q "SELECT \* FROM maps) за HIL не изменился" "$WORK/out.log"'
# сломан до on и поправился сам — это ok
reset_state
broken_before followpath-watchdog
run_hil on >/dev/null
rm -f "$WORK/state/followpath-watchdog.broken"
run_hil off; rc=$?
check "off: сервис, сломанный до on, снова работает — ok без предупреждения (rc=$rc)" \
    '[ "$rc" -eq 0 ] && ! grep -q "нерабочих и до on" "$WORK/out.log" && [ ! -e "$WORK/tmp/hil.lock" ]'
# изменение боевого maps при сломанном-до-on сервисе: выход 3, замок снят
reset_state
broken_before followpath-watchdog
run_hil on >/dev/null
printf '%s\n' '1|aaaa-1111|мастерская|1793000000.0|0' > "$WORK/state/prod_maps"
run_hil off; rc=$?
check "off: предупреждение + изменённый maps → выход 3 (rc=$rc), замок снят" '[ "$rc" -eq 3 ] && [ ! -e "$WORK/tmp/hil.lock" ]'

# ── 9c. off судит возврат по свежему healthcheck, не по running (#5170) ──
# $name.health — JSON-объект Health. Нет файла = нет HEALTHCHECK (none).
# Свежая проба: Start = StartedAt, Output — текст, который обязан попасть в ❌.
health_json() {  # health_json <status> <start> <output>
    printf '{"Status":"%s","Log":[{"Start":"%s","Output":"%s"}]}' "$1" "$2" "$3"
}
# (1) до on healthy, после off свежий healthy — успех, «боевой режим», замок снят.
reset_state
run_hil on >/dev/null
_started=$(date -u +%Y-%m-%dT%H:%M:%SZ)
printf '%s\n' "$_started" > "$WORK/state/nav2.started"
health_json healthy "$_started" "nav2 healthcheck ok" > "$WORK/state/nav2.health"
sed -i 's/^nav2 running:none$/nav2 running:healthy/' "$WORK/remote/pre_on_state.txt"
run_hil off; rc=$?
check "off: свежий healthy после off — выход 0 (rc=$rc), боевой режим, замок снят" \
    '[ "$rc" -eq 0 ] && grep -q "робот в боевом режиме" "$WORK/out.log" && [ ! -e "$WORK/tmp/hil.lock" ] && grep -q "nav2 running USE_SIM_TIME=unset  ready=healthy" "$WORK/out.log"'
# (2) до on healthy, после off running+unhealthy, окно 0 с (три минуты уже истекли).
reset_state
run_hil on >/dev/null
_started=$(date -u +%Y-%m-%dT%H:%M:%SZ)
printf '%s\n' "$_started" > "$WORK/state/nav2.started"
health_json unhealthy "$_started" "controller_server SIGILL Configuring fails=13" > "$WORK/state/nav2.health"
sed -i 's/^nav2 running:none$/nav2 running:healthy/' "$WORK/remote/pre_on_state.txt"
run_hil off HIL_OFF_READY_S=0 HIL_OFF_READY_POLL_S=0; rc=$?
check "off: running+unhealthy за 3 мин не healthy — выход не 0 (rc=$rc), замок, нет боевого режима" \
    '[ "$rc" -ne 0 ] && [ -e "$WORK/tmp/hil.lock" ] && ! grep -q "робот в боевом режиме" "$WORK/out.log" && grep -q "controller_server SIGILL Configuring fails=13" "$WORK/out.log" && grep -q "nav2 running.*❌" "$WORK/out.log"'
# (3) HEALTHCHECK нет, running — как раньше, успех.
reset_state
run_hil on >/dev/null
run_hil off; rc=$?
check "off: нет HEALTHCHECK и running — выход 0 (rc=$rc), боевой режим" \
    '[ "$rc" -eq 0 ] && grep -q "робот в боевом режиме" "$WORK/out.log" && [ ! -e "$WORK/tmp/hil.lock" ]'
# (4) проба прошлой жизни (Start раньше StartedAt) со статусом healthy — не PASS.
reset_state
run_hil on >/dev/null
printf '%s\n' "$(date -u +%Y-%m-%dT%H:%M:%SZ)" > "$WORK/state/nav2.started"
health_json healthy "2020-01-01T00:00:00Z" "healthy прошлой жизни" > "$WORK/state/nav2.health"
sed -i 's/^nav2 running:none$/nav2 running:healthy/' "$WORK/remote/pre_on_state.txt"
run_hil off HIL_OFF_READY_S=0 HIL_OFF_READY_POLL_S=0; rc=$?
check "off: healthy прошлой жизни не считается — выход не 0 (rc=$rc), замок, нет боевого режима" \
    '[ "$rc" -ne 0 ] && [ -e "$WORK/tmp/hil.lock" ] && ! grep -q "робот в боевом режиме" "$WORK/out.log" && grep -q "healthy прошлой жизни" "$WORK/out.log"'


}

part_4() {
# ── 9b. restart: рестарт стека в работающем HIL (#4468) ──────────────────
reset_state
run_hil "restart rtabmap" HIL_RTABMAP_MODE=localization; rc=$?
check "restart без HIL on: отказ (rc=$rc), ничего не остановлено и не поднято" \
    '[ "$rc" -ne 0 ] && ! grep -q "stop" "$WORK/docker.log" && ! grep -q "compose" "$WORK/docker.log"'
reset_state
run_hil on >/dev/null
: > "$WORK/docker.log"; : > "$WORK/ssh.log"
run_hil "restart rtabmap" HIL_RTABMAP_MODE=localization HIL_MAPS_DIR="$WORK/other_maps"; rc=$?
L_RSTOP=$(line_of "stop --time 150 rtabmap" "$WORK/docker.log")
L_RUP=$(line_of "main.hil.yaml up -d --no-deps --pull never --force-recreate rtabmap" "$WORK/docker.log")
check "restart rtabmap: выход 0 (rc=$rc), сначала docker stop --time 150, потом up --force-recreate только rtabmap" \
    '[ "$rc" -eq 0 ] && [ -n "$L_RSTOP" ] && [ -n "$L_RUP" ] && [ "$L_RSTOP" -lt "$L_RUP" ] && ! grep -q "force-recreate rtabmap ." "$WORK/docker.log"' \
    || cat "$WORK/out.log"
check "restart: карта из замка (HIL_MAPS_DIR окружения не берётся), режим localization" \
    'grep -qF "HIL_MAPS_DIR='"'"'$WORK/hilmaps'"'"'" "$WORK/ssh.log" && ! grep -qF "$WORK/other_maps" "$WORK/ssh.log" && grep -qF "HIL_RTABMAP_MODE='"'"'localization'"'"'" "$WORK/ssh.log"'
check "restart: замок HIL на месте, ros2-control не поднимался" \
    '[ -f "$WORK/tmp/hil.lock" ] && ! grep -E "up .*ros2-control" "$WORK/docker.log"'
: > "$WORK/docker.log"
run_hil "restart ros2-control" HIL_RTABMAP_MODE=localization; rc=$?
check "restart ros2-control: отказ (не из контура HIL, rc=$rc), docker не вызывался" \
    '[ "$rc" -ne 0 ] && [ ! -s "$WORK/docker.log" ]'
run_hil "restart rtabmap" HIL_RTABMAP_MODE=bogus; rc=$?
check "restart с HIL_RTABMAP_MODE=bogus: отказ (rc=$rc)" '[ "$rc" -ne 0 ] && [ ! -s "$WORK/docker.log" ]'
run_hil "restart rtabmap"; rc=$?
check "restart rtabmap в mapping (умолчание hil.conf): отказ — стёр бы карту (rc=$rc), docker не вызывался" \
    '[ "$rc" -ne 0 ] && [ ! -s "$WORK/docker.log" ] && grep -q "delete_db_on_start" "$WORK/out.log"'
# Срок сироты на проход обхода у стен (#4607) меняют на работающем стенде, пересоздавая одного сторожа.
: > "$WORK/docker.log"; : > "$WORK/ssh.log"
run_hil "restart followpath-watchdog" HIL_ORPHAN_TIMEOUT_S=600.0; rc=$?
check "restart followpath-watchdog с HIL_ORPHAN_TIMEOUT_S=600.0: пересоздан только он, срок дошёл до compose (rc=$rc, #4607)" \
    '[ "$rc" -eq 0 ] && grep "^main|" "$WORK/ssh.log" | grep "HIL_ORPHAN_TIMEOUT_S='"'"'600.0'"'"' " | grep -q "force-recreate followpath-watchdog$" && [ "$(grep -c "force-recreate" "$WORK/docker.log")" -eq 1 ]' \
    || cat "$WORK/out.log"
run_hil off >/dev/null

# ── 10. sandbox_prep: fix_crlf.sh не заходит в out*/fuel и не падает на чужих файлах ──
FIX="$REPO_ROOT/scripts/hil/video/fix_crlf.sh"
CR=$'\r'
has_cr() { [ "$(tr -d '\r' < "$1" | wc -c)" -ne "$(wc -c < "$1")" ]; }
T="$WORK/crlf"; rm -rf "$T"; mkdir -p "$T/out/shisyun_s1/bag" "$T/fuel/Depot" "$T/sub"
printf 'a%s\nb%s\n' "$CR" "$CR" > "$T/run.sh"
printf 'a%s\n' "$CR" > "$T/sub/x.py"
printf 'a%s\n' "$CR" > "$T/out/shisyun_s1/bag/other.sh"
printf 'a%s\n' "$CR" > "$T/fuel/Depot/m.sdf"
chmod 444 "$T/out/shisyun_s1/bag/other.sh"; chmod 555 "$T/out/shisyun_s1/bag" "$T/out/shisyun_s1" "$T/out"
bash "$FIX" "$T"; rc=$?
check "fix_crlf: выход 0 при недоступном out/ (rc=$rc)" '[ "$rc" -eq 0 ]'
check "fix_crlf: CRLF в run.sh и sub/x.py убраны" '! has_cr "$T/run.sh" && ! has_cr "$T/sub/x.py"'
check "fix_crlf: out/ и fuel/ не тронуты" 'has_cr "$T/out/shisyun_s1/bag/other.sh" && has_cr "$T/fuel/Depot/m.sdf"'
chmod -R u+rwx "$T"
if [ "$(id -u)" != 0 ]; then
    printf 'a%s\n' "$CR" > "$T/sub/ro.sh"; chmod 444 "$T/sub/ro.sh"; chmod 555 "$T/sub"
    bash "$FIX" "$T"; rc=$?
    check "fix_crlf: файл в каталоге без записи не роняет прогон (rc=$rc)" '[ "$rc" -eq 0 ]'
    chmod -R u+rwx "$T"
else
    echo "SKIP: fix_crlf с недоступным каталогом (root)"
fi
check "sandbox_prep.sh вызывает fix_crlf.sh, не голый find" \
    'grep -q "fix_crlf.sh" "$REPO_ROOT/scripts/hil/video/sandbox_prep.sh" && ! grep -q "find \. -path \./fuel" "$REPO_ROOT/scripts/hil/video/sandbox_prep.sh"'

# ── 11. CAMERAS у runvideo.sh / runcoverage.sh ────────────────────────────
mkdir -p "$WORK/vbin" "$WORK/vdir/out"
cat > "$WORK/vbin/docker" <<'EOF'
#!/usr/bin/env bash
echo "docker $*" >> "$VLOG"
# runvideo.sh считает прогон успешным только при GOAL_START в логе route.py.
# Фейк печатает маркер на сам вызов маршрута, не на pkill/cp — иначе проверка
# «ошибка до GOAL_START» в обёртке здесь не видна.
case "$*" in
    *"/route.py"*) printf '12:00:00.000 GOAL_START M1 target=(1,2,0) sim=1.00 frame=-1\n' ;;
esac
exit 0
EOF
chmod +x "$WORK/vbin/docker"
run_video() {  # run_video <скрипт> [VAR=val ...]; лог docker — $WORK/vlog.txt
    local sc="$1"; shift
    : > "$WORK/vlog.txt"
    env PATH="$WORK/vbin:$PATH" VLOG="$WORK/vlog.txt" VIDEO_DIR="$WORK/vdir" SETTLE_S=0 STOP_S=0 "$@" \
        bash "$REPO_ROOT/scripts/hil/video/$sc" > "$WORK/vout.txt" 2>&1
}
run_video runvideo.sh; rc=$?
check "runvideo.sh по умолчанию CAMERAS=1: подписчики запущены, в конце убиты по gz-transport-topic (rc=$rc)" \
    '[ "$rc" -eq 0 ] && grep -q "gz topic -e -t /sim/video/video_top" "$WORK/vlog.txt" && grep -q "pkill -f gz-transport-topic" "$WORK/vlog.txt" && grep -qx "CAMERAS=1" "$WORK/vout.txt"'
run_video runvideo.sh CAMERAS=0; rc=$?
check "runvideo.sh CAMERAS=0: подписчиков камер нет (rc=$rc)" \
    '[ "$rc" -eq 0 ] && ! grep -q "gz topic" "$WORK/vlog.txt" && grep -qx "CAMERAS=0" "$WORK/vout.txt"'
run_video runcoverage.sh; rc=$?
check "runcoverage.sh по умолчанию CAMERAS=0: подписчиков нет, старые гасятся (rc=$rc)" \
    '[ "$rc" -eq 0 ] && ! grep -q "gz topic" "$WORK/vlog.txt" && grep -q "pkill -f gz-transport-topic" "$WORK/vlog.txt" && grep -qx "CAMERAS=0" "$WORK/vout.txt"'
run_video runcoverage.sh CAMERAS=1; rc=$?
check "runcoverage.sh CAMERAS=1: подписчики запущены (rc=$rc)" \
    '[ "$rc" -eq 0 ] && grep -q "gz topic -e -t /sim/video/video_chase" "$WORK/vlog.txt"'
run_video runvideo.sh CAMERAS=2; rc=$?
check "runvideo.sh CAMERAS=2: отказ, docker не вызывался (rc=$rc)" '[ "$rc" -eq 2 ] && [ ! -s "$WORK/vlog.txt" ]'

# ── 7. замок в деплое ─────────────────────────────────────────────────────
fake_free() { echo HIL_FREE; }
mk_probe() { printf '#!/usr/bin/env bash\n%s\n' "$1" > "$WORK/bin/probe"; chmod +x "$WORK/bin/probe"; }
mk_probe 'echo HIL_FREE'
out=$(bash "$LOCKCHK" "$WORK/bin/probe"); rc=$?
check "check_hil_lock: замка нет → 0" '[ "$rc" -eq 0 ]'
mk_probe 'printf "HIL_LOCKED\nHIL on since 2026-11-04 by shifu\n"'
out=$(bash "$LOCKCHK" "$WORK/bin/probe"); rc=$?
check "check_hil_lock: замок → 1 и текст про hil.sh off" '[ "$rc" -eq 1 ] && grep -q "hil.sh off" <<<"$out" && grep -q "by shifu" <<<"$out"'
mk_probe 'echo "ssh: connect to host 10.1.1.10 port 22: No route"; exit 255'
out=$(bash "$LOCKCHK" "$WORK/bin/probe"); rc=$?
check "check_hil_lock: нет ответа → 2" '[ "$rc" -eq 2 ]'
mk_probe 'echo "Warning: Permanently added x (ECDSA) to the list of known hosts." >&2; echo HIL_FREE'
out=$(bash "$LOCKCHK" "$WORK/bin/probe"); rc=$?
check "check_hil_lock: stderr-предупреждение known hosts + HIL_FREE → 0" '[ "$rc" -eq 0 ]'
mk_probe 'echo "Warning: Permanently added x (ECDSA) to the list of known hosts."; echo HIL_FREE'
out=$(bash "$LOCKCHK" "$WORK/bin/probe"); rc=$?
check "check_hil_lock: предупреждение строкой в stdout + HIL_FREE → 0" '[ "$rc" -eq 0 ]'
mk_probe 'echo "Warning: Permanently added x (ECDSA)." >&2; printf "HIL_LOCKED\nby shifu\n"'
out=$(bash "$LOCKCHK" "$WORK/bin/probe"); rc=$?
check "check_hil_lock: предупреждение + HIL_LOCKED → 1" '[ "$rc" -eq 1 ] && grep -q "by shifu" <<<"$out"'
mk_probe 'exit 0'
out=$(bash "$LOCKCHK" "$WORK/bin/probe"); rc=$?
check "check_hil_lock: пустой вывод → 2" '[ "$rc" -eq 2 ]'
mk_probe 'echo "Warning: only stderr" >&2'
out=$(bash "$LOCKCHK" "$WORK/bin/probe"); rc=$?
check "check_hil_lock: только stderr без маркера → 2" '[ "$rc" -eq 2 ]'
# Настоящая проверка на «Pi»: команда — bash -c.
mk_probe 'exec bash -c "$1"'
out=$(HIL_LOCK="$WORK/tmp/hl" bash "$LOCKCHK" "$WORK/bin/probe"); rc=$?
check "check_hil_lock: живой bash, файла нет → 0" '[ "$rc" -eq 0 ]'
echo "x" > "$WORK/tmp/hl"
out=$(HIL_LOCK="$WORK/tmp/hl" bash "$LOCKCHK" "$WORK/bin/probe"); rc=$?
check "check_hil_lock: живой bash, файл есть → 1" '[ "$rc" -eq 1 ]'

W_LOCK=$(grep -n -m1 'name: "\[Main Pi\] HIL lock' "$WORKFLOW" | cut -d: -f1)
W_FIRST_STOP=$(grep -n -m1 'name: ".*Stop Containers"' "$WORKFLOW" | cut -d: -f1)
W_FIRST_UPDATE=$(grep -n -m1 'name: ".*Update Code"' "$WORKFLOW" | cut -d: -f1)
check "деплой: шаг замка HIL до первого Update Code и Stop Containers" \
    '[ -n "$W_LOCK" ] && [ "$W_LOCK" -lt "$W_FIRST_STOP" ] && [ "$W_LOCK" -lt "$W_FIRST_UPDATE" ]'
check "деплой: шаг замка вызывает check_hil_lock.sh и не маскирован" \
    'sed -n "${W_LOCK},$((W_LOCK + 6))p" "$WORKFLOW" | grep -q "check_hil_lock.sh" && ! sed -n "${W_LOCK},$((W_LOCK + 6))p" "$WORKFLOW" | grep -qE "continue-on-error|\|\| *(true|echo)"'

# ── 9. e2e-режим робота: рекреация voice-assistant сбросит e2e_mode (#4686) ──
# Fail-closed: продолжать on можно ТОЛЬКО по достоверному false. true, пустой/битый
# вывод и ненулевой probe — отказ ДО любых записей на Pi (helpers/замок) и до
# остановки моторов/сима. Проба — read-only и идёт до push_helpers. off только
# предупреждает: restore — возврат робота с моторами, его не блокируем.
no_side_effects() {  # ни lock/motor/compose, ни записей на Pi (rput пишет через «cat >»)
    [ ! -f "$WORK/tmp/hil.lock" ] \
        && ! grep -q "docker stop" "$WORK/docker.log" \
        && ! grep -q "compose" "$WORK/docker.log" \
        && ! grep -q "lock-take" "$WORK/ssh.log" \
        && ! grep -q "cat >" "$WORK/ssh.log"
}
reset_state
run_hil on FAKE_E2E_MODE='Boolean value is: True'; rc=$?
check "on при e2e_mode=true: отказ (rc=$rc), ни lock/motors/compose, ни записей на Pi" \
    '[ "$rc" -ne 0 ] && no_side_effects'
check "on при e2e_mode=true: причина в сообщении (#4686)" 'grep -q "#4686" "$WORK/out.log"'
reset_state
run_hil on FAKE_E2E_MODE='это не ответ узла'; rc=$?
check "on при битом ответе пробы: отказ (rc=$rc), side effects нет" \
    '[ "$rc" -ne 0 ] && no_side_effects'
reset_state
run_hil on FAKE_E2E_MODE=''; rc=$?
check "on при пустом ответе пробы: отказ (rc=$rc), side effects нет" \
    '[ "$rc" -ne 0 ] && no_side_effects'
reset_state
run_hil on FAKE_E2E_MODE='__PROBE_FAIL__'; rc=$?
check "on при ненулевой пробе (rc=$rc): отказ, side effects нет" \
    '[ "$rc" -ne 0 ] && no_side_effects'
reset_state
run_hil on FAKE_E2E_MODE='Boolean value is: False'; rc=$?
check "on при e2e_mode=false: штатно, выход 0 (rc=$rc)" '[ "$rc" -eq 0 ]'
check "e2e-проба поднимает ROS environment внутри docker exec (дистрибутив стенда по умолчанию - lyrical)" \
    'grep -q "source /opt/ros/lyrical/setup.bash" "$WORK/ssh.log" && grep -q "source /ws/install/setup.bash" "$WORK/ssh.log" && ! grep -q "/opt/ros/humble" "$WORK/ssh.log"'
# Дистрибутив стенда задаёт HIL_ROS_DISTRO (#6302): команды в контейнерах зовут setup.bash именно его.
reset_state
run_hil on FAKE_E2E_MODE='Boolean value is: False' HIL_ROS_DISTRO=humble; rc=$?
check "HIL_ROS_DISTRO=humble: команды стенда зовут /opt/ros/humble/setup.bash (rc=$rc)" \
    '[ "$rc" -eq 0 ] && grep -q "source /opt/ros/humble/setup.bash" "$WORK/ssh.log" && ! grep -q "/opt/ros/lyrical" "$WORK/ssh.log"'
reset_state
run_hil on >/dev/null
: > "$WORK/docker.log"; : > "$WORK/ssh.log"
run_hil off FAKE_E2E_MODE='Boolean value is: True'; rc=$?
check "off при e2e_mode=true: предупреждение в логе, restore проходит (rc=$rc)" \
    '[ "$rc" -eq 0 ] && grep -q "#4686" "$WORK/out.log" && grep -q "up -d --no-deps --pull never voice-assistant" "$WORK/docker.log"'
reset_state
run_hil on >/dev/null
: > "$WORK/docker.log"; : > "$WORK/ssh.log"
run_hil off FAKE_E2E_MODE='__PROBE_FAIL__'; rc=$?
check "off при ненулевой пробе: предупреждение, restore проходит (rc=$rc)" \
    '[ "$rc" -eq 0 ] && grep -q "#4686" "$WORK/out.log" && grep -q "up -d --no-deps --pull never voice-assistant" "$WORK/docker.log"'

# ── pin: один ключ на сервис (дубль docker ps / повторный pin) ────────────
# Живой баг 2026-11-18: recreate оставил abe6c83d1f0a_imu-filter; pin писал
# nav2 дважды → compose «mapping key "nav2" already defined», off exit 1, замок.
PINWORK="$(mktemp -d)"
mkdir -p "$PINWORK/bin" "$PINWORK/compose"
cat > "$PINWORK/bin/docker" <<'EOF'
#!/usr/bin/env bash
# Фикстура docker ps: nav2 дважды (склейка/осиротевший recreate), образ разный. ps отдаёт «сервис
# идентификатор», образ — docker inspect {{.Config.Image}} (#5325). PIN_NAV2_IMAGE — образ первого nav2.
case "$1" in
    ps)
        echo "nav2 c1"
        echo "imu-filter c2"
        echo "nav2 c3"
        ;;
    inspect)
        case "${@: -1}" in
            c1) echo "${PIN_NAV2_IMAGE:-ghcr.io/krikz/rob_box:nav2-first}" ;;
            c2) echo "ghcr.io/krikz/rob_box:imu-v1" ;;
            c3) echo "ghcr.io/krikz/rob_box:nav2-dup" ;;
        esac
        ;;
esac
exit 0
EOF
chmod +x "$PINWORK/bin/docker"
PIN_PATH="$PINWORK/bin:$PATH"
PIN_OUT="$PINWORK/main.images.yaml"
PATH="$PIN_PATH" bash "$REPO_ROOT/scripts/hil/remote_pi.sh" pin "$PINWORK/compose" "$PIN_OUT" \
    >"$PINWORK/pin1.log" 2>&1
pin_rc=$?
check "pin: выход 0 при дубле nav2 в docker ps (rc=$pin_rc)" '[ "$pin_rc" -eq 0 ]'
check "pin: ключ nav2 ровно один" \
    '[ "$(grep -c "^  nav2:" "$PIN_OUT")" -eq 1 ]'
check "pin: первый образ nav2 (newest first), не dup" \
    'grep -A1 "^  nav2:" "$PIN_OUT" | grep -q "nav2-first" && ! grep -q "nav2-dup" "$PIN_OUT"'
check "pin: imu-filter на месте, image: ровно два" \
    '[ "$(grep -c "^  imu-filter:" "$PIN_OUT")" -eq 1 ] && [ "$(grep -c "image:" "$PIN_OUT")" -eq 2 ]'
# compose отклоняет дубли ключей; сверка через python (без silent overwrite).
check "pin: уникальные ключи services (как compose)" \
    'python3 -c "import re,sys; t=open(sys.argv[1]).read(); ks=re.findall(r\"(?m)^  ([^ :]+):\", t); assert len(ks)==len(set(ks))==2 and ks[0]==\"nav2\" and \"nav2-first\" in t" "$PIN_OUT"'
# Повторный pin перезаписывает out — снова один nav2, не дописывает.
PATH="$PIN_PATH" bash "$REPO_ROOT/scripts/hil/remote_pi.sh" pin "$PINWORK/compose" "$PIN_OUT" \
    >"$PINWORK/pin2.log" 2>&1
check "повторный pin: nav2 по-прежнему один ключ" \
    '[ "$(grep -c "^  nav2:" "$PIN_OUT")" -eq 1 ] && [ "$(grep -c "image:" "$PIN_OUT")" -eq 2 ]'
check "pin без пометки: первой строкой сразу services" '[ "$(head -1 "$PIN_OUT")" = "services:" ]'
# #5325: контейнер создан по digest. Колонка .Image из docker ps печатала для него имя без тега и без
# digest, compose читал его как :latest, и hil.sh off падал на «No such image» (HIL 09.12.2026).
PIN_DIGEST='10.1.1.249:5000/krikz/rob_box@sha256:994fcc0000000000000000000000000000000000000000000000000000000000'
PATH="$PIN_PATH" PIN_NAV2_IMAGE="$PIN_DIGEST" bash "$REPO_ROOT/scripts/hil/remote_pi.sh" pin "$PINWORK/compose" "$PIN_OUT" \
    "HIL on since 2026-12-09T18:20:00Z by vector@pc sandbox=10.1.1.30 maps=/home/ros2/rob_box_hil/maps" >"$PINWORK/pin3.log" 2>&1
check "pin: образ по digest записан целиком, с digest" \
    'grep -A1 "^  nav2:" "$PIN_OUT" | grep -qF "image: \"$PIN_DIGEST\""'
check "pin с пометкой: строка замка — первой строкой файла, дальше services" \
    '[ "$(head -1 "$PIN_OUT")" = "# hil-lock: HIL on since 2026-12-09T18:20:00Z by vector@pc sandbox=10.1.1.30 maps=/home/ros2/rob_box_hil/maps" ] && [ "$(sed -n 2p "$PIN_OUT")" = "services:" ]'
check "pin с пометкой: файл остаётся YAML с двумя сервисами" \
    'python3 -c "import sys, yaml; d = yaml.safe_load(open(sys.argv[1], encoding=\"utf-8\")); assert sorted(d[\"services\"]) == [\"imu-filter\", \"nav2\"], d" "$PIN_OUT"'
rm -rf "$PINWORK"

# ── 6b. образы возврата: off берёт закрепление своего on (#5325) ─────────
# Сеанс подменил образ nav2 (четвёртый файл compose с image: по digest): HIL-контейнер nav2 создан из
# другого образа. off обязан вернуть образ, который стоял до on, а не тот, что стоит сейчас.
reset_state
run_hil on >/dev/null
PIN_MAIN="$WORK/remote/main.images.yaml"
check "on: закрепление Main помечено строкой замка" \
    '[ "$(head -1 "$PIN_MAIN")" = "# hil-lock: $(cat "$WORK/tmp/hil.lock")" ]'
check "on: закрепление Sound помечено той же строкой замка" \
    '[ "$(head -1 "$WORK/remote/sound.images.yaml")" = "# hil-lock: $(cat "$WORK/tmp/hil.lock")" ]'
printf '%s\n' '10.1.1.249:5000/krikz/rob_box@sha256:994fcc' > "$WORK/state/nav2.cimage"
: > "$WORK/docker.log"; : > "$WORK/ssh.log"
run_hil off; rc=$?
check "off после подмены образа: выход 0 (rc=$rc)" '[ "$rc" -eq 0 ]' || cat "$WORK/out.log"
check "off: Main и Sound не закрепляются заново — образы из закрепления on" \
    '! grep -q "working_dir=$WORK/main" "$WORK/docker.log" && ! grep -q "working_dir=$WORK/sound" "$WORK/docker.log" && [ "$(grep -c "образы — из закрепления on" "$WORK/out.log")" -eq 2 ]'
check "off: в закреплении nav2 — образ до on, подменённого нет" \
    'grep -A1 "^  nav2:" "$PIN_MAIN" | grep -q "nav2-humble-dev-abc" && ! grep -q "994fcc" "$PIN_MAIN"'
check "off: Vision закрепляется по своим контейнерам (их HIL не пересоздаёт)" \
    'grep -q "working_dir=$WORK/vision" "$WORK/docker.log"'
# Файл закрепления от другого сеанса (пометка — чужой замок): ему не верим, закрепляем по тому, что стоит.
reset_state
run_hil on >/dev/null
sed -i '1s/.*/# hil-lock: HIL on since 2026-11-01T00:00:00Z by other@host sandbox=10.1.1.30 maps=\/old/' "$PIN_MAIN"
: > "$WORK/docker.log"
run_hil off; rc=$?
check "off с чужой пометкой в закреплении: Main закрепляется заново (rc=$rc)" \
    '[ "$rc" -eq 0 ] && grep -q "working_dir=$WORK/main" "$WORK/docker.log" && [ "$(grep -c "образы — из закрепления on" "$WORK/out.log")" -eq 1 ]'
# Файла закрепления нет вовсе (перезагрузка платы стёрла /tmp) — как раньше.
reset_state
run_hil on >/dev/null
rm -f "$PIN_MAIN" "$WORK/remote/sound.images.yaml"
: > "$WORK/docker.log"
run_hil off; rc=$?
check "off без файлов закрепления: закрепление по тому, что стоит, выход 0 (rc=$rc)" \
    '[ "$rc" -eq 0 ] && grep -q "working_dir=$WORK/main" "$WORK/docker.log" && grep -q "working_dir=$WORK/sound" "$WORK/docker.log"'

# ── 12. штатный Depot сам выставляет HIL_EXPECT_WORLD; Polygon без env молчит (#4694) ──
# run_depot.sh on без заранее выставленного env: копия Compose — обычный Polygon →
# WORLD_MISMATCH до hil.sh (фейковый HIL_CMD не должен вызваться, цель не уходит).
DEPOT="$REPO_ROOT/scripts/hil/video/run_depot.sh"
POLY="$WORK/poly-sbx"
mkdir -p "$POLY/docker/sim"
cp "$REPO_ROOT/docker/sim/compose.hil.yaml" "$POLY/docker/sim/compose.hil.yaml"
printf '#!/bin/sh\necho HIL_ON >> "$FAKE_HIL_LOG"\n' > "$WORK/bin/fake_hil"
chmod +x "$WORK/bin/fake_hil"
: > "$WORK/fake_hil.log"
env -u HIL_EXPECT_WORLD HIL_CMD="$WORK/bin/fake_hil" HIL_SANDBOX_REPO="$POLY" \
    FAKE_HIL_LOG="$WORK/fake_hil.log" \
    bash "$DEPOT" on > "$WORK/depot-poly.log" 2>&1
rc=$?
check "Depot-сценарий без env на обычном Polygon: WORLD_MISMATCH до hil.sh (rc=$rc)" \
    '[ "$rc" -ne 0 ] && grep -q WORLD_MISMATCH "$WORK/depot-poly.log" && [ ! -s "$WORK/fake_hil.log" ]'
check "Depot-сценарий без env: цель не отправлена" \
    '! grep -q "runvideo\\|GOAL" "$WORK/depot-poly.log"'

# Та же команда на Depot-копии (точный world:= и том /sim_video): env выставлен, hil.sh вызван.
DEPOT_SBX="$WORK/depot-sbx"
mkdir -p "$DEPOT_SBX/docker/sim"
python3 - "$REPO_ROOT/docker/sim/compose.hil.yaml" "$DEPOT_SBX/docker/sim/compose.hil.yaml" <<'PY'
import pathlib, sys
src, dst = sys.argv[1:]
text = pathlib.Path(src).read_text(encoding="utf-8")
old = """    volumes:
      - ./hil_run.sh:/hil_run.sh:ro
    command:
      - /ros_scripts/ros_with_namespace.sh
      - /hil_run.sh
      - world:=/sim_worlds/${SIM_WORLD:-polygon}.sdf
"""
new = """    volumes:
      - ./hil_run.sh:/hil_run.sh:ro
      - /home/ros2/rob_box_hilvideo/out:/sim_video
    command:
      - /ros_scripts/ros_with_namespace.sh
      - bash
      - -c
      - python3 /mkdepot.py && exec /hil_run.sh world:=/sim_video/world.sdf x:=0.0 y:=0.0 yaw:=0.0
"""
if old not in text:
    raise SystemExit("compose block not found")
pathlib.Path(dst).write_text(text.replace(old, new, 1), encoding="utf-8")
PY
ART="$WORK/depot-art"
rm -rf "$ART"
: > "$WORK/fake_hil.log"
env -u HIL_EXPECT_WORLD HIL_CMD="$WORK/bin/fake_hil" HIL_SANDBOX_REPO="$DEPOT_SBX" \
    HIL_WORLD_CHECK_DIR="$ART" FAKE_HIL_LOG="$WORK/fake_hil.log" \
    bash "$DEPOT" on > "$WORK/depot-on.log" 2>&1
rc=$?
check "Depot-сценарий без env на Depot-копии: сам выставил depot и позвал hil.sh (rc=$rc)" \
    '[ "$rc" -eq 0 ] && grep -q "^HIL_ON$" "$WORK/fake_hil.log" && grep -qx "HIL_EXPECT_WORLD=depot" "$ART/expect_world.txt"'
check "Depot-сценарий: каталог Compose записан до hil.sh" \
    '[ "$(cat "$ART/compose_dir.txt")" = "$DEPOT_SBX" ]'

# goals без PASS мира — цель не уходит (фейковый runvideo не вызывается).
printf '#!/bin/sh\necho GOAL >> "$FAKE_GOAL_LOG"\n' > "$WORK/bin/fake_route"
chmod +x "$WORK/bin/fake_route"
: > "$WORK/fake_goal.log"
env -u HIL_EXPECT_WORLD HIL_WORLD_CHECK_DIR="$WORK/no-such-world" RUNVIDEO="$WORK/bin/fake_route" \
    FAKE_GOAL_LOG="$WORK/fake_goal.log" \
    bash "$DEPOT" goals M1 > "$WORK/depot-goals.log" 2>&1
rc=$?
check "Depot goals без проверки мира: WORLD_MISMATCH, цель не отправлена (rc=$rc)" \
    '[ "$rc" -ne 0 ] && grep -q WORLD_MISMATCH "$WORK/depot-goals.log" && [ ! -s "$WORK/fake_goal.log" ]'

# goals после FAIL-вердикта — тоже не шлёт. После PASS — шлёт.
printf 'FAIL: WORLD_MISMATCH: args missing\n' > "$ART/verdict.txt"
env HIL_WORLD_CHECK_DIR="$ART" RUNVIDEO="$WORK/bin/fake_route" FAKE_GOAL_LOG="$WORK/fake_goal.log" \
    bash "$DEPOT" goals M1 > "$WORK/depot-goals-fail.log" 2>&1
rc=$?
check "Depot goals при WORLD_MISMATCH: цель не отправлена (rc=$rc)" \
    '[ "$rc" -ne 0 ] && [ ! -s "$WORK/fake_goal.log" ]'
printf 'PASS: depot: args world.sdf, mount /sim_video, sdf Depot_vid\n' > "$ART/verdict.txt"
env HIL_WORLD_CHECK_DIR="$ART" RUNVIDEO="$WORK/bin/fake_route" FAKE_GOAL_LOG="$WORK/fake_goal.log" \
    bash "$DEPOT" goals M1 > "$WORK/depot-goals-pass.log" 2>&1
rc=$?
check "Depot goals после PASS: первая цель ушла (rc=$rc)" \
    '[ "$rc" -eq 0 ] && grep -q "^GOAL$" "$WORK/fake_goal.log"'

# Голый hil.sh on — точка входа runvideo и одиночных M1/R7 (#4694).
# Без env копия Compose сама решает, обязателен ли гейт.
# Потеря overlay: обычный Polygon вместо Depot — WORLD_MISMATCH до цели.
SDF="$WORK/gazebo.sdf"
printf '%s\n' "<?xml version='1.0'?><sdf><world name='polygon'><model name='polygon_walls'/></world></sdf>" > "$SDF"
printf '%s\n' "world:=/sim_worlds/polygon.sdf" > "$WORK/state/t-hil-gazebo.args"
printf '%s\n' "/sim_worlds" > "$WORK/state/t-hil-gazebo.mounts"
printf '%s\n' "sha256:polygon" > "$WORK/state/t-hil-gazebo.image"
ARTP="$WORK/art-poly"
rm -rf "$ARTP"
run_hil on HIL_WORLD_CHECK_DIR="$ARTP" FAKE_GAZEBO_SDF="$SDF"; rc=$?
check "голый hil.sh on, обычный Polygon без env: гейт молчит, выход 0 (rc=$rc)" \
    '[ "$rc" -eq 0 ] && ! grep -q WORLD_MISMATCH "$WORK/out.log"'
check "голый hil.sh on, Polygon: вердикта мира нет" \
    '[ ! -f "$ARTP/verdict.txt" ]'

# Копия Compose — штатный Depot (mkdepot + /sim_video, как живые M1/R7),
# контейнер поднялся с polygon.sdf. Env не выставлен. Гейт обязателен.
# reset_state снимает замок прошлого on; факты gazebo пишем заново.
reset_state
printf '%s\n' "world:=/sim_worlds/polygon.sdf" > "$WORK/state/t-hil-gazebo.args"
printf '%s\n' "/sim_worlds" > "$WORK/state/t-hil-gazebo.mounts"
printf '%s\n' "sha256:polygon" > "$WORK/state/t-hil-gazebo.image"
cp "$DEPOT_SBX/docker/sim/compose.hil.yaml" "$WORK/sbx/docker/sim/compose.hil.yaml"
ARTD="$WORK/art-depot"
rm -rf "$ARTD"
run_hil on HIL_WORLD_CHECK_DIR="$ARTD" FAKE_GAZEBO_SDF="$SDF"; rc=$?
check "голый hil.sh on, Depot-копия без env, args polygon: WORLD_MISMATCH (rc=$rc)" \
    '[ "$rc" -ne 0 ] && grep -q WORLD_MISMATCH "$WORK/out.log"'
check "голый hil.sh on, Depot-копия: сим погашен, цель не логировалась" \
    '[ ! -f "$WORK/state/t-hil-gazebo" ] && ! grep -q "HIL включён" "$WORK/out.log"'
check "голый hil.sh on, Depot-копия: артефакты compose/args/image" \
    '[ -f "$ARTD/compose_dir.txt" ] && [ -f "$ARTD/gazebo_command.txt" ] && [ -f "$ARTD/sdf.sha256" ]'
# вернуть обычную копию, чтобы хвост файла не зависел от Depot
cp "$REPO_ROOT/docker/sim/compose.hil.yaml" "$WORK/sbx/docker/sim/compose.hil.yaml"
rm -f "$WORK/state/t-hil-gazebo.args" "$WORK/state/t-hil-gazebo.mounts"

# ── 13. потолочная камера на кадре сима (#5877) ───────────────────────────
# Копия compose песочницы здесь — настоящий docker/sim/compose.hil.yaml (строкой выше): он передаёт ceiling_camera.
CEIL_ENV_OFF="SIM_CEILING_CAMERA='false' SIM_CEILING_CAMERA_HZ='5'"
CEIL_ENV_ON="SIM_CEILING_CAMERA='true' SIM_CEILING_CAMERA_HZ='3'"
CEIL_UP="docker compose -f docker-compose.yaml -f '$WORK/remote/vision.images.yaml' -f '$WORK/remote/vision.hil-ceiling.yaml' up -d --no-deps --pull never ceiling-camera"
# Без флага ceiling-camera в HIL стоит, как раньше: ни оверлея, ни пробы детектора; песочнице — false.
reset_state
run_hil on; rc=$?
N_CEIL=$(grep -c -E "vision\.hil-ceiling\.yaml' up|apriltag/detections|SIM_CEILING_CAMERA=true" "$WORK/ssh.log")
check "on без HIL_SIM_CEILING_CAMERA: ceiling-camera стоит, оверлей и проба детектора не звались ($N_CEIL, rc=$rc), песочнице — false" \
    '[ "$rc" -eq 0 ] && [ "$N_CEIL" -eq 0 ] && [ "$(cat "$WORK/state/ceiling-camera")" = exited ] && grep -qF -- "$CEIL_ENV_OFF" "$WORK/ssh.log"'
run_hil off >/dev/null 2>&1
# Негодные значения — отказ до ssh: они уходят в команду compose песочницы и в URDF сенсора.
for bad in "HIL_SIM_CEILING_CAMERA=yes" "HIL_SIM_CEILING_CAMERA=true;reboot" "HIL_SIM_CEILING_CAMERA_HZ=0" \
           "HIL_SIM_CEILING_CAMERA_HZ=16" "HIL_SIM_CEILING_CAMERA_HZ=2.5" "HIL_VISION_FRAME_S=soon"; do
    reset_state
    run_hil on HIL_SIM_CEILING_CAMERA=true "$bad"; rc=$?
    check "on отказывает при HIL_SIM_CEILING_CAMERA=true и $bad (rc=$rc), ssh не вызывался" \
        '[ "$rc" -ne 0 ] && grep -q "${bad%%=*}=" "$WORK/out.log" && [ ! -s "$WORK/ssh.log" ]'
done
# Чекаут песочницы или образ сима до #5877 — отказ до замка: моторы не трогались.
reset_state
cp "$WORK/sbx/docker/sim/compose.hil.yaml" "$WORK/compose.hil.keep"
printf '%s\n' "$TILT_SBX_LINE" > "$WORK/sbx/docker/sim/compose.hil.yaml"
run_hil on HIL_SIM_CEILING_CAMERA=true; rc=$?
cp "$WORK/compose.hil.keep" "$WORK/sbx/docker/sim/compose.hil.yaml"
check "on: compose песочницы не передаёт ceiling_camera — отказ до замка (rc=$rc), моторы не трогались" \
    '[ "$rc" -ne 0 ] && grep -q "не передаёт ceiling_camera" "$WORK/out.log" && ! grep -q "lock-take" "$WORK/ssh.log" && ! grep -q "remote_pi.sh .stop." "$WORK/ssh.log"'
reset_state
run_hil on HIL_SIM_CEILING_CAMERA=true FAKE_SIM_NO_CEILING=1; rc=$?
check "on: в URDF образа сима нет сенсора потолочной камеры — отказ до замка (rc=$rc), моторы не трогались" \
    '[ "$rc" -ne 0 ] && grep -q "нет сенсора ceiling_camera_sensor" "$WORK/out.log" && ! grep -q "lock-take" "$WORK/ssh.log" && ! grep -q "remote_pi.sh .stop." "$WORK/ssh.log"'
# Успех. Порядок: узлы Vision остановлены → образы закреплены → сим с камерой → ceiling-camera с оверлеем →
# её метка → выдача детектора → «HIL включён». Отпечаток галереи лиц — только у зрения (#5801), здесь его нет.
reset_state
run_hil on HIL_SIM_CEILING_CAMERA=true HIL_SIM_CEILING_CAMERA_HZ=3; rc=$?
check "on с потолочной камерой: выход 0 (rc=$rc)" '[ "$rc" -eq 0 ]' || cat "$WORK/out.log"
L_VISION_STOP=$(line_of "vision|.*remote_pi.sh 'stop' 'oak-d' 'ceiling-camera' 'vision-hailo' 'vision-face'" "$WORK/ssh.log")
L_VISION_PIN=$(line_of "vision|.*remote_pi.sh 'pin' '$WORK/vision' '$WORK/remote/vision.images.yaml' 'HIL on since" "$WORK/ssh.log")
L_GAZEBO_UP=$(line_of "up -d --no-build zenoh-router gazebo" "$WORK/ssh.log")
L_CEIL_UP=$(grep -n -F -- "$CEIL_UP" "$WORK/ssh.log" | head -n 1 | cut -d: -f1)
L_CEIL_SOURCE=$(line_of "vision|.*remote_pi.sh 'env' 'ceiling-camera' 'HIL_CEILING_SOURCE'" "$WORK/ssh.log")
L_CEIL_PROBE=$(line_of "vision|docker exec 'ceiling-camera' /ros_scripts/ros_tool.sh -t '60' bash -c 'source /opt/ros/lyrical/setup.bash && ros2 topic echo --once /ceiling_camera/apriltag/detections'" "$WORK/ssh.log")
check "on с потолочной камерой: Vision остановлен → образы закреплены → сим → ceiling-camera с оверлеем → её метка → выдача детектора" \
    '[ -n "$L_VISION_STOP" ] && [ -n "$L_VISION_PIN" ] && [ -n "$L_GAZEBO_UP" ] && [ -n "$L_CEIL_UP" ] && [ -n "$L_CEIL_SOURCE" ] && [ -n "$L_CEIL_PROBE" ] && [ "$L_VISION_STOP" -lt "$L_VISION_PIN" ] && [ "$L_VISION_PIN" -lt "$L_GAZEBO_UP" ] && [ "$L_GAZEBO_UP" -lt "$L_CEIL_UP" ] && [ "$L_CEIL_UP" -lt "$L_CEIL_SOURCE" ] && [ "$L_CEIL_SOURCE" -lt "$L_CEIL_PROBE" ]'
check "on с потолочной камерой: песочнице — флаг и частота, оверлей доставлен таким, как в репозитории, ros_tool.sh проверен и на Vision" \
    'grep -qF -- "$CEIL_ENV_ON" "$WORK/ssh.log" && cmp -s "$REPO_ROOT/docker/vision/compose.hil-ceiling.yaml" "$WORK/remote/vision.hil-ceiling.yaml" && grep -q "^vision|test -x .*/vision/../common/scripts/ros_tool.sh" "$WORK/ssh.log"'
check "on с потолочной камерой: ceiling-camera работает с меткой стенда, остальные камеры и узлы зрения стоят, галерею лиц не трогали" \
    '[ "$(cat "$WORK/state/ceiling-camera")" = running ] && [ "$(cat "$WORK/state/ceiling-camera.ceilsrc")" = sim ] && [ "$(cat "$WORK/state/oak-d")" = exited ] && [ "$(cat "$WORK/state/vision-face")" = exited ] && ! grep -q "tree-print" "$WORK/ssh.log" && [ ! -e "$WORK/state/hil-camera-decoder" ]'
L_CEIL_OK=$(line_of "потолочная камера работает на кадре сима: детектор выдал кадр, меток в нём 1" "$WORK/out.log")
L_HIL_ON=$(line_of "HIL включён" "$WORK/out.log")
check "on с потолочной камерой: «потолочная камера работает» (меток в кадре 1) сказано до «HIL включён»" \
    '[ -n "$L_CEIL_OK" ] && [ -n "$L_HIL_ON" ] && [ "$L_CEIL_OK" -lt "$L_HIL_ON" ]'
L_CEIL_JPEG=$(line_of "✅ JPEG потолка для консоли и шлема: /ceiling_camera/image_raw/compressed объявлена" "$WORK/out.log")
check "on с потолочной камерой: JPEG для шлема проверен через ros_tool.sh после выдачи детектора, «объявлена» — до «HIL включён» (#5887)" \
    'grep -q "^vision|docker exec .ceiling-camera. /ros_scripts/ros_tool.sh -t 20 bash -c .source /opt/ros/lyrical/setup.bash && ros2 topic info /ceiling_camera/image_raw/compressed" "$WORK/ssh.log" && [ -n "$L_CEIL_JPEG" ] && [ "$L_CEIL_OK" -lt "$L_CEIL_JPEG" ] && [ "$L_CEIL_JPEG" -lt "$L_HIL_ON" ]'
run_hil status; rc=$?
check "status в сеансе с потолочной камерой: источник кадров ceiling-camera — sim (rc=$rc)" \
    'grep -q "ceiling-camera HIL_CEILING_SOURCE=sim" "$WORK/out.log"'
# off возвращает боевую ceiling-camera тем же compose, что остальные узлы Vision, образ — из закрепления on.
: > "$WORK/ssh.log"
run_hil off; rc=$?
L_VISION_BACK=$(line_of "vision|.*remote_pi.sh 'compose' '$WORK/vision' '-f' 'docker-compose.yaml' '-f' '$WORK/remote/vision.images.yaml' 'up' '-d' '--no-deps' '--pull' 'never' 'oak-d' 'ceiling-camera' 'vision-hailo' 'vision-face'" "$WORK/ssh.log")
check "off после потолочной камеры: выход 0 (rc=$rc), ceiling-camera возвращена без оверлея, образы из закрепления on" \
    '[ "$rc" -eq 0 ] && [ -n "$L_VISION_BACK" ] && [ ! -e "$WORK/state/ceiling-camera.ceilsrc" ] && [ "$(cat "$WORK/state/ceiling-camera")" = running ] && grep -q "образы — из закрепления on ($WORK/remote/vision.images.yaml)" "$WORK/out.log" && grep -q "HIL выключен, робот в боевом режиме" "$WORK/out.log"'
# Детектор молчит (кадр сима не дошёл) — отказ, робот возвращён в бой: замка нет, ceiling-camera боевая.
reset_state
run_hil on HIL_SIM_CEILING_CAMERA=true HIL_VISION_FRAME_S=1 FAKE_CEILING_DETECTIONS=__NONE__; rc=$?
check "on с потолочной камерой: детектор молчит — отказ (rc=$rc), робот возвращён, ceiling-camera без оверлея" \
    '[ "$rc" -ne 0 ] && grep -q "за 1 с детектор меток потолка ничего не выдал" "$WORK/out.log" && [ ! -e "$WORK/tmp/hil.lock" ] && [ ! -e "$WORK/state/ceiling-camera.ceilsrc" ] && [ "$(cat "$WORK/state/ceiling-camera")" = running ] && ! grep -q "HIL включён" "$WORK/out.log"'
# JPEG для шлема без издателя (republish не поднялся) — предупреждение, стенд включается: детектор меток работает.
reset_state
run_hil on HIL_SIM_CEILING_CAMERA=true FAKE_CEILING_JPEG_PUBS=0; rc=$?
check "on с потолочной камерой: у JPEG потолка нет издателя — предупреждение, стенд включён (rc=$rc, #5887)" \
    '[ "$rc" -eq 0 ] && grep -q "⚠️  JPEG потолка /ceiling_camera/image_raw/compressed без издателя" "$WORK/out.log" && ! grep -q "✅ JPEG потолка" "$WORK/out.log" && grep -q "HIL включён" "$WORK/out.log"'
# Оверлей не лёг (поднялась боевая камера) — отказ до пробы детектора, робот возвращён.
reset_state
run_hil on HIL_SIM_CEILING_CAMERA=true FAKE_CEILING_SOURCE_IGNORED=1; rc=$?
check "on с потолочной камерой: у ceiling-camera нет метки стенда — отказ (rc=$rc), проба детектора не звалась, робот возвращён" \
    '[ "$rc" -ne 0 ] && grep -q "HIL_CEILING_SOURCE=.unset., ждали .sim." "$WORK/out.log" && ! grep -q "apriltag/detections" "$WORK/ssh.log" && [ ! -e "$WORK/tmp/hil.lock" ] && ! grep -q "HIL включён" "$WORK/out.log"'

# ── 14. вход на песочницу ждём дольше ─────────────────────────────────────
# 19.12.2026 09:37Z: перегруженная песочница отдавала баннер sshd дольше минуты, off упал на «нет ssh» и бросил
# робота в HIL. Каждый вызов к песочнице — с её ConnectTimeout первым (у ssh побеждает первое), к платам — общий.
reset_state
run_hil on; rc_on=$?
run_hil off; rc_off=$?
N_SBX=$(grep -c '^sbx|' "$WORK/ssh.log.timeouts")
N_SBX_WAIT=$(grep -c '^sbx|ConnectTimeout=90$' "$WORK/ssh.log.timeouts")
N_PI=$(grep -c -E '^(main|vision|sound)\|' "$WORK/ssh.log.timeouts")
N_PI_FAST=$(grep -c -E '^(main|vision|sound)\|ConnectTimeout=10$' "$WORK/ssh.log.timeouts")
check "on/off: песочнице — вход до 90 с в каждом вызове ($N_SBX_WAIT из $N_SBX), платам — 10 с ($N_PI_FAST из $N_PI)" \
    '[ "$rc_on" -eq 0 ] && [ "$rc_off" -eq 0 ] && [ "$N_SBX" -gt 0 ] && [ "$N_SBX" -eq "$N_SBX_WAIT" ] && [ "$N_PI" -gt 0 ] && [ "$N_PI" -eq "$N_PI_FAST" ]'
reset_state
run_hil status HIL_SANDBOX_CONNECT_S=45; rc=$?
check "status: HIL_SANDBOX_CONNECT_S задаёт ожидание входа на песочницу (rc=$rc)" \
    'grep -q "^sbx|ConnectTimeout=45$" "$WORK/ssh.log.timeouts" && ! grep -q "^sbx|ConnectTimeout=90$" "$WORK/ssh.log.timeouts"'
# ── 15. голос стенда на e2e-базах (#6053 п.2) ─────────────────────────────
# Сценарий «познакомься»: живой голос за людей сима переименовал бы боевой профиль (#4054). Флаг HIL_VOICE_E2E
# включает режим e2e робота (#3904) после пересоздания voice-assistant; без подтверждения — отказ и возврат в бой.
for bad in "HIL_VOICE_E2E=yes" "HIL_VOICE_E2E=true;reboot" "HIL_VOICE_E2E_READY_S=0" "HIL_VOICE_E2E_READY_S=soon" \
           "HIL_VOICE_E2E_POLL_S=-1"; do
    reset_state
    run_hil on "$bad"; rc=$?
    check "on отказывает при $bad (rc=$rc), ssh не вызывался" \
        '[ "$rc" -ne 0 ] && grep -q "${bad%%=*}=" "$WORK/out.log" && [ ! -s "$WORK/ssh.log" ]'
done
# Без флага — как раньше: режим не пишется, замок без пометки, status называет режим.
reset_state
run_hil on; rc=$?
check "on без HIL_VOICE_E2E: режим e2e не пишется, замок без voice=e2e, status показывает e2e_mode=false (rc=$rc)" \
    '[ "$rc" -eq 0 ] && ! grep -q "param set /speaker_id_node" "$WORK/ssh.log" && ! grep -q "voice=e2e" "$WORK/tmp/hil.lock" && grep -q "/speaker_id_node e2e_mode=false (true — голосовые базы стенда" "$WORK/out.log"'
run_hil off >/dev/null
# Успех. Порядок: пересоздание voice-assistant с оверлеем → сим → включение режима → последователи → «HIL включён».
reset_state
run_hil on HIL_VOICE_E2E=true; rc=$?
check "on с голосом стенда: выход 0 (rc=$rc)" '[ "$rc" -eq 0 ]' || cat "$WORK/out.log"
L_SOUND_UP=$(line_of "sound|.*sound.hil.yaml' up -d --no-deps --pull never voice-assistant" "$WORK/ssh.log")
L_GAZEBO_UP=$(line_of "up -d --no-build zenoh-router gazebo" "$WORK/ssh.log")
L_E2E_SET=$(line_of "sound|.*ros2 param set /speaker_id_node e2e_mode true --no-daemon" "$WORK/ssh.log")
L_MCP=$(line_of "sound|.*ros2 param get /mcp_server e2e_mode_applied" "$WORK/ssh.log")
L_DIALOG=$(line_of "sound|.*ros2 param get /dialog_node e2e_mode_applied" "$WORK/ssh.log")
check "on с голосом стенда: voice-assistant с оверлеем → сим → e2e_mode=true владельцу → /mcp_server и /dialog_node" \
    '[ -n "$L_SOUND_UP" ] && [ -n "$L_GAZEBO_UP" ] && [ -n "$L_E2E_SET" ] && [ -n "$L_MCP" ] && [ -n "$L_DIALOG" ] && [ "$L_SOUND_UP" -lt "$L_GAZEBO_UP" ] && [ "$L_GAZEBO_UP" -lt "$L_E2E_SET" ] && [ "$L_E2E_SET" -lt "$L_MCP" ] && [ "$L_MCP" -lt "$L_DIALOG" ]'
L_VOICE_OK=$(line_of "Sound: голос стенда на e2e-базах: /speaker_id_node e2e_mode=true, /mcp_server /dialog_node e2e_mode_applied=true" "$WORK/out.log")
L_HIL_ON=$(line_of "HIL включён" "$WORK/out.log")
check "on с голосом стенда: подтверждение до «HIL включён», замок помечен voice=e2e, status — e2e_mode=true" \
    '[ -n "$L_VOICE_OK" ] && [ -n "$L_HIL_ON" ] && [ "$L_VOICE_OK" -lt "$L_HIL_ON" ] && grep -q " sandbox=[^ ]* voice=e2e maps=" "$WORK/tmp/hil.lock" && grep -q "/speaker_id_node e2e_mode=true (true — голосовые базы стенда" "$WORK/out.log" && [ "$(cat "$WORK/state/voice-assistant.e2e")" = True ]'
# off: режим своего on снимается до пересоздания voice-assistant, «чужого e2e-прогона» (#4686) в логе нет.
: > "$WORK/ssh.log"
run_hil off; rc=$?
L_E2E_OFF=$(line_of "sound|.*ros2 param set /speaker_id_node e2e_mode false --no-daemon" "$WORK/ssh.log")
L_SOUND_BACK=$(line_of "sound|.*remote_pi.sh 'compose' '$WORK/sound' .*'voice-assistant'" "$WORK/ssh.log")
check "off после голоса стенда: выход 0 (rc=$rc), e2e_mode=false до возврата voice-assistant, без предупреждения #4686" \
    '[ "$rc" -eq 0 ] && [ -n "$L_E2E_OFF" ] && [ -n "$L_SOUND_BACK" ] && [ "$L_E2E_OFF" -lt "$L_SOUND_BACK" ] && grep -q "снимаю режим e2e своего on" "$WORK/out.log" && ! grep -q "#4686" "$WORK/out.log" && [ ! -e "$WORK/tmp/hil.lock" ]'
# Чужой режим при off без пометки замка — по-прежнему предупреждение, не выключение (раздел 9).
reset_state
run_hil on >/dev/null
: > "$WORK/ssh.log"
run_hil off FAKE_E2E_MODE='Boolean value is: True'; rc=$?
check "off без voice=e2e в замке: чужой режим не выключается, предупреждение #4686 (rc=$rc)" \
    '[ "$rc" -eq 0 ] && ! grep -q "param set /speaker_id_node" "$WORK/ssh.log" && grep -q "#4686" "$WORK/out.log"'
# Отказы — после замка: робот возвращается в бой, «HIL включён» не печатается.
voice_returned() {
    [ ! -e "$WORK/tmp/hil.lock" ] && ! grep -q "HIL включён" "$WORK/out.log" && [ ! -e "$WORK/state/voice-assistant.wpdb" ] \
        && [ "$(cat "$WORK/state/voice-assistant")" = running ] && [ "$(cat "$WORK/state/ros2-control")" = running ]
}
reset_state
run_hil on HIL_VOICE_E2E=true HIL_VOICE_E2E_READY_S=1 HIL_VOICE_E2E_POLL_S=1 FAKE_E2E_MODE_IN_HIL=__SILENT__; rc=$?
check "on с голосом стенда: /speaker_id_node молчит — отказ (rc=$rc), режим не писался, робот возвращён" \
    '[ "$rc" -ne 0 ] && grep -q "/speaker_id_node не ответил за 1 с" "$WORK/out.log" && ! grep -q "param set /speaker_id_node e2e_mode true" "$WORK/ssh.log" && voice_returned'
reset_state
run_hil on HIL_VOICE_E2E=true FAKE_E2E_MODE_IN_HIL='Boolean value is: True'; rc=$?
check "on с голосом стенда: режим уже включён у пересозданного контейнера — отказ (rc=$rc), робот возвращён" \
    '[ "$rc" -ne 0 ] && grep -q "e2e_mode=.true., ждали false" "$WORK/out.log" && ! grep -q "param set /speaker_id_node e2e_mode true" "$WORK/ssh.log" && voice_returned'
reset_state
run_hil on HIL_VOICE_E2E=true FAKE_E2E_SET_IGNORED=1; rc=$?
check "on с голосом стенда: владелец не включил режим — отказ (rc=$rc), робот возвращён" \
    '[ "$rc" -ne 0 ] && grep -q "/speaker_id_node не включил e2e_mode (ответ=.false.)" "$WORK/out.log" && voice_returned'
reset_state
run_hil on HIL_VOICE_E2E=true HIL_VOICE_E2E_READY_S=1 HIL_VOICE_E2E_POLL_S=1 FAKE_E2E_STUCK=/dialog_node; rc=$?
check "on с голосом стенда: /dialog_node не применил режим — отказ (rc=$rc), режим своего on снят, робот возвращён" \
    '[ "$rc" -ne 0 ] && grep -q "/dialog_node не применил режим e2e (e2e_mode_applied=.false.)" "$WORK/out.log" && grep -q "снимаю режим e2e своего on" "$WORK/out.log" && voice_returned'
# Токен запуска (#5138, owner-check off): пометка voice=e2e стоит до token= и maps= — замок остаётся своим.
reset_state
TOKEN=0123456789abcdef0123456789abcdef
run_hil on HIL_VOICE_E2E=true HIL_RUN_TOKEN=$TOKEN; rc_on=$?
run_hil off HIL_RUN_TOKEN=$TOKEN; rc_off=$?
check "on/off с голосом стенда и токеном запуска: off признаёт свой замок (on rc=$rc_on, off rc=$rc_off)" \
    '[ "$rc_on" -eq 0 ] && [ "$rc_off" -eq 0 ] && [ ! -e "$WORK/tmp/hil.lock" ] && grep -q "снимаю режим e2e своего on" "$WORK/out.log"'
# ── 16. перелокализация по меткам потолка (#5896) ─────────────────────────
# Узел живёт в контейнере perception Main Pi. В сеансе с HIL_CEILING_RELOC=true контейнер пересоздаётся с оверлеем и
# картой стенда, в остальных стенд его не трогает (это проверяют разделы 3 и 6).
RELOC_ON=(HIL_SIM_CEILING_CAMERA=true HIL_CEILING_RELOC=true)
# Готовность узла и раскладку on узнаёт по строкам журнала. Переименуют их в узле — стенд отказывал бы на живом узле.
RELOC_NODE_SRC="$REPO_ROOT/src/rob_box_perception/rob_box_perception/ceiling_relocalization_node.py"
READY_MARK=$(sed -n 's/^RELOC_READY_MARK="\(.*\)"$/\1/p' "$HIL")
LAYOUT_MARK=$(sed -n 's/^RELOC_LAYOUT_MARK="\(.*\)"$/\1/p' "$HIL")
check "строки журнала узла перелокализации в hil.sh («$READY_MARK», «$LAYOUT_MARK») — те же, что печатает узел" \
    '[ -n "$READY_MARK" ] && [ -n "$LAYOUT_MARK" ] && grep -qF -- "с; $READY_MARK\")" "$RELOC_NODE_SRC" && grep -qF -- "f\"$LAYOUT_MARK {len(tags)} в кадре {frame}\"" "$RELOC_NODE_SRC"'
# Негодные значения и флаг без потолочной камеры (узлу нечего читать) — отказ до ssh.
for bad in "HIL_CEILING_RELOC=yes" "HIL_CEILING_RELOC=true;reboot" "HIL_CEILING_RELOC_READY_S=soon" \
           "HIL_SIM_CEILING_CAMERA=false"; do
    reset_state
    run_hil on "${RELOC_ON[@]}" "$bad"; rc=$?
    check "on отказывает при HIL_CEILING_RELOC=true и $bad (rc=$rc), ssh не вызывался" \
        '[ "$rc" -ne 0 ] && grep -q "${bad%%=*}=" "$WORK/out.log" && [ ! -s "$WORK/ssh.log" ]'
done
# Образ perception до #5896 узла не знает, и флаг никто не прочёл бы — отказ до замка: моторы не трогались.
reset_state
run_hil on "${RELOC_ON[@]}" FAKE_NO_RELOC=1; rc=$?
check "on с перелокализацией: образ perception узла не знает — отказ до замка (rc=$rc), моторы не трогались" \
    '[ "$rc" -ne 0 ] && grep -q "узла ceiling_relocalization не знает" "$WORK/out.log" && ! grep -q "lock-take" "$WORK/ssh.log" && ! grep -q "^docker stop" "$WORK/docker.log"'
# Успех. Порядок: контур Main без perception → сим и выдача детектора меток → perception с узлом → строка узла. Раньше
# нельзя: пока контур пересоздаётся, в /tf ещё штампы настоящих часов.
reset_state
run_hil on "${RELOC_ON[@]}" HIL_RTABMAP_MODE=localization; rc=$?
check "on с перелокализацией: выход 0 (rc=$rc)" '[ "$rc" -eq 0 ]'
[ "$rc" -eq 0 ] || cat "$WORK/out.log"
L_MAIN_UP=$(line_of "main.hil.yaml up -d --no-deps --pull never robot-state-publisher .* nav2$" "$WORK/docker.log")
L_DETECTOR=$(line_of "topic echo --once /ceiling_camera/apriltag/detections" "$WORK/docker.log")
L_RELOC_UP=$(line_of "main.hil.yaml up -d --no-deps --pull never perception$" "$WORK/docker.log")
L_RELOC_LOG=$(line_of "^docker logs perception$" "$WORK/docker.log")
check "on с перелокализацией: контур Main без perception → детектор меток на кадре сима → perception с оверлеем → журнал узла" \
    '[ -n "$L_MAIN_UP" ] && [ -n "$L_DETECTOR" ] && [ -n "$L_RELOC_UP" ] && [ -n "$L_RELOC_LOG" ] && [ "$L_MAIN_UP" -lt "$L_DETECTOR" ] && [ "$L_DETECTOR" -lt "$L_RELOC_UP" ] && [ "$L_RELOC_UP" -lt "$L_RELOC_LOG" ]'
check "on с перелокализацией: perception поднят с картой стенда, замок помечен reloc=ceiling, status — контейнер стенда с узлом" \
    'grep -qE "^main\|.* HIL_MAPS_DIR=.$WORK/hilmaps. HIL_RTABMAP_MODE=.localization. .* perception$" "$WORK/ssh.log" && grep -q " sandbox=[^ ]* reloc=ceiling maps=" "$WORK/tmp/hil.lock" && grep -q "perception USE_SIM_TIME=true CEILING_RELOCALIZATION_ENABLED=true" "$WORK/out.log"'
L_LAYOUT=$(line_of "раскладка меток: 100 в кадре map" "$WORK/out.log")
L_HIL_ON=$(line_of "HIL включён" "$WORK/out.log")
check "on с перелокализацией: раскладка сима названа до «HIL включён», предупреждений о раскладке и mapping нет" \
    '[ -n "$L_LAYOUT" ] && [ -n "$L_HIL_ON" ] && [ "$L_LAYOUT" -lt "$L_HIL_ON" ] && ! grep -q "⚠️  раскладки меток" "$WORK/out.log" && ! grep -q "⚠️  rtabmap строит карту" "$WORK/out.log"'
# restart: замок без пометки значит, что perception боевой, — стенд его не пересоздаёт.
cp "$WORK/tmp/hil.lock" "$WORK/hil.lock.keep"
sed -i 's/ reloc=ceiling / /' "$WORK/tmp/hil.lock"
: > "$WORK/docker.log"
run_hil "restart perception"; rc=$?
check "restart perception, замок без reloc=ceiling: отказ (rc=$rc), docker не вызывался" \
    '[ "$rc" -ne 0 ] && grep -q "сеанс без перелокализации" "$WORK/out.log" && [ ! -s "$WORK/docker.log" ]'
cp "$WORK/hil.lock.keep" "$WORK/tmp/hil.lock"
run_hil "restart perception"; rc=$?
L_RSTOP=$(line_of "stop --time 150 perception$" "$WORK/docker.log")
L_RUP=$(line_of "main.hil.yaml up -d --no-deps --pull never --force-recreate perception$" "$WORK/docker.log")
check "restart perception в сеансе с перелокализацией: выход 0 (rc=$rc), docker stop, потом up с оверлеем, узел включён" \
    '[ "$rc" -eq 0 ] && [ -n "$L_RSTOP" ] && [ -n "$L_RUP" ] && [ "$L_RSTOP" -lt "$L_RUP" ] && [ "$(cat "$WORK/state/perception.reloc")" = true ]'
# off возвращает боевой perception вместе с контуром, без оверлея.
: > "$WORK/docker.log"
run_hil off; rc=$?
L_BACK=$(line_of "main.images.yaml up -d --no-deps --pull never robot-state-publisher .* nav2 perception ros2-control lslidar$" "$WORK/docker.log")
check "off после перелокализации: выход 0 (rc=$rc), боевой perception возвращён с контуром и сверен" \
    '[ "$rc" -eq 0 ] && [ -n "$L_BACK" ] && [ ! -e "$WORK/state/perception.simt" ] && [ ! -e "$WORK/state/perception.reloc" ] && grep -q "Main   perception running USE_SIM_TIME=unset" "$WORK/out.log" && grep -q "HIL выключен, робот в боевом режиме" "$WORK/out.log"'
# Узел встал, а поправок не будет: rtabmap строит карту, раскладки от сима нет. Стенд включается, on об этом говорит.
reset_state
run_hil on "${RELOC_ON[@]}" FAKE_RELOC_LOGS="ceiling_relocalization: порог 15 см / 3°; $READY_MARK"; rc=$?
check "on с перелокализацией: mapping и нет раскладки — два предупреждения, стенд включён (rc=$rc)" \
    '[ "$rc" -eq 0 ] && grep -q "⚠️  раскладки меток узел ещё не получил" "$WORK/out.log" && grep -q "⚠️  rtabmap строит карту (mapping) и позу извне не принимает" "$WORK/out.log" && grep -q "HIL включён" "$WORK/out.log"'
# Замок в /tmp платы её перезагрузку не переживает, а контейнер стенда остаётся: off узнаёт его по USE_SIM_TIME.
rm -f "$WORK/tmp/hil.lock"
run_hil off; rc=$?
check "off без замка: perception стенда узнан по USE_SIM_TIME и возвращён (rc=$rc)" \
    '[ "$rc" -eq 0 ] && [ ! -e "$WORK/state/perception.simt" ] && [ ! -e "$WORK/state/perception.reloc" ] && grep -q "Main   perception running USE_SIM_TIME=unset" "$WORK/out.log"'
# Отказы — после замка: робот возвращается в бой, «HIL включён» не печатается.
reloc_returned() {
    [ ! -e "$WORK/tmp/hil.lock" ] && ! grep -q "HIL включён" "$WORK/out.log" && [ ! -e "$WORK/state/perception.simt" ] \
        && [ ! -e "$WORK/state/perception.reloc" ] && [ "$(cat "$WORK/state/perception")" = running ] \
        && [ "$(cat "$WORK/state/ros2-control")" = running ]
}
reset_state
run_hil on "${RELOC_ON[@]}" FAKE_RELOC_IGNORED=1; rc=$?
check "on с перелокализацией: узел в пересозданном perception выключен — отказ (rc=$rc), робот возвращён" \
    '[ "$rc" -ne 0 ] && grep -q "CEILING_RELOCALIZATION_ENABLED=.false., ждали .true." "$WORK/out.log" && reloc_returned'
reset_state
run_hil on "${RELOC_ON[@]}" HIL_CEILING_RELOC_READY_S=0 FAKE_RELOC_LOGS=; rc=$?
check "on с перелокализацией: строки узла в журнале нет — отказ (rc=$rc), робот возвращён" \
    '[ "$rc" -ne 0 ] && grep -q "за 0 с узел перелокализации не встал" "$WORK/out.log" && reloc_returned'
# ── 17. образ кандидата на стенде (#5896) ─────────────────────────────────
# Новый код сервиса проверяют на стенде, пока на роботе прежний набор: HIL_CANDIDATE_IMAGES="<сервис>=<образ>". Опаснее
# всего оставить кандидата в бою, поэтому off сверяет образ с записанным до on.
LIVE=ghcr.io/krikz/rob_box:perception-humble-dev-abc
CANDIDATE=ghcr.io/krikz/rob_box:perception-humble-dev-b5dbbb3
NAV2_CANDIDATE=ghcr.io/krikz/rob_box:nav2-humble-dev-b5dbbb3
CANDIDATE_ON=("${RELOC_ON[@]}" HIL_RTABMAP_MODE=localization "HIL_CANDIDATE_IMAGES=perception=$CANDIDATE")
MAIN_OVERLAY="$REPO_ROOT/docker/main/compose.hil.yaml"
image_of() { cat "$WORK/state/$1.cimage" 2>/dev/null; }
# Без настройки (сеанс ниже) стенд ходит теми же командами, что до неё: оверлей — файл репозитория, образы не названы.
reset_state
run_hil on "${RELOC_ON[@]}" HIL_RTABMAP_MODE=localization; rc=$?
check "on без HIL_CANDIDATE_IMAGES: оверлей Main — файл репозитория, в замке и снимке до on образов нет, docker pull не звался (rc=$rc)" \
    '[ "$rc" -eq 0 ] && cmp -s "$MAIN_OVERLAY" "$WORK/remote/main.hil.yaml" && ! grep -q " images=" "$WORK/tmp/hil.lock" && ! grep -q "^image:" "$WORK/remote/pre_on_state.txt" && ! grep -q "^docker pull" "$WORK/docker.log" && ! grep -q "кандидат" "$WORK/out.log"'
# Негодные значения — отказ до ssh: они уходят в команды на плате и в compose стенда.
for bad in "perception" "perception=" "perception=ghcr.io/krikz/rob_box:perception-humble-latest" \
           "perception=$CANDIDATE;reboot" "perception=$CANDIDATE\$(reboot)" \
           "voice-assistant=ghcr.io/krikz/rob_box:voice-assistant-humble-dev-b5dbbb3" \
           "ros2-control=ghcr.io/krikz/rob_box:ros2-control-humble-dev-b5dbbb3" \
           "nav2=$NAV2_CANDIDATE nav2=$NAV2_CANDIDATE"; do
    reset_state
    run_hil on "${RELOC_ON[@]}" "HIL_CANDIDATE_IMAGES=$bad"; rc=$?
    check "on отказывает при HIL_CANDIDATE_IMAGES='$bad' (rc=$rc), ssh не вызывался" \
        '[ "$rc" -ne 0 ] && grep -q "❌ HIL_CANDIDATE_IMAGES: " "$WORK/out.log" && [ ! -s "$WORK/ssh.log" ]'
done
reset_state
run_hil on "HIL_CANDIDATE_IMAGES=perception=$CANDIDATE"; rc=$?
check "on отказывает: кандидат perception без HIL_CEILING_RELOC=true — стенд контейнер не пересоздаёт (rc=$rc), ssh не вызывался" \
    '[ "$rc" -ne 0 ] && grep -q "сервис .perception. стенд не пересоздаёт" "$WORK/out.log" && [ ! -s "$WORK/ssh.log" ]'
# Сервис контура без секции в оверлее стенда: строке image: встать некуда, и на стенде работал бы боевой образ.
mkdir -p "$WORK/no_section/docker/main"
ln -s "$REPO_ROOT/scripts" "$WORK/no_section/scripts"
ln -s "$REPO_ROOT/docker/sim" "$REPO_ROOT/docker/sound" "$REPO_ROOT/docker/vision" "$WORK/no_section/docker/"
sed 's/^  nav2:$/  nav2-old:/' "$MAIN_OVERLAY" > "$WORK/no_section/docker/main/compose.hil.yaml"
reset_state
HIL="$WORK/no_section/scripts/hil/hil.sh" run_hil on "HIL_CANDIDATE_IMAGES=nav2=$NAV2_CANDIDATE"; rc=$?
check "on отказывает: у nav2 нет секции в compose.hil.yaml (rc=$rc), ssh не вызывался" \
    '[ "$rc" -ne 0 ] && grep -q "у сервиса .nav2. нет секции в docker/main/compose.hil.yaml" "$WORK/out.log" && [ ! -s "$WORK/ssh.log" ]'
# Отказы до замка: моторы не останавливались, образы на плате те же.
untouched() { ! grep -q "lock-take" "$WORK/ssh.log" && ! grep -q -E "^docker (stop|compose)" "$WORK/docker.log" && [ ! -e "$WORK/tmp/hil.lock" ]; }
for other in "$NAV2_CANDIDATE" 192.168.2.122:5000/krikz/rob_box:perception-humble-dev-b5dbbb3; do
    reset_state
    run_hil on "${RELOC_ON[@]}" "HIL_CANDIDATE_IMAGES=perception=$other"; rc=$?
    check "on отказывает до замка: $other на место perception — другое имя или реестр (rc=$rc), образ не скачивался" \
        '[ "$rc" -ne 0 ] && grep -q "perception работает из .$LIVE., а кандидат — $other: нужны тот же реестр и то же имя" "$WORK/out.log" && ! grep -q "^docker pull" "$WORK/docker.log" && untouched'
done
reset_state
run_hil on "${CANDIDATE_ON[@]}" FAKE_NO_IMAGE="$CANDIDATE" FAKE_PULL_FAILS=1; rc=$?
check "on отказывает до замка: образа кандидата нет ни на плате, ни в реестре (rc=$rc), ответ docker виден" \
    '[ "$rc" -ne 0 ] && grep -q "manifest unknown" "$WORK/out.log" && grep -q "образа $CANDIDATE нет на main, и он не скачался" "$WORK/out.log" && untouched'
reset_state
run_hil on "${CANDIDATE_ON[@]}" FAKE_CANDIDATE_NO_RELOC=1; rc=$?
check "on отказывает до замка: в образе кандидата узла перелокализации нет (rc=$rc)" \
    '[ "$rc" -ne 0 ] && grep -q "образ $CANDIDATE на main узла ceiling_relocalization не знает" "$WORK/out.log" && untouched'
# Успех. Боевой образ узла не знает (FAKE_NO_RELOC) — спрашивать надо кандидата. Кандидата на плате нет — он скачан.
reset_state
run_hil on "${CANDIDATE_ON[@]}" FAKE_NO_RELOC=1 FAKE_NO_IMAGE="$CANDIDATE"; rc=$?
check "on с кандидатом: выход 0, хотя боевой perception узла не знает (rc=$rc)" '[ "$rc" -eq 0 ]'
[ "$rc" -eq 0 ] || cat "$WORK/out.log"
L_PULL=$(line_of "main|.*docker pull -q '$CANDIDATE'" "$WORK/ssh.log")
L_LOCK_TAKE=$(line_of "lock-take" "$WORK/ssh.log")
check "on с кандидатом: образ скачан на Main Pi до замка" \
    'grep -qx "docker pull -q $CANDIDATE" "$WORK/docker.log" && [ -n "$L_PULL" ] && [ -n "$L_LOCK_TAKE" ] && [ "$L_PULL" -lt "$L_LOCK_TAKE" ]'
check "on с кандидатом: perception из кандидата, остальной контур — из боевых образов" \
    '[ "$(image_of perception)" = "$CANDIDATE" ] && [ "$(image_of nav2)" = ghcr.io/krikz/rob_box:nav2-humble-dev-abc ] && grep -q "кандидат: perception на стенде из $CANDIDATE" "$WORK/out.log"'
check "on с кандидатом: оверлей Main отличается от файла репозитория одной строкой image: у perception" \
    '[ "$(diff "$MAIN_OVERLAY" "$WORK/remote/main.hil.yaml" | grep -c "^[<>]")" -eq 1 ] && [ "$(grep -A 1 -x "  perception:" "$WORK/remote/main.hil.yaml" | tail -n 1)" = "    image: \"$CANDIDATE\"" ]'
check "on с кандидатом: закрепление и снимок до on помнят боевой образ, замок — кандидата" \
    'grep -A 1 -x "  perception:" "$WORK/remote/main.images.yaml" | grep -q "image: \"$LIVE\"" && grep -q "^image:perception $LIVE sha256:" "$WORK/remote/pre_on_state.txt" && grep -q " reloc=ceiling images=perception=$CANDIDATE maps=" "$WORK/tmp/hil.lock"'
# restart идёт без окружения on: образ — из замка, иначе посреди сеанса вернулся бы боевой.
echo неизвестно > "$WORK/state/perception.cimage"
run_hil "restart perception"; rc=$?
check "restart perception без HIL_CANDIDATE_IMAGES: образ кандидата взят из замка (rc=$rc)" \
    '[ "$rc" -eq 0 ] && [ "$(image_of perception)" = "$CANDIDATE" ]'
# off — с той же настройкой в окружении, как после export: боевой образ, сверка, оверлей на плате снова без кандидата.
run_hil off "HIL_CANDIDATE_IMAGES=perception=$CANDIDATE"; rc=$?
check "off после кандидата: выход 0 (rc=$rc), perception из боевого образа и сверен, оверлей на плате — файл репозитория" \
    '[ "$rc" -eq 0 ] && [ "$(image_of perception)" = "$LIVE" ] && grep -q "✅ Main: perception снова из образа, что был до on: $LIVE" "$WORK/out.log" && cmp -s "$MAIN_OVERLAY" "$WORK/remote/main.hil.yaml" && [ ! -e "$WORK/tmp/hil.lock" ] && grep -q "HIL выключен, робот в боевом режиме" "$WORK/out.log"'
# Под той же ссылкой уже другая сборка (тег в реестре переехал): ссылка сошлась, ID — нет.
reset_state
run_hil on "${CANDIDATE_ON[@]}" >/dev/null
run_hil off FAKE_IMAGE_ID_SALT=переехал; rc=$?
check "off после кандидата: ссылка та же, ID образа другой — отказ (rc=$rc), замок стоит, названа команда возврата" \
    '[ "$rc" -ne 0 ] && grep -q "❌ Main: perception после off из образа $LIVE sha256:" "$WORK/out.log" && grep -q "deployed_env.sh exec docker compose up -d --pull never --no-deps perception" "$WORK/out.log" && [ -e "$WORK/tmp/hil.lock" ] && ! grep -q "HIL выключен, робот в боевом режиме" "$WORK/out.log"'
# Замок сняли руками, но снимок до on цел: закрепление своего on off не узнаёт и закрепляет то, что стоит, — кандидата.
reset_state
run_hil on "${CANDIDATE_ON[@]}" >/dev/null
rm -f "$WORK/tmp/hil.lock"
run_hil off; rc=$?
check "off без замка: perception остался бы на кандидате — отказ по снимку до on (rc=$rc)" \
    '[ "$rc" -ne 0 ] && grep -q "❌ Main: perception после off из образа $CANDIDATE sha256:" "$WORK/out.log" && ! grep -q "HIL выключен, робот в боевом режиме" "$WORK/out.log"'
# Образ кандидата не лёг (его перебил ещё один -f) — отказ, робот возвращён: иначе прогон проверял бы боевой образ.
reset_state
run_hil on "${CANDIDATE_ON[@]}" FAKE_CANDIDATE_IGNORED=1; rc=$?
check "on с кандидатом: perception поднялся из боевого образа — отказ (rc=$rc), робот возвращён" \
    '[ "$rc" -ne 0 ] && grep -q "кандидат: perception на стенде из образа .$LIVE sha256:[0-9]*., ждали $CANDIDATE" "$WORK/out.log" && reloc_returned'
# Кандидаты сразу для всего контура: у каждого сервиса контура строка image: в оверлее встаёт на своё место.
CONTOUR=(robot-state-publisher twist-mux proximity-guard followpath-watchdog rtabmap imu-filter nav2 perception)
ALL_CANDIDATES=""
for service in "${CONTOUR[@]}"; do ALL_CANDIDATES+=" $service=ghcr.io/krikz/rob_box:$service-humble-dev-b5dbbb3"; done
images_are() {  # images_are <сборка>: все сервисы контура — из неё
    local service
    for service in "${CONTOUR[@]}"; do
        [ "$(image_of "$service")" = "ghcr.io/krikz/rob_box:$service-humble-dev-$1" ] || return 1
    done
}
overlay_images() {  # сервисы оверлея на плате, у которых сразу под именем стоит образ их кандидата
    local service
    for service in "${CONTOUR[@]}"; do
        [ "$(grep -A 1 -x "  $service:" "$WORK/remote/main.hil.yaml" | tail -n 1)" = "    image: \"ghcr.io/krikz/rob_box:$service-humble-dev-b5dbbb3\"" ] || return 1
    done
    [ "$(grep -c "^    image: " "$WORK/remote/main.hil.yaml")" -eq "${#CONTOUR[@]}" ]
}
reset_state
run_hil on "${RELOC_ON[@]}" "HIL_CANDIDATE_IMAGES=$ALL_CANDIDATES"; rc=$?
check "on с кандидатами всего контура: каждый сервис из своего кандидата (rc=$rc)" \
    '[ "$rc" -eq 0 ] && images_are b5dbbb3 && overlay_images'
run_hil off; rc=$?
check "off после кандидатов всего контура: все вернулись на боевые образы и сверены (rc=$rc)" \
    '[ "$rc" -eq 0 ] && images_are abc && [ "$(grep -c "снова из образа, что был до on" "$WORK/out.log")" -eq "${#CONTOUR[@]}" ]'
}

case "$TEST_HIL_PART" in
    all) part_1; part_2; part_3; part_4 ;;
    1) part_1 ;;
    2) part_2 ;;
    3) part_3 ;;
    4) part_4 ;;
esac

echo
if [ "$TEST_HIL_PART" = all ]; then
    echo "итог: $pass PASS, $failures FAIL"
else
    echo "итог доли $TEST_HIL_PART: $pass PASS, $failures FAIL"
fi
[ "$failures" -eq 0 ]
