#!/usr/bin/env bash
# HIL: стек настоящего робота на данных Gazebo с песочницы (эпик #4371, шаг 1 — навигация).
# План и порядок запуска: docs/research/2026-11-04-hil-robot-on-gazebo-data.md §8.
#
#   scripts/hil/hil.sh status   что сейчас: замок, контейнеры, sim time, /controller_manager
#   scripts/hil/hil.sh on       включить HIL (робот на кирпичах!)
#   scripts/hil/hil.sh off      вернуть робота как было (docker compose up -d)
#   scripts/hil/hil.sh restart <сервис>...  пересоздать сервисы контура в работающем HIL (рестарт стека, #4468)
#
# on:
#   1. проверки: ssh до четырёх машин, настройки, пути карт и реестра (не боевые), образ сима;
#      линк песочницы — интерфейс HIL_SANDBOX_IFACE есть и с несущей, адрес HIL_SANDBOX_IP на нём (#5270);
#      read-only проба e2e_mode робота (e2e_probe) до любых записей на Pi — продолжает ТОЛЬКО
#      по достоверному false: рекреация voice-assistant сбросила бы e2e_mode марафона (#4686);
#   2. замок HIL_LOCK (/tmp/hil.lock) на Main Pi — деплой его видит и не идёт;
#   2b. проба линка (#5270): роутер песочницы поднят, сим-образ видит /robot_state_publisher робота.
#      Не видит — пробный роутер гасится, замок снимается, робот не тронут (моторы и контур работают);
#   3. Main: docker stop ros2-control lslidar — моторы (CAN → VESC) получают команды
#      только от ros2-control; Vision: docker stop oak-d ceiling-camera vision-hailo vision-face —
#      узлам зрения без камер делать нечего, а под sim time они пишут TF_OLD_DATA по 215
#      предупреждений в секунду, 64 МБ журналов за 10 минут (#5412);
#   3b. Sound: снапшот боевого `SELECT * FROM maps` (только чтение) в HIL_MAPS_SNAPSHOT;
#      voice-assistant пересоздаётся с docker/sound/compose.hil.yaml — реестр карт и точек
#      (maps/waypoints) в отдельном файле HIL_WAYPOINT_DB, остальная память боевая (#4392);
#   4. Main: robot-state-publisher, twist-mux, proximity-guard, followpath-watchdog, rtabmap, imu-filter, nav2 пересоздаются
#      с USE_SIM_TIME=true и картой HIL_MAPS_DIR (docker/main/compose.hil.yaml, --no-deps);
#   5. песочница: zenoh-router + gazebo из docker/sim/compose.hil.yaml под ID робота.
#      В контейнере gazebo сторож (docker/sim/hil_run.sh): при живом /controller_manager
#      робота Gazebo не стартует, второй контроллер позже — Gazebo гасится;
#   6. ждём: в графе ровно один /controller_manager, контейнер ros2-control не работает —
#      значит, единственный контроллер — Gazebo; у /diff_drive_controller/cmd_vel (команды
#      контроллера, TwistStamped) ровно один подписчик и у /diff_drive_controller/cmd_vel_unstamped
#      (выход twist_mux) ровно один — штамповщик twist_stamper (§5.1). Иначе сим гасится, робот
#      остаётся без моторов;
#   7. контроллеры сима joint_state_broadcaster и diff_drive_controller — active (#5295): выключенные
#      включаются; не включились за HIL_CONTROLLERS_TRIES проб — отказ, робот возвращается в бой;
#   8. при HIL_SIM_VISION=true (#5801) — зрение на кадре камеры сима: на Vision Pi поднимается декодер
#      (JPEG камеры сима → сырой кадр), после его первого кадра — vision-hailo и vision-face с оверлеем
#      docker/vision/compose.hil.yaml (галерея лиц стенда HIL_FACE_STORE; глубина сима - при HIL_SIM_DEPTH=true).
#      Боевая галерея лиц сверяется: отпечаток до on и перед возвратом узлов в off;
#   9. при HIL_SIM_CEILING_CAMERA=true (#5877) — потолочная камера сима: до замка проверяется, что образ сима
#      и чекаут песочницы её знают; в конце on ceiling-camera на Vision Pi пересоздаётся с оверлеем
#      docker/vision/compose.hil-ceiling.yaml (без usb_cam: кормушка и детектор меток на кадре сима, JPEG кадра
#      для консоли — republish, #5887) и
#      ждёт первую выдачу детектора /ceiling_camera/apriltag/detections; JPEG для шлема без издателя —
#      предупреждение, не отказ. off возвращает боевую ceiling-camera вместе с остальными узлами Vision;
#  10. при HIL_VOICE_E2E=true (#6053 п.2) — голос стенда на e2e-базах: /speaker_id_node e2e_mode=true (БД дикторов
#      /data/speakers.e2e.db, стирается при включении), последователи /mcp_server и /dialog_node подтвердили
#      e2e_mode_applied. Не подтвердилось за HIL_VOICE_E2E_READY_S — отказ и возврат в бой: «познакомься» по
#      боевой базе переименовал бы профиль живого человека (#4054). Замок помечается voice=e2e.
#  11. при HIL_CEILING_RELOC=true (#5896, нужен HIL_SIM_CEILING_CAMERA=true) — перелокализация по меткам потолка: до
#      замка проверяется, что образ perception на Main Pi узел знает; после потолочной камеры perception пересоздаётся
#      с узлом и картой HIL_MAPS_DIR, on ждёт строку узла о подписках. Замок помечается reloc=ceiling — по пометке off
#      возвращает боевой perception, а restart разрешает его пересоздать.
#  12. при HIL_CANDIDATE_IMAGES="<сервис>=<образ>" (#5896) — сервис контура Main на стенде из другого образа, пока на
#      роботе прежний набор: до замка образ сверяется с боевым (реестр, имя) и скачивается на Main Pi, в compose
#      стенда у сервиса появляется image:. Замок помечается images= — restart берёт образ оттуда. off возвращает
#      прежний образ и сверяет его с записанным до on (ссылка и ID): не совпал — отказ, замок стоит.
# off: сим гасится первым, затем на Main — Created-контейнеры MAIN_SIM_TIME (в т.ч. с
#   hash-префиксом вроде abe6c83d1f0a_imu-filter) docker rm, иначе следующий recreate
#   Conflict; дальше Vision и Sound `docker compose up -d --no-deps` тех же сервисов с
#   теми же образами; образы Main и Sound закрепляет on, по боевым контейнерам, — off берёт
#   этот файл, а не образы HIL-контейнеров (#5325); замок снимается; после замка роутер zenoh
#   платы, занявший HIL_ROUTER_RESTART_MIB и больше, перезапускается (#5242) — отказ тут off не роняет;
#   восстановление пересоздаёт voice-assistant — активный e2e_mode сбросится: громкое
#   предупреждение в логе, сам off не блокируем (restore возвращает моторы, #4686); режим e2e своего
#   on (voice=e2e в замке, #6053) off снимает сам до пересоздания — это не чужой прогон;
#   последним — сверка боевого `SELECT * FROM maps` со снапшотом on: изменился — выход 3.
#   Состояние «до»: сразу после замка on пишет «имя status:health» каждого затрагиваемого
#   сервиса в HIL_PRE_STATE (Main Pi). health — healthy|unhealthy|starting|none|absent
#   (none = у контейнера нет HEALTHCHECK). off сверяет с ним: сервис был нерабочим до on
#   и таким остался — предупреждение, не провал. Сервис с HEALTHCHECK вернулся не по
#   running, а по свежему Health.Status этого запуска (#5170): до on был healthy, а за
#   окно старта (HIL_OFF_READY_S, до 3 минут) не вышел в healthy — провал, замок не
#   снимается, «робот в боевом режиме» не печатается. Старый PRE_STATE без поля health
#   (файл прошлой версии) — готовность до HIL неизвестна: не PASS.
#   Сверка реестра идёт всегда; замок снимается, если не провалился ни один бывший рабочий
#   и ни один бывший healthy сервис.
#
# Настройки — scripts/hil/hil.conf (переопределяются переменными окружения или HIL_CONF).
# Пароли не используются: ssh -o BatchMode=yes, нужен ключ в authorized_keys.
set -euo pipefail
export MSYS_NO_PATHCONV=1

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "$HERE/../.." && pwd)"
if [ -n "${HIL_CONF:-}" ]; then
    # shellcheck source=/dev/null
    . "$HIL_CONF"
fi
# shellcheck source=scripts/hil/hil.conf
. "$HERE/hil.conf"

HIL_SSH="${HIL_SSH:-ssh}"
SSH_OPTS=(-o BatchMode=yes -o ConnectTimeout=10 -o ServerAliveInterval=5 -o ServerAliveCountMax=3)
# Вход на песочницу ждём дольше: 19.12.2026 09:37Z песочница под нагрузкой 54–78 и с полной подкачкой отдавала
# баннер sshd дольше минуты, off упал на «нет ssh до песочницы» и оставил робота в HIL на 23 мин. У ssh побеждает
# первое значение опции, поэтому ConnectTimeout песочницы стоит перед SSH_OPTS (rsh, rput).
: "${HIL_SANDBOX_CONNECT_S:=90}"
# Окно старта после off, с: свежий healthcheck этого запуска, не запись прошлой жизни (#5170).
# 3 минуты — слово товарища Шифу (бриф #5170): нормальный подъём nav2. Дольше не ждём.
: "${HIL_OFF_READY_S:=180}"
# Пауза между пробами Health.Status. Короче interval healthcheck nav2 (15 с) смысла нет,
# но 5 с ловит healthy раньше, если проба уже легла в Health.Log.
: "${HIL_OFF_READY_POLL_S:=5}"

# Локальный python для вердиктов кода (checks/world_check.py, checks/off_ready.py). Имя на веру не
# берём: под Windows «python3» в PATH — заглушка магазина, она ничего не исполняет, и off тогда не
# дождался бы готовности ни одного сервиса и оставил бы замок (#5270). Берём первого, кто исполняет код.
hil_pick_python() {
    local candidate
    for candidate in "${HIL_PY:-}" python3 python; do
        [ -n "$candidate" ] || continue
        if "$candidate" -c 'import sys; sys.exit(0)' >/dev/null 2>&1; then
            printf '%s' "$candidate"
            return 0
        fi
    done
    return 1
}
# Путь для локального python: в Git Bash с MSYS_NO_PATHCONV=1 «/d/...» и «/tmp/...» Windows-python не откроет.
pypath() { if command -v cygpath >/dev/null 2>&1; then cygpath -m "$1"; else printf '%s' "$1"; fi; }

MAIN_STOP=(ros2-control lslidar)
VISION_STOP=(oak-d ceiling-camera vision-hailo vision-face)
# Зрение на кадре камеры сима (HIL_SIM_VISION, #5801): узлы, которые после остановки поднимаются снова с
# оверлеем docker/vision/compose.hil.yaml, и декодер — сервис этого оверлея, в боевом compose его нет.
VISION_SIM=(vision-hailo vision-face)
VISION_DECODER=hil-camera-decoder
MAIN_SIM_TIME=(robot-state-publisher twist-mux proximity-guard followpath-watchdog rtabmap imu-filter nav2)
# Перелокализация по меткам потолка (HIL_CEILING_RELOC, #5896): её узел живёт в контейнере perception. В контур HIL
# контейнер входит только на такой сеанс (reloc_join), сеанс узнаётся по пометке в замке (reloc_session).
MAIN_RELOC=perception
RELOC_LOCK_MARK="reloc=ceiling"
RELOC_NODE=/ws/install/rob_box_perception/lib/rob_box_perception/ceiling_relocalization
RELOC_LAUNCH=/ws/install/rob_box_perception/share/rob_box_perception/launch/internal_dialogue_docker.launch.py
# Строки журнала узла (src/rob_box_perception/rob_box_perception/ceiling_relocalization_node.py): подписки готовы;
# раскладка меток пришла.
RELOC_READY_MARK="жду раскладку"
RELOC_LAYOUT_MARK="раскладка меток:"
SIM_SERVICES=(zenoh-router gazebo)
# Сервис и контейнер Sound Pi с mcp_server — владельцем реестра карт и точек (WaypointStore).
SOUND_SWITCH=(voice-assistant)

log() { printf '[hil %s] %s\n' "$(date -u +%H:%M:%SZ)" "$*"; }
# die после взятого замка сам возвращает робота в бой (#5138): подсказка «hil.sh off»
# строкой не гасит USE_SIM_TIME и не поднимает моторы. До замка — только печать.
# HIL_ABORTING не даёт die внутри cmd_off зайти в возврат второй раз.
die() {
    printf '❌ %s\n' "$*" >&2
    if [ "${HIL_LOCK_HELD:-}" = 1 ] && [ "${HIL_ABORTING:-}" != 1 ]; then
        HIL_ABORTING=1
        hil_abort_restore || true
    fi
    exit 1
}
# Вернуть робота штатным off и не оставить контейнер, который compose down не снял.
# Created-но-не-запущенный gazebo (compose завис на Creating) down не удаляет —
# cmd_off тогда отказывает «робота не возвращаю» и бросает робота в полу-HIL.
hil_abort_restore() {
    log "гейт отказал: возвращаю робота в бой (штатный off)"
    sim_down
    local name
    for name in "$HIL_SIM_PREFIX-gazebo" "$HIL_SIM_PREFIX-zenoh-router"; do
        rsh "$HIL_SANDBOX_HOST" "docker rm -f $(q "$name")" >/dev/null 2>&1 || true
    done
    cmd_off
}

# Опции ssh узла перед общими: песочнице — долгий вход (HIL_SANDBOX_CONNECT_S), остальным — ничего.
host_ssh_opts() {  # host_ssh_opts <host>: печатает опции по одной в строке
    [ "$1" = "$HIL_SANDBOX_HOST" ] || return 0
    printf '%s\n' -o "ConnectTimeout=$HIL_SANDBOX_CONNECT_S"
}
rsh() {  # rsh <host> <команда>
    local host="$1"; shift
    local host_opts=()
    mapfile -t host_opts < <(host_ssh_opts "$host")
    "$HIL_SSH" ${host_opts[@]+"${host_opts[@]}"} "${SSH_OPTS[@]}" "$host" "$*" </dev/null
}
rput() {  # rput <host> <локальный файл> <удалённый путь>
    local host_opts=()
    mapfile -t host_opts < <(host_ssh_opts "$1")
    "$HIL_SSH" ${host_opts[@]+"${host_opts[@]}"} "${SSH_OPTS[@]}" "$1" "mkdir -p $(q "$(dirname "$3")") && cat > $(q "$3")" <"$2"
}
# Кавычки для удалённой оболочки: 'значение' (одинарная кавычка внутри — '\'').
q() {
    local s="$1" sq="'\\''"
    printf "'%s'" "${s//"'"/$sq}"
}
# Есть ли в тексте строка или подстрока — подстановкой bash, без конвейера (#5387). Конвейер
# «printf текста в grep -q» под pipefail отвечает «нет» про строку, которая есть: grep выходит на
# первом совпадении, printf не успевает дописать текст длиннее буфера конвейера (64 КиБ), получает
# SIGPIPE, и конвейер возвращает 141.
has_line() {  # has_line <текст> <строка целиком>
    case $'\n'"$1"$'\n' in *$'\n'"$2"$'\n'*) return 0 ;; esac
    return 1
}
has_text() {  # has_text <текст> <подстрока>
    case "$1" in *"$2"*) return 0 ;; esac
    return 1
}

REMOTE_PI="$HIL_REMOTE_DIR/remote_pi.sh"
ROUTER_RESTART="$HIL_REMOTE_DIR/restart_bloated_router.sh"
# Vision Pi, зрение на кадре камеры сима (#5801): оверлей compose, декодер и отпечаток боевой галереи лиц до on.
VISION_HIL_OVERLAY="$HIL_REMOTE_DIR/vision.hil.yaml"
VISION_DECODER_SCRIPT="$HIL_REMOTE_DIR/camera_decoder.py"
VISION_FACES_BEFORE="$HIL_REMOTE_DIR/vision.faces.before"
# Потолочная камера на кадре сима (#5877): оверлей compose, контейнер и тема выдачи детектора меток.
VISION_CEILING_OVERLAY="$HIL_REMOTE_DIR/vision.hil-ceiling.yaml"
VISION_CEILING=ceiling-camera
VISION_CEILING_DETECTIONS=/ceiling_camera/apriltag/detections
# JPEG кадра потолка для консоли площадки и шлема (#5887): на роботе тему отдаёт usb_cam, на стенде — republish оверлея.
VISION_CEILING_JPEG=/ceiling_camera/image_raw/compressed
# Строка журнала декодера о первом отданном кадре (scripts/hil/vision/camera_decoder.py: FIRST_FRAME_MARK).
VISION_FIRST_FRAME_MARK="первый кадр"
rpi() {  # rpi <host> <подкоманда> <аргументы>...
    local host="$1"; shift
    local args=() a
    for a in "$@"; do args+=("$(q "$a")"); done
    rsh "$host" "bash $REMOTE_PI ${args[*]}"
}

# voice_param_bool <узел> <параметр>: read-only чтение булева параметра узла голоса внутри ${SOUND_SWITCH[0]}.
# stdout — «true|false» только по подтверждённому ответу узла; rc≠0 — пробы не было
# (нет контейнера/ros/узла, пустой или битый вывод). Ничего на Pi не пишет и от Pi ничего
# не требует (в отличие от remote_pi.sh). Узел и параметр — имена из этого файла, не ввод.
voice_param_bool() {
    # Команда ROS идёт через /ros_scripts/ros_tool.sh (#5242): режим client и без своих /parameter_events —
    # узел пробы не оставляет памяти в узлах Sound Pi.
    # Одинарные кавычки в q('...') намеренны: этот скрипт раскрывается удалённым
    # bash -c на Sound Pi, локального раскрытия $( ) и $out здесь быть не должно.
    # shellcheck disable=SC2016
    rsh "$HIL_SOUND_HOST" "docker exec $(q "${SOUND_SWITCH[0]}") /ros_scripts/ros_tool.sh bash -c $(q "source /opt/ros/$HIL_ROS_DISTRO/setup.bash; source /ws/install/setup.bash; out=\$(ros2 param get $1 $2 --no-daemon 2>/dev/null | grep -aoE \"Boolean value is: (True|False)\" | tail -1); "'[ -n "$out" ] || exit 9; case "$out" in *True*) printf true ;; *) printf false ;; esac')"
}

# e2e_probe: read-only проба e2e_mode владельца /speaker_id_node. Зовётся до push_helpers, чтобы отказ не
# оставил следов на Pi (#4686).
e2e_probe() {
    voice_param_bool /speaker_id_node e2e_mode
}

# e2e_guard: on/off пересоздают ${SOUND_SWITCH[@]} (docker compose up -d), а рекреация
# контейнера поднимает speaker_id_node с e2e_mode=false по умолчанию — марафон/e2e-прогон
# теряет режим посреди актов (#4686). Fail-closed: продолжать можно только по достоверному
# false; true, пустой/битый вывод и ненулевой probe — отказ/предупреждение.
e2e_guard() {  # $1 = abort|warn
    local st rc=0
    st=$(e2e_probe 2>/dev/null) || rc=$?
    if [ "$rc" -ne 0 ] || [ "$st" != false ]; then
        if [ "$1" = abort ]; then
            die "на Sound Pi не подтверждён выключенный e2e-режим (${SOUND_SWITCH[0]}: probe rc=$rc, ответ='${st:-пусто}'): пересоздание контейнера сбросит e2e_mode и сломает e2e-прогон; дождись его конца или сними режим вручную (issue #4686)"
        fi
        log "⚠️ e2e-режим ${SOUND_SWITCH[0]} не подтверждён выключенным (probe rc=$rc, ответ='${st:-пусто}'): restore всё равно сбросит e2e_mode (#4686) — чужой e2e-прогон придётся повторить"
    fi
}

# ── Sound Pi: голос стенда на e2e-базах (#6053 п.2) ───────────────────────
# Сценарий «познакомься» (§6.4 docs/research/2026-11-04-hil-robot-on-gazebo-data.md): за людей сима отвечает живой
# человек своим голосом. На боевой /data/speakers.db его профиль переименовывался бы на каждом знакомстве (#4054).
# Отдельный файл БД дикторов узел умеет только режимом e2e (#2750, #3904): владелец /speaker_id_node e2e_mode
# переключает БД дикторов на e2e_db_path и стирает её на переходе false→true, последователи берут режим из
# /e2e/mode — /mcp_server уводит факты memory_save в e2e-БД инструментов, /dialog_node сбрасывает память
# собеседников e2e. Режим живёт в памяти узлов: пересоздание voice-assistant (off) возвращает боевые базы, а
# перезапуск узла посреди HIL — тоже, поэтому status показывает режим каждый раз. Таймер снятия не взводится.
VOICE_E2E_FOLLOWERS=(/mcp_server /dialog_node)

voice_e2e_set() {  # voice_e2e_set true|false — запись владельцу; успех судит обратное чтение, не выход ros2cli
    rsh "$HIL_SOUND_HOST" "docker exec $(q "${SOUND_SWITCH[0]}") /ros_scripts/ros_tool.sh bash -c $(q "source /opt/ros/$HIL_ROS_DISTRO/setup.bash; source /ws/install/setup.bash; ros2 param set /speaker_id_node e2e_mode $1 --no-daemon")" >/dev/null 2>&1 || true
}

# on, последним шагом перед «HIL включён»: узлы голоса пересозданы на шаге 3b и к этому моменту обычно уже встали.
voice_e2e_on() {
    local deadline st="" node applied
    deadline=$(( $(date +%s) + HIL_VOICE_E2E_READY_S ))
    log "Sound: голос стенда → режим e2e (/speaker_id_node и последователи ${VOICE_E2E_FOLLOWERS[*]}), жду узлы до ${HIL_VOICE_E2E_READY_S} с"
    until st=$(voice_param_bool /speaker_id_node e2e_mode 2>/dev/null); do
        [ "$(date +%s)" -lt "$deadline" ] \
            || die "Sound: /speaker_id_node не ответил за ${HIL_VOICE_E2E_READY_S} с — голос стенда остался бы на боевой /data/speakers.db (#4054); hil.sh off"
        sleep "$HIL_VOICE_E2E_POLL_S"
    done
    # Пересозданный контейнер стартует с e2e_mode=false. true здесь — режим уже взял кто-то другой: включение не
    # стёрло бы e2e-базы, и сеанс унаследовал бы чужих «знакомых».
    [ "$st" = false ] \
        || die "Sound: у пересозданного ${SOUND_SWITCH[0]} e2e_mode='$st', ждали false — e2e-базы не стёрлись бы; hil.sh off"
    voice_e2e_set true
    st=$(voice_param_bool /speaker_id_node e2e_mode 2>/dev/null) || st=""
    [ "$st" = true ] \
        || die "Sound: /speaker_id_node не включил e2e_mode (ответ='${st:-пусто}') — «познакомься» писал бы в боевую /data/speakers.db; hil.sh off"
    # Последователям — своё окно не короче 30 с: режим приходит им из /e2e/mode (переиздание раз в 2 с).
    [ "$deadline" -ge $(( $(date +%s) + 30 )) ] || deadline=$(( $(date +%s) + 30 ))
    for node in "${VOICE_E2E_FOLLOWERS[@]}"; do
        until applied=$(voice_param_bool "$node" e2e_mode_applied 2>/dev/null) && [ "$applied" = true ]; do
            [ "$(date +%s)" -lt "$deadline" ] \
                || die "Sound: $node не применил режим e2e (e2e_mode_applied='${applied:-нет ответа}') — его записи шли бы в боевые базы; hil.sh off"
            sleep "$HIL_VOICE_E2E_POLL_S"
        done
    done
    log "✅ Sound: голос стенда на e2e-базах: /speaker_id_node e2e_mode=true, ${VOICE_E2E_FOLLOWERS[*]} e2e_mode_applied=true — боевые /data/speakers.db и /data/voice_memory.db стенд не пишет"
}

# off, до проверки e2e_guard: режим своего on (voice=e2e в замке) снимаем сами — пересоздание и так вернуло бы
# боевые базы, но без «чужой e2e-прогон» в логе. Не снялся — только предупреждение: restore возвращает моторы.
voice_e2e_off_own() {  # voice_e2e_off_own <строка замка>
    case " $1 " in
        *" voice=e2e "*) ;;
        *) return 0 ;;
    esac
    local st
    st=$(voice_param_bool /speaker_id_node e2e_mode 2>/dev/null) || st=""
    [ "$st" = true ] || return 0
    log "Sound: голос стенда — снимаю режим e2e своего on (voice=e2e в замке)"
    voice_e2e_set false
    st=$(voice_param_bool /speaker_id_node e2e_mode 2>/dev/null) || st=""
    [ "$st" = false ] \
        || log "⚠️ Sound: /speaker_id_node не выключил e2e_mode (ответ='${st:-пусто}') — пересоздание ${SOUND_SWITCH[0]} всё равно вернёт боевые базы"
}

# ── Состояние сервисов «до on» (решение «сломан до on → предупреждение» принимает код) ──

# Снимок «имя status:health» для всех сервисов, которые HIL останавливает или пересоздаёт.
# health читает код (off_ready.py --readiness) из docker inspect, не shell: у контейнера
# без HEALTHCHECK слово none, и off судит его по running, как раньше.
# Сервис с образом кандидата (#5896) — ещё и образ, из которого он работал: «image:<сервис> <ссылка> <ID>», по этим
# строкам off_check_images сверяет возврат.
pre_state_snapshot() {
    local line n st host ready
    for n in "${MAIN_SIM_TIME[@]}"; do
        [ -n "$(candidate_image "$n")" ] || continue
        line=$(main_image_of "$n") || return 1
        printf 'image:%s %s\n' "$n" "$line"
    done
    for host in "$HIL_MAIN_HOST" "$HIL_VISION_HOST" "$HIL_SOUND_HOST"; do
        case "$host" in
            "$HIL_MAIN_HOST") rpi "$host" state "${MAIN_STOP[@]}" "${MAIN_SIM_TIME[@]}" ;;
            "$HIL_VISION_HOST") rpi "$host" state "${VISION_STOP[@]}" ;;
            *) rpi "$host" state "${SOUND_SWITCH[@]}" ;;
        esac | while read -r line; do
            [ -n "$line" ] || continue
            read -r n st _ <<<"$line"
            ready=$(svc_ready_word "$host" "$n")
            printf '%s %s:%s\n' "$n" "$st" "$ready"
        done
    done
}

# PRE_STATE (текст «имя status:health») → поле сервиса до on.
# Нет записи — running:- (старое поведение: ждём работающим; готовность неизвестна).
pre_field_of() {
    local name="$1" field
    field=$(printf '%s\n' "${PRE_STATE:-}" | awk -v n="$name" '$1 == n { print $2; exit }')
    printf '%s' "${field:-running:-}"
}

# Статус контейнера до on (первое поле). Старый файл без «:» — вся строка и есть статус.
pre_status_of() {
    local field before
    field=$(pre_field_of "$1")
    before="${field%%:*}"
    printf '%s' "${before:-running}"
}

# Готовность до on. «-» и отсутствие поля — неизвестна (старый PRE_STATE).
pre_ready_of() {
    local field
    field=$(pre_field_of "$1")
    case "$field" in
        *:*) printf '%s' "${field#*:}" ;;
        *) printf '%s' "-" ;;
    esac
}

# svc_verdict <имя> <статус после off> [готовность после off].
# ok — running и (healthy|none); warn — не работает, но и до on не работал и не был healthy, или был running:unhealthy
# до on и остался running/unhealthy;
# fail — иначе, в том числе running+unhealthy. Готовность не передана — none (старые вызовы).
svc_verdict() {
    local name="$1" after="$2" ready="${3:-none}" before prior
    if [ "$after" = running ] && { [ "$ready" = healthy ] || [ "$ready" = none ]; }; then
        echo ok
        return 0
    fi
    if [ "$ready" = starting ]; then echo wait; return 0; fi
    before=$(pre_status_of "$name")
    prior=$(pre_ready_of "$name")
    if [ "$after" != running ] && [ "$before" != running ] && [ "$prior" != healthy ]; then
        echo warn
    elif [ "$after" = running ] && [ "$ready" = unhealthy ] && [ "$before" = running ] && [ "$prior" = unhealthy ]; then
        # Нерабочий и до on, таким и остался (испытание Lyrical 20.12.2026) — off его не ухудшил.
        echo warn
    else
        echo fail
    fi
}

# ── Проверки настроек (до любого действия) ────────────────────────────────

is_ipv4() { [[ "$1" =~ ^([0-9]{1,3}\.){3}[0-9]{1,3}$ ]]; }

# Путь карты HIL не должен совпадать с боевыми данными: ./maps Main Pi, /maps, /data.
check_hil_paths() {
    local p="$HIL_MAPS_DIR"
    case "$p" in
        /*) ;;
        *) die "HIL_MAPS_DIR='$p' — нужен абсолютный путь на Main Pi" ;;
    esac
    case "/$p/" in
        */../* | */./*) die "HIL_MAPS_DIR='$p' — без . и .. в пути" ;;
    esac
    p="${p%/}"
    case "$p" in
        "" | /maps | /maps/* | /data | /data/*)
            die "HIL_MAPS_DIR='$HIL_MAPS_DIR' — боевой путь (/maps, /data), HIL туда не пишет" ;;
        "${HIL_MAIN_DIR%/}/maps" | "${HIL_MAIN_DIR%/}/maps/"*)
            die "HIL_MAPS_DIR='$HIL_MAPS_DIR' — это боевой ./maps Main Pi (карта мастерской)" ;;
    esac
    case "$HIL_RTABMAP_MODE" in
        mapping | localization) ;;
        *) die "HIL_RTABMAP_MODE='$HIL_RTABMAP_MODE' — mapping или localization" ;;
    esac
    case "$HIL_GUARD_SOUND" in
        on | off) ;;
        *) die "HIL_GUARD_SOUND='$HIL_GUARD_SOUND' — on или off" ;;
    esac
    # Параметр узла дробный: на число без точки сторож падает при старте, и следить за сиротами некому.
    [[ "$HIL_ORPHAN_TIMEOUT_S" =~ ^[1-9][0-9]{0,3}\.[0-9]{1,2}$ ]] \
        || die "HIL_ORPHAN_TIMEOUT_S='$HIL_ORPHAN_TIMEOUT_S' — секунды от 1.0, обязательно с точкой: 1.5, 600.0"
    # Имя образа уходит в команду compose на песочнице: только символы имени образа и тега.
    [[ "$HIL_ROUTER_IMAGE" =~ ^[A-Za-z0-9][A-Za-z0-9._/:@-]*$ ]] \
        || die "HIL_ROUTER_IMAGE='$HIL_ROUTER_IMAGE' — нужно имя образа роутера песочницы (имя:тег)"
    check_hil_camera
    check_hil_stage
    check_hil_vision
    check_hil_ceiling
    check_hil_reloc
    check_hil_registry
    check_hil_voice
}

# Камера сима (шаг 2b плана HIL): значения уходят в команду compose на песочнице и в URDF сенсора — только
# true/false и целые числа в разумных пределах. Пределы: кадр не больше боевого 1280×720, частота не выше 30,
# добавочный наклон камеры к проставке (#5790) — от 0 до 30°: он уходит в URDF и сима, и робота.
check_hil_camera() {
    case "$HIL_SIM_CAMERA" in
        true | false) ;;
        *) die "HIL_SIM_CAMERA='$HIL_SIM_CAMERA' — true или false" ;;
    esac
    local name value low high
    for name in HIL_SIM_CAMERA_HZ:1:30 HIL_SIM_CAMERA_WIDTH:160:1280 HIL_SIM_CAMERA_HEIGHT:90:720 HIL_SIM_CAMERA_QUALITY:1:100 HIL_CAMERA_TILT_UP_DEG:0:30; do
        high="${name##*:}"
        name="${name%:*}"
        low="${name##*:}"
        name="${name%:*}"
        value="${!name}"
        if ! [[ "$value" =~ ^[0-9]{1,4}$ ]] || [ "$value" -lt "$low" ] || [ "$value" -gt "$high" ]; then
            die "$name='$value' — нужно целое от $low до $high"
        fi
    done
}

# Съёмка (#5773): каталог кадров уходит в команду compose на песочнице и в том контейнера gazebo — только
# абсолютный путь из букв, цифр, точки, дефиса, подчёркивания и /, без . и .. ; размеры кадра и частота — целые.
check_hil_stage() {
    case "$HIL_SIM_STAGE" in
        true | false) ;;
        *) die "HIL_SIM_STAGE='$HIL_SIM_STAGE' — true или false" ;;
    esac
    [ "$HIL_SIM_STAGE" = true ] || return 0
    [[ "$HIL_SIM_STAGE_DIR" =~ ^/[A-Za-z0-9._/-]+$ ]] \
        || die "HIL_SIM_STAGE_DIR='$HIL_SIM_STAGE_DIR' — нужен абсолютный путь на песочнице (буквы, цифры, . _ - /)"
    case "/$HIL_SIM_STAGE_DIR/" in
        */../* | */./*) die "HIL_SIM_STAGE_DIR='$HIL_SIM_STAGE_DIR' — без . и .. в пути" ;;
    esac
    local name value low high
    for name in HIL_SIM_STAGE_HZ:1:30 HIL_SIM_STAGE_WIDTH:160:1920 HIL_SIM_STAGE_HEIGHT:90:1080; do
        high="${name##*:}"
        name="${name%:*}"
        low="${name##*:}"
        name="${name%:*}"
        value="${!name}"
        if ! [[ "$value" =~ ^[0-9]{1,4}$ ]] || [ "$value" -lt "$low" ] || [ "$value" -gt "$high" ]; then
            die "$name='$value' — нужно целое от $low до $high"
        fi
    done
}

# Зрение на кадре камеры сима (#5801): без камеры сима узлам зрения нечего читать; галерея лиц стенда — путь
# внутри vision-face, только /data/<имя> и не боевая /data/faces (и не каталог внутри неё). Значения уходят в
# команду compose на Vision Pi.
check_hil_vision() {
    case "$HIL_SIM_VISION" in
        true | false) ;;
        *) die "HIL_SIM_VISION='$HIL_SIM_VISION' — true или false" ;;
    esac
    case "$HIL_SIM_DEPTH" in
        true | false) ;;
        *) die "HIL_SIM_DEPTH='$HIL_SIM_DEPTH' — true или false" ;;
    esac
    [ "$HIL_SIM_DEPTH" = false ] || [ "$HIL_SIM_VISION" = true ] \
        || die "HIL_SIM_DEPTH=true без HIL_SIM_VISION=true — глубину сима читать некому: включи зрение"
    [ "$HIL_SIM_VISION" = true ] || return 0
    [ "$HIL_SIM_CAMERA" = true ] \
        || die "HIL_SIM_VISION=true без HIL_SIM_CAMERA=true — узлам зрения нечего читать: включи камеру сима"
    if ! [[ "$HIL_SIM_VISION_HZ" =~ ^[0-9]{1,2}$ ]] || [ "$HIL_SIM_VISION_HZ" -lt 1 ] || [ "$HIL_SIM_VISION_HZ" -gt 30 ]; then
        die "HIL_SIM_VISION_HZ='$HIL_SIM_VISION_HZ' — нужно целое от 1 до 30"
    fi
    [[ "$HIL_FACE_STORE" =~ ^/data/[A-Za-z0-9._-]+$ ]] \
        || die "HIL_FACE_STORE='$HIL_FACE_STORE' — нужен путь /data/<имя> внутри vision-face (буквы, цифры, . _ -)"
    case "$HIL_FACE_STORE" in
        /data/faces | /data/. | /data/..)
            die "HIL_FACE_STORE='$HIL_FACE_STORE' — это боевая галерея лиц (или не каталог галереи); стенд туда не пишет" ;;
    esac
    local name
    for name in HIL_VISION_FRAME_S HIL_VISION_READY_S; do
        [[ "${!name}" =~ ^[0-9]{1,4}$ ]] || die "$name='${!name}' — нужно целое число секунд"
    done
}

# Потолочная камера сима (#5877): значения уходят в команду compose на песочнице и в URDF сенсора — только true/false
# и целая частота. Выше 15 кадров в секунду не нужно: детектор меток берёт не чаще 5, а сырой кадр идёт по проводу.
check_hil_ceiling() {
    case "$HIL_SIM_CEILING_CAMERA" in
        true | false) ;;
        *) die "HIL_SIM_CEILING_CAMERA='$HIL_SIM_CEILING_CAMERA' — true или false" ;;
    esac
    if ! [[ "$HIL_SIM_CEILING_CAMERA_HZ" =~ ^[0-9]{1,2}$ ]] || [ "$HIL_SIM_CEILING_CAMERA_HZ" -lt 1 ] || [ "$HIL_SIM_CEILING_CAMERA_HZ" -gt 15 ]; then
        die "HIL_SIM_CEILING_CAMERA_HZ='$HIL_SIM_CEILING_CAMERA_HZ' — нужно целое от 1 до 15"
    fi
    [ "$HIL_SIM_CEILING_CAMERA" = true ] || return 0
    [[ "$HIL_VISION_FRAME_S" =~ ^[0-9]{1,4}$ ]] || die "HIL_VISION_FRAME_S='$HIL_VISION_FRAME_S' — нужно целое число секунд"
    [[ "$HIL_VISION_READY_S" =~ ^[0-9]{1,4}$ ]] || die "HIL_VISION_READY_S='$HIL_VISION_READY_S' — нужно целое число секунд"
}

# Перелокализация по меткам потолка (#5896): метки узлу даёт детектор на кадре сима, раскладку — сим с потолочной
# камерой. Без неё узел молча не сделал бы ни одной поправки.
check_hil_reloc() {
    case "$HIL_CEILING_RELOC" in
        true | false) ;;
        *) die "HIL_CEILING_RELOC='$HIL_CEILING_RELOC' — true или false" ;;
    esac
    [ "$HIL_CEILING_RELOC" = true ] || return 0
    [ "$HIL_SIM_CEILING_CAMERA" = true ] \
        || die "HIL_CEILING_RELOC=true без HIL_SIM_CEILING_CAMERA=true — узлу нечего читать: включи потолочную камеру сима"
    [[ "$HIL_CEILING_RELOC_READY_S" =~ ^[0-9]{1,4}$ ]] \
        || die "HIL_CEILING_RELOC_READY_S='$HIL_CEILING_RELOC_READY_S' — нужно целое число секунд"
}

# Образ кандидата (#5896): пары «сервис=образ». Значения уходят в команды docker на Main Pi и в compose стенда — только
# буквы, цифры и . _ - / : ; сервис — из тех, что стенд пересоздаёт в этом сеансе, и назван один раз.
check_hil_candidates() {
    local pairs pair service seen=" " allowed="${MAIN_SIM_TIME[*]}"
    read -r -a pairs <<<"${HIL_CANDIDATE_IMAGES//[$'\t\r\n']/ }"
    HIL_CANDIDATE_IMAGES="${pairs[*]-}"
    if [ "$HIL_CEILING_RELOC" = true ]; then
        allowed+=" $MAIN_RELOC"
    fi
    for pair in ${pairs[@]+"${pairs[@]}"}; do
        [[ "$pair" =~ ^[a-z0-9-]+=[A-Za-z0-9][A-Za-z0-9._/:-]*-dev-[0-9a-f]{7,40}$ ]] \
            || die "HIL_CANDIDATE_IMAGES: '$pair' — нужно <сервис>=<образ сборки …-dev-<sha>>"
        service="${pair%%=*}"
        case " $allowed " in
            *" $service "*) ;;
            *) die "HIL_CANDIDATE_IMAGES: сервис '$service' стенд не пересоздаёт (можно: $allowed; $MAIN_RELOC — только с HIL_CEILING_RELOC=true)" ;;
        esac
        case "$seen" in
            *" $service "*) die "HIL_CANDIDATE_IMAGES: сервис '$service' назван дважды" ;;
        esac
        # Строку image: main_hil_overlay ставит под именем сервиса в оверлее; нет секции — сервис остался бы боевым.
        grep -qxF "    image: \"${pair#*=}\"" <<<"$(main_hil_overlay)" \
            || die "HIL_CANDIDATE_IMAGES: у сервиса '$service' нет секции в docker/main/compose.hil.yaml — образ подставить некуда"
        seen+="$service "
    done
}
candidate_image() {  # candidate_image <сервис>: образ кандидата или пусто
    local pairs pair
    read -r -a pairs <<<"$HIL_CANDIDATE_IMAGES"
    for pair in ${pairs[@]+"${pairs[@]}"}; do
        if [ "${pair%%=*}" = "$1" ]; then
            printf '%s' "${pair#*=}"
        fi
    done
}

# Реестр карт и точек HIL — файл внутри voice-assistant только под /data/hil/ (не боевой
# /data/voice_memory.db и не соседние БД памяти), имя *.db, без . и .. (#4392).
check_hil_registry() {
    local p="$HIL_WAYPOINT_DB"
    case "/$p/" in
        */../* | */./*) die "HIL_WAYPOINT_DB='$p' — без . и .. в пути" ;;
    esac
    case "$p" in
        /data/hil/?*.db) ;;
        *) die "HIL_WAYPOINT_DB='$p' — нужен файл *.db под /data/hil/ (внутри voice-assistant), не боевая БД" ;;
    esac
    [ "$p" != "$HIL_PROD_TOOLS_DB" ] || die "HIL_WAYPOINT_DB совпадает с боевой БД инструментов"
    case "$HIL_PROD_TOOLS_DB" in
        /*) ;;
        *) die "HIL_PROD_TOOLS_DB='$HIL_PROD_TOOLS_DB' — нужен абсолютный путь внутри voice-assistant" ;;
    esac
    case "$HIL_MAPS_SNAPSHOT" in
        /*) ;;
        *) die "HIL_MAPS_SNAPSHOT='$HIL_MAPS_SNAPSHOT' — нужен абсолютный путь на Sound Pi" ;;
    esac
}

# Голос стенда на e2e-базах (#6053 п.2): флаг и окна ожидания — только true/false и целые секунды.
check_hil_voice() {
    case "$HIL_VOICE_E2E" in
        true | false) ;;
        *) die "HIL_VOICE_E2E='$HIL_VOICE_E2E' — true или false" ;;
    esac
    if ! [[ "$HIL_VOICE_E2E_READY_S" =~ ^[0-9]{1,4}$ ]] || [ "$HIL_VOICE_E2E_READY_S" -lt 1 ]; then
        die "HIL_VOICE_E2E_READY_S='$HIL_VOICE_E2E_READY_S' — нужно целое число секунд от 1"
    fi
    [[ "$HIL_VOICE_E2E_POLL_S" =~ ^[0-9]{1,3}$ ]] || die "HIL_VOICE_E2E_POLL_S='$HIL_VOICE_E2E_POLL_S' — нужно целое число секунд"
}

check_net() {
    is_ipv4 "$HIL_SANDBOX_IP" || die "HIL_SANDBOX_IP='$HIL_SANDBOX_IP' — нужен IPv4"
    local ip
    for ip in $HIL_ROBOT_ROUTERS; do
        is_ipv4 "$ip" || die "HIL_ROBOT_ROUTERS: '$ip' — нужен IPv4"
    done
    [ -n "$HIL_ROBOT_ROUTERS" ] || die "HIL_ROBOT_ROUTERS пуст"
    [[ "$HIL_SANDBOX_IFACE" =~ ^[A-Za-z0-9._-]*$ ]] || die "HIL_SANDBOX_IFACE='$HIL_SANDBOX_IFACE'"
}

# tcp/10.1.1.10:7447#iface=enp2s0,tcp/10.1.1.11:7447#iface=enp2s0,...
zenoh_connect() {
    local out="" ip ep
    for ip in $HIL_ROBOT_ROUTERS; do
        ep="tcp/$ip:7447"
        [ -n "$HIL_SANDBOX_IFACE" ] && ep="$ep#iface=$HIL_SANDBOX_IFACE"
        out="${out:+$out,}$ep"
    done
    printf '%s' "$out"
}

resolve_robot_id() {
    if [ -z "$HIL_ROBOT_ID" ]; then
        HIL_ROBOT_ID=$(rsh "$HIL_MAIN_HOST" "sed -n 's/^ROBOT_ID=//p' $(q "$HIL_MAIN_DIR/.env") | tail -n 1" | tr -d '\r"')
    fi
    [[ "$HIL_ROBOT_ID" =~ ^[A-Za-z0-9_-]+$ ]] || die "ROBOT_ID робота не определён ('$HIL_ROBOT_ID'): задай HIL_ROBOT_ID"
    [ "$HIL_ROBOT_ID" != sim ] || die "HIL_ROBOT_ID=sim — это ID изолированного сима, а не робота"
}

# Оверлей стенда для Main Pi: docker/main/compose.hil.yaml, у сервисов с образом кандидата (#5896) — ещё строка image:.
# Отдельным -f образ не передать: run_checks.sh, run_m1_repeat.sh, run_scene.sh и run_turn.sh пересоздают сервисы
# своей командой с main.images.yaml и main.hil.yaml, и посреди прогона сервис вернулся бы на боевой образ.
main_hil_overlay() {
    HIL_CANDIDATE_IMAGES="$HIL_CANDIDATE_IMAGES" awk '
        BEGIN {
            count = split(ENVIRON["HIL_CANDIDATE_IMAGES"], pairs, " ")
            for (i = 1; i <= count; i++) {
                at = index(pairs[i], "=")
                image[substr(pairs[i], 1, at - 1)] = substr(pairs[i], at + 1)
            }
        }
        { print }
        /^  [a-z0-9-]+:[ \t\r]*$/ {
            service = $1
            sub(/:.*/, "", service)
            if (service in image) printf "    image: \"%s\"\n", image[service]
        }
    ' "$REPO_ROOT/docker/main/compose.hil.yaml"
}

push_helpers() {
    local host
    for host in "$HIL_MAIN_HOST" "$HIL_VISION_HOST" "$HIL_SOUND_HOST"; do
        rput "$host" "$HERE/remote_pi.sh" "$REMOTE_PI"
        rput "$host" "$REPO_ROOT/scripts/maintenance/restart_bloated_router.sh" "$ROUTER_RESTART"
    done
    if [ -n "$HIL_CANDIDATE_IMAGES" ]; then
        main_hil_overlay | rput "$HIL_MAIN_HOST" /dev/stdin "$HIL_REMOTE_DIR/main.hil.yaml"
    else
        rput "$HIL_MAIN_HOST" "$REPO_ROOT/docker/main/compose.hil.yaml" "$HIL_REMOTE_DIR/main.hil.yaml"
    fi
    rput "$HIL_SOUND_HOST" "$REPO_ROOT/docker/sound/compose.hil.yaml" "$HIL_REMOTE_DIR/sound.hil.yaml"
    rput "$HIL_VISION_HOST" "$REPO_ROOT/docker/vision/compose.hil.yaml" "$VISION_HIL_OVERLAY"
    rput "$HIL_VISION_HOST" "$HERE/vision/camera_decoder.py" "$VISION_DECODER_SCRIPT"
    rput "$HIL_VISION_HOST" "$REPO_ROOT/docker/vision/compose.hil-ceiling.yaml" "$VISION_CEILING_OVERLAY"
}

# ── Sound Pi: реестр карт и точек (#4392) ─────────────────────────────────

# Снапшот боевого maps: сначала во временный файл, потом mv — оборванный ssh не оставит полснапшота.
sound_snapshot_maps() {
    rsh "$HIL_SOUND_HOST" "mkdir -p $(q "$(dirname "$HIL_MAPS_SNAPSHOT")") && bash $REMOTE_PI maps-dump $(q "${SOUND_SWITCH[0]}") $(q "$HIL_PROD_TOOLS_DB") > $(q "$HIL_MAPS_SNAPSHOT.part") && mv -f $(q "$HIL_MAPS_SNAPSHOT.part") $(q "$HIL_MAPS_SNAPSHOT")"
}

# off, последний шаг: боевой maps сейчас против снапшота on. 0 — совпало, 3 — изменился, 1 — не сверить.
sound_verify_maps() {
    local now before
    if ! rsh "$HIL_SOUND_HOST" "test -f $(q "$HIL_MAPS_SNAPSHOT")"; then
        log "⚠️  боевой реестр карт: снапшота $HIL_SOUND_HOST:$HIL_MAPS_SNAPSHOT нет (on не доходил до Sound?) — сверять не с чем"
        return 1
    fi
    before=$(rsh "$HIL_SOUND_HOST" "cat $(q "$HIL_MAPS_SNAPSHOT")") || { log "⚠️  снапшот не прочитан"; return 1; }
    now=$(rpi "$HIL_SOUND_HOST" maps-dump "${SOUND_SWITCH[0]}" "$HIL_PROD_TOOLS_DB") \
        || { log "⚠️  боевой реестр карт не прочитан ($HIL_PROD_TOOLS_DB) — сверка не сделана"; return 1; }
    log "боевой реестр карт до on ($(grep -c . <<<"$before") строк):"
    printf '%s\n' "$before" | sed 's/^/    до    /'
    log "боевой реестр карт после off ($(grep -c . <<<"$now") строк):"
    printf '%s\n' "$now" | sed 's/^/    после /'
    if [ "$before" = "$now" ]; then
        log "✅ боевой реестр карт (SELECT * FROM maps) за HIL не изменился"
        rsh "$HIL_SOUND_HOST" "rm -f -- $(q "$HIL_MAPS_SNAPSHOT")" || true
        return 0
    fi
    log "❌ боевой реестр карт за HIL ИЗМЕНИЛСЯ (diff до → после):"
    diff <(printf '%s\n' "$before") <(printf '%s\n' "$now") | sed 's/^/    /' || true
    log "снапшот оставлен для разбора: $HIL_SOUND_HOST:$HIL_MAPS_SNAPSHOT"
    return 3
}

# ── Vision Pi: зрение на кадре камеры сима (#5801) ────────────────────────

# Отпечаток боевой галереи лиц (имена, размеры и время файлов; содержимое не читается) — в файл на Vision Pi.
# Снимается, когда узлы зрения уже остановлены: до этого боевой vision-face дописывает галерею сам.
vision_snapshot_faces() {
    rsh "$HIL_VISION_HOST" "bash $REMOTE_PI tree-print $(q "$HIL_VISION_DIR/data/faces") > $(q "$VISION_FACES_BEFORE.part") && mv -f $(q "$VISION_FACES_BEFORE.part") $(q "$VISION_FACES_BEFORE")"
}

# off, до возврата узлов зрения: боевая галерея сейчас против отпечатка on.
# 0 — совпало; 3 — изменилась; 1 — не сверить; 2 — отпечатка нет: сеанс без зрения, сверять нечего.
vision_verify_faces() {
    local now before
    rsh "$HIL_VISION_HOST" "test -f $(q "$VISION_FACES_BEFORE")" || return 2
    before=$(rsh "$HIL_VISION_HOST" "cat $(q "$VISION_FACES_BEFORE")") \
        || { log "⚠️  отпечаток боевой галереи лиц не прочитан"; return 1; }
    now=$(rpi "$HIL_VISION_HOST" tree-print "$HIL_VISION_DIR/data/faces") \
        || { log "⚠️  боевая галерея лиц не прочитана ($HIL_VISION_DIR/data/faces) — сверка не сделана"; return 1; }
    if [ "$before" = "$now" ]; then
        log "✅ боевая галерея лиц за HIL не изменилась ($now)"
        rsh "$HIL_VISION_HOST" "rm -f -- $(q "$VISION_FACES_BEFORE")" || true
        return 0
    fi
    log "❌ боевая галерея лиц за HIL ИЗМЕНИЛАСЬ: до on — $before; сейчас — $now"
    log "отпечаток оставлен для разбора: $HIL_VISION_HOST:$VISION_FACES_BEFORE"
    return 3
}

# docker compose на Vision Pi с оверлеем зрения. Образ декодера — закреплённый образ узлов зрения: pin подменяет
# образы только сервисов боевого compose, декодеру его передаёт переменная.
vision_compose() {  # vision_compose <args compose>...
    rsh "$HIL_VISION_HOST" "cd $(q "$HIL_VISION_DIR") && HIL_VISION_IMAGE=$(q "$VISION_IMAGE") HIL_FACE_STORE=$(q "$HIL_FACE_STORE") HIL_DECODER_SCRIPT=$(q "$VISION_DECODER_SCRIPT") HIL_SIM_VISION_HZ=$(q "$HIL_SIM_VISION_HZ") HIL_SIM_DEPTH=$(q "$HIL_SIM_DEPTH") docker compose -f docker-compose.yaml -f $(q "$HIL_REMOTE_DIR/vision.images.yaml") -f $(q "$VISION_HIL_OVERLAY") $*"
}

# on, последний шаг перед «HIL включён»: камера сима уже идёт. Декодер → его первый кадр → узлы зрения →
# их готовность. Порядок обязателен: узел зрения ждёт первый кадр 10 с и без него выходит.
vision_sim_up() {
    local deadline name word logs store pending
    VISION_IMAGE=$(rsh "$HIL_VISION_HOST" "docker inspect -f '{{.Config.Image}}' $(q "${VISION_SIM[0]}")" 2>/dev/null | grep . | head -n 1) || VISION_IMAGE=""
    [ -n "$VISION_IMAGE" ] || die "Vision: образ ${VISION_SIM[0]} не прочитан — декодер поднять не из чего; hil.sh off"
    log "Vision: зрение на кадре камеры сима — $VISION_DECODER ($VISION_IMAGE), $HIL_SIM_VISION_HZ сырых кадров в секунду"
    vision_compose up -d --no-deps --pull never "$VISION_DECODER" \
        || die "Vision: $VISION_DECODER не поднялся; hil.sh off"
    deadline=$(( $(date +%s) + HIL_VISION_FRAME_S ))
    while :; do
        logs=$(rsh "$HIL_VISION_HOST" "docker logs $(q "$VISION_DECODER") 2>&1" || true)
        if has_text "$logs" "$VISION_FIRST_FRAME_MARK"; then
            log "✅ декодер отдал кадр: $(printf '%s\n' "$logs" | grep -a -F -m 1 "$VISION_FIRST_FRAME_MARK" | sed 's/^.*\('"$VISION_FIRST_FRAME_MARK"'\)/\1/')"
            break
        fi
        if [ "$(date +%s)" -ge "$deadline" ]; then
            printf '%s\n' "$logs" | tail -n 15 | sed 's/^/    /' >&2
            die "Vision: за $HIL_VISION_FRAME_S с декодер не отдал ни одного кадра — камера сима не идёт или JPEG не доходит до Vision Pi; журнал декодера выше"
        fi
        sleep 3
    done
    log "Vision: поднимаю ${VISION_SIM[*]} — глубина сима: $HIL_SIM_DEPTH, галерея лиц стенда $HIL_FACE_STORE"
    vision_compose up -d --no-deps --pull never "${VISION_SIM[@]}" \
        || die "Vision: ${VISION_SIM[*]} с оверлеем зрения не поднялись; hil.sh off"
    store=$(rpi "$HIL_VISION_HOST" env vision-face FACE_STORE_ROOT)
    [ "$store" = "$HIL_FACE_STORE" ] \
        || die "Vision: у vision-face FACE_STORE_ROOT='$store', ждали '$HIL_FACE_STORE' — галерея боевая; hil.sh off"
    log "жду готовность ${VISION_SIM[*]} (healthcheck), до $HIL_VISION_READY_S с"
    deadline=$(( $(date +%s) + HIL_VISION_READY_S ))
    while :; do
        pending=""
        for name in "${VISION_SIM[@]}"; do
            word=$(svc_ready_word "$HIL_VISION_HOST" "$name")
            case "$word" in
                healthy | none) ;;
                starting) pending+=" $name" ;;
                *) die "Vision: $name после старта на кадре сима — $word; журнал: docker logs $name на $HIL_VISION_HOST" ;;
            esac
        done
        [ -n "$pending" ] || break
        [ "$(date +%s)" -lt "$deadline" ] \
            || die "Vision: за $HIL_VISION_READY_S с не готовы:$pending"
        sleep 5
    done
    case "$(rpi "$HIL_VISION_HOST" state "${VISION_SIM[@]}")" in
        *" exited "* | *" absent "* | *" restarting "* | *" created "*)
            die "Vision: ${VISION_SIM[*]} не работают после старта на кадре сима; hil.sh off" ;;
    esac
    log "✅ зрение работает на кадре камеры сима: ${VISION_SIM[*]} готовы, галерея лиц стенда $HIL_FACE_STORE"
}

# on, последний шаг перед «HIL включён» (#5877): камера сима уже идёт. ceiling-camera пересоздаётся с оверлеем
# потолочной камеры (без usb_cam: кормушка и детектор меток на кадре сима), её готовность — healthcheck оверлея, её
# работа — первая выдача детектора: детектор отдаёт её на каждый кадр, с метками или без, значит кадр сима дошёл.
vision_ceiling_up() {
    local deadline word marker out tags
    log "Vision: потолочная камера на кадре сима — $VISION_CEILING с оверлеем (без usb_cam), $HIL_SIM_CEILING_CAMERA_HZ кадров в секунду"
    rsh "$HIL_VISION_HOST" "cd $(q "$HIL_VISION_DIR") && docker compose -f docker-compose.yaml -f $(q "$HIL_REMOTE_DIR/vision.images.yaml") -f $(q "$VISION_CEILING_OVERLAY") up -d --no-deps --pull never $VISION_CEILING" \
        || die "Vision: $VISION_CEILING с оверлеем потолочной камеры не поднялась; hil.sh off"
    marker=$(rpi "$HIL_VISION_HOST" env "$VISION_CEILING" HIL_CEILING_SOURCE)
    [ "$marker" = sim ] \
        || die "Vision: у $VISION_CEILING HIL_CEILING_SOURCE='$marker', ждали 'sim' — поднялась боевая камера; hil.sh off"
    deadline=$(( $(date +%s) + HIL_VISION_READY_S ))
    while :; do
        word=$(svc_ready_word "$HIL_VISION_HOST" "$VISION_CEILING")
        case "$word" in
            healthy | none) break ;;
            starting) ;;
            *) die "Vision: $VISION_CEILING на кадре сима — $word; журнал: docker logs $VISION_CEILING на $HIL_VISION_HOST" ;;
        esac
        [ "$(date +%s)" -lt "$deadline" ] \
            || die "Vision: за $HIL_VISION_READY_S с $VISION_CEILING не готова (кормушка и детектор меток)"
        sleep 5
    done
    log "жду первую выдачу детектора меток потолка ($VISION_CEILING_DETECTIONS), до $HIL_VISION_FRAME_S с"
    if ! out=$(rsh "$HIL_VISION_HOST" "docker exec $(q "$VISION_CEILING") /ros_scripts/ros_tool.sh -t $(q "$HIL_VISION_FRAME_S") bash -c $(q "source /opt/ros/$HIL_ROS_DISTRO/setup.bash && ros2 topic echo --once $VISION_CEILING_DETECTIONS")"); then
        rsh "$HIL_VISION_HOST" "docker logs --tail 15 $(q "$VISION_CEILING") 2>&1" | sed 's/^/    /' >&2 || true
        die "Vision: за $HIL_VISION_FRAME_S с детектор меток потолка ничего не выдал — кадр потолочной камеры сима не дошёл до Vision Pi; журнал $VISION_CEILING выше"
    fi
    tags=$(printf '%s\n' "$out" | grep -c -E '^[[:space:]-]*family:' || true)
    log "✅ потолочная камера работает на кадре сима: детектор выдал кадр, меток в нём $tags"
    # JPEG для консоли и шлема (#5887): без издателя панель потолка в шлеме пустая, но детектор меток работает —
    # предупреждение, не отказ.
    if out=$(rsh "$HIL_VISION_HOST" "docker exec $(q "$VISION_CEILING") /ros_scripts/ros_tool.sh -t 20 bash -c $(q "source /opt/ros/$HIL_ROS_DISTRO/setup.bash && ros2 topic info $VISION_CEILING_JPEG")") \
        && grep -q -E '^Publisher count: [1-9]' <<<"$out"; then
        log "✅ JPEG потолка для консоли и шлема: $VISION_CEILING_JPEG объявлена"
    else
        log "⚠️  JPEG потолка $VISION_CEILING_JPEG без издателя — в шлеме панель потолка будет пустой (детектор меток работает); журнал: docker logs $VISION_CEILING на $HIL_VISION_HOST"
    fi
}

# ── Песочница ─────────────────────────────────────────────────────────────

sim_env() {
    printf 'HIL_ROBOT_ID=%s HIL_SANDBOX_IP=%s HIL_ZENOH_CONNECT=%s HIL_ROUTER_IMAGE=%s SIM_IMAGE=%s SIM_PREFIX=%s SIM_WORLD=%s SIM_DRI_CARD=%s SIM_DRI_RENDER=%s' \
        "$(q "$HIL_ROBOT_ID")" "$(q "$HIL_SANDBOX_IP")" "$(q "$(zenoh_connect)")" "$(q "$HIL_ROUTER_IMAGE")" "$(q "$HIL_SIM_IMAGE")" \
        "$(q "$HIL_SIM_PREFIX")" "$(q "$HIL_SIM_WORLD")" "$(q "$HIL_SIM_DRI_CARD")" "$(q "$HIL_SIM_DRI_RENDER")"
    # Камера сима для мостика шлема: SIM_CAMERA читает и URDF сенсора (окружение контейнера), и команда launch.
    printf ' SIM_CAMERA=%s SIM_CAMERA_HZ=%s SIM_CAMERA_WIDTH=%s SIM_CAMERA_HEIGHT=%s SIM_CAMERA_STREAM_HZ=%s SIM_CAMERA_STREAM_QUALITY=%s' \
        "$(q "$HIL_SIM_CAMERA")" "$(q "$HIL_SIM_CAMERA_HZ")" "$(q "$HIL_SIM_CAMERA_WIDTH")" "$(q "$HIL_SIM_CAMERA_HEIGHT")" \
        "$(q "$HIL_SIM_CAMERA_HZ")" "$(q "$HIL_SIM_CAMERA_QUALITY")"
    # Глубина к кадру камеры (#7302): сенсор в URDF сима, частота - как у сырых кадров узлам зрения.
    printf ' SIM_DEPTH=%s SIM_DEPTH_HZ=%s' "$(q "$HIL_SIM_DEPTH")" "$(q "$HIL_SIM_VISION_HZ")"
    # Наклон камеры (#5790): URDF сима поворачивает camera_link; тот же угол main_sim_up отдаёт URDF робота.
    printf ' SIM_CAMERA_TILT_UP_DEG=%s' "$(q "$HIL_CAMERA_TILT_UP_DEG")"
    # Потолочная камера (#5877): SIM_CEILING_CAMERA читают и URDF сенсора, и команда launch (мост кадра).
    printf ' SIM_CEILING_CAMERA=%s SIM_CEILING_CAMERA_HZ=%s' "$(q "$HIL_SIM_CEILING_CAMERA")" "$(q "$HIL_SIM_CEILING_CAMERA_HZ")"
    # Съёмка (#5773): каталог кадров и размеры камеры за роботом — для docker/sim/compose.stage.yaml.
    if [ "$HIL_SIM_STAGE" = true ]; then
        printf ' SIM_STAGE_DIR=%s SIM_CHASE_CAMERA_HZ=%s SIM_CHASE_CAMERA_WIDTH=%s SIM_CHASE_CAMERA_HEIGHT=%s' \
            "$(q "$HIL_SIM_STAGE_DIR")" "$(q "$HIL_SIM_STAGE_HZ")" "$(q "$HIL_SIM_STAGE_WIDTH")" "$(q "$HIL_SIM_STAGE_HEIGHT")"
    fi
}
# Файлы compose песочницы: при съёмке третьим идёт оверлей с камерой за роботом и томом под кадры (#5773).
sim_compose_files() {
    printf '%s' '-f docker/sim/compose.yaml -f docker/sim/compose.hil.yaml'
    if [ "$HIL_SIM_STAGE" = true ]; then
        printf '%s' ' -f docker/sim/compose.stage.yaml'
    fi
}
sim_compose() {  # sim_compose <args compose>...
    rsh "$HIL_SANDBOX_HOST" "cd $(q "$HIL_SANDBOX_REPO") && $(sim_env) docker compose -p $(q "$HIL_SIM_PROJECT") $(sim_compose_files) $*"
}
sim_gazebo_state() {
    rsh "$HIL_SANDBOX_HOST" "docker inspect -f '{{.State.Status}} {{.State.ExitCode}}' $(q "$HIL_SIM_PREFIX-gazebo") 2>/dev/null | grep . || echo 'absent -'"
}
# Топики сима, по которым гейт судит мир (#5138). Голого /odom в симе нет:
# его публикует rtabmap icp_odometry на роботе, в HIL-симе этого нет.
# Модель/плагин подняты = мост Gazebo дал /sim/ground_truth/odom или идёт /clock.
# Контроллер поднят = есть /diff_drive_controller/odom.
SIM_TRUTH_ODOM="/sim/ground_truth/odom"
SIM_DRIVE_ODOM="/diff_drive_controller/odom"
# Сырьё гейта контроллера (#5138): снимается ДО гашения сима, пока контейнер ещё есть.
# Строка inspect + хвост логов + три топика сима. Пустой ответ поля — «?», не выдумка.
sim_gate_evidence() {
    local gz="$HIL_SIM_PREFIX-gazebo" line topics
    line=$(rsh "$HIL_SANDBOX_HOST" "docker inspect -f 'Status={{.State.Status}} RestartCount={{.RestartCount}} StartedAt={{.State.StartedAt}} ExitCode={{.State.ExitCode}}' $(q "$gz")" 2>/dev/null | grep . || true)
    printf 'сырьё gazebo inspect: %s\n' "${line:-inspect не ответил}" >&2
    printf 'сырьё gazebo logs (tail 30):\n' >&2
    rsh "$HIL_SANDBOX_HOST" "docker logs --tail 30 $(q "$gz")" >&2 2>&1 || printf 'docker logs не ответил\n' >&2
    topics=$(sim_exec_bounded "$gz" "$SIM_TOOL ros2 topic list 2>/dev/null" || true)
    if [ -z "$topics" ]; then
        printf 'сырьё sim: ros2 topic list пуст или не ответил (/clock нет, %s нет, %s нет, топиков 0); /odom здесь не проверяем: его в симе нет\n' \
            "$SIM_TRUTH_ODOM" "$SIM_DRIVE_ODOM" >&2
        return 0
    fi
    local n clock=нет truth=нет drive=нет
    n=$(printf '%s\n' "$topics" | grep -c .)
    if has_line "$topics" /clock; then clock=есть; fi
    if has_line "$topics" "$SIM_TRUTH_ODOM"; then truth=есть; fi
    if has_line "$topics" "$SIM_DRIVE_ODOM"; then drive=есть; fi
    printf 'сырьё sim: /clock %s, %s %s, %s %s, топиков %s; /odom здесь не проверяем: его в симе нет\n' \
        "$clock" "$SIM_TRUTH_ODOM" "$truth" "$SIM_DRIVE_ODOM" "$drive" "$n" >&2
}
# Причина таймаута гейта — из сырья, не общая фраза. Код печатает одну строку.
# (а) контейнер перезапускался или вышел с кодом;
# (б) жив, но нет ни /sim/ground_truth/odom, ни /clock — модель/плагин не поднялись;
# (в) модель есть (/clock или ground_truth), а /diff_drive_controller/odom нет;
# иначе — прежнее сообщение. Голый /odom не смотрим: в симе его нет.
sim_cm_timeout_cause() {  # sim_cm_timeout_cause <inspect-строка> <topic-list>
    local inspect="$1" topics="$2" status rc restart
    status=$(printf '%s\n' "$inspect" | sed -n 's/.*Status=\([^ ]*\).*/\1/p' | head -n 1)
    rc=$(printf '%s\n' "$inspect" | sed -n 's/.*ExitCode=\([^ ]*\).*/\1/p' | head -n 1)
    restart=$(printf '%s\n' "$inspect" | sed -n 's/.*RestartCount=\([^ ]*\).*/\1/p' | head -n 1)
    case "$restart" in
        ''|*[!0-9]*) restart=0 ;;
    esac
    if [ "$restart" -gt 0 ] || { [ -n "$rc" ] && [ "$rc" != 0 ]; }; then
        printf 'Gazebo перезапускался (RestartCount=%s, ExitCode=%s, Status=%s): смотри сырьё выше; hil.sh off' \
            "${restart:-?}" "${rc:-?}" "${status:-?}"
        return 0
    fi
    local clock=0 truth=0 drive=0
    if has_line "$topics" /clock; then clock=1; fi
    if has_line "$topics" "$SIM_TRUTH_ODOM"; then truth=1; fi
    if has_line "$topics" "$SIM_DRIVE_ODOM"; then drive=1; fi
    if [ "$status" = running ] && [ "$truth" = 0 ] && [ "$clock" = 0 ]; then
        printf 'Gazebo жив, но кадр odom не публикуется: модель/плагин не поднялись (нет %s и /clock); hil.sh off' \
            "$SIM_TRUTH_ODOM"
        return 0
    fi
    if { [ "$clock" = 1 ] || [ "$truth" = 1 ]; } && [ "$drive" = 0 ]; then
        printf 'мир идёт, ros2_control не поднял контроллеры (нет %s); hil.sh off' "$SIM_DRIVE_ODOM"
        return 0
    fi
    printf 'за %s с контроллер Gazebo не появился; hil.sh off' "$HIL_WAIT_CM_S"
}
# docker exec внутри гейта ограничен по времени (#5138): живой заход 22.11 держал
# `hil count --settle 3` 234 с, и цикл из 5 с за это время не проверял ничего.
# «timeout» — проба не ответила; пусто — exec упал. Код вызывает сам решает.
sim_exec_bounded() {  # sim_exec_bounded <контейнер> <команда внутри>
    rsh "$HIL_SANDBOX_HOST" "timeout $(q "$HIL_PROBE_TIMEOUT_S") docker exec $(q "$1") $2"
}
# Команда ROS в контейнере сима (#5242) идёт через ros_tool.sh. Узел пробы живёт секунды, а его сообщение в
# /parameter_events остаётся в очереди у процессов робота со слушателем TF: 64 КиБ на сообщение, до 1000 сообщений
# (ADR-0179 §4, опыт Э7). Ключ -m peer: режим сессии прежний. Прямых линков к узлам плат у контейнера песочницы
# нет и так, а данные сима (/clock, правда Gazebo) продолжают идти пробе напрямую, не через роутер.
SIM_TOOL="/ros_scripts/ros_tool.sh -m peer /entrypoint.sh"
# Число /controller_manager в графе — глазами сторожа внутри gazebo.
# «-» — gazebo не работает или ответ не число; «timeout» — проба не ответила за срок.
sim_cm_count() {
    local out rc=0
    out=$(sim_exec_bounded "$HIL_SIM_PREFIX-gazebo" \
        "$SIM_TOOL python3 -m rob_box_sim.hil count --settle 3 2>/dev/null") || rc=$?
    if [ "$rc" -eq 124 ]; then
        echo timeout
        return 0
    fi
    printf '%s\n' "$out" | grep -E '^[0-9]+$' | tail -n 1 | grep . || echo -
}
# Подписчики тем команд (§5.1). Lyrical (#6302): diff_drive_controller 6.x слушает только
# /diff_drive_controller/cmd_vel (TwistStamped) — контроллеры считаем по ней: норма HIL — 1 (только Gazebo),
# два — ещё слушает ros2-control робота. Выход twist_mux /diff_drive_controller/cmd_vel_unstamped слушает уже
# не контроллер, а штамповщик twist_stamper из контейнера twist-mux робота: норма — тоже 1; ни одного —
# команды до сима не дойдут, два — каждая команда придёт контроллеру дважды. По одной теме unstamped второй
# контроллер больше не виден. «-» — gazebo не работает или topic info не ответил.
CMD_VEL_DRIVE="/diff_drive_controller/cmd_vel"
CMD_VEL_UNSTAMPED="/diff_drive_controller/cmd_vel_unstamped"
sim_topic_subs() {  # sim_topic_subs <тема>
    local out rc=0
    out=$(sim_exec_bounded "$HIL_SIM_PREFIX-gazebo" \
        "$SIM_TOOL ros2 topic info $(q "$1") 2>/dev/null") || rc=$?
    if [ "$rc" -eq 124 ]; then
        echo timeout
        return 0
    fi
    printf '%s\n' "$out" | sed -n 's/^Subscription count: *//p' | tail -n 1 | grep -E '^[0-9]+$' || echo -
}
# Контроллеры сима (#5295). Гейт выше проходит и с выключенными контроллерами: /controller_manager в графе
# один, а подписку на cmd_vel diff_drive_controller создаёт ещё на configure. Без active у него нет
# одометрии и TF odom, без joint_state_broadcaster — joint_states: «HIL включён», а робот в симе не едет
# (Depot 09.12.2026, дважды за ночь: песочница занята, spawner не дождался). Строки «имя состояние»;
# «timeout» — проба не ответила за срок.
SIM_CONTROLLERS=(joint_state_broadcaster diff_drive_controller)
: "${HIL_CONTROLLERS_TRIES:=4}"
: "${HIL_CONTROLLERS_SETTLE_S:=5}"
sim_controllers_state() {
    local out rc=0
    out=$(sim_exec_bounded "$HIL_SIM_PREFIX-gazebo" \
        "$SIM_TOOL ros2 control list_controllers 2>/dev/null") || rc=$?
    if [ "$rc" -eq 124 ]; then
        echo timeout
        return 0
    fi
    # «имя[тип] состояние» (Humble) или «имя тип состояние»; цвет вывода снимается.
    printf '%s\n' "$out" | sed 's/\x1b\[[0-9;]*m//g' \
        | awk 'NF >= 2 && $NF ~ /^(active|inactive|unconfigured|finalized)$/ { name = $1; sub(/\[.*/, "", name); print name, $NF }'
}
sim_controllers_activate() {  # sim_controllers_activate <контроллер>...
    local list
    list=$(printf '%s, ' "$@")
    sim_exec_bounded "$HIL_SIM_PREFIX-gazebo" \
        "$SIM_TOOL ros2 service call /controller_manager/switch_controller controller_manager_msgs/srv/SwitchController $(q "{activate_controllers: [${list%, }], strictness: 1}")" \
        >/dev/null 2>&1 || true
}
# Оба контроллера active — иначе включить и проверить снова; не вышло — сим не годен, робот возвращается в бой.
sim_controllers_gate() {
    local attempt state name missing=()
    for attempt in $(seq 1 "$HIL_CONTROLLERS_TRIES"); do
        state=$(sim_controllers_state)
        if [ "$state" = timeout ]; then
            sim_gate_evidence
            die "контейнер gazebo жив, проба контроллеров не ответила за ${HIL_PROBE_TIMEOUT_S} с"
        fi
        missing=()
        for name in "${SIM_CONTROLLERS[@]}"; do
            has_line "$state" "$name active" || missing+=("$name")
        done
        if [ "${#missing[@]}" -eq 0 ]; then
            log "✅ контроллеры сима active: ${SIM_CONTROLLERS[*]}"
            return 0
        fi
        log "⚠️  контроллеры сима не active (проба $attempt из $HIL_CONTROLLERS_TRIES): ${missing[*]}; сейчас: $(printf '%s' "$state" | tr '\n' ';')"
        [ "$attempt" -lt "$HIL_CONTROLLERS_TRIES" ] || break
        sim_controllers_activate "${missing[@]}"
        sleep "$HIL_CONTROLLERS_SETTLE_S"
    done
    sim_gate_evidence
    die "контроллеры сима не включились за $HIL_CONTROLLERS_TRIES проб: ${missing[*]} — одометрии и TF odom в симе нет"
}
sim_down() {
    log "песочница: гашу zenoh-router и gazebo ($HIL_SIM_PROJECT)"
    sim_compose down --timeout 20 || log "⚠️  compose down на песочнице вернул ошибку"
}
# Мир до первой цели Depot (#4694): PASS только по трём фактам (args/mount/SDF).
# Обязательность решает код (world_check.py --gate-required): HIL_EXPECT_WORLD=depot
# или точный world:=/sim_video/world.sdf. Обычный polygon без переменной — молчит.
# world.sdf.old гейт не включает.
sim_world_gate_required() {  # sim_world_gate_required <expect> <args>
    local ans
    ans=$("$HIL_PY" -X utf8 "$(pypath "$HERE/checks/world_check.py")" --gate-required "$1" --args "$2" 2>/dev/null || true)
    [ "$ans" = required ]
}
# Копия Compose на песочнице — штатный Depot? (полный маршрут, M1, R7).
# Код печатает required|skip. Пустой ответ — не «skip»: файл не прочитан.
sim_on_must_check_depot() {  # sim_on_must_check_depot <expect> <локальный файл compose>
    local ans
    ans=$("$HIL_PY" -X utf8 "$(pypath "$HERE/checks/world_check.py")" --on-must-check "$1" --compose-file "$(pypath "$2")" 2>/dev/null || true)
    [ "$ans" = required ]
}
sim_check_expect_world() {
    local expect="$1" gz="$HIL_SIM_PREFIX-gazebo" args mounts wpath sdf image line rc=0 tmp
    args=$(rsh "$HIL_SANDBOX_HOST" "docker inspect -f '{{join .Args \" \"}}' $(q "$gz")" 2>/dev/null || true)
    mounts=$(rsh "$HIL_SANDBOX_HOST" "docker inspect -f '{{range .Mounts}}{{println .Destination}}{{end}}' $(q "$gz")" 2>/dev/null || true)
    image=$(rsh "$HIL_SANDBOX_HOST" "docker inspect -f '{{.Image}}' $(q "$gz")" 2>/dev/null || true)
    wpath=""
    case "$args" in
        *world:=*) wpath="${args#*world:=}"; wpath="${wpath%% *}" ;;
    esac
    sdf=""
    if [ -n "$wpath" ]; then
        sdf=$(rsh "$HIL_SANDBOX_HOST" "docker exec $(q "$gz") cat $(q "$wpath") 2>/dev/null" || true)
    fi
    if [ -n "${HIL_WORLD_CHECK_DIR:-}" ]; then
        mkdir -p "$HIL_WORLD_CHECK_DIR"
        # Бриф 15:44 UTC: каталог Compose, команда Gazebo, SHA SDF, ID образа.
        printf '%s\n' "$HIL_SANDBOX_REPO" >"$HIL_WORLD_CHECK_DIR/compose_dir.txt"
        printf '%s\n' "$args" >"$HIL_WORLD_CHECK_DIR/gazebo_args.txt"
        printf '%s\n' "$args" >"$HIL_WORLD_CHECK_DIR/gazebo_command.txt"
        printf '%s\n' "$mounts" >"$HIL_WORLD_CHECK_DIR/gazebo_mounts.txt"
        printf '%s\n' "$image" >"$HIL_WORLD_CHECK_DIR/gazebo_image_id.txt"
        if [ -n "$sdf" ]; then
            printf '%s' "$sdf" | sha256sum | awk '{print $1}' >"$HIL_WORLD_CHECK_DIR/sdf.sha256"
        else
            printf 'missing\n' >"$HIL_WORLD_CHECK_DIR/sdf.sha256"
        fi
    fi
    tmp=$(mktemp -d)
    printf '%s\n' "$mounts" >"$tmp/mounts"
    printf '%s' "$sdf" >"$tmp/sdf"
    line=$("$HIL_PY" -X utf8 "$(pypath "$HERE/checks/world_check.py")" "$expect" \
        --args "$args" --mounts-file "$(pypath "$tmp/mounts")" --sdf-file "$(pypath "$tmp/sdf")") || rc=$?
    rm -rf "$tmp"
    if [ -n "${HIL_WORLD_CHECK_DIR:-}" ]; then
        printf '%s\n' "$line" >"$HIL_WORLD_CHECK_DIR/verdict.txt"
    fi
    if [ "$rc" -ne 0 ]; then
        sim_down
        die "$line; hil.sh off"
    fi
    log "мир: $line"
}

# ── Main Pi: контур навигации в HIL ───────────────────────────────────────

# created_containers_to_rm: stdin «ID NAMES STATUS…» (как docker ps --format),
# аргументы — имена сервисов. stdout — ID со статусом Created, чьё имя равно
# сервису или оканчивается на _сервис / -сервис (hash-префикс compose v1,
# project-svc[-N] v2). Up/Exited/Paused не трогаем — только Created.
created_containers_to_rm() {
    local id name status cand tail svc
    while read -r id name status _; do
        if [ -z "${id:-}" ] || [ -z "${name:-}" ]; then continue; fi
        case "$status" in
            Created | created) ;;
            *) continue ;;
        esac
        cand="$name"
        tail="${name##*-}"
        case "$tail" in
            "" | *[!0-9]*) ;;
            *) cand="${name%-*}" ;;
        esac
        for svc in "$@"; do
            case "$name" in
                "$svc" | *_"$svc" | *-"$svc") printf '%s\n' "$id"; continue 2 ;;
            esac
            if [ "$cand" != "$name" ]; then
                case "$cand" in
                    "$svc" | *_"$svc" | *-"$svc") printf '%s\n' "$id"; continue 2 ;;
                esac
            fi
        done
    done
}

# Убрать Created-контейнеры MAIN_SIM_TIME на Main до recreate: осиротевший
# abe6c83d1f0a_imu-filter (и аналоги) иначе даёт Conflict на следующем up.
main_rm_created_sim() {
    local list ids line
    list=$(rsh "$HIL_MAIN_HOST" "docker ps -a --format '{{.ID}} {{.Names}} {{.Status}}'") || true
    ids=$(printf '%s\n' "$list" | created_containers_to_rm "${MAIN_SIM_TIME[@]}")
    [ -n "$ids" ] || return 0
    line=$(printf '%s\n' "$ids" | tr '\n' ' ')
    line=${line% }
    log "Main: docker rm Created контура HIL: $line"
    # shellcheck disable=SC2086
    rsh "$HIL_MAIN_HOST" "docker rm $line" || log "⚠️  docker rm Created не полностью ($line)"
}

# compose up сервисов контура (on и restart): sim time, карта HIL_MAPS_DIR, режим rtabmap HIL_RTABMAP_MODE,
# добавочный наклон камеры HIL_CAMERA_TILT_UP_DEG в URDF robot-state-publisher (#5790), срок сироты
# HIL_ORPHAN_TIMEOUT_S у followpath-watchdog (#4607).
# HIL_NAV2TUNE_COMPOSE — необязательный четвёртый -f (повтор M1, #4694). Пусто — три файла, как раньше.
# off этот файл не читает: боевой nav2 поднимается без оверлея.
main_sim_up() {  # main_sim_up [флаги compose up] <сервисы>...
    main_rm_created_sim
    local extra=""
    if [ -n "${HIL_NAV2TUNE_COMPOSE:-}" ]; then
        extra="-f $(q "$HIL_NAV2TUNE_COMPOSE")"
    fi
    # shellcheck disable=SC2086
    rsh "$HIL_MAIN_HOST" "cd $(q "$HIL_MAIN_DIR") && HIL_MAPS_DIR=$(q "$HIL_MAPS_DIR") HIL_RTABMAP_MODE=$(q "$HIL_RTABMAP_MODE") HIL_GUARD_SOUND=$(q "$HIL_GUARD_SOUND") HIL_CAMERA_TILT_UP_DEG=$(q "$HIL_CAMERA_TILT_UP_DEG") HIL_ORPHAN_TIMEOUT_S=$(q "$HIL_ORPHAN_TIMEOUT_S") NAV2TUNE_OVERLAYS=$(q "${NAV2TUNE_OVERLAYS:-}") docker compose -f docker-compose.yaml -f $(q "$HIL_REMOTE_DIR/main.images.yaml") -f $(q "$HIL_REMOTE_DIR/main.hil.yaml") $extra up -d --no-deps --pull never $*"
}

# ── Main Pi: перелокализация по меткам потолка (HIL_CEILING_RELOC, #5896) ─

reloc_marked() {  # reloc_marked <строка замка>: сеанс с перелокализацией — по пометке on
    case " $1 " in *" $RELOC_LOCK_MARK "*) return 0 ;; esac
    return 1
}

# Тот же вопрос для off. Замок лежит в /tmp платы и её перезагрузку не переживает, а контейнер стенда остаётся:
# USE_SIM_TIME у perception ставит только оверлей HIL.
reloc_session() {  # reloc_session <строка замка>
    reloc_marked "$1" || [ "$(rpi "$HIL_MAIN_HOST" env "$MAIN_RELOC" USE_SIM_TIME 2>/dev/null || true)" = true ]
}

# Взять perception в контур HIL: снимок до on, возврат и сверка off, restart. Повтор безвреден: off зовётся и из
# отказа внутри on.
reloc_join() {
    case " ${MAIN_SIM_TIME[*]} " in *" $MAIN_RELOC "*) return 0 ;; esac
    MAIN_SIM_TIME+=("$MAIN_RELOC")
}

# on, после потолочной камеры: perception пересоздаётся с узлом ceiling_relocalization и картой HIL. С остальным
# контуром вместе нельзя: пока он пересоздаётся, в /tf ещё идут штампы настоящих часов, и буфер узла, набрав их,
# отбрасывал бы позы сима как старые.
main_reloc_up() {
    local enabled deadline word journal
    log "Main: $MAIN_RELOC → перелокализация по меткам потолка, карта $HIL_MAPS_DIR"
    main_sim_up "$MAIN_RELOC" || die "Main: $MAIN_RELOC с перелокализацией не поднялся; hil.sh off"
    check_candidate_up "$MAIN_RELOC"
    enabled=$(rpi "$HIL_MAIN_HOST" env "$MAIN_RELOC" CEILING_RELOCALIZATION_ENABLED)
    [ "$enabled" = true ] \
        || die "Main: у $MAIN_RELOC CEILING_RELOCALIZATION_ENABLED='$enabled', ждали 'true' — поднялся боевой контейнер; hil.sh off"
    log "жду узел перелокализации, до $HIL_CEILING_RELOC_READY_S с"
    deadline=$(( $(date +%s) + HIL_CEILING_RELOC_READY_S ))
    while :; do
        word=$(svc_ready_word "$HIL_MAIN_HOST" "$MAIN_RELOC")
        case "$word" in
            healthy | none | starting) ;;
            *) die "Main: $MAIN_RELOC после старта с перелокализацией — $word; журнал: docker logs $MAIN_RELOC на $HIL_MAIN_HOST" ;;
        esac
        journal=$(rsh "$HIL_MAIN_HOST" "docker logs $(q "$MAIN_RELOC") 2>&1" || true)
        if [ "$word" != starting ] && has_text "$journal" "$RELOC_READY_MARK"; then
            break
        fi
        if [ "$(date +%s)" -ge "$deadline" ]; then
            printf '%s\n' "$journal" | tail -n 15 | sed 's/^/    /' >&2
            die "Main: за $HIL_CEILING_RELOC_READY_S с узел перелокализации не встал (контейнер — $word, строка узла «$RELOC_READY_MARK» — см. журнал $MAIN_RELOC выше)"
        fi
        sleep 5
    done
    log "✅ перелокализация по меткам потолка: узел в $MAIN_RELOC слушает метки и раскладку"
    # Раскладку издаёт сим раз в 5 с, из файла рядом с миром. Нет файла — узел молчит весь сеанс.
    if has_text "$journal" "$RELOC_LAYOUT_MARK"; then
        log "    $(printf '%s\n' "$journal" | grep -a -F "$RELOC_LAYOUT_MARK" | tail -n 1 | sed "s/^.*$RELOC_LAYOUT_MARK/$RELOC_LAYOUT_MARK/")"
    else
        log "⚠️  раскладки меток узел ещё не получил: без неё поправок нет. Сим издаёт её из <мир>.tags.json рядом с миром; проверка: docker logs $MAIN_RELOC 2>&1 | grep '$RELOC_LAYOUT_MARK'"
    fi
    if [ "$HIL_RTABMAP_MODE" = mapping ]; then
        log "⚠️  rtabmap строит карту (mapping) и позу извне не принимает: поправок не будет, пока не переведёшь его — HIL_RTABMAP_MODE=localization scripts/hil/hil.sh restart rtabmap"
    fi
}

# ── Команды ───────────────────────────────────────────────────────────────

# Камера в HIL (#5790): URDF собирают два независимых места — robot-state-publisher робота (xacro смонтирован из
# чекаута Main Pi, обновляется выкаткой) и свой RSP сима в gazebo (xacro зашит в образ HIL_SIM_IMAGE, обновляется
# сборкой образа). Если они ставят камеру по-разному (проставка есть только у одного, добавочный наклон не дошёл),
# кадр сима и TF камеры робота разойдутся, позы меток перекосятся молча. Здесь, до замка и до робота: оба xacro с тем
# же добавочным углом HIL_CAMERA_TILT_UP_DEG, сравниваются origin у camera_joint. Угол больше 0 — ещё проверка, что
# compose песочницы (её чекаут HIL_SANDBOX_REPO) передаёт его в gazebo.
check_camera_geometry() {
    local main_xacro=/workspace/src/rob_box_description/urdf/rob_box.xacro
    local sim_xacro=/ws/install/rob_box_description/share/rob_box_description/urdf/rob_box.xacro
    local tilt pick robot sim
    tilt=$(q "$HIL_CAMERA_TILT_UP_DEG")
    pick="grep -A3 'name=\"camera_joint\"' | grep -o '<origin[^>]*>'"
    robot=$(rsh "$HIL_MAIN_HOST" "docker exec -e CAMERA_TILT_UP_DEG=$tilt robot-state-publisher bash -c 'source /opt/ros/$HIL_ROS_DISTRO/setup.bash && xacro $main_xacro' | $pick") || robot=""
    [ -n "$robot" ] \
        || die "камера: URDF робота не собран (robot-state-publisher на $HIL_MAIN_HOST, $main_xacro) — сверить камеру робота и сима нечем"
    sim=$(rsh "$HIL_SANDBOX_HOST" "docker run --rm -e CAMERA_TILT_UP_DEG=$tilt --entrypoint bash $(q "$HIL_SIM_IMAGE") -c 'source /opt/ros/$HIL_ROS_DISTRO/setup.bash && source /ws/install/setup.bash && xacro $sim_xacro sim:=true' | $pick") || sim=""
    [ -n "$sim" ] \
        || die "камера: URDF сима не собран (образ $HIL_SIM_IMAGE на песочнице, $sim_xacro) — сверить камеру робота и сима нечем"
    [ "$robot" = "$sim" ] \
        || die "камера в URDF робота и сима стоит по-разному (добавочный наклон ${HIL_CAMERA_TILT_UP_DEG}°): робот $robot, сим $sim — кадр сима и TF камеры робота разошлись бы. Обнови отстающую сторону: робот — выкаткой develop, сим — сборкой образа с develop"
    if [ "$HIL_CAMERA_TILT_UP_DEG" -ne 0 ]; then
        rsh "$HIL_SANDBOX_HOST" "grep -q SIM_CAMERA_TILT_UP_DEG $(q "$HIL_SANDBOX_REPO/docker/sim/compose.hil.yaml")" \
            || die "добавочный наклон камеры ${HIL_CAMERA_TILT_UP_DEG}°: compose песочницы ($HIL_SANDBOX_REPO/docker/sim/compose.hil.yaml) его не передаёт — камера сима осталась бы без него; обнови чекаут песочницы до develop или запусти с HIL_CAMERA_TILT_UP_DEG=0"
    fi
    log "камера в URDF робота и сима одна: $robot (добавочный наклон ${HIL_CAMERA_TILT_UP_DEG}°)"
}

# Два <origin rpy=".." xyz=".."/> равны по числам: «0» и «0.0» — одно и то же, допуск 1e-6 (#6715).
same_origin() {
    # LC_ALL=C: в русской локали mawk читает «-0.134» как «-0» (десятичная запятая) - и любые углы «совпадают».
    LC_ALL=C awk -v a="$1" -v b="$2" 'BEGIN {
        if (a !~ /rpy="/ || a !~ /xyz="/ || b !~ /rpy="/ || b !~ /xyz="/) exit 1
        ra = a; sub(/.*rpy="/, "", ra); sub(/".*/, "", ra)
        xa = a; sub(/.*xyz="/, "", xa); sub(/".*/, "", xa)
        rb = b; sub(/.*rpy="/, "", rb); sub(/".*/, "", rb)
        xb = b; sub(/.*xyz="/, "", xb); sub(/".*/, "", xb)
        if (split(ra " " xa, pa, " ") != 6 || split(rb " " xb, pb, " ") != 6) exit 1
        for (i = 1; i <= 6; i++) {
            d = (pa[i] + 0) - (pb[i] + 0)
            if (d < 0) d = -d
            if (d > 1e-6) exit 1
        }
        exit 0
    }'
}

# Лидар в HIL (#6715): на роботе URDF ставит lslidar_n10 на −7,7° (ноль данных N10), лидар Gazebo идеальный —
# сим-xacro (sim:=true) даёт 0, а оверлей robot-state-publisher на время HIL (docker/main/compose.hil.yaml из чекаута
# оператора) передаёт LIDAR_MOUNT_YAW_DEG=0. Чекаут робота с #6728, но без #6729 (−7,7° без условия), или оверлей
# без переменной — и TF робота разойдётся с облаком сима на 7,7° молча: препятствия сторожа и карта уедут вбок.
# Здесь, до замка и до робота: xacro робота с тем значением, что передаст оверлей, и xacro образа сима; сравниваются
# origin у lslidar_n10_joint.
check_lidar_geometry() {
    local main_xacro=/workspace/src/rob_box_description/urdf/rob_box.xacro
    local sim_xacro=/ws/install/rob_box_description/share/rob_box_description/urdf/rob_box.xacro
    local overlay="$REPO_ROOT/docker/main/compose.hil.yaml"
    local yaw pick robot sim
    yaw=$(sed -n 's/^[[:space:]]*-[[:space:]]*LIDAR_MOUNT_YAW_DEG=\([-0-9.][0-9.]*\)[[:space:]]*$/\1/p' "$overlay" | head -n 1)
    [ -n "$yaw" ] \
        || die "лидар: в $overlay у robot-state-publisher нет LIDAR_MOUNT_YAW_DEG=<градусы> — TF робота в HIL взял бы курс лидара робота (−7,7°), а Gazebo ставит 0. Обнови чекаут оператора до develop"
    pick="grep -A3 'name=\"lslidar_n10_joint\"' | grep -o '<origin[^>]*>'"
    robot=$(rsh "$HIL_MAIN_HOST" "docker exec -e LIDAR_MOUNT_YAW_DEG=$(q "$yaw") robot-state-publisher bash -c 'source /opt/ros/$HIL_ROS_DISTRO/setup.bash && xacro $main_xacro' | $pick") || robot=""
    [ -n "$robot" ] \
        || die "лидар: URDF робота не собран (robot-state-publisher на $HIL_MAIN_HOST, $main_xacro) — сверить лидар робота и сима нечем"
    sim=$(rsh "$HIL_SANDBOX_HOST" "docker run --rm --entrypoint bash $(q "$HIL_SIM_IMAGE") -c 'source /opt/ros/$HIL_ROS_DISTRO/setup.bash && source /ws/install/setup.bash && xacro $sim_xacro sim:=true' | $pick") || sim=""
    [ -n "$sim" ] \
        || die "лидар: URDF сима не собран (образ $HIL_SIM_IMAGE на песочнице, $sim_xacro) — сверить лидар робота и сима нечем"
    same_origin "$robot" "$sim" \
        || die "лидар в URDF робота и сима стоит по-разному (LIDAR_MOUNT_YAW_DEG=$yaw на время HIL): робот $robot, сим $sim — облако сима и TF лидара робота разошлись бы. Чекаут робота с #6728 без #6729 — выкатка develop; образ сима старше чекаута — сборка образа с develop"
    log "лидар в URDF робота и сима один: $robot (LIDAR_MOUNT_YAW_DEG=$yaw на время HIL)"
}

# Потолочная камера сима (#5877): сенсор — в xacro образа сима (сборка образа), мост и флаг — в launch образа и в
# compose чекаута песочницы. Старый образ или чекаут молча не дали бы кадров, а это выяснилось бы только в конце on,
# когда моторы уже остановлены. Здесь, до замка: compose песочницы передаёт флаг, URDF сима с флагом несёт сенсор.
check_ceiling_camera_support() {
    local sim_xacro=/ws/install/rob_box_description/share/rob_box_description/urdf/rob_box.xacro
    local sensors
    rsh "$HIL_SANDBOX_HOST" "grep -q 'ceiling_camera:=' $(q "$HIL_SANDBOX_REPO/docker/sim/compose.hil.yaml")" \
        || die "потолочная камера сима: compose песочницы ($HIL_SANDBOX_REPO/docker/sim/compose.hil.yaml) не передаёт ceiling_camera — обнови чекаут песочницы до develop или запусти с HIL_SIM_CEILING_CAMERA=false"
    sensors=$(rsh "$HIL_SANDBOX_HOST" "docker run --rm -e SIM_CEILING_CAMERA=true --entrypoint bash $(q "$HIL_SIM_IMAGE") -c 'source /opt/ros/$HIL_ROS_DISTRO/setup.bash && source /ws/install/setup.bash && xacro $sim_xacro sim:=true' | grep -c 'ceiling_camera_sensor'") || sensors=0
    [ "${sensors:-0}" -ge 1 ] \
        || die "потолочная камера сима: в URDF образа $HIL_SIM_IMAGE нет сенсора ceiling_camera_sensor — собери образ сима с develop (docker build -f docker/sim/Dockerfile -t $HIL_SIM_IMAGE .) или запусти с HIL_SIM_CEILING_CAMERA=false"
    log "потолочная камера сима: образ $HIL_SIM_IMAGE и чекаут песочницы её знают ($HIL_SIM_CEILING_CAMERA_HZ кадров в секунду)"
}

# Глубина сима (#7302): так же — сенсор в URDF образа, флаг в compose песочницы. Без них узлы зрения ждали бы глубину,
# которой не будет, а расстояний и места на карте у предметов не было бы молча.
check_depth_support() {
    local sim_xacro=/ws/install/rob_box_description/share/rob_box_description/urdf/rob_box.xacro
    local sensors
    rsh "$HIL_SANDBOX_HOST" "grep -q 'SIM_DEPTH:' $(q "$HIL_SANDBOX_REPO/docker/sim/compose.yaml")" \
        || die "глубина сима: compose песочницы ($HIL_SANDBOX_REPO/docker/sim/compose.yaml) не передаёт SIM_DEPTH — обнови чекаут песочницы до develop или запусти с HIL_SIM_DEPTH=false"
    sensors=$(rsh "$HIL_SANDBOX_HOST" "docker run --rm -e SIM_CAMERA=true -e SIM_DEPTH=true --entrypoint bash $(q "$HIL_SIM_IMAGE") -c 'source /opt/ros/$HIL_ROS_DISTRO/setup.bash && source /ws/install/setup.bash && xacro $sim_xacro sim:=true' | grep -c 'oak_depth_sensor'") || sensors=0
    [ "${sensors:-0}" -ge 1 ] \
        || die "глубина сима: в URDF образа $HIL_SIM_IMAGE нет сенсора oak_depth_sensor — собери образ сима с develop (docker build -f docker/sim/Dockerfile -t $HIL_SIM_IMAGE .) или запусти с HIL_SIM_DEPTH=false"
    log "глубина сима: образ $HIL_SIM_IMAGE и чекаут песочницы её знают ($HIL_SIM_VISION_HZ кадров в секунду)"
}

# Перелокализация по меткам потолка (#5896): узел и его флаг в launch — в образе perception на Main Pi. В старом образе
# флаг никто не прочёл бы, и это выяснилось бы только в конце on, когда моторы уже остановлены. Здесь, до замка.
# Назван образ кандидата — спрашиваем его: на стенде будет он, а не боевой контейнер.
check_ceiling_reloc_support() {
    local image runner
    image=$(candidate_image "$MAIN_RELOC")
    runner="docker exec $(q "$MAIN_RELOC") bash"
    if [ -n "$image" ]; then
        runner="docker run --rm --network none --entrypoint bash $(q "$image")"
    fi
    rsh "$HIL_MAIN_HOST" "$runner -c $(q "test -x $RELOC_NODE && grep -q CEILING_RELOCALIZATION_ENABLED $RELOC_LAUNCH")" \
        || die "перелокализация: образ ${image:-$MAIN_RELOC} на $HIL_MAIN_HOST узла ceiling_relocalization не знает (или контейнер не работает) — выкати develop или запусти с HIL_CEILING_RELOC=false"
    log "перелокализация: образ ${image:-$MAIN_RELOC} на $HIL_MAIN_HOST узел ceiling_relocalization знает"
}

# ── Main Pi: образ кандидата (HIL_CANDIDATE_IMAGES, #5896) ────────────────

# До замка: у кандидата и у боевого контейнера одни реестр и имя, другая только сборка — чужой образ на место сервиса не
# встанет. Скачивание здесь, а не в compose up (там --pull never): образа нет в реестре — робот ещё цел.
check_candidate_images() {
    local pairs pair service image live
    read -r -a pairs <<<"$HIL_CANDIDATE_IMAGES"
    for pair in ${pairs[@]+"${pairs[@]}"}; do
        service="${pair%%=*}"
        image="${pair#*=}"
        live=$(rsh "$HIL_MAIN_HOST" "docker inspect -f '{{.Config.Image}}' $(q "$service")" 2>/dev/null) || live=""
        [ "${live%-*-*}" = "${image%-dev-*}" ] \
            || die "HIL_CANDIDATE_IMAGES: $service работает из '${live:-нет контейнера}', а кандидат — $image: нужны тот же реестр и то же имя, другой может быть только сборка"
        log "кандидат: $service — $image вместо $live; скачаю на $HIL_MAIN_HOST, если его там нет"
        rsh "$HIL_MAIN_HOST" "docker image inspect $(q "$image") >/dev/null 2>&1 || docker pull -q $(q "$image") >/dev/null" \
            || die "HIL_CANDIDATE_IMAGES: образа $image нет на $HIL_MAIN_HOST, и он не скачался (ответ docker выше) — робот не тронут"
    done
}

main_image_of() {  # main_image_of <контейнер>: «<ссылка на образ> <ID образа>»
    rsh "$HIL_MAIN_HOST" "docker inspect -f '{{.Config.Image}} {{.Image}}' $(q "$1")"
}

# После compose up стенда: контейнер действительно из образа кандидата. Четвёртый -f (HIL_NAV2TUNE_COMPOSE) со своим
# image: молча оставил бы другой.
check_candidate_up() {  # check_candidate_up <сервисы>...
    local service image now
    for service in "$@"; do
        image=$(candidate_image "$service")
        [ -n "$image" ] || continue
        now=$(main_image_of "$service") || now=""
        [ "${now%% *}" = "$image" ] \
            || die "кандидат: $service на стенде из образа '${now:-не прочитан}', ждали $image; hil.sh off"
        log "кандидат: $service на стенде из $image"
    done
}

# Образы кандидатов сеанса — из строки замка (images=<сервис>=<образ>,…): restart идёт без окружения, с которым был on.
lock_candidates() {  # lock_candidates <строка замка>
    printf '%s\n' "$1" | sed -n 's/.* images=\([^ ]*\).*/\1/p' | head -n 1 | tr ',' ' '
}

# off: сервисы с кандидатом снова из того образа, что записан до on, — ссылка и ID. Закрепление on могло пропасть (замок
# сняли руками), и тогда off закрепил бы то, что стоит, — кандидата.
off_check_images() {
    local mark image id service now bad=0
    while read -r mark image id; do
        case "$mark" in
            image:*) service="${mark#image:}" ;;
            *) continue ;;
        esac
        now=$(main_image_of "$service") || now="не прочитан"
        if [ "$now" = "$image $id" ]; then
            log "✅ Main: $service снова из образа, что был до on: $image"
        else
            log "❌ Main: $service после off из образа $now, до on был $image $id. Вернуть на $HIL_MAIN_HOST из $HIL_MAIN_DIR: bash ../../scripts/deploy/deployed_env.sh exec docker compose up -d --pull never --no-deps $service"
            bad=1
        fi
    done <<<"${PRE_STATE:-}"
    return "$bad"
}

preflight() {
    check_hil_paths
    check_hil_candidates
    check_net
    local host
    for host in "$HIL_MAIN_HOST" "$HIL_VISION_HOST" "$HIL_SOUND_HOST" "$HIL_SANDBOX_HOST"; do
        rsh "$host" true || die "нет ssh до $host (нужен ключ, пароли не используются)"
    done
    resolve_robot_id
    rsh "$HIL_SANDBOX_HOST" "test -f $(q "$HIL_SANDBOX_REPO/docker/sim/compose.hil.yaml")" \
        || die "на песочнице нет $HIL_SANDBOX_REPO с docker/sim/compose.hil.yaml (см. план §8)"
    rsh "$HIL_SANDBOX_HOST" "docker image inspect $(q "$HIL_SIM_IMAGE") >/dev/null" \
        || die "на песочнице нет образа $HIL_SIM_IMAGE (docker build -f docker/sim/Dockerfile -t $HIL_SIM_IMAGE .)"
    # Образ роутера песочницы (#5242): без него compose пошёл бы за ним в сеть и встал бы на пробе линка,
    # когда замок уже взят. Отказ здесь, до замка и до робота, с командой сборки.
    rsh "$HIL_SANDBOX_HOST" "docker image inspect $(q "$HIL_ROUTER_IMAGE") >/dev/null" \
        || die "на песочнице нет образа роутера $HIL_ROUTER_IMAGE (docker build -t $HIL_ROUTER_IMAGE docker/common/zenoh-router; docs/runbooks/hil-turns.md §8.2)"
    # ros_tool.sh (#5242): пробы стенда запускают команды ROS через него. Без файла они падали бы внутри
    # контейнера с «No such file» — на гейте, когда моторы уже остановлены. Отказ здесь, до замка и до робота.
    rsh "$HIL_SANDBOX_HOST" "test -x $(q "$HIL_SANDBOX_REPO/docker/common/scripts/ros_tool.sh")" \
        || die "в чекауте песочницы $HIL_SANDBOX_REPO нет docker/common/scripts/ros_tool.sh — обнови его до develop"
    local board_dir boards=("$HIL_MAIN_HOST:$HIL_MAIN_DIR" "$HIL_SOUND_HOST:$HIL_SOUND_DIR")
    # Потолочная камера сима (#5877): проба детектора меток идёт через ros_tool.sh в ceiling-camera на Vision Pi.
    if [ "$HIL_SIM_CEILING_CAMERA" = true ]; then
        boards+=("$HIL_VISION_HOST:$HIL_VISION_DIR")
    fi
    for board_dir in "${boards[@]}"; do
        rsh "${board_dir%%:*}" "test -x $(q "${board_dir#*:}/../common/scripts/ros_tool.sh")" \
            || die "на ${board_dir%%:*} нет ${board_dir#*:}/../common/scripts/ros_tool.sh — на плате нужен деплой develop"
    done
    check_camera_geometry
    check_lidar_geometry
    if [ "$HIL_SIM_CEILING_CAMERA" = true ]; then
        check_ceiling_camera_support
    fi
    if [ "$HIL_SIM_DEPTH" = true ]; then
        check_depth_support
    fi
    check_candidate_images
    if [ "$HIL_CEILING_RELOC" = true ]; then
        check_ceiling_reloc_support
    fi
    log "ROBOT_ID=$HIL_ROBOT_ID, песочница $HIL_SANDBOX_IP (iface=${HIL_SANDBOX_IFACE:-—}), роутеры робота: $HIL_ROBOT_ROUTERS, роутер песочницы: $HIL_ROUTER_IMAGE"
    check_sandbox_link
}

# Линк песочницы до любых действий на роботе (#5270): интерфейс есть и с несущей, адрес
# HIL_SANDBOX_IP на машине (при заданном интерфейсе — именно на нём). Только чтение `ip`
# на песочнице. Провод без несущей — отказ здесь, а не через пять минут на гейте.
check_sandbox_link() {
    local link addrs
    if [ -n "$HIL_SANDBOX_IFACE" ]; then
        link=$(rsh "$HIL_SANDBOX_HOST" "ip -o link show dev $(q "$HIL_SANDBOX_IFACE") 2>/dev/null" || true)
        [ -n "$link" ] \
            || die "песочница: интерфейса $HIL_SANDBOX_IFACE нет (HIL_SANDBOX_IFACE) — линк к роботу привязать не к чему"
        case "$link" in
            *LOWER_UP*) ;;
            *) die "песочница: у $HIL_SANDBOX_IFACE нет несущей (кабель не подключён?) — линк к роботу не поднимется. Запас по Wi-Fi: HIL_SANDBOX_IP=<адрес Wi-Fi песочницы> HIL_SANDBOX_IFACE=<её Wi-Fi-интерфейс или пусто>" ;;
        esac
        addrs=$(rsh "$HIL_SANDBOX_HOST" "ip -o -4 addr show dev $(q "$HIL_SANDBOX_IFACE") 2>/dev/null" || true)
        has_text "$addrs" " $HIL_SANDBOX_IP/" \
            || die "песочница: на $HIL_SANDBOX_IFACE нет адреса $HIL_SANDBOX_IP (HIL_SANDBOX_IP) — роутеру песочницы нечего слушать"
    else
        addrs=$(rsh "$HIL_SANDBOX_HOST" "ip -o -4 addr show 2>/dev/null" || true)
        has_text "$addrs" " $HIL_SANDBOX_IP/" \
            || die "песочница: адреса $HIL_SANDBOX_IP нет ни на одном интерфейсе (HIL_SANDBOX_IP)"
    fi
}

# Узел, по которому судим линк песочница ↔ робот: RSP Main Pi (тот же, что у сторожа rob_box_sim.hil).
ROBOT_LINK_NODE="/robot_state_publisher"
# Сырьё отказа пробы линка: что песочница знает о своих адресах и что пишет её роутер.
link_probe_evidence() {
    {
        printf 'сырьё линка: HIL_SANDBOX_IP=%s HIL_SANDBOX_IFACE=%s connect=%s\n' \
            "$HIL_SANDBOX_IP" "${HIL_SANDBOX_IFACE:-—}" "$(zenoh_connect)"
        printf 'сырьё линка, ip -br addr песочницы:\n'
        rsh "$HIL_SANDBOX_HOST" "ip -br addr 2>&1" || printf 'ip не ответил\n'
        printf 'сырьё линка, журнал роутера песочницы (tail 15):\n'
        rsh "$HIL_SANDBOX_HOST" "docker logs --tail 15 $(q "$HIL_SIM_PREFIX-zenoh-router") 2>&1 | cut -c1-240" \
            || printf 'docker logs не ответил\n'
    } >&2
}
# Проба линка песочница ↔ робот (#5270): замок уже взят, на роботе ещё ничего не тронуто.
# Поднимает роутер песочницы теми же настройками, что пойдут в HIL, и смотрит граф глазами
# сим-образа: виден RSP робота — линк есть и ROBOT_ID совпал. Робот ещё в бою, его ros2-control
# жив, поэтому число /controller_manager здесь не судим — это дело гейта после остановки моторов.
# Код 2 — роутер песочницы поднялся не из образа HIL_ROUTER_IMAGE (#5242): чекаут песочницы со старым
# compose.hil.yaml эту настройку не читает и молча поднял бы штатный роутер. С ним сеанс стенда снова растил
# бы память роутеров и узлов робота, а узнать об этом можно было бы только по `docker stats` после сеанса.
link_probe() {
    local try out nodes router_image
    log "проба линка: роутер песочницы и снимок графа сим-образом (моторы ещё не тронуты)"
    if ! sim_compose up -d --no-build zenoh-router >/dev/null 2>&1; then
        log "❌ роутер песочницы не поднялся (compose up zenoh-router)"
        return 1
    fi
    router_image=$(rsh "$HIL_SANDBOX_HOST" "docker inspect -f '{{.Config.Image}}' $(q "$HIL_SIM_PREFIX-zenoh-router")" 2>/dev/null || true)
    if [ "$router_image" != "$HIL_ROUTER_IMAGE" ]; then
        log "❌ роутер песочницы запущен из образа '${router_image:-не прочитан}', а настроен $HIL_ROUTER_IMAGE"
        return 2
    fi
    log "роутер песочницы: образ $router_image"
    for try in $(seq 1 "$HIL_LINK_PROBE_TRIES"); do
        out=$(rsh "$HIL_SANDBOX_HOST" "cd $(q "$HIL_SANDBOX_REPO") && $(sim_env) timeout $(q "$HIL_LINK_PROBE_TIMEOUT_S") docker compose -p $(q "$HIL_SIM_PROJECT") -f docker/sim/compose.yaml -f docker/sim/compose.hil.yaml run --rm --no-deps -T gazebo /ros_scripts/ros_tool.sh -m peer python3 -m rob_box_sim.hil count --settle $(q "$HIL_LINK_PROBE_SETTLE_S") 2>/dev/null" || true)
        if has_line "$out" "$ROBOT_LINK_NODE"; then
            nodes=$(printf '%s\n' "$out" | grep -c '^/')
            log "✅ линк есть: песочница видит $ROBOT_LINK_NODE робота (узлов в графе: $nodes, снимок $try)"
            return 0
        fi
    done
    link_probe_evidence
    return 1
}

validate_hil_run_token() {
    if [ -n "${HIL_RUN_TOKEN:-}" ] && ! [[ "$HIL_RUN_TOKEN" =~ ^[0-9a-f]{32}$ ]]; then
        die "HIL_RUN_TOKEN: ожидались 32 строчных шестнадцатеричных цифры"
    fi
}

check_hil_off_owner() {
    validate_hil_run_token
    [ -n "${HIL_RUN_TOKEN:-}" ] || return 0
    local lock
    lock=$(rsh "$HIL_MAIN_HOST" "cat $(q "$HIL_LOCK") 2>/dev/null") || die "off: замок HIL не прочитан"
    [[ "$lock" == "HIL on since "*" token=$HIL_RUN_TOKEN maps=$HIL_MAPS_DIR" ]] \
        || die "off: замок HIL принадлежит другому запуску"
}

# Ранний «замок HIL» для консоли площадки (#6904, Шкипер 22.12): /hil/state шлёт clock_relay сима, но сим поднимается
# через 60–80 с после остановки ros2-control. В это окно одометрия робота уже молчит, а /hil/state ещё нет, и сторож
# ворот площадки перезапускает ворота (22.12 06:50:43Z, 20.12 13:17:37Z). Пока сим не встал, ту же тему шлёт
# короткоживущий издатель в контейнере, который hil on не пересоздаёт; ros_tool.sh -t гасит его сам, off — раньше.
# Два издателя «on: true» после подъёма сима консоли не мешают; rtf в раннем сообщении нет — темп поездок 1.
HIL_EARLY_STATE_CONTAINER="${HIL_EARLY_STATE_CONTAINER:-teleop}"
HIL_EARLY_STATE_S="${HIL_EARLY_STATE_S:-240}"
early_state_msg() {  # JSON раннего /hil/state: мир — имя файла без каталога и .sdf, как у clock_relay
    # Depot (HIL_EXPECT_WORLD, run_m1_repeat/runvideo) подменяет мир compose-ом, HIL_SIM_WORLD там остаётся polygon:
    # имени мира не знаем — поле необязательное (rob_box_quest.core.hil_state), не шлём его, а не врём (22.12).
    if [ -n "${HIL_EXPECT_WORLD:-}" ]; then
        printf '{"v": 1, "on": true}'
        return 0
    fi
    local world="${HIL_SIM_WORLD##*/}"
    world="${world%.sdf}"
    printf '{"v": 1, "on": true, "world": "%s"}' "$world"
}
early_state_start() {
    local yaml
    yaml="{data: '$(early_state_msg)'}"
    if rsh "$HIL_MAIN_HOST" "docker exec -d $(q "$HIL_EARLY_STATE_CONTAINER") /ros_scripts/ros_tool.sh -t $(q "$HIL_EARLY_STATE_S") ros2 topic pub -r 0.5 /hil/state std_msgs/msg/String $(q "$yaml")" >/dev/null 2>&1; then
        log "Main: ранний /hil/state для консоли площадки ($HIL_EARLY_STATE_CONTAINER, до ${HIL_EARLY_STATE_S} с)"
    else
        log "⚠️  ранний /hil/state не запущен — консоль площадки увидит стенд с подъёмом сима"
    fi
}
early_state_stop() {
    rsh "$HIL_MAIN_HOST" "docker exec $(q "$HIL_EARLY_STATE_CONTAINER") pkill -INT -f 'topic pub -r 0.5 /hil/state' >/dev/null 2>&1; true" >/dev/null 2>&1 || true
}

cmd_on() {
    validate_hil_run_token
    preflight
    e2e_guard abort
    push_helpers
    local who
    who="HIL on since $(date -u +%FT%TZ) by ${USER:-${USERNAME:-?}}@$(hostname) sandbox=$HIL_SANDBOX_IP"
    # Голос стенда (#6053): пометка до token= и maps= — их читают по концу строки (check_hil_off_owner, restart).
    if [ "$HIL_VOICE_E2E" = true ]; then
        who+=" voice=e2e"
    fi
    # Перелокализация (#5896): по пометке off возвращает боевой perception, а restart разрешает его пересоздать.
    if [ "$HIL_CEILING_RELOC" = true ]; then
        who+=" $RELOC_LOCK_MARK"
    fi
    # Образы кандидатов (#5896): restart пересоздаёт сервис из того же образа, а не из боевого.
    if [ -n "$HIL_CANDIDATE_IMAGES" ]; then
        who+=" images=${HIL_CANDIDATE_IMAGES// /,}"
    fi
    if [ -n "${HIL_RUN_TOKEN:-}" ]; then
        who+=" token=$HIL_RUN_TOKEN"
    fi
    who+=" maps=$HIL_MAPS_DIR"
    rpi "$HIL_MAIN_HOST" lock-take "$HIL_LOCK" "$who" || die "HIL уже включён или замок остался: scripts/hil/hil.sh status / off"
    # Линк проверяется после замка (второй on не тронет роутер работающего HIL) и до остановки
    # моторов (#5270): робот ещё цел, отказ стоит секунды, а не простоя контура и голоса. Штатный
    # off здесь не нужен — на Pi ничего не менялось; гасим пробный роутер и снимаем замок сами.
    local probe_rc=0
    link_probe || probe_rc=$?
    if [ "$probe_rc" -ne 0 ]; then
        sim_down
        rpi "$HIL_MAIN_HOST" lock-release "$HIL_LOCK" >/dev/null || log "⚠️  замок $HIL_LOCK не снят — scripts/hil/hil.sh off"
        if [ "$probe_rc" -eq 2 ]; then
            die "роутер песочницы не из образа $HIL_ROUTER_IMAGE: чекаут $HIL_SANDBOX_REPO на песочнице не читает HIL_ROUTER_IMAGE в docker/sim/compose.hil.yaml — обнови его до develop. Робот не тронут, замок снят"
        fi
        die "песочница не видит $ROBOT_LINK_NODE робота: линка Zenoh нет или ROBOT_ID не совпадает. Робот не тронут, замок снят; сырьё выше"
    fi
    # Замок взят: дальше любой die возвращает робота штатным off, а не подсказкой (#5138).
    HIL_LOCK_HELD=1
    # До остановки ros2-control: консоль площадки видит стенд раньше, чем замолчит одометрия (#6904).
    early_state_start

    # Контур шага 4 — без perception: его поднимает main_reloc_up последним. В снимок до on и в off он уже входит.
    local contour=("${MAIN_SIM_TIME[@]}")
    if [ "$HIL_CEILING_RELOC" = true ]; then
        reloc_join
    fi
    log "состояние сервисов до on → $HIL_MAIN_HOST:$HIL_PRE_STATE"
    local pre
    pre=$(pre_state_snapshot) || die "не снято состояние сервисов до on; hil.sh off"
    printf '%s
' "$pre" | sed 's/^/    до on  /'
    printf '%s
' "$pre" | rput "$HIL_MAIN_HOST" /dev/stdin "$HIL_PRE_STATE" || die "не записано $HIL_PRE_STATE; hil.sh off"

    log "Main: останавливаю ${MAIN_STOP[*]} (моторы и лидар)"
    rpi "$HIL_MAIN_HOST" stop "${MAIN_STOP[@]}" || die "Main: не остановились ${MAIN_STOP[*]} — HIL не включён, замок стоит; разобраться и hil.sh off"
    log "Vision: останавливаю ${VISION_STOP[*]}"
    rpi "$HIL_VISION_HOST" stop "${VISION_STOP[@]}" || die "Vision: не остановились ${VISION_STOP[*]}; hil.sh off"
    if [ "$HIL_SIM_VISION" = true ] || [ "$HIL_SIM_CEILING_CAMERA" = true ]; then
        # Образы — по боевым контейнерам, до пересоздания под HIL (#5325): узлы зрения (#5801) и ceiling-camera (#5877).
        rpi "$HIL_VISION_HOST" pin "$HIL_VISION_DIR" "$HIL_REMOTE_DIR/vision.images.yaml" "$who" \
            || die "Vision: образы не закреплены; hil.sh off"
    fi
    if [ "$HIL_SIM_VISION" = true ]; then
        # Боевая галерея лиц — пока её никто не пишет.
        vision_snapshot_faces || die "Vision: отпечаток боевой галереи лиц не снят — зрение на кадре сима не включаю; hil.sh off"
        log "Vision: боевая галерея лиц до on — $(rsh "$HIL_VISION_HOST" "cat $(q "$VISION_FACES_BEFORE")" || echo '?')"
    fi

    log "Sound: снапшот боевого реестра карт ($HIL_PROD_TOOLS_DB, только чтение) → $HIL_MAPS_SNAPSHOT"
    sound_snapshot_maps || die "Sound: снапшот боевого maps не снят — реестр не переключаю; hil.sh off"
    log "Sound: ${SOUND_SWITCH[*]} → реестр карт и точек $HIL_WAYPOINT_DB (остальная память боевая)"
    rpi "$HIL_SOUND_HOST" pin "$HIL_SOUND_DIR" "$HIL_REMOTE_DIR/sound.images.yaml" "$who" \
        || die "Sound: образы не закреплены; hil.sh off"
    rsh "$HIL_SOUND_HOST" "cd $(q "$HIL_SOUND_DIR") && HIL_WAYPOINT_DB=$(q "$HIL_WAYPOINT_DB") docker compose -f docker-compose.yaml -f $(q "$HIL_REMOTE_DIR/sound.images.yaml") -f $(q "$HIL_REMOTE_DIR/sound.hil.yaml") up -d --no-deps --pull never ${SOUND_SWITCH[*]}" \
        || die "Sound: пересоздание ${SOUND_SWITCH[*]} с HIL-реестром не прошло; hil.sh off"
    local wpdb
    wpdb=$(rpi "$HIL_SOUND_HOST" env "${SOUND_SWITCH[0]}" WAYPOINT_DB_PATH)
    [ "$wpdb" = "$HIL_WAYPOINT_DB" ] \
        || die "Sound: у ${SOUND_SWITCH[0]} WAYPOINT_DB_PATH='$wpdb', ждали '$HIL_WAYPOINT_DB' — реестр боевой; hil.sh off"
    case "$(rpi "$HIL_SOUND_HOST" state "${SOUND_SWITCH[@]}")" in
        *" running "*) ;;
        *) die "Sound: ${SOUND_SWITCH[*]} не работает после пересоздания; hil.sh off" ;;
    esac

    log "Main: ${contour[*]} → USE_SIM_TIME=true, карта $HIL_MAPS_DIR ($HIL_RTABMAP_MODE)"
    rsh "$HIL_MAIN_HOST" "mkdir -p $(q "$HIL_MAPS_DIR")"
    rpi "$HIL_MAIN_HOST" pin "$HIL_MAIN_DIR" "$HIL_REMOTE_DIR/main.images.yaml" "$who"
    main_sim_up "${contour[@]}" || die "Main: пересоздание с sim time не прошло; hil.sh off"
    check_candidate_up "${contour[@]}"

    # Перед стартом Gazebo: контроллер робота точно не работает.
    local st
    st=$(rpi "$HIL_MAIN_HOST" state ros2-control)
    case "$st" in
        *" running "*) die "ros2-control снова работает ($st) — Gazebo не поднимаю; hil.sh off" ;;
    esac

    # До compose up: копия — штатный Depot (runvideo, M1, R7) или expect=depot.
    # Гейт обязателен и при потере overlay (#4694). Polygon без env — молчит.
    _depot_compose=$(mktemp)
    if ! rsh "$HIL_SANDBOX_HOST" "cat $(q "$HIL_SANDBOX_REPO/docker/sim/compose.hil.yaml")" >"$_depot_compose"; then
        rm -f "$_depot_compose"
        die "WORLD_MISMATCH: compose.hil.yaml не прочитан, Gazebo не поднимаю"
    fi
    if sim_on_must_check_depot "${HIL_EXPECT_WORLD:-}" "$_depot_compose"; then
        export HIL_EXPECT_WORLD=depot
        log "мир: копия Compose — Depot, проверка обязательна до первой цели"
    elif [ -n "${HIL_EXPECT_WORLD:-}" ] && [ "${HIL_EXPECT_WORLD}" != depot ]; then
        rm -f "$_depot_compose"
        die "WORLD_MISMATCH: HIL_EXPECT_WORLD=${HIL_EXPECT_WORLD} (только depot или пусто)"
    fi
    if [ -n "${HIL_WORLD_CHECK_DIR:-}" ]; then
        mkdir -p "$HIL_WORLD_CHECK_DIR"
        cp "$_depot_compose" "$HIL_WORLD_CHECK_DIR/compose.hil.yaml"
        printf '%s\n' "$HIL_SANDBOX_REPO" >"$HIL_WORLD_CHECK_DIR/compose_dir.txt"
    fi
    rm -f "$_depot_compose"

    log "песочница: поднимаю ${SIM_SERVICES[*]} (мир $HIL_SIM_WORLD)"
    if [ "$HIL_SIM_CAMERA" = true ]; then
        log "камера сима включена: ${HIL_SIM_CAMERA_WIDTH}x${HIL_SIM_CAMERA_HEIGHT}, $HIL_SIM_CAMERA_HZ кадров в секунду, JPEG $HIL_SIM_CAMERA_QUALITY → /camera/camera/color/image_raw/compressed"
    fi
    if [ "$HIL_SIM_STAGE" = true ]; then
        # Каталог создаётся заранее и от пользователя песочницы: иначе его создал бы docker от root.
        rsh "$HIL_SANDBOX_HOST" "mkdir -p $(q "$HIL_SIM_STAGE_DIR")" \
            || die "песочница: не создан каталог кадров съёмки $HIL_SIM_STAGE_DIR"
        log "съёмка включена: камера за роботом ${HIL_SIM_STAGE_WIDTH}x${HIL_SIM_STAGE_HEIGHT}, $HIL_SIM_STAGE_HZ кадров в секунду → $HIL_SANDBOX_HOST:$HIL_SIM_STAGE_DIR/frames/chase"
    fi
    if ! sim_compose up -d --no-build "${SIM_SERVICES[@]}"; then
        # #5138, второй заход: compose завис на Creating — контейнер создан и не стартовал.
        # Это не «compose up не прошёл»: причина своя, контейнер down не снимает.
        _up_gz=$(sim_gazebo_state)
        case "$_up_gz" in
            created* | Created*)
                die "песочница: gazebo создан и не стартовал (compose завис на Creating, состояние $_up_gz); робот без моторов" ;;
            *)
                die "песочница: compose up не прошёл (gazebo: $_up_gz); робот без моторов" ;;
        esac
    fi

    log "жду ровно один /controller_manager и по одному подписчику $CMD_VEL_DRIVE и $CMD_VEL_UNSTAMPED (§5.1), до $HIL_WAIT_CM_S с"
    local deadline=$(( $(date +%s) + HIL_WAIT_CM_S )) cm gz subs stampers
    while :; do
        gz=$(sim_gazebo_state)
        case "$gz" in
            running*) ;;
            created* | Created*)
                die "контейнер gazebo не стартовал ($gz): пробы контроллера не было" ;;
            *)
                rsh "$HIL_SANDBOX_HOST" "docker logs --tail 30 $(q "$HIL_SIM_PREFIX-gazebo")" || true
                die "gazebo не работает ($gz): сторож отказал или Gazebo упал — см. лог выше" ;;
        esac
        cm=$(sim_cm_count)
        if [ "$cm" = timeout ]; then
            # #5138: контейнер жив, единственная проба не ответила. Цикл не ждёт её до конца.
            sim_gate_evidence
            die "контейнер gazebo жив, проба контроллера не ответила за ${HIL_PROBE_TIMEOUT_S} с"
        fi
        st=$(rpi "$HIL_MAIN_HOST" state ros2-control)
        case "$st" in
            *" running "*) sim_down; die "ros2-control робота работает ($st) — Gazebo погашен; hil.sh off" ;;
        esac
        if [ "$cm" = 1 ]; then
            # §5.1: один подписчик команд контроллера (Gazebo); два — ещё слушает ros2-control робота.
            subs=$(sim_topic_subs "$CMD_VEL_DRIVE")
            stampers=
            if [ "$subs" = timeout ]; then
                sim_gate_evidence
                die "контейнер gazebo жив, проба подписчиков $CMD_VEL_DRIVE не ответила за ${HIL_PROBE_TIMEOUT_S} с"
            fi
            if [ "$subs" != 1 ] && [ "$subs" != 0 ] && [ "$subs" != - ]; then
                die "$CMD_VEL_DRIVE подписчиков: $subs (ждали 1)"
            fi
            if [ "$subs" = 1 ]; then
                # Выход twist_mux слушает ровно один штамповщик twist_stamper (контейнер twist-mux робота).
                stampers=$(sim_topic_subs "$CMD_VEL_UNSTAMPED")
                if [ "$stampers" = 1 ]; then
                    log "✅ /controller_manager ровно один, $CMD_VEL_DRIVE подписчиков: 1, $CMD_VEL_UNSTAMPED подписчиков: 1 (twist_stamper), ros2-control робота: ${st#ros2-control }"
                    break
                fi
                if [ "$stampers" = timeout ]; then
                    sim_gate_evidence
                    die "контейнер gazebo жив, проба подписчиков $CMD_VEL_UNSTAMPED не ответила за ${HIL_PROBE_TIMEOUT_S} с"
                fi
                if [ "$stampers" != 0 ] && [ "$stampers" != - ]; then
                    die "$CMD_VEL_UNSTAMPED подписчиков: $stampers (ждали 1 — штамповщик twist_stamper)"
                fi
            fi
        elif [ "$cm" != 0 ] && [ "$cm" != - ]; then
            die "/controller_manager в графе: $cm (ждали 1)"
        fi
        if [ "$(date +%s)" -ge "$deadline" ]; then
            if [ "$cm" = 1 ]; then
                sim_gate_evidence
                if [ "$subs" = 1 ]; then
                    die "за $HIL_WAIT_CM_S с у $CMD_VEL_UNSTAMPED не ровно 1 подписчик (сейчас ${stampers:--}): штамповщик twist_stamper робота не слушает выход twist_mux — команды до сима не дойдут"
                fi
                die "за $HIL_WAIT_CM_S с у $CMD_VEL_DRIVE не ровно 1 подписчик (сейчас ${subs:--})"
            fi
            # #5138: сырьё и причина — пока контейнер жив. sim_down после, иначе логи уже не снять.
            _cm_inspect=$(rsh "$HIL_SANDBOX_HOST" "docker inspect -f 'Status={{.State.Status}} RestartCount={{.RestartCount}} StartedAt={{.State.StartedAt}} ExitCode={{.State.ExitCode}}' $(q "$HIL_SIM_PREFIX-gazebo")" 2>/dev/null | grep . || true)
            _cm_topics=$(sim_exec_bounded "$HIL_SIM_PREFIX-gazebo" "$SIM_TOOL ros2 topic list 2>/dev/null" || true)
            sim_gate_evidence
            die "$(sim_cm_timeout_cause "${_cm_inspect:-}" "${_cm_topics:-}")"
        fi
        sleep 5
    done
    sim_controllers_gate
    # Гейт до «HIL включён» / первой цели. Обязательность решает код, не case в shell:
    # HIL_EXPECT_WORLD=depot (штатный сценарий сам его выставляет) или точный
    # world:=/sim_video/world.sdf. Обычный polygon без переменной и world.sdf.old — молчит (#4694).
    _depot_args=$(rsh "$HIL_SANDBOX_HOST" "docker inspect -f '{{join .Args \" \"}}' $(q "$HIL_SIM_PREFIX-gazebo")" 2>/dev/null || true)
    if sim_world_gate_required "${HIL_EXPECT_WORLD:-}" "$_depot_args"; then
        sim_check_expect_world depot
    fi
    if [ "$HIL_SIM_VISION" = true ]; then
        vision_sim_up
    fi
    if [ "$HIL_SIM_CEILING_CAMERA" = true ]; then
        vision_ceiling_up
    fi
    if [ "$HIL_CEILING_RELOC" = true ]; then
        main_reloc_up
    fi
    if [ "$HIL_VOICE_E2E" = true ]; then
        voice_e2e_on
    fi
    log "HIL включён. Сторож в gazebo следит дальше (docker logs $HIL_SIM_PREFIX-gazebo | grep hil-guard)."
    cmd_status
}

# restart: пересоздать сервисы контура в работающем HIL — «рестарт стека» прогона здания (#4468). Карта — из
# замка (maps=), не из окружения: другой каталог открыл бы чужую базу. Режим rtabmap — HIL_RTABMAP_MODE
# (localization: mapping стирает базу на старте, --delete_db_on_start). Сначала docker stop --time
# HIL_RESTART_STOP_S: rtabmap дописывает базу на остановке, обрыв через 10 с по умолчанию оставил бы её неполной.
cmd_restart() {
    [ "$#" -gt 0 ] || die "restart: какие сервисы? из ${MAIN_SIM_TIME[*]}"
    local s lock
    for s in "$@"; do
        case " ${MAIN_SIM_TIME[*]} $MAIN_RELOC " in
            *" $s "*) ;;
            *) die "restart: '$s' не из контура HIL (${MAIN_SIM_TIME[*]}; в сеансе с HIL_CEILING_RELOC=true — ещё $MAIN_RELOC)" ;;
        esac
    done
    case " $* " in
        *" rtabmap "*)
            [ "$HIL_RTABMAP_MODE" != mapping ] \
                || die "restart rtabmap в mapping сотрёт карту HIL (--delete_db_on_start); рестарт стека — HIL_RTABMAP_MODE=localization" ;;
    esac
    check_net
    lock=$(rsh "$HIL_MAIN_HOST" "cat $(q "$HIL_LOCK") 2>/dev/null" || true)
    case "$lock" in
        "HIL on since "*) ;;
        *) die "restart: HIL не включён (на $HIL_MAIN_HOST нет замка $HIL_LOCK) — сначала hil.sh on" ;;
    esac
    case " $* " in
        *" $MAIN_RELOC "*)
            reloc_marked "$lock" \
                || die "restart $MAIN_RELOC: сеанс без перелокализации (её включает on с HIL_CEILING_RELOC=true) — контейнер боевой, стенд его не трогает"
            reloc_join ;;
    esac
    HIL_MAPS_DIR=$(printf '%s\n' "$lock" | sed -n 's/.* maps=\([^ ]*\).*/\1/p' | head -n 1)
    [ -n "$HIL_MAPS_DIR" ] || die "restart: в замке нет maps= — каталог карты HIL не известен"
    HIL_CANDIDATE_IMAGES=$(lock_candidates "$lock")
    check_hil_paths
    rsh "$HIL_MAIN_HOST" "test -f $(q "$HIL_REMOTE_DIR/main.images.yaml")" \
        || die "restart: нет $HIL_REMOTE_DIR/main.images.yaml (образы закрепляет on) — hil.sh off и on"
    push_helpers
    log "Main: restart $* — stop (до $HIL_RESTART_STOP_S с), up: карта $HIL_MAPS_DIR, rtabmap $HIL_RTABMAP_MODE"
    rsh "$HIL_MAIN_HOST" "docker stop --time $(q "$HIL_RESTART_STOP_S") $*" >/dev/null || die "Main: docker stop $* не прошёл"
    main_sim_up --force-recreate "$@" || die "Main: пересоздание $* не прошло; hil.sh status"
    check_candidate_up "$@"
    rpi "$HIL_MAIN_HOST" state "$@"
}

# Готовность одного контейнера словом кода (off_ready.py --readiness).
# Пустой/битый inspect — starting, не healthy: молчание docker не выдаём за готовность.
svc_ready_word() {  # svc_ready_word <host> <контейнер>
    local raw word
    raw=$(rpi "$1" health "$2" 2>/dev/null) || raw=""
    word=$(printf '%s\n' "$raw" | "$HIL_PY" -X utf8 "$(pypath "$HERE/checks/off_ready.py")" --readiness --inspect - 2>/dev/null) || word=""
    case "$word" in
        healthy|unhealthy|starting|none|absent) printf '%s' "$word" ;;
        *) printf '%s' starting ;;
    esac
}

# off ждёт готовности: свежий Health.Status этого запуска, окно HIL_OFF_READY_S.
# Пишет в OFF_READY_FAIL строки «имя<TAB>причина». Пусто — каждый сервис с HEALTHCHECK
# вышел в healthy (или HEALTHCHECK нет и контейнер running). starting на границе окна —
# ещё не готовность: последняя проба допишет fail. Не работает и до on (warn кода) — в OFF_READY_WARN
# тем же видом: замок это не держит, но готовность печатается честно (#6302).
# set -- здесь нельзя: затрёт позиционные параметры off.
off_wait_ready() {  # off_wait_ready <момент возврата RFC3339>
    local returned="$1" deadline now host name line reason waiting names
    OFF_READY_FAIL=""
    OFF_READY_WARN=""
    deadline=$(( $(date +%s) + HIL_OFF_READY_S ))
    while :; do
        now=$(date -u +%Y-%m-%dT%H:%M:%SZ)
        OFF_READY_FAIL=""
        OFF_READY_WARN=""
        waiting=0
        for host in "$HIL_MAIN_HOST" "$HIL_VISION_HOST" "$HIL_SOUND_HOST"; do
            case "$host" in
                "$HIL_MAIN_HOST") names="${MAIN_STOP[*]} ${MAIN_SIM_TIME[*]}" ;;
                "$HIL_VISION_HOST") names="${VISION_STOP[*]}" ;;
                *) names="${SOUND_SWITCH[*]}" ;;
            esac
            for name in $names; do
                line=$(off_ready_one "$host" "$name" "$returned" "$now") || true
                case "$line" in
                    wait) waiting=1 ;;
                    fail*|unknown*)
                        reason=${line#*$'\t'}
                        OFF_READY_FAIL="${OFF_READY_FAIL}${name}"$'\t'"${reason}"$'\n' ;;
                    warn$'\t'*)
                        reason=${line#*$'\t'}
                        OFF_READY_WARN="${OFF_READY_WARN}${name}"$'\t'"${reason}"$'\n' ;;
                esac
            done
        done
        [ "$waiting" = 1 ] || return 0
        [ "$(date +%s)" -ge "$deadline" ] && return 0
        sleep "$HIL_OFF_READY_POLL_S"
    done
}

# Поле готовности из OFF_READY_FAIL (его пишет off_wait_ready). Нет строки — none:
# сервис без HEALTHCHECK, либо свежий healthy (оба для svc_verdict — ok при running).
# Слово healthy без пробы не печатаем: это была бы ложь (ADR-0018).
off_fail_ready_of() {  # off_fail_ready_of <имя>
    local name="$1" row ready
    row=$(printf '%s\n' "$OFF_READY_FAIL" "${OFF_READY_WARN:-}" | awk -F '\t' -v n="$name" '$1 == n { print; exit }')
    if [ -z "$row" ]; then
        # Нет строки FAIL. С HEALTHCHECK и свежим healthy модуль сказал ready —
        # печатаем healthy. Без HEALTHCHECK (до on none) — none. Не угадываем.
        case "$(pre_ready_of "$name")" in
            healthy) printf '%s' healthy ;;
            *) printf '%s' none ;;
        esac
        return 0
    fi
    ready=$(printf '%s\n' "$row" | sed -n 's|.*/\([a-z]*\); healthcheck:.*|\1|p')
    case "$ready" in
        healthy|unhealthy|starting|none|absent) printf '%s' "$ready" ;;
        *) printf '%s' unhealthy ;;
    esac
}

off_fail_reason_of() {  # off_fail_reason_of <имя> <статус> <готовность>
    local name="$1" st="$2" ready="$3" row reason prior
    row=$(printf '%s\n' "$OFF_READY_FAIL" | awk -F '\t' -v n="$name" '$1 == n { sub(/^[^\t]*\t/, ""); print; exit }')
    prior=$(pre_field_of "$name")
    if [ -n "$row" ]; then
        printf '%s' "$row"
        return 0
    fi
    reason="до on было: ${prior}, после off — ${st}/${ready}"
    printf '%s' "$reason"
}

# Одна проба: stdout — ready | warn | wait | fail<TAB>причина | unknown<TAB>причина.
off_ready_one() {  # off_ready_one <host> <контейнер> <returned-at> <now>
    local host="$1" name="$2" returned="$3" now="$4" raw before
    raw=$(rpi "$host" health "$name" 2>/dev/null) || raw=""
    before=$(pre_field_of "$name")
    printf '%s\n' "$raw" | "$HIL_PY" -X utf8 "$(pypath "$HERE/checks/off_ready.py")" \
        --inspect - --before "$before" --returned-at "$returned" --now "$now" \
        | awk 'NR==1 { w=$0; next } { printf "%s\t%s\n", w, $0; found=1 } END { if (!found) print w }'
}

# Образы для возврата из HIL (#5325). Их закрепляет on — по боевым контейнерам, до пересоздания под HIL, и
# первой строкой файла пишет строку замка. Здесь файл берётся как есть, если пометка — нынешний замок.
# Закреплять заново по тому, что стоит сейчас, нельзя: стоят HIL-контейнеры, и сеанс с подменой образа
# (HIL_NAV2TUNE_COMPOSE с image:) «вернул» бы подменённый образ вместо боевого (HIL 09.12.2026: off упал на
# «No such image», робот остался наполовину в HIL). Пометки нет или она от другого сеанса (off без on,
# перезагрузка платы стёрла файл) — закрепление по тому, что стоит, как раньше.
off_pin() {  # off_pin <host> <каталог compose> <файл>
    local lock note
    lock=$(rsh "$HIL_MAIN_HOST" "cat $(q "$HIL_LOCK") 2>/dev/null" || true)
    note=$(rsh "$1" "sed -n '1s/^# hil-lock: //p' $(q "$3") 2>/dev/null" || true)
    if [ -n "$lock" ] && [ "$note" = "$lock" ]; then
        log "    образы — из закрепления on ($3)"
        return 0
    fi
    rpi "$1" pin "$2" "$3"
}

# Раздутые роутеры zenoh — после возврата робота и снятия замка (#5242). Каждый узел, который появился и
# исчез за сеанс, оставил в каждом роутере 200–300 КиБ; у лимита 128 МиБ ядро убивает роутер посреди следующего
# сеанса. Здесь робот стоит, и перезапуск обходится несколькими секундами связи между платами.
# Возврат робота важнее: плата не ответила или роутер не поднялся — строка ⚠️, код возврата off не меняется.
off_restart_routers() {
    case "$HIL_ROUTER_RESTART_MIB" in
        0) log "роутеры zenoh не трогаю (HIL_ROUTER_RESTART_MIB=0)"; return 0 ;;
        "" | *[!0-9]*)
            log "⚠️  HIL_ROUTER_RESTART_MIB='$HIL_ROUTER_RESTART_MIB' — не целое число МиБ, роутеры zenoh не трогаю"
            return 0
            ;;
    esac
    local host out
    for host in "$HIL_MAIN_HOST" "$HIL_VISION_HOST" "$HIL_SOUND_HOST"; do
        if out=$(rsh "$host" "bash $(q "$ROUTER_RESTART") --threshold-mib $(q "$HIL_ROUTER_RESTART_MIB")" 2>&1); then
            log "$host: ${out//$'\n'/; }"
        else
            log "⚠️  $host: роутер zenoh не перезапущен или не поднялся — проверь руками (${out//$'\n'/; })"
        fi
    done
    return 0
}

cmd_off() {
    check_hil_off_owner
    check_net
    check_hil_registry
    local host
    for host in "$HIL_MAIN_HOST" "$HIL_VISION_HOST" "$HIL_SOUND_HOST" "$HIL_SANDBOX_HOST"; do
        rsh "$host" true || die "нет ssh до $host"
    done
    resolve_robot_id
    local lock
    lock=$(rsh "$HIL_MAIN_HOST" "cat $(q "$HIL_LOCK") 2>/dev/null" || true)
    voice_e2e_off_own "$lock"
    e2e_guard warn
    # Кандидатов off не поднимает (#5896): их образы не нужны и оверлею стенда на плате.
    HIL_CANDIDATE_IMAGES=""
    push_helpers
    # Перелокализация (#5896): perception возвращаем и сверяем, только если его пересоздавал стенд.
    if reloc_session "$lock"; then
        reloc_join
    fi
    # Ранний /hil/state (#6904) — гасим первым: после off «стенд включён» консоли не нужен.
    early_state_stop
    # Сначала сим: иначе вернувшийся ros2-control встретит второй /controller_manager.
    sim_down
    local gz
    gz=$(sim_gazebo_state)
    case "$gz" in
        absent*) ;;
        *) die "gazebo на песочнице не погас ($gz) — робота не возвращаю" ;;
    esac

    log "Main: возвращаю ${MAIN_SIM_TIME[*]} ${MAIN_STOP[*]} (боевое окружение, те же образы)"
    off_pin "$HIL_MAIN_HOST" "$HIL_MAIN_DIR" "$HIL_REMOTE_DIR/main.images.yaml"
    main_rm_created_sim
    rpi "$HIL_MAIN_HOST" compose "$HIL_MAIN_DIR" -f docker-compose.yaml -f "$HIL_REMOTE_DIR/main.images.yaml" \
        up -d --no-deps --pull never "${MAIN_SIM_TIME[@]}" "${MAIN_STOP[@]}"
    # Зрение на кадре сима (#5801): декодера в боевом compose нет — убираем сами, иначе он останется сиротой и
    # попадёт в закрепление образов. Узлы зрения стенда останавливаем до сверки: после неё боевую галерею
    # снова пишет боевой vision-face. Сеанс без зрения: декодера нет, узлы уже стоят — команды ничего не меняют.
    rsh "$HIL_VISION_HOST" "docker rm -f $(q "$VISION_DECODER")" >/dev/null 2>&1 || true
    local faces=0
    if rsh "$HIL_VISION_HOST" "test -f $(q "$VISION_FACES_BEFORE")"; then
        rpi "$HIL_VISION_HOST" stop "${VISION_SIM[@]}" >/dev/null || log "⚠️  Vision: ${VISION_SIM[*]} не остановились перед сверкой галереи лиц"
    fi
    vision_verify_faces || faces=$?
    log "Vision: возвращаю ${VISION_STOP[*]}"
    off_pin "$HIL_VISION_HOST" "$HIL_VISION_DIR" "$HIL_REMOTE_DIR/vision.images.yaml"
    rpi "$HIL_VISION_HOST" compose "$HIL_VISION_DIR" -f docker-compose.yaml -f "$HIL_REMOTE_DIR/vision.images.yaml" \
        up -d --no-deps --pull never "${VISION_STOP[@]}"
    log "Sound: возвращаю ${SOUND_SWITCH[*]} на боевой реестр карт и точек"
    off_pin "$HIL_SOUND_HOST" "$HIL_SOUND_DIR" "$HIL_REMOTE_DIR/sound.images.yaml"
    rpi "$HIL_SOUND_HOST" compose "$HIL_SOUND_DIR" -f docker-compose.yaml -f "$HIL_REMOTE_DIR/sound.images.yaml" \
        up -d --no-deps --pull never "${SOUND_SWITCH[@]}"

    # Момент возврата — до первой пробы health. Health.Log старше этого момента
    # принадлежит прошлой жизни контейнера и готовностью не считается (#5170).
    local returned_at
    returned_at=$(date -u +%Y-%m-%dT%H:%M:%SZ)

    # Каждый сервис: работает и без sim time. Строк должно прийти ровно столько, сколько сервисов.
    # Нерабочий сервис, который не работал и до on (PRE_STATE), — предупреждение, не провал.
    # Сервис с HEALTHCHECK — ещё и healthy по свежей пробе этого запуска.
    local bad=0 warn=0 line n=0 main_state vision_state sound_state wpdb name st verdict ready
    PRE_STATE=$(rsh "$HIL_MAIN_HOST" "cat $(q "$HIL_PRE_STATE") 2>/dev/null" || true)
    if [ -n "$PRE_STATE" ]; then
        log "состояние до on (из $HIL_MAIN_HOST:$HIL_PRE_STATE):"
        printf '%s
' "$PRE_STATE" | sed 's/^/    до on  /'
    else
        log "⚠️  $HIL_MAIN_HOST:$HIL_PRE_STATE нет (on не доходил до записи?) — готовность до HIL неизвестна, «в боевом режиме» не объявляю"
    fi
    # Окно старта: nav2 (и любой сервис с HEALTHCHECK) должен дать свежий healthy
    # этого запуска. starting внутри окна — ждём; unhealthy — сразу fail, не ждём.
    log "жду готовность (свежий healthcheck этого запуска), до ${HIL_OFF_READY_S} с"
    off_wait_ready "$returned_at"
    main_state=$(rpi "$HIL_MAIN_HOST" state "${MAIN_SIM_TIME[@]}" "${MAIN_STOP[@]}") || bad=1
    vision_state=$(rpi "$HIL_VISION_HOST" state "${VISION_STOP[@]}") || bad=1
    sound_state=$(rpi "$HIL_SOUND_HOST" state "${SOUND_SWITCH[@]}") || bad=1
    wpdb=$(rpi "$HIL_SOUND_HOST" env "${SOUND_SWITCH[0]}" WAYPOINT_DB_PATH) || bad=1
    # check_line <метка> <строка state> <running-проверка: sim|wpdb|none>
    check_line() {
        local label="$1" l="$2" kind="$3"
        read -r name st _ <<<"$l"
        n=$((n + 1))
        ready=$(off_fail_ready_of "$name")
        verdict=$(svc_verdict "$name" "$st" "$ready")
        case "$verdict" in
            ok)
                case "$ready" in
                    none) echo "  $label $l  ready=none" ;;
                    *) echo "  $label $l  ready=healthy" ;;
                esac
                case "$kind" in
                    sim) case "$l" in *" running USE_SIM_TIME=unset" | *" running USE_SIM_TIME=false") ;; *) bad=1 ;; esac ;;
                    wpdb) [ "$wpdb" = unset ] || bad=1 ;;
                esac ;;
            warn)
                warn=$((warn + 1))
                echo "  $label $l  ⚠️  до on было: $(pre_field_of "$name"), не работает и сейчас — не провал off" ;;
            *)
                bad=1
                echo "  $label $l  ❌ $(off_fail_reason_of "$name" "$st" "$ready")" ;;
        esac
    }
    while read -r line; do
        [ -n "$line" ] || continue
        check_line "Sound " "$line WAYPOINT_DB_PATH=$wpdb" wpdb
    done <<<"$sound_state"
    while read -r line; do
        [ -n "$line" ] || continue
        check_line "Main  " "$line" sim
    done <<<"$main_state"
    while read -r line; do
        [ -n "$line" ] || continue
        check_line "Vision" "$line" none
    done <<<"$vision_state"
    [ "$n" -eq $(( ${#MAIN_SIM_TIME[@]} + ${#MAIN_STOP[@]} + ${#VISION_STOP[@]} + ${#SOUND_SWITCH[@]} )) ] || bad=1
    off_check_images || bad=1

    # Сверка реестра — всегда, даже если сервис не вернулся: боевой maps читаем только на чтение.
    local reg=0
    sound_verify_maps || reg=$?
    if [ "$bad" != 0 ]; then
        log "❌ возврат не готов — замок $HIL_LOCK НЕ снимаю"
        printf '%s\n' "$OFF_READY_FAIL" | sed '/^$/d; s/^/    /' >&2 || true
        die "не всё вернулось (см. выше: ❌) — замок $HIL_LOCK оставлен"
    fi
    check_hil_off_owner
    rsh "$HIL_MAIN_HOST" "rm -f -- $(q "$HIL_PRE_STATE")" || true
    rpi "$HIL_MAIN_HOST" lock-release "$HIL_LOCK"
    off_restart_routers
    local tail_note=""
    [ "$warn" = 0 ] || tail_note="; ⚠️  сервисов нерабочих и до on: $warn (см. ⚠️ выше, чинить отдельно)"
    # Галерея лиц (#5801): 2 — сеанс без зрения, сверять было нечего; 1 — не сверена; 3 — изменилась.
    case "$faces" in
        0 | 2) ;;
        3) tail_note+=", НО боевая галерея лиц изменилась за HIL (строки выше)" ;;
        *) tail_note+="; ⚠️  боевая галерея лиц НЕ сверена (см. выше)" ;;
    esac
    case "$reg" in
        0) if [ "$faces" = 3 ]; then
               printf '❌ %s\n' "HIL выключен, робот в боевом режиме$tail_note" >&2
               exit 3
           fi
           log "✅ HIL выключен, робот в боевом режиме$tail_note" ;;
        3) printf '❌ %s
' "HIL выключен, робот в боевом режиме$tail_note, НО боевой реестр карт изменился за HIL (diff выше)" >&2
           exit 3 ;;
        *) if [ "$faces" = 3 ]; then
               printf '❌ %s\n' "HIL выключен, робот в боевом режиме$tail_note; ⚠️  боевой реестр карт НЕ сверен (см. выше)" >&2
               exit 3
           fi
           log "✅ HIL выключен, робот в боевом режиме$tail_note; ⚠️  боевой реестр карт НЕ сверен (см. выше)" ;;
    esac
}

# Статус Pi: сначала отличаем «нет ssh» от «нет helper'а», helper доставляем сами (как on/off).
status_pi() {  # status_pi <host> <контейнеры>...
    local host="$1"; shift
    if ! rsh "$host" true 2>/dev/null; then
        echo "  нет ssh до $host"
        return 0
    fi
    if ! rsh "$host" "test -f $(q "$REMOTE_PI")" 2>/dev/null; then
        rput "$host" "$HERE/remote_pi.sh" "$REMOTE_PI" || { echo "  helper не доставлен на $host (ssh есть, rput не удался)"; return 0; }
    fi
    rpi "$host" state "$@" || echo "  helper на $host вернул ошибку (ssh есть)"
}

cmd_status() {
    check_net
    echo "── замок ($HIL_MAIN_HOST:$HIL_LOCK)"
    rsh "$HIL_MAIN_HOST" "cat $(q "$HIL_LOCK") 2>/dev/null || echo нет" || echo "  нет ssh"
    echo "── Main Pi"
    status_pi "$HIL_MAIN_HOST" "${MAIN_STOP[@]}" "${MAIN_SIM_TIME[@]}"
    # Перелокализация (#5896): контейнер стенда или боевой — видно по USE_SIM_TIME, его ставит только оверлей HIL.
    if rsh "$HIL_MAIN_HOST" "test -f $(q "$REMOTE_PI")" 2>/dev/null; then
        echo "  $MAIN_RELOC USE_SIM_TIME=$(rpi "$HIL_MAIN_HOST" env "$MAIN_RELOC" USE_SIM_TIME || echo '?') CEILING_RELOCALIZATION_ENABLED=$(rpi "$HIL_MAIN_HOST" env "$MAIN_RELOC" CEILING_RELOCALIZATION_ENABLED || echo '?') (USE_SIM_TIME=true — контейнер стенда, unset — боевой)"
    fi
    echo "── Vision Pi"
    status_pi "$HIL_VISION_HOST" "${VISION_STOP[@]}"
    # Декодер камеры сима (#5801) есть только в сеансе с HIL_SIM_VISION=true.
    rsh "$HIL_VISION_HOST" "docker ps -a --filter name=^$VISION_DECODER\$ --format '{{.Names}} {{.Status}}'" 2>/dev/null || true
    # Потолочная камера на кадре сима (#5877): sim — контейнер стенда с оверлеем, unset — боевой (usb_cam).
    if rsh "$HIL_VISION_HOST" "test -f $(q "$REMOTE_PI")" 2>/dev/null; then
        echo "  $VISION_CEILING HIL_CEILING_SOURCE=$(rpi "$HIL_VISION_HOST" env "$VISION_CEILING" HIL_CEILING_SOURCE || echo '?') (sim — кадры потолочной камеры сима, unset — usb_cam)"
    fi
    echo "── Sound Pi (реестр карт и точек: WAYPOINT_DB_PATH, unset = боевой)"
    status_pi "$HIL_SOUND_HOST" "${SOUND_SWITCH[@]}"
    if rsh "$HIL_SOUND_HOST" "test -f $(q "$REMOTE_PI")" 2>/dev/null; then
        echo "  WAYPOINT_DB_PATH=$(rpi "$HIL_SOUND_HOST" env "${SOUND_SWITCH[0]}" WAYPOINT_DB_PATH || echo '?')"
    fi
    # Голос (#6053 п.2): true — БД дикторов и фактов e2e (сеанс с HIL_VOICE_E2E=true), false — боевые. Режим живёт в
    # памяти узла: перезапуск voice-assistant посреди HIL возвращает боевые базы — видно здесь.
    echo "  /speaker_id_node e2e_mode=$(voice_param_bool /speaker_id_node e2e_mode 2>/dev/null || echo '?') (true — голосовые базы стенда, false — боевые)"
    echo "── песочница ($HIL_SANDBOX_HOST, проект $HIL_SIM_PROJECT)"
    rsh "$HIL_SANDBOX_HOST" "docker ps -a --filter label=com.docker.compose.project=$(q "$HIL_SIM_PROJECT") --format '{{.Names}} {{.Status}}'" || echo "  нет ssh"
    local gz
    gz=$(sim_gazebo_state)
    case "$gz" in
        running*)
            echo "── /controller_manager в графе (сторож в gazebo): $(sim_cm_count) (норма HIL — 1)"
            echo "── $CMD_VEL_DRIVE подписчиков: $(sim_topic_subs "$CMD_VEL_DRIVE") (норма HIL — 1: контроллер Gazebo)"
            echo "── $CMD_VEL_UNSTAMPED подписчиков: $(sim_topic_subs "$CMD_VEL_UNSTAMPED") (норма HIL — 1: twist_stamper)" ;;
        *) echo "── gazebo: $gz" ;;
    esac
}

# Вердикты кода нужны только on (мир Depot) и off (готовность сервисов): status и restart python не зовут.
case "${1:-}" in
    on | off)
        HIL_PY=$(hil_pick_python) \
            || die "нет рабочего локального python (пробовал: ${HIL_PY:-} python3 python) — вердикты кода checks/*.py не выполнить; задай HIL_PY=<интерпретатор>" ;;
esac
case "${1:-}" in
    on) cmd_on ;;
    off) cmd_off ;;
    status) cmd_status ;;
    restart) shift; cmd_restart "$@" ;;
    *) sed -n '2,8p' "$0"; exit 2 ;;
esac
