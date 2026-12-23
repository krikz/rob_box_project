#!/usr/bin/env bash
# Проверки Vision Pi в первом испытании Lyrical — раздел 4.2 docs/runbooks/lyrical-first-trial.md (#6302).
#
#   bash docker/vision/scripts/trial_checks.sh [--seconds N]
#
# Запускать на Vision Pi (или с ПК: `ssh … 'bash -s' < скрипт`) через 2 минуты после подъёма стека. Только чтение:
# docker ps/inspect/logs, счётчики cgroup и короткие команды ROS через /ros_scripts/ros_tool.sh — клиент роутера платы,
# следа в узлах не оставляет (#6420). Ничего не перезапускает и не пишет.
#
# Строка на каждую проверку раздела 4.2: «[N] что: PASS|WARN|FAIL|INFO — подробности». PASS и FAIL — норма и отказ
# раздела; WARN — не норма, но и не повод к откату; INFO — записать или судить глазами (сцена с человеком и меткой,
# частота IMU, нагрузка). --seconds — окно частот и нагрузки (по умолчанию 10 с); весь прогон — около двух минут.
# Код выхода 1, если есть FAIL, иначе 0.
set -uo pipefail

WINDOW=10
if [ "${1:-}" = "--seconds" ] && [ -n "${2:-}" ]; then
    WINDOW="$2"
elif [ -n "${1:-}" ]; then
    sed -n '2,13p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//' >&2
    exit 2
fi

# Службы зрения (норма — Up, healthy, образ *-lyrical-*) и служебные контейнеры платы.
VISION_SERVICES=(oak-d ceiling-camera led-matrix vision-hailo vision-face)
PLATFORM_SERVICES=(zenoh-router-vision health-agent-vision)
# Поза метки и глубина стерео в её точке расходятся больше — WARN (на роботе 21.12 с меткой верного размера −0,5 %).
TAG_DEPTH_MAX_PERCENT=10
# [11] Плата (#4533): список лишних служб — тот же, по которому их маскирует выкатка (sync_host_files.sh, шаг 13).
# Поданный с ПК в `bash -s` скрипт своего места не знает — список берётся из чекаута платы.
SELF="${BASH_SOURCE[0]:-$HOME/rob_box_project/docker/vision/scripts/trial_checks.sh}"
REPO_ROOT="$(cd "$(dirname "$SELF")/../../.." 2>/dev/null && pwd)"
MASKED_UNITS_FILE="${MASKED_UNITS_FILE:-$REPO_ROOT/host/vision/masked-units.txt}"
BOOT_TRACE_DIR="${BOOT_TRACE_DIR:-/var/log/robbox/boot-trace}"

FAILS=0
verdict() {
    # verdict <N> <что> <PASS|WARN|FAIL|INFO> <подробности>
    printf '[%s] %s: %s — %s\n' "$1" "$2" "$3" "$4"
    if [ "$3" = "FAIL" ]; then
        FAILS=$((FAILS + 1))
    fi
}

# Журнал ТЕКУЩЕГО запуска контейнера. `docker logs` без --since отдаёт и прошлые запуски того же контейнера: стенд HIL
# (scripts/hil/hil.sh on/off) делает stop/start без пересоздания, и строки остановки («process has died», ошибки
# издателя) попадали в проверки как будто они сейчас. Время старта — из docker inspect; не прочиталось — журнал целиком.
logs_this_run() {
    # logs_this_run <контейнер> [<минут>]: с <минут> — только строки не старше стольких минут.
    local since="" recent
    since=$(docker inspect -f '{{.State.StartedAt}}' "$1" 2>/dev/null)
    [[ "$since" =~ ^[0-9]{4}-[0-9]{2}-[0-9]{2}T[0-9:.]+Z$ ]] || since=""
    if [ -n "${2:-}" ]; then
        recent=$(date -u -d "-$2 min" +%Y-%m-%dT%H:%M:%SZ)
        [[ "$since" > "$recent" ]] || since="$recent"
    fi
    docker logs ${since:+--since "$since"} "$1" 2>&1
}

ROS_OUT=""
ROS_RC=0
ros_in() {
    # ros_in <контейнер> <секунды> <команда ROS…>: вывод — в ROS_OUT, код ros_tool.sh — в ROS_RC (без подоболочки,
    # иначе код теряется).
    local container="$1" seconds="$2"
    shift 2
    ROS_OUT=$(docker exec "$container" /ros_scripts/ros_tool.sh -t "$seconds" "$@" 2>&1)
    ROS_RC=$?
}

rate_of() {
    # Последнее «average rate: X» вывода `ros2 topic hz`; пусто — сообщений не было.
    printf '%s\n' "$1" | awk '/average rate:/ {rate = $3} END {if (rate != "") print rate}'
}

in_range() {
    # in_range <число> <от> <до>
    awk -v value="$1" -v low="$2" -v high="$3" 'BEGIN {exit !(value >= low && value <= high)}'
}

no_data_reason() {
    # Почему `ros_tool.sh` не дал данных: нехватка памяти контейнера (код 3) — не отказ темы.
    if [ "${ROS_RC:-0}" = "3" ]; then
        printf 'ros_tool.sh не запустился: мало памяти в контейнере (код 3)'
    else
        printf 'сообщений за %s с нет' "$WINDOW"
    fi
}

check_containers() {
    local name line status health restarts image image_id channel same problems="" warn=""
    local -a commits=() channels=() names=() refs=() ids=() candidate_channels=()
    for name in "${VISION_SERVICES[@]}" "${PLATFORM_SERVICES[@]}"; do
        line=$(docker inspect -f \
            '{{.State.Status}}|{{if .State.Health}}{{.State.Health.Status}}{{else}}none{{end}}|{{.RestartCount}}|{{.Config.Image}}|{{.Image}}' \
            "$name" 2>/dev/null) || line="absent|none|0||"
        IFS='|' read -r status health restarts image image_id <<<"$line"
        if [ "$status" != "running" ]; then
            problems="$problems $name=$status"
            continue
        fi
        case "$health" in
            unhealthy) problems="$problems $name=unhealthy" ;;
            starting) warn="$warn $name=starting" ;;
        esac
        if [ "${restarts:-0}" -gt 3 ]; then
            problems="$problems $name:перезапусков=$restarts"
        elif [ "${restarts:-0}" -ge 2 ]; then
            warn="$warn $name:перезапусков=$restarts"
        fi
        case " ${VISION_SERVICES[*]} " in
            *" $name "*)
                case "$image" in
                    *-lyrical-*)
                        commits+=("${image##*-}")
                        channel="${image%-*}"
                        channels+=("${channel##*-}")  # test | dev: канал пинов набора (с перевода на develop — dev)
                        names+=("$name")
                        refs+=("$image")
                        ids+=("$image_id")
                        ;;
                    *) problems="$problems $name:образ=${image##*:}" ;;
                esac
                ;;
        esac
    done
    # Выкатка с restart_scope=changed (plan_recreate.py --restore-tags) оставляет службе прежний тег, когда под тегом
    # набора тот же образ (тот же ID): 4.2 набора №3 21.12 — ceiling-camera под test-f067df2 при наборе test-3930482.
    # Коммит набора — тот, к тегу которого сводятся все службы зрения: своим тегом или тем же ID образа; кандидаты —
    # коммиты служб, начиная с самого частого.
    local -a candidates=()
    local candidate retagged="" expected_id i
    if [ "${#commits[@]}" -gt 0 ]; then
        mapfile -t candidates < <(printf '%s\n' "${commits[@]}" | sort | uniq -c | sort -rn | awk '{print $2}')
    fi
    for candidate in "${candidates[@]}"; do
        retagged=""
        # Каналы тега набора — у служб на его коммите: набор с develop — dev-<sha>, ветки испытания — test-<sha>.
        # Набор №6 21.12: oak-d под test-3930482 при пинах dev-398f599 — под dev-398f599 тот же образ (#6805 для Main).
        candidate_channels=()
        for i in "${!commits[@]}"; do
            [ "${commits[$i]}" = "$candidate" ] && candidate_channels+=("${channels[$i]}")
        done
        for i in "${!commits[@]}"; do
            [ "${commits[$i]}" != "$candidate" ] || continue
            same=""
            for channel in $(printf '%s\n' "${candidate_channels[@]}" "${channels[$i]}" | awk '!seen[$0]++'); do
                expected_id=$(docker image inspect -f '{{.Id}}' "${refs[$i]%-*-*}-$channel-$candidate" 2>/dev/null)
                if [ -n "$expected_id" ] && [ "$expected_id" = "${ids[$i]}" ]; then
                    same=1
                    break
                fi
            done
            if [ -z "$same" ]; then
                retagged="-"
                break
            fi
            retagged="$retagged ${names[$i]}:${commits[$i]}"
        done
        if [ "$retagged" != "-" ]; then
            for i in "${!commits[@]}"; do
                commits[i]="$candidate"
            done
            break
        fi
    done
    [ "$retagged" != "-" ] || retagged=""
    retagged="${retagged:+; тот же образ под прежним тегом:$retagged}"
    local distinct count
    distinct=$(printf '%s\n' "${commits[@]}" | sort -u | tr '\n' ' ')
    distinct="${distinct% }"
    count=$(printf '%s\n' "${commits[@]}" | sort -u | grep -c .)
    if [ -n "$problems" ]; then
        verdict 1 "контейнеры и образы" FAIL "${problems# }"
    elif [ "$count" -gt 1 ]; then
        verdict 1 "контейнеры и образы" WARN "образы зрения с разных коммитов: ${distinct}${warn:+;$warn}"
    elif [ -n "$warn" ]; then
        verdict 1 "контейнеры и образы" WARN "${warn# }; коммит образов зрения ${distinct}${retagged}"
    else
        verdict 1 "контейнеры и образы" PASS "семь контейнеров running, образы зрения *-lyrical-*-${distinct}${retagged}"
    fi
}

check_oak_frames() {
    local topic rate out errors details="" level=PASS
    for topic in /camera/camera/color/image_raw /camera/camera/depth/image_rect_raw; do
        ros_in oak-d "$WINDOW" ros2 topic hz "$topic"
        out="$ROS_OUT"
        rate=$(rate_of "$out")
        if [ -z "$rate" ]; then
            level=FAIL
            details="$details ${topic##*/camera/}: $(no_data_reason);"
        else
            details="$details ${topic##*/camera/} ${rate} Гц;"
            if ! in_range "$rate" 3.5 6.5 && [ "$level" = PASS ]; then
                level=WARN
            fi
        fi
    done
    errors=$(logs_this_run oak-d 10 | grep -c -E 'X_LINK_ERROR|No devices detected|Device discovery failed')
    if [ "${errors:-0}" -gt 0 ]; then
        level=FAIL
        details="$details в журнале oak-d за 10 мин $errors строк X_LINK_ERROR / «No devices detected»;"
    fi
    details="${details# }"
    verdict 2 "OAK-D: кадры цвета и глубины (норма ≈5 Гц)" "$level" "${details%;}"
}

check_oak_camera_info() {
    local out width height frame
    ros_in oak-d 15 ros2 topic echo --once --no-daemon /camera/camera/color/camera_info
    out="$ROS_OUT"
    width=$(printf '%s\n' "$out" | awk '/^width:/ {print $2; exit}')
    height=$(printf '%s\n' "$out" | awk '/^height:/ {print $2; exit}')
    frame=$(printf '%s\n' "$out" | awk '/^  frame_id:/ {print $2; exit}')
    if [ -z "$width" ]; then
        verdict 3 "OAK-D: размер и кадр" FAIL "camera_info не пришёл за 15 с ($(no_data_reason))"
    elif [ "$width" = 1280 ] && [ "$height" = 720 ] && [ "$frame" = camera_color_optical_frame ]; then
        verdict 3 "OAK-D: размер и кадр" PASS "${width}×${height}, $frame"
    else
        verdict 3 "OAK-D: размер и кадр" FAIL "${width}×${height}, ${frame:-без frame_id} — ждали 1280×720, camera_color_optical_frame"
    fi
}

check_oak_imu() {
    local out rate
    ros_in oak-d "$WINDOW" ros2 topic hz /camera/camera/imu
    out="$ROS_OUT"
    rate=$(rate_of "$out")
    if [ -z "$rate" ]; then
        verdict 4 "OAK-D: IMU" FAIL "$(no_data_reason)"
    else
        verdict 4 "OAK-D: IMU" INFO "$rate Гц — записать (20.12: Lyrical 224,8–232,3, Humble 246,8; Мотору для imu_filter_madgwick)"
    fi
}

check_depth() {
    local out
    ros_in vision-hailo 12 ros2 topic echo --once --no-daemon /perception/observations
    out="$ROS_OUT"
    if ! grep -q '^class_name:' <<< "$out"; then
        verdict 5 "глубина в метрах (человек на 2,0 м)" INFO "наблюдений за 12 с нет — в кадре никого? ($(no_data_reason))"
        return
    fi
    verdict 5 "глубина в метрах (человек на 2,0 м)" INFO "$(printf '%s\n' "$out" | awk '
        /^class_name:/ {c = $2} /^distance_m:/ {d = $2} /^position_valid:/ {v = $2} /^position_status:/ {s = $2}
        END {printf "class_name=%s distance_m=%s position_valid=%s position_status=%s — норма 2,0–2,25 м, ok", c, d, v, s}')"
}

apriltag_placement() {
    # Где детектор и какой кадр он берёт: с #6575 — компонент в контейнере камеры на сыром кадре, до — отдельный
    # процесс на JPEG (драйвер кодировал его всё время ради меток).
    local transport
    ros_in oak-d 10 ros2 param get --no-daemon /apriltag image_transport
    transport=$(printf '%s\n' "$ROS_OUT" | sed -n 's/^String value is: *//p' | tail -n 1)
    case "$transport" in
        raw) printf 'детектор в контейнере камеры, кадр raw (#6575)' ;;
        compressed) printf 'детектор — отдельный процесс на JPEG (набор до #6575)' ;;
        *) printf 'image_transport детектора не прочитан' ;;
    esac
}

check_tag_depth() {
    # Глубина стерео в точке метки против позы метки — два независимых масштаба (#6715: метка 21 оказалась 16 см
    # при 0,119 в конфиге, поза короче глубины на 26 %). Сошлись — глубина в метрах подтверждена без рулетки.
    # tape_check.py смонтирован в vision-hailo из чекаута; до #6703 строки «стерео» в нём нет.
    local stereo worst
    ros_in vision-hailo 30 python3 /scripts/tape_check.py --seconds 8 --classes none
    stereo=$(printf '%s\n' "$ROS_OUT" | grep ' стерео: n=')
    if [ -z "$stereo" ]; then
        verdict 6 "глубина против позы метки" INFO "строки «стерео» нет: tape_check.py в чекауте старше #6703, метка ушла из кадра или в окне нет глубины"
        return
    fi
    worst=$(printf '%s\n' "$stereo" | sed -n 's/.*разница [-+0-9.]* м (\([-+0-9.]*\) %).*/\1/p' \
        | awk '{value = ($1 < 0) ? -$1 : $1; if (value > worst) worst = value} END {if (NR) printf "%.1f", worst}')
    stereo=$(printf '%s\n' "$stereo" | paste -sd ';' - | sed 's/;/; /g')
    if [ -z "$worst" ]; then
        verdict 6 "глубина против позы метки" INFO "$stereo — разницу в процентах не разобрал, судить глазами"
    elif in_range "$worst" 0 "$TAG_DEPTH_MAX_PERCENT"; then
        verdict 6 "глубина против позы метки" PASS "$stereo"
    else
        verdict 6 "глубина против позы метки" WARN "$stereo — расхождение больше ${TAG_DEPTH_MAX_PERCENT} %: неверна глубина или размер метки в конфиге, третий судья — рулетка или лидар (#6715)"
    fi
}

check_apriltag() {
    local out rate placement
    ros_in oak-d "$WINDOW" ros2 topic hz /detections
    out="$ROS_OUT"
    rate=$(rate_of "$out")
    placement=$(apriltag_placement)
    if [ -n "$rate" ]; then
        verdict 6 "AprilTag OAK-D (метка в кадре)" INFO "/detections $rate Гц — id и поза: ros2 topic echo --once /detections; $placement"
        check_tag_depth
    else
        verdict 6 "AprilTag OAK-D (метка в кадре)" INFO "/detections: сообщений нет — без метки в кадре это норма; $placement"
    fi
}

check_ceiling() {
    local out rate errors level details
    ros_in ceiling-camera "$WINDOW" ros2 topic hz /ceiling_camera/image_raw
    out="$ROS_OUT"
    rate=$(rate_of "$out")
    errors=$(logs_this_run ceiling-camera | grep -E 'ERROR|filesystem_error|not found after' \
        | grep -v -i 'calibration file' | tail -n 3 | tr '\n' ' ')
    if [ -z "$rate" ]; then
        level=FAIL
        details="/ceiling_camera/image_raw: $(no_data_reason)"
    elif in_range "$rate" 12 18; then
        level=PASS
        details="/ceiling_camera/image_raw $rate Гц"
    else
        level=WARN
        details="/ceiling_camera/image_raw $rate Гц (норма ≈15)"
    fi
    [[ "$errors" == *"not found after"* ]] && level=FAIL
    verdict 7 "потолочная камера" "$level" "$details${errors:+; журнал: $errors}"
}

check_ceiling_tags() {
    # Метки потолка (#5888, #6760): с детектором узел ceiling_tags_seen издаёт /ceiling_tags/seen не реже раза в 2 с,
    # даже когда меток в кадре нет. Тишина при включённом флаге — детектор упал. Слушает oak-d: у ceiling-camera
    # память занята детектором, лишний процесс ros2 ей ни к чему.
    local flag data ids
    flag=$(docker exec ceiling-camera printenv CEILING_APRILTAG_ENABLED 2>/dev/null)
    if [ "$flag" != "true" ]; then
        verdict 7 "метки потолка" INFO "детектор выключен (CEILING_APRILTAG_ENABLED=${flag:-не задан}) — /ceiling_tags/seen не издаётся"
        return
    fi
    ros_in oak-d "$WINDOW" ros2 topic echo --once /ceiling_tags/seen
    data=$(printf '%s\n' "$ROS_OUT" | sed -n "s/^data: '\(.*\)'\$/\1/p" | head -n 1)
    if [ -z "$data" ]; then
        verdict 7 "метки потолка" FAIL "детектор включён, а /ceiling_tags/seen за ${WINDOW} с молчит — смотри docker logs ceiling-camera (ceiling_tag_feed, ceiling_apriltag, ceiling_tags_seen)"
        return
    fi
    ids=$(printf '%s' "$data" | sed -n 's/.*"ids":\[\([^]]*\)\].*/\1/p')
    if [ -n "$ids" ]; then
        verdict 7 "метки потолка" PASS "/ceiling_tags/seen: в кадре метки $ids"
    else
        verdict 7 "метки потолка" PASS "/ceiling_tags/seen идёт, меток в кадре нет (под меткой потолка будут номера)"
    fi
}

check_hailo() {
    local scan level=PASS details="" name started errors
    if command -v hailortcli >/dev/null 2>&1; then
        scan=$(hailortcli scan 2>&1)
        if grep -q -E '^\[-\] Device' <<< "$scan"; then
            details="hailortcli scan: $(printf '%s\n' "$scan" | grep -E '^\[-\] Device' | head -n 1 | tr -s ' ');"
        else
            level=FAIL
            details="hailortcli scan: устройство не найдено;"
        fi
    else
        details="hailortcli на хосте нет — устройство не проверено;"
        level=WARN
    fi
    for name in vision-hailo vision-face; do
        started=$(logs_this_run "$name" | grep 'Vision Hailo node started' | tail -n 1)
        case "$started" in
            *mode=real*) details="$details $name mode=real;" ;;
            *mode=stub*) level=FAIL; details="$details $name mode=stub;" ;;
            *) level=FAIL; details="$details $name: строки «Vision Hailo node started» нет;" ;;
        esac
        # Счёт, а не grep -q: тот выходит на первой строке, docker logs длинного журнала получает SIGPIPE, и под
        # pipefail найденная ошибка читается как «не нашёл».
        errors=$(logs_this_run "$name" | grep -c -E 'HEF loader failed|No module named .hailo_platform|import hailo_platform')
        if [ "${errors:-0}" -gt 0 ]; then
            level=FAIL
            details="$details $name: ошибка HEF или hailo_platform в журнале;"
        fi
    done
    details="${details# }"
    verdict 8 "Hailo-8" "$level" "${details%;}"
    local out rate
    ros_in vision-hailo "$WINDOW" ros2 topic hz /vision/hailo/events
    out="$ROS_OUT"
    rate=$(rate_of "$out")
    if [ -n "$rate" ]; then
        verdict 8 "события /vision/hailo/events (человек в кадре)" INFO "$rate Гц"
    else
        verdict 8 "события /vision/hailo/events (человек в кадре)" INFO "сообщений нет — в пустой сцене это норма"
    fi
}

check_faces() {
    local recognition encounters died
    recognition=$(logs_this_run vision-face | grep -E 'Узнавание лица (включено|выключено)' | tail -n 1)
    encounters=$(logs_this_run vision-face 10 | grep 'Встреча' | tail -n 2 | sed 's/.*Встреча/Встреча/' | tr '\n' ' ')
    died=$(logs_this_run vision-face 10 | grep -c 'process has died')
    if [ "${died:-0}" -gt 0 ]; then
        verdict 9 "лица" FAIL "в журнале vision-face «process has died»"
    elif [[ "$recognition" == *включено* ]]; then
        verdict 9 "лица" INFO "узнавание включено; последние Встречи за 10 мин: ${encounters:-нет — узнаёт ли знакомого, смотреть глазами}"
    else
        verdict 9 "лица" WARN "узнавание лица не включено: ${recognition:-строки нет}"
    fi
}

check_led() {
    local metrics fps failures spi_device="${SPI_DEVICE:-/dev/spidev0.0}"
    metrics=$(logs_this_run led-matrix 2 | grep 'face.metrics' | tail -n 1)
    # «Failed to open SPI device» печатает библиотека pi5neo (print, не журнал узла) и идёт дальше: драйвер всё равно
    # пишет «LED matrix initialized». С #6584 (PYTHONUNBUFFERED=1) строка попадает в журнал сразу; в наборах до него —
    # только при остановке, поэтому устройство SPI на хосте смотрим отдельно.
    failures=$(logs_this_run led-matrix \
        | grep -E 'Failed to open SPI device|Failed to initialize LED matrix|Error displaying|Running in simulation mode|Matrix not initialized' \
        | tail -n 2 | tr '\n' ' ')
    if [ ! -e "$spi_device" ]; then
        failures="нет $spi_device на хосте${failures:+; $failures}"
    fi
    fps=$(printf '%s\n' "$metrics" | sed -n 's/.* fps=\([0-9.]*\).*/\1/p')
    if [ -n "$failures" ]; then
        verdict 10 "LED-лицо" FAIL "${failures% }"
    elif [ -z "$metrics" ]; then
        verdict 10 "LED-лицо" FAIL "строки face.metrics за 2 мин нет"
    elif in_range "${fps:-0}" 20 40; then
        verdict 10 "LED-лицо" PASS "fps=$fps (норма ≈25); глазами — лицо на матрице, сцены сменяются"
    else
        verdict 10 "LED-лицо" WARN "fps=${fps:-?} (норма ≈25)"
    fi
}

check_host() {
    # [11] Плата (#4533): лишние службы замаскированы (их маскирует выкатка, шаг 13 sync_host_files.sh), запись
    # загрузки robbox-boot-trace включена; время последнего старта — записать: холодный старт Vision после пропажи
    # питания шёл 2–9 минут. Отклонения — WARN: работе стека они не мешают, но холодный старт снова станет долгим.
    if ! command -v systemctl > /dev/null 2>&1; then
        verdict 11 "плата: лишние службы и запись загрузки" INFO "systemctl нет — не плата"
        return
    fi
    local unit state unmasked="" trace boot last level=PASS details
    if [ -f "$MASKED_UNITS_FILE" ]; then
        while read -r unit; do
            state=$(systemctl is-enabled "$unit" 2> /dev/null | head -n 1)
            case "$state" in
                masked | masked-runtime | "" | not-found) ;;
                *) unmasked="$unmasked $unit=$state" ;;
            esac
        done < <(sed -e 's/#.*//' "$MASKED_UNITS_FILE" | awk 'NF {print $1}')
    fi
    trace=$(systemctl is-enabled robbox-boot-trace.service 2> /dev/null | head -n 1)
    boot=$(systemd-analyze 2> /dev/null | head -n 1 | sed -n 's/^Startup finished in //p' | sed 's/[[:space:]]*$//')
    last=$(find "$BOOT_TRACE_DIR" -maxdepth 1 -name '*.csv' 2> /dev/null | sort | tail -n 1)
    details="старт ${boot:-не закончен или не прочитан}; запись загрузки ${trace:-нет}, последняя ${last:+${last##*/}}${last:-—}"
    if [ ! -f "$MASKED_UNITS_FILE" ]; then
        level=WARN
        details="списка лишних служб нет (${MASKED_UNITS_FILE}) — маска не проверена; $details"
    elif [ -n "$unmasked" ]; then
        level=WARN
        details="не замаскированы${unmasked} — sync_host_files.sh --role vision --apply; $details"
    fi
    if [ "$trace" != "enabled" ]; then
        level=WARN
    fi
    verdict 11 "плата: лишние службы и запись загрузки" "$level" "$details"
}

record_transports() {
    # Какие транспорты image_transport объявлены у камер (#6573: цвет и потолок — raw+compressed, глубина —
    # raw+compressedDepth). Лишние темы ничего не кодируют, но висят в графе всех трёх плат.
    local summary
    ros_in oak-d 10 ros2 topic list --no-daemon
    summary=$(printf '%s\n' "$ROS_OUT" | awk '
        function add(base, name, extra) {
            list[base] = list[base] " " name
            seen++
            if (extra) { bad = bad " " base "/" name; n++ }
        }
        $0 == "/camera/camera/color/image_raw" { add("цвет", "raw", 0) }
        $0 == "/camera/camera/depth/image_rect_raw" { add("глубина", "raw", 0) }
        $0 == "/ceiling_camera/image_raw" { add("потолок", "raw", 0) }
        index($0, "/camera/camera/color/image_raw/") == 1 { t = substr($0, 32); add("цвет", t, t != "compressed") }
        index($0, "/camera/camera/depth/image_rect_raw/") == 1 { t = substr($0, 37); add("глубина", t, t != "compressedDepth") }
        index($0, "/ceiling_camera/image_raw/") == 1 { t = substr($0, 27); add("потолок", t, t != "compressed") }
        END {
            if (!seen) { printf "темы камер не прочитаны"; exit }
            split("цвет глубина потолок", order, " ")
            for (i = 1; i <= 3; i++) if (order[i] in list) out = out order[i] ":" list[order[i]] "; "
            printf "%sлишних %d%s", out, n, (n ? " —" bad : "")
        }')
    verdict — "транспорты камер (записать)" INFO "$summary (норма с #6573 — 0)"
}

# Нагрузка — средняя за окно: прирост usage_usec в cgroup контейнера (v2, читается без sudo). Снимок `docker stats` —
# одна секунда, а за минуту покоя такие секунды у vision-face — от 16 до 40 % ядра, окна по 10 с — от 19 до 23 (24.12).
CGROUP_ROOT="${CGROUP_ROOT:-/sys/fs/cgroup}"

cpu_usec() {
    # cpu_usec <cpu.stat>: процессорное время контейнера, мкс; пусто — счётчика нет.
    awk '$1 == "usage_usec" {print $2}' "$1" 2>/dev/null
}

record_load() {
    local name id i from spent after load="" temp
    local -a files=() before=()
    for name in "${VISION_SERVICES[@]}"; do
        id=$(docker inspect -f '{{.Id}}' "$name" 2>/dev/null)
        files+=("$CGROUP_ROOT/system.slice/docker-$id.scope/cpu.stat")
    done
    from=$(date +%s%N)
    for i in "${!files[@]}"; do
        before[i]=$(cpu_usec "${files[i]}")
    done
    sleep "$WINDOW"
    spent=$((($(date +%s%N) - from) / 1000))
    for i in "${!files[@]}"; do
        after=$(cpu_usec "${files[i]}")
        # Счётчик пошёл сначала — контейнер перезапустился в окне: доли нет.
        if [ -n "${before[i]}" ] && [ -n "$after" ] && [ "$after" -ge "${before[i]}" ]; then
            load+="${VISION_SERVICES[i]} $(((after - before[i]) * 100 / spent)) %, "
        else
            load+="${VISION_SERVICES[i]} ?, "
        fi
    done
    temp=$(vcgencmd measure_temp 2>/dev/null || echo 'temp=?')
    verdict — "нагрузка (записать)" INFO \
        "за $WINDOW с, доля ядра: ${load%, }; $temp (oak-d на Humble — 75–81 %; температура ниже 75 °C)"
}

printf 'Vision Pi, первое испытание Lyrical (раздел 4.2), %s, окно hz %s с\n' "$(date -u '+%Y-%m-%d %H:%M:%SZ')" "$WINDOW"
check_containers
check_oak_frames
check_oak_camera_info
check_oak_imu
check_depth
check_apriltag
check_ceiling
check_ceiling_tags
check_hailo
check_faces
check_led
check_host
record_transports
record_load
printf 'Итог: FAIL — %s\n' "$FAILS"
[ "$FAILS" -eq 0 ]
