#!/usr/bin/env bash
# Проверки Sound Pi в первом испытании Lyrical — раздел 4.3 «Образы и службы» docs/runbooks/lyrical-first-trial.md
# (#6302).
#
#   bash ~/rob_box_project/docker/sound/scripts/trial_checks.sh [--distro lyrical|humble] [--min-age-min N]
#   ssh ros2@10.1.1.22 'bash -s -- --distro lyrical' < docker/sound/scripts/trial_checks.sh   # с ПК, чекаут платы старше
#
# Запускать на Sound Pi после подъёма стека. Только чтение: docker ps/inspect/logs/stats, `docker exec … bash -c` без
# ROS, одна пара `ros2 topic list` / `ros2 node list` через /ros_scripts/ros_tool.sh (клиент роутера платы, следа в
# узлах не оставляет, #6420), маркер пака партитур и `df`. Ничего не перезапускает и не пишет, звука и движения нет.
# Строка на проверку: «[N] что: PASS|WARN|FAIL|INFO — подробности». --distro — какой дистрибутив ждём в контейнерах
# (humble — сухой прогон до перевода). --min-age-min — сколько минут должен прожить младший контейнер, чтобы строка 2
# (перезапуски) что-то значила (по умолчанию 10). ROB_BOX_REPO — чекаут платы (по умолчанию ~/rob_box_project),
# SCORES_DIR — каталог пака партитур (по умолчанию /opt/rob_box/scores), SENSOR_HUB_DEVICE — устройство платы датчиков
# на Sound Pi (по умолчанию /dev/sensor_hub). Строки 12 и 13 — для наборов после испытания: состав образа голоса
# (audio_common_msgs из apt, #6408; без pixel_ring, #6407; ядро диалога = пин чекаута) и модель голоса (#3999).
# Код выхода 1, если есть FAIL, иначе 0.
set -uo pipefail

DISTRO=lyrical
MIN_AGE_MIN=10
REPO_DIR="${ROB_BOX_REPO:-$HOME/rob_box_project}"
SCORES="${SCORES_DIR:-/opt/rob_box/scores}"
while [ $# -gt 0 ]; do
    case "$1" in
        --distro) DISTRO="$2"; shift 2 ;;
        --min-age-min) MIN_AGE_MIN="$2"; shift 2 ;;
        *) sed -n '2,17p' "${BASH_SOURCE[0]:-/dev/null}" >&2; exit 2 ;;
    esac
done

# Одиннадцать контейнеров Sound (раздел 4.3, строка 1). У promtail-sound проверки здоровья нет.
CONTAINERS=(zenoh-router-sound supercollider voice-assistant avatar-supervisor avatar-arbiter telegram-bot sensor-bridge
    cadvisor-sound health-agent-sound health-alert promtail-sound)
# Контейнеры на образах набора с дистрибутивом в теге: voice-assistant, supervisor (×2), telegram-bot (×3), perception.
DISTRO_IMAGES=(voice-assistant avatar-supervisor avatar-arbiter telegram-bot health-agent-sound health-alert sensor-bridge)
ROS_CONTAINERS=(voice-assistant avatar-supervisor avatar-arbiter telegram-bot sensor-bridge)

# Скрипт идёт из stdin (`bash -s`): ни одна команда docker не должна читать его продолжение.
docker() {
    command docker "$@" </dev/null
}

FAILS=0
verdict() {
    printf '[%s] %s: %s — %s\n' "$1" "$2" "$3" "$4"
    if [ "$3" = "FAIL" ]; then
        FAILS=$((FAILS + 1))
    fi
}

now_s=$(date -u +%s)
age_min() {
    # Минуты с момента старта контейнера (StartedAt в RFC 3339).
    local started
    started=$(docker inspect -f '{{.State.StartedAt}}' "$1" 2>/dev/null) || { echo -1; return; }
    echo $(((now_s - $(date -u -d "$started" +%s)) / 60))
}

# Журнал контейнера читается один раз. Не `docker logs | grep -q`: под pipefail ранний выход grep даёт SIGPIPE
# писателю, и найденная строка выглядела бы ненайденной.
declare -A LOGS=()
load_logs() {
    local name
    for name in "$@"; do
        LOGS[$name]=$(docker logs --timestamps "$name" 2>&1)
    done
}

log_count() {
    # log_count <контейнер> <шаблон grep -E>: сколько строк журнала подходит.
    grep -c -E -- "$2" <<<"${LOGS[$1]:-}"
}

log_has() {
    [ "$(log_count "$1" "$2")" -gt 0 ]
}

check_containers() {
    local name line status health restarts image image_id problems="" warn="" humble="" age youngest=100000
    local -a commits=() names=() refs=() ids=()
    for name in "${CONTAINERS[@]}"; do
        line=$(docker inspect -f \
            '{{.State.Status}}|{{if .State.Health}}{{.State.Health.Status}}{{else}}none{{end}}|{{.RestartCount}}|{{.Config.Image}}|{{.Image}}' \
            "$name" 2>/dev/null) || line="absent|none|0||"
        IFS='|' read -r status health restarts image image_id <<<"$line"
        if [ "$status" != "running" ]; then
            problems="$problems $name=$status"
            continue
        fi
        age=$(age_min "$name")
        if [ "$age" -lt "$youngest" ]; then
            youngest=$age
        fi
        case "$health" in
            unhealthy) problems="$problems $name=unhealthy" ;;
            starting)
                if [ "$age" -ge 3 ]; then
                    problems="$problems $name=starting(${age}мин)"
                else
                    warn="$warn $name=starting"
                fi
                ;;
            none)
                [ "$name" = promtail-sound ] || problems="$problems $name:нет_проверки_здоровья"
                ;;
        esac
        case " ${DISTRO_IMAGES[*]} " in
            *" $name "*)
                case "$image" in
                    *-"$DISTRO"-*)
                        commits+=("${image##*-}")
                        names+=("$name")
                        refs+=("$image")
                        ids+=("$image_id")
                        ;;
                    *-humble-*) humble="$humble $name=${image##*:}" ;;
                    *) problems="$problems $name:образ=${image##*:}" ;;
                esac
                ;;
        esac
    done
    if [ -n "$humble" ]; then
        problems="$problems образ_humble:$humble"
    fi
    # Выкатка с restart_scope=changed (plan_recreate.py --restore-tags) оставляет службе прежний тег, когда под тегом
    # набора тот же образ (тот же ID) — как у Main и Vision в наборе №3 21.12. Коммит набора — тот, к тегу которого
    # сводятся все службы: своим тегом или тем же ID образа; кандидаты — коммиты служб, начиная с самого частого.
    local -a candidates=()
    local candidate retagged="" expected_id i
    if [ "${#commits[@]}" -gt 0 ]; then
        mapfile -t candidates < <(printf '%s\n' "${commits[@]}" | sort | uniq -c | sort -rn | awk '{print $2}')
    fi
    for candidate in "${candidates[@]}"; do
        retagged=""
        for i in "${!commits[@]}"; do
            [ "${commits[$i]}" != "$candidate" ] || continue
            expected_id=$(docker image inspect -f '{{.Id}}' "${refs[$i]%-*}-$candidate" 2>/dev/null)
            if [ -z "$expected_id" ] || [ "$expected_id" != "${ids[$i]}" ]; then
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
    local distinct count supercollider
    distinct=$(printf '%s\n' "${commits[@]}" | sort -u | tr '\n' ' ')
    distinct="${distinct% }"
    count=$(printf '%s\n' "${commits[@]}" | sort -u | grep -c .)
    supercollider=$(docker inspect -f '{{.Config.Image}}' supercollider 2>/dev/null)
    if [ -n "$problems" ]; then
        verdict 1 "контейнеры и образы" FAIL "${problems# }"
    elif [ "$count" -gt 1 ]; then
        verdict 1 "контейнеры и образы" FAIL "образы Sound с разных коммитов: $distinct"
    elif [ -n "$warn" ]; then
        verdict 1 "контейнеры и образы" WARN "${warn# } (моложе 3 мин) — повторить; коммит образов $distinct$retagged"
    else
        verdict 1 "контейнеры и образы" PASS \
            "11 running, 10 healthy; образы *-${DISTRO}-*-${distinct}; supercollider ${supercollider##*:}$retagged"
    fi
    YOUNGEST_MIN=$youngest
}

check_restarts() {
    local name line restarts oom bad="" mem
    for name in "${CONTAINERS[@]}"; do
        line=$(docker inspect -f '{{.RestartCount}} {{.State.OOMKilled}}' "$name" 2>/dev/null) || continue
        read -r restarts oom <<<"$line"
        if [ "$restarts" != 0 ] || [ "$oom" != false ]; then
            bad="$bad $name:$restarts/$oom"
        fi
    done
    mem=$(docker stats --no-stream --format '{{.Name}}={{.MemUsage}}' sensor-bridge health-alert health-agent-sound 2>/dev/null \
        | sed 's/ //g' | tr '\n' ' ')
    if [ -n "$bad" ]; then
        verdict 2 "перезапуски и OOM" FAIL "${bad# } (перезапусков/OOMKilled); память: ${mem% }"
    elif [ "${YOUNGEST_MIN:-0}" -lt "$MIN_AGE_MIN" ]; then
        verdict 2 "перезапуски и OOM" INFO "пока 0/false у всех, но младшему контейнеру ${YOUNGEST_MIN} мин < $MIN_AGE_MIN — повторить; память: ${mem% }"
    else
        verdict 2 "перезапуски и OOM" PASS "0/false у всех (младшему ${YOUNGEST_MIN} мин); память: ${mem% }"
    fi
}

check_versions() {
    local name line lines="" distinct
    for name in "${ROS_CONTAINERS[@]}"; do
        # shellcheck disable=SC2016  # переменные раскрывает bash в контейнере, не здесь
        line=$(docker exec "$name" bash -c \
            'echo "$ROS_DISTRO $RMW_IMPLEMENTATION $(python3 -V 2>&1) $(dpkg-query -W -f="\${Version}" ros-$ROS_DISTRO-rmw-zenoh-cpp 2>/dev/null)"' \
            2>/dev/null) || line="не ответил"
        lines="$lines$name: $line"$'\n'
    done
    distinct=$(printf '%s' "$lines" | sed 's/^[^:]*: //' | sort -u | grep -c .)
    if [ "$distinct" -ne 1 ]; then
        verdict 3 "дистрибутив, rmw, Python, rmw_zenoh" FAIL "строки разные: $(printf '%s' "$lines" | tr '\n' ';')"
    elif ! [[ "${lines%%$'\n'*}" == *": $DISTRO rmw_zenoh_cpp Python "* ]]; then
        verdict 3 "дистрибутив, rmw, Python, rmw_zenoh" FAIL "не $DISTRO/rmw_zenoh_cpp: $(printf '%s' "$lines" | head -n 1)"
    else
        verdict 3 "дистрибутив, rmw, Python, rmw_zenoh" PASS "пять одинаковых: $(printf '%s' "$lines" | head -n 1 | sed 's/^[^:]*: //') — сверить rmw_zenoh с Main и Vision"
    fi
}

check_audio() {
    local missing="" errors pattern label
    local -a checks=(
        '✓ ReSpeaker найден|ReSpeaker найден'
        'ReSpeaker LED подключен|led_node: LED'
        'Sound playback: ALSA default device|sound_node: ALSA'
        'ReSpeaker USB подключен для VAD/DoA|audio_node: USB'
        'Используется аудио устройство index=|audio_node: устройство'
        'TTS playback:|tts_node: playback'
    )
    local item
    for item in "${checks[@]}"; do
        pattern="${item%%|*}"
        label="${item#*|}"
        log_has voice-assistant "$pattern" || missing="$missing «$label»"
    done
    errors=$(log_count voice-assistant 'PortAudioError|USBError|NoBackendError')
    if [ -n "$missing" ] || [ "${errors:-0}" -gt 0 ]; then
        verdict 4 "ReSpeaker, PortAudio, ALSA" FAIL "нет строк:${missing:- нет}; PortAudioError/USBError/NoBackendError: ${errors:-?}"
    else
        verdict 4 "ReSpeaker, PortAudio, ALSA" PASS "шесть строк есть, ошибок звука 0"
    fi
}

check_supercollider() {
    local missing="" item
    for item in 'JACK running' 'sample rate = 16000' 'SuperCollider 3 server ready' \
        'Connected jack:out_1 -> system:playback_1' 'Connected jack:out_2 -> system:playback_2'; do
        log_has supercollider "$item" || missing="$missing «$item»"
    done
    if [ -n "$missing" ]; then
        verdict 5 "JACK и scsynth" FAIL "нет строк:$missing"
    else
        verdict 5 "JACK и scsynth" PASS "JACK, 16 кГц, server ready, оба выхода соединены"
    fi
}

check_supervisor() {
    local problems="" tracebacks
    log_has avatar-supervisor 'avatar_supervisor started: mode=active' || problems="$problems нет «avatar_supervisor started: mode=active»;"
    log_has avatar-arbiter 'avatar_arbiter started: mode=active.*typed_services=True' \
        || problems="$problems нет «avatar_arbiter started: mode=active, …, typed_services=True»;"
    tracebacks=$(($(log_count avatar-supervisor 'Traceback \(most recent call last\)') + $(log_count avatar-arbiter 'Traceback \(most recent call last\)')))
    if [ "$tracebacks" -gt 0 ]; then
        problems="$problems трасс $tracebacks;"
    fi
    if [ -n "$problems" ]; then
        verdict 6 "супервизор и арбитр" FAIL "${problems# }"
    else
        verdict 6 "супервизор и арбитр" PASS "оба started mode=active, typed_services=True, трасс 0"
    fi
}

check_telegram() {
    local problems="" last destroyed
    log_has telegram-bot 'TelegramNode: thin ROS 2 bridge' || problems="$problems нет «TelegramNode: thin ROS 2 bridge»;"
    log_has telegram-bot 'metrics server listening' || problems="$problems нет «metrics server listening»;"
    # Рация /radio (AV-23, #6408): без audio_common_msgs в образе узел пишет это на старте и живёт без рации.
    if log_has telegram-bot 'audio_common_msgs недоступен'; then
        problems="$problems рация /radio выключена: в образе нет audio_common_msgs (#6408);"
    fi
    # Время последней входящей строки чата — без текста сообщения.
    last=$(grep '\[tg-in\]' <<<"${LOGS[telegram-bot]:-}" | tail -n 1 | cut -c1-19)
    destroyed=$(log_count telegram-bot 'Task was destroyed but it is pending')
    if [ -n "$problems" ]; then
        verdict 7 "бот Telegram" FAIL "${problems# }"
    else
        verdict 7 "бот Telegram" PASS "старт есть, рация /radio не выключена; последний [tg-in]: ${last:-с этого старта не было} — сообщение владельца по согласованию; «Task was destroyed»: $destroyed (#6491)"
    fi
}

check_sensors() {
    # Журнал контейнера копится с его создания, а плату могут снять или потерять позже: 21.12.2026 её вынули из USB,
    # и строка «sensor hub: firmware» прошлой загрузки давала PASS. Идём по журналу по порядку: «is gone» и «is not
    # there yet» отменяют всё, что плата сказала о себе раньше; «opened» и новый старт узла начинают счёт заново.
    local state up firmware real gone device note
    state=$(awk '
        /Sensor UART .* is not there yet/ { waiting = 1; gone = $0 }
        /perception_bridge up/ { up = $0; firmware = ""; real = 0; if (!waiting) gone = ""; waiting = 0 }
        /Sensor UART .* is gone/ { gone = $0; firmware = ""; real = 0 }
        /Sensor UART .* opened; talking/ { gone = ""; firmware = ""; real = 0 }
        /sensor hub: firmware/ { firmware = $0 }
        /sensor hub reports real sensors/ { real = 1 }
        /sensor hub is in SIMULATION mode/ { real = 0 }
        END { printf "%s\n%s\n%s\n%s\n", up, firmware, real + 0, gone }
    ' <<<"${LOGS[sensor-bridge]:-}")
    {
        IFS= read -r up
        IFS= read -r firmware
        IFS= read -r real
        IFS= read -r gone
    } <<<"$state"
    device="${SENSOR_HUB_DEVICE:-/dev/sensor_hub}"
    if [ -e "$device" ]; then
        note="$device на Sound Pi есть"
    else
        note="$device на Sound Pi нет"
    fi
    if [ -z "$up" ] || [[ "$up" == *stub=True* ]]; then
        verdict 8 "плата датчиков" FAIL "up: ${up:-нет}; firmware: ${firmware:-нет}"
    elif [ -n "$gone" ]; then
        verdict 8 "плата датчиков" FAIL "платы нет, мост её ждёт: ${gone##*]: }; $note"
    elif [ -z "$firmware" ]; then
        verdict 8 "плата датчиков" FAIL "порт открыт, плата о себе не сказала: firmware нет; $note"
    elif [ "${real:-0}" -eq 0 ]; then
        verdict 8 "плата датчиков" WARN "нет «sensor hub reports real sensors»; ${firmware##*]: }"
    else
        verdict 8 "плата датчиков" PASS "stub=False; ${firmware##*]: }"
    fi
}

check_graph() {
    local topics nodes rc_t rc_n out
    out=$(docker exec voice-assistant /ros_scripts/ros_tool.sh -t 20 ros2 topic list 2>&1)
    rc_t=$?
    topics=$(printf '%s\n' "$out" | grep -c '^/')
    if [[ "$out" == *ModuleNotFoundError* ]]; then
        verdict 9 "граф ROS с Sound" FAIL "ros2cli не импортируется: $(grep -m 1 ModuleNotFoundError <<<"$out")"
        return
    fi
    out=$(docker exec voice-assistant /ros_scripts/ros_tool.sh -t 20 ros2 node list 2>&1)
    rc_n=$?
    nodes=$(printf '%s\n' "$out" | grep -c '^/')
    if [ "$topics" -lt 100 ]; then
        verdict 9 "граф ROS с Sound" FAIL "тем $topics (код $rc_t), узлов $nodes (код $rc_n) — Sound видит только себя?"
    else
        verdict 9 "граф ROS с Sound" INFO "тем $topics, узлов $nodes — новая опора (Humble 20.12: 233 и 62)"
    fi
}

# Строку «жив» сторож пишет раз в 10 мин (container_alert.py: STATUS_EVERY_TICKS × PERIOD_S = 20 × 30 с), первую — на
# первом такте, через секунду после своего старта. Это снимок на минуту записи, а не «сейчас»: после холодного старта
# в первой строке красные все контейнеры, что ещё поднимались, и следующие 10 мин другой строки в журнале нет.
ALERT_STATUS_EVERY_MIN=10

check_health_alert() {
    # Узлов — сколько агентов в HEALTH_AGENTS сторожа: три Pi и площадка на katana (#6302). Норма — отвечают все.
    local line stamp text written when="" age all_answer=0 answer_re='узлов отвечает ([0-9]+) из ([0-9]+),'
    line=$(docker logs --timestamps --tail 1 health-alert 2>&1)
    stamp=${line%% *}
    text=${line#*container_alert: }
    if [[ "$text" =~ $answer_re ]] && [[ "${BASH_REMATCH[1]}" == "${BASH_REMATCH[2]}" ]]; then
        all_answer=1
    fi
    if [[ "$all_answer" == 1 && "$text" == *"красных сейчас 0"* ]]; then
        verdict 10 "health-alert" PASS "$text"
        return
    fi
    if [[ "$stamp" =~ ^[0-9]{4}-[0-9]{2}-[0-9]{2}T ]] && written=$(date -u -d "$stamp" +%s 2>/dev/null); then
        when="строка от $(date -u -d "@$written" +%H:%M:%SZ), следующая около"
        when="$when $(date -u -d "@$((written + ALERT_STATUS_EVERY_MIN * 60))" +%H:%M:%SZ) — "
    fi
    age=$(age_min health-alert)
    if [[ "$text" == "жив — "* && "$age" -ge 0 && "$age" -lt "$ALERT_STATUS_EVERY_MIN" ]]; then
        verdict 10 "health-alert" INFO \
            "$text — ${when}сторожу $age мин, это его первая строка, стек ещё поднимался: повторить после следующей"
    else
        verdict 10 "health-alert" FAIL \
            "${text:-пусто} — ${when}строка раз в $ALERT_STATUS_EVERY_MIN мин: повторить после следующей, прежде чем решать"
    fi
}

check_score_pack() {
    local lock marker expected first df_h df_i probe bad_titles bad_composers rows names
    lock="$REPO_DIR/docker/vision/scripts/resource_pack/score_library.lock.json"
    marker="$SCORES/.complete"
    expected=$(grep -m 1 -o '[0-9a-f]\{64\}' "$lock" 2>/dev/null)
    first=$(head -n 1 "$marker" 2>/dev/null)
    df_h=$(df -h --output=used,avail,pcent "$SCORES" 2>/dev/null | tail -n 1 | tr -s ' ')
    df_i=$(df --output=iused,iavail,ipcent "$SCORES" 2>/dev/null | tail -n 1 | tr -s ' ')
    # Названия и авторы, которые голос не прочтёт как есть (#6855: кракозябры PDMX.csv, имя файла вместо названия).
    # Считает ядро голоса (works.readable_title, с 0.7.201) по тому же индексу, что читает робот; в паке 2026.12.26.1
    # таких названий 26, авторов 0. Нет ответа (ядро старше, индекса нет) — «не проверены», не отказ.
    # shellcheck disable=SC2016  # код Python, раскрывать нечего
    probe=$(docker exec voice-assistant /ros_scripts/ros_tool.sh -t 60 python3 -c \
        'import sqlite3; from rob_box_music.works import readable_title as r; c = sqlite3.connect("file:/opt/rob_box/scores/score_index.db?mode=ro", uri=True); rows = c.execute("SELECT title, composer FROM score_index").fetchall(); print(sum(r(t or "") != (t or "") for t, _ in rows), sum(r(x or "") != (x or "") for _, x in rows), len(rows))' \
        2>/dev/null | tail -n 1)
    read -r bad_titles bad_composers rows <<<"$probe"
    if [[ "${bad_titles:-}" =~ ^[0-9]+$ && "${bad_composers:-}" =~ ^[0-9]+$ && "${rows:-}" =~ ^[0-9]+$ ]]; then
        names="нечитаемых названий $bad_titles, авторов $bad_composers из $rows"
    else
        names="имена не проверены: ${probe:-нет ответа}"
    fi
    if [ -n "$expected" ] && [ "$first" = "$expected" ]; then
        verdict 11 "пак партитур" INFO "версия по lock чекаута ($(sed -n '2p' "$marker")); $names; место:${df_h}; inode:${df_i}"
    else
        verdict 11 "пак партитур" WARN "маркер ${first:0:12}… ≠ lock ${expected:0:12}… — запись soft, сет по теме на RTTTL; $names; место:${df_h}; inode:${df_i}"
    fi
}

check_voice_image() {
    # Строка 12: что в образе голоса. Одна проба Python через ros_tool.sh (окружение ROS и окружение образа):
    # откуда audio_common_msgs, есть ли pixel_ring, какая версия ядра диалога стоит.
    local probe acm pixel core pin notes="" level=PASS
    # shellcheck disable=SC2016  # код Python, раскрывать нечего
    probe=$(docker exec voice-assistant /ros_scripts/ros_tool.sh -t 30 python3 -c \
        'import importlib.metadata as md, importlib.util as iu, os; s = iu.find_spec("audio_common_msgs"); print(os.path.dirname(os.path.dirname(s.origin)) if s else "нет", iu.find_spec("pixel_ring") is not None, md.version("rob-box-dialog-core"))' \
        2>/dev/null | tail -n 1)
    read -r acm pixel core <<<"$probe"
    pin=$(grep -o -m 1 'rob_box_dialog_core@v[0-9.]*' "$REPO_DIR/docker/sound/voice_assistant/Dockerfile" 2>/dev/null)
    pin="${pin#rob_box_dialog_core@v}"
    if [ -z "${core:-}" ]; then
        verdict 12 "образ голоса" FAIL "проба не ответила: ${probe:-пусто}"
        return
    fi
    case "$acm" in
        "/opt/ros/$DISTRO/"*) ;;
        /ws/install/*) notes="$notes audio_common_msgs из исходников, образ до #6596;"; level=WARN ;;
        *) notes="$notes audio_common_msgs: $acm;"; level=FAIL ;;
    esac
    if [ "$pixel" = True ]; then
        notes="$notes pixel_ring в образе, до #6609;"
        [ "$level" = FAIL ] || level=WARN
    fi
    if [ "$core" != "$pin" ]; then
        notes="$notes ядро $core, а пин чекаута ${pin:-не найден};"
        [ "$level" = FAIL ] || level=WARN
    fi
    if [ "$level" = PASS ]; then
        verdict 12 "образ голоса" PASS "audio_common_msgs из /opt/ros/$DISTRO, pixel_ring нет, ядро $core = пин чекаута"
    else
        notes="${notes# }"
        verdict 12 "образ голоса" "$level" "${notes%;}"
    fi
}

check_voice_model() {
    # Строка 13: какой моделью робот узнаёт голоса. Какую ждать, говорит конфиг узла в чекауте. Не встал файл весов
    # или пакет — узел молча работает на resemblyzer, а тех, кто представился новой модели, resemblyzer не знает.
    local config="$REPO_DIR/docker/sound/config" profile wanted=resemblyzer active refusal
    profile=$(sed -n 's/^ *voice_model_profile: *"\([^"]*\)".*/\1/p' "$config/voice_assistant/speaker_id_node.yaml" 2>/dev/null)
    if [ -n "$profile" ]; then
        wanted=$(sed -n 's/^ *"name": *"\([^"]*\)".*/\1/p' "$config${profile#/config}" 2>/dev/null)
    fi
    active=$(grep -o ' voice_model=[^ ]*' <<<"${LOGS[voice-assistant]:-}" | tail -n 1)
    active="${active# voice_model=}"
    if [ -z "$active" ]; then
        verdict 13 "модель голоса" FAIL "в журнале нет voice_model= — узел узнавания не поднялся или образ до #3999"
    elif [ "$active" = "$wanted" ]; then
        verdict 13 "модель голоса" PASS "$active"
    else
        refusal=$(grep -F 'голоса узнаёт resemblyzer: ' <<<"${LOGS[voice-assistant]:-}" | tail -n 1)
        refusal="${refusal##*голоса узнаёт resemblyzer: }"
        verdict 13 "модель голоса" FAIL "работает $active, а конфиг чекаута просит ${wanted:-неизвестно что}: ${refusal:-причины в журнале нет}"
    fi
}

printf 'Sound Pi %s, %s UTC, чекаут %s, ждём дистрибутив %s\n' "$(hostname)" "$(date -u +%FT%TZ)" \
    "$(git -C "$REPO_DIR" rev-parse --short=9 HEAD 2>/dev/null)" "$DISTRO"
load_logs voice-assistant supercollider avatar-supervisor avatar-arbiter telegram-bot sensor-bridge
check_containers
check_restarts
check_versions
check_audio
check_supercollider
check_supervisor
check_telegram
check_sensors
check_graph
check_health_alert
check_score_pack
check_voice_image
check_voice_model
printf 'итог: FAIL %s\n' "$FAILS"
[ "$FAILS" -eq 0 ]
