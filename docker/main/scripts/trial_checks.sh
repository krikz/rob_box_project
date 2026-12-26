#!/usr/bin/env bash
# Проверки Main Pi в первом испытании Lyrical — раздел 4.1 docs/runbooks/lyrical-first-trial.md (#6302).
#
#   bash docker/main/scripts/trial_checks.sh [--commit <коммит набора>] [--distro lyrical] [--seconds N]
#   с ПК: ssh ros2@<Main Pi> 'bash -s -- --commit <коммит набора>' < docker/main/scripts/trial_checks.sh
#
# Запускать на Main Pi через 2–3 минуты после подъёма стека (rtabmap грузит карту). Робот стоит: колёсам — ни одной
# команды. Только чтение: docker inspect/logs/stats, dpkg-query и короткие команды ROS через /ros_scripts/ros_tool.sh —
# клиент роутера платы, следа в узлах не оставляет (#6420). Ничего не перезапускает и не пишет.
#
# Строка на каждую проверку: «[N] что: PASS|WARN|FAIL|INFO — подробности», под ней с отступом — сырьё для отчёта.
# --commit — коммит набора (образы *-<дистрибутив>-test-<коммит>); без него сверяется только, что коммит у всех один.
# --seconds — окно `ros2 topic hz` и пробы одометрии (по умолчанию 15 с); весь прогон — около двух минут.
# Код выхода 1, если есть FAIL, иначе 0.
set -uo pipefail

COMMIT=""
DISTRO="lyrical"
WINDOW=15

usage() {
    if [ -f "${BASH_SOURCE[0]:-}" ]; then
        sed -n '2,14p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//' >&2
    else
        echo "trial_checks.sh [--commit <коммит набора>] [--distro lyrical] [--seconds N]" >&2
    fi
    exit 2
}

while [ $# -gt 0 ]; do
    case "$1" in
        --commit) COMMIT="${2:-}"; shift 2 || usage ;;
        --distro) DISTRO="${2:-}"; shift 2 || usage ;;
        --seconds) WINDOW="${2:-}"; shift 2 || usage ;;
        *) usage ;;
    esac
done
case "$WINDOW" in "" | *[!0-9]*) usage ;; esac
case "$DISTRO" in "" | *[!a-z]*) usage ;; esac
if [ -n "$COMMIT" ] && ! grep -qE '^[0-9a-f]{7,40}$' <<<"$COMMIT"; then
    usage
fi

# Службы Main на образах с дистрибутивом в теге (compose: восемь образов набора; imu-filter — на образе rtabmap;
# proximity-guard, followpath-watchdog, health-agent — на образе teleop) и служебные контейнеры со своими тегами.
DISTRO_SERVICES=(twist-mux robot-state-publisher rtabmap imu-filter ros2-control lslidar perception nav2 teleop
    proximity-guard followpath-watchdog health-agent)
PLATFORM_SERVICES=(zenoh-router cadvisor promtail)
# rmw_zenoh набора (#6446): Lyrical — 0.10.9 из ROS APT для Resolute; Humble — закреплённая 0.1.11.
case "$DISTRO" in
    lyrical) RMW_ZENOH_SERIES="0.10.9-" ;;
    humble) RMW_ZENOH_SERIES="0.1.11-" ;;
    *) RMW_ZENOH_SERIES="" ;;
esac

FAILS=0
verdict() {
    # verdict <N> <что> <PASS|WARN|FAIL|INFO> <подробности>
    printf '[%s] %s: %s — %s\n' "$1" "$2" "$3" "$4"
    if [ "$3" = "FAIL" ]; then
        FAILS=$((FAILS + 1))
    fi
}

evidence() {
    # Сырьё под строкой проверки: с отступом, без цветов, не длиннее 220 знаков.
    sed 's/\x1b\[[0-9;]*m//g' | grep . | cut -c1-220 | sed 's/^/    /'
}

nocolor() {
    sed 's/\x1b\[[0-9;]*m//g'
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

max_gap_of() {
    # Последнее «max: Xs» вывода `ros2 topic hz` — самый длинный промежуток между сообщениями за окно, секунды.
    printf '%s\n' "$1" | awk '/max:/ {for (i = 1; i < NF; i++) if ($i == "max:") {gap = $(i + 1); sub(/s$/, "", gap)}}
                               END {if (gap != "") print gap}'
}

#: Сторож корпуса «вслепую» (proximity_guard, #6614) даёт стоп, когда скан или одометрия колёс старше 0,5 с — по
#: приходу сообщения. Промежуток длиннее — на ходу был бы стоп; на стоящем роботе — признак, что запаса нет.
GUARD_BLIND_S=0.5
#: Батарея 10S4P Li-ion: 3,0–4,2 В на банку — 30–42 В; с запасом на погрешность VESC — 28–43 В.
BATTERY_MIN_V=28
BATTERY_MAX_V=43

in_range() {
    # in_range <число> <от> <до>
    awk -v value="$1" -v low="$2" -v high="$3" 'BEGIN {exit !(value >= low && value <= high)}'
}

no_data_reason() {
    # Почему `ros_tool.sh` не дал данных: нехватка памяти контейнера (код 3) — не отказ темы.
    if [ "${ROS_RC:-0}" = "3" ]; then
        printf 'ros_tool.sh не запустился: мало памяти в контейнере (код 3)'
    else
        printf 'сообщений за %s с нет' "$1"
    fi
}

probe_summary() {
    # Сводка JSON пробы odom_tf_ahead.py одним вызовом python3: «ok|p95|подробности» (поля, которых нет, — «?»).
    PROBE_JSON="$1" python3 - <<'PY' 2>/dev/null
import json
import os


def get(data, path):
    for key in path.split("."):
        if not isinstance(data, dict) or key not in data:
            return "?"
        data = data[key]
    return data


try:
    data = json.loads(os.environ["PROBE_JSON"])
except ValueError:
    raise SystemExit(1)
details = "звено {} Гц, lead {} мс, позади {}; /odom {} Гц, лаг медиана {} / p95 {} / max {} мс".format(
    get(data, "link_rate_hz"),
    get(data, "link_lead.median_ms"),
    get(data, "link_samples_behind_now"),
    get(data, "odometry_rate_hz"),
    get(data, "odometry_lag.median_ms"),
    get(data, "odometry_lag.p95_ms"),
    get(data, "odometry_lag.max_ms"),
)
if data.get("odometry_lag_share"):
    details += "; доля старше 0,3 / 1 с: {} / {}".format(
        get(data, "odometry_lag_share.over_300ms"), get(data, "odometry_lag_share.over_1000ms")
    )
print("{}|{}|{}".format("true" if data.get("ok") is True else "false", get(data, "odometry_lag.p95_ms"), details))
PY
}

same_commit() {
    # same_commit <a> <b>: один и тот же коммит — короткий хеш и полный, в любом порядке.
    [ -n "$1" ] && [ -n "$2" ] && { [ "${1:0:${#2}}" = "$2" ] || [ "${2:0:${#1}}" = "$1" ]; }
}

same_content() {
    # same_content <тег набора> <тег службы>: те же слои и тот же конфиг образа. ID в хранилище containerd — дайджест
    # индекса, а buildx кладёт в индекс аттестацию сборки: образ, собранный заново из кэша (слои и конфиг те же), получает
    # новый ID. Набор №8 22.12: ros2-control под dev-7619a50 (выкатка оставила прежний тег — входы образа не менялись),
    # под dev-86d3119 — другой ID при тех же 40 слоях и конфиге; сверка по ID давала ложный FAIL строки 1.
    local expected actual
    expected=$(docker image inspect -f '{{json .RootFS.Layers}}|{{json .Config}}' "$1" 2>/dev/null)
    actual=$(docker image inspect -f '{{json .RootFS.Layers}}|{{json .Config}}' "$2" 2>/dev/null)
    [ -n "$expected" ] && [ "$expected" = "$actual" ]
}

check_containers() {
    local name line status health restarts image image_id tag channel same candidate_channels problems="" warn=""
    local -a commits=() channels=() names=() refs=() ids=()
    for name in "${DISTRO_SERVICES[@]}" "${PLATFORM_SERVICES[@]}"; do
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
        case " ${DISTRO_SERVICES[*]} " in
            *" $name "*)
                tag="${image##*:}"
                case "$tag" in
                    *-"$DISTRO"-*)
                        commits+=("${tag##*-}")
                        channel="${tag%-*}"
                        channels+=("${channel##*-}")  # test | dev: канал пинов набора (с перевода на develop — dev)
                        names+=("$name")
                        refs+=("$image")
                        ids+=("$image_id")
                        ;;
                    *) problems="$problems $name:образ=$tag" ;;
                esac
                ;;
        esac
    done
    # Выкатка с restart_scope=changed (plan_recreate.py --restore-tags) оставляет службе прежний тег, когда под тегом
    # набора тот же образ (тот же ID): такой контейнер — на образе набора (4.1 набора №3 21.12: twist-mux и lslidar
    # под test-f067df2 при наборе test-3930482). Коммит набора — тот, к тегу которого сводятся все службы: своим тегом
    # или тем же ID образа. С --commit кандидат один — он; без него — коммиты служб, начиная с самого частого (набор,
    # где сменился один образ из двенадцати, — тоже набор).
    local -a candidates=()
    local candidate tag target="" retagged="" expected_id i
    if [ -n "$COMMIT" ]; then
        tag="${COMMIT:0:7}"
        for i in "${!commits[@]}"; do
            if same_commit "${commits[$i]}" "$COMMIT"; then
                tag="${commits[$i]}"
                break
            fi
        done
        candidates=("$tag")
    elif [ "${#commits[@]}" -gt 0 ]; then
        mapfile -t candidates < <(printf '%s\n' "${commits[@]}" | sort | uniq -c | sort -rn | awk '{print $2}')
    fi
    for candidate in "${candidates[@]}"; do
        retagged=""
        # Каналы тега набора: у служб на его коммите (набор с develop — dev-<sha>, ветки испытания — test-<sha>).
        candidate_channels=""
        for i in "${!commits[@]}"; do
            [ "${commits[$i]}" = "$candidate" ] && candidate_channels="$candidate_channels ${channels[$i]}"
        done
        for i in "${!commits[@]}"; do
            [ "${commits[$i]}" != "$candidate" ] || continue
            same=""
            # Набор, где на Main не сменилось ничего (№30, 26.12): на теге набора ни одной службы, канал взять не у
            # кого — пробуем оба.
            for channel in $(printf '%s\n' $candidate_channels "${channels[$i]}" dev test | awk '!seen[$0]++'); do
                expected_id=$(docker image inspect -f '{{.Id}}' "${refs[$i]%-*-*}-$channel-$candidate" 2>/dev/null)
                if [ -n "$expected_id" ] && { [ "$expected_id" = "${ids[$i]}" ] \
                    || same_content "${refs[$i]%-*-*}-$channel-$candidate" "${refs[$i]}"; }; then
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
            target="$candidate"
            break
        fi
    done
    if [ -n "$target" ]; then
        for i in "${!commits[@]}"; do
            commits[i]="$target"
        done
    else
        retagged=""
    fi
    retagged="${retagged:+; тот же образ под прежним тегом:$retagged}"
    local distinct count
    distinct=$(printf '%s\n' "${commits[@]}" | grep . | sort -u | tr '\n' ' ')
    distinct="${distinct% }"
    count=$(printf '%s\n' "${commits[@]}" | grep . | sort -u | grep -c .)
    if [ -n "$problems" ]; then
        verdict 1 "состав и образы" FAIL "${problems# }"
    elif [ "$count" -gt 1 ]; then
        verdict 1 "состав и образы" FAIL "образы Main с разных коммитов: $distinct"
    elif [ -n "$COMMIT" ] && [ "${COMMIT:0:${#distinct}}" != "$distinct" ] && [ "${distinct:0:${#COMMIT}}" != "$COMMIT" ]; then
        verdict 1 "состав и образы" FAIL "образы Main с коммита $distinct, ждали $COMMIT"
    elif [ -n "$warn" ]; then
        verdict 1 "состав и образы" WARN "${warn# }; коммит образов $distinct$retagged"
    else
        verdict 1 "состав и образы" PASS \
            "${#DISTRO_SERVICES[@]} служб на *-$DISTRO-*-$distinct и ${#PLATFORM_SERVICES[@]} служебных — running$retagged"
    fi
}

check_rmw_zenoh() {
    local name version missing=""
    local -a versions=()
    for name in "${DISTRO_SERVICES[@]}"; do
        version=$(docker exec "$name" dpkg-query -W -f='${Version}' "ros-$DISTRO-rmw-zenoh-cpp" 2>/dev/null)
        # Ошибку exec docker пишет в stdout — версией считается только вид N.N.N.
        if grep -qE '^[0-9]+\.[0-9]+\.[0-9]+' <<<"$version"; then
            versions+=("$version")
        else
            missing="$missing $name"
        fi
    done
    local distinct count
    distinct=$(printf '%s\n' "${versions[@]}" | grep . | sort -u | tr '\n' ' ')
    distinct="${distinct% }"
    count=$(printf '%s\n' "${versions[@]}" | grep . | sort -u | grep -c .)
    if [ -n "$missing" ]; then
        verdict 2 "одна версия rmw_zenoh" FAIL "нет ros-$DISTRO-rmw-zenoh-cpp:$missing"
    elif [ "$count" -ne 1 ]; then
        verdict 2 "одна версия rmw_zenoh" FAIL "разные версии: $distinct"
    elif [ -n "$RMW_ZENOH_SERIES" ] && [ "${distinct#"$RMW_ZENOH_SERIES"}" = "$distinct" ]; then
        verdict 2 "одна версия rmw_zenoh" FAIL "$distinct — ждали серию ${RMW_ZENOH_SERIES%-}"
    else
        verdict 2 "одна версия rmw_zenoh" PASS "$distinct у ${#versions[@]} контейнеров"
    fi
}

controller_state() {
    # controller_state <вывод list_controllers без цветов> <имя>: столбец состояния. Формат Lyrical — «имя тип
    # состояние», Humble — «имя[тип] состояние»; «inactive» содержит «active», поэтому только целый столбец.
    printf '%s\n' "$1" | awk -v name="$2" '{first = $1; sub(/\[.*/, "", first)} first == name {print $NF}'
}

check_ros2_control() {
    local can bad failed listing dd jsb bsb level=PASS details status devices silent volts
    can=$(docker logs ros2-control 2>&1 | nocolor | grep -E 'CAN controller state' | tail -1 \
        | sed 's/.*CAN controller state: *//')
    bad=$(docker logs --tail 2000 ros2-control 2>&1 | grep -cE 'BUS-OFF|ERROR-PASSIVE')
    failed=$(docker exec ros2-control grep -c 'Failed' /tmp/spawner.log 2>/dev/null)
    ros_in ros2-control 20 ros2 control list_controllers
    listing=$(printf '%s\n' "$ROS_OUT" | nocolor)
    dd=$(controller_state "$listing" diff_drive_controller)
    jsb=$(controller_state "$listing" joint_state_broadcaster)
    bsb=$(controller_state "$listing" battery_state_broadcaster)
    details="CAN ${can:-?}; diff_drive_controller=${dd:-нет}, joint_state_broadcaster=${jsb:-нет}"
    details="$details, battery_state_broadcaster=${bsb:-нет}"
    if [ "$dd" != active ] || [ "$jsb" != active ]; then
        level=FAIL
    fi
    if [ "${bad:-0}" -gt 0 ]; then
        level=FAIL
        details="$details; BUS-OFF/ERROR-PASSIVE в хвосте журнала: $bad"
    elif [ -n "$can" ] && [ "$can" != "ERROR-ACTIVE" ]; then
        level=FAIL
    elif [ -z "$can" ] && [ "$level" = PASS ]; then
        level=WARN
        details="$details (строки «CAN controller state» в журнале нет)"
    fi
    if [ "${failed:-0}" -gt 0 ] && [ "$level" = PASS ]; then
        # Контроллеры active — спавнер дожал после повтора; записать, но это не отказ.
        level=WARN
        details="$details; «Failed» в /tmp/spawner.log: $failed"
    fi
    if [ "$bsb" != active ] && [ "$level" = PASS ]; then
        # Напряжение батареи (#6302): без него /battery_state — «заряд неизвестен». Колёсам не мешает — не отказ.
        level=WARN
    elif [ "$bsb" = active ]; then
        # Напряжение по цепочке VESC (STATUS_5) → vesc_nexus → battery_state_broadcaster (#6682). 10S Li-ion — от 30 до
        # 42 В; NaN, ноль или вне 28–43 В — замера нет или он не тот: заряд «неизвестен» — WARN, колёсам не отказ.
        ros_in ros2-control 12 ros2 topic echo --once /battery_state_broadcaster/battery_state \
            sensor_msgs/msg/BatteryState --field voltage
        volts=$(awk '/^ *-?[0-9][0-9.]*([eE][-+]?[0-9]+)? *$/ {value = $1} END {print value}' <<<"$ROS_OUT")
        if [ -n "$volts" ] && in_range "$volts" "$BATTERY_MIN_V" "$BATTERY_MAX_V"; then
            details="$details; батарея $volts В"
        else
            if [ -n "$volts" ]; then
                details="$details; напряжение батареи: $volts В вне $BATTERY_MIN_V–$BATTERY_MAX_V"
            elif grep -qiw 'nan' <<<"$ROS_OUT"; then
                details="$details; напряжение батареи: NaN — VESC не шлют STATUS_5?"
            else
                details="$details; напряжение батареи: нет ($(no_data_reason 12))"
            fi
            if [ "$level" = PASS ]; then
                level=WARN
            fi
        fi
    fi
    # Сторож статусов VESC (#6619): HardwareStatus каждого колеса раз в секунду, health_status 1 — OK. VESC не OK —
    # его статусы молчат дольше status_timeout, и драйвер держит все колёса на нуле: отказ. Темы нет — драйвер старше
    # vesc_nexus 2.2.0 или в URDF нет status_publish_rate: сторожа не видно — WARN.
    ros_in ros2-control 12 ros2 topic echo --once /vescsystem/hardware_status control_msgs/msg/HardwareStatus
    status=$(printf '%s\n' "$ROS_OUT" | nocolor)
    devices=$(printf '%s\n' "$status" | grep -c 'device_id:')
    if [ "${devices:-0}" -gt 0 ]; then
        silent=$(printf '%s\n' "$status" | awk '/device_id:/ {device = $NF} /health_status:/ && $NF != 1 {print device}' \
            | sort -u | tr '\n' ' ')
        if [ -n "$silent" ]; then
            level=FAIL
            details="$details; VESC не OK (HardwareStatus): ${silent% }"
        else
            details="$details; HardwareStatus: $devices VESC OK"
        fi
    else
        details="$details; HardwareStatus нет ($(no_data_reason 12))"
        if [ "$level" = PASS ]; then
            level=WARN
        fi
    fi
    verdict 3 "ros2-control: CAN и контроллеры" "$level" "$details"
    printf '%s\n' "$listing" | grep -E 'controller|broadcaster' | evidence
}

cm_periodicity() {
    # cm_periodicity <вывод `ros2 topic echo` статуса «Controller Manager Activity» из /diagnostics>: «частота
    # среднее сигма» цикла менеджера. Окно последних секунд (periodicity.recent.*, ros2_control 6.14 #3749,
    # diagnostics.controller_manager.window_duration в controller_manager.yaml), без окна — с запуска.
    printf '%s\n' "$1" | awk '
        /^[[:space:]-]*name:/ {active = ($0 ~ /Controller Manager Activity/)}
        active && /^[[:space:]-]*key:/ {key = $NF}
        active && /^[[:space:]-]*value:/ {value = $NF; gsub(/\047|"/, "", value); values[key] = value}
        END {
            prefix = ("periodicity.recent.average" in values) ? "periodicity.recent." : "periodicity."
            if ((prefix "average") in values)
                print values["update_rate"], values[prefix "average"], values[prefix "standard_deviation"]
        }'
}

check_wheels() {
    local rate joints names velocities moving cm cm_note="" cm_off=0 stats_rate gap
    ros_in ros2-control 15 ros2 topic echo --once \
        --filter "any('Controller Manager Activity' in s.name for s in m.status)" /diagnostics
    cm=$(cm_periodicity "$ROS_OUT")
    if [ -n "$cm" ]; then
        # Порог — как у самого менеджера (diagnostics.threshold.controller_manager.periodicity.*.warn = 5 Гц).
        cm_off=$(printf '%s\n' "$cm" | awk '{d = $2 - $1; if (d < 0) d = -d; print (d > 5 || $3 > 5) ? 1 : 0}')
        cm_note=$(printf '%s\n' "$cm" | awk '{printf "; цикл CM %.1f ± %.1f Гц из %s", $2, $3, $1}')
    else
        cm_note="; диагностики цикла CM нет"
    fi
    # Статистика менеджера при подписчике (#6612: pal_statistics с опросом 200 Гц вместо 2000 Гц). Без подписчика она
    # не публикуется вовсе, поэтому проверяем под нагрузкой `ros2 topic hz`: должна идти с частотой цикла.
    ros_in ros2-control "$WINDOW" ros2 topic hz /controller_manager/statistics/values
    stats_rate=$(rate_of "$ROS_OUT")
    if [ -z "$stats_rate" ]; then
        cm_off=1
        cm_note="$cm_note; статистика CM при подписчике: $(no_data_reason "$WINDOW")"
    elif ! in_range "$stats_rate" 40 1000; then
        cm_off=1
        cm_note="$cm_note; статистика CM при подписчике ${stats_rate} Гц — меньше 40"
    else
        cm_note="$cm_note; статистика CM ${stats_rate} Гц"
    fi
    ros_in ros2-control "$WINDOW" ros2 topic hz /diff_drive_controller/odom
    rate=$(rate_of "$ROS_OUT")
    gap=$(max_gap_of "$ROS_OUT")
    if [ -n "$gap" ] && ! in_range "$gap" 0 "$GUARD_BLIND_S"; then
        cm_off=1
        cm_note="$cm_note; промежуток odom колёс до ${gap} с — сторож «вслепую» (#6614) на ходу встал бы"
    elif [ -n "$gap" ]; then
        cm_note="$cm_note; макс. промежуток odom ${gap} с"
    fi
    ros_in ros2-control 15 ros2 topic echo --once /joint_states
    joints="$ROS_OUT"
    # Разбор YAML `ros2 topic echo`: секция начинается строкой «ключ:», значения — строки «- …».
    names=$(printf '%s\n' "$joints" | awk '/^[a-z_]+:/ {section = $1} section == "name:" && /^- / {count++} END {print count + 0}')
    velocities=$(printf '%s\n' "$joints" | awk '/^[a-z_]+:/ {section = $1} section == "velocity:" && /^- / {printf "%s ", $2}')
    moving=$(printf '%s\n' "$velocities" | awk '{for (i = 1; i <= NF; i++) if ($i > 0.1 || $i < -0.1) n++} END {print n + 0}')
    if [ -z "$rate" ]; then
        verdict 4 "колёса и одометрия колёс (робот стоит)" FAIL "/diff_drive_controller/odom: $(no_data_reason "$WINDOW")"
    elif ! in_range "$rate" 40 1000; then
        verdict 4 "колёса и одометрия колёс (робот стоит)" FAIL "/diff_drive_controller/odom ${rate} Гц — меньше 40"
    elif [ "$names" -ne 4 ]; then
        verdict 4 "колёса и одометрия колёс (робот стоит)" FAIL "odom ${rate} Гц; в /joint_states колёс: $names, ждали 4"
    elif [ "$moving" -gt 0 ]; then
        verdict 4 "колёса и одометрия колёс (робот стоит)" FAIL "odom ${rate} Гц; колесо крутится на месте: ${velocities% }"
    elif [ "$cm_off" = 1 ]; then
        # Цикл колёс держит не ту частоту или дрожит: одометрия ещё в норме, но запас кончается — записать.
        verdict 4 "колёса и одометрия колёс (робот стоит)" WARN "odom ${rate} Гц; 4 колеса$cm_note"
    else
        verdict 4 "колёса и одометрия колёс (робот стоит)" PASS "odom ${rate} Гц; 4 колеса, скорости ${velocities% }$cm_note"
    fi
}

check_wheel_limit() {
    local count
    # ±15 рад/с с #6733 (потолок колеса 18,8 рад/с при честном max_rps 8,6); до него было ±28 (#6390), ещё раньше ±10.
    count=$(docker exec robot-state-publisher grep -c '<param name="max">15' /tmp/rob_box.urdf 2>/dev/null)
    count=${count:-0}
    if [ "$count" = 4 ]; then
        verdict 5 "предел команды колёс ±15 рад/с (#6390, #6733)" PASS "4 строки max 15"
    else
        verdict 5 "предел команды колёс ±15 рад/с (#6390, #6733)" FAIL \
            "строк max 15: $count, ждали 4 — URDF не этого набора (до #6733 — ±28, до #6390 — ±10 рад/с ≈ 1,14 м/с)"
    fi
}

check_lidar() {
    local log rate gap
    log=$(docker logs lslidar 2>&1 | nocolor | grep -E 'Lidar is N10|open_port|Successfully initialize|не найден' | tail -4)
    ros_in lslidar "$WINDOW" ros2 topic hz /scan
    rate=$(rate_of "$ROS_OUT")
    gap=$(max_gap_of "$ROS_OUT")
    if grep -qE 'open_port .* ERROR|не найден' <<<"$log"; then
        verdict 6 "лидар" FAIL "порт не открыт: $(grep -E 'ERROR|не найден' <<<"$log" | tail -1)"
    elif ! grep -qE 'open_port .* OK' <<<"$log"; then
        verdict 6 "лидар" FAIL "в журнале lslidar нет «open_port … OK»"
    elif [ -z "$rate" ]; then
        verdict 6 "лидар" FAIL "/scan: $(no_data_reason "$WINDOW")"
    elif [ -n "$gap" ] && ! in_range "$gap" 0 "$GUARD_BLIND_S"; then
        verdict 6 "лидар" WARN "/scan ${rate} Гц, но промежуток до ${gap} с — сторож «вслепую» (#6614) на ходу встал бы"
    elif in_range "$rate" 9 11; then
        verdict 6 "лидар" PASS "/scan ${rate} Гц${gap:+, макс. промежуток ${gap} с} (сравнить с Humble)"
    else
        verdict 6 "лидар" WARN "/scan ${rate} Гц — N10 даёт ≈10 Гц"
    fi
    printf '%s\n' "$log" | evidence
}

check_lidar_tf() {
    local urdf translation rotation
    urdf=$(docker logs robot-state-publisher 2>&1 | nocolor | grep -E 'URDF generated' | tail -1)
    ros_in robot-state-publisher 15 ros2 run tf2_ros tf2_echo base_footprint lslidar_n10
    translation=$(printf '%s\n' "$ROS_OUT" | grep -m1 'Translation' | sed 's/.*Translation: *//')
    rotation=$(printf '%s\n' "$ROS_OUT" | grep -m1 'Rotation: in Quaternion' | sed 's/.*Quaternion[^[]*//')
    if [ -z "$translation" ]; then
        verdict 7 "описание робота и TF лидара" FAIL "tf2_echo не нашёл base_footprint → lslidar_n10 за 15 с"
    elif [ -z "$urdf" ]; then
        verdict 7 "описание робота и TF лидара" WARN "TF лидара $translation, но в журнале нет «URDF generated»"
    else
        verdict 7 "описание робота и TF лидара" PASS \
            "сдвиг $translation, поворот (xyzw) ${rotation:-?} — сравнить с Humble; ${urdf##*URDF }"
    fi
}

check_odometry_link() {
    local probe summary ok p95 details
    ros_in rtabmap $((WINDOW + 10)) python3 /scripts/odom_tf_ahead.py probe --seconds "$WINDOW"
    probe=$(printf '%s\n' "$ROS_OUT" | grep -E '^\{' | tail -1)
    summary=$(probe_summary "$probe")
    if [ -z "$probe" ] || [ -z "$summary" ]; then
        verdict 8 "звено icp_odom → odom и отставание одометрии" FAIL \
            "пробы нет: $(printf '%s\n' "$ROS_OUT" | tail -1 | cut -c1-160)"
        return
    fi
    IFS='|' read -r ok p95 details <<<"$summary"
    if [ "$ok" != true ]; then
        verdict 8 "звено icp_odom → odom и отставание одометрии" FAIL "ok=false: $details"
    elif [ "$p95" != "?" ] && in_range "$p95" 1000 1000000000; then
        verdict 8 "звено icp_odom → odom и отставание одометрии" FAIL "p95 лага больше 1 с — узел будет молчать: $details"
    else
        verdict 8 "звено icp_odom → odom и отставание одометрии" PASS "$details"
    fi
    printf '%s\n' "$probe" | evidence
}

param_value() {
    # Значение из вывода `ros2 param get`: «String value is: 0.20» → 0.20; параметра нет — пусто.
    awk '/value is:/ {print $NF}' <<<"$1"
}

corridor_thresholds() {
    # Коридор (#6678): ядро rtabmap с правкой 0001 знает OdomF2M/ScanInitMinComplexity, patch_rtabmap_launch ставит
    # icp_odometry пороги 0.20 (совмещение) и 0.02 (первый кадр). В CORRIDOR — подробность для строки 9, в
    # CORRIDOR_WARN — несогласие: ядро с правкой, а пороги не те.
    local init_out init p2p
    CORRIDOR=""
    CORRIDOR_WARN=""
    ros_in rtabmap 20 ros2 param get /rtabmap/icp_odometry OdomF2M/ScanInitMinComplexity
    init_out="$ROS_OUT"
    init=$(param_value "$init_out")
    ros_in rtabmap 20 ros2 param get /rtabmap/icp_odometry Icp/PointToPlaneMinComplexity
    p2p=$(param_value "$ROS_OUT")
    if [ -z "$init" ]; then
        if grep -q 'not available' <<<"$init_out"; then
            CORRIDOR="; коридор: ядро без правки 0001, порог совмещения ${p2p:-?}"
        else
            CORRIDOR="; коридор: пороги icp_odometry не прочитаны"
        fi
    elif [ -n "$p2p" ] && in_range "$p2p" 0.199 0.201 && in_range "$init" 0.0199 0.0201; then
        CORRIDOR="; коридор: пороги 0.20 / 0.02"
    else
        CORRIDOR_WARN="ядро с правкой 0001, но пороги коридора ${p2p:-?} / $init вместо 0.20 / 0.02 — patch_rtabmap_launch"
    fi
}

check_rtabmap() {
    local health log rate
    health=$(docker inspect -f '{{if .State.Health}}{{.State.Health.Status}}{{else}}none{{end}}' rtabmap 2>/dev/null)
    log=$(docker logs rtabmap 2>&1 | nocolor)
    ros_in rtabmap 20 ros2 topic hz /rtabmap/info
    rate=$(rate_of "$ROS_OUT")
    corridor_thresholds
    # Журналы — в grep только here-string: в `printf … | grep -q` под pipefail grep выходит на первом совпадении,
    # printf ловит SIGPIPE (код 141), и условие переворачивается (4.1 набора №3 21.12: «сторож не ждёт odom_tf_ahead»
    # при строке сторожа в журнале rtabmap).
    if grep -q 'Failed to open database' <<<"$log"; then
        verdict 9 "rtabmap: служба и карта" FAIL "«Failed to open database» — карта не открылась"
    elif [ "$health" != healthy ]; then
        verdict 9 "rtabmap: служба и карта" FAIL "health=${health:-нет контейнера}"
    elif [ -z "$rate" ]; then
        verdict 9 "rtabmap: служба и карта" FAIL "/rtabmap/info: $(no_data_reason 20)"
    elif ! grep -q 'сторож процессов: rtabmap, icp_odometry, odom_tf_ahead' <<<"$log"; then
        verdict 9 "rtabmap: служба и карта" WARN \
            "healthy, /rtabmap/info ${rate} Гц, но сторож не ждёт odom_tf_ahead${CORRIDOR_WARN:+; $CORRIDOR_WARN}$CORRIDOR"
    elif [ -n "$CORRIDOR_WARN" ]; then
        verdict 9 "rtabmap: служба и карта" WARN "healthy, /rtabmap/info ${rate} Гц; $CORRIDOR_WARN"
    else
        verdict 9 "rtabmap: служба и карта" PASS "healthy, /rtabmap/info ${rate} Гц, сторож ждёт odom_tf_ahead$CORRIDOR"
    fi
    printf '%s\n' "$log" | grep -E 'patch_rtabmap_launch\]|process_guard\]|odom_tf_ahead\]|Failed|ERROR' | tail -8 | evidence
}

check_guards() {
    local name count traces="" guard agent
    for name in teleop proximity-guard followpath-watchdog perception; do
        count=$(docker logs "$name" 2>&1 | grep -cE 'Traceback|AttributeError')
        if [ "${count:-0}" -gt 0 ]; then
            traces="$traces $name=$count"
        fi
    done
    # Сторож корпуса пишет состояние на первом такте, потом — только смену: судим по последней строке, а не по
    # счёту за 2 мин (испытание 20.12 10:51Z: одна строка «НЕ контролируется» при старте и тишина — сторож был слеп
    # всё время). Строки нет вовсе — такт не идёт.
    guard=$(docker logs proximity-guard 2>&1 | grep -E 'зона под контролем|зона НЕ контролируется' | tail -1)
    agent=$(curl -s --max-time 5 localhost:9108/containers | python3 -c '
import json, sys
try:
    containers = json.load(sys.stdin).get("containers", [])
except ValueError:
    sys.exit(1)
bad = [c.get("name") for c in containers if c.get("health") not in ("healthy", "none") or c.get("state") != "running"]
print(len(containers), " ".join(bad))
' 2>/dev/null)
    if [ -n "$traces" ]; then
        verdict 10 "teleop, сторожа, health-agent, perception" FAIL "Traceback/AttributeError:$traces"
    elif grep -q 'НЕ контролируется' <<<"$guard"; then
        verdict 10 "teleop, сторожа, health-agent, perception" FAIL \
            "сторож корпуса слеп: «нет свежих скана или одометрии — зона НЕ контролируется» — последнее его состояние"
    elif [ -z "$guard" ]; then
        verdict 10 "teleop, сторожа, health-agent, perception" FAIL "сторож корпуса не сообщил состояние зоны: такт не идёт"
    elif [ -z "$agent" ]; then
        verdict 10 "teleop, сторожа, health-agent, perception" FAIL "health-agent не ответил на :9108/containers"
    elif [ -n "${agent#* }" ]; then
        verdict 10 "teleop, сторожа, health-agent, perception" WARN "трасс 0; health-agent: не healthy — ${agent#* }"
    else
        verdict 10 "teleop, сторожа, health-agent, perception" PASS \
            "трасс 0, сторож корпуса: зона под контролем, health-agent: контейнеров ${agent%% *}, все running и healthy/без проверки"
    fi
    {
        docker logs proximity-guard 2>&1 | tail -2
        docker logs followpath-watchdog 2>&1 | grep -E '#4458|#5379' | tail -2
    } | evidence
}

# Строка 11 — нагрузка за окно (#6302, «до/после» правок nav2 и rtabmap): Δ utime+stime процессов из /proc хоста по PID
# из `docker top`, одно окно $WINDOW с на все контейнеры разом. `%cpu` из ps — среднее за жизнь процесса: после
# выкатки его завышает старт (Мотор, 22.12.2026). Проценты — доля одного ядра, как в top.
LOAD_CONTAINERS=(nav2 rtabmap ros2-control proximity-guard followpath-watchdog lslidar zenoh-router perception)
PROC_ROOT="${TRIAL_PROC_ROOT:-/proc}"
# В строку — столько самых занятых процессов; остальные — в сырьё под строкой.
LOAD_SHOWN=10

process_name() {
    # process_name <argv…>: имя для строки 11 — бинарь узла, скрипт или модуль python, «ros2 run/launch»; оболочки —
    # пусто. comm из `docker top` обрезан ядром до 15 знаков (controller_serv), поэтому имя берётся из argv.
    local exe="${1##*/}"
    case "$exe" in
        bash | sh | docker-init | tini | sleep | ros_entrypoint.sh | "") return ;;
        python3* | python)
            shift
            while [ "$#" -gt 0 ]; do
                case "$1" in
                    -m)
                        printf '%s\n' "${2##*.}"
                        return
                        ;;
                    -*) shift ;;
                    *)
                        exe="${1##*/}"
                        if [ "$exe" = ros2 ]; then
                            exe="ros2 ${2:-}"
                        fi
                        printf '%s\n' "${exe%.py}"
                        return
                        ;;
                esac
            done
            ;;
        *) printf '%s\n' "$exe" ;;
    esac
}

cpu_ticks() {
    # cpu_ticks <pid>: utime + stime из /proc/<pid>/stat (поля 14 и 15; имя в скобках бывает с пробелами).
    local stat
    stat=$(cat "$PROC_ROOT/$1/stat" 2>/dev/null) || return 1
    awk '{print $12 + $13}' <<<"${stat##*) }"
}

check_load() {
    local container pid rest name ticks after hz rows shown
    local -a argv=() pids=() names=() before=()
    for container in "${LOAD_CONTAINERS[@]}"; do
        while read -r pid _ rest; do
            [[ "$pid" =~ ^[0-9]+$ ]] || continue
            read -r -a argv <<<"$rest"
            name=$(process_name "${argv[@]}")
            [ -n "$name" ] || continue
            ticks=$(cpu_ticks "$pid") || continue
            pids+=("$pid")
            names+=("$name")
            before+=("$ticks")
        done < <(docker top "$container" -eo pid,comm,args 2>/dev/null)
    done
    if [ "${#pids[@]}" -eq 0 ]; then
        verdict 11 "нагрузка (в отчёт)" INFO "процессов не нашёл: docker top ${LOAD_CONTAINERS[*]} пуст"
        return
    fi
    sleep "$WINDOW"
    hz=$(getconf CLK_TCK 2>/dev/null || echo 100)
    # «доля ядра|МБ|имя» по процессам; одноимённые (ros2 run …, два lifecycle_probe) — вместе.
    rows=$(for i in "${!pids[@]}"; do
        after=$(cpu_ticks "${pids[$i]}") || continue
        awk -v ticks="$((after - before[i]))" -v hz="$hz" -v window="$WINDOW" -v name="${names[$i]}" \
            -v rss="$(awk '/^VmRSS:/ {print $2}' "$PROC_ROOT/${pids[$i]}/status" 2>/dev/null)" \
            'BEGIN {printf "%.2f|%d|%s\n", ticks * 100 / hz / window, (rss + 0) / 1024, name}'
    done | awk -F'|' '{cpu[$3] += $1; mb[$3] += $2} END {for (n in cpu) printf "%.1f|%d|%s\n", cpu[n], mb[n], n}' \
        | sort -t'|' -k1,1nr -k3,3)
    shown=$(awk -F'|' -v top="$LOAD_SHOWN" 'NR <= top {printf "%s %s%% %d МБ; ", $3, $1, $2}' <<<"$rows")
    verdict 11 "нагрузка (в отчёт)" INFO "за $WINDOW с: ${shown%; }"
    awk -F'|' '{printf "%s %s%% %d МБ\n", $3, $1, $2}' <<<"$rows" | evidence
    docker stats --no-stream --format '{{.Name}} {{.CPUPerc}} {{.MemUsage}}' 2>/dev/null | sort | evidence
    if awk -F'|' '$3 == "odom_tf_ahead" && $1 > 15 {found = 1} END {exit !found}' <<<"$rows"; then
        echo "    odom_tf_ahead больше 15 % ядра — сказать Мотору (не откат)"
    fi
}

echo "Main Pi $(hostname), $(date -u +%Y-%m-%dT%H:%M:%SZ) UTC, ждём $DISTRO${COMMIT:+, коммит $COMMIT}, окно $WINDOW с"
check_containers
check_rmw_zenoh
check_ros2_control
check_wheels
check_wheel_limit
check_lidar
check_lidar_tf
check_odometry_link
check_rtabmap
check_guards
check_load
echo "Итог: FAIL — $FAILS"
[ "$FAILS" -eq 0 ]
