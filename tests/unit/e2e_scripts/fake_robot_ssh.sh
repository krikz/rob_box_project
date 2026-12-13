#!/bin/bash
# fake_robot_ssh.sh — подставной робот для ROBOT_SSH_OVERRIDE (ADR-0057, PR #3211).
#
# e2e_voice_test.sh зовёт ``${ROBOT_SSH} "<команда для удалённого shell>"``
# (один аргумент). Этот фейк исполняет ту же строку локальным bash, но
# ``docker`` и ``ros2`` в нём — фейки с СОСТОЯНИЕМ в каталоге
# $FAKE_ROBOT_STATE. Строка разбирается так же, как её разбирал бы shell
# робота, поэтому robot_ros() (printf %q + eval, ADR-0129) проходит
# настоящие два уровня разбора, а не матчится подстрокой.
#
# Семантика параметров — та же, что у FAKE_ROBOT в
# test_issue_2890_act_isolation.py (изоляция акта #2890, 54d1a6f8):
#   * параметр узла лежит файлом $FAKE_ROBOT_STATE/param_<node><name>;
#   * ``ros2 param set <node> e2e_mode true`` при прежнем false пишет в
#     $FAKE_ROBOT_STATE/events строку ``WIPE <node>`` (узел стирает e2e-базу);
#   * #3904: режим e2e один — ``e2e_mode_applied`` последователя (/mcp_server)
#     повторяет ``e2e_mode`` владельца /speaker_id_node; таймер снятия
#     ``e2e_release_after_s`` хранится как Double;
#   * ``ros2 service call /dialog/control ... action: 2 ... set_by: tars`` (сброс сессии v2) пишет
#     ``RESET /dialog_node`` и отвечает ``ok=True, epoch=1``; при FAKE_V2_RESET_REJECT=1 — ``ok=False``,
#     харнесс обязан упасть E2E_FATAL;
#   * ``ros2 param get`` печатает то, что печатает ros2cli:
#     «Boolean value is: True|False» / «String value is: <v>».
#
# Часы робота — одни на ``date`` и на метки ``{NOW-x}`` в логе. Раньше ``date +%s.%N``
# отдавал часы хоста, а ``{NOW-x}`` считался от ``date`` внутри awk: два источника, и
# харнесс, который честно спит по разнице часов робота и метки лога (``barge_hold``),
# в тесте видел разницу ноль. Смещение — $FAKE_ROBOT_SKEW_S (секунды, по умолчанию 0).
#
# Логи контейнера voice-assistant (``docker logs voice-assistant ...``) —
# содержимое $FAKE_ROBOT_LOG (если задан) плюс $FAKE_ROBOT_STATE/pid1_stdout (stdout PID-1, как у настоящего
# docker logs; #4951 — инъекция пишет туда строку «ПРИНЯТО») плюс $FAKE_ROBOT_STATE/reaction_log
# (ход робота на инъекцию, #4951: шаблон ``inject_reaction`` разворачивает ros_stubs/rclpy при реплике
# с provider="e2e_harness"; нет шаблона — робот на инъекцию не реагирует).
# ``echo X > /proc/1/fd/1`` внутри
# ``docker exec voice-assistant`` дописывается в $FAKE_ROBOT_STATE/pid1_stdout
# (НЕ в /proc/1/fd/1 машины, на которой идёт тест). Каждая строка вызова
# журналируется в $FAKE_ROBOT_STATE/ssh_calls.
#
# Всё, что фейк не умеет, — громкая ошибка (rc=97 + stderr), а не тихий успех.
#
# Env:
#   FAKE_ROBOT_STATE     — каталог состояния (обязателен)
#   FAKE_ROBOT_LOG       — файл «docker logs voice-assistant» (необязателен)
#   FAKE_V2_RESET_REJECT — 1: /dialog/control reset отвечает ok=False
#
# Музыка (issue #3871): ``docker exec voice-assistant ... python3`` идёт с фейковым
# rclpy из ros_stubs/ (см. там docstring): файл $FAKE_ROBOT_STATE/music_state.json —
# latched /voice/music/state (нет файла — плеер молчал), mcp_calls — журнал /mcp/execute.
#   FAKE_MUSIC_STUCK=1       — стоп-тул отвечает ok, а музыка продолжает играть
#   FAKE_MUSIC_STOP_DELAY=N  — секунд до idle после стоп-тула
#   FAKE_NO_SIGN=1           — у харнесса нет секрета /mcp/execute
# Сессия (issue #3989): $FAKE_ROBOT_STATE/session_state.json — latched /dialog/session, utterances — журнал
# /voice/stt/utterance; FAKE_UNSILENCE_STUCK=1 — «говори» тишину не снимает. Параметры /tts_node yandex_speed,
# minimax_speed, pitch_shift (#4027) — файлы, как у остальных параметров.
# Голос (issue #5548): $FAKE_ROBOT_STATE/tts_voice_state.json — файл выбора голоса tts_node
# (/data/tts_voice_state.json в контейнере; нет файла — голос не выбирали). ``docker exec voice-assistant cat`` его
# читает, тул set_voice (ros_stubs/rclpy) пишет, как VoiceOwner. ``/tts_node provider`` — файл параметра, по умолчанию
# minimax.   FAKE_VOICE_REJECT=1 — set_voice отвечает отказом (голос недоступен) и файл не трогает.
# Сброс сессии (``/dialog/control`` action 2) переписывает выбранный голос на голос робота по умолчанию
# minimax/male-qn-qingse — как SceneDirector (ADR-0150 A10), без строки тула в журнале.
set -u
: "${FAKE_ROBOT_STATE:?fake_robot_ssh.sh: FAKE_ROBOT_STATE не задан}"
mkdir -p "$FAKE_ROBOT_STATE"
printf '%s\n' "$*" >> "$FAKE_ROBOT_STATE/ssh_calls"

# date робота: тот же now, от которого awk ниже разворачивает ``{NOW-x}``. Хостовый date
# остаётся для всего, что фейк зовёт сам (timeout, awk -v now).
_robot_date() {
    local fmt="${1:-}" off="${FAKE_ROBOT_SKEW_S:-0}"
    # LC_ALL=C: ru_RU печатает десятичную запятую, и barge_hold отбрасывает часы робота
    # как «не число» (case *[!0-9.]*), засыпая по E2E_ANCHOR_NOW -- то есть не засыпая.
    case "$fmt" in
        "+%s.%N") LC_ALL=C awk -v off="$off" 'BEGIN{printf "%.9f\n", systime() + off}' ;;
        "+%s") LC_ALL=C awk -v off="$off" 'BEGIN{printf "%d\n", systime() + off}' ;;
        "-u +%Y-%m-%dT%H:%M:%SZ" | "+%Y-%m-%dT%H:%M:%SZ")
            LC_ALL=C awk -v off="$off" 'BEGIN{print strftime("%Y-%m-%dT%H:%M:%SZ", systime() + off, 1)}' ;;
        *) return 1 ;;
    esac
}

_HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
_STUBS="$_HERE/ros_stubs"
_SRC="$(cd "$_HERE/../../.." && pwd)/src"
# rob_box_voice.core.__init__ тянет rob_box_dialog / rob_box_core (в контейнере они установлены).
# ADR-0167 Ш1г: связка хода (парсер снимка плеера, каталог голосов) - в rob_box_dialog_host.
_VOICE_SRC="$_SRC/rob_box_voice:$_SRC/rob_box_dialog_host:$_SRC/rob_box_dialog:$_SRC/rob_box_core"

_unsupported() {
    echo "fake_robot_ssh: не поддержано: $*" >&2
    echo "UNSUPPORTED $*" >> "$FAKE_ROBOT_STATE/events"
    return 97
}

_pfile() {  # $1=node $2=name
    printf '%s/param_%s\n' "$FAKE_ROBOT_STATE" "$(printf '%s%s' "$1" "$2" | tr '/' '_')"
}

# _expand_now FILE — метки ``{NOW-x}`` в строках FILE -> ROS-время «x секунд назад» по часам фейк-робота.
_expand_now() {
    LC_ALL=C awk -v now="$(_robot_date "+%s.%N")" '
        { while (match($0, /\{NOW-[0-9.]+\}/)) {
              d = substr($0, RSTART + 5, RLENGTH - 6)
              $0 = substr($0, 1, RSTART - 1) sprintf("%.2f", now - d) substr($0, RSTART + RLENGTH) }
          print }' "$1"
}

# ``/ros_scripts/ros_tool.sh -t N ros2 service call ...`` (#5516): на роботе срок команды считает ros_tool.sh в
# контейнере. Здесь ros2 -- функция: ключи скрипта снимаются, команда зовётся напрямую. Команду со сроком через
# ``timeout N ros2 ...`` фейк не понимает намеренно: такой срок CLI под rmw_zenoh не останавливает.
# shellcheck disable=SC2329  # зовётся из строки робота через eval
/ros_scripts/ros_tool.sh() {
    while [ $# -gt 0 ]; do
        case "$1" in -t | -m) shift 2 ;; *) break ;; esac
    done
    "$@"
}

ros2() {  # ros2 param set|get <node> <name> [value] [--no-daemon] | ros2 service call /dialog/control ... | ros2 topic hz
    if [ "${1:-}" = "service" ]; then
        case "$*" in
            *"call /dialog/control "*"action: 2"*"set_by: tars"*)
                if [ "${FAKE_V2_RESET_REJECT:-0}" = "1" ]; then
                    echo "rob_box_dialog_msgs.srv.DialogControl_Response(ok=False, epoch=0, scenes=[])"
                else
                    echo "RESET /dialog_node" >> "$FAKE_ROBOT_STATE/events"
                    # #5548: сброс сессии возвращает голос робота по умолчанию (SceneDirector, ADR-0150 A10) --
                    # просьбой владельцу голоса, без тула set_voice. Голос не выбирали (файла нет) -- просить нечего.
                    if [ -f "$FAKE_ROBOT_STATE/tts_voice_state.json" ]; then
                        printf '%s' '{"provider": "minimax", "requested": "male-qn-qingse", "applied": "male-qn-qingse"}' \
                            > "$FAKE_ROBOT_STATE/tts_voice_state.json"
                    fi
                    echo "rob_box_dialog_msgs.srv.DialogControl_Response(ok=True, epoch=1, scenes=[])"
                fi
                return 0 ;;
        esac
    fi
    if [ "${1:-}" = "topic" ] && [ "${2:-}" = "hz" ]; then
        # Проба здоровья (observe_step): /scan и /odom на фейк-роботе никто не публикует. Настоящая команда печатает
        # предупреждение и работает до срока ros_tool.sh -t (код 124); здесь то же, без ожидания.
        echo "WARNING: topic [${3:-}] does not appear to be published yet"
        return 124
    fi
    [ "${1:-}" = "param" ] || { _unsupported "ros2 $*"; return; }
    local verb="${2:-}" node="${3:-}" name="${4:-}" value="${5:-}" f was
    f="$(_pfile "$node" "$name")"
    case "$verb:$name" in
        set:e2e_mode)
            was="$(cat "$f" 2>/dev/null || echo false)"
            if [ "$was" = "false" ] && [ "$value" = "true" ]; then
                echo "WIPE $node" >> "$FAKE_ROBOT_STATE/events"
                # #5031: переход OFF->ON стирает e2e-БД (как узел, #2890).
                # Пути задаёт тест — боевую /data фейк не трогает.
                if [ -n "${FAKE_E2E_DBS:-}" ]; then
                    # shellcheck disable=SC2086
                    rm -f $FAKE_E2E_DBS
                fi
            fi
            echo "$value" > "$f"
            echo "Set parameter successful"
            ;;
        get:e2e_mode)
            if [ "$(cat "$f" 2>/dev/null || echo false)" = "true" ]; then
                echo "Boolean value is: True"
            else
                echo "Boolean value is: False"
            fi
            ;;
        get:e2e_db_path)
            echo "String value is: $(cat "$f" 2>/dev/null)"
            ;;
        get:provider)
            # #5548: провайдер TTS из конфига /tts_node (дефолт робота -- minimax)
            echo "String value is: $(cat "$f" 2>/dev/null || echo minimax)"
            ;;
        set:e2e_db_path | set:e2e_release_after_s)
            echo "$value" > "$f"
            echo "Set parameter successful"
            ;;
        get:e2e_release_after_s)
            echo "Double value is: $(cat "$f" 2>/dev/null || echo 0.0)"
            ;;
        set:yandex_speed | set:minimax_speed | set:pitch_shift)
            # #4027: скорость/тон /tts_node (Double, по умолчанию 1.0 -- tts_node.yaml)
            echo "$value" > "$f"
            echo "Set parameter successful"
            ;;
        get:yandex_speed | get:minimax_speed | get:pitch_shift)
            echo "Double value is: $(cat "$f" 2>/dev/null || echo 1.0)"
            ;;
        get:e2e_mode_applied)
            if [ "$(cat "$(_pfile /speaker_id_node e2e_mode)" 2>/dev/null || echo false)" = "true" ]; then
                echo "Boolean value is: True"
            else
                echo "Boolean value is: False"
            fi
            ;;
        *)
            _unsupported "ros2 $*"
            ;;
    esac
}

docker() {
    local sub="${1:-}" container="${2:-}"
    case "$sub:$container" in
        logs:voice-assistant)
            # #3857: события v2 (``📊 [turn] ... stage=done``, ``🗣️ SpeechEvent started|finished
            # speech_id=...``). Метка ``{NOW-3.5}`` в логе -- «3.5 с назад» по часам фейк-робота:
            # харнесс сравнивает ROS-время строки с ``date +%s.%N`` робота.
            [ -n "${FAKE_ROBOT_LOG:-}" ] && _expand_now "$FAKE_ROBOT_LOG"
            # #4951: настоящий ``docker logs`` отдаёт stdout PID-1 вместе с логом ноды, а харнесс пишет
            # строку приёма инъекции в ``/proc/1/fd/1`` (в фейке -- pid1_stdout). Без этого судья
            # инъекции не увидит «✅ ПРИНЯТО (e2e_harness)» и шаг станет injection_unverified.
            [ -f "$FAKE_ROBOT_STATE/pid1_stdout" ] && cat "$FAKE_ROBOT_STATE/pid1_stdout"
            # #4951: ход робота на инъекцию харнесса (шаблон inject_reaction, пишет ros_stubs/rclpy при
            # публикации с provider="e2e_harness"). Идёт ПОСЛЕ строки приёма -- как в жизни, где судья
            # видит [turn] после «ПРИНЯТО». Шаблона нет -- робот не реагирует, это честный FAIL теста.
            [ -f "$FAKE_ROBOT_STATE/reaction_log" ] && _expand_now "$FAKE_ROBOT_STATE/reaction_log"
            return 0
            ;;
        exec:voice-assistant)
            # #5548: docker exec voice-assistant cat /data/tts_voice_state.json -- файл выбора голоса tts_node;
            # нет файла -- rc 1, как у cat в контейнере.
            if [ "$#" -eq 4 ] && [ "${3:-}" = "cat" ] && [ "${4:-}" = "/data/tts_voice_state.json" ]; then
                cat "$FAKE_ROBOT_STATE/tts_voice_state.json" 2>/dev/null
                return
            fi
            # docker exec voice-assistant bash -lc|-c <cmd> | sh -c <cmd> (#3710: копия e2e-БД дикторов tar'ом)
            case "${3:-}" in bash | sh) ;; *) _unsupported "docker $*"; return ;; esac
            local cmd="${5:-}"
            cmd="${cmd//\/proc\/1\/fd\/1/$FAKE_ROBOT_STATE/pid1_stdout}"
            # source ROS-окружения на роботе — в фейке no-op (вызывается
            # из $cmd через eval, shellcheck этого не видит).
            # shellcheck disable=SC2329
            (
                source() { :; }
                # python3 внутри «контейнера» (подписанный /mcp/execute, снимок /voice/music/state --
                # issue #3871): ROS нет, поэтому rclpy/std_msgs/rob_box_mcp_tools -- фейки из
                # ros_stubs/, а чистый парсер снимка -- НАСТОЯЩИЙ rob_box_dialog_host.music_player_state.
                # shellcheck disable=SC2329
                python3() {
                    PYTHONIOENCODING=utf-8 PYTHONPATH="$_STUBS:$_VOICE_SRC${PYTHONPATH:+:$PYTHONPATH}" command python3 "$@"
                }
                eval "$cmd"
            )
            ;;
        logs:* | exec:* | ps:*)
            # Других контейнеров (telegram-bot и т.п.) на фейк-роботе нет.
            return 1
            ;;
        *)
            _unsupported "docker $*"
            ;;
    esac
}

# ``date ...`` робота — его часы, не хоста (см. _robot_date). Не наш формат — настоящий date.
case "$1" in
    "date +%s.%N" | "date +%s" | "date -u +%Y-%m-%dT%H:%M:%SZ" | "date +%Y-%m-%dT%H:%M:%SZ")
        _robot_date "${1#date }"
        exit $? ;;
esac
eval "$1"
