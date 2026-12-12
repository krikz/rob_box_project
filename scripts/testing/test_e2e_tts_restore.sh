#!/usr/bin/env bash
# Unit-тест remember_robot_tts_voice() и restore_robot_tts_default() (issue #3248, #5548).
#
# Зачем: voice_core_suite_v1 mv01 переключает робота на Yandex «alena», и
# после run 36775544782 голос так и остался из акта — set_provider
# персистится в /data/tts_provider_state.json. Харнесс в trap EXIT обязан
# вернуть голос в обход LLM, но ТОЛЬКО если за прогон голос реально меняли
# (строки вызова, а не имя тула в дампе каталога tools(N)).
# #5548: возвращается голос, стоявший ДО акта (файл выбора голоса tts_node),
# а не дефолт провайдера — 12.12.2026 владелец дважды за час остался без
# своего Russian_ReliableMan (run 48959991751, марафон 48962754881/48963919012).
#
# Покрытые случаи:
#   1. E2E_RUN_BEFORE пуст -> ничего не делаем;
#   2. в логе только дамп каталога «tools(61): …set_voice…» -> робот не трогаем;
#   3. голос до акта не прочитан (файла нет) + «[set_voice] voice=…» в логе ->
#      set_voice(дефолт провайдера из /tts_node provider), в логе сказано почему дефолт;
#   4. /mcp/result с success=false или пустой -> громкое «НЕ возвращён»;
#   5. /tts_node provider не прочитан -> громко, вызова нет;
#   6. код, уходящий в контейнер base64-строкой, компилируется, берёт
#      провайдера из argv[1] и голос из argv[2];
#   7. голос до акта прочитан -> set_voice(этот голос, его провайдер), параметр
#      /tts_node provider не нужен; в логе — что именно вернули;
#   8. id голоса с пробелами и скобками доходит до контейнера байт в байт;
#   9. до акта стояла Химера -> возврат идёт (списка провайдеров в харнессе нет);
#  10. битый файл выбора / провайдер с метасимволами оболочки -> в командную
#      строку не попадает;
#  11. путь файла выбора в харнессе тот же, что в конфиге tts_node;
#  12. код для контейнера ИСПОЛНЯЕТСЯ (rclpy и подпись подменены): в /mcp/execute
#      уходит set_voice с голосом и провайдером до акта, а при «-» — дефолт провайдера;
#  13. голос сменился БЕЗ строки тула в журнале (сброс сессии в начале акта возвращает
#      голос по умолчанию, ADR-0150 A10; run 48974601581) -> возврат всё равно идёт:
#      после акта сверяется сам файл выбора;
#  14. наследующий акт (сессию не сбрасывает): use_robot_default_voice_for_act ставит голос
#      робота по умолчанию на время акта, если до акта стоял выбранный голос.
#
# Офлайн: source e2e_voice_lib.sh + свои robot_ros()/log()/ROBOT_SSH.
# Запуск: bash scripts/testing/test_e2e_tts_restore.sh
# Exit:   0 = PASS, N>0 = N failed assertions.
set -u

SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
REPO_ROOT="$(cd "$SCRIPT_DIR/../.." && pwd)"
LIB="$REPO_ROOT/scripts/ci/e2e/e2e_voice_lib.sh"

[ -f "$LIB" ] || { printf 'FATAL: отсутствует %s\n' "$LIB"; exit 1; }
# shellcheck disable=SC1090
source "$LIB" 2>/dev/null
type restore_robot_tts_default >/dev/null 2>&1 || { echo "FATAL: restore_robot_tts_default не определена"; exit 2; }
type remember_robot_tts_voice >/dev/null 2>&1 || { echo "FATAL: remember_robot_tts_voice не определена"; exit 2; }
type use_robot_default_voice_for_act >/dev/null 2>&1 || { echo "FATAL: use_robot_default_voice_for_act не определена"; exit 2; }

PASS=0
FAIL=0
ok()  { printf 'OK   %s\n' "$1"; PASS=$((PASS + 1)); }
bad() { printf 'FAIL %s\n' "$1"; FAIL=$((FAIL + 1)); }

WORKDIR="$(mktemp -d)"
trap 'rm -rf "$WORKDIR"' EXIT

log() { printf '%s\n' "$*" >> "$WORKDIR/log.txt"; }
# Стаб ssh: журнал контейнера либо файл выбора голоса (нет файла — rc 1, как у cat в контейнере).
fake_ssh() {
    case "$*" in
        *"docker exec voice-assistant cat '${E2E_TTS_VOICE_STATE_FILE}'"*)
            [ -f "$WORKDIR/voice_state.json" ] || return 1
            cat "$WORKDIR/voice_state.json"
            ;;
        *"docker logs voice-assistant"*) cat "$WORKDIR/docker_logs.txt" ;;
        *) printf 'неожиданная команда ssh: %s\n' "$*" >> "$WORKDIR/unexpected_ssh.txt" ;;
    esac
}
ROBOT_SSH="fake_ssh"
# Настоящий robot_ros берёт ОДНУ строку и отдаёт её eval'у на роботе — стаб
# разбирает её тем же eval'ом в argv и записывает по аргументу на строку:
# так тест ловит и поломанное квотирование (а не только содержимое).
robot_ros() {
    case "$1" in
        "python3 -c "*)
            eval "set -- $1"
            printf '%s\n' "$@" > "$WORKDIR/py_args.txt"
            cat "$WORKDIR/mcp_out.txt"
            return 0
            ;;
    esac
    case "$*" in
        *"ros2 param get '/tts_node' 'provider'"*)
            : > "$WORKDIR/provider_param_read.txt"
            [ -s "$WORKDIR/provider.txt" ] && echo "String value is: $(cat "$WORKDIR/provider.txt")"
            ;;
    esac
}

# $1 = журнал контейнера, $2 = /tts_node provider, $3 = вывод вызова set_voice,
# $4 = содержимое файла выбора голоса до акта («-» — файла нет).
reset_case() {
    : > "$WORKDIR/log.txt"
    rm -f "$WORKDIR/py_args.txt" "$WORKDIR/provider_param_read.txt" "$WORKDIR/voice_state.json"
    printf '%s' "$1" > "$WORKDIR/docker_logs.txt"
    printf '%s' "$2" > "$WORKDIR/provider.txt"
    printf '%s\n' "$3" > "$WORKDIR/mcp_out.txt"
    [ "${4:--}" = "-" ] || printf '%s' "$4" > "$WORKDIR/voice_state.json"
    remember_robot_tts_voice
}
voice_arg() { sed -n '5p' "$WORKDIR/py_args.txt" | base64 -d 2>/dev/null; }   # голос, ушедший в контейнер
# Что лежит в файле выбора ПОСЛЕ акта («-» — файла нет): зовётся после reset_case, до restore_robot_tts_default.
voice_after_act() {
    rm -f "$WORKDIR/voice_state.json"
    [ "$1" = "-" ] || printf '%s' "$1" > "$WORKDIR/voice_state.json"
}

CATALOG_DUMP="[dialogue_node-4]   tools(61): add_music_material, set_voice, set_tts_provider, speak_text"
SET_VOICE_LINE="[mcp_server-10] [INFO] [1790801748.271554909] [mcp_server]: [set_voice] [set_voice] voice='alena' provider=yandex default=anton switched=True"
# Ответ set_voice — как у тула сейчас (outcome_data: voice_applied) и как до ADR-0150 PR-4 ч.3 (voice_set).
ok_json() {  # $1 = провайдер, $2 = применённый голос
    printf '{"tool_name": "set_voice", "request_id": "e2e-tts-restore-x", "result": {"success": true, "data": {"status": "applied", "voice_requested": "%s", "voice_applied": "%s", "provider": "%s", "provider_switched": true}}}' "$2" "$2" "$1"
}
OK_JSON="$(ok_json minimax male-qn-qingse)"
OK_JSON_OLD='{"tool_name": "set_voice", "request_id": "e2e-tts-restore-x", "result": {"success": true, "data": {"status": "ok", "voice_set": "male-qn-qingse", "provider": "minimax", "provider_switched": true}}}'
FAIL_JSON='{"tool_name": "set_voice", "request_id": "e2e-tts-restore-x", "result": {"success": false, "error": "voice_unavailable"}}'
OWNER_STATE='{"provider": "minimax", "requested": "надёжного мужчины", "applied": "Russian_ReliableMan"}'

# 1. Нет E2E_RUN_BEFORE.
reset_case "$SET_VOICE_LINE" "minimax" "$OK_JSON"
E2E_RUN_BEFORE="" restore_robot_tts_default
[ ! -f "$WORKDIR/py_args.txt" ] && ok "1: без E2E_RUN_BEFORE робот не трогаем" || bad "1: вызов при пустом E2E_RUN_BEFORE"

E2E_RUN_BEFORE="2026-09-30T20:51:56Z"

# 2. Только дамп каталога — не доказательство смены голоса.
reset_case "$CATALOG_DUMP" "minimax" "$OK_JSON" "$OWNER_STATE"
restore_robot_tts_default
if [ ! -f "$WORKDIR/py_args.txt" ] && grep -q "не меняли" "$WORKDIR/log.txt"; then
    ok "2: дамп tools(N) с set_voice не запускает восстановление"
else
    bad "2: восстановление по имени тула в каталоге (тавтология)"
fi

# 3. Голос до акта не прочитан (файла нет) -> дефолт провайдера из конфига, в логе сказано почему.
reset_case "$CATALOG_DUMP
$SET_VOICE_LINE" "minimax" "zenoh INFO noise line
$OK_JSON"
grep -q "голос до акта: .*пуст или не прочитан" "$WORKDIR/log.txt" \
    && ok "3: нет файла выбора — в логе до акта сказано, что вернётся дефолт" \
    || bad "3: нет строки о непрочитанном голосе: $(cat "$WORKDIR/log.txt")"
restore_robot_tts_default
if [ -f "$WORKDIR/py_args.txt" ] && [ "$(sed -n '4p' "$WORKDIR/py_args.txt")" = "minimax" ] \
    && [ "$(sed -n '5p' "$WORKDIR/py_args.txt")" = "-" ]; then
    ok "3: set_voice зовётся с провайдером /tts_node provider (minimax) и дефолтным голосом («-»)"
else
    bad "3: нет вызова или не те аргументы: $(sed -n '4,5p' "$WORKDIR/py_args.txt" 2>/dev/null | tr '\n' ' ')"
fi
if grep -q "возвращён дефолт.*provider=minimax voice=male-qn-qingse (голос до акта не прочитан" "$WORKDIR/log.txt"; then
    ok "3: успех залогирован с provider/voice из /mcp/result и причиной дефолта"
else
    bad "3: нет строки успеха: $(cat "$WORKDIR/log.txt")"
fi

# 3b. Ответ тула в формате до VoiceOutcome (voice_set) тоже читается.
reset_case "$SET_VOICE_LINE" "minimax" "$OK_JSON_OLD"
restore_robot_tts_default
grep -q "возвращён дефолт.*provider=minimax voice=male-qn-qingse " "$WORKDIR/log.txt" \
    && ok "3b: голос из ответа старого формата (voice_set) попал в лог" \
    || bad "3b: голос в логе пуст: $(cat "$WORKDIR/log.txt")"

# 4. /mcp/result success=false -> громко.
reset_case "$SET_VOICE_LINE" "minimax" "$FAIL_JSON"
restore_robot_tts_default
grep -q "НЕ возвращён (voice_unavailable)" "$WORKDIR/log.txt" \
    && ok "4: провал set_voice громко в логе" \
    || bad "4: провал не залогирован: $(cat "$WORKDIR/log.txt")"

# 4b. Таймаут/пустой ответ -> тоже громко.
reset_case "$SET_VOICE_LINE" "minimax" ""
restore_robot_tts_default
grep -q "НЕ возвращён" "$WORKDIR/log.txt" \
    && ok "4b: пустой ответ /mcp/result громко в логе" \
    || bad "4b: пустой ответ не залогирован: $(cat "$WORKDIR/log.txt")"

# 4c. Провал возврата голоса владельца называет, какой голос не вернулся.
reset_case "$SET_VOICE_LINE" "minimax" "$FAIL_JSON" "$OWNER_STATE"
restore_robot_tts_default
grep -q "голос до акта (minimax/Russian_ReliableMan) НЕ возвращён (voice_unavailable)" "$WORKDIR/log.txt" \
    && ok "4c: провал называет голос владельца, который не вернулся" \
    || bad "4c: в провале нет голоса владельца: $(cat "$WORKDIR/log.txt")"

# 5. Голос до акта не прочитан и провайдер не прочитан -> громко, без вызова.
reset_case "$SET_VOICE_LINE" "" "$OK_JSON"
restore_robot_tts_default
if [ ! -f "$WORKDIR/py_args.txt" ] && grep -q "не прочитан" "$WORKDIR/log.txt"; then
    ok "5: без /tts_node provider — громкий отказ, без вызова"
else
    bad "5: ожидали громкий отказ без вызова"
fi

# 6. Код для контейнера компилируется, берёт провайдера из argv[1] и голос из argv[2].
reset_case "$SET_VOICE_LINE" "yandex" "$OK_JSON"
restore_robot_tts_default
[ "$(wc -l < "$WORKDIR/py_args.txt" | tr -d ' ')" = "5" ] \
    && ok "6: eval разбирает команду ровно в 5 аргументов (python3 -c <код> <провайдер> <голос>)" \
    || bad "6: квотирование сломано: $(cat "$WORKDIR/py_args.txt" | head -c 300)"
code_arg="$(sed -n '3p' "$WORKDIR/py_args.txt")"
b64="$(printf '%s' "$code_arg" | sed -E "s/.*b64decode\('([^']*)'\).*/\1/")"
if printf '%s' "$b64" | base64 -d 2>/dev/null | python3 -c 'import sys
src = sys.stdin.read()
compile(src, "<e2e_tts_restore>", "exec")
assert "sys.argv[1]" in src and "sys.argv[2]" in src and "\"set_voice\"" in src and "sender=\"harness\"" in src
' 2>/dev/null; then
    ok "6: base64-код компилируется, зовёт set_voice от sender=harness, провайдер из argv[1], голос из argv[2]"
else
    bad "6: base64-код не компилируется или не тот контракт"
fi
[ "$(sed -n '4p' "$WORKDIR/py_args.txt")" = "yandex" ] \
    && ok "6: провайдер берётся из конфига, не хардкодом" \
    || bad "6: провайдер не из конфига"

# 7. Голос до акта прочитан -> возвращается он, а не дефолт провайдера (#5548).
reset_case "$SET_VOICE_LINE" "yandex" "$(ok_json minimax Russian_ReliableMan)" "$OWNER_STATE"
grep -q "голос до акта: minimax/Russian_ReliableMan" "$WORKDIR/log.txt" \
    && ok "7: голос до акта прочитан из файла выбора и назван в логе" \
    || bad "7: нет строки «голос до акта»: $(cat "$WORKDIR/log.txt")"
restore_robot_tts_default
if [ "$(sed -n '4p' "$WORKDIR/py_args.txt" 2>/dev/null)" = "minimax" ] && [ "$(voice_arg)" = "Russian_ReliableMan" ]; then
    ok "7: set_voice зовётся с голосом и провайдером до акта (minimax/Russian_ReliableMan)"
else
    bad "7: ушло не то: провайдер '$(sed -n '4p' "$WORKDIR/py_args.txt" 2>/dev/null)', голос '$(voice_arg)'"
fi
[ ! -f "$WORKDIR/provider_param_read.txt" ] \
    && ok "7: /tts_node provider не читается — провайдер взят из голоса до акта, а не из конфига (yandex)" \
    || bad "7: харнесс читал /tts_node provider, хотя голос до акта известен"
grep -q "возвращён голос до акта.*provider=minimax voice=Russian_ReliableMan" "$WORKDIR/log.txt" \
    && ok "7: в логе названо, что вернули голос до акта" \
    || bad "7: нет строки о возврате голоса до акта: $(cat "$WORKDIR/log.txt")"
grep -q "возвращён дефолт" "$WORKDIR/log.txt" \
    && bad "7: в логе «возвращён дефолт», хотя вернули голос владельца" \
    || ok "7: слова «дефолт» в логе нет"

# 8. id с пробелами и скобками доходит до контейнера байт в байт, команда не разваливается.
CAST_VOICE="Chinese (Mandarin)_Gentle_Senior"
reset_case "$SET_VOICE_LINE" "minimax" "$(ok_json minimax "$CAST_VOICE")" \
    "{\"provider\": \"minimax\", \"requested\": \"$CAST_VOICE\", \"applied\": \"$CAST_VOICE\"}"
restore_robot_tts_default
if [ "$(wc -l < "$WORKDIR/py_args.txt" | tr -d ' ')" = "5" ] && [ "$(voice_arg)" = "$CAST_VOICE" ]; then
    ok "8: «$CAST_VOICE» ушёл одним аргументом без искажений"
else
    bad "8: id с пробелами/скобками испорчен: '$(voice_arg)' (аргументов $(wc -l < "$WORKDIR/py_args.txt" | tr -d ' '))"
fi

# 9. До акта стояла Химера -> возврат идёт: списка провайдеров в харнессе нет, решает каталог на роботе.
reset_case "$SET_VOICE_LINE" "minimax" "$(ok_json chimera chimera_child)" \
    '{"provider": "chimera", "requested": "химера детская", "applied": "chimera_child"}'
restore_robot_tts_default
if [ "$(sed -n '4p' "$WORKDIR/py_args.txt" 2>/dev/null)" = "chimera" ] && [ "$(voice_arg)" = "chimera_child" ] \
    && grep -q "возвращён голос до акта.*provider=chimera voice=chimera_child" "$WORKDIR/log.txt"; then
    ok "9: Химера до акта — возвращена Химера"
else
    bad "9: Химера не возвращена: $(cat "$WORKDIR/log.txt")"
fi

# 10. Битый файл выбора = не прочитан; провайдер с метасимволами оболочки в командную строку не попадает.
reset_case "$SET_VOICE_LINE" "minimax" "$OK_JSON" '{not json'
restore_robot_tts_default
if [ "$(sed -n '4p' "$WORKDIR/py_args.txt" 2>/dev/null)" = "minimax" ] && [ "$(sed -n '5p' "$WORKDIR/py_args.txt")" = "-" ]; then
    ok "10: битый файл выбора — дефолт провайдера, как без файла"
else
    bad "10: битый файл выбора обработан не как «не прочитан»"
fi
reset_case "$SET_VOICE_LINE" "minimax" "$OK_JSON" '{"provider": "minimax; touch /tmp/pwned", "applied": "x"}'
restore_robot_tts_default
if [ ! -f "$WORKDIR/py_args.txt" ] && grep -q "НЕ возвращён" "$WORKDIR/log.txt"; then
    ok "10: провайдер с метасимволами — громкий отказ, в командную строку не попал"
else
    bad "10: провайдер с метасимволами дошёл до команды: $(cat "$WORKDIR/py_args.txt" 2>/dev/null | head -c 200)"
fi
reset_case "$SET_VOICE_LINE" "minimax" "$OK_JSON" '{"provider": "minimax", "applied": ""}'
restore_robot_tts_default
[ "$(sed -n '5p' "$WORKDIR/py_args.txt" 2>/dev/null)" = "-" ] \
    && ok "10: файл без применённого голоса — дефолт провайдера" \
    || bad "10: пустой applied не дал дефолт"

# 11. Путь файла выбора в харнессе — тот же, что в конфиге tts_node на роботе.
config_path="$(sed -nE 's/^[[:space:]]*voice_state_file:[[:space:]]*([^[:space:]#]+).*/\1/p' \
    "$REPO_ROOT/docker/sound/config/voice_assistant/tts_node.yaml" | head -1)"
[ -n "$config_path" ] && [ "$config_path" = "$E2E_TTS_VOICE_STATE_FILE" ] \
    && ok "11: E2E_TTS_VOICE_STATE_FILE = voice_state_file конфига ($config_path)" \
    || bad "11: харнесс читает '$E2E_TTS_VOICE_STATE_FILE', а tts_node пишет '$config_path'"

# 12. Код для контейнера исполняется как на роботе: та же строка python3 -c и те же аргументы,
# что ушли в robot_ros; rclpy, подпись и каталог голосов — подмены, запрос /mcp/execute пишется в файл.
STUBS="$WORKDIR/stubs"
mkdir -p "$STUBS/rob_box_mcp_tools" "$STUBS/rclpy" "$STUBS/std_msgs" "$STUBS/rob_box_dialog_host"
: > "$STUBS/rob_box_mcp_tools/__init__.py"
: > "$STUBS/std_msgs/__init__.py"
: > "$STUBS/rob_box_dialog_host/__init__.py"
cat > "$STUBS/rob_box_mcp_tools/mcp_auth.py" <<'STUB'
class RequestAuthenticator:
    can_sign = True

    @classmethod
    def from_env(cls, sender):
        auth = cls()
        auth.sender = sender
        return auth

    def sign(self, request):
        request["sender"] = self.sender
STUB
cat > "$STUBS/rclpy/__init__.py" <<'STUB'
import json
import os


class _Message:
    def __init__(self, data):
        self.data = data


class _Publisher:
    def __init__(self, node):
        self.node = node

    def get_subscription_count(self):
        return 1

    def publish(self, msg):
        request = json.loads(msg.data)
        with open(os.environ["E2E_STUB_CALLS"], "a", encoding="utf-8") as calls:
            calls.write(msg.data + "\n")
        params = request["parameters"]
        self.node.on_result(_Message(json.dumps({
            "tool_name": request["tool_name"], "request_id": request["request_id"],
            "result": {"success": True, "data": {"status": "applied", "voice_applied": params["voice"],
                                                  "provider": params.get("provider", "")}},
        }, ensure_ascii=False)))


class _Node:
    def create_subscription(self, _type, _topic, callback, _qos):
        self.on_result = callback

    def create_publisher(self, _type, _topic, _qos):
        return _Publisher(self)

    def destroy_node(self):
        pass


def init():
    pass


def shutdown():
    pass


def create_node(_name):
    return _Node()


def spin_once(_node, timeout_sec=0.0):
    pass
STUB
cat > "$STUBS/rclpy/qos.py" <<'STUB'
class _Policy:
    RELIABLE = KEEP_LAST = TRANSIENT_LOCAL = VOLATILE = 1


DurabilityPolicy = HistoryPolicy = ReliabilityPolicy = _Policy


class QoSProfile:
    def __init__(self, **_kwargs):
        pass
STUB
printf 'class String:\n    data = ""\n' > "$STUBS/std_msgs/msg.py"
printf 'def default_voice_for(provider):\n    return {"minimax": "male-qn-qingse", "yandex": "anton"}.get(provider, "")\n' \
    > "$STUBS/rob_box_dialog_host/tts_voice_registry.py"

# Исполнить то, что ушло в robot_ros последним вызовом; печатает «тул<TAB>голос<TAB>провайдер<TAB>отправитель».
run_container_code() {
    : > "$WORKDIR/stub_calls.txt"
    E2E_STUB_CALLS="$WORKDIR/stub_calls.txt" PYTHONPATH="$STUBS${PYTHONPATH:+:$PYTHONPATH}" \
        python3 -c "$(sed -n '3p' "$WORKDIR/py_args.txt")" "$(sed -n '4p' "$WORKDIR/py_args.txt")" "$(sed -n '5p' "$WORKDIR/py_args.txt")" \
        > "$WORKDIR/container_out.txt" 2> "$WORKDIR/container_err.txt"
    python3 -c 'import json, sys
for line in open(sys.argv[1], encoding="utf-8"):
    r = json.loads(line)
    print("\t".join([r["tool_name"], r["parameters"]["voice"], r["parameters"].get("provider", "<нет>"), r.get("sender", "")]))
' "$WORKDIR/stub_calls.txt" 2>/dev/null
}

reset_case "$SET_VOICE_LINE" "yandex" "$(ok_json minimax "$CAST_VOICE")" \
    "{\"provider\": \"minimax\", \"requested\": \"$CAST_VOICE\", \"applied\": \"$CAST_VOICE\"}"
restore_robot_tts_default
sent="$(run_container_code)"
[ "$sent" = "set_voice"$'\t'"$CAST_VOICE"$'\t'"minimax"$'\t'"harness" ] \
    && ok "12: код в контейнере шлёт set_voice(voice=«$CAST_VOICE», provider=minimax) от harness" \
    || bad "12: в /mcp/execute ушло '$sent' ($(tail -1 "$WORKDIR/container_err.txt" 2>/dev/null))"
grep -q '"voice_applied": "Chinese (Mandarin)_Gentle_Senior"' "$WORKDIR/container_out.txt" \
    && ok "12: код печатает ответ /mcp/result одной строкой JSON" \
    || bad "12: ответа нет: $(cat "$WORKDIR/container_out.txt" | head -c 300)"

reset_case "$SET_VOICE_LINE" "yandex" "$OK_JSON"
restore_robot_tts_default
sent="$(run_container_code)"
[ "$sent" = "set_voice"$'\t'"anton"$'\t'"yandex"$'\t'"harness" ] \
    && ok "12: голос до акта не прочитан («-») — код берёт дефолт провайдера из каталога (yandex/anton)" \
    || bad "12: при «-» в /mcp/execute ушло '$sent' ($(tail -1 "$WORKDIR/container_err.txt" 2>/dev/null))"

# 14. Наследующий акт: голос робота по умолчанию ставит харнесс (сброса сессии, который вернул бы его сам, нет).
reset_case "$CATALOG_DUMP" "yandex" "$(ok_json minimax male-qn-qingse)" "$OWNER_STATE"
use_robot_default_voice_for_act
if [ "$(sed -n '4p' "$WORKDIR/py_args.txt" 2>/dev/null)" = "default" ] && [ "$(sed -n '5p' "$WORKDIR/py_args.txt")" = "-" ]; then
    ok "14: до акта стоял выбранный голос — уходит set_voice «default»"
else
    bad "14: вызова нет или не те аргументы: $(sed -n '4,5p' "$WORKDIR/py_args.txt" 2>/dev/null | tr '\n' ' ')"
fi
grep -q "акт наследует сессию — на время акта голос робота по умолчанию: provider=minimax voice=male-qn-qingse; после акта вернётся minimax/Russian_ReliableMan" "$WORKDIR/log.txt" \
    && ok "14: в логе — какой голос на время акта и какой вернётся" \
    || bad "14: нет строки о голосе на время акта: $(cat "$WORKDIR/log.txt")"
sent="$(run_container_code)"
[ "$sent" = "set_voice"$'\t'"default"$'\t'"<нет>"$'\t'"harness" ] \
    && ok "14: код в контейнере шлёт set_voice(voice=default) без провайдера — его подставит тул" \
    || bad "14: в /mcp/execute ушло '$sent' ($(tail -1 "$WORKDIR/container_err.txt" 2>/dev/null))"

reset_case "$CATALOG_DUMP" "yandex" "$FAIL_JSON" "$OWNER_STATE"
use_robot_default_voice_for_act
grep -q "голос робота по умолчанию НЕ поставлен (voice_unavailable) — акт идёт голосом minimax/Russian_ReliableMan" "$WORKDIR/log.txt" \
    && ok "14: отказ set_voice — громко, акт не валится" \
    || bad "14: отказ не залогирован: $(cat "$WORKDIR/log.txt")"

reset_case "$CATALOG_DUMP" "yandex" "$OK_JSON"
use_robot_default_voice_for_act
[ ! -f "$WORKDIR/py_args.txt" ] \
    && ok "14: голос не выбирали (снимка нет) — вызова нет, робот и так на своём голосе" \
    || bad "14: лишний вызов set_voice при пустом снимке"

# 13. Сброс сессии в начале акта вернул голос по умолчанию: в журнале ни одной строки тула, но выбор уже другой.
DEFAULT_STATE='{"provider": "minimax", "requested": "male-qn-qingse", "applied": "male-qn-qingse"}'
reset_case "$CATALOG_DUMP" "yandex" "$(ok_json minimax Russian_ReliableMan)" "$OWNER_STATE"
voice_after_act "$DEFAULT_STATE"
restore_robot_tts_default
if [ "$(sed -n '4p' "$WORKDIR/py_args.txt" 2>/dev/null)" = "minimax" ] && [ "$(voice_arg)" = "Russian_ReliableMan" ]; then
    ok "13: строк тула в журнале нет, а голос после акта другой — возврат идёт (minimax/Russian_ReliableMan)"
else
    bad "13: голос, сброшенный вместе с сессией, не возвращён: $(cat "$WORKDIR/log.txt")"
fi
grep -q "после акта голос minimax/male-qn-qingse — возвращён голос до акта.*voice=Russian_ReliableMan" "$WORKDIR/log.txt" \
    && ok "13: в логе названо, какой голос стоял после акта и какой возвращён" \
    || bad "13: нет строки о возврате: $(cat "$WORKDIR/log.txt")"
grep -q "не меняли" "$WORKDIR/log.txt" \
    && bad "13: харнесс сказал «не меняли», хотя выбор голоса другой" \
    || ok "13: «не меняли» в логе нет"

# 13b. Файл выбора после акта не читается — не «не меняли»: возвращаем то, что знаем.
reset_case "$CATALOG_DUMP" "yandex" "$(ok_json minimax Russian_ReliableMan)" "$OWNER_STATE"
voice_after_act "-"
restore_robot_tts_default
if [ "$(voice_arg)" = "Russian_ReliableMan" ] && grep -q "после акта голос не прочитан — возвращён голос до акта" "$WORKDIR/log.txt"; then
    ok "13b: выбор после акта не прочитан — голос до акта всё равно возвращён"
else
    bad "13b: при непрочитанном выборе возврата нет: $(cat "$WORKDIR/log.txt")"
fi

# 13c. Выбор тот же и строк тула нет -> ни одного вызова (сверка не делает возврат безусловным).
reset_case "$CATALOG_DUMP" "yandex" "$OK_JSON" "$OWNER_STATE"
voice_after_act "$OWNER_STATE"
restore_robot_tts_default
if [ ! -f "$WORKDIR/py_args.txt" ] && grep -q "не меняли" "$WORKDIR/log.txt"; then
    ok "13c: выбор после акта тот же — робот не тронут"
else
    bad "13c: возврат при неизменном выборе: $(cat "$WORKDIR/log.txt")"
fi

[ ! -f "$WORKDIR/unexpected_ssh.txt" ] \
    && ok "ssh: харнесс звал только журнал контейнера и файл выбора голоса" \
    || bad "ssh: $(cat "$WORKDIR/unexpected_ssh.txt")"

printf '\n%d passed, %d failed\n' "$PASS" "$FAIL"
exit "$FAIL"
