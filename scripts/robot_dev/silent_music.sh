#!/usr/bin/env bash
# Заказ пьес на живом роботе без звука: сыграть, записать и ничего не дать в колонку. Для проверок ночью и при гостях.
#
#   scripts/robot_dev/silent_music.sh [-s СЕКУНД] <каталог для записей> "<заказ>" ["<заказ>" ...]
#   scripts/robot_dev/silent_music.sh -s 24 /tmp/take "сыграй на синтезаторе вальс цветов" "сыграй на синтезаторе щедрик"
#
# scsynth отключается от звуковой карты (jack: out_1 и out_2), заказ уходит прямо тулу request_music, мимо микрофона и
# модели, поэтому робот и не говорит. jack_rec пишет -s секунд (по умолчанию 20) с момента заказа. Потом музыка
# останавливается, и связи с картой возвращаются. Записи и ответы тула ложатся в каталог: 1.wav, 1.json, 2.wav ...
#
# Звук вернётся и при обрыве: на плате до начала заводится сторож, он вернёт связи по сроку прогона.
# В заказе обязано быть «на синтезаторе»: иначе робот закажет живую версию и потратит кредиты. PAID=1 - разрешить.
# На доске до прогона - «НАЧИНАЮ», после - «КОНЧИЛ»: робот общий. Лицо музыку показывает, речь других сессий слышна.
# Переменные: ROBOT (ros2@10.1.1.22), PAID.
set -euo pipefail
export MSYS_NO_PATHCONV=1

SECONDS_EACH=20
if [ "${1:-}" = "-s" ]; then
    SECONDS_EACH="${2:-}"
    shift 2
fi
[ $# -ge 2 ] || { sed -n '2,16p' "$0"; exit 2; }
case "$SECONDS_EACH" in
    "" | *[!0-9]*) echo "❌ -s: нужно целое число секунд" >&2; exit 2 ;;
esac
OUT="$1"
shift
ROBOT="${ROBOT:-ros2@10.1.1.22}"
SSH=(ssh -o BatchMode=yes -o ConnectTimeout=10 "$ROBOT")
CALL="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)/scripts/music/live_check_mcp_call.py"

orders=()
for order in "$@"; do
    case "$order" in
        *'"'* | *\\* | *$'\n'*) echo "❌ в заказе кавычка \", обратная косая черта или перевод строки: $order" >&2; exit 2 ;;
        *"на синтезаторе"*) ;;
        *) [ "${PAID:-}" = 1 ] || { echo "❌ «$order»: нет слов «на синтезаторе» - это платная живая версия (PAID=1 - разрешить)" >&2; exit 2; } ;;
    esac
    orders+=("$(printf '{"intent": "melody", "text": "%s", "heard_text": "робот, %s"}' "$order" "$order" | base64 | tr -d '\r\n')")
done

mkdir -p "$OUT"
TAKE="/tmp/silent_music_$(date +%s)_$$"
"${SSH[@]}" "mkdir -p $TAKE && cat > $TAKE/call.py" < "$CALL"
status=0
# shellcheck disable=SC2029  # каталог и числа подставляются здесь: в них только буквы и цифры
"${SSH[@]}" "bash -s -- $TAKE $SECONDS_EACH ${orders[*]}" <<'REMOTE' || status=$?
set -uo pipefail
TAKE="$1"
SECONDS_EACH="$2"
shift 2
sc() { docker exec supercollider "$@"; }
links() { sc jack_lsp -c 2>/dev/null </dev/null | grep -A1 '^jack:out_[12]$' | grep -c 'system:playback_'; }
call() {
    docker exec -i voice-assistant bash -c 'cat > /tmp/silent_music_call.py' < "$TAKE/call.py"
    docker exec voice-assistant /ros_scripts/ros_tool.sh -t 60 python3 /tmp/silent_music_call.py "$1" "$2" 45 2>/dev/null </dev/null | grep '^{'
}
restore() {
    trap - EXIT HUP INT TERM
    call stop_music e30= >/dev/null || echo "⚠️ stop_music не ответил" >&2
    sc jack_connect jack:out_1 system:playback_1 2>/dev/null </dev/null
    sc jack_connect jack:out_2 system:playback_2 2>/dev/null </dev/null
    [ -z "${GUARD:-}" ] || kill "$GUARD" 2>/dev/null
    docker exec voice-assistant rm -f /tmp/silent_music_call.py </dev/null
    echo "колонка подключена: связей $(links) из 2"
}
[ "$(links)" = 2 ] || { echo "❌ scsynth и так не подключён к карте: не начинаю" >&2; exit 1; }
# Сторож: оборвётся связь или убьют сценарий - звук всё равно вернётся.
nohup bash -c "sleep $((($# + 2) * (SECONDS_EACH + 25))); docker exec supercollider jack_connect jack:out_1 system:playback_1; \
docker exec supercollider jack_connect jack:out_2 system:playback_2" >/dev/null 2>&1 </dev/null &
GUARD=$!
trap restore EXIT HUP INT TERM
sc jack_disconnect jack:out_1 system:playback_1 </dev/null
sc jack_disconnect jack:out_2 system:playback_2 </dev/null
[ "$(links)" = 0 ] || { echo "❌ колонка не отключилась: заказов не отправляю" >&2; exit 1; }
number=0
for order in "$@"; do
    number=$((number + 1))
    sc sh -c "rm -f /tmp/silent_$number.wav; jack_rec -f /tmp/silent_$number.wav -d $SECONDS_EACH -b 16 jack:out_1 jack:out_2" \
        >/dev/null 2>&1 </dev/null &
    recorder=$!
    sleep 1
    call request_music "$order" > "$TAKE/$number.json" || echo "⚠️ заказ $number: тул не ответил" >&2
    wait "$recorder"
    docker cp "supercollider:/tmp/silent_$number.wav" "$TAKE/$number.wav" >/dev/null 2>&1 </dev/null
    sc rm -f "/tmp/silent_$number.wav" </dev/null
    echo "заказ $number: $(grep -o '"message": "[^"]*"' "$TAKE/$number.json" | tail -n 1)"
done
REMOTE
rm_take() { "${SSH[@]}" "rm -rf $TAKE" </dev/null; }
"${SSH[@]}" "cd $TAKE && rm -f call.py && tar -cf - ." </dev/null | tar -xf - -C "$OUT"
rm_take
echo "записи: $OUT"
exit "$status"
