#!/usr/bin/env bash
# Фраза голосом робота напрямую, мимо диалога (топик /voice/speech/request на Sound Pi).
#
#   scripts/robot_dev/say.sh "<фраза>" [СРОК_С]
#
# Для объявлений людям у робота: «Начинаю тест разворота. Возьмите провод питания.» Фразу читает владелец речи
# (tts_node) как служебную (agent=system): диалог и модель её не видят, тулы по ней не вызываются. inject.sh — другое:
# там фраза идёт в диалог как услышанная и может стать командой (21.12.2026 рассказ «робот готов проехать метр» в
# Telegram стал ходом, #6742).
# Скрипт ждёт итог по журналу voice-assistant и печатает события реплики. «прозвучало» — событие finished; rejected,
# cancelled или молчание до срока (СРОК_С, по умолчанию 90) — код возврата 1. Публикация не прошла — код 2.
# Фраза едет на робота ФАЙЛОМ через stdin: кириллица в аргументах ssh/plink с Windows портится. Кавычка ", обратная
# косая черта и перевод строки в фразе не допускаются: текст подставляется в YAML сообщения.
# Срок публикации 15 с считает ros_tool.sh -t в контейнере (#5516); команда идёт клиентом роутера платы и своего узла
# в графе не оставляет (#5242).
# Переменные: ROBOT (ros2@10.1.1.22), CONTAINER (voice-assistant).
set -euo pipefail
export MSYS_NO_PATHCONV=1

[ $# -ge 1 ] || { sed -n '2,16p' "$0"; exit 2; }
PHRASE="$1"
WAIT_S="${2:-90}"
ROBOT="${ROBOT:-ros2@10.1.1.22}"
CONTAINER="${CONTAINER:-voice-assistant}"
SSH=(ssh -o BatchMode=yes -o ConnectTimeout=10 "$ROBOT")

case "$PHRASE" in
    "") echo "❌ пустая фраза" >&2; exit 2 ;;
    *'"'* | *\\* | *$'\n'* | *$'\r'*)
        echo "❌ в фразе кавычка \", обратная косая черта или перевод строки — перепиши без них" >&2
        exit 2
        ;;
esac
case "$WAIT_S" in
    "" | *[!0-9]*) echo "❌ срок ожидания «$WAIT_S» — нужно целое число секунд" >&2; exit 2 ;;
esac

PHRASE_FILE="/tmp/robot_say_$(date +%s)_$$.txt"
printf '%s' "$PHRASE" | "${SSH[@]}" "cat > $PHRASE_FILE"

echo "отправлено: $(date -u +%FT%T.%3NZ)"
# Дальше всё идёт на плате одним сценарием: публикация и ожидание итога по её же часам. У docker на плате stdin
# закрыт: иначе он заберёт остаток этого сценария.
"${SSH[@]}" "bash -s -- $CONTAINER $WAIT_S $PHRASE_FILE" <<'REMOTE'
set -uo pipefail
CONTAINER="$1"
WAIT_S="$2"
PHRASE_FILE="$3"
T="$(cat "$PHRASE_FILE")"
rm -f "$PHRASE_FILE"
SID="$(cat /proc/sys/kernel/random/uuid)"
SHORT="${SID:0:8}"
SINCE="$(date -u +%FT%TZ)"

docker exec -e T="$T" -e SID="$SID" "$CONTAINER" /ros_scripts/ros_tool.sh -t 15 bash -lc 'source /opt/ros/${ROS_DISTRO:-lyrical}/setup.bash; source /ws/install/setup.bash; ros2 topic pub --once /voice/speech/request rob_box_dialog_msgs/msg/SpeechRequest "{speech_id: \"$SID\", agent: system, text: \"$T\", interruptible: true, commit: true}"' </dev/null >/dev/null 2>&1
pub_rc=$?
if [ "$pub_rc" -ne 0 ]; then
    echo "❌ публикация не прошла (код $pub_rc): срок 15 с, нет подписчика или мало памяти в контейнере" >&2
    exit 2
fi
echo "speech_id=$SHORT"

events=""
deadline=$(($(date +%s) + WAIT_S))
while :; do
    events="$(docker logs --timestamps --since "$SINCE" "$CONTAINER" 2>&1 </dev/null \
        | grep -F 'SpeechEvent' | grep -F "speech_id=$SHORT" || true)"
    case "$events" in
        *"SpeechEvent finished"* | *"SpeechEvent rejected"* | *"SpeechEvent cancelled"*) break ;;
    esac
    [ "$(date +%s)" -ge "$deadline" ] && break
    sleep 1
done

# Строка события: «<время docker> … SpeechEvent <вид> speech_id=… agent=… epoch=… text_len=N <поля>».
printf '%s\n' "$events" | sed -n 's/^\([0-9T:-]*\)[.0-9]*Z .*SpeechEvent \([a-z_]*\) speech_id=[^ ]* agent=[^ ]* epoch=[^ ]* \(.*\)$/  \1Z \2 \3/p' \
    | grep -v ' progress ' || true

last="$(printf '%s\n' "$events" | grep -E 'SpeechEvent (finished|rejected|cancelled)' | tail -n 1)"
case "$last" in
    *"SpeechEvent finished"*)
        echo "✅ прозвучало"
        exit 0
        ;;
    *"SpeechEvent rejected"* | *"SpeechEvent cancelled"*)
        echo "❌ не прозвучало: ${last##*SpeechEvent }" >&2
        exit 1
        ;;
esac
if [ -n "$events" ]; then
    echo "❌ за $WAIT_S с реплика не закончилась — последнее событие выше" >&2
else
    echo "❌ за $WAIT_S с владелец речи не ответил: событий с speech_id=$SHORT в журнале $CONTAINER нет" >&2
fi
exit 1
REMOTE
