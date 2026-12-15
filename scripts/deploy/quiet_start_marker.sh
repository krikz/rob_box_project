#!/usr/bin/env bash
# Отметка «тихий старт» для голосового стека (#5725). Идёт на Sound Pi: её зовёт шаг деплоя до остановки контейнеров.
#
# Зачем. Пересозданный voice-assistant через 12 с здоровается вслух, а полная выкатка добавляет объявление джойстика.
# 14.12.2026 владелец попросил тишины на время созвона - и четыре сессии агентов остановили выкатки и стенд из-за
# одного приветствия. Отметка говорит узлам голоса: до срока и только в этой загрузке платы стартовые звуки
# не играть. Читают её узлы голоса (dialog_node, tts_node); этот скрипт её только пишет и показывает.
#
# Когда ставить. Только по слову владельца о тишине. Приветствие при старте - его требование (14.12.2026): по фразе
# видно и слышно, что робот загрузился. Проверка ключа, поздний час, удобство стенда - не основания. Поэтому check
# пропускает запрос отметки, только если причина запуска называет владельца: что он сказал и когда.
#
# Что пишет. Файл quiet_start.json в каталоге данных голоса: в контейнере это /data/quiet_start.json, на плате -
# docker/sound/data/voice/quiet_start.json. Один объект JSON; читателю нужны два поля:
#   until_epoch - секунды UTC; отметка жива, пока часы платы меньше;
#   boot_id     - /proc/sys/kernel/random/boot_id в момент записи; отметка жива только в этой загрузке платы.
# boot_id нужен потому, что на холодном старте часы платы до синхронизации идут неверно (#5349): выключение и
# включение робота гасит отметку при любых часах, и робот здоровается, как раньше (#1003).
#
# Как пишет. Каталог данных на плате принадлежит root (его создал docker), пользователь деплоя туда не пишет.
# Поэтому по порядку: через работающий контейнер голоса, затем напрямую, затем через sudo. Не вышло никак -
# деплой не останавливается: код возврата 0 и строка QUIET_START_RESULT=not_set с причиной.
#
# Использование:
#   quiet_start_marker.sh set            значения из окружения
#   quiet_start_marker.sh set --stdin    значения из stdin, четыре строки: минуты, кто поставил, причина, номер запуска.
#                                        Так их подаёт деплой: текст причины свободный, в команду ssh он не попадает.
#   quiet_start_marker.sh show           что лежит сейчас: QUIET_START_STATE=alive|expired|other_boot|absent|broken
#   quiet_start_marker.sh check          проверить QUIET_START_MINUTES и, если отметка запрошена, слово владельца в
#                                        QUIET_START_REASON (деплой зовёт до первого шага на роботе)
#
# Окружение:
#   QUIET_START_MINUTES     целое 0..240; 0 или пусто - отметку не ставить и существующую не трогать
#   QUIET_START_SET_BY      кто поставил;  QUIET_START_REASON - причина;  QUIET_START_RUN_ID - номер запуска деплоя
#                           При запросе отметки check требует, чтобы причина называла владельца («владелец», «Шифу»).
#   SUDO_PASSWORD           пароль sudo для запасного пути (как у sync_host_files.sh); без него - sudo -n
#   QUIET_START_CONTAINERS  через какие контейнеры писать (по умолчанию: voice-assistant avatar-supervisor)
#   QUIET_START_DIR, QUIET_START_NOW, QUIET_START_BOOT_ID_FILE - каталог данных, «сейчас» и файл boot_id (для тестов)
#
# Что печатает set: QUIET_START_RESULT=set|off|not_set, при set - QUIET_START_UNTIL_EPOCH=<срок>, и всегда
# QUIET_START_TEXT=<строка для отчёта>.
# Код возврата: 0 - отметка записана, не запрошена или не записалась (см. QUIET_START_RESULT); 2 - неверные значения
# или (check) запрос отметки без слова владельца в причине.
# Тесты: scripts/deploy/tests/test_quiet_start_marker.py.

set -u

MAX_MINUTES=240
MARKER_NAME="quiet_start.json"

script_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
data_dir="${QUIET_START_DIR:-$script_dir/../../docker/sound/data/voice}"
marker="$data_dir/$MARKER_NAME"
containers="${QUIET_START_CONTAINERS:-voice-assistant avatar-supervisor}"
boot_id_file="${QUIET_START_BOOT_ID_FILE:-/proc/sys/kernel/random/boot_id}"

usage() {
    echo "использование: $0 set [--stdin] | show | check" >&2
    exit 2
}

now_epoch() {
    if [ -n "${QUIET_START_NOW:-}" ]; then
        echo "$QUIET_START_NOW"
    else
        date +%s
    fi
}

# Python платы: UTF-8 на входе и выходе при любой локали сеанса ssh.
utf8_python() {
    PYTHONIOENCODING=utf-8 python3 -X utf8 "$@"
}

write_through_container() {
    local name="$1" json="$2" running
    running="$(docker inspect -f '{{.State.Running}}' "$name" 2> /dev/null || true)"
    if [ "$running" != "true" ]; then
        return 1
    fi
    # Сначала рядом, потом переименование: читатель не увидит половину файла.
    printf '%s\n' "$json" | docker exec -i "$name" sh -c \
        "cat > /data/$MARKER_NAME.tmp && mv -f /data/$MARKER_NAME.tmp /data/$MARKER_NAME" 2> /dev/null
}

write_directly() {
    local json="$1"
    if [ ! -d "$data_dir" ] || [ ! -w "$data_dir" ]; then
        return 1
    fi
    printf '%s\n' "$json" > "$marker.tmp" 2> /dev/null && mv -f "$marker.tmp" "$marker" 2> /dev/null
}

write_through_sudo() {
    local json="$1" staged rc
    if [ ! -d "$data_dir" ] || ! command -v sudo > /dev/null 2>&1; then
        return 1
    fi
    staged="$(mktemp)" || return 1
    printf '%s\n' "$json" > "$staged"
    if [ -n "${SUDO_PASSWORD:-}" ]; then
        printf '%s\n' "$SUDO_PASSWORD" | sudo -S -p '' install -m 0644 "$staged" "$marker" 2> /dev/null
    else
        sudo -n install -m 0644 "$staged" "$marker" 2> /dev/null
    fi
    rc=$?
    rm -f -- "$staged"
    return "$rc"
}

# Минуты: пусто, 0 или целое 1..MAX_MINUTES без ведущих нулей. Иначе - сообщение и код 1.
valid_minutes() {
    local minutes="$1"
    if [ -z "$minutes" ] || [ "$minutes" = "0" ]; then
        return 0
    fi
    case "$minutes" in
        *[!0-9]* | 0*)
            echo "quiet_start_marker: минуты - целое число от 0 до $MAX_MINUTES без ведущих нулей" >&2
            return 1
            ;;
    esac
    if [ "${#minutes}" -gt 4 ] || [ "$minutes" -gt "$MAX_MINUTES" ]; then
        echo "quiet_start_marker: предел $MAX_MINUTES минут, получено: $minutes" >&2
        return 1
    fi
}

# Отметку ставят только по слову владельца о тишине (#5725): запрос отметки с причиной, которая владельца не
# называет, - отказ. Сравнение по подстроке работает при любой локали раннера.
owner_word_given() {
    local minutes="$1" reason="$2"
    if [ -z "$minutes" ] || [ "$minutes" = "0" ]; then
        return 0
    fi
    case "$reason" in
        *владел* | *Владел* | *ВЛАДЕЛ* | *Шифу* | *шифу* | *ШИФУ* | *owner* | *Owner* | *OWNER*)
            return 0
            ;;
    esac
    {
        echo "quiet_start_marker: тихий старт ставят только по слову владельца о тишине."
        echo "  Приветствие при старте - его требование: по фразе видно и слышно, что робот загрузился."
        echo "  В triggered_by_reason назови слово владельца: что он сказал и когда."
        echo "  Пример: «владелец 14.12 10:50 МСК: с 12:00 до моего слова робот молчит»."
        echo "  Владелец тишины не просил - запусти деплой без quiet_start_minutes."
    } >&2
    return 1
}

not_set() {
    echo "QUIET_START_RESULT=not_set"
    echo "QUIET_START_TEXT=Тихий старт НЕ поставлен: $1"
}

do_set() {
    local minutes="${QUIET_START_MINUTES:-}" set_by="${QUIET_START_SET_BY:-}" reason="${QUIET_START_REASON:-}"
    local run_id="${QUIET_START_RUN_ID:-}"
    if [ "${1:-}" = "--stdin" ]; then
        IFS= read -r minutes || true
        IFS= read -r set_by || true
        IFS= read -r reason || true
        IFS= read -r run_id || true
    elif [ -n "${1:-}" ]; then
        usage
    fi

    valid_minutes "$minutes" || return 2
    if [ -z "$minutes" ] || [ "$minutes" = "0" ]; then
        echo "QUIET_START_RESULT=off"
        echo "QUIET_START_TEXT=Тихий старт: не запрошен"
        return 0
    fi

    local now boot_id built json text via="" name
    now="$(now_epoch)"
    boot_id="$(tr -d '[:space:]' < "$boot_id_file" 2> /dev/null || true)"
    if [ -z "$boot_id" ]; then
        not_set "не прочитан boot_id платы ($boot_id_file)"
        return 0
    fi

    # Первая строка - отметка, вторая - её пересказ для отчёта. Свободный текст чистит Python: по знакам, не по байтам.
    built="$(utf8_python -c '
import datetime, json, sys

now, minutes, boot_id = int(sys.argv[1]), int(sys.argv[2]), sys.argv[3]
set_by, reason, run_id = (" ".join(value.split())[:160] for value in sys.argv[4:7])
set_by = set_by or "unknown"
until = now + minutes * 60


def utc(moment):
    return datetime.datetime.fromtimestamp(moment, datetime.timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ")


print(json.dumps({
    "until_epoch": until,
    "boot_id": boot_id,
    "until_utc": utc(until),
    "set_at_utc": utc(now),
    "minutes": minutes,
    "set_by": set_by,
    "reason": reason,
    "run_id": run_id,
}, ensure_ascii=False))
print("до " + utc(until) + " (" + str(minutes) + " мин), поставил " + set_by + ", причина: " + (reason or "не названа"))
' "$now" "$minutes" "$boot_id" "$set_by" "$reason" "$run_id")" || built=""
    json="${built%%$'\n'*}"
    text="${built#*$'\n'}"
    if [ -z "$json" ] || [ "$json" = "$built" ]; then
        not_set "python3 не собрал отметку"
        return 0
    fi

    for name in $containers; do
        if write_through_container "$name" "$json"; then
            via="контейнер $name"
            break
        fi
    done
    if [ -z "$via" ] && write_directly "$json"; then
        via="прямая запись"
    fi
    if [ -z "$via" ] && write_through_sudo "$json"; then
        via="sudo"
    fi
    if [ -z "$via" ]; then
        not_set "ни один контейнер из ($containers) не работает, каталог данных голоса не пишется, sudo не помог"
        return 0
    fi
    echo "QUIET_START_RESULT=set"
    echo "QUIET_START_UNTIL_EPOCH=$((now + minutes * 60))"
    echo "QUIET_START_TEXT=Тихий старт: $text; записано через: $via"
}

do_show() {
    if [ ! -e "$marker" ]; then
        echo "QUIET_START_STATE=absent"
        echo "QUIET_START_TEXT=Отметки тихого старта нет"
        return 0
    fi
    local boot_id
    boot_id="$(tr -d '[:space:]' < "$boot_id_file" 2> /dev/null || true)"
    utf8_python -c '
import json, sys

path, now, boot_id = sys.argv[1], int(sys.argv[2]), sys.argv[3]
try:
    with open(path, encoding="utf-8") as handle:
        marker = json.load(handle)
    until = marker["until_epoch"]
    written_boot = marker["boot_id"]
    if isinstance(until, bool) or not isinstance(until, (int, float)) or not isinstance(written_boot, str):
        raise ValueError("until_epoch не число или boot_id не строка")
except Exception as error:  # файл чужой или битый: для узлов отметки нет
    print("QUIET_START_STATE=broken")
    print("QUIET_START_TEXT=Отметка тихого старта не читается (" + type(error).__name__ + "): для узлов её нет")
    raise SystemExit(0)
who = " ".join(str(marker.get("set_by", "?")).split())[:80]
until_utc = " ".join(str(marker.get("until_utc", until)).split())[:40]
if written_boot != boot_id:
    state = "other_boot"
    text = "Отметка тихого старта от прошлой загрузки платы (до " + until_utc + ", поставил " + who + "): не действует"
elif now >= until:
    state = "expired"
    text = "Отметка тихого старта истекла в " + until_utc + " (поставил " + who + ")"
else:
    state = "alive"
    left = str(int(until - now) // 60)
    text = "Тихий старт действует до " + until_utc + ", ещё " + left + " мин (поставил " + who + ")"
print("QUIET_START_STATE=" + state)
print("QUIET_START_TEXT=" + text)
' "$marker" "$(now_epoch)" "$boot_id"
}

case "${1:-}" in
    set)
        shift
        do_set "$@"
        ;;
    show)
        do_show
        ;;
    check)
        valid_minutes "${QUIET_START_MINUTES:-}" || exit 2
        owner_word_given "${QUIET_START_MINUTES:-}" "${QUIET_START_REASON:-}" || exit 2
        echo "QUIET_START_CHECK=ok minutes=${QUIET_START_MINUTES:-0}"
        ;;
    *)
        usage
        ;;
esac
