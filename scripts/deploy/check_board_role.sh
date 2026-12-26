#!/usr/bin/env bash
# Деплой проверяет, что за адресом стоит плата с ожидаемой ролью (issue #4375).
#
# Зачем. Платы за пробросом портов на роутере робота имеют один адрес и разные порты ssh
# (scripts/ci/board_ssh_targets.sh). Ошибка в строке проброса или в переменной раннера приводит
# деплой одной роли на другую плату: `compose up` поднял бы на ней чужой стек. Адрес такую ошибку
# не показывает, поэтому деплой спрашивает роль у самой платы до любых остановок на ней.
#
# Роль платы — строка CHUANGONG_NODE=main|vision|sound в /etc/chuangong/chuangong.env.
# Файл пишет host/chuangong/install.sh.
#
#   check_board_role.sh <main|vision|sound> <команда до платы>...
#   пример: check_board_role.sh vision ssh -o BatchMode=yes ros2@10.1.1.11
# Последним аргументом команде добавляется чтение роли на стороне платы.
#
# Выход: 0 — плата называет ожидаемую роль. Также 0, если плата роль не называет (файла или строки
#            нет: плата до первой установки агента) — тогда предупреждение, роль не проверена;
#        1 — плата называет другую роль: деплой остановить;
#        2 — плата не ответила или вызов неверный: состояние неизвестно, деплой остановить.
# Это первый вход деплоя на платы: если плата не приняла ключ выкатки или сама представилась чужим ключом (#5400), о
# том говорит эта проверка.
set -uo pipefail

ROLE_FILE="${BOARD_ROLE_FILE:-/etc/chuangong/chuangong.env}"

usage() {
    echo "usage: $0 <main|vision|sound> <команда до платы>..." >&2
}

[ "$#" -ge 2 ] || { usage; exit 2; }
expected="$1"
shift
case "$expected" in
    main) label="Main Pi" ;;
    vision) label="Vision Pi" ;;
    sound) label="Sound Pi" ;;
    *) usage; exit 2 ;;
esac

# Команда для платы. __FILE__ — путь файла роли; кавычки и пробелы вокруг значения убираются.
read -r -d '' probe <<'PROBE' || true
if [ -r "__FILE__" ]; then
    role=$(sed -n 's/^CHUANGONG_NODE=//p' "__FILE__" | head -n 1 | tr -d "\"'[:space:]")
    echo "BOARD_ROLE=${role}"
else
    echo "BOARD_ROLE_FILE_MISSING"
fi
echo "BOARD_HOSTNAME=$(hostname)"
PROBE
probe="${probe//__FILE__/$ROLE_FILE}"

errf=$(mktemp)
trap 'rm -f "$errf"' EXIT
# stderr (ssh: «Permanently added ... known hosts») отдельно от stdout: ответ платы читаем только
# из stdout и ищем маркеры построчно.
out=$("$@" "$probe" 2>"$errf")
rc=$?
err=$(cat "$errf")

board_hostname=$(sed -n 's/^BOARD_HOSTNAME=//p' <<<"$out" | head -n 1)
actual=""
if grep -q '^BOARD_ROLE=' <<<"$out"; then
    actual=$(sed -n 's/^BOARD_ROLE=//p' <<<"$out" | head -n 1)
    if [ -z "$actual" ]; then
        verdict=unmarked
    elif [ "$actual" = "$expected" ]; then
        verdict=match
    else
        verdict=mismatch
    fi
elif grep -qx 'BOARD_ROLE_FILE_MISSING' <<<"$out"; then
    verdict=unmarked
else
    verdict=unknown
fi

case "$verdict" in
    match)
        echo "✅ $label: плата называет роль $actual (hostname ${board_hostname:-?})"
        exit 0
        ;;
    unmarked)
        echo "::warning title=Board role (#4375)::$label: плата (hostname ${board_hostname:-?}) не называет роль — в $ROLE_FILE нет строки CHUANGONG_NODE. Роль не проверена, деплой идёт дальше."
        exit 0
        ;;
    mismatch)
        upper=$(tr '[:lower:]' '[:upper:]' <<<"$expected")
        echo "::error title=Board role (#4375)::Деплой роли $expected пришёл на плату с ролью $actual (hostname ${board_hostname:-?})."
        echo "❌ $label: за этим адресом и портом ssh стоит другая плата. Проверьте переменные раннера"
        echo "   ROBBOX_${upper}_HOST и ROBBOX_${upper}_SSH_PORT и строку проброса на роутере робота."
        exit 1
        ;;
    *)
        if grep -q 'Permission denied' <<<"$err"; then
            echo "::error title=Deploy key (#5400)::$label: плата не приняла ключ выкатки. Что делать — docs/runbooks/ssh-keys.md, раздел 5."
            echo "$err"
            exit 2
        fi
        if grep -q 'Host key verification failed' <<<"$err"; then
            echo "::error title=Board host keys (#5400)::$label: плата представилась не своим ключом ssh — за адресом другая машина или ключ платы сменился. Что делать — docs/runbooks/ssh-keys.md, раздел 7."
            echo "$err"
            exit 2
        fi
        echo "::error title=Board role (#4375)::Не удалось спросить роль у платы $label (rc=$rc): ${out:-<пусто>} ${err:+| stderr: $err}"
        exit 2
        ;;
esac
