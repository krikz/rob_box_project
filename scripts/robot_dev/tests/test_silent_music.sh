#!/usr/bin/env bash
# Регресс-тест scripts/robot_dev/silent_music.sh: колонка отключена до первого заказа и возвращена при любом исходе.
# Ни робота, ни сети: ssh и docker подменены в PATH, связи jack - строки файла.
#
# Запуск: bash scripts/robot_dev/tests/test_silent_music.sh
set -uo pipefail

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../../.." && pwd)"
SILENT="$REPO_ROOT/scripts/robot_dev/silent_music.sh"
WORK="$(mktemp -d)"
trap 'rm -rf "$WORK"' EXIT
export FAKE_LOG="$WORK/events.log" FAKE_LINKS="$WORK/links"
REAL_SLEEP="$(command -v sleep)"
export REAL_SLEEP
mkdir -p "$WORK/bin"

failures=0
check() { if eval "$2"; then echo "PASS: $1"; else echo "FAIL: $1"; failures=$((failures + 1)); fi; }

cat >"$WORK/bin/ssh" <<'FAKE'
#!/usr/bin/env bash
while [ "$#" -gt 0 ]; do case "$1" in -o) shift 2 ;; *) break ;; esac; done
shift
echo ssh >>"$FAKE_LOG"
exec bash -c "$*"
FAKE
cat >"$WORK/bin/docker" <<'FAKE'
#!/usr/bin/env bash
case "$*" in
    *jack_lsp*)
        for channel in 1 2; do echo "jack:out_$channel"; grep -q "$channel" "$FAKE_LINKS" && echo "   system:playback_$channel"; done ;;
    *"jack_disconnect jack:out_"*)
        channel="${4#jack:out_}"
        echo "отключена $channel" >>"$FAKE_LOG"
        [ -n "${FAKE_STUCK:-}" ] || sed -i "/$channel/d" "$FAKE_LINKS" ;;
    *"jack_connect jack:out_"*)
        channel="${4#jack:out_}"
        echo "подключена $channel" >>"$FAKE_LOG"
        grep -q "$channel" "$FAKE_LINKS" || echo "$channel" >>"$FAKE_LINKS" ;;
    "cp "*) echo wav >"$3" ;;
    *request_music*)
        echo "заказ $(printf '%s' "$9" | base64 -d)" >>"$FAKE_LOG"
        [ -z "${FAKE_DEAF:-}" ] || exit 1
        echo '{"result": {"message": "Ставлю «Вальс»."}}' ;;
    *stop_music*) echo "стоп" >>"$FAKE_LOG"; echo '{"result": {}}' ;;
    "exec -i "*) cat >/dev/null ;;
esac
FAKE
cat >"$WORK/bin/sleep" <<'FAKE'
#!/usr/bin/env bash
[ "$1" -le 1 ] || exec "$REAL_SLEEP" "$1"
FAKE
chmod +x "$WORK/bin/"*
export PATH="$WORK/bin:$PATH"

start() { printf '1\n2\n' >"$FAKE_LINKS"; : >"$FAKE_LOG"; rm -rf "$WORK/out"; }
both_linked() { [ "$(sort "$FAKE_LINKS" | tr -d '\n')" = 12 ]; }
events() { grep -v '^ssh$' "$FAKE_LOG" | cut -d' ' -f1 | uniq | tr '\n' ' '; }
WALTZ="сыграй на синтезаторе вальс"

check "синтаксис" 'bash -n "$SILENT"'

start
bash "$SILENT" -s 3 "$WORK/out" "$WALTZ" "сыграй на синтезаторе щедрик" >"$WORK/said" 2>&1
code=$?
check "обычный прогон - код 0" '[ "$code" = 0 ]'
check "колонка отключена до заказов, музыка остановлена до подключения" \
    '[ "$(events)" = "отключена заказ стоп подключена " ]'
check "заказ уходит тулу словами человека" 'grep -q "заказ .*робот, сыграй на синтезаторе вальс" "$FAKE_LOG"'
check "записи и ответы - в каталоге" '[ -s "$WORK/out/1.wav" ] && [ -s "$WORK/out/2.json" ]'
check "колонка снова подключена" both_linked

start
FAKE_STUCK=1 bash "$SILENT" -s 3 "$WORK/out" "$WALTZ" >"$WORK/said" 2>&1
code=$?
check "колонка не отключилась - заказов нет, отказ" '[ "$code" != 0 ] && ! grep -q "^заказ" "$FAKE_LOG"'

start
FAKE_DEAF=1 bash "$SILENT" -s 3 "$WORK/out" "$WALTZ" >"$WORK/said" 2>&1
check "тул не ответил - колонка всё равно подключена" both_linked

start
: >"$FAKE_LINKS"
bash "$SILENT" -s 3 "$WORK/out" "$WALTZ" >"$WORK/said" 2>&1
code=$?
check "звук уже отключён кем-то - не начинаем и не трогаем" '[ "$code" != 0 ] && [ ! -s "$FAKE_LINKS" ]'

start
bash "$SILENT" "$WORK/out" "сыграй вальс" >"$WORK/said" 2>&1
code=$?
check "без «на синтезаторе» - отказ, робота не трогаем" '[ "$code" = 2 ] && [ ! -s "$FAKE_LOG" ]'

[ "$failures" = 0 ] || { echo "упало проверок: $failures"; exit 1; }
echo "все проверки прошли"
