#!/usr/bin/env bash
# Регресс ступени 12 раздела 4.5 на стенде — scripts/hil/blind/run_blind_step.sh (сторож «вслепую», #6614).
# Робота и docker нет: ssh подменён фейком в PATH, запись пробника и журнал сторожа — набор №9 (fixtures).
#   bash scripts/hil/tests/test_blind_step.sh
set -uo pipefail

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../../.." && pwd)"
STEP="$REPO_ROOT/scripts/hil/blind/run_blind_step.sh"
FIXTURES="$REPO_ROOT/tests/unit/scripts/fixtures"
WORK="$(mktemp -d)"
trap 'rm -rf "$WORK"' EXIT

mkdir -p "$WORK/bin"
cat >"$WORK/bin/ssh" <<'ENDSSH'
#!/usr/bin/env bash
while [ "$#" -gt 0 ]; do
    case "$1" in
        -o) shift 2 ;;
        *) break ;;
    esac
done
host="$1"
shift
printf '%s|%s\n' "$host" "$*" >>"${FAKE_SSH_LOG:?}"
case "$*" in
    *"test -e"*) printf '%s\n' "${FAKE_LOCK:-locked}" ;;
    *"ros2-control"*) printf '%s\n' "${FAKE_ROS2_CONTROL-exited}" ;;
    *"State.Status"*) printf '%s\n' "${FAKE_GAZEBO:-running}" ;;
    *"ros2 topic info"*) printf '%s\n' "$FAKE_GRAPH" ;;
    *"candump"*) printf '%s\n' "${FAKE_CAN-}" ;;
    *"date +%s"*) printf '%s\n' 1797937850 ;;
    *"cat > "*) cat >"$FAKE_PROBE_COPY" ;;
    *"docker cp"*) ;;
    *"pkill"*) ;;
    *"topic pub"*) ;;
    *"gz service"*)
        if [ -n "${FAKE_GZ_FAIL:-}" ] && [[ "$*" == *"data: 0.05"* ]]; then
            exit 1
        fi
        ;;
    *"cat /tmp/blind_probe.log"*) cat "$FAKE_PROBE_LOG" ;;
    *"docker logs"*) cat "$FAKE_GUARD_LOG" ;;
    *)
        printf 'unexpected ssh: %s\n' "$*" >&2
        exit 9
        ;;
esac
ENDSSH
chmod +x "$WORK/bin/ssh"

export PATH="$WORK/bin:$PATH"
export FAKE_SSH_LOG="$WORK/ssh.log"
export FAKE_PROBE_COPY="$WORK/probe_copy.py"
export FAKE_PROBE_LOG="$FIXTURES/hil_blind_n9_probe.log"
export FAKE_GUARD_LOG="$FIXTURES/hil_blind_n9_guard.log"
export HIL_CONF="$REPO_ROOT/scripts/hil/hil.conf"
export HIL_BLIND_LEAD_S=0 HIL_BLIND_FORWARD_S=0 HIL_BLIND_BLIND_S=0 HIL_BLIND_BACK_S=0 HIL_BLIND_RESTORE_WAIT_S=0
export HIL_BLIND_CAN_SECS=1
export FAKE_GRAPH=$'Subscription count: 1\nCM_MARK\n/controller_manager'
export FAKE_CAN='(1.0) can0 904#00000000'

pass=0
fail=0
ok() { printf 'PASS: %s\n' "$1"; pass=$((pass + 1)); }
ko() { printf 'FAIL: %s\n' "$1"; fail=$((fail + 1)); }

run_step() {
    : >"$FAKE_SSH_LOG"
    rm -rf "$WORK/out"
    bash "$STEP" --out "$WORK/out" >"$WORK/stdout" 2>"$WORK/stderr"
    rc=$?
    return 0
}
first_line() { grep -n -m1 -- "$1" "$FAKE_SSH_LOG" | cut -d: -f1; }
no_commands() { ! grep -q -e 'topic pub' -e 'gz service' "$FAKE_SSH_LOG"; }

run_step
if [ "$rc" -eq 0 ] && grep -q 'Итог: FAIL — 0' "$WORK/stdout" && [ -s "$WORK/out/verdict.txt" ]; then
    ok "набор №9: все проверки PASS, выход 0"
else
    ko "набор №9: rc=$rc out=$(cat "$WORK/stdout") err=$(cat "$WORK/stderr")"
fi
if cmp -s "$FAKE_PROBE_COPY" "$REPO_ROOT/scripts/hil/blind/blind_probe.py"; then ok "пробник скопирован как есть"; else ko "пробник не тот"; fi
can_line=$(first_line candump)
pub_line=$(first_line 'topic pub')
if [ -n "$can_line" ] && [ -n "$pub_line" ] && [ "$can_line" -lt "$pub_line" ]; then
    ok "изоляция до первой команды"
else
    ko "порядок: candump=$can_line pub=$pub_line"
fi
if grep -q 'x: 0.10}' "$FAKE_SSH_LOG" && grep -q 'x: -0.10}' "$FAKE_SSH_LOG"; then ok "вперёд и назад по /cmd_vel_web"; else ko "команды пульта"; fi
cut_line=$(first_line 'data: 0.05')
restore_line=$(first_line 'data: 10')
if [ -n "$cut_line" ] && [ -n "$restore_line" ] && [ "$cut_line" -lt "$restore_line" ]; then
    ok "скан снят и возвращён"
else
    ko "скан: cut=$cut_line restore=$restore_line"
fi
if grep -q 'docker logs -t --since 1797937850 proximity-guard' "$FAKE_SSH_LOG"; then ok "журнал сторожа с времени Main"; else ko "журнал сторожа"; fi

FAKE_LOCK=free run_step
if [ "$rc" -eq 2 ] && grep -q 'стенд не поднят' "$WORK/stderr" && no_commands; then ok "нет замка HIL: выход 2 без команд"; else ko "нет замка: rc=$rc err=$(cat "$WORK/stderr")"; fi

FAKE_ROS2_CONTROL=running run_step
if [ "$rc" -eq 2 ] && grep -q 'ros2-control работает' "$WORK/stderr" && no_commands; then ok "ros2-control running: выход 2 без команд"; else ko "ros2-control: rc=$rc err=$(cat "$WORK/stderr")"; fi

FAKE_ROS2_CONTROL="" run_step
if [ "$rc" -eq 2 ] && grep -q 'не доказано' "$WORK/stderr" && no_commands; then ok "ros2-control не доказан: выход 2"; else ko "не доказан: rc=$rc err=$(cat "$WORK/stderr")"; fi

FAKE_GAZEBO=exited run_step
if [ "$rc" -eq 2 ] && grep -q 'gazebo не работает' "$WORK/stderr" && no_commands; then ok "gazebo погашен: выход 2"; else ko "gazebo: rc=$rc err=$(cat "$WORK/stderr")"; fi

FAKE_GRAPH=$'Subscription count: 2\nCM_MARK\n/controller_manager' run_step
if [ "$rc" -eq 2 ] && grep -q 'подписчиков: 2' "$WORK/stderr" && no_commands; then ok "два подписчика: выход 2"; else ko "подписчики: rc=$rc err=$(cat "$WORK/stderr")"; fi

FAKE_CAN='(1.0) can0 100#00000000' run_step
if [ "$rc" -eq 2 ] && grep -q 'командных кадров VESC' "$WORK/stderr" && no_commands; then ok "кадр VESC: выход 2 без команд"; else ko "VESC: rc=$rc err=$(cat "$WORK/stderr")"; fi

FAKE_CAN="" run_step
if [ "$rc" -eq 2 ] && grep -q 'can0 пуст' "$WORK/stderr" && no_commands; then ok "пустой can0: выход 2"; else ko "пустой can0: rc=$rc err=$(cat "$WORK/stderr")"; fi

FAKE_GZ_FAIL=1 run_step
if [ "$rc" -eq 2 ] && grep -q 'set_rate 0.05 не принят' "$WORK/stderr" \
    && [ "$(first_line pkill)" -gt "$(first_line 'data: 0.05')" ] && grep -q 'data: 10' "$FAKE_SSH_LOG"; then
    ok "слепота не включилась: пульт погашен, скан возвращён trap'ом, выход 2"
else
    ko "сбой gz: rc=$rc err=$(cat "$WORK/stderr") log=$(cat "$FAKE_SSH_LOG")"
fi

: >"$WORK/empty_guard.log"
FAKE_GUARD_LOG="$WORK/empty_guard.log" run_step
if [ "$rc" -eq 1 ] && grep -q 'сторож слепоты не заметил' "$WORK/stdout" && grep -q 'data: 10' "$FAKE_SSH_LOG"; then
    ok "сторож молчит: вердикт FAIL, выход 1, скан возвращён"
else
    ko "FAIL-вердикт: rc=$rc out=$(cat "$WORK/stdout")"
fi

bash "$STEP" --bad >/dev/null 2>"$WORK/usage"
if [ $? -eq 2 ] && grep -q 'run_blind_step.sh' "$WORK/usage"; then ok "неизвестный ключ: справка и выход 2"; else ko "справка"; fi

if bash -n "$STEP"; then ok "bash -n сценария"; else ko "bash -n сценария"; fi

printf 'итог: %s pass, %s fail\n' "$pass" "$fail"
[ "$fail" -eq 0 ]
