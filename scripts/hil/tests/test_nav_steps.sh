#!/usr/bin/env bash
# Регресс ступеней 4–7 раздела 4.5 на стенде — scripts/hil/ladder/run_nav_steps.sh.
# Робота и docker нет: ssh подменён фейком в PATH, ответы пробы, процессы и журналы — запись набора №8 (fixtures).
#   bash scripts/hil/tests/test_nav_steps.sh
set -uo pipefail

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../../.." && pwd)"
STEPS="$REPO_ROOT/scripts/hil/ladder/run_nav_steps.sh"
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
    *"State.Status"*) printf '%s\n' running ;;
    *"ros2 topic info"*) printf 'Subscription count: 1\nCM_MARK\n/controller_manager\n' ;;
    *"candump"*) printf '%s\n' "${FAKE_CAN-(1.0) can0 904#00000000}" ;;
    *"docker cp"*) cat >"$FAKE_PROBE_COPY" ;;
    "bash -s")
        cat >/dev/null
        if grep -q 'hil_probe.py nav' "$FAKE_SSH_LOG"; then cat "$FAKE_RECORD/processes_after.txt"; else cat "$FAKE_RECORD/processes_before.txt"; fi
        ;;
    *"hil_probe.py nav --goal 3.0,"*) printf 'zenoh: шум транспорта\n'; cat "$FAKE_RECORD/goal_1.txt" ;;
    *"hil_probe.py nav --goal 5.0,"*) cat "$FAKE_RECORD/goal_2.txt" ;;
    *"docker logs"*" nav2 "*) cat "$FAKE_RECORD/nav2.log" ;;
    *"docker logs"*" followpath-watchdog "*) cat "$FAKE_RECORD/watchdog.log" ;;
    "date +%s") printf '%s\n' 1797919808 ;;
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
export FAKE_RECORD="$REPO_ROOT/tests/unit/scripts/fixtures/hil_nav_steps_n8"
export HIL_CONF="$REPO_ROOT/scripts/hil/hil.conf"
export HIL_NAV_STEPS_CAN_SECS=1

pass=0
fail=0
ok() { printf 'PASS: %s\n' "$1"; pass=$((pass + 1)); }
ko() { printf 'FAIL: %s\n' "$1"; fail=$((fail + 1)); }

run_steps() {
    : >"$FAKE_SSH_LOG"
    rm -rf "$WORK/out"
    bash "$STEPS" --out "$WORK/out" >"$WORK/stdout" 2>"$WORK/stderr"
    rc=$?
    return 0
}
first_line() { grep -n -m1 -- "$1" "$FAKE_SSH_LOG" | cut -d: -f1; }
no_goals() { ! grep -q 'hil_probe.py nav' "$FAKE_SSH_LOG"; }

run_steps
if [ "$rc" -eq 0 ] && grep -q 'Итог: FAIL — 0' "$WORK/out/verdict.txt"; then
    ok "набор №8: отказов нет, выход 0, вердикт в каталоге записи"
else
    ko "набор №8: rc=$rc out=$(cat "$WORK/stdout") err=$(cat "$WORK/stderr")"
fi
if cmp -s "$FAKE_PROBE_COPY" "$REPO_ROOT/scripts/hil/checks/probe.py"; then ok "проба скопирована как есть"; else ko "проба не та"; fi
if grep -q zenoh "$WORK/out/goal_1.txt"; then ko "шум zenoh попал в запись"; else ok "шум zenoh отрезан"; fi
can_line=$(first_line candump)
before_line=$(first_line 'bash -s')
goal1_line=$(first_line 'goal 3.0,0.0,0')
goal2_line=$(first_line 'goal 5.0,0.0,0')
logs_line=$(first_line 'docker logs')
if [ "$can_line" -lt "$before_line" ] && [ "$before_line" -lt "$goal1_line" ] && [ "$((goal1_line + 1))" -eq "$goal2_line" ] \
    && [ "$goal2_line" -lt "$logs_line" ]; then
    ok "изоляция, процессы, две цели подряд, журналы"
else
    ko "порядок: can=$can_line процессы=$before_line цели=$goal1_line,$goal2_line журналы=$logs_line"
fi
if grep -q 'docker logs -t --since 1797919808 nav2 ' "$FAKE_SSH_LOG"; then ok "журнал nav2 — с начала ступеней по часам Main"; else ko "журнал nav2"; fi

FAKE_LOCK=free run_steps
if [ "$rc" -eq 2 ] && grep -q 'стенд не поднят' "$WORK/stderr" && no_goals; then ok "нет замка HIL: выход 2 без целей"; else ko "нет замка: rc=$rc err=$(cat "$WORK/stderr")"; fi

FAKE_ROS2_CONTROL=running run_steps
if [ "$rc" -eq 2 ] && grep -q 'ros2-control работает' "$WORK/stderr" && no_goals; then ok "ros2-control running: выход 2 без целей"; else ko "ros2-control: rc=$rc err=$(cat "$WORK/stderr")"; fi

FAKE_CAN='(1.0) can0 100#00000000' run_steps
if [ "$rc" -eq 2 ] && grep -q 'командных кадров VESC' "$WORK/stderr" && no_goals; then ok "кадр VESC: выход 2 без целей"; else ko "VESC: rc=$rc err=$(cat "$WORK/stderr")"; fi

HIL_NAV_STEPS_GOALS="3.0,0.0,0" run_steps
if [ "$rc" -eq 2 ] && grep -q 'нужны две' "$WORK/stderr" && [ ! -s "$FAKE_SSH_LOG" ]; then ok "одна цель: выход 2 до ssh"; else ko "одна цель: rc=$rc err=$(cat "$WORK/stderr")"; fi

cp -r "$FAKE_RECORD" "$WORK/aborted"
sed 's/status=SUCCEEDED/status=ABORTED/' "$FAKE_RECORD/goal_2.txt" >"$WORK/aborted/goal_2.txt"
FAKE_RECORD="$WORK/aborted" run_steps
if [ "$rc" -eq 1 ] && grep -q 'вторая цель подряд: FAIL — не взята: ABORTED' "$WORK/stdout"; then ok "вторая цель не взята: FAIL, выход 1"; else ko "ABORTED: rc=$rc out=$(cat "$WORK/stdout")"; fi

bash "$STEPS" --bad >/dev/null 2>"$WORK/usage"
if [ $? -eq 2 ] && grep -q 'run_nav_steps.sh' "$WORK/usage"; then ok "неизвестный ключ: справка и выход 2"; else ko "справка"; fi

printf 'итог: %s pass, %s fail\n' "$pass" "$fail"
[ "$fail" -eq 0 ]
