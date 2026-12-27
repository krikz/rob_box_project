#!/usr/bin/env bash
# Регресс запуска разговора на стенде — scripts/hil/talk/run_talk.sh: без замка HIL и изоляции робот не слышит ни фразы.
# Робота и docker нет: ssh подменён фейком в PATH, вместо talk_stand.py — запись его аргументов.
#   bash scripts/hil/tests/test_talk.sh
set -uo pipefail

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../../.." && pwd)"
TALK="$REPO_ROOT/scripts/hil/talk/run_talk.sh"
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
shift
case "$*" in
    *"test -e"*) printf '%s\n' "${FAKE_LOCK:-locked}" ;;
    *"ros2-control"*) printf '%s\n' "${FAKE_ROS2_CONTROL-exited}" ;;
    *"State.Status"*) printf '%s\n' running ;;
    *"ros2 topic info"*) printf 'Subscription count: 1\nCM_MARK\n/controller_manager\n' ;;
    *"candump"*) printf '%s\n' "${FAKE_CAN-(1.0) can0 904#00000000}" ;;
    *) printf 'unexpected ssh: %s\n' "$*" >&2; exit 9 ;;
esac
ENDSSH
# Настоящий python нужен изоляции: она считает кадры VESC. Запуск talk_stand.py только записываем.
cat >"$WORK/bin/fake_python" <<'ENDPY'
#!/usr/bin/env bash
case "$1" in
    *talk_stand.py) printf '%s %s %s|%s\n' "$HIL_SOUND_HOST" "$HIL_SANDBOX_HOST" "$HIL_SIM_PREFIX" "$*" >"${FAKE_TALK:?}"; exit "${FAKE_RC:-0}" ;;
    *) exec python3 "$@" ;;
esac
ENDPY
chmod +x "$WORK/bin/ssh" "$WORK/bin/fake_python"

export PATH="$WORK/bin:$PATH"
export PYTHON="$WORK/bin/fake_python"
export FAKE_TALK="$WORK/talk"
export HIL_CONF="$REPO_ROOT/scripts/hil/hil.conf"
export HIL_TALK_CAN_SECS=1
export HIL_TALK_OUT="$WORK/out"

pass=0
fail=0
ok() { printf 'PASS: %s\n' "$1"; pass=$((pass + 1)); }
ko() { printf 'FAIL: %s\n' "$1"; fail=$((fail + 1)); }

run_talk() {
    rm -f "$FAKE_TALK"
    bash "$TALK" "$@" >"$WORK/stdout" 2>"$WORK/stderr"
    rc=$?
    return 0
}

run_talk --scene вместо --repeat 3
if [ "$rc" -eq 0 ] && grep -q "rob-box-hil|.*talk_stand.py --out $WORK/out --scene вместо --repeat 3" "$FAKE_TALK"; then
    ok "изоляция есть: сцена, повторы и адреса стенда дошли"
else
    ko "запуск: rc=$rc talk=$(cat "$FAKE_TALK" 2>/dev/null) err=$(cat "$WORK/stderr")"
fi

FAKE_RC=1 run_talk
if [ "$rc" -eq 1 ]; then ok "отказ сцены: выход 1"; else ko "отказ сцены: rc=$rc"; fi

FAKE_LOCK=free run_talk
if [ "$rc" -eq 2 ] && [ ! -e "$FAKE_TALK" ]; then ok "нет замка HIL: выход 2, фраз нет"; else ko "нет замка: rc=$rc"; fi

FAKE_ROS2_CONTROL=running run_talk
if [ "$rc" -eq 2 ] && [ ! -e "$FAKE_TALK" ]; then ok "ros2-control работает: выход 2, фраз нет"; else ko "ros2-control: rc=$rc"; fi

FAKE_CAN='(1.0) can0 100#00000000' run_talk
if [ "$rc" -eq 2 ] && [ ! -e "$FAKE_TALK" ]; then ok "кадр VESC: выход 2, фраз нет"; else ko "VESC: rc=$rc"; fi

FAKE_LOCK=free run_talk --list
if [ "$rc" -eq 0 ] && grep -q -- '--list' "$FAKE_TALK"; then ok "--list: стенд не нужен"; else ko "--list: rc=$rc"; fi

printf 'итог: %s pass, %s fail\n' "$pass" "$fail"
[ "$fail" -eq 0 ]
