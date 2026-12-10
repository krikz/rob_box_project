#!/usr/bin/env bash
# Тест scripts/deploy/stop_report.sh (issue #5340): отчёт называет контейнеры,
# которых docker убил по таймауту, не меняет код команды остановки и не выдаёт
# «не проверено» за «всё вышло».
#
# Замер 09.12.2026 (деплой 48428607848): из 29 контейнеров 23 не вышли по
# SIGTERM за 20 с. В выводе `compose down` это не видно: строки `Stopped`
# одинаковые. Видно только в журнале dockerd — строка из него взята сюда как есть.
#
# Фейковые docker и journalctl в PATH. Запуск: bash scripts/deploy/tests/test_stop_report.sh

set -uo pipefail

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../../.." && pwd)"
SCRIPT="$REPO_ROOT/scripts/deploy/stop_report.sh"
WORKFLOW="$REPO_ROOT/.github/workflows/L-Deploy and Verify.yml"

WORK="$(mktemp -d)"
trap 'rm -rf "$WORK"' EXIT

pass=0
failures=0
ok() { echo "PASS: $1"; pass=$((pass + 1)); }
ko() { echo "FAIL: $1"; failures=$((failures + 1)); }
check()  { local msg=$1; shift; if "$@"; then ok "$msg"; else ko "$msg"; fi; }
refute() { local msg=$1; shift; if "$@"; then ko "$msg"; else ok "$msg"; fi; }

mkdir -p "$WORK/bin"
# docker ps --no-trunc: работающие контейнеры из $WORK/containers.txt («<id> <имя>» по строке).
# С форматом «ID имя» — строки целиком, с форматом «ID» — только ID. Флага -a скрипт не даёт:
# остановленный до команды контейнер командой не остановлен. Файл ps-broken — docker не отвечает.
cat > "$WORK/bin/docker" << 'FAKE'
#!/usr/bin/env bash
if [ "${1:-}" = "ps" ]; then
    [ ! -e "$FAKE_STATE/ps-broken" ] || exit 1
    case " $* " in
        *" -a "*) echo "fake docker: ps -a не ожидался" >&2; exit 1 ;;
    esac
    case "$*" in
        *'{{.ID}} {{.Names}}'*) cat "$FAKE_STATE/containers.txt" ;;
        *'{{.ID}}'*) awk '{ print $1 }' "$FAKE_STATE/containers.txt" ;;
        *) echo "fake docker: неизвестный формат ps: $*" >&2; exit 1 ;;
    esac
    exit 0
fi
echo "fake docker: unexpected: $*" >&2
exit 1
FAKE
# journalctl: содержимое $WORK/journal.txt; FAKE_JOURNAL_RC != 0 — журнал не читается.
cat > "$WORK/bin/journalctl" << 'FAKE'
#!/usr/bin/env bash
printf '%s\n' "$*" >> "$FAKE_STATE/journalctl.args"
[ "${FAKE_JOURNAL_RC:-0}" -eq 0 ] || exit "$FAKE_JOURNAL_RC"
cat "$FAKE_STATE/journal.txt"
FAKE
# Команда остановки: пишет свои аргументы и выходит с кодом FAKE_STOP_RC. После неё работают только
# контейнеры из survivors.txt — как cadvisor и promtail в деплое, которых `compose down` не трогает.
# FAKE_BREAK_PS=1 — после остановки docker перестаёт отвечать.
cat > "$WORK/bin/stop-command" << 'FAKE'
#!/usr/bin/env bash
printf '%s\n' "$*" >> "$FAKE_STATE/stop.args"
cp "$FAKE_STATE/survivors.txt" "$FAKE_STATE/containers.txt"
[ "${FAKE_BREAK_PS:-0}" -ne 1 ] || : > "$FAKE_STATE/ps-broken"
exit "${FAKE_STOP_RC:-0}"
FAKE
chmod +x "$WORK/bin/docker" "$WORK/bin/journalctl" "$WORK/bin/stop-command"

NAV2_ID="f635eb037d87e968ffeabc57dee2688bd9f17aa2e263c409b6cb96d02b10b076"
ROUTER_ID="a26f5e56a00d651679b27041f826d12443c1f77db8ebae5c63783777f47b1ae0"
FACE_ID="05b8e0e6e4abfa58237a7b1628faeab83cd1f57b333b53af80c89f733f74ff8f"
ALIEN_ID="cccccccccccccccccccccccccccccccccccccccccccccccccccccccccccccccc"
CADVISOR_ID="1b1e79161999e9a06031f7752abde5737d4e482d154578f66b67e123f24a8712"
PROMTAIL_ID="ef4a53ebf4ab2ac137e2610e88111903802771f34c0ea43e642b6f1d73007480"

# Строка dockerd как на Vision Pi 10.12.2026 (journalctl -u docker -o cat), меняется только ID и сигнал.
kill_line() {
    printf 'time="2026-12-10T02:16:00.966385861+03:00" level=info msg="Container failed to exit within 20s of signal %s - using the force" container=%s spanID=19c53726f52748fd traceID=edf2352cf85df5467827f16d187f8579\n' "$2" "$1"
}

# Плата до остановки: три контейнера стека и два контейнера мониторинга. Команда остановки оставляет
# работать только мониторинг — так `compose down` без профиля monitoring ведёт себя в деплое.
reset_state() {
    printf '%s cadvisor-vision\n%s promtail-vision\n' "$CADVISOR_ID" "$PROMTAIL_ID" > "$WORK/survivors.txt"
    {
        printf '%s nav2\n%s zenoh-router-vision\n%s vision-face\n' "$NAV2_ID" "$ROUTER_ID" "$FACE_ID"
        cat "$WORK/survivors.txt"
    } > "$WORK/containers.txt"
    rm -f "$WORK/ps-broken"
    : > "$WORK/journal.txt"
    : > "$WORK/journalctl.args"
    : > "$WORK/stop.args"
    : > "$WORK/out.txt"
    export FAKE_STATE="$WORK" FAKE_STOP_RC=0 FAKE_JOURNAL_RC=0 FAKE_BREAK_PS=0
}

run_report() {
    PATH="$WORK/bin:$PATH" bash "$SCRIPT" "$@" > "$WORK/out.txt" 2>&1
}

# --- все вышли по сигналу ---------------------------------------------------
reset_state
echo 'time="2026-12-10T02:16:00+03:00" level=info msg="ignoring event" container=whatever' >> "$WORK/journal.txt"
check "clean: exits with the stop command code 0" run_report run stop-command compose down --timeout 20
# Деплой 48466512913 сказал «все 9», «все 11», «все 15» при 7, 9 и 13 остановленных: в счёт шли cadvisor и promtail.
check "clean: counts the stopped containers, not everything on the board" grep -qx "stop: все 3 контейнеров вышли по сигналу" "$WORK/out.txt"
refute "clean: no warning" grep -q "::warning" "$WORK/out.txt"
check "clean: the stop command ran once with its arguments" test "$(cat "$WORK/stop.args")" = "compose down --timeout 20"
check "clean: journal is read for the docker unit" grep -q -- "-u docker" "$WORK/journalctl.args"
check "clean: journal is read from the moment before the stop" grep -Eq -- "--since @[0-9]+" "$WORK/journalctl.args"

# --- двое убиты, третий вышел; чужой контейнер в журнале не считается --------
reset_state
{
    kill_line "$ROUTER_ID" 15
    kill_line "$FACE_ID" 2
    kill_line "$ALIEN_ID" 15
} >> "$WORK/journal.txt"
check "killed: exits 0 (report does not change the code)" run_report --label "Vision Pi" run stop-command compose down
check "killed: names both with signal and grace" \
    grep -qx "stop \[Vision Pi\]: убито по таймауту 2 из 3: zenoh-router-vision (сигнал 15, срок 20s), vision-face (сигнал 2, срок 20s)" "$WORK/out.txt"
refute "killed: container that left on the signal is not named" grep -q "nav2" "$WORK/out.txt"
check "killed: warning for the run summary carries the label" grep -q "^::warning title=Контейнеры убиты по таймауту (Vision Pi)::2 из 3" "$WORK/out.txt"

# --- код команды остановки возвращается как есть -----------------------------
reset_state
export FAKE_STOP_RC=7
run_report run stop-command compose down
check "rc: stop command code is returned" test "$?" -eq 7
check "rc: report is still printed" grep -q "^stop: все 3 контейнеров вышли по сигналу" "$WORK/out.txt"

# --- журнал не читается: «не проверено», а не «все вышли» --------------------
reset_state
export FAKE_JOURNAL_RC=1
kill_line "$ROUTER_ID" 15 >> "$WORK/journal.txt"
check "no-journal: exits with the stop command code" run_report run stop-command compose down
check "no-journal: says not checked" grep -q "^stop: не проверено — журнал dockerd не читается" "$WORK/out.txt"
refute "no-journal: does not claim everyone left" grep -q "вышли по сигналу" "$WORK/out.txt"

# --- контейнеров до остановки не было ---------------------------------------
reset_state
: > "$WORK/containers.txt"
: > "$WORK/survivors.txt"
check "empty: exits 0" run_report run stop-command compose down
check "empty: says not checked" grep -q "^stop: не проверено — до остановки не работал ни один контейнер" "$WORK/out.txt"
check "empty: the stop command still ran" test -s "$WORK/stop.args"

# --- команда никого не остановила: «не проверено», а не «все 0 вышли» ----------
reset_state
cp "$WORK/containers.txt" "$WORK/survivors.txt"
check "nothing-stopped: exits 0" run_report run stop-command compose down
check "nothing-stopped: says not checked" grep -qx "stop: не проверено — команда не остановила ни одного контейнера" "$WORK/out.txt"
refute "nothing-stopped: does not claim everyone left" grep -q "вышли по сигналу" "$WORK/out.txt"

# --- docker после остановки не отвечает: счёта нет, отчёт так и говорит --------
reset_state
export FAKE_BREAK_PS=1 FAKE_STOP_RC=3
run_report run stop-command compose down
check "ps-broken: stop command code is returned" test "$?" -eq 3
check "ps-broken: says not checked" grep -qx "stop: не проверено — список контейнеров после остановки не получен" "$WORK/out.txt"
refute "ps-broken: does not claim everyone left" grep -q "вышли по сигналу" "$WORK/out.txt"

# --- `docker restart`: убитый контейнер снова работает с тем же ID и всё равно назван ---
reset_state
{
    printf '%s nav2\n' "$NAV2_ID"
    cat "$WORK/survivors.txt"
} > "$WORK/containers.txt"
cp "$WORK/containers.txt" "$WORK/survivors.txt"
kill_line "$NAV2_ID" 15 >> "$WORK/journal.txt"
check "restart: exits 0" run_report --label "Main Pi" run stop-command restart nav2
check "restart: the killed container is counted and named" \
    grep -qx "stop \[Main Pi\]: убито по таймауту 1 из 1: nav2 (сигнал 15, срок 20s)" "$WORK/out.txt"

# --- без команды — отказ, ничего не запущено ---------------------------------
reset_state
run_report run
check "usage: no command is an error" test "$?" -eq 2
refute "usage: nothing was run" test -s "$WORK/stop.args"

# --- workflow: три платы останавливают стек через отчёт ----------------------
if python3 - "$WORKFLOW" << 'PY'
import re, sys
text = open(sys.argv[1], encoding="utf-8").read()
errors = []
for board, role in (("Vision Pi", "vision"), ("Sound Pi", "sound"), ("Main Pi", "main")):
    step = f"[{board}] Stop Containers"
    parts = [part for part in re.split(r"(?m)^      - name: ", text)[1:] if part.splitlines()[0].strip().strip('"') == step]
    if not parts:
        errors.append(f"шаг не найден: {step}")
        continue
    code = "\n".join(line for line in parts[0].splitlines() if not line.strip().startswith("#"))
    want = (
        f"cd ~/rob_box_project/docker/{role} && bash ../../scripts/deploy/stop_report.sh --label \"{board}\" "
        "run docker compose down --remove-orphans --timeout 20"
    )
    if want not in code:
        errors.append(f"{step}: остановка идёт не через stop_report.sh")
if errors:
    print("\n".join(errors))
    sys.exit(1)
PY
then ok "workflow: three boards stop the stack through the report"
else ko "workflow wiring"
fi

# --- большой стек: отчёт не зависит от гонки в конвейере --------------------
# 400 контейнеров - список длиннее буфера конвейера. С `printf | grep -q` под pipefail проверка «список
# пуст» изредка срабатывала на непустом списке (код 141). Двадцать прогонов подряд дают один и тот же ответ.
reset_state
: > "$WORK/survivors.txt"
for number in $(seq 1 400); do
    printf '%064x svc-%s\n' "$number" "$number"
done > "$WORK/containers.txt"
cp "$WORK/containers.txt" "$WORK/many.txt"
stable=1
for _ in $(seq 1 20); do
    cp "$WORK/many.txt" "$WORK/containers.txt"
    run_report run stop-command compose down
    grep -qx "stop: все 400 контейнеров вышли по сигналу" "$WORK/out.txt" || stable=0
done
check "many: 400 containers are counted the same way twenty times" test "$stable" -eq 1

check "script: no pipeline decides whether the snapshot is empty" \
    bash -c "! grep -nE 'printf .*known.*\\| *grep -q' \"\$1\"" _ "$SCRIPT"
check "script: bash -n" bash -n "$SCRIPT"

echo "----"
echo "passed=$pass failed=$failures"
[ "$failures" -eq 0 ]
