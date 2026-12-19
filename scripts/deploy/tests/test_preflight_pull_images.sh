#!/usr/bin/env bash
# Регресс-тест issue #2930: деплой не должен останавливать/удалять работающие
# контейнеры, если нужных образов нет.
#
# 1. scripts/deploy/preflight_pull_images.sh с фейковым `docker` в PATH:
#    - pull упал / образа нет локально ⇒ exit 1 и НИ ОДНОГО down/rm/up;
#    - все образы на месте ⇒ exit 0 и дальше идут down/rm/up.
#    «Дальше» моделируется так же, как в workflow: preflight — отдельный шаг,
#    и следующий шаг (Stop/Start) выполняется только при его успехе.
# 2. Порядок шагов в ".github/workflows/L-Deploy and Verify.yml": для каждого
#    Pi шаг Pull (с preflight) стоит ДО Stop Containers, не маскируется
#    `|| echo`, не имеет continue-on-error, и нигде нет --ignore-pull-failures.
# 3. Повтор pull (issue #5280): разовый сбой реестра не роняет выкатку, отказ
#    всех попыток роняет её как раньше, мусор в числе попыток до docker не доходит.
#
# Запуск: bash scripts/deploy/tests/test_preflight_pull_images.sh

set -uo pipefail

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../../.." && pwd)"
SCRIPT="$REPO_ROOT/scripts/deploy/preflight_pull_images.sh"
WORKFLOW="$REPO_ROOT/.github/workflows/L-Deploy and Verify.yml"

WORK="$(mktemp -d)"
trap 'rm -rf "$WORK"' EXIT

pass=0
failures=0
ok() { echo "PASS: $1"; pass=$((pass + 1)); }
ko() { echo "FAIL: $1"; failures=$((failures + 1)); }

# --- фейковый docker -------------------------------------------------------
# Пишет каждый вызов в $FAKE_DOCKER_LOG. Поведение:
#   FAKE_PULL_RC        — код возврата `compose pull` (default 0)
#   FAKE_PULL_FAILS     — сколько первых вызовов `compose pull` падают с ошибкой
#                         сети, как 08.12 (#5280); дальше — FAKE_PULL_RC
#   FAKE_IMAGES         — вывод `compose config --images` (по строке)
#   FAKE_PRESENT        — образы, которые `image inspect` считает локальными
mkdir -p "$WORK/bin"
cat > "$WORK/bin/docker" <<'EOF'
#!/usr/bin/env bash
echo "docker $*" >> "$FAKE_DOCKER_LOG"
case "$1 $2" in
  "compose config")
    if [ "${3:-}" = "--images" ]; then printf '%s\n' "$FAKE_IMAGES"; fi
    exit 0 ;;
  "compose pull")
    pulls=$(grep -c '^docker compose pull' "$FAKE_DOCKER_LOG")
    if [ "$pulls" -le "${FAKE_PULL_FAILS:-0}" ]; then
      echo 'zenoh-router Error Head "https://registry-1.docker.io/v2/eclipse/zenoh/manifests/1.10.2": net/http: request canceled while waiting for connection (Client.Timeout exceeded while awaiting headers)' >&2
      exit 1
    fi
    exit "${FAKE_PULL_RC:-0}" ;;
  "image inspect")
    printf '%s\n' "$FAKE_PRESENT" | grep -qxF -- "$3" && exit 0
    exit 1 ;;
esac
exit 0
EOF
chmod +x "$WORK/bin/docker"

# Фейковый sleep: пауза между попытками pull пишется в тот же журнал и не ждёт.
cat > "$WORK/bin/sleep" <<'EOF'
#!/usr/bin/env bash
echo "sleep $*" >> "$FAKE_DOCKER_LOG"
EOF
chmod +x "$WORK/bin/sleep"

ALL_IMAGES=$'reg/rob_box:rtabmap-humble-dev\nreg/rob_box:nav2-humble-dev\neclipse/zenoh:1.6.2\nreg/rob_box:nav2-humble-dev'

# Моделирует шаги workflow: Pull(preflight) → [только при успехе] Stop → Start.
run_deploy() {
    export FAKE_DOCKER_LOG="$WORK/docker.log"
    : > "$FAKE_DOCKER_LOG"
    PATH="$WORK/bin:$PATH" bash "$SCRIPT" > "$WORK/out.txt" 2>&1
    local rc=$?
    if [ "$rc" -eq 0 ]; then
        PATH="$WORK/bin:$PATH" docker compose down --remove-orphans --timeout 20
        PATH="$WORK/bin:$PATH" docker rm -f abc
        PATH="$WORK/bin:$PATH" docker compose up -d --force-recreate --pull never
    fi
    return "$rc"
}

# check <msg> <cmd...> — PASS, если команда успешна; refute — наоборот.
check()  { local msg=$1; shift; if "$@"; then ok "$msg"; else ko "$msg"; fi; }
refute() { local msg=$1; shift; if "$@"; then ko "$msg"; else ok "$msg"; fi; }
logged() { grep -qE -- "$1" "$FAKE_DOCKER_LOG"; }
# logged_times <регэксп> <число> — строк журнала с регэкспом ровно столько.
logged_times() { [ "$(grep -cE -- "$1" "$FAKE_DOCKER_LOG")" -eq "$2" ]; }
DESTRUCTIVE='^docker (compose (down|up|rm|stop)|rm|stop|container prune)'

# --- case 1: образа нет в реестре (pull падает), локально тоже нет ---------
export REGISTRY_SOURCE=local FAKE_IMAGES="$ALL_IMAGES" FAKE_PULL_RC=1
export FAKE_PRESENT=$'reg/rob_box:nav2-humble-dev\neclipse/zenoh:1.6.2'
refute "case1: pull failure ⇒ exit 1" run_deploy
refute "case1: no down/rm/up called" logged "$DESTRUCTIVE"
refute "case1: pull without --ignore-pull-failures" logged '--ignore-pull-failures'
check "case1: pull tried 3 times by default (#5280)" logged_times '^docker compose pull --policy always$' 3
check "case1: default pause 20 s between attempts" logged_times '^sleep 20$' 2
check "case1: attempts named in the error" grep -q 'попыток: 3' "$WORK/out.txt"

# --- case 2: pull «успешен», но образа нет локально (напр. registry_source=skip)
export REGISTRY_SOURCE=skip FAKE_PULL_RC=0
refute "case2: missing image ⇒ exit 1" run_deploy
refute "case2: no down/rm/up called" logged "$DESTRUCTIVE"
refute "case2: skip ⇒ no pull" logged '^docker compose pull'
check "case2: missing image named in output" grep -q 'rtabmap-humble-dev' "$WORK/out.txt"

# --- case 3: всё на месте ⇒ идём дальше -----------------------------------
export REGISTRY_SOURCE=local FAKE_PULL_RC=0
export FAKE_PRESENT=$'reg/rob_box:rtabmap-humble-dev\nreg/rob_box:nav2-humble-dev\neclipse/zenoh:1.6.2'
check "case3: all images present ⇒ exit 0" run_deploy
check "case3: pulled with --policy always" logged '^docker compose pull --policy always$'
check "case3: stop proceeds (down)" logged '^docker compose down'
check "case3: start proceeds (up -d)" logged '^docker compose up -d'
check "case3: one pull is enough when it succeeds" logged_times '^docker compose pull' 1
refute "case3: no pause when the first pull succeeds" logged '^sleep '

# --- case 4 (#5280): реестр не ответил один раз, вторая попытка проходит ---
export FAKE_PULL_FAILS=1
check "case4: one registry timeout ⇒ exit 0" run_deploy
check "case4: second pull made" logged_times '^docker compose pull --policy always$' 2
check "case4: one pause between the two pulls" logged_times '^sleep 20$' 1
check "case4: retry announced as a warning" grep -q '::warning title=Deploy preflight (#5280)::' "$WORK/out.txt"
check "case4: stop proceeds (down)" logged '^docker compose down'
check "case4: start proceeds (up -d)" logged '^docker compose up -d'

# --- case 5 (#5280): число попыток и пауза задаются окружением ---------------
export FAKE_PULL_FAILS=1 PREFLIGHT_PULL_ATTEMPTS=1
refute "case5: PREFLIGHT_PULL_ATTEMPTS=1 ⇒ no retry, exit 1" run_deploy
check "case5: pull called once" logged_times '^docker compose pull' 1
refute "case5: no down/rm/up called" logged "$DESTRUCTIVE"
export FAKE_PULL_FAILS=4 PREFLIGHT_PULL_ATTEMPTS=5 PREFLIGHT_PULL_PAUSE_S=7
check "case5: 5 attempts cover 4 failures ⇒ exit 0" run_deploy
check "case5: pull called 5 times" logged_times '^docker compose pull' 5
check "case5: pause from PREFLIGHT_PULL_PAUSE_S" logged_times '^sleep 7$' 4
# Пустая переменная — умолчание, как и незаданная: workflow может передать пустую строку.
export FAKE_PULL_FAILS=2 PREFLIGHT_PULL_ATTEMPTS='' PREFLIGHT_PULL_PAUSE_S=''
check "case5: empty values mean defaults ⇒ third attempt passes" run_deploy
check "case5: defaults give 3 pulls" logged_times '^docker compose pull' 3
check "case5: defaults give 20 s pauses" logged_times '^sleep 20$' 2

# --- case 6 (#5280): мусор в числах — отказ до первого обращения к docker ----
export FAKE_PULL_FAILS=0
for bad in 0 -1 many 2.5; do
    export PREFLIGHT_PULL_ATTEMPTS="$bad" PREFLIGHT_PULL_PAUSE_S=20
    refute "case6: PREFLIGHT_PULL_ATTEMPTS='$bad' ⇒ exit 1" run_deploy
    refute "case6: PREFLIGHT_PULL_ATTEMPTS='$bad' ⇒ docker not called" logged '^docker '
done
for bad in -1 soon 1.5; do
    export PREFLIGHT_PULL_ATTEMPTS=3 PREFLIGHT_PULL_PAUSE_S="$bad"
    refute "case6: PREFLIGHT_PULL_PAUSE_S='$bad' ⇒ exit 1" run_deploy
    refute "case6: PREFLIGHT_PULL_PAUSE_S='$bad' ⇒ docker not called" logged '^docker '
done
unset PREFLIGHT_PULL_ATTEMPTS PREFLIGHT_PULL_PAUSE_S FAKE_PULL_FAILS

# --- workflow order ---------------------------------------------------------
if python3 - "$WORKFLOW" <<'PY'
# Без PyYAML (на ubuntu-latest его может не быть): режем файл на шаги по
# строкам `      - name:` — у deploy-and-verify это единственный формат шага.
import re, sys
text = open(sys.argv[1], encoding="utf-8").read()
steps = []
for part in re.split(r"(?m)^      - name: ", text)[1:]:
    if_m = re.search(r"(?m)^        if: (.*)$", part)
    steps.append({
        "name": part.splitlines()[0].strip().strip('"'),
        "run": part,
        "if": if_m.group(1) if if_m else "",
        "continue-on-error": re.search(r"(?m)^        continue-on-error:", part) is not None,
    })
names = [s["name"] for s in steps]
errors = []
for pi in ("Vision Pi", "Main Pi"):
    idx = {k: names.index(f"[{pi}] {k}") for k in ("Pull Docker Images", "Stop Containers", "Start Containers")}
    pull = steps[idx["Pull Docker Images"]]
    if not idx["Pull Docker Images"] < idx["Stop Containers"] < idx["Start Containers"]:
        errors.append(f"{pi}: order must be Pull < Stop < Start, got {idx}")
    run = pull.get("run", "")
    if "preflight_pull_images.sh" not in run:
        errors.append(f"{pi}: Pull step does not call preflight_pull_images.sh")
    if "|| echo" in run or pull.get("continue-on-error"):
        errors.append(f"{pi}: Pull step failure is masked")
    if "skip" in str(pull.get("if", "")):
        errors.append(f"{pi}: Pull step must run for registry_source=skip too (local image check)")
for s in steps:
    code = [l for l in s["run"].splitlines() if not l.strip().startswith("#")]
    if any("--ignore-pull-failures" in l for l in code):
        errors.append(f"{s.get('name')}: uses --ignore-pull-failures")
if errors:
    print("\n".join(errors))
sys.exit(1 if errors else 0)
PY
then ok "workflow: Pull(preflight) before Stop for both Pi, not masked"; else ko "workflow order/masking"; fi

echo "----"
echo "passed=$pass failed=$failures"
[ "$failures" -eq 0 ]
