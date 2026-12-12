#!/usr/bin/env bash
# Тест scripts/maintenance/robbox_aliases.sh (issue #5324): алиасы оператора на плате запускают стек
# с тем же окружением compose, с которым его поднял деплой, и не обновляют робота в обход деплоя.
#
# До правки `rbstart` был `docker compose up -d`: на плате он читает один .env и собирает имена образов
# с голым тегом канала. `rbupdate` и `rbsync` делали `git pull` и `docker compose pull --policy always`
# и поднимали стек на этих образах. `rbstart-all` поднимал на одной плате стеки трёх ролей.
#
# Плата — временный HOME с чекаутом: настоящие robbox_aliases.sh и deployed_env.sh, каталог роли
# с .env и файлом версий. docker и git — фейки в PATH; фейковый docker собирает имена образов так же,
# как compose роли (тег сервиса, иначе тег канала). Переменные тегов вымышленные (DEMO_*_TAG): настоящее
# имя сторож scripts/ci/check_image_versions_usage.sh принял бы за потребителя тега.
#
# Запуск: bash scripts/maintenance/tests/test_robbox_aliases.sh

set -uo pipefail

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../../.." && pwd)"
ALIASES="$REPO_ROOT/scripts/maintenance/robbox_aliases.sh"
DEPLOYED_ENV="$REPO_ROOT/scripts/deploy/deployed_env.sh"

WORK="$(mktemp -d)"
trap 'rm -rf "$WORK"' EXIT

pass=0
failures=0
ok() { echo "PASS: $1"; pass=$((pass + 1)); }
ko() { echo "FAIL: $1"; failures=$((failures + 1)); }
check() { local msg=$1; shift; if "$@"; then ok "$msg"; else ko "$msg"; fi; }
refute() { local msg=$1; shift; if "$@"; then ko "$msg"; else ok "$msg"; fi; }

mkdir -p "$WORK/bin"
cat > "$WORK/bin/docker" << 'EOF'
#!/usr/bin/env bash
env_file_value() { sed -n "s/^$1=//p" .env 2>/dev/null | tail -n 1; }
images() {
    local tag="${IMAGE_TAG:-$(env_file_value IMAGE_TAG)}"
    local prefix="${SERVICE_IMAGE_PREFIX:-$(env_file_value REGISTRY)/krikz/rob_box}"
    echo "$prefix:voice-assistant-humble-${DEMO_VOICE_TAG:-$tag}"
}
case "$1 $2" in
    "compose config") images; exit 0 ;;
    "image inspect")
        printf '%s\n' "$FAKE_PRESENT" | grep -qxF -- "$3" && exit 0
        exit 1
        ;;
esac
echo "docker $* :: cwd=$(basename "$PWD") :: $(images | tr '\n' ' ')" >> "$FAKE_LOG"
exit 0
EOF
cat > "$WORK/bin/git" << 'EOF'
#!/usr/bin/env bash
if [ "$1 $2" = "rev-parse HEAD" ]; then
    echo aaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaa
    exit 0
fi
echo "git $*" >> "$FAKE_LOG"
exit 0
EOF
chmod +x "$WORK/bin/docker" "$WORK/bin/git"

PREFIX="10.1.1.249:5000/krikz/rob_box"
export FAKE_LOG="$WORK/calls.log"
# На плате лежит только образ с SHA-тегом — как после деплоя и уборки.
export FAKE_PRESENT="$PREFIX:voice-assistant-humble-dev-31dca63"

# new_board [старый] — HOME с чекаутом; «старый» — без scripts/deploy/deployed_env.sh.
new_board() {
    BOARD="$(mktemp -d "$WORK/home.XXXXXX")"
    mkdir -p "$BOARD/rob_box_project/scripts/maintenance" "$BOARD/rob_box_project/scripts/deploy"
    cp "$ALIASES" "$BOARD/rob_box_project/scripts/maintenance/"
    [ "${1:-}" = old ] || cp "$DEPLOYED_ENV" "$BOARD/rob_box_project/scripts/deploy/"
    for role in main vision sound; do
        mkdir -p "$BOARD/rob_box_project/docker/$role"
        printf 'ROS_DISTRO=humble\nIMAGE_TAG=dev\nREGISTRY=10.1.1.249:5000\n' > "$BOARD/rob_box_project/docker/$role/.env"
        printf 'DEMO_VOICE_TAG=dev-31dca63\n' > "$BOARD/rob_box_project/docker/$role/.image-versions.dev"
    done
    : > "$FAKE_LOG"
}

# on_board <каталог от чекаута> <команда оператора> — как в оболочке после входа по ssh.
on_board() {
    local dir="$1" command="$2"
    # shellcheck disable=SC2016  # $HOME, $1 и $2 раскрывает оболочка «платы», не этот тест
    env -u IMAGE_TAG -u SERVICE_IMAGE_PREFIX -u DEMO_VOICE_TAG HOME="$BOARD" PATH="$WORK/bin:$PATH" \
        bash -c 'shopt -s expand_aliases
                 source "$HOME/rob_box_project/scripts/maintenance/robbox_aliases.sh" > /dev/null
                 cd "$HOME/rob_box_project/$1" || exit 99
                 eval "$2"' _ "$dir" "$command" > "$WORK/out.txt" 2>&1
}

calls() { grep -c . "$FAKE_LOG"; }

# --- rbstart: образы — те, что выкатил деплой ---------------------------------
new_board
check "rbstart: exits 0" on_board docker/sound rbstart
check "rbstart: one compose up, images are not pulled" \
    grep -q '^docker compose up -d --pull never :: cwd=sound :: ' "$FAKE_LOG"
check "rbstart: the stack gets the SHA-tagged image" \
    grep -qF " $PREFIX:voice-assistant-humble-dev-31dca63 " "$FAKE_LOG"
refute "rbstart: the bare channel tag is not requested" \
    grep -qF " $PREFIX:voice-assistant-humble-dev " "$FAKE_LOG"
check "rbstart: nothing else was run" test "$(calls)" -eq 1

# --- rbpull: тянет закреплённые образы, а не тег канала ------------------------
new_board
check "rbpull: exits 0" on_board docker/sound rbpull
check "rbpull: pulls with the deploy environment" \
    grep -q "^docker compose pull :: cwd=sound :: $PREFIX:voice-assistant-humble-dev-31dca63 " "$FAKE_LOG"

# --- rbupdate и rbsync: робота с платы не обновляют ---------------------------
for command in rbupdate rbsync; do
    new_board
    refute "$command: is not a success" on_board docker/sound "$command"
    check "$command: runs neither git nor docker" test "$(calls)" -eq 0
    check "$command: names the deploy workflow" grep -qF "L: Deploy and Verify" "$WORK/out.txt"
done

# --- rbstart-all: чужие роли на этой плате не поднимаются ---------------------
new_board
refute "rbstart-all: is not a success" on_board docker/sound rbstart-all
check "rbstart-all: runs nothing" test "$(calls)" -eq 0
check "rbstart-all: says what to do" grep -qF "rbstart" "$WORK/out.txt"

# --- чекаут старше #5324: rbstart работает как раньше и говорит об этом --------
new_board old
check "old checkout: rbstart still starts the stack" on_board docker/sound rbstart
check "old checkout: compose up ran" grep -q '^docker compose up -d --pull never :: cwd=sound' "$FAKE_LOG"
check "old checkout: the operator is told" grep -qF "чекаут старше #5324" "$WORK/out.txt"

# --- остальное не тронуто ------------------------------------------------------
new_board
check "rbstop: plain compose down" on_board docker/sound rbstop
check "rbstop: ran in the role directory" grep -q '^docker compose down :: cwd=sound' "$FAKE_LOG"

# --- статически: ни один алиас не обновляет образы в обход деплоя --------------
refute "static: no alias pulls images by the channel tag" grep -nE 'compose pull --policy always' "$ALIASES"
refute "static: no alias starts the stack with a bare compose up" \
    grep -nE "^alias [a-z-]+='[^']*docker compose up -d'" "$ALIASES"
# rbcheck зовёт scripts/diagnostics/diagnose_data_flow.sh: диагностика стек не перезапускает.
DIAGNOSE="$REPO_ROOT/scripts/diagnostics/diagnose_data_flow.sh"
check "static: rbcheck still points at the diagnostic" grep -qF "diagnostics/diagnose_data_flow.sh" "$ALIASES"
refute "static: the diagnostic does not stop or start the stack" \
    grep -nE "^[^#]*docker[- ]compose[^|]*(down|up)" "$DIAGNOSE"
check "script: bash -n" bash -n "$ALIASES"
check "diagnostic: bash -n" bash -n "$DIAGNOSE"

echo "----"
echo "passed=$pass failed=$failures"
[ "$failures" -eq 0 ]
