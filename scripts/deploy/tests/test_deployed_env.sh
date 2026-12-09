#!/usr/bin/env bash
# Регресс-тест issue #5324: юнит автозапуска после перезагрузки поднимает стек
# с тем же окружением compose, с которым его поднял деплой.
#
# scripts/deploy/deployed_env.sh гоняется с фейковыми `docker` и `git` в PATH.
# Фейковый docker собирает имена образов так же, как docker/<роль>/docker-compose.yaml:
# тег сервиса (*_TAG), иначе тег канала (IMAGE_TAG из оболочки или из .env).
# Переменные тегов в тесте вымышленные (DEMO_*_TAG): настоящее имя из .image-versions в этом
# файле сторож scripts/ci/check_image_versions_usage.sh принял бы за потребителя тега.
#
#  1. Случай #5324 как на Sound Pi 09.12.2026: на плате только образы с SHA-тегом,
#     записи деплоя нет — команда юнита получает SHA-теги, а не голый тег канала.
#  2. record пишет ровно то, что деплой экспортировал; exec отдаёт это команде.
#  3. Запись с чужого коммита: первым идёт .image-versions чекаута; запись берётся,
#     только если её образы на плате, а образов чекаута нет.
#  4. Проверка образов не может отменить команду; мусор в записи не исполняется.
#
# Запуск: bash scripts/deploy/tests/test_deployed_env.sh

set -uo pipefail

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../../.." && pwd)"
SCRIPT="$REPO_ROOT/scripts/deploy/deployed_env.sh"

WORK="$(mktemp -d)"
trap 'rm -rf "$WORK"' EXIT

pass=0
failures=0
ok() { echo "PASS: $1"; pass=$((pass + 1)); }
ko() { echo "FAIL: $1"; failures=$((failures + 1)); }
# check <msg> <cmd...> — PASS, если команда успешна; refute — наоборот.
check() { local msg=$1; shift; if "$@"; then ok "$msg"; else ko "$msg"; fi; }
refute() { local msg=$1; shift; if "$@"; then ko "$msg"; else ok "$msg"; fi; }

# --- фейковые docker и git --------------------------------------------------
#   FAKE_PRESENT    образы, которые `image inspect` считает локальными (по строке)
#   FAKE_CONFIG_RC  код возврата `compose config` (default 0)
#   FAKE_UP_RC      код возврата `compose up` (default 0)
#   FAKE_HEAD       ответ `git rev-parse HEAD`; пусто — git «не знает» (код 128)
# `compose up` пишет в журнал свои аргументы и образы, которые он бы потребовал.
mkdir -p "$WORK/bin"
cat > "$WORK/bin/docker" << 'EOF'
#!/usr/bin/env bash
env_file_value() { sed -n "s/^$1=//p" .env 2>/dev/null | tail -n 1; }
images() {
    local tag="${IMAGE_TAG:-$(env_file_value IMAGE_TAG)}"
    local prefix="${SERVICE_IMAGE_PREFIX:-$(env_file_value REGISTRY)/krikz/rob_box}"
    echo "$prefix:voice-assistant-humble-${DEMO_VOICE_TAG:-$tag}"
    echo "$prefix:quest-humble-${DEMO_QUEST_TAG:-$tag}"
    echo "eclipse/zenoh:1.10.2"
}
case "$1 $2" in
    "compose config")
        echo "docker $*" >> "$FAKE_LOG"
        [ "${FAKE_CONFIG_RC:-0}" -eq 0 ] || exit "$FAKE_CONFIG_RC"
        images
        exit 0
        ;;
    "image inspect")
        printf '%s\n' "$FAKE_PRESENT" | grep -qxF -- "$3" && exit 0
        exit 1
        ;;
    "compose up")
        echo "docker $* :: $(images | tr '\n' ' ')" >> "$FAKE_LOG"
        exit "${FAKE_UP_RC:-0}"
        ;;
esac
echo "docker $*" >> "$FAKE_LOG"
exit 0
EOF
cat > "$WORK/bin/git" << 'EOF'
#!/usr/bin/env bash
if [ "$1 $2" = "rev-parse HEAD" ]; then
    [ -n "${FAKE_HEAD:-}" ] || exit 128
    echo "$FAKE_HEAD"
    exit 0
fi
exit 0
EOF
chmod +x "$WORK/bin/docker" "$WORK/bin/git"

REGISTRY=10.1.1.249:5000
PREFIX="$REGISTRY/krikz/rob_box"
HEAD_A=aaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaa
HEAD_B=bbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbb
CLEAN_ENV=(-u IMAGE_TAG -u SERVICE_IMAGE_PREFIX -u DEMO_VOICE_TAG -u DEMO_QUEST_TAG -u ROBBOX_DEPLOYED_ENV_FILE)

# Каталог роли как на Sound Pi 09.12: .env с тегом канала и файл версий с SHA-тегами.
new_project() {
    PROJ="$(mktemp -d "$WORK/proj.XXXXXX")"
    printf 'ROS_DISTRO=humble\nIMAGE_TAG=dev\nREGISTRY=%s\n' "$REGISTRY" > "$PROJ/.env"
    printf '# Sound Pi image versions — staging\n\nDEMO_VOICE_TAG=dev-31dca63\nDEMO_QUEST_TAG=dev-315f79e\n' \
        > "$PROJ/.image-versions.dev"
    export FAKE_LOG="$PROJ/docker.log"
    : > "$FAKE_LOG"
    unset FAKE_CONFIG_RC FAKE_UP_RC
}

# deploy_record <IMAGE_TAG> <SERVICE_IMAGE_PREFIX> <HEAD> — как шаг «Start Containers».
deploy_record() {
    (
        cd "$PROJ" || exit 99
        export IMAGE_TAG="$1" SERVICE_IMAGE_PREFIX="$2" FAKE_HEAD="$3"
        set -a
        # shellcheck disable=SC1090
        . "./.image-versions.$1"
        set +a
        PATH="$WORK/bin:$PATH" bash "$SCRIPT" record
    ) > "$PROJ/out.txt" 2> "$PROJ/err.txt"
}

# unit_start <HEAD> — как юнит: чистое окружение, каталог роли, команда запуска стека.
unit_start() {
    (
        cd "$PROJ" || exit 99
        env "${CLEAN_ENV[@]}" PATH="$WORK/bin:$PATH" FAKE_HEAD="$1" \
            bash "$SCRIPT" exec docker compose up -d --pull never
    ) > "$PROJ/out.txt" 2> "$PROJ/err.txt"
}

# up_saw <образ> — команда юнита потребовала ровно этот образ.
up_saw() { grep -E '^docker compose up -d --pull never :: ' "$FAKE_LOG" | grep -qF -- " $1 "; }
up_ran_once() { [ "$(grep -cE '^docker compose up -d --pull never :: ' "$FAKE_LOG")" -eq 1 ]; }
said() { grep -qF -- "$1" "$PROJ/err.txt"; }

DEPLOYED=$'10.1.1.249:5000/krikz/rob_box:voice-assistant-humble-dev-31dca63\n10.1.1.249:5000/krikz/rob_box:quest-humble-dev-315f79e\neclipse/zenoh:1.10.2'

# --- case 1: #5324 — записи нет, на плате только SHA-теги ---------------------
new_project
export FAKE_PRESENT="$DEPLOYED"
refute "case1: образа с голым тегом на плате нет (исходный сбой юнита)" \
    grep -qxF -- "$PREFIX:voice-assistant-humble-dev" <<< "$FAKE_PRESENT"
check "case1: команда юнита выполнена" unit_start "$HEAD_A"
check "case1: команда запущена один раз" up_ran_once
check "case1: voice-assistant с SHA-тегом из .image-versions.dev" up_saw "$PREFIX:voice-assistant-humble-dev-31dca63"
check "case1: quest с SHA-тегом из .image-versions.dev" up_saw "$PREFIX:quest-humble-dev-315f79e"
refute "case1: голый тег канала не запрошен" up_saw "$PREFIX:voice-assistant-humble-dev"
check "case1: в журнале названо окружение" said ".image-versions.dev из чекаута"

# --- case 2: record пишет то, что экспортировал деплой -------------------------
new_project
check "case2: record ⇒ exit 0" deploy_record dev "$PREFIX" "$HEAD_A"
check "case2: IMAGE_TAG записан" grep -qxF 'IMAGE_TAG=dev' "$PROJ/.deployed.env"
check "case2: SERVICE_IMAGE_PREFIX записан" grep -qxF "SERVICE_IMAGE_PREFIX=$PREFIX" "$PROJ/.deployed.env"
check "case2: DEMO_VOICE_TAG записан" grep -qxF 'DEMO_VOICE_TAG=dev-31dca63' "$PROJ/.deployed.env"
check "case2: DEMO_QUEST_TAG записан" grep -qxF 'DEMO_QUEST_TAG=dev-315f79e' "$PROJ/.deployed.env"
check "case2: коммит чекаута в шапке" grep -qxF "# git_head: $HEAD_A" "$PROJ/.deployed.env"
check "case2: время записи в шапке" grep -qE '^# recorded_at: [0-9]{4}-[0-9]{2}-[0-9]{2}T[0-9:]{8}Z$' "$PROJ/.deployed.env"
refute "case2: временных файлов не осталось" compgen -G "$PROJ/.deployed.env.*"

# --- case 3: деплой production из чекаута develop — без записи юнит этого не узнает
new_project
printf 'DEMO_VOICE_TAG=latest-1111111\nDEMO_QUEST_TAG=latest-2222222\n' > "$PROJ/.image-versions.latest"
GHCR=ghcr.io/krikz/rob_box
check "case3: record ⇒ exit 0" deploy_record latest "$GHCR" "$HEAD_A"
export FAKE_PRESENT="$GHCR:voice-assistant-humble-latest-1111111"$'\n'"$GHCR:quest-humble-latest-2222222"$'\neclipse/zenoh:1.10.2'
check "case3: команда юнита выполнена" unit_start "$HEAD_A"
check "case3: образ из записи: другой реестр и тег latest" up_saw "$GHCR:voice-assistant-humble-latest-1111111"
check "case3: второй сервис тоже из записи" up_saw "$GHCR:quest-humble-latest-2222222"
check "case3: в журнале названа запись деплоя" said "запись деплоя .deployed.env"

# --- case 4: запись своего коммита идёт раньше файла версий --------------------
new_project
check "case4: record ⇒ exit 0" deploy_record dev "$PREFIX" "$HEAD_A"
printf 'DEMO_VOICE_TAG=dev-9999999\nDEMO_QUEST_TAG=dev-9999999\n' > "$PROJ/.image-versions.dev"
export FAKE_PRESENT="$DEPLOYED"$'\n'"$PREFIX:voice-assistant-humble-dev-9999999"$'\n'"$PREFIX:quest-humble-dev-9999999"
check "case4: команда юнита выполнена" unit_start "$HEAD_A"
check "case4: взята запись, а не файл версий" up_saw "$PREFIX:voice-assistant-humble-dev-31dca63"

# --- case 5: запись с чужого коммита, её образы убраны — берётся чекаут -------
new_project
check "case5: record ⇒ exit 0" deploy_record dev "$PREFIX" "$HEAD_A"
printf 'DEMO_VOICE_TAG=dev-9999999\nDEMO_QUEST_TAG=dev-9999999\n' > "$PROJ/.image-versions.dev"
export FAKE_PRESENT="$PREFIX:voice-assistant-humble-dev-9999999"$'\n'"$PREFIX:quest-humble-dev-9999999"$'\neclipse/zenoh:1.10.2'
check "case5: команда юнита выполнена" unit_start "$HEAD_B"
check "case5: образы чекаута, а не устаревшей записи" up_saw "$PREFIX:voice-assistant-humble-dev-9999999"
check "case5: в журнале сказано, что запись с другого коммита" said "сделана на коммите aaaaaaaaa, в чекауте bbbbbbbbb"

# --- case 6: код обновили, новые образы не скачаны — стек поднимается на записи
new_project
check "case6: record ⇒ exit 0" deploy_record dev "$PREFIX" "$HEAD_A"
printf 'DEMO_VOICE_TAG=dev-9999999\nDEMO_QUEST_TAG=dev-9999999\n' > "$PROJ/.image-versions.dev"
export FAKE_PRESENT="$DEPLOYED"
check "case6: команда юнита выполнена" unit_start "$HEAD_B"
check "case6: образы записи — то, что стояло до перезагрузки" up_saw "$PREFIX:voice-assistant-humble-dev-31dca63"
check "case6: недостающий образ чекаута назван" said "$PREFIX:voice-assistant-humble-dev-9999999"

# --- case 7: запись с чужого коммита, оба набора на плате — берётся чекаут ----
new_project
check "case7: record ⇒ exit 0" deploy_record dev "$PREFIX" "$HEAD_A"
printf 'DEMO_VOICE_TAG=dev-9999999\nDEMO_QUEST_TAG=dev-9999999\n' > "$PROJ/.image-versions.dev"
export FAKE_PRESENT="$DEPLOYED"$'\n'"$PREFIX:voice-assistant-humble-dev-9999999"$'\n'"$PREFIX:quest-humble-dev-9999999"
check "case7: команда юнита выполнена" unit_start "$HEAD_B"
check "case7: образы чекаута" up_saw "$PREFIX:voice-assistant-humble-dev-9999999"

# --- case 8: git не отвечает — записи верим ------------------------------------
new_project
check "case8: record ⇒ exit 0" deploy_record dev "$PREFIX" "$HEAD_A"
printf 'DEMO_VOICE_TAG=dev-9999999\nDEMO_QUEST_TAG=dev-9999999\n' > "$PROJ/.image-versions.dev"
export FAKE_PRESENT="$DEPLOYED"$'\n'"$PREFIX:voice-assistant-humble-dev-9999999"$'\n'"$PREFIX:quest-humble-dev-9999999"
check "case8: команда юнита выполнена" unit_start ""
check "case8: взята запись" up_saw "$PREFIX:voice-assistant-humble-dev-31dca63"

# --- case 9: полного набора нет нигде — команда всё равно запускается ----------
new_project
export FAKE_PRESENT='eclipse/zenoh:1.10.2' FAKE_UP_RC=1
refute "case9: код возврата команды передан (1)" unit_start "$HEAD_A"
check "case9: команда запущена один раз" up_ran_once
check "case9: взят первый кандидат — файл версий" up_saw "$PREFIX:voice-assistant-humble-dev-31dca63"
check "case9: недостающий образ назван" said "$PREFIX:voice-assistant-humble-dev-31dca63"
check "case9: причина выбора названа" said "полного набора образов нет ни у одного окружения"
unset FAKE_UP_RC

# --- case 10: `compose config` упал — проверка не отменяет команду -------------
new_project
export FAKE_PRESENT="$DEPLOYED" FAKE_CONFIG_RC=1
check "case10: команда юнита выполнена" unit_start "$HEAD_A"
check "case10: команда запущена один раз" up_ran_once
check "case10: сказано, что проверить не удалось" said "образы проверить не удалось"
unset FAKE_CONFIG_RC

# --- case 11: чужая строка в записи не исполняется, запись не берётся ----------
new_project
check "case11: record ⇒ exit 0" deploy_record dev "$PREFIX" "$HEAD_A"
# Строка должна попасть в файл дословно: исполнить её может только тот, кто сделает source.
# shellcheck disable=SC2016
printf 'DEMO_QUEST_TAG=$(touch %s/pwned)\n' "$PROJ" >> "$PROJ/.deployed.env"
export FAKE_PRESENT="$DEPLOYED"
check "case11: команда юнита выполнена" unit_start "$HEAD_A"
refute "case11: строка из записи не исполнена" test -e "$PROJ/pwned"
check "case11: взят файл версий" said ".image-versions.dev из чекаута"
check "case11: битая строка названа" said "строка не вида ИМЯ=значение"

# --- case 12: record отказывает на значении не из тега и убирает старую запись -
new_project
check "case12: первая запись сделана" deploy_record dev "$PREFIX" "$HEAD_A"
printf 'DEMO_VOICE_TAG=dev-31dca63\nDEMO_QUEST_TAG=dev-315f79e\n' > "$PROJ/.image-versions.bad"
refute "case12: record с пробелом и ; в значении ⇒ exit 1" deploy_record bad "$PREFIX; touch $PROJ/pwned" "$HEAD_A"
refute "case12: старая запись удалена" test -e "$PROJ/.deployed.env"
refute "case12: временных файлов не осталось" compgen -G "$PROJ/.deployed.env.*"
refute "case12: значение не исполнено" test -e "$PROJ/pwned"

# --- case 13: record не выдумывает переменные, которых в оболочке нет ----------
new_project
(
    cd "$PROJ" || exit 99
    env "${CLEAN_ENV[@]}" PATH="$WORK/bin:$PATH" FAKE_HEAD="$HEAD_A" IMAGE_TAG=dev bash "$SCRIPT" record
) > "$PROJ/out.txt" 2> "$PROJ/err.txt"
check "case13: IMAGE_TAG записан" grep -qxF 'IMAGE_TAG=dev' "$PROJ/.deployed.env"
refute "case13: SERVICE_IMAGE_PREFIX не записан" grep -q '^SERVICE_IMAGE_PREFIX=' "$PROJ/.deployed.env"
refute "case13: *_TAG не записаны" grep -q '_TAG=dev-' "$PROJ/.deployed.env"

# --- case 14: exec отдаёт команде окружение и возвращает её код ----------------
new_project
export FAKE_PRESENT="$DEPLOYED"
(
    cd "$PROJ" || exit 99
    # shellcheck disable=SC2016
    env "${CLEAN_ENV[@]}" PATH="$WORK/bin:$PATH" FAKE_HEAD="$HEAD_A" \
        bash "$SCRIPT" exec bash -c 'echo "$DEMO_VOICE_TAG $DEMO_QUEST_TAG"; exit 7'
) > "$PROJ/out.txt" 2> "$PROJ/err.txt"
check "case14: код возврата команды — 7" test "$?" -eq 7
check "case14: команда видит теги" grep -qxF 'dev-31dca63 dev-315f79e' "$PROJ/out.txt"

# --- case 15: show печатает выбор и ничего не запускает -------------------------
new_project
export FAKE_PRESENT="$DEPLOYED"
(
    cd "$PROJ" || exit 99
    env "${CLEAN_ENV[@]}" PATH="$WORK/bin:$PATH" FAKE_HEAD="$HEAD_A" bash "$SCRIPT" show
) > "$PROJ/out.txt" 2> "$PROJ/err.txt"
check "case15: show ⇒ exit 0" test "$?" -eq 0
check "case15: выбор напечатан" grep -qF '.image-versions.dev из чекаута — все образы на плате' "$PROJ/out.txt"
check "case15: переменные напечатаны" grep -qxF 'DEMO_VOICE_TAG=dev-31dca63' "$PROJ/out.txt"
refute "case15: compose up не вызывался" grep -q '^docker compose up' "$FAKE_LOG"

# --- case 16: без команды и с неизвестной подкомандой — код 2 -------------------
new_project
(cd "$PROJ" && PATH="$WORK/bin:$PATH" bash "$SCRIPT" exec) > "$PROJ/out.txt" 2> "$PROJ/err.txt"
check "case16: exec без команды ⇒ exit 2" test "$?" -eq 2
(cd "$PROJ" && PATH="$WORK/bin:$PATH" bash "$SCRIPT" restart) > "$PROJ/out.txt" 2> "$PROJ/err.txt"
check "case16: неизвестная подкоманда ⇒ exit 2" test "$?" -eq 2
check "case16: печатается справка" said "deployed_env.sh record"
refute "case16: docker не вызывался" test -s "$FAKE_LOG"

# --- case 17: каждый .image-versions.* из репозитория читается скриптом --------
# Формат файла пишет CI; строка, которую скрипт не разберёт, тихо выключила бы
# кандидата versions на роботе.
for file in "$REPO_ROOT"/docker/*/.image-versions.*; do
    role_dir="$(dirname "$file")"
    tag="${file##*.image-versions.}"
    want="$(grep -cE '^[A-Z][A-Z0-9_]*=' "$file")"
    got="$(
        cd "$role_dir" || exit 99
        env "${CLEAN_ENV[@]}" PATH="$WORK/bin:$PATH" FAKE_HEAD="$HEAD_A" FAKE_LOG=/dev/null FAKE_CONFIG_RC=1 \
            IMAGE_TAG="$tag" ROBBOX_DEPLOYED_ENV_FILE="$WORK/no-record" bash "$SCRIPT" show 2> /dev/null \
            | grep -cE '^[A-Z][A-Z0-9_]*='
    )"
    name="${role_dir##*/}/.image-versions.$tag"
    check "case17: $name — прочитано переменных: $got из $want" test "$got" -eq "$want"
    check "case17: $name — файл не пуст" test "$want" -gt 0
done

echo "----"
echo "passed=$pass failed=$failures"
[ "$failures" -eq 0 ]
