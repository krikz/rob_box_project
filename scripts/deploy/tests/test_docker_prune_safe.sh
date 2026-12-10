#!/usr/bin/env bash
# Регресс-тест issue #5089 и #5347: уборка образов на борту не снимает тег, на
# который ссылается контейнер (running или stopped), мусор без контейнеров
# удаляет, --dry-run ничего не меняет, пропавший тег восстанавливается
# из Image контейнера без сети.
#
# Деплой №8 (run 44991405421): `docker image prune -af` снял локальные теги
# `*-dev-acd5a8d` у 8 сервисов Main Pi при живых контейнерах
# (Total reclaimed space: 0B). Следующий `compose up --pull never` упал
# «No such image».
#
# Фейковый docker в PATH (как scripts/deploy/tests/test_preflight_pull_images.sh).
# Состояние образов и контейнеров — файлы в $WORK, не живой демон.
#
# Запуск: bash scripts/deploy/tests/test_docker_prune_safe.sh

set -uo pipefail

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../../.." && pwd)"
SCRIPT="$REPO_ROOT/scripts/deploy/docker_prune_safe.sh"
WORKFLOW="$REPO_ROOT/.github/workflows/L-Deploy and Verify.yml"

WORK="$(mktemp -d)"
trap 'rm -rf "$WORK"' EXIT

pass=0
failures=0
ok() { echo "PASS: $1"; pass=$((pass + 1)); }
ko() { echo "FAIL: $1"; failures=$((failures + 1)); }
check()  { local msg=$1; shift; if "$@"; then ok "$msg"; else ko "$msg"; fi; }
refute() { local msg=$1; shift; if "$@"; then ko "$msg"; else ok "$msg"; fi; }

# --- состояние фейкового демона --------------------------------------------
# images.tsv:  <id>\t<ref>     ref="-" — dangling (<none>)
# containers.tsv: <cid>\t<image-id>\t<config-image>\t<service>
# rmi.log:     аргументы rmi (имя или ID), по строке, в порядке вызова
# tag.log:     "<id> <ref>" восстановленных тегов
reset_state() {
    : > "$WORK/images.tsv"
    : > "$WORK/containers.tsv"
    : > "$WORK/rmi.log"
    : > "$WORK/tag.log"
    : > "$WORK/out.txt"
}

add_image() { printf '%s\t%s\n' "$1" "$2" >> "$WORK/images.tsv"; }
add_container() { printf '%s\t%s\t%s\t%s\n' "$1" "$2" "$3" "$4" >> "$WORK/containers.tsv"; }

has_ref() { awk -F '\t' -v ref="$1" '$2 == ref { found=1 } END { exit !found }' "$WORK/images.tsv"; }
has_id()  { awk -F '\t' -v id="$1" '$1 == id { found=1 } END { exit !found }' "$WORK/images.tsv"; }
rmi_logged() { grep -qxF -- "$1" "$WORK/rmi.log"; }
tag_logged() { grep -qxF -- "$1 $2" "$WORK/tag.log"; }

mkdir -p "$WORK/bin"

# Обёртка: FAKE_PS_RC!=0 роняет `docker ps`, остальное отдаёт фейковый
# демон scripts/deploy/tests/fake_docker_prune_safe.sh (отдельный файл,
# чтобы кавычки демона не склеились с этим тестом).
cp "$REPO_ROOT/scripts/deploy/tests/fake_docker_prune_safe.sh" "$WORK/bin/docker.real"
chmod +x "$WORK/bin/docker.real"
cat > "$WORK/bin/docker" << 'WRAP'
#!/usr/bin/env bash
if [ "${FAKE_PS_RC:-0}" -ne 0 ] && [ "${1:-}" = "ps" ]; then
    echo "Cannot connect to the Docker daemon" >&2
    exit 1
fi
exec "$(dirname "$0")/docker.real" "$@"
WRAP
chmod +x "$WORK/bin/docker"

NAV2_REF="ghcr.io/krikz/rob_box/nav2-humble-dev-acd5a8d"
# Формат живого docker 29.8.2: inspect .Image и images --no-trunc — sha256:+64 hex.
# images -q без --no-trunc — первые 12 hex. Скрипт, сравнивающий их в лоб,
# не защищает in-use (тест a обязан это поймать).
NAV2_ID="sha256:f635eb037d87e968ffeabc57dee2688bd9f17aa2e263c409b6cb96d02b10b076"
NAV2_SHORT="f635eb037d87"
OLD_REF="ghcr.io/krikz/rob_box/nav2-humble-dev-faa402e"
OLD_ID="sha256:aaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaa"
UNUSED_ID="sha256:bbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbb"
DANGLING_ID="sha256:cccccccccccccccccccccccccccccccccccccccccccccccccccccccccccccccc"

# Каталог релизов агента обновления — свой у теста, а не /opt/rob_box/releases машины, где идёт тест.
RELEASES="$WORK/releases"
export CHUANGONG_RELEASES_ROOT="$RELEASES"

run_script() {
    export FAKE_STATE="$WORK"
    PATH="$WORK/bin:$PATH" bash "$SCRIPT" "$@" > "$WORK/out.txt" 2>&1
}

# --- (а) образ контейнера сохраняет ВСЕ теги; мусор удаляется --------------
# Тот же ID несёт и текущий тег, и старый (как в деплое №8: один sha,
# два имени). Контейнер ссылается на него. Соседний ID не используется.
reset_state
add_image "$NAV2_ID" "$NAV2_REF"
add_image "$NAV2_ID" "$OLD_REF"
add_image "$UNUSED_ID" "ghcr.io/krikz/rob_box/old-humble-dev-1111111"
add_image "$DANGLING_ID" "-"
add_container "c_nav2" "$NAV2_ID" "$NAV2_REF" "nav2"
export FAKE_COMPOSE_RC=0 FAKE_COMPOSE_IMAGES="$NAV2_REF" FAKE_PS_RC=0

check "a: script exits 0" run_script
check "a: in-use tag kept" has_ref "$NAV2_REF"
check "a: second tag of in-use image kept" has_ref "$OLD_REF"
check "a: in-use id kept" has_id "$NAV2_ID"
refute "a: in-use id not passed to rmi" rmi_logged "$NAV2_ID"
refute "a: in-use short id not passed to rmi" rmi_logged "$NAV2_SHORT"
refute "a: no failed-rmi WARN for in-use id" grep -q "не удалил неиспользуемый образ $NAV2_ID" "$WORK/out.txt"
refute "a: no failed-rmi WARN for in-use short id" grep -q "не удалил неиспользуемый образ $NAV2_SHORT" "$WORK/out.txt"
refute "a: in-use name not passed to rmi" rmi_logged "$NAV2_REF"
refute "a: second name of in-use image not passed to rmi" rmi_logged "$OLD_REF"
check "a: unused image removed by its name" rmi_logged "ghcr.io/krikz/rob_box/old-humble-dev-1111111"
refute "a: unused image gone from state" has_id "$UNUSED_ID"
check "a: dangling image removed by id" rmi_logged "$DANGLING_ID"
refute "a: dangling image gone from state" has_id "$DANGLING_ID"
check "a: summary counts both" grep -q "unused images: удалено 2, не удалено 0" "$WORK/out.txt"
refute "a: no tag restore when tag present" tag_logged "$NAV2_ID" "$NAV2_REF"

# Остановленный контейнер защищает тег так же, как running (ps -aq, не ps -q).
reset_state
add_image "$NAV2_ID" "$NAV2_REF"
add_image "$UNUSED_ID" "ghcr.io/krikz/rob_box/old-humble-dev-2222222"
add_container "c_stopped" "$NAV2_ID" "$NAV2_REF" "nav2"
export FAKE_COMPOSE_RC=1 FAKE_COMPOSE_IMAGES=""
check "a-stopped: exits 0" run_script
check "a-stopped: stopped container keeps tag" has_ref "$NAV2_REF"
refute "a-stopped: in-use id not removed" rmi_logged "$NAV2_ID"
refute "a-stopped: in-use short id not passed to rmi" rmi_logged "$NAV2_SHORT"
refute "a-stopped: unused still removed" has_id "$UNUSED_ID"

# --- (б) неиспользуемый образ удаляется, даже если тегов несколько ---------
# Issue #5347. Живой daemon на `rmi <id>` образа с двумя именами отвечает
# отказом, и уборка по ID не удаляла ничего: 52 образа на трёх платах,
# 22,6 ГБ на Main Pi (замер 09.12.2026). Прежний фейк на `rmi <id>` снимал
# все имена разом, поэтому этот случай был зелёным при сломанной уборке.
TWO_A="10.1.1.249:5000/krikz/rob_box:nav2-humble-dev-3333333"
TWO_B="10.1.1.249:5000/krikz/rob_box:nav2-humble-dev-4444444"
TWO_DIGEST="10.1.1.249:5000/krikz/rob_box@sha256:dddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddddd"

# Сам фейк ведёт себя как daemon: по ID образ с двумя именами не отдаёт.
reset_state
add_image "$UNUSED_ID" "$TWO_A"
add_image "$UNUSED_ID" "$TWO_B"
refusal_rc=0
env FAKE_STATE="$WORK" PATH="$WORK/bin:$PATH" docker rmi "$UNUSED_ID" > "$WORK/refusal.txt" 2>&1 || refusal_rc=$?
check "b-daemon: rmi by id refuses an image with two names" test "$refusal_rc" -ne 0
check "b-daemon: refusal names the reason" grep -q "image is referenced in multiple repositories" "$WORK/refusal.txt"
check "b-daemon: refused image keeps both names" test "$(grep -c "$UNUSED_ID" "$WORK/images.tsv")" -eq 2

reset_state
add_image "$UNUSED_ID" "$TWO_A"
add_image "$UNUSED_ID" "$TWO_B"
add_image "$UNUSED_ID" "$TWO_DIGEST"
export FAKE_COMPOSE_RC=1 FAKE_COMPOSE_IMAGES=""
check "b: exits 0 with only garbage" run_script
refute "b: image with two tags and a digest is gone" has_id "$UNUSED_ID"
check "b: first tag passed to rmi" rmi_logged "$TWO_A"
check "b: second tag passed to rmi" rmi_logged "$TWO_B"
refute "b: no rmi by id while the image has names" rmi_logged "$UNUSED_ID"
check "b: summary" grep -q "unused images: удалено 1, не удалено 0" "$WORK/out.txt"
refute "b: no WARN" grep -q "WARN" "$WORK/out.txt"

# Образ, скачанный по digest: тегов нет, имя — digest-ссылка.
reset_state
add_image "$UNUSED_ID" "$TWO_DIGEST"
export FAKE_COMPOSE_RC=1 FAKE_COMPOSE_IMAGES=""
check "b-digest: exits 0" run_script
refute "b-digest: digest-only image is gone" has_id "$UNUSED_ID"

# Занятый образ с несколькими именами не трогается ни по одному имени:
# снятое НЕ последнее имя daemon отдаёт молча — это поломка #5089.
reset_state
add_image "$NAV2_ID" "$TWO_A"
add_image "$NAV2_ID" "$TWO_B"
add_image "$UNUSED_ID" "10.1.1.249:5000/krikz/rob_box:nav2-humble-dev-5555555"
add_image "$UNUSED_ID" "10.1.1.249:5000/krikz/rob_box:nav2-humble-dev-6666666"
add_container "c_nav2" "$NAV2_ID" "$TWO_B" "nav2"
export FAKE_COMPOSE_RC=1 FAKE_COMPOSE_IMAGES=""
check "b-inuse: exits 0" run_script
check "b-inuse: name the container was created from is kept" has_ref "$TWO_B"
check "b-inuse: other name of the in-use image is kept" has_ref "$TWO_A"
refute "b-inuse: in-use names not passed to rmi" grep -qxF -e "$TWO_A" -e "$TWO_B" "$WORK/rmi.log"
refute "b-inuse: unused neighbour is gone" has_id "$UNUSED_ID"

# Отказ daemon'а: предупреждение называет его причину, а не выдуманную.
reset_state
add_image "$UNUSED_ID" "$TWO_A"
add_image "$OLD_ID" "$OLD_REF"
export FAKE_COMPOSE_RC=1 FAKE_COMPOSE_IMAGES=""
# Отказ и по имени, и по ID: после неудачи с именем скрипт пробует сам ID.
export FAKE_RMI_FAIL="$TWO_A $UNUSED_ID" FAKE_RMI_FAIL_TEXT="layer is busy"
check "b-fail: exits 0 (best-effort)" run_script
check "b-fail: image that failed is still there" has_id "$UNUSED_ID"
check "b-fail: WARN names the image" grep -q "WARN: не удалил неиспользуемый образ $UNUSED_ID" "$WORK/out.txt"
check "b-fail: WARN carries the daemon reason" grep -q "layer is busy" "$WORK/out.txt"
refute "b-fail: WARN does not blame build cache" grep -q "build cache" "$WORK/out.txt"
refute "b-fail: the other unused image is still removed" has_id "$OLD_ID"
check "b-fail: summary counts the failure" grep -q "unused images: удалено 1, не удалено 1" "$WORK/out.txt"
unset FAKE_RMI_FAIL FAKE_RMI_FAIL_TEXT

# --- (ж) образы релиза, который агент обновления скачал заранее (#4375) ----
# chuangong в режиме stage тянет образы релиза по digest до активации:
# контейнеров на них нет. Список лежит в каталоге релиза; пока каталог на
# месте, уборка эти образы не трогает.
STAGED_REF="10.1.1.249:5000/krikz/rob_box@sha256:eeeeeeeeeeeeeeeeeeeeeeeeeeeeeeeeeeeeeeeeeeeeeeeeeeeeeeeeeeeeeeee"
STAGED_ID="sha256:ffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffff"
STAGED_DIR="$RELEASES/dev-d34f506-1429/vision"

reset_state
mkdir -p "$STAGED_DIR"
printf '%s\n' "$STAGED_REF" > "$STAGED_DIR/.chuangong-images"
add_image "$STAGED_ID" "$STAGED_REF"
add_image "$UNUSED_ID" "$TWO_A"
export FAKE_COMPOSE_RC=1 FAKE_COMPOSE_IMAGES=""
check "g: exits 0" run_script
check "g: image of a staged release is kept" has_id "$STAGED_ID"
refute "g: its name is not passed to rmi" rmi_logged "$STAGED_REF"
refute "g: its id is not passed to rmi" rmi_logged "$STAGED_ID"
refute "g: unused neighbour is gone" has_id "$UNUSED_ID"
check "g: log counts kept release images" grep -q "release images kept: 1" "$WORK/out.txt"

check "g-dry: dry-run exits 0" run_script --dry-run
refute "g-dry: dry-run does not list the staged image" grep -q "$STAGED_ID" "$WORK/out.txt"

# Релиз отменён (chuangong cancel): активирован не будет, образ — мусор.
: > "$STAGED_DIR/.chuangong-cancelled"
check "g-cancelled: exits 0" run_script
refute "g-cancelled: image of a cancelled release is gone" has_id "$STAGED_ID"
rm -f "$STAGED_DIR/.chuangong-cancelled"
add_image "$STAGED_ID" "$STAGED_REF"

# Каталог релиза убрали — его образ снова мусор.
rm -rf "$RELEASES"
check "g-gone: exits 0" run_script
refute "g-gone: image of a removed release is gone" has_id "$STAGED_ID"

# В списке не ссылка по digest: строка не считается, образ уходит как мусор.
reset_state
mkdir -p "$STAGED_DIR"
printf '%s\n' "$TWO_A" > "$STAGED_DIR/.chuangong-images"
add_image "$UNUSED_ID" "$TWO_A"
check "g-tag: exits 0" run_script
refute "g-tag: a tag in the list protects nothing" has_id "$UNUSED_ID"
rm -rf "$RELEASES"

# --- (в) --dry-run ничего не удаляет и не тегирует -------------------------
reset_state
add_image "$NAV2_ID" "$NAV2_REF"
add_image "$UNUSED_ID" "ghcr.io/krikz/rob_box/old-humble-dev-5555555"
add_container "c_nav2" "$NAV2_ID" "$NAV2_REF" "nav2"
export FAKE_COMPOSE_RC=0 FAKE_COMPOSE_IMAGES="$NAV2_REF"
before="$(cat "$WORK/images.tsv")"
check "c: dry-run exits 0" run_script --dry-run
check "c: state unchanged" test "$before" = "$(cat "$WORK/images.tsv")"
refute "c: dry-run did not rmi" test -s "$WORK/rmi.log"
refute "c: dry-run did not tag" test -s "$WORK/tag.log"
check "c: dry-run names the unused id" grep -q "$UNUSED_ID (имён: 1)" "$WORK/out.txt"

# Пропавший тег в dry-run: сообщить, не восстанавливать.
reset_state
add_image "$OLD_ID" "$OLD_REF"
add_container "c_nav2" "$OLD_ID" "$NAV2_REF" "nav2"
export FAKE_COMPOSE_RC=0 FAKE_COMPOSE_IMAGES="$NAV2_REF"
check "c-missing: dry-run exits 0" run_script --dry-run
refute "c-missing: dry-run did not restore tag" has_ref "$NAV2_REF"
refute "c-missing: dry-run did not tag" test -s "$WORK/tag.log"
check "c-missing: dry-run says it would restore" grep -q "DRY-RUN: восстановил бы тег" "$WORK/out.txt"

# --- (г) пропавший тег восстанавливается из ID контейнера ------------------
# Картина деплоя №8: тег *-dev-acd5a8d снят, тот же sha лежит под старым
# тегом, контейнер ссылается на ID и помнит Config.Image.
reset_state
add_image "$OLD_ID" "$OLD_REF"
add_container "c_nav2" "$OLD_ID" "$NAV2_REF" "nav2"
export FAKE_COMPOSE_RC=0 FAKE_COMPOSE_IMAGES="$NAV2_REF"
check "d: exits 0" run_script
check "d: missing tag restored" has_ref "$NAV2_REF"
# shellcheck disable=SC2016  # $1/$2 — поля awk, не переменные shell
check "d: restored tag points at container image id" \
    awk -F '\t' -v id="$OLD_ID" -v ref="$NAV2_REF" '$1 == id && $2 == ref { found=1 } END { exit !found }' "$WORK/images.tsv"
check "d: old tag kept" has_ref "$OLD_REF"
check "d: tag log records restore" tag_logged "$OLD_ID" "$NAV2_REF"
check "d: WARN names the service" grep -q "сервис=nav2" "$WORK/out.txt"
check "d: WARN names the ref" grep -q "$NAV2_REF" "$WORK/out.txt"
refute "d: script did not pull" grep -q "compose pull" "$WORK/out.txt"

# Восстановленный тег снова проходит image inspect (контракт compose up).
check "d: image inspect of restored ref passes" \
    env FAKE_STATE="$WORK" PATH="$WORK/bin:$PATH" docker image inspect "$NAV2_REF"

# Контейнер без compose-метки: WARN всё равно называет ref.
reset_state
add_image "$OLD_ID" "$OLD_REF"
add_container "c_plain" "$OLD_ID" "$NAV2_REF" ""
export FAKE_COMPOSE_RC=1 FAKE_COMPOSE_IMAGES=""
check "d-nolabel: exits 0" run_script
check "d-nolabel: tag restored" has_ref "$NAV2_REF"
check "d-nolabel: WARN falls back to ref" grep -q "сервис=unknown" "$WORK/out.txt"

# --- best-effort: docker ps упал — ничего не удаляем, exit 0 --------------
reset_state
add_image "$UNUSED_ID" "ghcr.io/krikz/rob_box/old-humble-dev-6666666"
add_image "$NAV2_ID" "$NAV2_REF"
export FAKE_PS_RC=1 FAKE_COMPOSE_RC=1 FAKE_COMPOSE_IMAGES=""
check "e: ps failure exits 0" run_script
check "e: ps failure removed nothing" test ! -s "$WORK/rmi.log"
check "e: ps failure keeps unused image" has_id "$UNUSED_ID"
check "e: ps failure warns" grep -q "уборка пропущена" "$WORK/out.txt"
export FAKE_PS_RC=0

# --- формат ID: короткий images -q не равен inspect .Image ------------------
# Живой docker 29.8.2: images -aq → 12 hex, images -aq --no-trunc и
# inspect .Image → sha256:+64 hex. Скрипт обязан звать --no-trunc: иначе
# grep -qxF не сходится, in-use уходит в rmi, демон без -f отказывает и
# скрипт пишет лживый WARN «не удалил». Фейк врёт теми же форматами.
reset_state
add_image "$NAV2_ID" "$NAV2_REF"
add_image "$NAV2_ID" "$OLD_REF"
add_image "$UNUSED_ID" "ghcr.io/krikz/rob_box/old-humble-dev-7777777"
add_container "c_nav2" "$NAV2_ID" "$NAV2_REF" "nav2"
export FAKE_COMPOSE_RC=1 FAKE_COMPOSE_IMAGES=""
short_seen="$(env FAKE_STATE="$WORK" PATH="$WORK/bin:$PATH" docker images -aq | head -1)"
full_seen="$(env FAKE_STATE="$WORK" PATH="$WORK/bin:$PATH" docker images -aq --no-trunc | head -1)"
inspected="$(env FAKE_STATE="$WORK" PATH="$WORK/bin:$PATH" docker inspect -f "{{.Image}}" c_nav2)"
check "fmt: images -q is 12 hex" test "$short_seen" = "$NAV2_SHORT"
check "fmt: images --no-trunc is sha256+64" test "$full_seen" = "$NAV2_ID"
check "fmt: inspect .Image is sha256+64" test "$inspected" = "$NAV2_ID"
refute "fmt: short id differs from inspect .Image" test "$short_seen" = "$inspected"
check "fmt: exits 0" run_script
refute "fmt: full in-use id not passed to rmi" rmi_logged "$NAV2_ID"
refute "fmt: short in-use id not passed to rmi" rmi_logged "$NAV2_SHORT"
refute "fmt: no failed-rmi WARN for in-use" grep -q "не удалил неиспользуемый образ" "$WORK/out.txt"
refute "fmt: unused image gone" has_id "$UNUSED_ID"
check "fmt: both tags of in-use image kept" has_ref "$OLD_REF"
# Один образ — одна попытка: имя неиспользуемого образа уходит в rmi один раз.
check "fmt: unused name removed once" \
    test "$(grep -cxF "ghcr.io/krikz/rob_box/old-humble-dev-7777777" "$WORK/rmi.log")" -eq 1

# --- workflow: три борта зовут скрипт, prune -af образов больше нет --------
CLEANUP_STEP="[Vision Pi + Sound Pi + Main Pi] Cleanup Docker Artifacts (parallel)"
if python3 - "$WORKFLOW" "$CLEANUP_STEP" << 'PY'
import re, sys
text = open(sys.argv[1], encoding="utf-8").read()
step = sys.argv[2]
parts = re.split(r"(?m)^      - name: ", text)[1:]
body = ""
for part in parts:
    name = part.splitlines()[0].strip().strip('"')
    if name == step:
        body = part
        break
errors = []
if not body:
    errors.append(f"шаг не найден: {step}")
else:
    code = [ln for ln in body.splitlines() if not ln.strip().startswith("#")]
    code_text = "\n".join(code)
    if "docker image prune" in code_text:
        errors.append("шаг всё ещё вызывает docker image prune")
    if code_text.count("docker_prune_safe.sh") < 3:
        errors.append(
            "docker_prune_safe.sh должен вызываться на трёх бортах, найдено %d"
            % code_text.count("docker_prune_safe.sh")
        )
    if code_text.count("docker builder prune -af") < 3:
        errors.append("docker builder prune -af должен остаться на трёх бортах")
    for host in ("env.vision_pi_ip", "env.sound_pi_ip", "env.main_pi_ip"):
        if host not in body:
            errors.append("очистка не ходит на %s" % host)
    if "Warning: Docker cleanup failed" not in body:
        errors.append("провал уборки больше не маскируется warning-ом")
if errors:
    print("\n".join(errors))
    sys.exit(1)
PY
then ok "workflow: safe prune on 3 Pi, image prune -af gone, builder prune kept"
else ko "workflow wiring"
fi

# bash -n самого скрипта (синтаксис, без демона).
check "script: bash -n" bash -n "$SCRIPT"

echo "----"
echo "passed=$pass failed=$failures"
[ "$failures" -eq 0 ]
