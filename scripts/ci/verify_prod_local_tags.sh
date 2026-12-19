#!/usr/bin/env bash
# ============================================================================
# verify_prod_local_tags.sh — fail-closed проверка пинов .image-versions.<tag>
# по локальному registry ДО первого SSH на Pi (issue #5110, продолжение #4653).
#
# Зачем: деплой с registry_source=local берёт образы из локального registry по
# пинам `docker/{main,vision,sound}/.image-versions.<IMAGE_TAG>`. Если пина нет
# в registry (или пин — плавающий `latest`/`dev`), робот либо падает на
# `compose pull` уже после остановки контейнеров, либо молча остаётся на старом
# образе (тихая деградация, ADR-0018). Замер 23.11.2026: prod-пины
# `.image-versions.latest` = `latest-b2e7144`, но `teleop-humble-latest-b2e7144`
# и `quest-humble-latest-b2e7144` в registry НЕТ — только плавающие
# `teleop-humble-latest` / `quest-humble-latest`. Такой деплой обязан падать
# здесь, на runner'е, до SSH.
#
# Использование:
#   verify_prod_local_tags.sh [TAG]        # TAG по умолчанию — $IMAGE_TAG
#
# Окружение:
#   ROBBOX_REGISTRY_HOST — хост:порт локального registry (192.168.2.122:5000)
#   REGISTRY_REPO        — репозиторий в registry (krikz/rob_box)
#   VERIFY_IMAGE_SCRIPT  — путь к scripts/ci/verify-image-in-registry.sh
#                          (по умолчанию — рядом с этим скриптом)
#
# Правило «переменная пина → имя образа»: `<var>` без суффикса `_TAG`, в нижнем
# регистре, подчёркивания → дефисы, плюс `-<ROS_DISTRO>-`. То есть
# TELEOP_TAG → teleop-humble-<пин>. Правило совпадает с compose-файлами
# (`image: …:teleop-${ROS_DISTRO:-humble}-${TELEOP_TAG:-…}`); паритет держит
# test_verify_prod_local_tags.py::test_image_name_rule_matches_compose.
#
# Образ `supercollider` не входит в проверку: у него нет пина *_TAG, compose
# берёт `${IMAGE_TAG}` напрямую (`supercollider-dev`). Это отдельная известная
# дыра пинов, а не часть .image-versions.
#
# Свой образ с постоянным тегом (ADR-0179: роутер zenoh,
# `image: ${SERVICE_IMAGE_PREFIX:-…}:zenoh-router-1.10.2-pr2835`) проверяется тоже.
# Пина у него нет: тег стоит в compose целиком и берётся оттуда. Без такого образа
# в registry плата получила бы новый compose, pull бы упал, а после перезагрузки
# `compose up --pull never` не нашёл бы образ роутера: роль без связи.
# Паритет с release.py держит test_verify_prod_local_tags.py.
#
# Коды возврата:
#   0 — все пины разрешаются, плавающих нет;
#   1 — есть отсутствующий/плавающий пин или registry недоступен (деплой
#       останавливается, на Pi ничего не тронуто);
#   2 — неверный вызов / нет файлов пинов для запрошенного тега.
# ============================================================================

set -uo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
REGISTRY="${ROBBOX_REGISTRY_HOST:-192.168.2.122:5000}"
REPO="${REGISTRY_REPO:-krikz/rob_box}"
VERIFY_IMAGE="${VERIFY_IMAGE_SCRIPT:-$ROOT/scripts/ci/verify-image-in-registry.sh}"

TAG="${1:-${IMAGE_TAG:-}}"
if [ -z "$TAG" ]; then
    echo "usage: $(basename "$0") [TAG]  (TAG по умолчанию — \$IMAGE_TAG)" >&2
    exit 2
fi

if [ ! -x "$VERIFY_IMAGE" ] && [ ! -f "$VERIFY_IMAGE" ]; then
    echo "::error title=Deploy preflight (#5110)::не найден $VERIFY_IMAGE — проверить пины нечем, деплой остановлен"
    exit 1
fi

# static_compose_tags — теги своих образов, которые compose ролей называет целиком,
# без переменных в теге. По строке, без повторов.
static_compose_tags() {
    local compose
    for compose in "$ROOT"/docker/*/docker-compose.yaml; do
        # shellcheck disable=SC2016  # ${SERVICE_IMAGE_PREFIX…} здесь — текст из compose, а не переменная оболочки
        sed -n 's/^[[:space:]]*image:[[:space:]]*\${SERVICE_IMAGE_PREFIX:-[^}]*}:\([a-z0-9][a-z0-9._-]*\)[[:space:]]*\(#.*\)\{0,1\}$/\1/p' "$compose"
    done | sort -u
}

echo "🔎 preflight #5110: пины .image-versions.${TAG} против http://${REGISTRY}/v2/${REPO}"

# Registry должен отвечать: недоступный registry — это не «пин есть», а честный FAIL.
probe_code="$(curl -s -o /dev/null -w '%{http_code}' --max-time 15 "http://${REGISTRY}/v2/" || echo 000)"
case "$probe_code" in
    200|401) ;;
    *)
        echo "::error title=Deploy preflight (#5110)::registry http://${REGISTRY} недоступен (HTTP ${probe_code}) — проверить пины невозможно, деплой остановлен ДО SSH"
        exit 1
        ;;
esac

shopt -s nullglob
pin_files=("$ROOT"/docker/*/.image-versions."$TAG")
if [ "${#pin_files[@]}" -eq 0 ]; then
    echo "::error title=Deploy preflight (#5110)::не найдено docker/*/.image-versions.${TAG} в ${ROOT} — нечего проверять, деплой остановлен"
    exit 2
fi

floating=()
missing=()
checked=()
declare -A seen=()

for pin_file in "${pin_files[@]}"; do
    component="$(basename "$(dirname "$pin_file")")"
    ros_distro="lyrical"
    while IFS= read -r line || [ -n "$line" ]; do
        line="${line#"${line%%[![:space:]]*}"}"   # lstrip
        line="${line%"${line##*[![:space:]]}"}"   # rstrip
        case "$line" in
            ''|\#*) continue ;;
        esac
        key="${line%%=*}"
        value="${line#*=}"
        if [ "$key" = "ROS_DISTRO" ] && [ -n "$value" ]; then
            ros_distro="$value"
            continue
        fi
        case "$key" in
            *_TAG) ;;
            *) continue ;;
        esac
        if [ -z "$value" ]; then
            floating+=("${component}/.image-versions.${TAG}: ${key} пуст")
            continue
        fi
        case "$value" in
            latest|dev|test|local)
                floating+=("${component}/.image-versions.${TAG}: ${key}=${value} — плавающий тег, не пин")
                continue
                ;;
        esac
        name="${key%_TAG}"
        name="${name,,}"
        name="${name//_/-}"
        image="${name}-${ros_distro}-${value}"
        [ -n "${seen[$image]:-}" ] && continue
        seen[$image]=1
        if bash "$VERIFY_IMAGE" "$REGISTRY" "$image" "$REPO" >/dev/null 2>&1; then
            echo "   ✅ $image"
            checked+=("$image")
        else
            echo "   ❌ $image"
            missing+=("$image (${component}/${key}=${value})")
        fi
    done < "$pin_file"
done

static_checked=()
static_missing=()
while IFS= read -r static_tag; do
    [ -n "$static_tag" ] || continue
    if bash "$VERIFY_IMAGE" "$REGISTRY" "$static_tag" "$REPO" >/dev/null 2>&1; then
        echo "   ✅ $static_tag (постоянный тег из compose)"
        static_checked+=("$static_tag")
    else
        echo "   ❌ $static_tag (постоянный тег из compose)"
        static_missing+=("$static_tag")
    fi
done < <(static_compose_tags)

if [ "${#floating[@]}" -gt 0 ]; then
    for item in "${floating[@]}"; do
        echo "::error title=Deploy preflight (#5110)::плавающий пин — ${item}. Пин обязан быть SHA-тегом сборки (например latest-b2e7144), иначе деплой молча выкачает чужой/старый образ"
    done
fi

if [ "${#missing[@]}" -gt 0 ]; then
    for item in "${missing[@]}"; do
        echo "::error title=Deploy preflight (#5110)::образа нет в registry ${REGISTRY} — ${item}. Деплой остановлен ДО SSH: контейнеры на Pi не тронуты"
    done
fi

if [ "${#static_missing[@]}" -gt 0 ]; then
    for item in "${static_missing[@]}"; do
        echo "::error title=Deploy preflight (ADR-0179)::образа с постоянным тегом нет в registry ${REGISTRY} — ${item}. Compose роли называет этот тег целиком, пина у него нет. Образ роутера zenoh собирает workflow «L: Build Zenoh Router». Деплой остановлен ДО SSH: контейнеры на Pi не тронуты"
    done
fi

if [ "${#floating[@]}" -gt 0 ] || [ "${#missing[@]}" -gt 0 ] || [ "${#static_missing[@]}" -gt 0 ]; then
    echo "❌ preflight #5110: FAIL — плавающих пинов ${#floating[@]}, отсутствующих в registry ${#missing[@]} (проверено ${#checked[@]} образов), образов с постоянным тегом нет: ${#static_missing[@]}"
    exit 1
fi

if [ "${#static_checked[@]}" -gt 0 ]; then
    echo "✅ preflight ADR-0179: образы с постоянным тегом есть в registry ${REGISTRY} — ${static_checked[*]}"
fi
echo "✅ preflight #5110: все ${#checked[@]} пинов .image-versions.${TAG} есть в registry ${REGISTRY} — можно деплоить"
exit 0
