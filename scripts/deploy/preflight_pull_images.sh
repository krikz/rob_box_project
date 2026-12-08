#!/usr/bin/env bash
# ============================================================================
# preflight_pull_images.sh — «сначала образы, потом остановка» (issue #2930).
#
# Запускается на Pi из каталога compose-проекта (docker/main, docker/vision или docker/sound)
# шагом «[… Pi] Pull Docker Images» в ".github/workflows/L-Deploy and Verify.yml",
# ДО шага «Stop Containers». Если скрипт вернул не 0 — шаг падает, Stop/Start
# не выполняются, работающий стек остаётся как был.
#
# 24.09 деплой сначала сделал `compose down`, потом `compose pull
# --ignore-pull-failures` (ошибки манифестов проглочены), потом
# `up --pull never` упал на «No such image» — стек Main Pi лежал часами.
#
# Что делает:
#   1. `docker compose config --quiet` — compose-файл валиден.
#   2. Если REGISTRY_SOURCE != skip: `docker compose pull --policy always`
#      БЕЗ --ignore-pull-failures — любой не скачанный образ валит шаг.
#      (--policy always обязателен: pull_policy: if_not_present у vision,
#      иначе голый pull молча оставляет старый :dev — issue #2609.)
#      Упавший pull повторяется (issue #5280): --policy always спрашивает реестр
#      и про образы, которые уже лежат локально, в том числе сторонние с Docker Hub.
#      08.12 один такой запрос (метка eclipse/zenoh) не дождался ответа за 15 с и
#      уронил выкатку на Main Pi, когда Vision и Sound уже были пересозданы; через
#      14 минут тот же запрос прошёл за 1,8 с. Повтор не прячет отказ: если не
#      прошла ни одна попытка, шаг падает как раньше.
#   3. Каждый образ из `docker compose config --images` (активные профили)
#      должен лежать локально — ровно то, что потом потребует
#      `docker compose up --pull never`. Для REGISTRY_SOURCE=skip это
#      единственная проверка.
#
# Окружение: IMAGE_TAG, SERVICE_IMAGE_PREFIX и *_TAG уже экспортированы
# вызывающим (как в шаге Start Containers). REGISTRY_SOURCE: github|local|skip.
# PREFLIGHT_PULL_ATTEMPTS — сколько раз звать pull (по умолчанию 3, целое ≥ 1);
# PREFLIGHT_PULL_PAUSE_S — пауза между попытками, с (по умолчанию 20, целое ≥ 0).
# Код возврата: 0 — все образы на месте; 1 — нельзя останавливать стек.
# ============================================================================

set -uo pipefail

registry_source="${REGISTRY_SOURCE:-}"
pull_attempts="${PREFLIGHT_PULL_ATTEMPTS:-3}"
pull_pause_s="${PREFLIGHT_PULL_PAUSE_S:-20}"

fail() {
    echo "::error title=Deploy preflight (#2930)::$1 — контейнеры НЕ останавливаются, работающий стек сохранён"
    exit 1
}

# Числа проверяются до первого обращения к docker: мусор в переменной не должен
# ни пропустить pull, ни зациклить его.
case "$pull_attempts" in
    '' | *[!0-9]* | 0) fail "PREFLIGHT_PULL_ATTEMPTS='$pull_attempts' — нужно целое ≥ 1" ;;
esac
case "$pull_pause_s" in
    '' | *[!0-9]*) fail "PREFLIGHT_PULL_PAUSE_S='$pull_pause_s' — нужно целое ≥ 0" ;;
esac

echo "🔎 preflight #2930: compose config"
docker compose config --quiet || fail "docker compose config невалиден"

if [ "$registry_source" != "skip" ]; then
    attempt=1
    while :; do
        echo "📦 preflight #2930: docker compose pull --policy always (попытка $attempt из $pull_attempts)"
        if docker compose pull --policy always; then
            break
        fi
        if [ "$attempt" -ge "$pull_attempts" ]; then
            # Слова «docker compose pull» в сообщении нет намеренно: сторож #2609
            # (test_deploy_pull_ignores_compose_pull_policy) требует --policy always
            # в каждой строке с этой командой и сообщение принял бы за вызов.
            fail "pull не скачал все образы (попыток: $pull_attempts)"
        fi
        echo "::warning title=Deploy preflight (#5280)::docker compose pull упал (попытка $attempt из $pull_attempts) — повтор через ${pull_pause_s} с"
        sleep "$pull_pause_s"
        attempt=$((attempt + 1))
    done
else
    echo "⏭️  registry_source=skip — pull пропущен, проверяем только локальные образы"
fi

images="$(docker compose config --images)" || fail "docker compose config --images упал"
missing=()
while IFS= read -r image; do
    [ -n "$image" ] || continue
    if docker image inspect "$image" >/dev/null 2>&1; then
        echo "   ✅ $image"
    else
        echo "   ❌ $image"
        missing+=("$image")
    fi
done < <(printf '%s\n' "$images" | sort -u)

if [ "${#missing[@]}" -gt 0 ]; then
    fail "нет локально ${#missing[@]} образ(ов): ${missing[*]}"
fi

echo "✅ preflight #2930: все образы на месте — можно останавливать и пересоздавать"
