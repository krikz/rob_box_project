#!/usr/bin/env bash
# Проба хода диалога на одной машине без сети (#6302): поднимает docker/sound/compose.turn-trial.yaml, гонит план
# реплик, останавливает контейнеры так же, как это делает деплой, и сверяет следы.
#
#   docker/sound/scripts/turn_trial/run.sh [--voice-only] [--keep]
#
#   --voice-only  только голос: без супервизора ТАРС, арбитра и бота Telegram (план plan.voice.json)
#   --keep        не снимать контейнеры после пробы (посмотреть руками; снять: docker compose -p turn-trial down -v)
#
# Переменные — в шапке compose.turn-trial.yaml: TURN_TRIAL_VOICE_IMAGE, TURN_TRIAL_ROUTER_IMAGE, TURN_TRIAL_MODELS,
# TURN_TRIAL_OUT; для полной пробы ещё TURN_TRIAL_SUPERVISOR_IMAGE и TURN_TRIAL_TELEGRAM_IMAGE.
# PYTHON — чем запускать сверку на этой машине (по умолчанию python3; нужна только стандартная библиотека).
#
# Код выхода — код сверки (check.py): 0 — проба прошла, 1 — отказ с перечнем, 2 — диалог не поднялся.
# Порядок и разбор отказов — docs/runbooks/sound-turn-trial.md.
set -euo pipefail
export MSYS_NO_PATHCONV=1  # Git Bash на Windows иначе переписывает пути контейнера (/trial/…) в пути Windows

# Каталог словами этой машины: в Git Bash это D:/…, а не /d/… - иначе docker и python Windows пути не найдут.
native_dir() {
    (cd "$1" && { pwd -W 2>/dev/null || pwd; })
}

HERE="$(native_dir "$(dirname "${BASH_SOURCE[0]}")")"
SOUND="$(native_dir "$HERE/../..")"
PYTHON="${PYTHON:-python3}"
#: Соседние контейнеры: их останавливаем сами и раньше подставных облаков.
SIDES=(turn-trial-supervisor turn-trial-arbiter turn-trial-telegram)
#: Сколько ждать конца плана: запуск голоса, план и запас (секунды).
PLAN_WAIT_S=900

plan="plan.json"
profiles=(--profile tars --profile telegram)
keep=0
for argument in "$@"; do
    case "$argument" in
        --voice-only) plan="plan.voice.json"; profiles=() ;;
        --keep) keep=1 ;;
        *) sed -n '2,15p' "${BASH_SOURCE[0]}"; exit 2 ;;
    esac
done

: "${TURN_TRIAL_VOICE_IMAGE:?задай TURN_TRIAL_VOICE_IMAGE - образ voice-assistant}"
: "${TURN_TRIAL_ROUTER_IMAGE:?задай TURN_TRIAL_ROUTER_IMAGE - образ zenoh-router}"
: "${TURN_TRIAL_MODELS:?задай TURN_TRIAL_MODELS - каталог моделей Silero и Vosk}"
: "${TURN_TRIAL_OUT:?задай TURN_TRIAL_OUT - каталог следов пробы}"
if [ "${#profiles[@]}" -gt 0 ]; then
    : "${TURN_TRIAL_SUPERVISOR_IMAGE:?задай TURN_TRIAL_SUPERVISOR_IMAGE - образ supervisor (или --voice-only)}"
    : "${TURN_TRIAL_TELEGRAM_IMAGE:?задай TURN_TRIAL_TELEGRAM_IMAGE - образ telegram-bot (или --voice-only)}"
fi
mkdir -p "$TURN_TRIAL_OUT"
# Отметки прошлого прогона убираем до старта: соседние контейнеры ждут отметку ready и по старой стартовали бы
# раньше подставных облаков.
rm -rf "$TURN_TRIAL_OUT/marks"

# ${profiles[@]+…}: пустой массив под set -u в bash до 4.4 - ошибка.
compose=(docker compose -f "$SOUND/compose.turn-trial.yaml" ${profiles[@]+"${profiles[@]}"})

cleanup() {
    if [ "$keep" -eq 0 ]; then
        "${compose[@]}" down -v --timeout 20 >/dev/null 2>&1 || true
    fi
}
trap cleanup EXIT

echo "== проба хода: старт контейнеров (план $plan)"
"${compose[@]}" up -d

echo "== проба хода: подставные облака, штатный вход голоса, план реплик (около семи минут)"
"${compose[@]}" exec -T turn-voice python3 /trial/orchestrate.py "/trial/$plan" &
orchestrate_pid=$!

waited=0
until [ -f "$TURN_TRIAL_OUT/marks/plan_done" ]; do
    if ! kill -0 "$orchestrate_pid" 2>/dev/null; then
        echo "== проба хода: orchestrate.py вышел до конца плана" >&2
        break
    fi
    if [ "$waited" -ge "$PLAN_WAIT_S" ]; then
        echo "== проба хода: план не кончился за ${PLAN_WAIT_S} с" >&2
        break
    fi
    sleep 2
    waited=$((waited + 2))
done

# Соседние контейнеры останавливаем, как деплой: docker stop шлёт stop_signal (SIGINT), docker-init — всей группе.
echo "== проба хода: остановка соседних контейнеров"
sides_json="{"
separator=""
for name in "${SIDES[@]}"; do
    if [ -z "$(docker ps -q --filter "name=^${name}$")" ]; then
        continue
    fi
    started=$(date +%s)
    docker stop -t 30 "$name" >/dev/null
    seconds=$(($(date +%s) - started))
    exit_code=$(docker inspect -f '{{.State.ExitCode}}' "$name")
    oom=$(docker inspect -f '{{.State.OOMKilled}}' "$name")
    docker logs "$name" >"$TURN_TRIAL_OUT/$name.log" 2>&1
    sides_json+="${separator}\"${name}\": {\"exit_code\": ${exit_code}, \"oom\": ${oom}, \"stop_s\": ${seconds}}"
    separator=", "
    echo "   $name: код ${exit_code}, ${seconds} с"
done
sides_json+="}"

mkdir -p "$TURN_TRIAL_OUT/marks"
touch "$TURN_TRIAL_OUT/marks/sides_stopped"
wait "$orchestrate_pid" || true
# sides.json пишем после orchestrate.py: он в начале стирает прошлые следы, в конце их уже не трогает.
printf '%s\n' "$sides_json" >"$TURN_TRIAL_OUT/sides.json"

echo "== проба хода: сверка"
status=0
"$PYTHON" "$HERE/check.py" "$TURN_TRIAL_OUT" || status=$?
exit "$status"
