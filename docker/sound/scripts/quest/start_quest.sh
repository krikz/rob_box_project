#!/bin/bash
# Startup script для rob_box_quest (Sound Pi с ADR-0159 PR-7; ADR-0027, Phase 1.6)
#
# Ответственности:
#   1. Генерим self-signed TLS-сертификат, если отсутствует (DNS=quest.rob_box.local,
#      IP=${QUEST_IP}, по умолчанию 10.1.1.12 — оба в SAN через subjectAltName).
#   2. Ждём Zenoh router (нужен для ROS2-стыка WSS-сервера).
#   3. Запускаем `caddy run` и `ros2 run rob_box_quest quest_node` оба в фоне.
#   4. PID 1 = этот shell; корректный shutdown на SIGTERM/SIGINT через trap
#      (вместо supervisord — вопрос Q2 карточки).
#   5. Следим за обоими процессами. Умер любой — контейнер выходит с кодом 1,
#      и compose поднимает его заново (`restart: unless-stopped`). Консоль без
#      входа https бесполезна так же, как вход без узла: 12.12.2026 на katana
#      Caddy упал, а контейнер ещё час числился бы работающим (#5408).
#
# PIN-генерация (ADR-0027 §4.5) живёт в rob_box_quest.quest_node (Python) —
# здесь только инфраструктурный слой, в логи контейнера будет уезжать строка
# PIN при рестарте.
#
# Источники истины:
#   - docs/adr/0027-meta-quest-ar-control.md §4.1, §4.5
#   - docker/sound/scripts/supervisor/start_supervisor.sh (паттерн Zenoh-wait)
#   - docker/sound/scripts/voice_assistant/start_voice_assistant.sh (env)

set -eo pipefail

echo "=========================================="
echo "  rob_box_quest Starting (Phase 1.6, ADR-0027)"
echo "=========================================="

# Source ROS2 (humble по умолчанию; переопределяется через ENV сборки)
# shellcheck disable=SC1091
source /opt/ros/${ROS_DISTRO:-lyrical}/setup.bash

# Если rob_box_quest когда-то войдёт в общий workspace (вместо pip-пакета),
# подхватим его. Сейчас rob_box_quest — отдельный Python-пакет, ставится
# через pip; поэтому /ws/install/setup.bash может отсутствовать.
if [ -f /ws/install/setup.bash ]; then
    # shellcheck disable=SC1091
    source /ws/install/setup.bash
fi

# ----------------------------------------------------------
# 1. Self-signed certificate generation
# ----------------------------------------------------------
CERT_DIR="${CERT_DIR:-/certs}"
CERT_FILE="${CERT_DIR}/selfsigned.crt"
KEY_FILE="${CERT_DIR}/selfsigned.key"
QUEST_HOST="${QUEST_HOST:-quest.rob_box.local}"
QUEST_IP="${QUEST_IP:-10.1.1.12}"
CERT_DAYS="${CERT_DAYS:-365}"

mkdir -p "${CERT_DIR}"

if [ ! -f "${CERT_FILE}" ] || [ ! -f "${KEY_FILE}" ]; then
    echo "Генерируем self-signed TLS-сертификат: ${QUEST_HOST} (${QUEST_IP}), ${CERT_DAYS} дней"
    openssl req -x509 -newkey rsa:2048 -days "${CERT_DAYS}" -nodes \
        -subj "/CN=${QUEST_HOST}" \
        -addext "subjectAltName=DNS:${QUEST_HOST},IP:${QUEST_IP}" \
        -keyout "${KEY_FILE}" \
        -out    "${CERT_FILE}" \
        2>/dev/null
    chmod 600 "${KEY_FILE}"
    chmod 644 "${CERT_FILE}"
    echo "✓ Сертификат создан: ${CERT_FILE}"
    echo "  Импортируйте его в Meta Quest: Settings → Privacy → Security → Trusted Sources."
else
    echo "✓ Сертификат уже существует: ${CERT_FILE}"
fi

# ----------------------------------------------------------
# 2. Zenoh router wait
# ----------------------------------------------------------
# REST роутера: на плате — порт 8000; у роутера площадки он другой
# (compose.site.yaml задаёт ZENOH_ROUTER_REST_URL).
echo "Ожидание Zenoh router..."
ZENOH_RETRIES=${ZENOH_ROUTER_CHECK_ATTEMPTS:-10}
ZENOH_RETRY=0
ZENOH_ROUTER_REST_URL="${ZENOH_ROUTER_REST_URL:-http://localhost:8000/@/local/router}"

while [ $ZENOH_RETRY -lt $ZENOH_RETRIES ]; do
    if wget -qO- "${ZENOH_ROUTER_REST_URL}" > /dev/null 2>&1; then
        echo "✓ Zenoh router доступен"
        break
    fi
    echo "Попытка $((ZENOH_RETRY + 1))/${ZENOH_RETRIES}..."
    sleep 2
    ZENOH_RETRY=$((ZENOH_RETRY + 1))
done

if [ $ZENOH_RETRY -eq $ZENOH_RETRIES ]; then
    echo "⚠ Zenoh router недоступен после ${ZENOH_RETRIES} попыток"
    echo "  quest_node запустится; Zenoh-сессия переподключится автоматически,"
    echo "  когда Zenoh поднимется (Phase 1.4 стрим-провайдер)."
fi

# ----------------------------------------------------------
# 3. Caddy в фоне
# ----------------------------------------------------------
echo ""
echo "Запуск Caddy (HTTPS-frontend, :8443)..."
CADDY_LOG="${CADDY_LOG:-/var/log/caddy-quest.log}"
: > "${CADDY_LOG}"
caddy run --config /etc/caddy/Caddyfile >"${CADDY_LOG}" 2>&1 &
CADDY_PID=$!
echo "✓ Caddy запущен (pid=${CADDY_PID}, logs: ${CADDY_LOG})"

# Cleanup hook — вызывается на TERM/INT от compose `docker stop` (код 0) и
# когда один из двух процессов умер сам (код 1).
cleanup() {
    local exit_code="${1:-0}"
    echo ""
    echo "Останавливаем процессы..."
    if kill -0 "${QUEST_PID:-0}" 2>/dev/null; then
        kill -TERM "${QUEST_PID}" 2>/dev/null || true
    fi
    if kill -0 "${CADDY_PID:-0}" 2>/dev/null; then
        kill -TERM "${CADDY_PID}" 2>/dev/null || true
    fi
    # Дадим процессам 5 сек на graceful shutdown, потом принудительно
    sleep "${QUEST_STOP_GRACE_S:-5}"
    kill -KILL "${QUEST_PID:-0}" 2>/dev/null || true
    kill -KILL "${CADDY_PID:-0}" 2>/dev/null || true
    wait 2>/dev/null || true
    echo "✓ rob_box_quest остановлен (код ${exit_code})"
    exit "${exit_code}"
}
trap 'cleanup 0' TERM INT

# ----------------------------------------------------------
# 4. quest_node в фоне (ждите как foreground-процесс PID 1)
# ----------------------------------------------------------
echo ""
echo "=========================================="
echo "  Запуск ros2 run rob_box_quest quest_node"
echo "=========================================="

# WS_HOST — на каком адресе узел слушает WebSocket. Шлем ходит не сюда, а в Caddy (:443, :8443), и уже тот
# проксирует на 127.0.0.1:WS_PORT. На роботе умолчание прежнее — все адреса: порт виден только во внутренней
# сети робота. На площадке контейнер работает в сети хоста, и стек задаёт 127.0.0.1 (compose.site.yaml):
# иначе вход без TLS был бы открыт всей сети площадки в обход Caddy (#5408).
#
# QUEST_ARBITER_STATE_MAX_AGE_S — срок свежести снимка арбитра (/avatar/state), секунды. 0 (умолчание, робот) —
# срока нет: арбитр на той же плате. Стек площадки задаёт срок: там арбитр слышен только через линк до робота,
# и без свежего снимка узел руль не выдаёт и не держит (#5621).
#
# QUEST_WIFI_IFACE — чей уровень сигнала Wi-Fi узел кладёт в robot_status. Пусто (умолчание, робот) — первый
# интерфейс платы, параметр узлу не передаётся. Стек площадки задаёт none: там это был бы сигнал машины площадки,
# а не робота, и по нему же поднималась бы тревога «слабый Wi-Fi» (#5768).
WIFI_ARGS=()
if [ -n "${QUEST_WIFI_IFACE:-}" ]; then
    WIFI_ARGS=(-p "wifi_iface:=${QUEST_WIFI_IFACE}")
fi
ros2 run rob_box_quest quest_node \
    --ros-args \
    -p quest_host:="${QUEST_HOST}" \
    -p cert_file:="${CERT_FILE}" \
    -p ws_host:="${WS_HOST:-0.0.0.0}" \
    -p ws_port:="${WS_PORT:-8766}" \
    -p arbiter_state_max_age_s:="${QUEST_ARBITER_STATE_MAX_AGE_S:-0}" \
    ${WIFI_ARGS[@]+"${WIFI_ARGS[@]}"} \
    &
QUEST_PID=$!

# Если quest_node умер сразу (например, пакет не установлен) — не держим
# контейнер с мёртвым PID 1, а уходим в cleanup.
if ! kill -0 "${QUEST_PID}" 2>/dev/null; then
    echo "✗ quest_node завершился сразу, см. логи ROS2"
    cleanup 1
fi

# Ждём, пока завершится ЛЮБОЙ из двух процессов. `wait -n` без аргументов —
# первое завершившееся фоновое задание; других фоновых заданий у скрипта нет.
# `|| FIRST_EXIT=$?`: под `set -e` ненулевой код задания иначе оборвал бы
# скрипт до cleanup, и второй процесс остался бы сиротой.
FIRST_EXIT=0
wait -n || FIRST_EXIT=$?

if kill -0 "${QUEST_PID}" 2>/dev/null; then
    # Жив узел — значит, умер Caddy. Причину печатаем в журнал контейнера:
    # файл журнала Caddy при следующем старте обнуляется.
    echo "✗ Caddy завершился с кодом ${FIRST_EXIT}: вход https пропал. Журнал Caddy, строки сбоя и хвост:"
    grep -m 12 -E 'fatal error|panic|SIGSEGV|unexpected fault|"level":"(error|fatal)"' "${CADDY_LOG}" || true
    tail -n 5 "${CADDY_LOG}" || true
else
    echo "✗ quest_node завершился с кодом ${FIRST_EXIT}"
fi
cleanup 1
