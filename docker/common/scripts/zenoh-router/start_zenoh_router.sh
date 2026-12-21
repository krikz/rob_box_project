#!/bin/sh
# Общий старт Zenoh-роутера всех Pi робота (ADR-0159 В4, PR-2a).
#
# Образ eclipse/zenoh — Alpine/busybox: только POSIX sh и busybox sed,
# bash нет. Compose запускает скрипт как `/bin/sh /scripts/start_zenoh_router.sh`.
#
# Шаблон docker/common/config/zenoh_router_config.json5 один на все узлы.
# Узловые различия приходят из env (дефолты — в docker-compose.yaml узла):
#   ZENOH_LISTEN_IP          — IP eth0 этого Pi: listen tcp/<IP>:7447
#   ZENOH_CONNECT_ENDPOINTS  — куда подключается роутер, через запятую
#                              (main: облако; vision: Main Pi по eth0)
#   ZENOH_LISTEN_WAIT_S      — сколько секунд ждать, пока ZENOH_LISTEN_IP появится
#                              на интерфейсе; 0 или не задано — не ждать
# Пустое или кривое значение — падение с понятной ошибкой, а не тихий
# неверный адрес.
#
# ZENOH_ROUTER_TEMPLATE / ZENOH_ROUTER_CONFIG_OUT переопределяются только
# для проверки рендера вне контейнера; ZENOH_RENDER_ONLY=1 печатает путь к
# готовому конфигу и выходит, не запуская zenohd.
set -eu

TEMPLATE="${ZENOH_ROUTER_TEMPLATE:-/common_config/zenoh_router_config.json5}"
CONFIG_FILE="${ZENOH_ROUTER_CONFIG_OUT:-/tmp/zenoh_router_config.json5}"

fail() {
    echo "❌ ОШИБКА: $*" >&2
    exit 1
}

echo "=========================================="
echo "  Zenoh Router"
echo "=========================================="

# ROBOT_ID роутеру не нужен (namespace ставит ros_with_namespace.sh в
# session config нод, НЕ в router config). Main Pi передаёт ROBOT_ID в env
# роутера и сегодня не стартует без него — это защита от пустого .env на
# узле-шлюзе в облако; Vision Pi ROBOT_ID роутеру не передаёт. Поэтому
# проверяем только переданную (пусть пустую) переменную.
if [ -n "${ROBOT_ID+set}" ]; then
    [ -n "$ROBOT_ID" ] || fail "ROBOT_ID не задан! Установите переменную ROBOT_ID в .env файле"
    echo "🤖 Robot ID: $ROBOT_ID (namespace robots/$ROBOT_ID — только в session config нод)"
fi

LISTEN_IP="${ZENOH_LISTEN_IP:-}"
case "$LISTEN_IP" in
    "" | *[!0-9.]*)
        fail "ZENOH_LISTEN_IP='$LISTEN_IP' — нужен IPv4 eth0 этого Pi (дефолт задаёт docker-compose.yaml узла)"
        ;;
esac

LISTEN_WAIT_S="${ZENOH_LISTEN_WAIT_S:-0}"
case "$LISTEN_WAIT_S" in
    "" | *[!0-9]*)
        fail "ZENOH_LISTEN_WAIT_S='$LISTEN_WAIT_S' — нужно целое число секунд (0 — не ждать адрес)"
        ;;
esac

ENDPOINTS="${ZENOH_CONNECT_ENDPOINTS:-}"
case "$ENDPOINTS" in
    "" | ,* | *, | *,,*)
        fail "ZENOH_CONNECT_ENDPOINTS='$ENDPOINTS' — нужен список endpoint'ов через запятую, без пустых"
        ;;
    *[\"\\\|\&\ ]*)
        fail "ZENOH_CONNECT_ENDPOINTS='$ENDPOINTS' — недопустимые символы (кавычка, \\, |, &, пробел)"
        ;;
esac

[ -f "$TEMPLATE" ] || fail "шаблон $TEMPLATE не найден (маунт ../common/config:/common_config:ro?)"

# "a,b" -> "a", "b" — элементы JSON-массива connect.endpoints.
ENDPOINTS_JSON="\"$(printf '%s' "$ENDPOINTS" | sed 's/,/", "/g')\""

sed -e "s|\"\${ZENOH_CONNECT_ENDPOINTS}\"|$ENDPOINTS_JSON|" \
    -e "s|\${ZENOH_LISTEN_IP}|$LISTEN_IP|g" \
    "$TEMPLATE" > "$CONFIG_FILE"

if grep -q '\${' "$CONFIG_FILE"; then
    fail "в $CONFIG_FILE остался неподставленный плейсхолдер: $(grep -n '\${' "$CONFIG_FILE")"
fi

echo "📡 listen:  tcp/$LISTEN_IP:7447"
echo "🔗 connect: $ENDPOINTS_JSON"
echo "✅ Router конфиг: $CONFIG_FILE"

if [ "${ZENOH_RENDER_ONLY:-0}" = "1" ]; then
    exit 0
fi

# Ожидание адреса (Sound Pi, включение питания 21.12.2026). У Sound Pi eth0 в netplan
# необязателен (ADR-0159: плата загружается и без кабеля), поэтому network-online.target
# адрес не ждёт, и docker поднимает контейнеры раньше, чем DHCP его выдал: в тот раз —
# через 37 с после network-online. zenohd без адреса выходит с «Address not available»,
# docker перезапускает его (8 раз), а `compose up` юнита видит упавший роутер и падает.
# С ZENOH_LISTEN_WAIT_S > 0 скрипт ждёт адрес сам, контейнер всё это время работает.
# Срок вышел — zenohd запускается всё равно: причину назовёт он, а счётчик перезапусков
# покажет, что адреса нет долго. На Main и Vision Pi eth0 обязателен, там ждать нечего.
listen_ip_is_up() {
    ip -4 -o addr show 2>/dev/null | grep -qF "inet $LISTEN_IP/"
}

if [ "$LISTEN_WAIT_S" -gt 0 ] && [ "$LISTEN_IP" != "0.0.0.0" ]; then
    if ! command -v ip > /dev/null 2>&1; then
        echo "⚠️  команды ip нет — адрес $LISTEN_IP не жду"
    else
        waited=0
        while ! listen_ip_is_up; do
            if [ "$waited" -ge "$LISTEN_WAIT_S" ]; then
                echo "⚠️  адреса $LISTEN_IP нет на интерфейсах за $LISTEN_WAIT_S с — запускаю zenohd как есть" >&2
                break
            fi
            if [ $((waited % 10)) -eq 0 ]; then
                echo "⏳ жду адрес $LISTEN_IP на интерфейсе: прошло $waited с из $LISTEN_WAIT_S"
            fi
            sleep 1
            waited=$((waited + 1))
        done
        if [ "$waited" -gt 0 ] && listen_ip_is_up; then
            echo "✅ адрес $LISTEN_IP появился через $waited с"
        fi
    fi
fi

echo "Запуск Zenoh Router..."
echo "=========================================="
exec /zenohd -c "$CONFIG_FILE"
