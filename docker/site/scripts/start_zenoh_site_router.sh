#!/bin/sh
# Старт роутера zenoh площадки (ADR-0178 §2.1).
#
# Образ eclipse/zenoh — Alpine/busybox: только POSIX sh и busybox sed. Compose запускает скрипт как
# `/bin/sh /scripts/start_zenoh_site_router.sh` (docker/site/compose.site.yaml).
#
#   ZENOH_SITE_IP  — IPv4 этой машины в сети площадки: на нём роутер принимает шлюзы роботов (ws/<IP>:7448)
#
# ZENOH_SITE_ROUTER_CONFIG / ZENOH_SITE_ROUTER_CONFIG_OUT переопределяются только для проверки вне контейнера;
# ZENOH_RENDER_ONLY=1 печатает путь к готовому конфигу и выходит, не запуская zenohd.
set -eu

CONFIG_SRC="${ZENOH_SITE_ROUTER_CONFIG:-/site_config/zenoh_site_router.json5}"
CONFIG_FILE="${ZENOH_SITE_ROUTER_CONFIG_OUT:-/tmp/zenoh_site_router.json5}"

fail() {
    echo "❌ ОШИБКА: $*" >&2
    exit 1
}

echo "=========================================="
echo "  Zenoh: роутер площадки"
echo "=========================================="

SITE_IP="${ZENOH_SITE_IP:-}"
case "$SITE_IP" in
    "" | *[!0-9.]*)
        fail "ZENOH_SITE_IP='$SITE_IP' — нужен IPv4 этой машины в сети площадки"
        ;;
    0.0.0.0)
        fail "ZENOH_SITE_IP=0.0.0.0 — роутер площадки слушает один названный адрес, а не все интерфейсы"
        ;;
esac

[ -f "$CONFIG_SRC" ] || fail "конфиг $CONFIG_SRC не найден (маунт ./config:/site_config:ro?)"

sed -e "s|\${ZENOH_SITE_IP}|$SITE_IP|g" "$CONFIG_SRC" > "$CONFIG_FILE"

if grep -q '[$][{]' "$CONFIG_FILE"; then
    fail "в $CONFIG_FILE остался неподставленный плейсхолдер: $(grep -n '[$][{]' "$CONFIG_FILE")"
fi

echo "📡 шлюзам роботов:   ws/$SITE_IP:7448"
echo "📡 сервисам площадки: tcp/127.0.0.1:7447"
echo "✅ Конфиг роутера: $CONFIG_FILE"

if [ "${ZENOH_RENDER_ONLY:-0}" = "1" ]; then
    exit 0
fi

echo "Запуск роутера площадки..."
echo "=========================================="
exec /zenohd -c "$CONFIG_FILE"
