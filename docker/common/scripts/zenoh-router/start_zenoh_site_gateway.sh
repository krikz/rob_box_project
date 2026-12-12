#!/bin/sh
# Старт роутера-шлюза «робот — площадка» (ADR-0178 §2.2).
#
# Шлюз — отдельный zenohd на Main Pi: к роутеру платы он подключается по tcp, к роутеру площадки — по ws.
# Правила доступа и потери при заторе заданы в его конфиге, роутер платы не меняется.
#
# Образ eclipse/zenoh — Alpine/busybox: только POSIX sh и busybox sed. Compose запускает скрипт как
# `/bin/sh /scripts/start_zenoh_site_gateway.sh` (docker/main/compose.site-gateway.yaml).
#
# Конфиг docker/main/config/site_gateway/zenoh_site_gateway.json5 собран из белого списка в репозитории.
# Здесь в него подставляются два адреса:
#   ZENOH_LISTEN_IP      — IPv4 роутера этой платы (tcp/<IP>:7447)
#   ZENOH_SITE_ENDPOINT  — адрес роутера площадки: ws/<адрес>:<порт>
# Линк к площадке идёт только по ws: по протоколу линка правила шлюза отличают площадку от роутера платы.
# Адрес с другим протоколом — падение с понятной ошибкой, а не шлюз, который молча ничего не пропускает.
#
# ZENOH_SITE_GATEWAY_CONFIG / ZENOH_SITE_GATEWAY_CONFIG_OUT переопределяются только для проверки вне контейнера;
# ZENOH_RENDER_ONLY=1 печатает путь к готовому конфигу и выходит, не запуская zenohd.
set -eu

CONFIG_SRC="${ZENOH_SITE_GATEWAY_CONFIG:-/site_gateway/zenoh_site_gateway.json5}"
CONFIG_FILE="${ZENOH_SITE_GATEWAY_CONFIG_OUT:-/tmp/zenoh_site_gateway.json5}"

fail() {
    echo "❌ ОШИБКА: $*" >&2
    exit 1
}

echo "=========================================="
echo "  Zenoh: шлюз «робот — площадка»"
echo "=========================================="

LISTEN_IP="${ZENOH_LISTEN_IP:-}"
case "$LISTEN_IP" in
    "" | *[!0-9.]*)
        fail "ZENOH_LISTEN_IP='$LISTEN_IP' — нужен IPv4 роутера этой платы"
        ;;
esac

SITE_ENDPOINT="${ZENOH_SITE_ENDPOINT:-}"
case "$SITE_ENDPOINT" in
    "")
        fail "ZENOH_SITE_ENDPOINT не задан — нужен адрес роутера площадки: ws/<адрес>:<порт>"
        ;;
    *[\"\\\|\&\ ,]*)
        fail "ZENOH_SITE_ENDPOINT='$SITE_ENDPOINT' — недопустимые символы (кавычка, \\, |, &, пробел, запятая)"
        ;;
    ws/?*:?*) ;;
    *)
        fail "ZENOH_SITE_ENDPOINT='$SITE_ENDPOINT' — линк к площадке идёт только по ws/<адрес>:<порт>: по протоколу шлюз отличает площадку от роутера платы"
        ;;
esac

[ -f "$CONFIG_SRC" ] || fail "конфиг $CONFIG_SRC не найден (маунт ./config/site_gateway:/site_gateway:ro?)"

sed -e "s|\${ZENOH_LISTEN_IP}|$LISTEN_IP|g" \
    -e "s|\${ZENOH_SITE_ENDPOINT}|$SITE_ENDPOINT|g" \
    "$CONFIG_SRC" > "$CONFIG_FILE"

if grep -q '[$][{]' "$CONFIG_FILE"; then
    fail "в $CONFIG_FILE остался неподставленный плейсхолдер: $(grep -n '[$][{]' "$CONFIG_FILE")"
fi

echo "🔗 роутер платы:    tcp/$LISTEN_IP:7447"
echo "🔗 роутер площадки: $SITE_ENDPOINT"
echo "✅ Конфиг шлюза: $CONFIG_FILE"

if [ "${ZENOH_RENDER_ONLY:-0}" = "1" ]; then
    exit 0
fi

echo "Запуск шлюза..."
echo "=========================================="
exec /zenohd -c "$CONFIG_FILE"
