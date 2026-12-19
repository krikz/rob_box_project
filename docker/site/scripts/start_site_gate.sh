#!/bin/sh
# Старт ворот роутера площадки (ADR-0178 §2.5): Caddy с config/Caddyfile.gate.
#
# Образ caddy — Alpine/busybox: только POSIX sh. Compose запускает скрипт как
# `/bin/sh /scripts/start_site_gate.sh` (docker/site/compose.site.yaml).
#
#   ZENOH_SITE_IP     — IPv4 этой машины в сети площадки: на нём ворота принимают шлюзы роботов (<IP>:7448)
#   SITE_ROBOT_ADDRS  — IPv4-адреса, с которых приходят шлюзы роботов, через пробел. Для робота за своим
#                       роутером это адрес роутера робота в сети площадки.
#
# Ворота без списка адресов или со списком «все» — открытый порт: падение с понятной ошибкой, а не старт.
#
# SITE_GATE_CONFIG переопределяется только для проверки вне контейнера;
# SITE_GATE_CHECK_ONLY=1 печатает, что будет применено, и выходит, не запуская Caddy.
set -eu

CONFIG_FILE="${SITE_GATE_CONFIG:-/site_config/Caddyfile.gate}"

fail() {
    echo "❌ ОШИБКА: $*" >&2
    exit 1
}

# IPv4 из четырёх чисел 0–255. Имена, маски и диапазоны не принимаются: список — точные адреса.
is_ipv4() {
    case "$1" in
        "" | *[!0-9.]* | .* | *. | *..*) return 1 ;;
    esac
    old_ifs=$IFS
    IFS=.
    # shellcheck disable=SC2086
    set -- $1
    IFS=$old_ifs
    [ $# -eq 4 ] || return 1
    for octet in "$@"; do
        [ "${#octet}" -le 3 ] || return 1
        [ "$octet" -le 255 ] || return 1
    done
    return 0
}

echo "=========================================="
echo "  Ворота роутера площадки"
echo "=========================================="

SITE_IP="${ZENOH_SITE_IP:-}"
is_ipv4 "$SITE_IP" || fail "ZENOH_SITE_IP='$SITE_IP' — нужен IPv4 этой машины в сети площадки"
[ "$SITE_IP" != "0.0.0.0" ] || fail "ZENOH_SITE_IP=0.0.0.0 — ворота слушают один названный адрес, а не все интерфейсы"

ROBOT_ADDRS="${SITE_ROBOT_ADDRS:-}"
[ -n "$ROBOT_ADDRS" ] || fail "SITE_ROBOT_ADDRS не задан — нужен адрес, с которого приходит шлюз робота (адрес роутера робота в сети площадки)"

count=0
for address in $ROBOT_ADDRS; do
    is_ipv4 "$address" || fail "SITE_ROBOT_ADDRS: '$address' — нужен IPv4 без маски; список — точные адреса роботов"
    [ "$address" != "0.0.0.0" ] || fail "SITE_ROBOT_ADDRS: 0.0.0.0 — это «все адреса»: ворота стали бы открытым портом"
    # Процессы самой машины ходят к роутеру по 127.0.0.1; её адрес в списке сломал бы проверку ворот
    # (healthcheck ждёт 403 на запрос с этой машины).
    [ "$address" != "$SITE_IP" ] || fail "SITE_ROBOT_ADDRS: $address — это адрес самой машины площадки, а не робота"
    count=$((count + 1))
done
[ "$count" -gt 0 ] || fail "SITE_ROBOT_ADDRS='$ROBOT_ADDRS' — в списке нет ни одного адреса"

[ -f "$CONFIG_FILE" ] || fail "конфиг $CONFIG_FILE не найден (маунт ./config:/site_config:ro?)"

echo "🚪 шлюзам роботов: $SITE_IP:7448 -> роутер площадки ws/127.0.0.1:7450"
echo "🤖 пускаем адреса ($count): $ROBOT_ADDRS"
echo "⛔ остальным — 403"

if [ "${SITE_GATE_CHECK_ONLY:-0}" = "1" ]; then
    exit 0
fi

echo "Запуск ворот..."
echo "=========================================="
exec caddy run --config "$CONFIG_FILE" --adapter caddyfile
