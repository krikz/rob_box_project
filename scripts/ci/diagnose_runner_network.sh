#!/usr/bin/env bash
# ============================================================================
# diagnose_runner_network.sh — что раннер видит в сети: платы робота, реестр, мониторинг (issue #5411).
#
# Зачем. С 10.12.2026 раннеры стоят в сети площадки, а платы робота — за роутером робота (#4375).
# Прежняя диагностика подключала раннер к Wi-Fi робота и пинговала адреса 10.1.1.x; в новой сети
# это и не нужно, и вредно: переключение Wi-Fi отрезало бы сборочную машину от площадки.
#
# Что делает. Проверяет те же адреса и порты, которыми ходят `L: Deploy and Verify`, `F: Update Robot`
# и `L: E2E Voice Test`. Адреса берёт из тех же переменных раннера с теми же умолчаниями.
# Ничего не меняет: только соединения TCP, запросы GET и эхо-запросы ICMP.
#
# Обязательные цели (отказ любой — код возврата 1):
#   ssh плат       ROBBOX_MAIN_HOST / ROBBOX_VISION_HOST / ROBBOX_SOUND_HOST и порты
#                  ROBBOX_MAIN_SSH_PORT / ROBBOX_VISION_SSH_PORT / ROBBOX_SOUND_SSH_PORT.
#                  Без переменных: 10.1.1.10, 10.1.1.11, 10.1.1.12, порт 22 — как у деплоя.
#                  Порт должен ответить строкой `SSH-`: открытый порт без неё — проброс ведёт не на ssh.
#   метки TOS      эхо-запрос на адрес платы без метки и с метками 0x10 и 0x08. Ответ без метки есть,
#                  а с меткой нет — сеанс ssh замрёт сразу после входа: sshd плат ставит эти метки
#                  (IPQoS lowdelay throughput). Порт и баннер ssh при этом в порядке (11.12.2026).
#                  Ответа нет и без метки либо проба невозможна — предупреждение, код возврата не меняет.
#   REST zenoh     http://ROBBOX_MAIN_HOST:8000/@/local/router — им ходит `F: Update Robot`.
#   реестр         http://ROBBOX_REGISTRY_HOST/v2/ (без переменной 192.168.2.122:5000).
# Необязательные (отказ виден в таблице, код возврата не меняет):
#   katana по ssh  E2E_HOST:22 (без переменной 192.168.2.122) — нужен только голосовому e2e;
#   Loki           http://MONITORING_HOST:3100/ready      (без переменной 192.168.2.122);
#   Prometheus     http://MONITORING_HOST:9090/-/ready.
#
# Переменная DIAGNOSE_TIMEOUT — срок одной проверки в секундах (по умолчанию 5).
# Переменная DIAGNOSE_ZENOH_REST_PORT — порт REST zenoh (по умолчанию 8000); нужна тестам, на раннере её не задают.
# Переменная DIAGNOSE_TOS_PROBE — программа вместо scripts/ci/icmp_tos_probe.py (параметры: адрес, метка, срок);
# нужна тестам, на раннере её не задают.
# Таблица печатается в stdout и, если задан GITHUB_STEP_SUMMARY, дописывается в сводку запуска.
#
# Коды возврата: 0 — все обязательные цели отвечают; 1 — хотя бы одна не отвечает;
# 2 — неверное значение переменной.
# ============================================================================

set -uo pipefail

script_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
timeout_s="${DIAGNOSE_TIMEOUT:-5}"
zenoh_rest_port="${DIAGNOSE_ZENOH_REST_PORT:-8000}"

main_host="${ROBBOX_MAIN_HOST:-10.1.1.10}"
vision_host="${ROBBOX_VISION_HOST:-10.1.1.11}"
sound_host="${ROBBOX_SOUND_HOST:-10.1.1.12}"
main_port="${ROBBOX_MAIN_SSH_PORT:-22}"
vision_port="${ROBBOX_VISION_SSH_PORT:-22}"
sound_port="${ROBBOX_SOUND_SSH_PORT:-22}"
registry="${ROBBOX_REGISTRY_HOST:-192.168.2.122:5000}"
e2e_host="${E2E_HOST:-192.168.2.122}"
monitoring_host="${MONITORING_HOST:-192.168.2.122}"

fail_usage() {
    echo "diagnose_runner_network: $*" >&2
    exit 2
}

check_host() {
    [[ "$2" =~ ^[A-Za-z0-9]([A-Za-z0-9._-]*[A-Za-z0-9])?$ ]] || fail_usage "адрес в $1 неверный: '$2'"
}

check_port() {
    if [[ ! "$2" =~ ^[0-9]{1,5}$ ]] || [ "$2" -lt 1 ] || [ "$2" -gt 65535 ]; then
        fail_usage "порт в $1 неверный: '$2' (нужно число от 1 до 65535)"
    fi
}

check_host ROBBOX_MAIN_HOST "$main_host"
check_host ROBBOX_VISION_HOST "$vision_host"
check_host ROBBOX_SOUND_HOST "$sound_host"
check_host E2E_HOST "$e2e_host"
check_host MONITORING_HOST "$monitoring_host"
check_port ROBBOX_MAIN_SSH_PORT "$main_port"
check_port ROBBOX_VISION_SSH_PORT "$vision_port"
check_port ROBBOX_SOUND_SSH_PORT "$sound_port"
[[ "$registry" =~ ^[A-Za-z0-9._-]+(:[0-9]{1,5})?$ ]] || fail_usage "адрес в ROBBOX_REGISTRY_HOST неверный: '$registry'"
check_port DIAGNOSE_ZENOH_REST_PORT "$zenoh_rest_port"
if [[ ! "$timeout_s" =~ ^[0-9]{1,3}$ ]] || [ "$timeout_s" -lt 1 ]; then
    fail_usage "DIAGNOSE_TIMEOUT неверный: '$timeout_s' (нужно целое число секунд от 1)"
fi

rows=()
required_failed=0

# add_row <обязательная: yes|no> <что> <адрес> <итог: ok|fail> <пояснение>
add_row() {
    local mark="✅"
    if [ "$4" != ok ]; then
        mark="❌"
        if [ "$1" = yes ]; then
            required_failed=$((required_failed + 1))
        else
            mark="⚠️"
        fi
    fi
    rows+=("| $mark | $2 | \`$3\` | $5 |")
}

# Первая строка, которую сервер шлёт сам после соединения. Пусто — порт закрыт или сервер молчит.
# Внешний срок на две секунды длиннее срока чтения: иначе bash убивали бы раньше, чем он напечатает строку.
tcp_banner() {
    # shellcheck disable=SC2016  # $0, $1, $2 раскрывает вложенный bash: это его параметры, а не этого скрипта
    timeout "$((timeout_s + 2))" bash -c \
        'exec 3<>"/dev/tcp/$0/$1" || exit 1; IFS= read -r -t "$2" line <&3; printf "%s" "$line"' \
        "$1" "$2" "$timeout_s" 2> /dev/null | tr -d '\r'
}

tcp_open() {
    # shellcheck disable=SC2016  # то же: параметры вложенного bash
    timeout "$timeout_s" bash -c 'exec 3<>"/dev/tcp/$0/$1"' "$1" "$2" 2> /dev/null
}

check_ssh() {
    local required="$1" what="$2" host="$3" port="$4" hint="$5" banner
    banner="$(tcp_banner "$host" "$port")"
    case "$banner" in
        SSH-*)
            add_row "$required" "$what" "$host:$port" ok "ssh отвечает: \`$banner\`"
            ;;
        "")
            if tcp_open "$host" "$port"; then
                add_row "$required" "$what" "$host:$port" fail "порт открыт, но ssh не представился за ${timeout_s} с. $hint"
            else
                add_row "$required" "$what" "$host:$port" fail "нет соединения. $hint"
            fi
            ;;
        *)
            add_row "$required" "$what" "$host:$port" fail "на порту не ssh: \`${banner:0:40}\`. $hint"
            ;;
    esac
}

check_http() {
    local required="$1" what="$2" url="$3" hint="$4" code address
    if ! command -v curl > /dev/null 2>&1; then
        # Без curl остаётся проверка соединения: порт открыт — цель жива, ответ HTTP не проверен.
        address="${url#http://}"
        address="${address%%/*}"
        if tcp_open "${address%%:*}" "${address##*:}"; then
            add_row "$required" "$what" "$url" ok "порт открыт; на раннере нет curl, ответ HTTP не проверен"
        else
            add_row "$required" "$what" "$url" fail "нет соединения. $hint"
        fi
        return 0
    fi
    code="$(curl -s -o /dev/null -w '%{http_code}' --max-time "$timeout_s" "$url" 2> /dev/null)"
    if [ "$code" = 200 ]; then
        add_row "$required" "$what" "$url" ok "HTTP 200"
    elif [ "$code" = 000 ] || [ -z "$code" ]; then
        add_row "$required" "$what" "$url" fail "нет ответа за ${timeout_s} с. $hint"
    else
        add_row "$required" "$what" "$url" fail "HTTP $code. $hint"
    fi
}

# Эхо-запрос с меткой TOS: <адрес> <метка>. Код: 0 — ответ пришёл, 1 — ответа нет, другой — проба невозможна.
tos_probe() {
    if [ -n "${DIAGNOSE_TOS_PROBE:-}" ]; then
        "$DIAGNOSE_TOS_PROBE" "$1" "$2" "$timeout_s"
        return
    fi
    command -v python3 > /dev/null 2>&1 || return 3
    python3 "$script_dir/icmp_tos_probe.py" "$1" "$2" "$timeout_s"
}

# sshd плат после начала сеанса метит свои пакеты: 0x10 — сеанс с терминалом, 0x08 — без него. Эхо-ответ несёт
# метку запроса, поэтому показывает, доходят ли такие пакеты до раннера. Вход на плату для этого не нужен.
check_tos_path() {
    local host="$1" code lost="" tos what="путь до плат, метки TOS"
    tos_probe "$host" 0
    code=$?
    if [ "$code" -eq 1 ]; then
        add_row no "$what" "$host" fail "на эхо-запрос без метки ответа нет за ${timeout_s} с: метки TOS не проверены"
        return 0
    elif [ "$code" -ne 0 ]; then
        add_row no "$what" "$host" fail "проба ICMP недоступна (нет python3 или прав на сокет): метки TOS не проверены"
        return 0
    fi
    for tos in 0x10 0x08; do
        tos_probe "$host" "$tos" || lost="$lost $tos"
    done
    if [ -z "$lost" ]; then
        add_row yes "$what" "$host" ok "эхо-ответы с метками 0x10 и 0x08 приходят"
    else
        add_row yes "$what" "$host" fail "эхо-ответ без метки приходит, с меткой$lost — нет. $tos_hint"
    fi
}

forward_hint="Проверьте переменные раннера и проброс порта на роутере робота (docs/runbooks/katana-address-move.md, §9)."
tos_hint="Сеанс ssh замрёт сразу после входа: sshd плат ставит эти метки. Порт и баннер ssh при этом в порядке (docs/runbooks/katana-address-move.md, §9.6)."

check_ssh yes "Main Pi, ssh" "$main_host" "$main_port" "$forward_hint"
check_ssh yes "Vision Pi, ssh" "$vision_host" "$vision_port" "$forward_hint"
check_ssh yes "Sound Pi, ssh" "$sound_host" "$sound_port" "$forward_hint"
# За пробросом портов у трёх плат один адрес: путь до него проверяется один раз.
tos_checked=" "
for board_host in "$main_host" "$vision_host" "$sound_host"; do
    case "$tos_checked" in
        *" $board_host "*) continue ;;
    esac
    tos_checked="$tos_checked$board_host "
    check_tos_path "$board_host"
done
check_http yes "Main Pi, REST zenoh" "http://$main_host:$zenoh_rest_port/@/local/router" \
    "Этим адресом ходит F: Update Robot; нужен проброс порта 8000."
check_http yes "реестр образов" "http://$registry/v2/" "Без реестра деплой не скачает образы."
check_ssh no "katana, ssh (голосовой e2e)" "$e2e_host" 22 "Нужен только L: E2E Voice Test."
check_http no "Loki" "http://$monitoring_host:3100/ready" "Журналы плат не принимаются."
check_http no "Prometheus" "http://$monitoring_host:9090/-/ready" "Метрики плат не собираются."

report="$(mktemp)"
{
    echo "## Сеть раннера: что отвечает"
    echo ""
    echo "Раннер: \`$(hostname)\`. Срок одной проверки: ${timeout_s} с."
    echo ""
    echo "| | Цель | Адрес | Итог |"
    echo "|---|---|---|---|"
    printf '%s\n' "${rows[@]}"
    echo ""
    if [ "$required_failed" -eq 0 ]; then
        echo "Все обязательные цели отвечают. ⚠️ — необязательная цель не отвечает."
    else
        echo "Обязательных целей не отвечает: $required_failed. Деплой или обновление робота с этого раннера не пройдут."
    fi
} > "$report"

cat "$report"
if [ -n "${GITHUB_STEP_SUMMARY:-}" ]; then
    cat "$report" >> "$GITHUB_STEP_SUMMARY"
fi
rm -f "$report"

[ "$required_failed" -eq 0 ]
