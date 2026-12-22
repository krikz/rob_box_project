#!/usr/bin/env bash
# ============================================================================
# board_snapshot.sh — слепок платы робота: питание, сеть, карта памяти, контейнеры, журналы.
#
# Зачем. Плата молчала или ведёт себя странно: одной командой собрать то, по чему видно причину. Что в слепке
# норма и что делать, если не так, — docs/runbooks/board-not-responding.md, раздел 2.
#
#   ssh -p 2221 ros2@192.168.2.121 'bash -s' < scripts/monitoring/board_snapshot.sh   # с машины площадки
#   bash scripts/monitoring/board_snapshot.sh                                         # на самой плате
#
# Только чтение, без sudo. У каждой команды предел 20 с: на больной карте памяти docker и journalctl молчат
# минутами — слепок пишет «нет ответа» и идёт дальше.
#
# Выход: 0 — слепок снят, что бы он ни показал; 2 — вызван с аргументами.
# Тесты подставляют команды через PATH, а предел, /sys и файл роли — переменными ниже.
# ============================================================================
set -u

LIMIT="${BOARD_SNAPSHOT_LIMIT:-20}"
SYS="${BOARD_SNAPSHOT_SYS:-/sys}"
ROLE_FILE="${BOARD_ROLE_FILE:-/etc/chuangong/chuangong.env}"

section() {
    printf '\n== %s ==\n' "$1"
}

# show <что это> <команда>… — вывод команды с отступом. Отказ, молчание, пустой вывод и отсутствие самой команды
# названы словами: пропуск в слепке читался бы как «всё хорошо».
show() {
    local title="$1" output code
    shift
    echo "$title:"
    if ! command -v "$1" > /dev/null; then
        echo "    нет команды $1"
        return
    fi
    output="$(timeout -k 2 "$LIMIT" "$@" 2>&1)"
    code=$?
    if [ "$output" = "-- No entries --" ]; then
        # journalctl --grep без совпадений выходит с кодом 1: это «ничего не нашлось», а не отказ.
        output="записей нет"
        code=0
    fi
    # Адрес точки доступа обрезан: по полному находят место робота на карте, а слепки вставляют в публичные
    # карточки.
    [ -z "$output" ] || printf '%s\n' "$output" |
        sed -E 's/(([0-9a-f]{2}:){2})([0-9a-f]{2}:){3}[0-9a-f]{2}/\1…/Ig; s/^/    /'
    case "$code" in
        0) [ -n "$output" ] || echo "    пусто" ;;
        124 | 137) echo "    нет ответа за $LIMIT с: $*" ;;
        *) echo "    код выхода $code: $*" ;;
    esac
}

board() {
    local role
    role="$(sed -n 's/^CHUANGONG_NODE=//p' "$ROLE_FILE" 2> /dev/null | head -n 1 | tr -d "\"'[:space:]")"
    echo "имя: $(hostname), роль: ${role:-не названа в $ROLE_FILE}"
    echo "ядро: $(uname -r), время платы: $(date -u +%FT%TZ)"
    show "работает" uptime
}

# Слово прошивки get_throttled не читаем: на Main vcgencmd не работает, а чтение через /sys пачкает ядро
# (docs/runbooks/container-health-alert.md). Просадку питания показывает датчик rpi_volt.
power_and_heat() {
    local sensor value
    sensor="$(grep -lx cpu-thermal "$SYS"/class/thermal/thermal_zone*/type 2> /dev/null | head -n 1)"
    value="$(cat "${sensor%/type}/temp" 2> /dev/null)"
    if [[ "$value" =~ ^[0-9]+$ ]]; then value="$((value / 1000)) °C"; else value="датчик не читается"; fi
    echo "температура: $value"
    sensor="$(grep -lx rpi_volt "$SYS"/class/hwmon/hwmon*/name 2> /dev/null | head -n 1)"
    value="$(cat "${sensor%/name}/in0_lcrit_alarm" 2> /dev/null)"
    case "$value" in
        0) value="нет" ;;
        1) value="ЕСТЬ" ;;
        *) value="датчик не читается" ;;
    esac
    echo "просадка питания сейчас: $value"
    show "просадки с загрузки, новые сверху" \
        journalctl -k -b --grep 'undervoltage|voltage normalised' -n 6 --reverse --no-pager -o short-iso
}

# answers <сетевая карта> <адрес> — ответил ли адрес на ping именно через эту карту.
answers() {
    if timeout -k 2 "$LIMIT" ping -c 1 -W 2 -I "$1" "$2" > /dev/null 2>&1; then
        echo "отвечает"
    else
        echo "молчит"
    fi
}

network() {
    local own neighbour address
    show "адреса" ip -4 -br addr show
    show "выход наружу" ip route show default
    if command -v ping > /dev/null; then
        own="$(ip -4 -br addr show 2> /dev/null)"
        echo "соседи по проводу (eth0):"
        for neighbour in "роутер 10.1.1.1" "Main Pi 10.1.1.10" "Vision Pi 10.1.1.11" "Sound Pi 10.1.1.12"; do
            address="${neighbour##* }"
            # Себя плата не проверяет: пакет самой себе в провод не уходит.
            [[ "$own" == *" $address/"* ]] || echo "    ${neighbour% *}, $address: $(answers eth0 "$address")"
        done
        echo "роутер по Wi-Fi (wlan0): $(answers wlan0 10.1.1.1)"
    else
        echo "соседи: нет команды ping"
    fi
    show "Wi-Fi" bash -c "networkctl status wlan0 --no-pager -n 0 | grep -E 'State:|access point:'"
    # Имена служб точные: с маской в -u journalctl перебирает весь журнал — на Vision Pi 22 с вместо 0,05.
    show "журнал сети, последние 15 строк" \
        journalctl -b -u systemd-networkd -u netplan-wpa-wlan0 -u wpa_supplicant -n 15 --no-pager -o short-iso
}

main() {
    if [ $# -gt 0 ]; then
        echo "board_snapshot: слепок снимают без аргументов, получено: $*" >&2
        return 2
    fi

    section "Плата"
    board
    section "Питание и температура"
    power_and_heat
    section "Сеть"
    network
    section "Карта памяти"
    show "корень" findmnt -no SOURCE,OPTIONS /
    show "место" df -h /
    section "Память"
    show "МБ" free -m
    show "подкачка" swapon --show
    section "Контейнеры"
    show "все, и остановленные" docker ps -a --format '{{.Names}}\t{{.Status}}'
    section "Службы"
    show "упавшие" systemctl --failed --no-legend --plain --no-pager
    section "Журнал ядра"
    show "ошибки с загрузки, последние 20" journalctl -k -b -p err -n 20 --no-pager -o short-iso
    show "карта памяти и нехватка памяти, новые сверху" journalctl -k -b --grep \
        'mmc.*(error|timeout|stuck|failed)|ext4-fs error|read-only|i/o error|out of memory|blocked for more than' \
        -n 20 --reverse --no-pager -o short-iso
    section "Загрузки"
    show "последние" bash -c 'journalctl --list-boots --no-pager | tail -n 5'
    show "чем кончилась прошлая" journalctl -b -1 -n 5 --no-pager -o short-iso
}

# Весь слепок — внутри main: по ssh скрипт читается с stdin, и bash должен дочитать его до первой команды. Иначе
# команда, которая сама читает stdin, съела бы остаток скрипта.
main "$@"
