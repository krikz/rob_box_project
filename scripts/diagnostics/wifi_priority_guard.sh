#!/bin/bash
# Сторож Wi-Fi: точка доступа перестала отдавать этой машине кадры одного приоритета - переподключает Wi-Fi (#5554).
#
# Отказ. Точка площадки иногда перестаёт доставлять одной станции кадры одного приоритета, остальные доходят. Wi-Fi при
# этом "подключён", а машина никому не отвечает: обычный трафик идёт приоритетом 0. Сам отказ не проходит, снимает его
# только переподключение. 12.12.2026 ПК простоял так 3,5 часа, 26.12.2026 обе katana - 27 минут. Причина не найдена.
#
# Как узнаёт. Раз в 20 секунд шлёт шлюзу по пять ping с двумя метками: 0 (приоритет 0) и 32 (приоритет 1). Шлюз отвечает
# с той же меткой. Одна метка молчит, другая отвечает, и так три проверки подряд - это он. Молчат обе - связи нет совсем
# (точка без питания, роутер перезапускается): сторож ждёт, подключением занят NetworkManager.
#
# Что делает. Опускает и поднимает устройство Wi-Fi, дальше его подключает NetworkManager: примерно 10 секунд без сети.
# Право на это берёт у контейнера docker с одним NET_ADMIN: sudo не нужен, пользователю нужна группа docker. Не чаще
# раза в 10 минут. Пока всё в порядке, молчит; в журнал пишет отказ и лечение.
#
# Проверить руками, ничего не меняя (без адреса - шлюз этой машины):
#   scripts/diagnostics/wifi_priority_guard.sh --check [адрес]
# Код 0 - отказа приоритета нет, 1 - есть, 2 - адрес не отвечает совсем или Wi-Fi не подключён.
#
# Запуск службой пользователя:
#   mkdir -p ~/.config/systemd/user
#   printf '[Unit]\nDescription=Wi-Fi priority guard, issue 5554\n\n[Service]\nExecStart=%s\nRestart=always\nRestartSec=5\n\n[Install]\nWantedBy=default.target\n' \
#       "$(realpath scripts/diagnostics/wifi_priority_guard.sh)" > ~/.config/systemd/user/wifi-priority-guard.service
#   loginctl enable-linger   # служба работает и без входа в систему
#   systemctl --user daemon-reload && systemctl --user enable --now wifi-priority-guard
# Журнал:
#   journalctl --user -u wifi-priority-guard
# Убрать:
#   systemctl --user disable --now wifi-priority-guard && rm ~/.config/systemd/user/wifi-priority-guard.service
#
# Переменные: WIFI_GUARD_EVERY - пауза между проверками, с (20); WIFI_GUARD_STRIKES - сколько проверок подряд считать
# отказом (3); WIFI_GUARD_COOLDOWN - пауза между переподключениями, с (600); WIFI_GUARD_IMAGE - образ с командой ip
# (alpine:3.20); WIFI_GUARD_ROUNDS - сколько проверок сделать и выйти (пусто - без конца, нужно тестам).

export LC_ALL=C # ping и nmcli переводят свой вывод

every="${WIFI_GUARD_EVERY:-20}"
strikes="${WIFI_GUARD_STRIKES:-3}"
cooldown="${WIFI_GUARD_COOLDOWN:-600}"
image="${WIFI_GUARD_IMAGE:-alpine:3.20}"
rounds="${WIFI_GUARD_ROUNDS:-}"

# Подключённое устройство Wi-Fi; пусто, если его нет.
wifi_device() {
    nmcli -t -f DEVICE,TYPE,STATE device 2>/dev/null \
        | awk -F: '$2 == "wifi" && $3 == "connected" { print $1; exit }'
}

gateway_of() {
    [ -n "$1" ] || return 0
    ip -4 route show default dev "$1" 2>/dev/null | awk '/via/ { print $3; exit }'
}

# Сколько из пяти ping с меткой $1 вернулось от $2.
answered() {
    ping -n -q -c 5 -i 0.2 -W 1 -Q "$1" "$2" 2>/dev/null \
        | awk '/ received/ { count = $4 } END { print count + 0 }'
}

# Проверяет адрес $1: счёт ответов - в plain и marked, метка, которую точка не отдаёт, - в silent (пусто - такой нет).
# Живой метке нужны три ответа из пяти: на слабой связи пять потерь подряд бывают и случайно.
probe() {
    plain="$(answered 0 "$1")"
    marked="$(answered 32 "$1")"
    silent=""
    if [ "$plain" -eq 0 ] && [ "$marked" -ge 3 ]; then
        silent=0
    elif [ "$marked" -eq 0 ] && [ "$plain" -ge 3 ]; then
        silent=32
    fi
}

# Каких кадров не отдаёт точка - словами, для журнала.
lost_frames() {
    if [ "$silent" = 0 ]; then echo "без метки"; else echo "с меткой $silent"; fi
}

score() {
    echo "ответили без метки $plain из 5, с меткой 32 - $marked из 5"
}

# Образ нужен в минуту, когда сети нет, поэтому он лежит на машине заранее.
keep_image() {
    docker image inspect "$image" >/dev/null 2>&1 && return
    docker pull -q "$image" >/dev/null 2>&1 || echo "образа $image нет и он не скачался: переподключить Wi-Fi будет нечем"
}

reconnect() {
    local device="$1" gateway="$2"
    echo "точка не отдаёт кадры $(lost_frames), проверок подряд: $bad. Переподключаю $device"
    if ! docker run --rm --pull=never --net=host --cap-add=NET_ADMIN "$image" \
        sh -c "ip link set $device down; sleep 3; ip link set $device up"; then
        echo "переподключить не вышло: контейнер $image не запустился"
        return
    fi
    for _ in 1 2 3 4 5 6; do
        sleep 10
        probe "$gateway"
        if [ "$plain" -gt 0 ] && [ "$marked" -gt 0 ]; then
            echo "связь вернулась: $(score)"
            return
        fi
    done
    echo "за минуту связь не вернулась: $(score)"
}

if [ "${1:-}" = "--check" ]; then
    target="${2:-$(gateway_of "$(wifi_device)")}"
    if [ -z "$target" ]; then
        echo "Wi-Fi не подключён или у него нет шлюза"
        exit 2
    fi
    probe "$target"
    echo "$target: $(score)"
    if [ -n "$silent" ]; then
        echo "отказ приоритета: точка не отдаёт кадры $(lost_frames), лечит переподключение Wi-Fi"
        exit 1
    fi
    if [ "$plain" -eq 0 ] && [ "$marked" -eq 0 ]; then
        echo "адрес не отвечает совсем: это не отказ приоритета"
        exit 2
    fi
    echo "отказа приоритета нет"
    exit 0
fi

round=0
bad=0
previous=""
next_reconnect=0
next_image_check=0
while [ -z "$rounds" ] || [ "$round" -lt "$rounds" ]; do
    round=$((round + 1))
    device="$(wifi_device)"
    gateway="$(gateway_of "$device")"
    plain=0
    silent=""
    [ -n "$gateway" ] && probe "$gateway"
    if [ -z "$silent" ]; then
        bad=0
        if [ "$plain" -gt 0 ] && [ "$SECONDS" -ge "$next_image_check" ]; then
            keep_image
            next_image_check=$((SECONDS + 3600))
        fi
    else
        [ "$silent" = "$previous" ] || bad=0
        bad=$((bad + 1))
        [ "$bad" -gt "$strikes" ] || echo "нет ответа $(lost_frames), проверка $bad из $strikes: $(score)"
        if [ "$bad" -ge "$strikes" ] && [ "$SECONDS" -ge "$next_reconnect" ]; then
            reconnect "$device" "$gateway"
            next_reconnect=$((SECONDS + cooldown))
            bad=0
        fi
    fi
    previous="$silent"
    sleep "$every"
done
