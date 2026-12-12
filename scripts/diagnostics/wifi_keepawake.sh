#!/bin/bash
# Держит радио Wi-Fi этой машины бодрым: ping шлюза 20 раз в секунду (#5554).
#
# Зачем. С включённым энергосбережением Wi-Fi точка доступа держит кадры для спящего радио до его пробуждения.
# Замер 12.12.2026, сборочная машина площадки (Intel 9260, `wifi.powersave = 3`), ответ на TCP с соседней машины:
#   радио спит (машина сама ничего не шлёт)   медиана 27,6 мс, дольше 100 мс - 23 ответа из 300
#   радио не спит (работает этот скрипт)      медиана  4,0 мс, дольше 100 мс -  1 ответ  из 450
# Сторож консоли шлема ждёт 0,6 с, поэтому путь консоли через такую машину рвётся (#5579).
#
# Это обход: sudo не нужен, настройки сети не меняются. Настоящее лечение - выключить энергосбережение
#   sudo nmcli connection modify "<соединение>" 802-11-wireless.powersave 2 && sudo nmcli connection up "<соединение>"
# или провод. После этого скрипт не нужен.
#
# Запуск службой пользователя (переживает перезагрузку, если у пользователя включён linger):
#   mkdir -p ~/.config/systemd/user
#   printf '[Unit]\nDescription=Wi-Fi radio awake, issue 5554\n\n[Service]\nExecStart=%s\nRestart=always\nRestartSec=5\n\n[Install]\nWantedBy=default.target\n' \
#       "$(realpath scripts/diagnostics/wifi_keepawake.sh)" > ~/.config/systemd/user/wifi-keepawake.service
#   systemctl --user daemon-reload && systemctl --user enable --now wifi-keepawake
# Убрать:
#   systemctl --user disable --now wifi-keepawake && rm ~/.config/systemd/user/wifi-keepawake.service
#
# Проверка канала до и после: python3 scripts/diagnostics/wifi_link_check.py
#
# Переменные (для тестов): KEEPAWAKE_INTERVAL - пауза между пакетами, с (0.05); KEEPAWAKE_SPAN - сколько секунд
# работает один ping до нового поиска шлюза (3600); KEEPAWAKE_IDLE - пауза, когда Wi-Fi не подключён, с (30);
# KEEPAWAKE_ROUNDS - сколько кругов сделать и выйти (пусто - без конца).

interval="${KEEPAWAKE_INTERVAL:-0.05}"
span="${KEEPAWAKE_SPAN:-3600}"
idle="${KEEPAWAKE_IDLE:-30}"
rounds="${KEEPAWAKE_ROUNDS:-}"

# Шлюз подключённого устройства Wi-Fi; пусто, если Wi-Fi не подключён или у него нет маршрута по умолчанию.
wifi_gateway() {
    local device
    device=$(nmcli -t -f DEVICE,TYPE,STATE device 2>/dev/null \
        | awk -F: '$2 == "wifi" && $3 == "connected" { print $1; exit }')
    [ -n "$device" ] || return 0
    ip -4 route show default dev "$device" 2>/dev/null | awk '/via/ { print $3; exit }'
}

round=0
while [ -z "$rounds" ] || [ "$round" -lt "$rounds" ]; do
    round=$((round + 1))
    gateway="$(wifi_gateway)"
    if [ -z "$gateway" ]; then
        # Машина на проводе или Wi-Fi выключен: ждать, ничего не слать.
        sleep "$idle"
        continue
    fi
    # Один ping работает $span секунд, затем шлюз ищется заново: машину могли перевести в другую сеть.
    ping -i "$interval" -q -w "$span" "$gateway" >/dev/null 2>&1
    sleep 1
done
