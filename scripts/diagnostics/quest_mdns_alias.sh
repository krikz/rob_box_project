#!/bin/bash
# Отвечает по mDNS на имя консоли шлема адресом этой машины (#5408).
#
# Зачем. Имя консоли - quest.rob_box.local. У имён .local резолвер Android сначала спрашивает mDNS и ждёт ответа
# до 2 с на каждом транспорте (IPv6, затем IPv4) и только потом идёт в обычный DNS (AOSP,
# packages/modules/DnsResolver, res_send.cpp). В сети площадки на это имя по mDNS никто не отвечал: его знал
# только DNS роутера. 13.12.2026 шлем после разрыва сеанса в консоль не вернулся; клиент давал на вход 0,8 с.
#
# Что делает. Публикует у avahi этой машины запись A: имя -> адрес. Адрес - тот, с которого машина ходит наружу
# (маршрут по умолчанию), либо из QUEST_MDNS_ADDRESS. Запись живёт, пока жив процесс. sudo не нужен, настройки
# сети и avahi не меняются.
#
# Замер 13.12.2026: сборочная машина площадки и ПК - клиенты одной точки доступа. На вопрос A по mDNS машина
# ответила за 246 мс и по IPv4 (224.0.0.251), и по IPv6 (ff02::fb). Записи AAAA нет. В шлеме не проверено.
#
# Запуск службой пользователя (переживает перезагрузку, если у пользователя включён linger):
#   mkdir -p ~/.config/systemd/user
#   printf '[Unit]\nDescription=mDNS answer for the Quest console name, issue 5408\n\n[Service]\nExecStart=%s\nRestart=always\nRestartSec=5\n\n[Install]\nWantedBy=default.target\n' \
#       "$(realpath scripts/diagnostics/quest_mdns_alias.sh)" > ~/.config/systemd/user/quest-mdns-alias.service
#   systemctl --user daemon-reload && systemctl --user enable --now quest-mdns-alias
# Убрать:
#   systemctl --user disable --now quest-mdns-alias && rm ~/.config/systemd/user/quest-mdns-alias.service
#
# Проверка с другой машины той же сети: avahi-resolve -4 -n quest.rob_box.local
#
# Переменные: QUEST_MDNS_NAME - имя (quest.rob_box.local); QUEST_MDNS_ADDRESS - адрес (пусто - по маршруту по
# умолчанию).

name="${QUEST_MDNS_NAME:-quest.rob_box.local}"
address="${QUEST_MDNS_ADDRESS:-}"

if [ -z "$address" ]; then
    address="$(ip -4 route get 1.1.1.1 2>/dev/null | sed -n 's/.* src \([0-9.]*\).*/\1/p')"
fi
if [ -z "$address" ]; then
    echo "quest_mdns_alias: у машины нет адреса по маршруту по умолчанию; назовите его в QUEST_MDNS_ADDRESS" >&2
    exit 1
fi
if ! command -v avahi-publish >/dev/null 2>&1; then
    echo "quest_mdns_alias: нет команды avahi-publish (пакет avahi-utils)" >&2
    exit 1
fi

echo "quest_mdns_alias: $name -> $address"
# -R: без обратной записи (PTR) - она у адреса уже есть, от имени самой машины.
exec avahi-publish -a -R "$name" "$address"
