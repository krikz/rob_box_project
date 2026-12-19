#!/usr/bin/env bash
# ============================================================================
# robbox-clock-save — часы платы переживают обрыв питания без батарейки RTC (issue #5349).
#
# Зачем. У Raspberry Pi 5 часы реального времени без батарейки питание не переживают: после
# включения ядро читает из них 1970 год. Дальше initramfs (fixrtc) ставит часы на время
# последнего монтирования корня, и плата стартует в прошлом. Замер 10.12.2026: Main Pi
# стартовал с 29.09, Sound Pi и Vision Pi с 12.10. Контейнеры Main Pi и Sound Pi поднялись до
# поправки часов, Sound Pi шагнул на 12,7 суток назад и на 71,7 суток вперёд.
#
# Что делает. systemd (PID 1) при старте переводит часы вперёд на время изменения файла
# /usr/lib/clock-epoch, если часы от него отстают. Скрипт обновляет время этого файла.
# Его раз в минуту зовёт robbox-clock-save.timer. После обрыва питания плата стартует с
# часами «не раньше минуты до обрыва»: ошибка равна простою плюс до 60 с.
# Опыт на Sound Pi 10.12.2026 (RTC сбит на 1970, перезагрузка): chrony поправил часы на
# 30 с вместо недель.
#
# Когда пишет:
#   часы сверены (chrony ведёт часы от источника)   — всегда, в том числе назад;
#   часы не сверены                                 — только вперёд. Шаг назад по чужим
#     неверным часам не уводит файл в прошлое.
#
# Переменные (для тестов):
#   ROBBOX_CLOCK_EPOCH_FILE  путь файла (по умолчанию /usr/lib/clock-epoch)
#
# Коды возврата: 0 — время записано или запись не нужна; 1 — записать не удалось.
# Установка: scripts/deploy/sync_host_files.sh кладёт скрипт в /usr/local/sbin/.
# ============================================================================

set -u

epoch_file="${ROBBOX_CLOCK_EPOCH_FILE:-/usr/lib/clock-epoch}"

# Сверены ли часы. chronyc спрашивает chronyd по его сокету и не будит другие службы
# (timedatectl на каждый вызов запускал бы systemd-timedated).
clock_is_synchronized() {
    local leap
    leap="$(chronyc -n tracking 2> /dev/null | sed -n 's/^Leap status *: *//p')"
    [ -n "$leap" ] && [ "$leap" != "Not synchronised" ]
}

now="$(date +%s)"
saved=0
if [ -e "$epoch_file" ]; then
    saved="$(stat -c %Y "$epoch_file" 2> /dev/null || echo 0)"
fi

if ! clock_is_synchronized && [ "$now" -le "$saved" ]; then
    exit 0
fi

if ! touch -d "@$now" "$epoch_file"; then
    echo "robbox-clock-save: не удалось записать время в $epoch_file" >&2
    exit 1
fi
