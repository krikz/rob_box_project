#!/usr/bin/env bash
# ============================================================================
# sync_host_files.sh — хостовые файлы платы приводятся к чекауту (#4375, #4533, #5324, #5349, #5364, #5384, #5400,
# #5535, #5611, #5711, #5952).
#
# Зачем. Юнит автозапуска `robbox-<роль>.service`, агент доставки chuangong,
# настройка needrestart и срок старта containerd лежат вне чекаута (/etc/systemd/system,
# /opt/rob_box/chuangong, /etc/needrestart/conf.d). Деплой обновлял чекаут, а
# эти файлы — нет. Замер 09.12.2026: агент на трёх платах оставался 0.1.0 при
# 0.2.3 в репозитории, а новый юнит из #5324 на Sound Pi и Main Pi пришлось
# ставить руками.
#
# Что делает. Запускается на плате, из чекаута:
#   sync_host_files.sh --role main|vision|sound           показать расхождения
#   sync_host_files.sh --role <роль> --apply              привести к чекауту
#
#   1. Юнит. host/<роль>/robbox-<роль>.service → /etc/systemd/system/, если
#      юнит на плате установлен и отличается; затем `systemctl daemon-reload`.
#      Юнит НЕ запускается и НЕ перезапускается: контейнеры не трогаются.
#      В host/vision своего юнита нет — на Vision Pi его переставляет шаг
#      деплоя reinstall_vision_pi_systemd.sh.
#   2. Агент chuangong. Если код в /opt/rob_box/chuangong/chuangong или юниты
#      chuangong.service / chuangong.timer отличаются от host/chuangong —
#      `host/chuangong/install.sh --node <роль>`. Установщик идемпотентен:
#      /etc/chuangong/chuangong.env (режим агента) он не меняет, таймер не
#      включает и не выключает. Если изменился сам chuangong.timer, активный
#      таймер перезапускается (`try-restart`), чтобы взять новое расписание.
#   3. needrestart. host/common/needrestart/50-robbox.conf →
#      /etc/needrestart/conf.d/. Файл переводит needrestart в режим списка: после
#      автоматического обновления библиотек он называет службы, но сам их не
#      перезапускает (#5364). Службы скрипт не трогает.
#   4. Срок старта containerd. host/common/containerd/10-robbox-start-timeout.conf →
#      /etc/systemd/system/containerd.service.d/; затем `systemctl daemon-reload`.
#      На Vision Pi containerd не укладывался в 90 с, docker падал, юнит стека
#      отменялся (#5324). containerd НЕ перезапускается: срок действует со
#      следующего старта службы.
#   5. Часы после обрыва питания. host/common/clock/robbox-clock-save.sh →
#      /usr/local/sbin/robbox-clock-save, юниты robbox-clock-save.service и .timer →
#      /etc/systemd/system/; затем `systemctl daemon-reload`. Таймер раз в минуту
#      запоминает время платы: после обрыва питания она стартует с часами «минута
#      до обрыва», а не с датой из прошлого (#5349). При первой установке таймер
#      включается; позже скрипт его не включает и не выключает.
#   6. Журналы контейнеров после обрыва питания. host/common/docker-logs/robbox-docker-log-repair.py →
#      /usr/local/sbin/robbox-docker-log-repair, юнит robbox-docker-log-repair.service →
#      /etc/systemd/system/; затем `systemctl daemon-reload`. Юнит перед каждым стартом docker
#      обрезает повреждённый обрывом питания хвост json-журналов: без этого `docker logs` и
#      `docker logs --since` молча показывают журнал только до выключения (#5384). При первой
#      установке юнит включается (без запуска: при работающем docker он ничего не делает);
#      позже скрипт его не включает и не выключает. docker НЕ перезапускается.
#   7. Метка класса обслуживания у sshd. host/common/ssh/10-ipqos-none.conf →
#      /etc/ssh/sshd_config.d/. С файлом sshd не метит свои пакеты (`IPQoS none`). Без него ответы
#      sshd идут с меткой 0x10 или 0x08, а точка доступа Wi-Fi, которая перестала доставлять кадры
#      этого класса, оставляет ssh на плату висеть (#5535). После установки: `sshd -t`, сверка
#      действующего значения (`sshd -T`), `systemctl reload ssh`, если служба работает. reload
#      открытые сеансы не рвёт. Любой отказ после установки возвращает прежний файл: настройки,
#      которые sshd не принял, на плате не остаются.
#   8. Настройки chrony. /etc/chrony/chrony.conf, который писал scripts/maintenance/setup_chrony.sh
#      (первая строка — его маркер), сверяется с тем, что этот скрипт пишет для роли платы сейчас
#      (`setup_chrony.sh --print-config`). Адрес сервера времени и сеть `allow` берутся из файла на
#      плате: их задают при установке. После установки работающий chrony перезапускается: настройки
#      он читает только при старте. Перезапуск начинает счёт шагов заново — часы, которые chrony
#      подтягивал плавно, сразу шагают (#5349). Если chrony с новым файлом не стартовал, прежний файл
#      возвращается и chrony стартует с ним.
#   9. Имя платы датчиков (только Sound Pi). host/sound/udev/99-robbox-sensor-hub.rules →
#      /etc/udev/rules.d/. Правило даёт плате датчиков постоянное имя /dev/sensor_hub, которое
#      монтирует сервис sensor-bridge; в нём перечислены USB-номера модуля и конвертеров (#5611).
#      После установки udev перечитывает правила и заново проходит по последовательным устройствам:
#      уже подключённая плата получает имя без перетыкания. Контейнеры не трогаются.
#  10. Ровная отправка TCP (только Main Pi). host/main/net/robbox-tcp-pacing.service →
#      /etc/systemd/system/; затем `systemctl daemon-reload`. Юнит ставит на eth0 дисциплину очереди fq:
#      ядро отправляет TCP ровно, а не пачкой во всё окно. Пачки ронял роутер робота: на потоке шлюза
#      площадки повторялось 0,51 % сегментов, с fq — 0,09–0,16 % (#5711). При первой установке юнит
#      включается и сразу запускается: смена дисциплины соединений не рвёт. Позже скрипт его не включает
#      и не выключает; изменённый юнит перезапускается, только если он работает.
#  11. ARP одним адаптером. host/common/sysctl/60-robbox-arp.conf → /etc/sysctl.d/. У платы провод и
#      Wi-Fi в одной подсети; с настройками ядра по умолчанию на ARP-запрос роутера отвечают оба адаптера,
#      роутер запоминает ответ Wi-Fi и шлёт плате по Wi-Fi (#5952). В файле arp_ignore=1, arp_announce=2.
#      После установки — `sysctl -p` с этим файлом и сверка действующих значений; если ядро их не
#      приняло, возвращаются прежний файл и прежние значения. Затем плата спрашивает шлюз с основного
#      интерфейса (`ip neigh del` и один ping): по этому запросу роутер переучивает адрес платы сразу.
#  12. Запись первых минут загрузки. host/common/boot-trace/robbox-boot-trace.sh → /usr/local/sbin/robbox-boot-trace,
#      юнит robbox-boot-trace.service → /etc/systemd/system/; затем `systemctl daemon-reload`. Служба раз в секунду
#      до 600-й секунды работы ядра пишет давление по диску, счётчики SD-карты и флаги питания в
#      /var/log/robbox/boot-trace/: холодный старт Vision Pi после пропажи питания идёт 2–7 минут, и медленно уже
#      в initramfs (#4533). При первой установке юнит включается, но не запускается: сработает со следующей
#      загрузки. Позже скрипт его не включает и не выключает. Признак — ядро считает давление (/proc/pressure/io).
#  13. Лишние службы платы. host/<роль>/masked-units.txt — список служб, которые на этой плате не нужны и
#      тормозят холодный старт (#4533; пока только Vision Pi: snapd, ModemManager, udisks2, apport). Ещё не
#      замаскированные — `systemctl mask --now`: маска и остановка, контейнеры не трогаются. Службы, которых на
#      плате нет, пропускаются. Маску скрипт не снимает: убрать строку из списка — снять руками (`unmask`).
#  14. Ключи ssh. host/common/ssh/authorized_keys → /home/ros2/.ssh/authorized_keys: один список на три платы, файл
#      заменяется целиком (#5400). Ставит host/common/ssh/install_authorized_keys.sh: он проверяет список до замены,
#      негодный не ставит, прежний оставляет рядом (authorized_keys.prev). sudo не нужен: файл принадлежит ros2.
#      sshd не перезапускается, открытые сеансы не рвутся. Как добавить или снять ключ — docs/runbooks/ssh-keys.md.
#  15. sudo без пароля. host/common/sudo/robbox-ros2 → /etc/sudoers.d/ (#5400): выкатка получает на плате права root
#      без пароля. До замены файл читает visudo: с ошибкой в /etc/sudoers.d sudo на плате может перестать работать,
#      а поправить её без sudo нечем. Правило видит только root, поэтому и сравнение идёт через sudo.
#  16. Чистое выключение робота. host/common/power/robbox-power-off.path и .service → /etc/systemd/system/; затем
#      `systemctl daemon-reload`. Юнит .path ждёт файл-просьбу /run/robbox/power-off от агента здоровья, .service
#      гасит плату (`systemctl poweroff`): робот выключается словами и сам, когда батарея на исходе (#5396). При
#      первой установке .path включается и сразу запускается. Позже скрипт его не включает и не выключает;
#      изменённый перезапускается, только если он работает.
#  17. Вход только по ключу. host/common/ssh/05-keys-only.conf → /etc/ssh/sshd_config.d/ (#5400): по паролю на плату
#      не зайти. Идёт после шага 14 и только когда список ключей на плате равен чекауту: без ключей на плату было бы
#      не зайти совсем. Проверки, reload и возврат прежнего — как в шаге 7. Пароль с монитора работает как прежде.
#
# Юнит и агента, которых на плате нет, скрипт не ставит: первая установка —
# дело scripts/setup/setup_node.sh. Файл needrestart ставится и тогда, когда его
# на плате ещё нет: это настройка уже установленной программы. Признак «программа
# установлена» — каталог /etc/needrestart/conf.d. Так же ставится срок старта
# containerd (признак — файл юнита containerd.service в каталогах systemd), таймер
# часов (признак — каталог /etc/chrony: скрипт часов спрашивает chrony), починка
# журналов (признак — файл юнита docker.service) и файл sshd (признак — каталог
# /etc/ssh/sshd_config.d и строка Include с ним в /etc/ssh/sshd_config). Настройки
# chrony скрипт меняет, только если файл на плате писал setup_chrony.sh для этой же
# роли: файл, написанный руками или пакетом, остаётся как есть. Правило udev платы датчиков
# обновляется, только если оно на плате уже стоит: первый раз его ставит setup_node.sh. Юнит ровной
# отправки ставится и тогда, когда его на плате ещё нет (признак — программа /usr/sbin/tc). Файл ARP
# ставится, если на плате есть каталог /etc/sysctl.d. Запись загрузки — если ядро платы считает давление
# (/proc/pressure/io). Юниты выключения — всегда. Ключи ssh — если на плате есть каталог /home/ros2. Правило sudo — если есть /etc/sudoers.d;
# первый раз его ставит setup_node.sh или человек с паролем: docs/runbooks/ssh-keys.md, раздел 8.
#
# Параметры:
#   --role <роль>    main | vision | sound
#   --apply          записать (нужен sudo); без него — только показать
#   --root <каталог> корень, под которым лежат /etc и /opt (для тестов)
# Переменные:
#   SYNC_HOST_SUDO   команда повышения прав (по умолчанию sudo)
#
# Коды возврата: 0 — совпадает или приведено; 1 — привести не удалось;
# 2 — неверные параметры.
# ============================================================================

set -uo pipefail

role=""
apply=0
root=""
sudo_cmd="${SYNC_HOST_SUDO-sudo}"
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"

usage() { awk 'NR > 2 && /^# ====/ { exit } NR > 2 { sub(/^# ?/, ""); print }' "${BASH_SOURCE[0]}"; }

while [ "$#" -gt 0 ]; do
    case "$1" in
        --role)
            role="${2:-}"
            shift 2 || { usage >&2; exit 2; }
            ;;
        --apply)
            apply=1
            shift
            ;;
        --root)
            root="${2:-}"
            shift 2 || { usage >&2; exit 2; }
            ;;
        -h | --help)
            usage
            exit 0
            ;;
        *)
            echo "sync_host_files: неизвестный параметр: $1" >&2
            usage >&2
            exit 2
            ;;
    esac
done

case "$role" in
    main | vision | sound) ;;
    *)
        echo "sync_host_files: нужен --role main|vision|sound (получено: '$role')" >&2
        exit 2
        ;;
esac

SYSTEMD_DIR="$root/etc/systemd/system"
AGENT_DIR="$root/opt/rob_box/chuangong/chuangong"
AGENT_SRC="$REPO/host/chuangong"
NEEDRESTART_DIR="$root/etc/needrestart/conf.d"
NEEDRESTART_SRC="$REPO/host/common/needrestart/50-robbox.conf"
CONTAINERD_DROPIN_DIR="$SYSTEMD_DIR/containerd.service.d"
CONTAINERD_DROPIN_SRC="$REPO/host/common/containerd/10-robbox-start-timeout.conf"
CLOCK_SRC="$REPO/host/common/clock"
CLOCK_SCRIPT_DST="$root/usr/local/sbin/robbox-clock-save"
DOCKER_LOG_SRC="$REPO/host/common/docker-logs"
DOCKER_LOG_SCRIPT_DST="$root/usr/local/sbin/robbox-docker-log-repair"
DOCKER_LOG_UNIT="robbox-docker-log-repair.service"
SSHD_CONFIG="$root/etc/ssh/sshd_config"
SSHD_DROPIN_DIR="$root/etc/ssh/sshd_config.d"
SSHD_SRC="$REPO/host/common/ssh"
CHRONY_CONF_DST="$root/etc/chrony/chrony.conf"
CHRONY_SETUP="$REPO/scripts/maintenance/setup_chrony.sh"
CHRONY_MARKER="# managed-by: scripts/maintenance/setup_chrony.sh (ADR-0137)"
SENSOR_HUB_UDEV_SRC="$REPO/host/sound/udev/99-robbox-sensor-hub.rules"
SENSOR_HUB_UDEV_DST="$root/etc/udev/rules.d/99-robbox-sensor-hub.rules"
TCP_PACING_UNIT="robbox-tcp-pacing.service"
TCP_PACING_SRC="$REPO/host/main/net/$TCP_PACING_UNIT"
ARP_SYSCTL_SRC="$REPO/host/common/sysctl/60-robbox-arp.conf"
ARP_SYSCTL_DIR="$root/etc/sysctl.d"
ARP_SYSCTL_DST="$ARP_SYSCTL_DIR/60-robbox-arp.conf"
BOOT_TRACE_SRC="$REPO/host/common/boot-trace"
BOOT_TRACE_SCRIPT_DST="$root/usr/local/sbin/robbox-boot-trace"
BOOT_TRACE_UNIT="robbox-boot-trace.service"
BOOT_TRACE_PSI="$root/proc/pressure/io"
MASKED_UNITS_SRC="$REPO/host/$role/masked-units.txt"
AUTHORIZED_KEYS_SRC="$REPO/host/common/ssh/authorized_keys"
AUTHORIZED_KEYS_INSTALLER="$REPO/host/common/ssh/install_authorized_keys.sh"
AUTHORIZED_KEYS_HOME="$root/home/ros2"
AUTHORIZED_KEYS_DST="$AUTHORIZED_KEYS_HOME/.ssh/authorized_keys"
SUDO_RULE_SRC="$REPO/host/common/sudo/robbox-ros2"
SUDO_RULE_DIR="$root/etc/sudoers.d"
SUDO_RULE_DST="$SUDO_RULE_DIR/robbox-ros2"
POWER_OFF_SRC="$REPO/host/common/power"
POWER_OFF_UNITS=(robbox-power-off.path robbox-power-off.service)

pending=0
synced=0
failed=0

# Пароля у выкатки нет: на плате стоит правило sudo из шага 15 (#5400).
as_root() {
    # shellcheck disable=SC2086  # команда повышения прав из двух слов или пустая (тесты)
    $sudo_cmd "$@"
}

agent_version() { sed -n 's/^AGENT_VERSION *= *"\(.*\)"$/\1/p' "$1/__init__.py" 2> /dev/null; }

# Отпечаток кода агента: имена и содержимое всех *.py каталога, в порядке локали C.
# LC_ALL экспортируется в подоболочке до раскрытия *.py: присваивание перед командой (`LC_ALL=C cmd`)
# на порядок имён не влияет, а при выходе bash возвращает прежнюю локаль и ругается, если её на плате нет
# (деплой 09.12.2026: «setlocale: LC_ALL: cannot change locale (en_US.UTF-8)» по четыре строки на плату).
agent_print() { (cd "$1" 2> /dev/null && export LC_ALL=C && sha256sum -- *.py 2> /dev/null); }

sync_unit() {
    local unit="robbox-$role.service"
    local src="$REPO/host/$role/$unit" dst="$SYSTEMD_DIR/$unit"
    if [ ! -f "$src" ]; then
        echo "= $unit: в чекауте нет host/$role/$unit — пропуск"
        return 0
    fi
    if [ ! -f "$dst" ]; then
        echo "— $unit: на плате не установлен — пропуск (первая установка: scripts/setup/setup_node.sh)"
        return 0
    fi
    if cmp -s "$src" "$dst"; then
        echo "= $unit: совпадает с чекаутом"
        return 0
    fi
    echo "~ $unit: отличается от чекаута"
    diff -u "$dst" "$src" | sed -e '1,2d' -e 's/^/    /'
    if [ "$apply" -ne 1 ]; then
        pending=$((pending + 1))
        return 0
    fi
    if ! as_root install -m 0644 "$src" "$dst"; then
        echo "✗ $unit: установка не удалась" >&2
        return 1
    fi
    if ! as_root systemctl daemon-reload; then
        echo "✗ $unit: файл установлен, но systemctl daemon-reload не удался" >&2
        return 1
    fi
    if ! cmp -s "$src" "$dst"; then
        echo "✗ $unit: после установки файл на плате не равен файлу из чекаута" >&2
        return 1
    fi
    synced=$((synced + 1))
    echo "  установлен $dst, daemon-reload сделан; юнит не перезапускался"
}

agent_differs() {
    local differs="" unit
    if [ "$(agent_print "$AGENT_SRC/chuangong")" != "$(agent_print "$AGENT_DIR")" ]; then
        differs="код"
    fi
    for unit in chuangong.service chuangong.timer; do
        if ! cmp -s "$AGENT_SRC/systemd/$unit" "$SYSTEMD_DIR/$unit"; then
            differs="${differs:+$differs, }$unit"
        fi
    done
    printf '%s' "$differs"
}

sync_agent() {
    local differs
    if [ ! -f "$AGENT_DIR/__init__.py" ]; then
        echo "— агент chuangong: на плате не установлен — пропуск (первая установка: scripts/setup/setup_node.sh)"
        return 0
    fi
    differs="$(agent_differs)"
    if [ -z "$differs" ]; then
        echo "= агент chuangong: совпадает с чекаутом (версия $(agent_version "$AGENT_DIR"))"
        return 0
    fi
    echo "~ агент chuangong: отличается от чекаута ($differs); на плате $(agent_version "$AGENT_DIR"), в чекауте $(agent_version "$AGENT_SRC/chuangong")"
    if [ "$apply" -ne 1 ]; then
        pending=$((pending + 1))
        return 0
    fi
    # Код не подменяется под идущим тиком: python дочитывает модули по ходу работы,
    # и тик на смеси старого и нового кода упал бы или отчитался бы неверно.
    local waited=0
    while [ "$(systemctl is-active chuangong.service 2> /dev/null)" = activating ] && [ "$waited" -lt 60 ]; do
        sleep 3
        waited=$((waited + 3))
    done
    if ! as_root env CHUANGONG_ROOT="$root" bash "$AGENT_SRC/install.sh" --node "$role"; then
        echo "✗ агент chuangong: host/chuangong/install.sh завершился с ошибкой" >&2
        return 1
    fi
    # Работающий таймер держит прежнее расписание, пока его не перезапустят. try-restart
    # перезапускает только активный таймер: выключенный остаётся выключенным.
    if [[ "$differs" == *chuangong.timer* ]] && ! as_root systemctl try-restart chuangong.timer; then
        echo "✗ агент chuangong: chuangong.timer обновлён, но systemctl try-restart не удался" >&2
        return 1
    fi
    differs="$(agent_differs)"
    if [ -n "$differs" ]; then
        echo "✗ агент chuangong: после установки всё ещё отличается от чекаута ($differs)" >&2
        return 1
    fi
    synced=$((synced + 1))
    echo "  агент приведён к чекауту: версия $(agent_version "$AGENT_DIR"); /etc/chuangong/chuangong.env и таймер не менялись"
}

sync_needrestart() {
    local name="needrestart 50-robbox.conf" dst="$NEEDRESTART_DIR/50-robbox.conf"
    if [ ! -f "$NEEDRESTART_SRC" ]; then
        echo "= $name: в чекауте нет host/common/needrestart/50-robbox.conf — пропуск"
        return 0
    fi
    if [ ! -d "$NEEDRESTART_DIR" ]; then
        echo "— $name: needrestart на плате не установлен (нет /etc/needrestart/conf.d) — пропуск"
        return 0
    fi
    if cmp -s "$NEEDRESTART_SRC" "$dst"; then
        echo "= $name: совпадает с чекаутом"
        return 0
    fi
    if [ -f "$dst" ]; then
        echo "~ $name: отличается от чекаута"
        diff -u "$dst" "$NEEDRESTART_SRC" | sed -e '1,2d' -e 's/^/    /'
    else
        echo "~ $name: на плате нет — после обновления библиотек needrestart сам перезапускает службы"
    fi
    if [ "$apply" -ne 1 ]; then
        pending=$((pending + 1))
        return 0
    fi
    if ! as_root install -m 0644 "$NEEDRESTART_SRC" "$dst"; then
        echo "✗ $name: установка не удалась" >&2
        return 1
    fi
    if ! cmp -s "$NEEDRESTART_SRC" "$dst"; then
        echo "✗ $name: после установки файл на плате не равен файлу из чекаута" >&2
        return 1
    fi
    synced=$((synced + 1))
    echo "  установлен $dst; службы не перезапускались"
}

# Служба стоит на плате: её юнит лежит в одном из каталогов systemd.
service_installed() {
    local directory
    for directory in "$root/usr/lib/systemd/system" "$root/lib/systemd/system" "$SYSTEMD_DIR"; do
        if [ -f "$directory/$1" ]; then
            return 0
        fi
    done
    return 1
}

containerd_installed() { service_installed containerd.service; }

sync_containerd_timeout() {
    local name="containerd 10-robbox-start-timeout.conf" dst="$CONTAINERD_DROPIN_DIR/10-robbox-start-timeout.conf"
    if [ ! -f "$CONTAINERD_DROPIN_SRC" ]; then
        echo "= $name: в чекауте нет host/common/containerd/10-robbox-start-timeout.conf — пропуск"
        return 0
    fi
    if ! containerd_installed; then
        echo "— $name: containerd на плате не установлен (нет containerd.service) — пропуск"
        return 0
    fi
    if cmp -s "$CONTAINERD_DROPIN_SRC" "$dst"; then
        echo "= $name: совпадает с чекаутом"
        return 0
    fi
    if [ -f "$dst" ]; then
        echo "~ $name: отличается от чекаута"
        diff -u "$dst" "$CONTAINERD_DROPIN_SRC" | sed -e '1,2d' -e 's/^/    /'
    else
        echo "~ $name: на плате нет — срок старта containerd 90 с, при долгой загрузке docker падает"
    fi
    if [ "$apply" -ne 1 ]; then
        pending=$((pending + 1))
        return 0
    fi
    if ! as_root install -D -m 0644 "$CONTAINERD_DROPIN_SRC" "$dst"; then
        echo "✗ $name: установка не удалась" >&2
        return 1
    fi
    if ! as_root systemctl daemon-reload; then
        echo "✗ $name: файл установлен, но systemctl daemon-reload не удался" >&2
        return 1
    fi
    if ! cmp -s "$CONTAINERD_DROPIN_SRC" "$dst"; then
        echo "✗ $name: после установки файл на плате не равен файлу из чекаута" >&2
        return 1
    fi
    synced=$((synced + 1))
    echo "  установлен $dst, daemon-reload сделан; containerd не перезапускался"
}

# Что из файлов часов не совпадает с чекаутом: скрипт, служба, таймер.
clock_differs() {
    local differs="" unit
    if ! cmp -s "$CLOCK_SRC/robbox-clock-save.sh" "$CLOCK_SCRIPT_DST"; then
        differs="скрипт"
    fi
    for unit in robbox-clock-save.service robbox-clock-save.timer; do
        if ! cmp -s "$CLOCK_SRC/$unit" "$SYSTEMD_DIR/$unit"; then
            differs="${differs:+$differs, }$unit"
        fi
    done
    printf '%s' "$differs"
}

sync_clock_save() {
    local name="часы robbox-clock-save" differs unit first_install=0
    if [ ! -f "$CLOCK_SRC/robbox-clock-save.sh" ]; then
        echo "= $name: в чекауте нет host/common/clock/robbox-clock-save.sh — пропуск"
        return 0
    fi
    if [ ! -d "$root/etc/chrony" ]; then
        echo "— $name: chrony на плате не установлен (нет /etc/chrony) — пропуск"
        return 0
    fi
    differs="$(clock_differs)"
    if [ -z "$differs" ]; then
        echo "= $name: совпадает с чекаутом"
        return 0
    fi
    if [ ! -f "$SYSTEMD_DIR/robbox-clock-save.timer" ]; then
        first_install=1
        echo "~ $name: на плате нет — после обрыва питания плата стартует с часами из прошлого"
    else
        echo "~ $name: отличается от чекаута ($differs)"
    fi
    if [ "$apply" -ne 1 ]; then
        pending=$((pending + 1))
        return 0
    fi
    if ! as_root install -D -m 0755 "$CLOCK_SRC/robbox-clock-save.sh" "$CLOCK_SCRIPT_DST"; then
        echo "✗ $name: установка скрипта не удалась" >&2
        return 1
    fi
    for unit in robbox-clock-save.service robbox-clock-save.timer; do
        if ! as_root install -m 0644 "$CLOCK_SRC/$unit" "$SYSTEMD_DIR/$unit"; then
            echo "✗ $name: установка $unit не удалась" >&2
            return 1
        fi
    done
    if ! as_root systemctl daemon-reload; then
        echo "✗ $name: файлы установлены, но systemctl daemon-reload не удался" >&2
        return 1
    fi
    # Первая установка включает таймер. Позже скрипт его не включает и не выключает: выключенный
    # руками таймер остаётся выключенным. Изменённый таймер перезапускается, только если он работает.
    if [ "$first_install" -eq 1 ]; then
        if ! as_root systemctl enable --now robbox-clock-save.timer; then
            echo "✗ $name: файлы установлены, но таймер не включился" >&2
            return 1
        fi
    elif [[ "$differs" == *robbox-clock-save.timer* ]] && ! as_root systemctl try-restart robbox-clock-save.timer; then
        echo "✗ $name: таймер обновлён, но systemctl try-restart не удался" >&2
        return 1
    fi
    differs="$(clock_differs)"
    if [ -n "$differs" ]; then
        echo "✗ $name: после установки всё ещё отличается от чекаута ($differs)" >&2
        return 1
    fi
    synced=$((synced + 1))
    if [ "$first_install" -eq 1 ]; then
        echo "  установлены $CLOCK_SCRIPT_DST и юниты robbox-clock-save; таймер включён"
    else
        echo "  обновлены $CLOCK_SCRIPT_DST и юниты robbox-clock-save; таймер не включался и не выключался"
    fi
}

# Что из файлов починки журналов не совпадает с чекаутом: скрипт, юнит.
docker_log_repair_differs() {
    local differs=""
    if ! cmp -s "$DOCKER_LOG_SRC/robbox-docker-log-repair.py" "$DOCKER_LOG_SCRIPT_DST"; then
        differs="скрипт"
    fi
    if ! cmp -s "$DOCKER_LOG_SRC/$DOCKER_LOG_UNIT" "$SYSTEMD_DIR/$DOCKER_LOG_UNIT"; then
        differs="${differs:+$differs, }$DOCKER_LOG_UNIT"
    fi
    printf '%s' "$differs"
}

sync_docker_log_repair() {
    local name="журналы robbox-docker-log-repair" differs first_install=0
    if [ ! -f "$DOCKER_LOG_SRC/robbox-docker-log-repair.py" ]; then
        echo "= $name: в чекауте нет host/common/docker-logs/robbox-docker-log-repair.py — пропуск"
        return 0
    fi
    if ! service_installed docker.service; then
        echo "— $name: docker на плате не установлен (нет docker.service) — пропуск"
        return 0
    fi
    differs="$(docker_log_repair_differs)"
    if [ -z "$differs" ]; then
        echo "= $name: совпадает с чекаутом"
        return 0
    fi
    if [ ! -f "$SYSTEMD_DIR/$DOCKER_LOG_UNIT" ]; then
        first_install=1
        echo "~ $name: на плате нет — после обрыва питания docker logs молча показывает журнал только до выключения"
    else
        echo "~ $name: отличается от чекаута ($differs)"
    fi
    if [ "$apply" -ne 1 ]; then
        pending=$((pending + 1))
        return 0
    fi
    if ! as_root install -D -m 0755 "$DOCKER_LOG_SRC/robbox-docker-log-repair.py" "$DOCKER_LOG_SCRIPT_DST"; then
        echo "✗ $name: установка скрипта не удалась" >&2
        return 1
    fi
    if ! as_root install -m 0644 "$DOCKER_LOG_SRC/$DOCKER_LOG_UNIT" "$SYSTEMD_DIR/$DOCKER_LOG_UNIT"; then
        echo "✗ $name: установка $DOCKER_LOG_UNIT не удалась" >&2
        return 1
    fi
    if ! as_root systemctl daemon-reload; then
        echo "✗ $name: файлы установлены, но systemctl daemon-reload не удался" >&2
        return 1
    fi
    # Первая установка включает юнит, но не запускает: он идёт перед стартом docker, а при работающем docker
    # журналы не трогает. Позже скрипт его не включает и не выключает: выключенный руками остаётся выключенным.
    if [ "$first_install" -eq 1 ] && ! as_root systemctl enable "$DOCKER_LOG_UNIT"; then
        echo "✗ $name: файлы установлены, но юнит не включился" >&2
        return 1
    fi
    differs="$(docker_log_repair_differs)"
    if [ -n "$differs" ]; then
        echo "✗ $name: после установки всё ещё отличается от чекаута ($differs)" >&2
        return 1
    fi
    synced=$((synced + 1))
    if [ "$first_install" -eq 1 ]; then
        echo "  установлены $DOCKER_LOG_SCRIPT_DST и $DOCKER_LOG_UNIT; юнит включён, сработает перед следующим стартом docker"
    else
        echo "  обновлены $DOCKER_LOG_SCRIPT_DST и $DOCKER_LOG_UNIT; юнит не включался и не выключался"
    fi
}

# sshd читает каталог sshd_config.d: каталог есть, и sshd_config подключает его строкой Include.
sshd_reads_dropins() {
    [ -d "$SSHD_DROPIN_DIR" ] \
        && grep -Eq '^[[:space:]]*[Ii]nclude[[:space:]]+/etc/ssh/sshd_config\.d/\*\.conf' "$SSHD_CONFIG" 2> /dev/null
}

# Действующее значение настройки: что sshd берёт из всех своих файлов. Для IPQoS sshd слушает последнее
# значение (замер 12.12.2026 на OpenSSH 8.9, 9.2, 9.6 и 10.2), для большинства настроек, и для
# PasswordAuthentication тоже, — первое. Соседний файл или строка в sshd_config перебивает наш файл:
# файл на месте ещё не значит, что действует он.
sshd_effective() { as_root sshd -T -f "$SSHD_CONFIG" 2> /dev/null | sed -n "s/^${1,,} //p" | head -n 1; }

# Отказ после установки файла: каталог sshd_config.d возвращается к состоянию до установки (прежний
# файл или его отсутствие). Файл из чекаута лежит на плате, только если sshd его принял, значение
# действует и работающая служба перечитала настройки. Иначе следующий деплой повторит попытку и
# предупреждение, а не покажет «совпадает».
sshd_undo() {
    local name="$1" dst="$2" previous="$3" reason="$4" restored=0
    if [ -n "$previous" ]; then
        as_root install -m 0644 "$previous" "$dst" && restored=1
        rm -f "$previous"
    else
        as_root rm -f "$dst" && restored=1
    fi
    if [ "$restored" -eq 1 ]; then
        echo "✗ $name: $reason; на плате возвращено прежнее состояние" >&2
    else
        echo "✗ $name: $reason; вернуть прежнее состояние не удалось — до перезагрузки платы проверьте $dst и \`sudo sshd -t\`" >&2
    fi
    return 1
}

# Одна настройка sshd одним файлом: sync_sshd_file <файл> <настройка> <нужное значение> <чем плохо без файла>.
sync_sshd_file() {
    local file="$1" option="$2" wanted="$3" missing="$4"
    local name="sshd $file" src="$SSHD_SRC/$file" dst="$SSHD_DROPIN_DIR/$file"
    local previous="" effective reloaded=0
    if [ ! -f "$src" ]; then
        echo "= $name: в чекауте нет host/common/ssh/$file — пропуск"
        return 0
    fi
    if ! sshd_reads_dropins; then
        echo "— $name: sshd на плате не читает /etc/ssh/sshd_config.d (нет каталога или строки Include) — пропуск"
        return 0
    fi
    if cmp -s "$src" "$dst"; then
        echo "= $name: совпадает с чекаутом"
        return 0
    fi
    if [ -f "$dst" ]; then
        echo "~ $name: отличается от чекаута"
        diff -u "$dst" "$src" | sed -e '1,2d' -e 's/^/    /'
    else
        echo "~ $name: на плате нет — $missing"
    fi
    if [ "$apply" -ne 1 ]; then
        pending=$((pending + 1))
        return 0
    fi
    # Прежний файл сохраняется для возврата. Настройки, которые sshd не принимает, оставлять нельзя:
    # с ними sshd не поднимется после перезагрузки, и на плату будет не зайти.
    if [ -f "$dst" ]; then
        if ! previous="$(mktemp)" || ! cat "$dst" > "$previous"; then
            echo "✗ $name: не удалось сохранить прежний файл для возврата — установка не начата" >&2
            return 1
        fi
    fi
    if ! as_root install -m 0644 "$src" "$dst"; then
        echo "✗ $name: установка не удалась" >&2
        if [ -n "$previous" ]; then
            rm -f "$previous"
        fi
        return 1
    fi
    if ! as_root sshd -t -f "$SSHD_CONFIG"; then
        sshd_undo "$name" "$dst" "$previous" "sshd -t не принял настройки с новым файлом"
        return 1
    fi
    effective="$(sshd_effective "$option")"
    if [ "$effective" != "$wanted" ]; then
        sshd_undo "$name" "$dst" "$previous" \
            "действующее значение $option — «${effective:-не прочитано}», а не «$wanted»: его задаёт другая строка настроек sshd"
        return 1
    fi
    # Работающий sshd берёт файл после reload; открытые сеансы, и сеанс деплоя тоже, reload не рвёт.
    # Неактивная служба прочитает файл при старте.
    if [ "$(systemctl is-active ssh 2> /dev/null)" = active ]; then
        if ! as_root systemctl reload ssh; then
            sshd_undo "$name" "$dst" "$previous" "systemctl reload ssh не удался: работающий sshd читает прежние настройки"
            return 1
        fi
        reloaded=1
    fi
    if [ -n "$previous" ]; then
        rm -f "$previous"
    fi
    synced=$((synced + 1))
    if [ "$reloaded" -eq 1 ]; then
        echo "  установлен $dst; sshd -t принял настройки, действует ${option,,} $wanted, reload сделан; открытые сеансы не рвались"
    else
        echo "  установлен $dst; sshd -t принял настройки, действует ${option,,} $wanted; служба ssh не активна — файл подействует с её старта"
    fi
}

sync_sshd_ipqos() {
    sync_sshd_file 10-ipqos-none.conf IPQoS "none none" \
        "sshd метит ответы классом обслуживания; если точка доступа Wi-Fi такие кадры не доставляет, ssh на плату висит"
}

# Без списка ключей вход по паролю не выключаем: на плату было бы не зайти. Поэтому шаг идёт после списка.
sync_sshd_keys_only() {
    if ! cmp -s "$AUTHORIZED_KEYS_SRC" "$AUTHORIZED_KEYS_DST"; then
        echo "— sshd 05-keys-only.conf: список ключей на плате не равен чекауту — вход по паролю пока остаётся"
        return 0
    fi
    sync_sshd_file 05-keys-only.conf PasswordAuthentication no \
        "плата пускает по паролю, а он есть в истории открытого репозитория"
}

# Настройки chrony, какими setup_chrony.sh пишет их для роли платы. Адрес сервера времени (клиент)
# и сеть `allow` (Main Pi) берутся из файла на плате: их задают при установке, деплой их не меняет.
chrony_expected_conf() {
    local server subnet
    server="$(awk '$1 == "server" { print $2; exit }' "$CHRONY_CONF_DST" 2> /dev/null)"
    subnet="$(awk '$1 == "allow" { print $2; exit }' "$CHRONY_CONF_DST" 2> /dev/null)"
    if [ -n "$subnet" ]; then
        export ROBBOX_ALLOW_SUBNET="$subnet"
    fi
    if [ -n "$server" ]; then
        bash "$CHRONY_SETUP" --print-config --role "$role" --server "$server"
    else
        bash "$CHRONY_SETUP" --print-config --role "$role"
    fi
}

# Отказ после установки настроек chrony: прежний файл возвращается, chrony стартует с ним.
# Здесь `restart`, а не `try-restart`: после неудачного старта служба уже не работает.
chrony_conf_undo() {
    local name="$1" previous="$2" reason="$3" restored=0
    if as_root install -m 0644 "$previous" "$CHRONY_CONF_DST" && as_root systemctl restart chrony; then
        restored=1
    fi
    rm -f "$previous"
    if [ "$restored" -eq 1 ]; then
        echo "✗ $name: $reason; прежний файл возвращён, chrony стартовал с ним" >&2
    else
        echo "✗ $name: $reason; вернуть прежний файл или запустить chrony не удалось — проверьте $CHRONY_CONF_DST и \`systemctl status chrony\`: без chrony часы платы расходятся с Main Pi" >&2
    fi
    return 1
}

sync_chrony_conf() {
    local name="настройки chrony" file_role expected="" previous="" restarted=0
    if [ ! -f "$CHRONY_SETUP" ]; then
        echo "= $name: в чекауте нет scripts/maintenance/setup_chrony.sh — пропуск"
        return 0
    fi
    if [ ! -f "$CHRONY_CONF_DST" ]; then
        echo "— $name: на плате нет /etc/chrony/chrony.conf — пропуск"
        return 0
    fi
    if ! grep -qxF -- "$CHRONY_MARKER" "$CHRONY_CONF_DST"; then
        echo "— $name: /etc/chrony/chrony.conf писал не setup_chrony.sh (нет его маркера) — пропуск"
        return 0
    fi
    file_role="$(sed -n 's/^# role: //p' "$CHRONY_CONF_DST" | head -n 1)"
    if [ "$file_role" != "$role" ]; then
        echo "✗ $name: файл на плате написан для роли «${file_role:-не указана}», а плата — $role; файл не тронут" >&2
        return 1
    fi
    if ! expected="$(mktemp)" || ! (chrony_expected_conf) > "$expected" || [ ! -s "$expected" ]; then
        echo "✗ $name: setup_chrony.sh --print-config не дал настроек для роли $role" >&2
        rm -f "$expected"
        return 1
    fi
    if cmp -s "$expected" "$CHRONY_CONF_DST"; then
        echo "= $name: совпадает с чекаутом"
        rm -f "$expected"
        return 0
    fi
    echo "~ $name: отличается от чекаута"
    diff -u "$CHRONY_CONF_DST" "$expected" | sed -e '1,2d' -e 's/^/    /'
    if [ "$apply" -ne 1 ]; then
        pending=$((pending + 1))
        rm -f "$expected"
        return 0
    fi
    # Прежний файл сохраняется для возврата: с настройками, которые chronyd не принял, служба не
    # стартует, и часы платы уходят от Main Pi.
    if ! previous="$(mktemp)" || ! cat "$CHRONY_CONF_DST" > "$previous"; then
        echo "✗ $name: не удалось сохранить прежний файл для возврата — установка не начата" >&2
        rm -f "$expected" "$previous"
        return 1
    fi
    if ! as_root install -m 0644 "$expected" "$CHRONY_CONF_DST"; then
        echo "✗ $name: установка не удалась" >&2
        rm -f "$expected" "$previous"
        return 1
    fi
    rm -f "$expected"
    # chronyd читает настройки только при старте. Работающая служба перезапускается; остановленная
    # остаётся остановленной и прочитает файл при своём старте.
    if [ "$(systemctl is-active chrony 2> /dev/null)" = active ]; then
        if ! as_root systemctl restart chrony; then
            chrony_conf_undo "$name" "$previous" "chrony с новыми настройками не стартовал"
            return 1
        fi
        restarted=1
    fi
    rm -f "$previous"
    synced=$((synced + 1))
    if [ "$restarted" -eq 1 ]; then
        echo "  установлен $CHRONY_CONF_DST; chrony перезапущен и сверяет часы заново"
    else
        echo "  установлен $CHRONY_CONF_DST; служба chrony не активна — файл подействует с её старта"
    fi
}

sync_sensor_hub_udev() {
    local name="udev 99-robbox-sensor-hub.rules"
    if [ "$role" != sound ]; then
        return 0   # плата датчиков подключается к Sound Pi; на других платах правила нет и быть не должно
    fi
    if [ ! -f "$SENSOR_HUB_UDEV_SRC" ]; then
        echo "= $name: в чекауте нет host/sound/udev/99-robbox-sensor-hub.rules — пропуск"
        return 0
    fi
    if [ ! -f "$SENSOR_HUB_UDEV_DST" ]; then
        echo "— $name: на плате не установлено — пропуск (первая установка: scripts/setup/setup_node.sh)"
        return 0
    fi
    if cmp -s "$SENSOR_HUB_UDEV_SRC" "$SENSOR_HUB_UDEV_DST"; then
        echo "= $name: совпадает с чекаутом"
        return 0
    fi
    echo "~ $name: отличается от чекаута"
    diff -u "$SENSOR_HUB_UDEV_DST" "$SENSOR_HUB_UDEV_SRC" | sed -e '1,2d' -e 's/^/    /'
    if [ "$apply" -ne 1 ]; then
        pending=$((pending + 1))
        return 0
    fi
    if ! as_root install -m 0644 "$SENSOR_HUB_UDEV_SRC" "$SENSOR_HUB_UDEV_DST"; then
        echo "✗ $name: установка не удалась" >&2
        return 1
    fi
    if ! cmp -s "$SENSOR_HUB_UDEV_SRC" "$SENSOR_HUB_UDEV_DST"; then
        echo "✗ $name: после установки файл на плате не равен файлу из чекаута" >&2
        return 1
    fi
    if ! as_root udevadm control --reload-rules; then
        echo "✗ $name: файл установлен, но udevadm control --reload-rules не удался — правило подействует после перезагрузки" >&2
        return 1
    fi
    # Уже подключённой плате имя даёт повторный проход по устройствам; без него — только перетыкание.
    if ! as_root udevadm trigger --subsystem-match=tty; then
        echo "✗ $name: правила перечитаны, но udevadm trigger не удался — подключённая плата получит имя после перетыкания" >&2
        return 1
    fi
    synced=$((synced + 1))
    echo "  установлен $SENSOR_HUB_UDEV_DST; udev перечитал правила, последовательные устройства пройдены заново"
}

sync_tcp_pacing() {
    local name="ровная отправка $TCP_PACING_UNIT" dst="$SYSTEMD_DIR/$TCP_PACING_UNIT" first_install=0
    if [ "$role" != main ]; then
        return 0   # замер сделан на Main Pi: с неё идёт поток шлюза площадки; на других платах юнита нет
    fi
    if [ ! -f "$TCP_PACING_SRC" ]; then
        echo "= $name: в чекауте нет host/main/net/$TCP_PACING_UNIT — пропуск"
        return 0
    fi
    if [ ! -x "$root/usr/sbin/tc" ]; then
        echo "— $name: на плате нет /usr/sbin/tc (пакет iproute2) — пропуск"
        return 0
    fi
    if cmp -s "$TCP_PACING_SRC" "$dst"; then
        echo "= $name: совпадает с чекаутом"
        return 0
    fi
    if [ ! -f "$dst" ]; then
        first_install=1
        echo "~ $name: на плате нет — TCP уходит с платы пачками, и роутер робота роняет их хвосты"
    else
        echo "~ $name: отличается от чекаута"
        diff -u "$dst" "$TCP_PACING_SRC" | sed -e '1,2d' -e 's/^/    /'
    fi
    if [ "$apply" -ne 1 ]; then
        pending=$((pending + 1))
        return 0
    fi
    if ! as_root install -m 0644 "$TCP_PACING_SRC" "$dst"; then
        echo "✗ $name: установка не удалась" >&2
        return 1
    fi
    if ! as_root systemctl daemon-reload; then
        echo "✗ $name: файл установлен, но systemctl daemon-reload не удался" >&2
        return 1
    fi
    if ! cmp -s "$TCP_PACING_SRC" "$dst"; then
        echo "✗ $name: после установки файл на плате не равен файлу из чекаута" >&2
        return 1
    fi
    # Первая установка включает юнит и запускает его: fq встаёт на eth0 сразу, соединения не рвутся. Позже
    # скрипт его не включает и не выключает: выключенный руками остаётся выключенным. Изменённый юнит
    # перезапускается, только если он работает.
    if [ "$first_install" -eq 1 ]; then
        if ! as_root systemctl enable --now "$TCP_PACING_UNIT"; then
            echo "✗ $name: юнит установлен, но не включился — ровной отправки нет, пока его не запустят" >&2
            return 1
        fi
    elif ! as_root systemctl try-restart "$TCP_PACING_UNIT"; then
        echo "✗ $name: юнит обновлён, но systemctl try-restart не удался — действует прежняя команда юнита" >&2
        return 1
    fi
    synced=$((synced + 1))
    if [ "$first_install" -eq 1 ]; then
        echo "  установлен $dst; юнит включён и запущен: на eth0 дисциплина очереди fq"
    else
        echo "  обновлён $dst; юнит не включался и не выключался"
    fi
}

# Действующее значение настройки ARP ядра платы (net.ipv4.conf.all.<имя>).
arp_sysctl_value() { sysctl -n "net.ipv4.conf.all.$1" 2> /dev/null; }

# Отказ после установки файла ARP: возвращаются прежний файл (или файла снова нет) и прежние значения ядра.
arp_sysctl_undo() {
    local name="$1" previous="$2" old_ignore="$3" old_announce="$4" reason="$5"
    if [ -n "$previous" ]; then
        as_root install -m 0644 "$previous" "$ARP_SYSCTL_DST"
        rm -f "$previous"
    else
        as_root rm -f "$ARP_SYSCTL_DST"
    fi
    if [ -n "$old_ignore" ] && [ -n "$old_announce" ]; then
        as_root sysctl -w "net.ipv4.conf.all.arp_ignore=$old_ignore" "net.ipv4.conf.all.arp_announce=$old_announce" \
            > /dev/null
    fi
    echo "✗ $name: $reason; прежний файл и прежние значения ядра возвращены" >&2
}

# Роутер помнит адрес платы за Wi-Fi до своей проверки. Плата сама спрашивает шлюз с основного интерфейса
# (маршрут по умолчанию с наименьшей метрикой): с arp_announce=2 в запросе стоит адрес этого интерфейса, и роутер
# переучивает запись сразу. Не вышло — роутер переучит её при своей проверке; плата работает и так.
arp_relearn() {
    local gateway="" device=""
    read -r gateway device < <(ip -4 route show default 2> /dev/null | awk '
        $2 == "via" && $4 == "dev" {
            metric = 0
            for (i = 1; i < NF; i++) if ($i == "metric") metric = $(i + 1)
            print metric, $3, $5
        }' | sort -n | awk '{ print $2, $3; exit }')
    if [ -z "$gateway" ] || [ -z "$device" ]; then
        echo "  маршрута по умолчанию нет — роутер переучит адрес платы при своей проверке"
        return 0
    fi
    as_root ip neigh del "$gateway" dev "$device" > /dev/null 2>&1 || true
    if ping -c 1 -W 2 -I "$device" "$gateway" > /dev/null 2>&1; then
        echo "  плата спросила шлюз $gateway с $device — роутер переучивает её адрес на этот адаптер"
    else
        echo "  шлюз $gateway не ответил на ping с $device — роутер переучит адрес платы при своей проверке"
    fi
}

sync_arp_sysctl() {
    local name="ARP одним адаптером 60-robbox-arp.conf" previous="" old_ignore="" old_announce="" ignore announce
    if [ ! -f "$ARP_SYSCTL_SRC" ]; then
        echo "= $name: в чекауте нет host/common/sysctl/60-robbox-arp.conf — пропуск"
        return 0
    fi
    if [ ! -d "$ARP_SYSCTL_DIR" ]; then
        echo "— $name: на плате нет /etc/sysctl.d — пропуск"
        return 0
    fi
    if cmp -s "$ARP_SYSCTL_SRC" "$ARP_SYSCTL_DST"; then
        echo "= $name: совпадает с чекаутом"
        return 0
    fi
    if [ ! -f "$ARP_SYSCTL_DST" ]; then
        echo "~ $name: на плате нет — на ARP-запрос роутера отвечают и провод, и Wi-Fi платы; роутер шлёт плате по Wi-Fi"
    else
        echo "~ $name: отличается от чекаута"
        diff -u "$ARP_SYSCTL_DST" "$ARP_SYSCTL_SRC" | sed -e '1,2d' -e 's/^/    /'
    fi
    if [ "$apply" -ne 1 ]; then
        pending=$((pending + 1))
        return 0
    fi
    old_ignore="$(arp_sysctl_value arp_ignore)"
    old_announce="$(arp_sysctl_value arp_announce)"
    if [ -f "$ARP_SYSCTL_DST" ]; then
        previous="$(mktemp)" && cp "$ARP_SYSCTL_DST" "$previous"
    fi
    if ! as_root install -m 0644 "$ARP_SYSCTL_SRC" "$ARP_SYSCTL_DST"; then
        echo "✗ $name: установка не удалась" >&2
        rm -f "$previous"
        return 1
    fi
    if ! as_root sysctl -p "$ARP_SYSCTL_DST" > /dev/null; then
        arp_sysctl_undo "$name" "$previous" "$old_ignore" "$old_announce" "sysctl -p не применил файл"
        return 1
    fi
    ignore="$(arp_sysctl_value arp_ignore)"
    announce="$(arp_sysctl_value arp_announce)"
    if [ "$ignore" != 1 ] || [ "$announce" != 2 ]; then
        arp_sysctl_undo "$name" "$previous" "$old_ignore" "$old_announce" \
            "после sysctl -p действуют arp_ignore=${ignore:-?}, arp_announce=${announce:-?}, а не 1 и 2"
        return 1
    fi
    rm -f "$previous"
    synced=$((synced + 1))
    echo "  установлен $ARP_SYSCTL_DST; действуют arp_ignore=1, arp_announce=2 (было ${old_ignore:-?} и ${old_announce:-?})"
    arp_relearn
}


# Что из файлов записи загрузки не совпадает с чекаутом: скрипт, юнит.
boot_trace_differs() {
    local differs=""
    if ! cmp -s "$BOOT_TRACE_SRC/robbox-boot-trace.sh" "$BOOT_TRACE_SCRIPT_DST"; then
        differs="скрипт"
    fi
    if ! cmp -s "$BOOT_TRACE_SRC/$BOOT_TRACE_UNIT" "$SYSTEMD_DIR/$BOOT_TRACE_UNIT"; then
        differs="${differs:+$differs, }$BOOT_TRACE_UNIT"
    fi
    printf '%s' "$differs"
}

sync_boot_trace() {
    local name="запись загрузки robbox-boot-trace" differs first_install=0
    if [ ! -f "$BOOT_TRACE_SRC/robbox-boot-trace.sh" ]; then
        echo "= $name: в чекауте нет host/common/boot-trace/robbox-boot-trace.sh — пропуск"
        return 0
    fi
    if [ ! -f "$BOOT_TRACE_PSI" ]; then
        echo "— $name: ядро не считает давление (нет /proc/pressure/io) — пропуск"
        return 0
    fi
    differs="$(boot_trace_differs)"
    if [ -z "$differs" ]; then
        echo "= $name: совпадает с чекаутом"
        return 0
    fi
    if [ ! -f "$SYSTEMD_DIR/$BOOT_TRACE_UNIT" ]; then
        first_install=1
        echo "~ $name: на плате нет — чем занят диск в первые минуты холодного старта, не видно (#4533)"
    else
        echo "~ $name: отличается от чекаута ($differs)"
    fi
    if [ "$apply" -ne 1 ]; then
        pending=$((pending + 1))
        return 0
    fi
    if ! as_root install -D -m 0755 "$BOOT_TRACE_SRC/robbox-boot-trace.sh" "$BOOT_TRACE_SCRIPT_DST"; then
        echo "✗ $name: установка скрипта не удалась" >&2
        return 1
    fi
    if ! as_root install -m 0644 "$BOOT_TRACE_SRC/$BOOT_TRACE_UNIT" "$SYSTEMD_DIR/$BOOT_TRACE_UNIT"; then
        echo "✗ $name: установка $BOOT_TRACE_UNIT не удалась" >&2
        return 1
    fi
    if ! as_root systemctl daemon-reload; then
        echo "✗ $name: файлы установлены, но systemctl daemon-reload не удался" >&2
        return 1
    fi
    # Первая установка включает юнит, но не запускает: запись нужна с начала загрузки, а сейчас плата давно
    # работает. Позже скрипт его не включает и не выключает: выключенный руками остаётся выключенным.
    if [ "$first_install" -eq 1 ] && ! as_root systemctl enable "$BOOT_TRACE_UNIT"; then
        echo "✗ $name: файлы установлены, но юнит не включился" >&2
        return 1
    fi
    differs="$(boot_trace_differs)"
    if [ -n "$differs" ]; then
        echo "✗ $name: после установки всё ещё отличается от чекаута ($differs)" >&2
        return 1
    fi
    synced=$((synced + 1))
    if [ "$first_install" -eq 1 ]; then
        echo "  установлены $BOOT_TRACE_SCRIPT_DST и $BOOT_TRACE_UNIT; юнит включён, запишет следующую загрузку"
    else
        echo "  обновлены $BOOT_TRACE_SCRIPT_DST и $BOOT_TRACE_UNIT; юнит не включался и не выключался"
    fi
}

# Имена служб из списка роли: без комментариев и пустых строк.
masked_units_wanted() {
    sed -e 's/#.*//' "$MASKED_UNITS_SRC" | awk 'NF {print $1}'
}

# Маска — ссылка на /dev/null в /etc/systemd/system (так её ставит `systemctl mask`).
unit_masked() { [ "$(readlink "$SYSTEMD_DIR/$1" 2> /dev/null)" = "/dev/null" ]; }

# Служба на плате есть: файл юнита в каталогах systemd (сама маска не в счёт).
unit_present() {
    local dir
    for dir in "$root/usr/lib/systemd/system" "$root/lib/systemd/system" "$SYSTEMD_DIR"; do
        if [ -e "$dir/$1" ] && [ "$(readlink "$dir/$1" 2> /dev/null)" != "/dev/null" ]; then
            return 0
        fi
    done
    return 1
}

sync_masked_units() {
    local name="лишние службы платы" unit masked=0
    local -a todo=()
    if [ ! -f "$MASKED_UNITS_SRC" ]; then
        echo "= $name: в чекауте нет host/$role/masked-units.txt — пропуск"
        return 0
    fi
    while read -r unit; do
        if unit_masked "$unit"; then
            masked=$((masked + 1))
        elif unit_present "$unit"; then
            todo+=("$unit")
        fi
    done < <(masked_units_wanted)
    if [ "${#todo[@]}" -eq 0 ]; then
        if [ "$masked" -eq 0 ]; then
            echo "= $name: служб из host/$role/masked-units.txt на плате нет"
        else
            echo "= $name: замаскированы ($masked, host/$role/masked-units.txt)"
        fi
        return 0
    fi
    echo "~ $name: не замаскированы ${todo[*]} — на плате не нужны и тормозят холодный старт (#4533)"
    if [ "$apply" -ne 1 ]; then
        pending=$((pending + 1))
        return 0
    fi
    if ! as_root systemctl mask --now "${todo[@]}"; then
        echo "✗ $name: systemctl mask --now не удался" >&2
        return 1
    fi
    for unit in "${todo[@]}"; do
        if ! unit_masked "$unit"; then
            echo "✗ $name: $unit после маскировки не замаскирован" >&2
            return 1
        fi
    done
    synced=$((synced + 1))
    echo "  замаскированы и остановлены: ${todo[*]}; контейнеры не трогались"
}

# as_root здесь не нужен и вреден: файл, записанный от root, sshd у ros2 не прочитает.
sync_authorized_keys() {
    local name="ключи ssh authorized_keys"
    local -a install=(bash "$AUTHORIZED_KEYS_INSTALLER" --src "$AUTHORIZED_KEYS_SRC" --dst "$AUTHORIZED_KEYS_DST")
    if [ ! -f "$AUTHORIZED_KEYS_SRC" ]; then
        echo "= $name: в чекауте нет host/common/ssh/authorized_keys — пропуск"
        return 0
    fi
    if [ ! -d "$AUTHORIZED_KEYS_HOME" ]; then
        echo "— $name: на плате нет /home/ros2 — пропуск"
        return 0
    fi
    if cmp -s "$AUTHORIZED_KEYS_SRC" "$AUTHORIZED_KEYS_DST"; then
        echo "= $name: совпадает с чекаутом"
        return 0
    fi
    if [ -f "$AUTHORIZED_KEYS_DST" ]; then
        echo "~ $name: отличается от чекаута"
    else
        echo "~ $name: на плате списка нет"
    fi
    if [ "$apply" -ne 1 ]; then
        if ! "${install[@]}" --show; then
            echo "✗ $name: этот список на плату не встанет" >&2
            return 1
        fi
        pending=$((pending + 1))
        return 0
    fi
    if ! "${install[@]}"; then
        echo "✗ $name: установка не удалась" >&2
        return 1
    fi
    if ! cmp -s "$AUTHORIZED_KEYS_SRC" "$AUTHORIZED_KEYS_DST"; then
        echo "✗ $name: после установки файл на плате не равен файлу из чекаута" >&2
        return 1
    fi
    synced=$((synced + 1))
}

sync_sudo_rule() {
    local name="правило sudo robbox-ros2"
    if [ ! -f "$SUDO_RULE_SRC" ]; then
        echo "= $name: в чекауте нет host/common/sudo/robbox-ros2 — пропуск"
        return 0
    fi
    if [ ! -d "$SUDO_RULE_DIR" ]; then
        echo "— $name: на плате нет /etc/sudoers.d — пропуск"
        return 0
    fi
    if as_root cmp -s "$SUDO_RULE_SRC" "$SUDO_RULE_DST"; then
        echo "= $name: совпадает с чекаутом"
        return 0
    fi
    echo "~ $name: на плате не установлено или отличается от чекаута"
    if [ "$apply" -ne 1 ]; then
        pending=$((pending + 1))
        return 0
    fi
    if ! as_root visudo -cf "$SUDO_RULE_SRC" > /dev/null; then
        echo "✗ $name: visudo не принял файл из чекаута — на плате прежнее" >&2
        return 1
    fi
    if ! as_root install -m 0440 "$SUDO_RULE_SRC" "$SUDO_RULE_DST"; then
        echo "✗ $name: установка не удалась" >&2
        return 1
    fi
    synced=$((synced + 1))
    echo "  установлено $SUDO_RULE_DST: sudo у ros2 не спрашивает пароль"
}

# Какие юниты выключения не совпадают с чекаутом.
power_off_differs() {
    local differs="" unit
    for unit in "${POWER_OFF_UNITS[@]}"; do
        if ! cmp -s "$POWER_OFF_SRC/$unit" "$SYSTEMD_DIR/$unit"; then
            differs="${differs:+$differs, }$unit"
        fi
    done
    printf '%s' "$differs"
}

sync_power_off() {
    local name="чистое выключение robbox-power-off" differs first_install=0 unit
    if [ ! -f "$POWER_OFF_SRC/robbox-power-off.path" ]; then
        echo "= $name: в чекауте нет host/common/power/robbox-power-off.path — пропуск"
        return 0
    fi
    differs="$(power_off_differs)"
    if [ -z "$differs" ]; then
        echo "= $name: совпадает с чекаутом"
        return 0
    fi
    if [ ! -f "$SYSTEMD_DIR/robbox-power-off.path" ]; then
        first_install=1
        echo "~ $name: на плате нет — по просьбе робота она не погаснет, только от пропажи питания"
    else
        echo "~ $name: отличается от чекаута ($differs)"
    fi
    if [ "$apply" -ne 1 ]; then
        pending=$((pending + 1))
        return 0
    fi
    for unit in "${POWER_OFF_UNITS[@]}"; do
        if ! as_root install -m 0644 "$POWER_OFF_SRC/$unit" "$SYSTEMD_DIR/$unit"; then
            echo "✗ $name: установка $unit не удалась" >&2
            return 1
        fi
    done
    if ! as_root systemctl daemon-reload; then
        echo "✗ $name: файлы установлены, но systemctl daemon-reload не удался" >&2
        return 1
    fi
    if [ "$first_install" -eq 1 ]; then
        if ! as_root systemctl enable --now robbox-power-off.path; then
            echo "✗ $name: файлы установлены, но robbox-power-off.path не запустился" >&2
            return 1
        fi
        echo "  установлены ${POWER_OFF_UNITS[*]}; robbox-power-off.path включён и ждёт просьбы робота"
    elif ! as_root systemctl try-restart robbox-power-off.path; then
        echo "✗ $name: файлы обновлены, но systemctl try-restart не удался" >&2
        return 1
    else
        echo "  обновлены ${POWER_OFF_UNITS[*]}; robbox-power-off.path не включался и не выключался"
    fi
    synced=$((synced + 1))
}

sync_unit || failed=$((failed + 1))
sync_agent || failed=$((failed + 1))
sync_needrestart || failed=$((failed + 1))
sync_containerd_timeout || failed=$((failed + 1))
sync_clock_save || failed=$((failed + 1))
sync_docker_log_repair || failed=$((failed + 1))
sync_sshd_ipqos || failed=$((failed + 1))
sync_chrony_conf || failed=$((failed + 1))
sync_sensor_hub_udev || failed=$((failed + 1))
sync_tcp_pacing || failed=$((failed + 1))
sync_arp_sysctl || failed=$((failed + 1))
sync_boot_trace || failed=$((failed + 1))
sync_masked_units || failed=$((failed + 1))
sync_authorized_keys || failed=$((failed + 1))
sync_sshd_keys_only || failed=$((failed + 1))
sync_sudo_rule || failed=$((failed + 1))
sync_power_off || failed=$((failed + 1))

if [ "$failed" -ne 0 ]; then
    echo "sync_host_files: не удалось привести к чекауту: $failed из 17. Плата работает на прежних файлах" >&2
    exit 1
fi
if [ "$pending" -ne 0 ]; then
    echo "sync_host_files: это показ. Расхождений: $pending. Привести к чекауту — тот же вызов с --apply"
elif [ "$synced" -ne 0 ]; then
    echo "sync_host_files: приведено к чекауту: $synced"
else
    echo "sync_host_files: расхождений нет"
fi
