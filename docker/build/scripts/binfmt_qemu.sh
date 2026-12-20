#!/usr/bin/env bash
# ============================================================================
# binfmt_qemu.sh — обработчик arm64 сборочной машины: QEMU из закреплённого образа (issue #6302).
#
# Зачем. Сборочная машина — x86_64, образы плат — arm64. Команды RUN при сборке идут под эмуляцией QEMU,
# которую ядро подключает через binfmt_misc. Пакет qemu-user-static из Ubuntu 22.04 — это QEMU 6.2. Образы
# ROS 2 Lyrical стоят на Ubuntu 26.04, и её GNU tar 1.35 под QEMU 6.2 не распаковывает архив с каталогами:
#   tar: ...: Cannot mkdir: Function not implemented
# 19.12.2026 так упала сборка ceiling-camera из feature/lyrical. С QEMU 10.2.3 распаковка работает, образы
# Humble собираются как прежде.
#
# Регистрация в binfmt_misc живёт до перезагрузки: при загрузке служба binfmt-support возвращает пакетный
# QEMU 6.2. Поэтому `ensure` стоит в cron сборочной машины:
#   @reboot bash $HOME/rob_box_project/docker/build/scripts/binfmt_qemu.sh ensure >> $HOME/robbox_binfmt_qemu.log 2>&1
#
# Команды:
#   status    какой обработчик стоит и какой версии
#   install   поставить QEMU из закреплённого образа
#   ensure    дождаться docker и поставить, если стоит не закреплённый; закреплённый уже стоит — ничего не делает
#   rollback  вернуть пакетный qemu-user-static
#
# install и rollback на секунды снимают обработчик: новая команда arm64 в это время получит «exec format
# error». Запускайте их, когда на раннерах машины нет сборок. sudo не нужен: регистрацию выполняет
# привилегированный контейнер.
#
# Версию работающего обработчика называет сам QEMU: с переменной QEMU_VERSION=1 он печатает версию вместо
# запуска программы. Для вопроса нужен локальный arm64-образ; берётся база из реестра машины.
#
# Переменные (для тестов):
#   ROBBOX_DOCKER                команда docker
#   ROBBOX_BINFMT_DIR            каталог binfmt_misc (по умолчанию /proc/sys/fs/binfmt_misc)
#   ROBBOX_BINFMT_ARCH           архитектура машины (по умолчанию uname -m)
#   ROBBOX_BINFMT_PROBE_IMAGES   arm64-образы для вопроса о версии, через пробел; берётся первый локальный
#   ROBBOX_BINFMT_PACKAGED       интерпретатор пакета qemu-user-static
#   ROBBOX_BINFMT_WAIT_SECONDS   сколько `ensure` ждёт docker (по умолчанию 600)
#   ROBBOX_BINFMT_POLL_SECONDS   шаг ожидания (по умолчанию 5)
#
# Коды возврата: 0 — команда выполнена (у status: стоит закреплённый обработчик или машина сама arm64);
# 1 — команда не удалась; 2 — неверный вызов; у status ещё 3 — стоит другой обработчик, 4 — обработчика нет.
# ============================================================================

set -uo pipefail

# tonistiigi/binfmt, тег qemu-v10.2.3. Закреплён по digest: тег образа можно перевесить, digest — нет.
BINFMT_IMAGE="tonistiigi/binfmt@sha256:400a4873b838d1b89194d982c45e5fb3cda4593fbfd7e08a02e76b03b21166f0"
BINFMT_QEMU_VERSION="10.2.3"
# Так регистрирует себя tonistiigi/binfmt.
PINNED_INTERPRETER="/usr/bin/qemu-aarch64"
# Образ для отката: нужен только sh и право записи в binfmt_misc.
ROLLBACK_IMAGE="alpine:3.20"

docker_cmd="${ROBBOX_DOCKER:-docker}"
binfmt_dir="${ROBBOX_BINFMT_DIR:-/proc/sys/fs/binfmt_misc}"
handler="${binfmt_dir}/qemu-aarch64"
packaged_interpreter="${ROBBOX_BINFMT_PACKAGED:-/usr/libexec/qemu-binfmt/aarch64-binfmt-P}"
default_probe_images="localhost:5000/krikz/rob_box_base:ros2-zenoh-lyrical"
default_probe_images="$default_probe_images localhost:5000/krikz/rob_box_base:ros2-zenoh-humble"
probe_images="${ROBBOX_BINFMT_PROBE_IMAGES:-$default_probe_images}"
wait_seconds="${ROBBOX_BINFMT_WAIT_SECONDS:-600}"
poll_seconds="${ROBBOX_BINFMT_POLL_SECONDS:-5}"

log() {
    echo "$(date -u +%Y-%m-%dT%H:%M:%SZ) binfmt_qemu: $*"
}

machine_is_arm64() {
    case "${ROBBOX_BINFMT_ARCH:-$(uname -m)}" in
        aarch64 | arm64) return 0 ;;
        *) return 1 ;;
    esac
}

handler_field() {
    # Поле из файла обработчика: `interpreter <путь>` или `flags: <буквы>`.
    sed -n "s/^$1:\{0,1\} //p" "$handler" 2> /dev/null | head -1
}

registered_version() {
    # Версия работающего обработчика, например 10.2.3. `none` — нет локального arm64-образа, спросить не у кого.
    # `unknown` — образ есть, но QEMU версию не назвал.
    local image version
    for image in $probe_images; do
        "$docker_cmd" image inspect "$image" > /dev/null 2>&1 || continue
        version="$(
            "$docker_cmd" run --rm --platform linux/arm64 -e QEMU_VERSION=1 --entrypoint /bin/true "$image" \
                2> /dev/null | sed -n 's/^qemu-aarch64 version \([0-9][0-9.]*\).*/\1/p' | head -1
        )"
        echo "${version:-unknown}"
        return 0
    done
    echo none
}

handler_status() {
    # Печатает состояние одной строкой. Код: 0 — закреплённый, 3 — другой, 4 — обработчика нет.
    local interpreter flags version
    if machine_is_arm64; then
        log "машина сама arm64: обработчик не нужен"
        return 0
    fi
    if [ ! -e "$handler" ]; then
        log "обработчика arm64 нет ($handler): сборки arm64 упадут с «exec format error»"
        return 4
    fi
    interpreter="$(handler_field interpreter)"
    flags="$(handler_field flags)"
    if [ "$interpreter" = "$packaged_interpreter" ]; then
        log "стоит пакетный qemu-user-static ($interpreter, флаги $flags): образы Lyrical под ним не соберутся"
        return 3
    fi
    if [ "$interpreter" != "$PINNED_INTERPRETER" ]; then
        log "стоит чужой обработчик ($interpreter, флаги $flags)"
        return 3
    fi
    case "$flags" in
        *F*) ;;
        *)
            log "обработчик $interpreter без флага F (флаги $flags): в контейнерах сборки он не сработает"
            return 3
            ;;
    esac
    version="$(registered_version)"
    case "$version" in
        "$BINFMT_QEMU_VERSION")
            log "стоит закреплённый QEMU $version ($interpreter, флаги $flags)"
            return 0
            ;;
        none)
            log "стоит обработчик из образа binfmt ($interpreter, флаги $flags);" \
                "версию не проверил: нет локального arm64-образа"
            return 0
            ;;
        unknown)
            log "стоит обработчик из образа binfmt ($interpreter, флаги $flags), но QEMU версию не назвал"
            return 3
            ;;
        *)
            log "стоит QEMU $version, закреплён $BINFMT_QEMU_VERSION ($interpreter, флаги $flags)"
            return 3
            ;;
    esac
}

install_handler() {
    if machine_is_arm64; then
        log "машина сама arm64: ставить нечего"
        return 0
    fi
    log "ставлю QEMU $BINFMT_QEMU_VERSION из $BINFMT_IMAGE"
    if [ -e "$handler" ]; then
        if ! "$docker_cmd" run --rm --privileged "$BINFMT_IMAGE" --uninstall qemu-aarch64 > /dev/null; then
            log "не снял прежний обработчик"
            return 1
        fi
    fi
    # Образ печатает «installing: arm64 OK», а при отказе пишет причину и тоже выходит с кодом 0:
    # итог сверяет handler_status ниже.
    if ! "$docker_cmd" run --rm --privileged "$BINFMT_IMAGE" --install arm64 > /dev/null; then
        log "образ binfmt не запустился"
        return 1
    fi
    if ! handler_status; then
        log "после установки обработчик не закреплённый"
        return 1
    fi
    return 0
}

wait_for_docker() {
    local waited=0
    until "$docker_cmd" info > /dev/null 2>&1; do
        if [ "$waited" -ge "$wait_seconds" ]; then
            log "docker не ответил за ${wait_seconds} с"
            return 1
        fi
        sleep "$poll_seconds"
        waited=$((waited + poll_seconds))
    done
    return 0
}

ensure_handler() {
    if machine_is_arm64; then
        log "машина сама arm64: обработчик не нужен"
        return 0
    fi
    wait_for_docker || return 1
    if handler_status; then
        return 0
    fi
    install_handler
}

rollback_handler() {
    if machine_is_arm64; then
        log "машина сама arm64: возвращать нечего"
        return 0
    fi
    if [ ! -e "$packaged_interpreter" ]; then
        log "нет $packaged_interpreter: пакет qemu-user-static не установлен, возвращать нечего"
        return 1
    fi
    log "возвращаю пакетный qemu-user-static"
    # Флаг F: ядро открывает интерпретатор в момент регистрации, поэтому файлы пакета подключены в контейнер.
    # Магическое число и маска — заголовок ELF для aarch64, как у пакета; \x разбирает само ядро.
    # shellcheck disable=SC2016  # тело выполняет sh контейнера: одинарные кавычки берегут ему $ и \x
    if ! "$docker_cmd" run --rm --privileged \
        -v /usr/libexec/qemu-binfmt:/usr/libexec/qemu-binfmt:ro \
        -v /usr/bin/qemu-aarch64-static:/usr/bin/qemu-aarch64-static:ro \
        "$ROLLBACK_IMAGE" sh -c '
            set -e
            mount | grep -q binfmt_misc || mount -t binfmt_misc binfmt_misc /proc/sys/fs/binfmt_misc
            if [ -e /proc/sys/fs/binfmt_misc/qemu-aarch64 ]; then
                echo -1 > /proc/sys/fs/binfmt_misc/qemu-aarch64
            fi
            magic="\x7fELF\x02\x01\x01\x00\x00\x00\x00\x00\x00\x00\x00\x00\x02\x00\xb7\x00"
            mask="\xff\xff\xff\xff\xff\xff\xff\x00\xff\xff\xff\xff\xff\xff\xff\xff\xfe\xff\xff\xff"
            printf "%s" ":qemu-aarch64:M::${magic}:${mask}:/usr/libexec/qemu-binfmt/aarch64-binfmt-P:PF" \
                > /proc/sys/fs/binfmt_misc/register
        ' > /dev/null; then
        log "откат не удался"
        return 1
    fi
    handler_status
    if [ "$(handler_field interpreter)" != "$packaged_interpreter" ]; then
        log "после отката стоит не пакетный обработчик"
        return 1
    fi
    return 0
}

case "${1:-}" in
    status) handler_status ;;
    install) install_handler ;;
    ensure) ensure_handler ;;
    rollback) rollback_handler ;;
    *)
        echo "использование: $0 status | install | ensure | rollback" >&2
        exit 2
        ;;
esac
