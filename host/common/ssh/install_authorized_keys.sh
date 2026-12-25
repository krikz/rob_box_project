#!/usr/bin/env bash
# ============================================================================
# install_authorized_keys.sh — список ключей ssh на плату из чекаута (#5400).
#
# Зачем. Опись 25.12.2026: списки на трёх платах разные, один ключ записан дважды, а закрытая часть ещё
# одного не нашлась ни на одной нашей машине. Теперь список один — authorized_keys рядом с этим скриптом;
# на плату он ложится целиком.
#
# Кто зовёт. Выкатка — scripts/deploy/sync_host_files.sh, шаг 14. Новая плата — scripts/setup/setup_node.sh.
# Руками — на плате, пользователем ros2 и без sudo:
#   bash host/common/ssh/install_authorized_keys.sh --show     показать отличия
#   bash host/common/ssh/install_authorized_keys.sh            поставить
#
# До замены список проверяется: каждая строка — ключ, повторов нет, ключ выкатки (подпись deploy-runner)
# есть. Список с ошибкой не ставится: с ним на плату можно не войти.
#
# Прежний список остаётся рядом — authorized_keys.prev. sshd не перезапускается: список он читает при каждом
# входе, открытые сеансы не рвутся.
#
# У снятого ключа печатается только отпечаток, без подписи: журнал выкатки в GitHub открыт всем, а в подписи
# старого ключа бывает почта.
#
# Параметры:
#   --src <файл>   откуда (по умолчанию authorized_keys рядом со скриптом)
#   --dst <файл>   куда (по умолчанию /home/ros2/.ssh/authorized_keys)
#   --show         только показать отличия
#
# Коды возврата: 0 — список поставлен, показан или уже такой; 1 — отказ, список на плате прежний;
# 2 — неверные параметры.
# ============================================================================

set -uo pipefail

DEPLOY_KEY="deploy-runner"
src="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/authorized_keys"
dst="/home/ros2/.ssh/authorized_keys"
show=0
tmp=""

usage() { awk 'NR > 2 && /^# ====/ { exit } NR > 2 { sub(/^# ?/, ""); print }' "${BASH_SOURCE[0]}"; }

refuse() {
    echo "✗ список ключей ssh: $1; список на плате прежний" >&2
    exit 1
}

while [ "$#" -gt 0 ]; do
    case "$1" in
        --src)
            src="${2:-}"
            shift 2 || { usage >&2; exit 2; }
            ;;
        --dst)
            dst="${2:-}"
            shift 2 || { usage >&2; exit 2; }
            ;;
        --show)
            show=1
            shift
            ;;
        -h | --help)
            usage
            exit 0
            ;;
        *)
            echo "install_authorized_keys: неизвестный параметр: $1" >&2
            usage >&2
            exit 2
            ;;
    esac
done

# «Отпечаток подпись» каждого ключа файла. Условия входа перед ключом ssh-keygen понимает, а строку, которую
# не разобрал, пропускает молча — поэтому ниже число ключей сверяется с числом строк.
keys_of() { ssh-keygen -l -f "$1" 2> /dev/null | awk '{ print $2, $3 }'; }

if ! command -v ssh-keygen > /dev/null; then
    refuse "нет программы ssh-keygen — проверить список нечем"
fi
if [ ! -f "$src" ]; then
    refuse "нет файла $src"
fi
if cmp -s "$src" "$dst"; then
    echo "список ключей ssh: на плате уже такой — $dst"
    exit 0
fi

wanted="$(keys_of "$src")"
lines="$(grep -Evc '^[[:space:]]*(#|$)' "$src")"
keys="$(grep -c . <<< "$wanted")"
if [ "$lines" -eq 0 ]; then
    refuse "в $src нет ни одного ключа"
fi
if [ "$keys" -ne "$lines" ]; then
    refuse "в $src строк с ключами $lines, а ключей ssh-keygen прочитал $keys"
fi
repeated="$(cut -d ' ' -f 1 <<< "$wanted" | LC_ALL=C sort | uniq -d)"
if [ -n "$repeated" ]; then
    refuse "в $src один ключ записан дважды: ${repeated//$'\n'/, }"
fi
if ! cut -d ' ' -f 2 <<< "$wanted" | grep -xF -- "$DEPLOY_KEY" > /dev/null; then
    refuse "в $src нет ключа с подписью $DEPLOY_KEY — следующая выкатка не вошла бы на плату"
fi

present=""
if [ -f "$dst" ]; then
    present="$(keys_of "$dst")"
fi
wanted_prints="$(cut -d ' ' -f 1 <<< "$wanted")"
present_prints="$(cut -d ' ' -f 1 <<< "$present" | LC_ALL=C sort -u)"
changed=0
while read -r fingerprint name; do
    if ! grep -qxF -- "$fingerprint" <<< "$present_prints"; then
        echo "    + $fingerprint $name"
        changed=1
    fi
done <<< "$wanted"
while read -r fingerprint; do
    if [ -n "$fingerprint" ] && ! grep -qxF -- "$fingerprint" <<< "$wanted_prints"; then
        echo "    - $fingerprint"
        changed=1
    fi
done <<< "$present_prints"
if [ "$changed" -eq 0 ]; then
    echo "    ключи те же; отличаются подписи, повторы, порядок или условия входа"
fi
if [ "$show" -eq 1 ]; then
    exit 0
fi

# Файл, записанный от root, sshd у ros2 не прочитает: вход по ключам закрылся бы всем сразу.
dir="$(dirname "$dst")"
owned="$dir"
if [ ! -d "$owned" ]; then
    owned="$(dirname "$dir")"
fi
if [ ! -d "$owned" ]; then
    refuse "нет каталога $owned"
fi
if [ "$(stat -c %u "$owned")" != "$(id -u)" ]; then
    refuse "$owned — каталог другого пользователя; запускать от ros2, без sudo"
fi

trap 'if [ -n "$tmp" ]; then rm -f "$tmp"; fi' EXIT
if ! mkdir -p "$dir" || ! chmod 700 "$dir"; then
    refuse "каталог $dir не подготовлен"
fi
if ! tmp="$(mktemp "$dir/.authorized_keys.XXXXXX")"; then
    refuse "в $dir не создаётся файл"
fi
if ! cat "$src" > "$tmp" || ! chmod 600 "$tmp" || ! sync "$tmp" || ! cmp -s "$src" "$tmp"; then
    refuse "новый список не записался в $dir"
fi
kept=""
if [ -f "$dst" ]; then
    if ! cp -p "$dst" "$dst.prev"; then
        refuse "не сохранилась копия прежнего списка $dst.prev"
    fi
    kept="; прежний список — $dst.prev"
fi
# Замена одним переименованием: при обрыве питания на плате останется либо прежний список, либо новый.
if ! mv -f "$tmp" "$dst"; then
    refuse "файл $dst не заменился"
fi
tmp=""
sync "$dir"
echo "  установлен $dst, ключей: $keys$kept; открытые сеансы не рвались"
