#!/usr/bin/env bash
# ============================================================================
# board_known_hosts.sh — каким ключом обязана представиться каждая плата (#5400).
#
# Выкатка шлёт на платы команды и пароль sudo. С StrictHostKeyChecking=no ssh верил любой машине, которая ответила
# по адресу платы. Скрипт пишет файл known_hosts из списка ключей плат в репозитории — под адреса и порты
# этого прогона (board_ssh_targets.sh): за пробросом портов у трёх плат один адрес и разные порты.
#
#   board_known_hosts.sh <список ключей плат> <куда записать> [<роль> …]
#   вход: строки board_ssh_targets.sh — main_pi_addr=…, main_pi_ssh_port=… и такие же для каждой роли
#
# Роли не названы — все три платы. Голосовая проверка называет свои: sound и katana, сборочную машину.
#
# Дальше ssh зовут с `-o StrictHostKeyChecking=yes -o UserKnownHostsFile=<файл>`. Ключ не тот — ssh отказывает до
# входа. Скрипт сеть не трогает: он идёт и при сухом прогоне.
#
# Коды возврата: 0 — файл записан, отпечатки в журнале; 1 — отказ, файла нет; 2 — неверные параметры.
# ============================================================================

set -uo pipefail

if [ "$#" -lt 2 ]; then
    echo "usage: $0 <список ключей плат> <куда записать> [<роль> …]" >&2
    exit 2
fi
list="$1"
file="$2"
shift 2
[ "$#" -gt 0 ] || set -- main vision sound

refuse() {
    rm -f "$file"
    echo "::error title=Board host keys (#5400)::$1. Что делать — docs/runbooks/ssh-keys.md, раздел 7."
    exit 1
}

[ -r "$list" ] || refuse "Списка ключей плат нет: $list"
targets="$(cat)"
: > "$file" || refuse "Файл не записался: $file"

for role in "$@"; do
    addr="$(sed -n "s/^${role}_pi_addr=//p" <<< "$targets" | tail -n 1)"
    port="$(sed -n "s/^${role}_pi_ssh_port=//p" <<< "$targets" | tail -n 1)"
    if [ -z "$addr" ] || [ -z "$port" ]; then
        refuse "Адрес или порт платы $role не названы"
    fi
    # Ровно одна строка на плату: две дали бы пройти по старому ключу и после замены.
    key="$(awk -v name="robbox-$role" '$1 == name { print $2, $3 }' "$list")"
    if [ -z "$key" ] || [ "$(wc -l <<< "$key")" -ne 1 ]; then
        refuse "В $list должна быть одна строка robbox-$role"
    fi
    fingerprint="$(ssh-keygen -l -f - <<< "$key" 2> /dev/null | awk '{ print $2 }')"
    [ -n "$fingerprint" ] || refuse "Строка robbox-$role в $list — не ключ ssh"
    # Порт не 22 ssh ищет в known_hosts записью [адрес]:порт.
    name="$addr"
    [ "$port" = 22 ] || name="[$addr]:$port"
    echo "$name $key" >> "$file" || refuse "Файл не записался: $file"
    echo "robbox-$role ($name): $fingerprint"
done
