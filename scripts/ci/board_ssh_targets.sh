#!/usr/bin/env bash
# ============================================================================
# board_ssh_targets.sh — куда деплой ходит по ssh на три платы робота (issue #4375).
#
# Зачем. Деплой звал платы по адресу и порту 22: `ssh ros2@10.1.1.10`. Когда сборочная машина
# стоит вне сети робота, платы видны только через проброс портов на роутере робота (решение
# владельца 10.12.2026). Тогда у трёх плат один адрес — WAN роутера — и у каждой свой порт ssh:
# 192.168.2.121:2220 → Main Pi, :2221 → Vision Pi, :2222 → Sound Pi. По адресу платы уже не
# различить, поэтому деплой зовёт их по именам из файла настроек ssh.
#
# Что делает. Печатает строки `ключ=значение` для $GITHUB_ENV:
#
#   main_pi_addr,     vision_pi_addr,     sound_pi_addr       адрес платы (ping, сообщения);
#   main_pi_ssh_port, vision_pi_ssh_port, sound_pi_ssh_port   порт ssh (проверка порта);
#   ssh_target_opts                                           пусто или `-F <файл> ` — начало SSH_OPTS.
#
# Все три порта 22 — больше ничего: деплой ходит по адресам, как раньше.
# Хотя бы один порт не 22 — пишет файл настроек ssh с именами robbox-main, robbox-vision,
# robbox-sound (HostName и Port) и печатает ещё три строки, которые заменяют адреса именами:
#
#   main_pi_ip=robbox-main   vision_pi_ip=robbox-vision   sound_pi_ip=robbox-sound
#
# Запуск:
#   board_ssh_targets.sh <адрес Main> <адрес Vision> <адрес Sound> <путь файла настроек ssh>
# Переменные раннера:
#   ROBBOX_MAIN_SSH_PORT, ROBBOX_VISION_SSH_PORT, ROBBOX_SOUND_SSH_PORT   порт ssh (по умолчанию 22)
#
# Таблица «имя → адрес и порт» идёт в stderr: её видно в журнале шага, в $GITHUB_ENV она не попадает.
# Коды возврата: 0 — строки напечатаны; 2 — неверный параметр, адрес или порт.
# ============================================================================

set -euo pipefail

if [ "$#" -ne 4 ]; then
    echo "board_ssh_targets: нужны четыре параметра: адреса Main, Vision, Sound и путь файла настроек ssh" >&2
    exit 2
fi

main_host="$1"
vision_host="$2"
sound_host="$3"
config_path="$4"

main_port="${ROBBOX_MAIN_SSH_PORT:-22}"
vision_port="${ROBBOX_VISION_SSH_PORT:-22}"
sound_port="${ROBBOX_SOUND_SSH_PORT:-22}"

check_host() {
    if [[ ! "$2" =~ ^[A-Za-z0-9._-]+$ ]]; then
        echo "board_ssh_targets: адрес $1 неверный: '$2'" >&2
        exit 2
    fi
}

check_port() {
    if [[ ! "$2" =~ ^[0-9]{1,5}$ ]] || [ "$2" -lt 1 ] || [ "$2" -gt 65535 ]; then
        echo "board_ssh_targets: порт ssh $1 неверный: '$2' (нужно число от 1 до 65535)" >&2
        exit 2
    fi
}

check_host "Main Pi" "$main_host"
check_host "Vision Pi" "$vision_host"
check_host "Sound Pi" "$sound_host"
check_port "Main Pi" "$main_port"
check_port "Vision Pi" "$vision_port"
check_port "Sound Pi" "$sound_port"

echo "main_pi_addr=$main_host"
echo "vision_pi_addr=$vision_host"
echo "sound_pi_addr=$sound_host"
echo "main_pi_ssh_port=$main_port"
echo "vision_pi_ssh_port=$vision_port"
echo "sound_pi_ssh_port=$sound_port"

if [ "$main_port" = 22 ] && [ "$vision_port" = 22 ] && [ "$sound_port" = 22 ]; then
    echo "ssh_target_opts="
    exit 0
fi

# SSH_OPTS подставляется в команды без кавычек: путь с пробелом развалился бы на два слова.
if [[ "$config_path" =~ [[:space:]] ]] || [ -z "$config_path" ]; then
    echo "board_ssh_targets: путь файла настроек ssh пустой или с пробелом: '$config_path'" >&2
    exit 2
fi

{
    echo "# Сгенерировано scripts/ci/board_ssh_targets.sh: платы робота за пробросом портов (#4375)."
    echo "Host robbox-main"
    echo "    HostName $main_host"
    echo "    Port $main_port"
    echo "Host robbox-vision"
    echo "    HostName $vision_host"
    echo "    Port $vision_port"
    echo "Host robbox-sound"
    echo "    HostName $sound_host"
    echo "    Port $sound_port"
} > "$config_path"

{
    echo "board_ssh_targets: платы за пробросом портов, деплой зовёт их по именам из $config_path:"
    echo "  robbox-main   → $main_host порт $main_port"
    echo "  robbox-vision → $vision_host порт $vision_port"
    echo "  robbox-sound  → $sound_host порт $sound_port"
} >&2

echo "main_pi_ip=robbox-main"
echo "vision_pi_ip=robbox-vision"
echo "sound_pi_ip=robbox-sound"
echo "ssh_target_opts=-F $config_path "
