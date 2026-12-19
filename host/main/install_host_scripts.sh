#!/bin/bash
# install_host_scripts.sh - Установка host-скриптов и systemd сервисов на Main Pi
#
# Этот скрипт копирует необходимые файлы на Raspberry Pi и настраивает автозапуск.
# На чистой карте он также дописывает оверлеи CAN в config.txt (#5369). Оверлеи действуют после
# перезагрузки платы: тогда скрипт ставит и включает сервис, но не запускает его, и просит перезагрузку.
#
# Использование:
#   sudo ./install_host_scripts.sh
#
# Переменные для тестов (scripts/setup/tests/test_main_can_overlays.py); на плате их не задавайте:
#   ROBBOX_INSTALL_DIR, ROBBOX_SYSTEMD_DIR  — каталоги установки вместо /opt/rob_box и /etc/systemd/system
#   ROBBOX_BOOT_CONFIG                      — путь к config.txt
#   ROBBOX_FLASH_KERNEL_DIR                 — каталог настроек piboot-try вместо /etc/flash-kernel
#   ROBBOX_INSTALL_ALLOW_NON_ROOT=1         — не требовать root

set -e

# Цвета
RED='\033[0;31m'
GREEN='\033[0;32m'
YELLOW='\033[1;33m'
BLUE='\033[0;34m'
NC='\033[0m'

echo -e "${BLUE}═══════════════════════════════════════════════════════${NC}"
echo -e "${BLUE}    Rob Box - Main Pi Host Scripts Installation       ${NC}"
echo -e "${BLUE}═══════════════════════════════════════════════════════${NC}"
echo ""

# Проверка root прав
if [ "$EUID" -ne 0 ] && [ "${ROBBOX_INSTALL_ALLOW_NON_ROOT:-0}" != 1 ]; then
  echo -e "${RED}❌ Этот скрипт требует root привилегий${NC}"
  echo "Запустите: sudo $0"
  exit 1
fi

# Определяем директорию установки
INSTALL_DIR="${ROBBOX_INSTALL_DIR:-/opt/rob_box}"
SYSTEMD_DIR="${ROBBOX_SYSTEMD_DIR:-/etc/systemd/system}"
FLASH_KERNEL_DIR="${ROBBOX_FLASH_KERNEL_DIR:-/etc/flash-kernel}"
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

echo -e "${GREEN}📋 Configuration:${NC}"
echo "  Script directory:  ${SCRIPT_DIR}"
echo "  Install directory: ${INSTALL_DIR}"
echo "  Systemd directory: ${SYSTEMD_DIR}"
echo ""

# ═══════════════════════════════════════════════════════════════
# 1. Создание директории установки
# ═══════════════════════════════════════════════════════════════
echo -e "${YELLOW}📁 Creating installation directory...${NC}"
mkdir -p "${INSTALL_DIR}"
echo -e "${GREEN}✅ Directory created: ${INSTALL_DIR}${NC}"
echo ""

# ═══════════════════════════════════════════════════════════════
# 2. Копирование скриптов
# ═══════════════════════════════════════════════════════════════
echo -e "${YELLOW}📝 Installing scripts...${NC}"

# setup_can.sh
if [ -f "${SCRIPT_DIR}/setup_can.sh" ]; then
    cp "${SCRIPT_DIR}/setup_can.sh" "${INSTALL_DIR}/setup_can.sh"
    chmod +x "${INSTALL_DIR}/setup_can.sh"
    echo -e "${GREEN}✅ Installed: setup_can.sh${NC}"
else
    echo -e "${RED}❌ Error: setup_can.sh not found!${NC}"
    exit 1
fi

echo ""

# ═══════════════════════════════════════════════════════════════
# 3. Оверлеи CAN в config.txt (#5369)
# ═══════════════════════════════════════════════════════════════
# На чистой карте строк dtoverlay=mcp2515-can* в config.txt нет. Без них ядро не создаёт can0 и can1,
# и setup_can.sh падает. ensure_can_overlays.sh дописывает недостающие строки; существующие не меняет.
echo -e "${YELLOW}🧩 Оверлеи CAN в config.txt...${NC}"

if [ ! -f "${SCRIPT_DIR}/ensure_can_overlays.sh" ]; then
    echo -e "${RED}❌ Error: ensure_can_overlays.sh not found!${NC}"
    exit 1
fi

NEED_REBOOT=0
overlay_rc=0
bash "${SCRIPT_DIR}/ensure_can_overlays.sh" ${ROBBOX_BOOT_CONFIG:+"$ROBBOX_BOOT_CONFIG"} || overlay_rc=$?
case "$overlay_rc" in
    0)
        echo -e "${GREEN}✅ Оверлеи CAN на месте${NC}"
        ;;
    10)
        NEED_REBOOT=1
        echo -e "${YELLOW}⚠️  Оверлеи CAN дописаны. Они действуют после перезагрузки платы${NC}"
        ;;
    *)
        echo -e "${RED}❌ config.txt не изменён (код ${overlay_rc}). Причина — в сообщении выше${NC}"
        echo "Сервис can-setup не установлен. Исправьте config.txt и запустите этот скрипт снова."
        exit 1
        ;;
esac

echo ""

# ═══════════════════════════════════════════════════════════════
# 3a. Проверка нового ядра на Ubuntu 26.04 (piboot-try, #5369)
# ═══════════════════════════════════════════════════════════════
# На Ubuntu 26.04 новое ядро загружается на пробу, и служба piboot-try-validate спрашивает скрипт
# piboot-validate, годится ли оно. Скрипт пакета всегда отвечает «да». Наш отвечает «да», только если
# ядро создало сетевую карту и обе шины CAN; иначе плата сама возвращается на прежнее ядро.
# На Ubuntu 24.04 и 25.04 пакета piboot-try нет — шаг пропускается.
echo -e "${YELLOW}🧪 Проверка нового ядра (piboot-try)...${NC}"

VALIDATE_TARGET="${FLASH_KERNEL_DIR}/piboot-validate"
if [ ! -f "${SCRIPT_DIR}/piboot-validate" ]; then
    echo -e "${RED}❌ Error: piboot-validate not found!${NC}"
    exit 1
fi
if [ ! -f "$VALIDATE_TARGET" ]; then
    echo "ℹ️  ${VALIDATE_TARGET} нет: на плате нет piboot-try (Ubuntu до 26.04) — шаг пропущен"
elif cmp -s "${SCRIPT_DIR}/piboot-validate" "$VALIDATE_TARGET"; then
    echo -e "${GREEN}✅ piboot-validate уже наш${NC}"
else
    # Копия хранит скрипт пакета: её пишем один раз, второй запуск её не затирает нашим файлом.
    if [ ! -f "${VALIDATE_TARGET}.dist" ]; then
        cp "$VALIDATE_TARGET" "${VALIDATE_TARGET}.dist"
    fi
    cp "${SCRIPT_DIR}/piboot-validate" "$VALIDATE_TARGET"
    chmod 0755 "$VALIDATE_TARGET"
    echo -e "${GREEN}✅ Installed: ${VALIDATE_TARGET} (скрипт пакета — ${VALIDATE_TARGET}.dist)${NC}"
    echo "   Новое ядро принимается, только если видны сетевая карта, can0 и can1."
fi

echo ""

# ═══════════════════════════════════════════════════════════════
# 4. Установка systemd сервиса
# ═══════════════════════════════════════════════════════════════
echo -e "${YELLOW}🔧 Installing systemd service...${NC}"

if [ -f "${SCRIPT_DIR}/can-setup.service" ]; then
    cp "${SCRIPT_DIR}/can-setup.service" "${SYSTEMD_DIR}/can-setup.service"
    echo -e "${GREEN}✅ Installed: can-setup.service${NC}"

    # Reload systemd daemon
    systemctl daemon-reload
    echo -e "${GREEN}✅ Systemd daemon reloaded${NC}"

    # Enable service
    systemctl enable can-setup.service
    echo -e "${GREEN}✅ Service enabled (will start on boot)${NC}"

    if [ "$NEED_REBOOT" -eq 1 ]; then
        # До перезагрузки интерфейсов can0 и can1 нет: запуск сервиса сейчас дал бы ошибку.
        echo ""
        echo -e "${YELLOW}⏭  Сервис сейчас не запускаю: can0 и can1 появятся после перезагрузки платы${NC}"
    else
        # Start service now
        echo ""
        echo -e "${YELLOW}🚀 Starting CAN setup service...${NC}"
        if systemctl start can-setup.service; then
            echo -e "${GREEN}✅ CAN setup service started successfully${NC}"
        else
            echo -e "${RED}❌ Failed to start CAN setup service${NC}"
            echo "Check logs: sudo journalctl -u can-setup.service"
            exit 1
        fi
    fi
else
    echo -e "${RED}❌ Error: can-setup.service not found!${NC}"
    exit 1
fi

echo ""

if [ "$NEED_REBOOT" -eq 0 ]; then
    # ═══════════════════════════════════════════════════════════════
    # 5. Проверка статуса
    # ═══════════════════════════════════════════════════════════════
    echo -e "${YELLOW}🔍 Checking service status...${NC}"
    systemctl status can-setup.service --no-pager || true
    echo ""

    # ═══════════════════════════════════════════════════════════════
    # 6. Проверка CAN интерфейсов
    # ═══════════════════════════════════════════════════════════════
    echo -e "${YELLOW}🔍 Checking CAN interfaces...${NC}"

    for iface in can0 can1; do
        if ip link show "${iface}" > /dev/null 2>&1; then
            STATE=$(ip -details link show "${iface}" | grep -oP 'state \K\w+' || echo "UNKNOWN")
            echo -e "${GREEN}✅ ${iface}: ${STATE}${NC}"
            ip -details link show "${iface}" | grep "bitrate"
        else
            echo -e "${YELLOW}⚠️  ${iface}: NOT FOUND${NC}"
            echo "   Check Device Tree configuration in /boot/firmware/config.txt"
        fi
    done

    echo ""
fi

echo -e "${BLUE}═══════════════════════════════════════════════════════${NC}"
if [ "$NEED_REBOOT" -eq 1 ]; then
    echo -e "${YELLOW}⚠️  Установка не закончена: ПЕРЕЗАГРУЗИТЕ ПЛАТУ (sudo reboot)${NC}"
else
    echo -e "${GREEN}✅ Installation complete!${NC}"
fi
echo -e "${BLUE}═══════════════════════════════════════════════════════${NC}"
echo ""
echo "Installed files:"
echo "  ${INSTALL_DIR}/setup_can.sh"
echo "  ${SYSTEMD_DIR}/can-setup.service"
echo ""
if [ "$NEED_REBOOT" -eq 1 ]; then
    echo "После перезагрузки сервис can-setup поднимет can0 и can1 сам. Проверка:"
    echo "  ip -br link show type can         # ожидайте can0 и can1 в состоянии UP"
    echo "  systemctl status can-setup        # ожидайте active (exited)"
    echo ""
fi
echo "Service commands:"
echo "  sudo systemctl status can-setup   # Check status"
echo "  sudo systemctl restart can-setup  # Restart CAN setup"
echo "  sudo systemctl stop can-setup     # Stop CAN"
echo "  sudo journalctl -u can-setup -f   # View logs"
echo ""
echo "Manual CAN setup:"
echo "  sudo ${INSTALL_DIR}/setup_can.sh can0"
echo "  sudo ${INSTALL_DIR}/setup_can.sh can1"
echo ""
