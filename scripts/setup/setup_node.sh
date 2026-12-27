#!/bin/bash
# ═══════════════════════════════════════════════════════════════════════════
# 🤖 РОББОКС - Unified Node Setup Script
# ═══════════════════════════════════════════════════════════════════════════
# Универсальный скрипт настройки узлов РОББОКС
#
# Использование:
#   curl -fsSL https://raw.githubusercontent.com/krikz/rob_box_project/develop/scripts/setup/setup_node.sh | bash
#
# Или с указанием типа узла:
#   curl -fsSL https://raw.githubusercontent.com/krikz/rob_box_project/develop/scripts/setup/setup_node.sh | bash -s vision
#   curl -fsSL https://raw.githubusercontent.com/krikz/rob_box_project/develop/scripts/setup/setup_node.sh | bash -s main
#   curl -fsSL https://raw.githubusercontent.com/krikz/rob_box_project/develop/scripts/setup/setup_node.sh | bash -s sensor-hub
#   curl -fsSL https://raw.githubusercontent.com/krikz/rob_box_project/develop/scripts/setup/setup_node.sh | bash -s sound
#
# Что делает скрипт:
#   1. Определяет тип узла (интерактивно или через параметр)
#   2. Устанавливает Docker + Docker Compose
#   3. Настраивает Git и клонирует репозиторий
#   4. Настраивает кастомный MOTD с логотипом РОББОКС
#   5. Настраивает автозапуск соответствующих Docker контейнеров
#
# Автор: AI Agent + krikz
# Дата: 2025-10-15
# ═══════════════════════════════════════════════════════════════════════════

set -e  # Остановка при ошибке

# Цвета для вывода
RED='\033[0;31m'
GREEN='\033[0;32m'
YELLOW='\033[1;33m'
BLUE='\033[0;34m'
PURPLE='\033[0;35m'
CYAN='\033[0;36m'
BOLD='\033[1m'
NC='\033[0m' # No Color

# Глобальные переменные
NODE_TYPE=""
NODE_NAME=""
NODE_IP=""
NODE_EMOJI=""
DOCKER_COMPOSE_DIR=""
SERVICE_NAME=""

# ═══════════════════════════════════════════════════════════════════════════
# ФУНКЦИИ ДЛЯ ВЫВОДА
# ═══════════════════════════════════════════════════════════════════════════

print_logo() {
    echo -e "${PURPLE}"
    cat << 'EOF'
    ╔═══════════════════════════════════════════════════════════════════╗
    ║                                                                   ║
    ║  ██████╗   ██████╗   ╔██████ ██████╗   ██████╗  ██╗  ██╗ ██████╗  ║ 
    ║  ██╔══██╗ ██╔═══██╗ ╔╩═══╗██ ██╔═══╩╗ ██╔═══██╗ ██║ ██╔╝██╔════╝  ║
    ║  ██████╔╝ ██║   ██║ ╚╗██████ ██████╔╝ ██║   ██║ █████╔╝ ██║       ║
    ║  ██╔═══╝  ██║   ██║ ╔██══╗██ ██╔══██╗ ██║   ██║ ██╔═██╗ ██║       ║
    ║  ██║      ╚██████╔╝ ╚╗██████ ██████╔╝ ╚██████╔╝ ██║  ██╗╚██████╗  ║
    ║  ╚═╝       ╚═════╝   ╚═════╝ ╚═════╝   ╚═════╝  ╚═╝  ╚═╝ ╚═════╝  ║
    ║                                                                   ║
    ╚═══════════════════════════════════════════════════════════════════╝
EOF
    echo -e "${NC}"
    echo -e "${CYAN}                    🤖  Node Setup v2.0  🤖${NC}"
    echo ""
}

log_info() {
    echo -e "${CYAN}[INFO]${NC} $1"
}

log_success() {
    echo -e "${GREEN}[✓]${NC} $1"
}

log_warning() {
    echo -e "${YELLOW}[!]${NC} $1"
}

log_error() {
    echo -e "${RED}[✗]${NC} $1"
}

log_step() {
    echo ""
    echo -e "${BLUE}═══════════════════════════════════════════════════════════════${NC}"
    echo -e "${BLUE}▶ $1${NC}"
    echo -e "${BLUE}═══════════════════════════════════════════════════════════════${NC}"
}

# ═══════════════════════════════════════════════════════════════════════════
# ВЫБОР ТИПА УЗЛА
# ═══════════════════════════════════════════════════════════════════════════

show_node_menu() {
    echo ""
    echo -e "${BOLD}${CYAN}Выберите тип узла РОББОКС:${NC}"
    echo ""
    echo -e "  ${GREEN}1)${NC} 🎥 Vision Pi      - Камера, лидар, LED матрица, Hailo, Quest, Telegram-бот (голос — на Sound Pi, ADR-0159)"
    echo -e "  ${GREEN}2)${NC} 🧠 Main Pi        - Главный узел, навигация, планирование"
    echo -e "  ${GREEN}3)${NC} 📡 Sensor Hub     - Прошивка ESP32 (хост-сторона — роль 6 Sound Pi, perception_bridge)"
    echo -e "  ${GREEN}4)${NC} 🦾 Manipulator    - Манипулятор/рука (в разработке)"
    echo -e "  ${GREEN}5)${NC} 🛠️  Custom         - Пользовательская конфигурация"
    echo -e "  ${GREEN}6)${NC} 🔊 Sound Pi       - ReSpeaker, голосовой стек, SuperCollider, perception_bridge для ESP32 (ADR-0159)"
    echo ""
    echo -e "${YELLOW}Примечание:${NC} Sensor Hub — прошивка ESP32; нода связи с ним (serial, без агента-моста) живёт на Sound Pi (ADR-0159)"
    echo ""
}

detect_node_type() {
    log_step "Определение типа узла"
    
    # Проверяем аргумент командной строки
    if [ -n "$1" ]; then
        case "$1" in
            vision|Vision|VISION)
                NODE_TYPE="vision"
                log_info "Тип узла задан через параметр: Vision Pi"
                return
                ;;
            main|Main|MAIN)
                NODE_TYPE="main"
                log_info "Тип узла задан через параметр: Main Pi"
                return
                ;;
            sensor-hub|sensor|SENSOR)
                NODE_TYPE="sensor-hub"
                log_info "Тип узла задан через параметр: Sensor Hub"
                return
                ;;
            manipulator|arm|ARM)
                NODE_TYPE="manipulator"
                log_info "Тип узла задан через параметр: Manipulator"
                return
                ;;
            custom|CUSTOM)
                NODE_TYPE="custom"
                log_info "Тип узла задан через параметр: Custom"
                return
                ;;
            sound|Sound|SOUND|audio)
                NODE_TYPE="sound"
                log_info "Тип узла задан через параметр: Sound Pi"
                return
                ;;
            *)
                log_warning "Неизвестный тип узла: $1"
                ;;
        esac
    fi
    
    # Интерактивный выбор
    show_node_menu
    
    while true; do
        read -p "Введите номер (1-6): " choice
        case $choice in
            1)
                NODE_TYPE="vision"
                break
                ;;
            2)
                NODE_TYPE="main"
                break
                ;;
            3)
                NODE_TYPE="sensor-hub"
                break
                ;;
            4)
                NODE_TYPE="manipulator"
                break
                ;;
            5)
                NODE_TYPE="custom"
                break
                ;;
            6)
                NODE_TYPE="sound"
                break
                ;;
            *)
                echo -e "${RED}Неверный выбор. Попробуйте снова.${NC}"
                ;;
        esac
    done
    
    log_success "Выбран тип узла: $NODE_TYPE"
}

configure_node_params() {
    case "$NODE_TYPE" in
        vision)
            NODE_NAME="Vision Pi"
            NODE_IP="10.1.1.11"
            NODE_EMOJI="🎥"
            DOCKER_COMPOSE_DIR="$HOME/rob_box_project/docker/vision"
            SERVICE_NAME="robbox-vision"
            ;;
        main)
            NODE_NAME="Main Pi"
            NODE_IP="10.1.1.10"
            NODE_EMOJI="🧠"
            DOCKER_COMPOSE_DIR="$HOME/rob_box_project/docker/main"
            SERVICE_NAME="robbox-main"
            ;;
        sensor-hub)
            NODE_NAME="Sensor Hub"
            NODE_IP="10.1.1.20"
            NODE_EMOJI="📡"
            DOCKER_COMPOSE_DIR=""  # Нет Docker для ESP32
            SERVICE_NAME=""
            ;;
        manipulator)
            NODE_NAME="Manipulator"
            NODE_IP="10.1.1.30"
            NODE_EMOJI="🦾"
            DOCKER_COMPOSE_DIR="$HOME/rob_box_project/docker/manipulator"
            SERVICE_NAME="robbox-manipulator"
            ;;
        custom)
            NODE_NAME="Custom Node"
            NODE_IP="10.1.1.100"
            NODE_EMOJI="🛠️"
            DOCKER_COMPOSE_DIR=""
            SERVICE_NAME=""
            ;;
        sound)
            # ADR-0159: третий узел. Схема адресов та же, что у Main (.10/.20)
            # и Vision (.11/.21): eth0 → .12, wlan0 → .22 (wlan0 уже получил
            # 10.1.1.22 от роутера 19.10.2026; .12 для eth0 нужно закрепить
            # в DHCP роутера по MAC — см. ADR-0159 §3.1).
            NODE_NAME="Sound Pi"
            NODE_IP="10.1.1.12"
            NODE_EMOJI="🔊"
            DOCKER_COMPOSE_DIR="$HOME/rob_box_project/docker/sound"
            SERVICE_NAME="robbox-sound"
            ;;
    esac
    
    log_info "Конфигурация узла:"
    log_info "  Имя: $NODE_EMOJI $NODE_NAME"
    log_info "  IP: $NODE_IP"
    [ -n "$DOCKER_COMPOSE_DIR" ] && log_info "  Docker: $DOCKER_COMPOSE_DIR"
}

# ═══════════════════════════════════════════════════════════════════════════
# УСТАНОВКА И НАСТРОЙКА
# ═══════════════════════════════════════════════════════════════════════════

check_raspberry_pi() {
    if [ ! -f /proc/device-tree/model ]; then
        log_warning "Не обнаружен Raspberry Pi, продолжаем..."
        return
    fi
    
    model=$(cat /proc/device-tree/model)
    log_info "Обнаружено устройство: $model"
}

install_docker() {
    log_step "Проверка Docker"
    
    if command -v docker &> /dev/null; then
        docker_version=$(docker --version)
        log_success "Docker уже установлен: $docker_version"
    else
        log_info "Docker не найден, начинаем установку..."
        
        log_info "Скачивание и установка Docker..."
        curl -fsSL https://get.docker.com -o /tmp/get-docker.sh
        sudo sh /tmp/get-docker.sh
        rm /tmp/get-docker.sh
        
        sudo usermod -aG docker $USER
        
        log_success "Docker установлен успешно!"
        log_warning "Необходимо перелогиниться для применения группы docker"
    fi
}

check_docker_compose() {
    log_step "Проверка Docker Compose"
    
    if docker compose version &> /dev/null; then
        compose_version=$(docker compose version)
        log_success "Docker Compose установлен: $compose_version"
    else
        log_error "Docker Compose не найден!"
        log_info "Попробуйте: sudo apt install docker-compose-plugin"
        exit 1
    fi
}

install_dependencies() {
    log_step "Установка системных зависимостей"
    
    log_info "Обновление списка пакетов..."
    sudo apt update
    
    packages="git curl wget vim htop net-tools usbutils"
    
    log_info "Установка пакетов: $packages"
    sudo apt install -y $packages
    
    log_success "Зависимости установлены"
}

# ═══════════════════════════════════════════════════════════════════════════
# СИНХРОНИЗАЦИЯ ВРЕМЕНИ (NTP)
# ═══════════════════════════════════════════════════════════════════════════
# Часы на Pi должны быть синхронизированы, иначе zenoh-router режет входящие
# данные ("Error treating timestamp ... exceeding delta 500ms is rejected") и
# ROS2/TF ломается ("extrapolation into the future").
# Дефолтный ntp.ubuntu.com из локальной сети 10.1.1.x часто недоступен,
# поэтому прописываем ru.pool.ntp.org (проверено) и FallbackNTP.

setup_time_sync() {
    log_step "Настройка синхронизации времени (NTP)"
    
    if command -v timedatectl &> /dev/null; then
        log_info "Включение NTP синхронизации..."
        sudo timedatectl set-ntp true 2>/dev/null || log_warning "Не удалось включить NTP через timedatectl"
        
        # Прописываем рабочие NTP-серверы (ntp.ubuntu.com недоступен из 10.1.1.x)
        TIMESYNCD_CONF="/etc/systemd/timesyncd.conf"
        if ! grep -q "ru.pool.ntp.org" "$TIMESYNCD_CONF" 2>/dev/null; then
            log_info "Прописываем рабочие NTP-серверы (ru.pool.ntp.org)..."
            sudo tee "$TIMESYNCD_CONF" > /dev/null << 'TIMESYNCDEOF'
[Time]
NTP=ru.pool.ntp.org 0.ru.pool.ntp.org 1.ru.pool.ntp.org
FallbackNTP=pool.ntp.org ntp.ubuntu.com
RootDistanceMaxSec=5
PollIntervalMinSec=32
PollIntervalMaxSec=2048
TIMESYNCDEOF
        else
            log_info "NTP-серверы уже настроены"
        fi
        
        log_info "Перезапуск systemd-timesyncd..."
        sudo systemctl restart systemd-timesyncd 2>/dev/null || log_warning "Не удалось перезапустить systemd-timesyncd"
        
        # Ожидаем синхронизацию (до 30с)
        log_info "Ожидание синхронизации времени..."
        for i in $(seq 1 30); do
            if timedatectl 2>/dev/null | grep -q "System clock synchronized: yes"; then
                break
            fi
            sleep 1
        done
        
        if timedatectl 2>/dev/null | grep -q "System clock synchronized: yes"; then
            log_success "Часы синхронизированы ✓"
        else
            log_warning "Часы пока не синхронизированы. Проверьте доступность NTP-серверов:"
            log_warning "  timeout 3 bash -c 'echo > /dev/udp/ru.pool.ntp.org/123'"
            log_warning "  Подробнее: scripts/maintenance/sync_time.sh --check"
        fi
    else
        log_warning "timedatectl не найден — пропускаем настройку NTP"
    fi
}

clone_repository() {
    log_step "Клонирование репозитория rob_box_project"
    
    REPO_DIR="$HOME/rob_box_project"

    # ROBBOX_SETUP_NO_GIT=1 — взять уже лежащую копию как есть (прогон в чистой ОС, проверка ветки).
    if [ "${ROBBOX_SETUP_NO_GIT:-0}" = 1 ]; then
        if [ -d "$REPO_DIR/scripts/setup" ]; then
            log_warning "ROBBOX_SETUP_NO_GIT=1: $REPO_DIR не обновляю из GitHub"
            return 0
        fi
        log_error "ROBBOX_SETUP_NO_GIT=1, но в $REPO_DIR нет копии репозитория"
        exit 1
    fi

    if [ -d "$REPO_DIR" ]; then
        log_warning "Репозиторий уже существует в $REPO_DIR"
        log_info "Обновляем до последней версии..."
        cd "$REPO_DIR"
        git fetch origin
        git checkout develop
        git pull origin develop
        log_success "Репозиторий обновлён"
    else
        log_info "Клонирование из GitHub..."
        git clone https://github.com/krikz/rob_box_project.git "$REPO_DIR"
        cd "$REPO_DIR"
        git checkout develop
        log_success "Репозиторий склонирован в $REPO_DIR"
    fi
}

# ═══════════════════════════════════════════════════════════════════════════
# MOTD (Message of the Day)
# ═══════════════════════════════════════════════════════════════════════════

setup_motd() {
    log_step "Настройка кастомного MOTD"
    
    MOTD_SCRIPT="/usr/local/bin/robbox-motd"
    
    log_info "Создание скрипта MOTD..."
    sudo tee "$MOTD_SCRIPT" > /dev/null << MOTDEOF
#!/bin/bash
# РОББОКС - Dynamic MOTD for $NODE_NAME

# Цвета
PURPLE='\033[0;35m'
CYAN='\033[0;36m'
GREEN='\033[0;32m'
YELLOW='\033[1;33m'
RED='\033[0;31m'
BLUE='\033[0;34m'
BOLD='\033[1m'
NC='\033[0m'

# Получение информации о системе
HOSTNAME=\$(hostname)
UPTIME=\$(uptime -p | sed 's/up //')
MEMORY=\$(free -h | awk '/^Mem:/ {print \$3 "/" \$2}')
DISK=\$(df -h / | awk 'NR==2 {print \$3 "/" \$2 " (" \$5 ")"}')
LOAD=\$(cat /proc/loadavg | awk '{print \$1", "\$2", "\$3}')

# Температура (если доступна)
if command -v vcgencmd &> /dev/null; then
    CPU_TEMP=\$(vcgencmd measure_temp 2>/dev/null | cut -d'=' -f2 || echo "N/A")
    VOLTAGE=\$(vcgencmd measure_volts core 2>/dev/null | cut -d'=' -f2 || echo "N/A")
else
    CPU_TEMP="N/A"
    VOLTAGE="N/A"
fi

# IP адреса
ETH_IP=\$(ip -4 addr show eth0 2>/dev/null | grep -oP '(?<=inet\s)\d+(\.\d+){3}' || echo "N/A")
WLAN_IP=\$(ip -4 addr show wlan0 2>/dev/null | grep -oP '(?<=inet\s)\d+(\.\d+){3}' || echo "N/A")

# Docker контейнеры
if command -v docker &> /dev/null; then
    DOCKER_RUNNING=\$(docker ps --format "{{.Names}}" 2>/dev/null | wc -l)
    DOCKER_TOTAL=\$(docker ps -a --format "{{.Names}}" 2>/dev/null | wc -l)
    DOCKER_STATUS="\${GREEN}\${DOCKER_RUNNING}\${NC}/\${DOCKER_TOTAL} running"
else
    DOCKER_STATUS="\${RED}Not installed\${NC}"
fi

# Логотип РОББОКС
echo -e "\${PURPLE}"
cat << 'LOGO'
    ╔═══════════════════════════════════════════════════════════════════╗
    ║                                                                   ║
    ║  ██████╗   ██████╗   ╔██████ ██████╗   ██████╗  ██╗  ██╗ ██████╗  ║
    ║  ██╔══██╗ ██╔═══██╗ ╔╩═══╗██ ██╔═══╩╗ ██╔═══██╗ ██║ ██╔╝██╔════╝  ║
    ║  ██████╔╝ ██║   ██║ ╚╗██████ ██████╔╝ ██║   ██║ █████╔╝ ██║       ║
    ║  ██╔═══╝  ██║   ██║ ╔██══╗██ ██╔══██╗ ██║   ██║ ██╔═██╗ ██║       ║
    ║  ██║      ╚██████╔╝ ╚╗██████ ██████╔╝ ╚██████╔╝ ██║  ██╗╚██████╗  ║
    ║  ╚═╝       ╚═════╝   ╚═════╝ ╚═════╝   ╚═════╝  ╚═╝  ╚═╝ ╚═════╝  ║
    ║                                                                   ║
    ╚═══════════════════════════════════════════════════════════════════╝
LOGO
echo -e "\${NC}"
echo -e "\${CYAN}              $NODE_EMOJI $NODE_NAME ($NODE_IP) $NODE_EMOJI\${NC}"
echo ""

# Системная информация
echo -e "\${BOLD}\${CYAN}SYSTEM INFO\${NC}"
echo -e "  \${BLUE}Hostname:\${NC}       \$HOSTNAME"
echo -e "  \${BLUE}Uptime:\${NC}         \$UPTIME"
echo -e "  \${BLUE}Load Average:\${NC}   \$LOAD"
echo -e "  \${BLUE}Memory:\${NC}         \$MEMORY"
echo -e "  \${BLUE}Disk Usage:\${NC}     \$DISK"
echo ""

# Температура и питание
if [ "\$CPU_TEMP" != "N/A" ]; then
    echo -e "\${BOLD}\${YELLOW}HARDWARE\${NC}"
    echo -e "  \${BLUE}CPU Temp:\${NC}       \$CPU_TEMP"
    echo -e "  \${BLUE}Core Voltage:\${NC}   \$VOLTAGE"
    echo ""
fi

# Сеть
echo -e "\${BOLD}\${GREEN}NETWORK\${NC}"
echo -e "  \${BLUE}Ethernet (eth0):\${NC}  \$ETH_IP"
echo -e "  \${BLUE}WiFi (wlan0):\${NC}     \$WLAN_IP"
echo ""

# Docker контейнеры
echo -e "\${BOLD}\${PURPLE}DOCKER CONTAINERS\${NC}"
echo -e "  \${BLUE}Status:\${NC}         \$DOCKER_STATUS"

if command -v docker &> /dev/null && [ \$DOCKER_RUNNING -gt 0 ]; then
    echo ""
    docker ps --format "  \${GREEN}✓\${NC} {{.Names}}\t{{.Status}}" 2>/dev/null | column -t -s \$'\t'
fi

echo ""
echo -e "\${CYAN}═══════════════════════════════════════════════════════════════\${NC}"
echo -e "\${CYAN}Quick Commands:\${NC}"
if [ -n "$DOCKER_COMPOSE_DIR" ]; then
    echo -e "  \${BLUE}rbstatus\${NC}          - Check containers status"
    echo -e "  \${BLUE}rblogs\${NC}            - View all container logs"
    echo -e "  \${BLUE}rbrestart\${NC}         - Restart all containers"
    echo -e "  \${BLUE}rbupdate\${NC}          - How the robot is updated (by deploy, not from the board)"
    echo -e "  \${BLUE}rbhealth\${NC}          - Complete system health check"
    echo -e "  \${BLUE}rbdebug\${NC}           - Show logs of failing containers"
else
    echo -e "  \${BLUE}rbcd\${NC}              - Go to project directory"
    echo -e "  \${BLUE}rbgit\${NC}             - Check git status"
fi
echo ""
echo -e "\${CYAN}More aliases:\${NC} Type \${GREEN}rbalias\${NC} to see all available commands"
echo -e "\${CYAN}═══════════════════════════════════════════════════════════════\${NC}"
echo ""
MOTDEOF
    
    sudo chmod +x "$MOTD_SCRIPT"
    
    # Отключаем стандартные MOTD скрипты
    log_info "Отключение стандартных MOTD скриптов..."
    if [ -d /etc/update-motd.d ]; then
        sudo chmod -x /etc/update-motd.d/* 2>/dev/null || true
    fi
    
    # Добавляем наш скрипт в профиль
    if ! grep -q "robbox-motd" "$HOME/.bashrc"; then
        log_info "Добавление MOTD в .bashrc..."
        echo "" >> "$HOME/.bashrc"
        echo "# РОББОКС Custom MOTD" >> "$HOME/.bashrc"
        echo "$MOTD_SCRIPT" >> "$HOME/.bashrc"
    fi
    
    log_success "Кастомный MOTD настроен!"
}

# ═══════════════════════════════════════════════════════════════════════════
# УСТАНОВКА РОББОКС BASH ALIASES
# ═══════════════════════════════════════════════════════════════════════════

install_robbox_aliases() {
    log_step "Установка РОББОКС Bash Aliases"
    
    # Файл переехал в scripts/maintenance/ — по старому пути scripts/robbox_aliases.sh шаг молча
    # пропускался, и 09.11 ни на одной из трёх Pi строки алиасов в ~/.bashrc не было (замер #4375).
    ALIASES_FILE="$HOME/rob_box_project/scripts/maintenance/robbox_aliases.sh"
    touch "$HOME/.bashrc"

    # Проверка существования файла
    if [ ! -f "$ALIASES_FILE" ]; then
        log_warning "Файл алиасов не найден: $ALIASES_FILE"
        log_warning "Пропускаю установку алиасов..."
        return
    fi

    # Старая строка с несуществующим путём — переписать на новый.
    if grep -q "rob_box_project/scripts/robbox_aliases.sh" "$HOME/.bashrc"; then
        sed -i 's#rob_box_project/scripts/robbox_aliases.sh#rob_box_project/scripts/maintenance/robbox_aliases.sh#g' "$HOME/.bashrc"
        log_info "Путь к алиасам в ~/.bashrc исправлен на scripts/maintenance/"
    fi

    # Проверка, не установлены ли уже
    if grep -q "scripts/maintenance/robbox_aliases.sh" "$HOME/.bashrc"; then
        log_success "РОББОКС aliases уже установлены!"
        return
    fi

    log_info "Добавление РОББОКС aliases в .bashrc..."

    cat >> "$HOME/.bashrc" << 'ALIASEOF'

# ═══════════════════════════════════════════════════════════════════════════
# 🤖 РОББОКС Bash Aliases
# ═══════════════════════════════════════════════════════════════════════════
if [ -f ~/rob_box_project/scripts/maintenance/robbox_aliases.sh ]; then
    source ~/rob_box_project/scripts/maintenance/robbox_aliases.sh
fi
ALIASEOF
    
    log_success "РОББОКС aliases установлены!"
    log_info "Будут доступны после перелогина или команды: source ~/.bashrc"
}

# ═══════════════════════════════════════════════════════════════════════════
# АВТОЗАПУСК DOCKER КОНТЕЙНЕРОВ
# ═══════════════════════════════════════════════════════════════════════════

setup_autostart() {
    if [ -z "$DOCKER_COMPOSE_DIR" ] || [ -z "$SERVICE_NAME" ]; then
        log_warning "Автозапуск Docker не настраивается для этого типа узла"
        return
    fi
    
    log_step "Настройка автозапуска Docker контейнеров"
    
    SERVICE_FILE="/etc/systemd/system/$SERVICE_NAME.service"
    local repo="$HOME/rob_box_project"
    local unit_src="$repo/host/$NODE_TYPE/$SERVICE_NAME.service"

    # Откуда берётся юнит robbox-<роль>.service (#4375), один источник на роль:
    #   vision — setup_vision_pi.sh (Restart, health-timer); его же переставляет L: Deploy and Verify
    #            через reinstall_vision_pi_systemd.sh, поэтому зовём тот же скрипт, а не пишем свой;
    #   <роль> с файлом host/<роль>/robbox-<роль>.service в репо — ставим файл как есть
    #            (sound — #4531, main — host/main/robbox-main.service из develop); этот же каталог host/<роль>/ едет в бандле релиза (ADR-0168);
    #   иначе — простой юнит ниже (запасной путь, если файла роли нет).
    if [ "$NODE_TYPE" = vision ] && [ -f "$repo/scripts/setup/reinstall_vision_pi_systemd.sh" ]; then
        log_info "Юнит Vision — из setup_vision_pi.sh (тот же, что ставит деплой)"
        bash "$repo/scripts/setup/reinstall_vision_pi_systemd.sh"
        log_success "Автозапуск настроен (robbox-vision.service + health-timer)"
        return
    fi
    if [ -f "$unit_src" ]; then
        log_info "Юнит из репо: host/$NODE_TYPE/$SERVICE_NAME.service"
        grep -q "^User=$USER$" "$unit_src" \
            || log_warning "в $unit_src пользователь не $USER — юнит ставится как есть, проверьте User= и пути"
        sudo install -m 0644 "$unit_src" "$SERVICE_FILE"
        sudo systemctl daemon-reload
        sudo systemctl enable "$SERVICE_NAME.service"
        log_success "Автозапуск настроен из $unit_src"
        return
    fi

    log_info "Создание systemd service (в host/$NODE_TYPE/ своего юнита нет)..."
    sudo tee "$SERVICE_FILE" > /dev/null << SERVICEEOF
[Unit]
Description=ROBBOX $NODE_NAME Docker Containers
After=docker.service network-online.target
# Wants=, а не Requires= (issue #5324): сбой первого старта docker не отменяет юнит,
# запуск повторяет Restart=on-failure. Повторы без предела.
Wants=docker.service
StartLimitIntervalSec=0

[Service]
Type=oneshot
RemainAfterExit=yes
Restart=on-failure
RestartSec=15
WorkingDirectory=$DOCKER_COMPOSE_DIR
# --pull never: старт при загрузке не зависит от сети и registry (образы кладёт деплой),
# как в robbox-vision.service из setup_vision_pi.sh (его сверяет L: Deploy and Verify).
# Окружение compose — то, с которым стек поднял деплой (#5324): его выбирает
# scripts/deploy/deployed_env.sh. С одним .env юнит собирал имена образов с голым
# тегом канала, а таких образов на плате нет. Скрипта в чекауте нет (ветка старше
# #5324) — запуск как раньше. В строке нет знаков доллара и процента: их подставил
# бы сам systemd.
ExecStart=/bin/bash -c 'if [ -f ../../scripts/deploy/deployed_env.sh ]; then exec /bin/bash ../../scripts/deploy/deployed_env.sh exec /usr/bin/docker compose up -d --pull never; fi; exec /usr/bin/docker compose up -d --pull never'
ExecStop=/usr/bin/docker compose down
User=$USER

[Install]
WantedBy=multi-user.target
SERVICEEOF
    
    log_info "Активация service..."
    sudo systemctl daemon-reload
    sudo systemctl enable $SERVICE_NAME.service
    
    log_success "Автозапуск настроен!"
    log_info "Контейнеры будут автоматически запускаться при загрузке системы"
}

# ═══════════════════════════════════════════════════════════════════════════
# ZRAM SWAP (issue #2621)
# ═══════════════════════════════════════════════════════════════════════════
# Vision Pi — 8 ГБ RAM и 13 контейнеров, свопа по умолчанию нет вообще.
# Когда MemAvailable доходит до нуля, ядру некуда вытеснять анонимные
# страницы: узел перестаёт отвечать по ssh, и единственный выход —
# перезагрузка, которая стирает улики. Замер 15.09.2026: MemAvailable
# падал 1206 → 416 МБ за 27 минут, page cache вытеснялся 1230 → 513 МБ.
#
# zram — сжатый своп в самой RAM (zstd, ~3:1). Он НЕ лечит причину
# (см. #2609 — 1.6 ГБ мёртвого CUDA-torch в voice-assistant), но даёт
# окно, в котором узел тормозит, а не умирает, и его можно
# диагностировать живьём.
#
# PERCENT=25 → ~2 ГБ ёмкости свопа, реально занимающих ~700 МБ RAM
# при типичном сжатии. Сознательно консервативно: сам zram тоже живёт
# в памяти, и на узле, который уже у края, забирать больше опасно.
#
# swappiness=100 — для zram намеренно высокий (дефолт 60): вытеснение
# идёт в RAM, а не на SD-карту, поэтому оно дёшево и предпочтительнее
# выбрасывания page cache. page-cluster=0 отключает readahead свопа:
# zram распаковывает постранично, батчинг только тратит такты.

setup_zram_swap() {
    log_step "Настройка zram-свопа (issue #2621)"

    local sysctl_file="/etc/sysctl.d/99-robbox-zram.conf"

    # Идемпотентность: zram-tools уже настроен — только досогласуем sysctl.
    if systemctl is-enabled zramswap.service &> /dev/null; then
        log_success "zram-tools уже включён"
    else
        log_info "Установка zram-tools..."
        if ! sudo apt install -y zram-tools; then
            log_error "Не удалось установить zram-tools — узел останется без свопа"
            log_warning "Проверьте вручную: sudo apt install zram-tools"
            return 0   # не валим всю установку узла из-за свопа
        fi
    fi

    log_info "Конфигурация /etc/default/zramswap (zstd, 25% RAM)..."
    sudo tee /etc/default/zramswap > /dev/null << 'ZRAMEOF'
# Managed by rob_box setup_node.sh (issue #2621) — правки перетираются при
# повторном прогоне скрипта. Менять здесь: scripts/setup/setup_node.sh
ALGO=zstd
PERCENT=25
PRIORITY=100
ZRAMEOF

    log_info "Конфигурация sysctl ($sysctl_file)..."
    sudo tee "$sysctl_file" > /dev/null << 'SYSCTLEOF'
# Managed by rob_box setup_node.sh (issue #2621)
# Своп живёт в RAM (zram), а не на SD-карте — вытеснять дёшево.
vm.swappiness = 100
# zram распаковывает постранично: readahead свопа бесполезен.
vm.page-cluster = 0
SYSCTLEOF

    sudo sysctl -p "$sysctl_file" > /dev/null 2>&1 || log_warning "sysctl -p вернул ошибку"

    log_info "Перезапуск zramswap..."
    sudo systemctl enable zramswap.service &> /dev/null || true
    sudo systemctl restart zramswap.service || log_warning "Не удалось перезапустить zramswap"

    # Проверка результата — без неё молчаливый отказ выглядит как успех.
    if grep -q zram /proc/swaps 2>/dev/null; then
        local zram_size
        zram_size=$(awk '/zram/ {printf "%.1f ГБ", $3/1048576}' /proc/swaps | head -1)
        log_success "zram-своп активен: $zram_size"
        log_info "Проверка: cat /proc/swaps; zramctl"
    else
        log_error "zram-своп НЕ активен — /proc/swaps пуст"
        log_warning "Узел остался без свопа, см. issue #2621"
        log_warning "Диагностика: systemctl status zramswap; journalctl -u zramswap"
    fi
}

# ═══════════════════════════════════════════════════════════════════════════
# СПЕЦИФИЧНАЯ НАСТРОЙКА ДЛЯ РАЗНЫХ ТИПОВ УЗЛОВ
# ═══════════════════════════════════════════════════════════════════════════

setup_node_specific() {
    log_step "Специфичная настройка для $NODE_NAME"
    
    case "$NODE_TYPE" in
        vision)
            setup_vision_node
            ;;
        main)
            setup_main_node
            ;;
        sensor-hub)
            setup_sensor_hub
            ;;
        manipulator)
            setup_manipulator_node
            ;;
        custom)
            setup_custom_node
            ;;
        sound)
            setup_sound_node
            ;;
    esac
}

# ═══════════════════════════════════════════════════════════════════════════
# HAILO AI HAT (PCIe, Hailo-8)
# ═══════════════════════════════════════════════════════════════════════════
# HailoRT 4.24.0. Драйвер ставится DKMS-пакетом `hailort-pcie-driver`
# (firmware теперь внутри него — отдельного hailofw в 4.24 больше нет),
# runtime — `hailort`. Оба .deb лежат в паке на katana (/opt/rob_box/vendor), публично их нет;
# ожидаем их предзаложенными в /opt/rob_box/vendor/ платы (docs/deployment/hailo-vendor-artifacts.md §4.2).
# Python-биндинг (hailo_platform) на хост НЕ ставится — он нужен только
# внутри контейнера vision-hailo (см. docker/vision/vision-hailo/Dockerfile,
# ADR-0099 §2.2).
#
# Идемпотентность: скрипт можно запускать многократно. Каждый компонент
# проверяется отдельно — если он уже стоит и версия совпадает, пропускаем;
# доустанавливаем только недостающее. Железки нет — просто пропускаем.
# ═══════════════════════════════════════════════════════════════════════════

setup_hailo_ai_hat() {
    local hailo_version="4.24.0"
    local vendor="/opt/rob_box/vendor"
    local hailo_driver_deb="${vendor}/hailort-pcie-driver_${hailo_version}_all.deb"
    local hailo_rt_deb="${vendor}/hailort_${hailo_version}_arm64.deb"

    log_step "Настройка Hailo AI HAT (v${hailo_version})"

    # lspci нужен для проверки наличия железки
    if ! command -v lspci &> /dev/null; then
        log_info "Устанавливаем pciutils (lspci)..."
        sudo apt-get install -y pciutils
    fi

    if ! lspci 2>/dev/null | grep -qi "Hailo"; then
        log_info "Hailo AI HAT не обнаружен на PCIe — настройка не требуется"
        return 0
    fi

    log_success "Hailo AI HAT обнаружен:"
    lspci 2>/dev/null | grep -i "Hailo" | sed 's/^/  /'

    if [ ! -f "$hailo_driver_deb" ] || [ ! -f "$hailo_rt_deb" ]; then
        log_warning "Отсутствуют .deb HailoRT ${hailo_version} в ${vendor}/"
        log_warning "Скопируйте их с katana (там тот же каталог) и перезапустите setup:"
        log_warning "  - hailort-pcie-driver_${hailo_version}_all.deb"
        log_warning "  - hailort_${hailo_version}_arm64.deb"
        log_warning "Команды и что делать, если их нет и там, — docs/deployment/hailo-vendor-artifacts.md, §3а и §4.2."
        return 0
    fi

    # Сборочные инструменты + заголовки ядра (для DKMS-сборки драйвера)
    local headers="/usr/src/linux-headers-$(uname -r)"
    if [ ! -d "$headers" ]; then
        log_info "Устанавливаем build-essential, dkms и linux-headers-$(uname -r)..."
        sudo apt-get update
        sudo apt-get install -y build-essential dkms "linux-headers-$(uname -r)"
    elif ! command -v dkms &> /dev/null || ! command -v gcc &> /dev/null; then
        log_info "Устанавливаем build-essential и dkms..."
        sudo apt-get install -y build-essential dkms
    fi

    # #3090: без metapackage linux-headers-raspi unattended-upgrades ставит
    # новый kernel без headers → DKMS не пересобирает hailo_pci → после ребута
    # нет /dev/hailo0. С метапакетом headers едут вместе с каждым kernel.
    # (Тот же шаг делает scripts/setup/ensure_hailo_driver.sh на каждом деплое.)
    # shellcheck disable=SC2016  # ${Status} — формат dpkg-query
    if dpkg-query -W -f='${Status}' linux-image-raspi 2>/dev/null | grep -q '^install ok installed$' \
       && ! dpkg-query -W -f='${Status}' linux-headers-raspi 2>/dev/null | grep -q '^install ok installed$'; then
        log_info "Устанавливаем linux-headers-raspi (headers для будущих kernel-апгрейдов, #3090)..."
        sudo apt-get install -y linux-headers-raspi \
            || log_warning "linux-headers-raspi не установился — следующий kernel-апгрейд может снова сломать Hailo-драйвер"
    fi

    # 1) Драйвер + firmware: hailort-pcie-driver (DKMS).
    # В 4.24 firmware переехал внутрь драйвера; старый hailofw (4.20.x) владеет
    # /etc/modprobe.d/hailo_pci.conf и конфликтует — снимаем перед установкой.
    if dpkg -l hailofw 2>/dev/null | grep -q '^ii'; then
        log_info "Снимаем старый hailofw (firmware теперь в hailort-pcie-driver)..."
        sudo apt-get remove -y hailofw
    fi
    if modinfo hailo_pci 2>/dev/null | grep -q "version:.*${hailo_version}"; then
        log_success "Драйвер hailo_pci ${hailo_version} уже установлен"
    else
        log_info "Устанавливаем hailort-pcie-driver ${hailo_version} (DKMS-сборка)..."
        sudo apt-get install -y "$hailo_driver_deb"
        log_success "Драйвер и firmware установлены"
    fi

    # 2) HailoRT (runtime + hailortcli)
    if command -v hailortcli &> /dev/null && hailortcli --version 2>/dev/null | grep -q "${hailo_version}"; then
        log_success "HailoRT ${hailo_version} уже установлен"
    else
        log_info "Устанавливаем HailoRT ${hailo_version}..."
        sudo apt-get install -y "$hailo_rt_deb"
        log_success "HailoRT установлен"
    fi

    # 3) Загружаем драйвер и проверяем связь с устройством
    if [ ! -e /dev/hailo0 ]; then
        log_info "Загружаем модуль hailo_pci..."
        sudo modprobe hailo_pci || log_warning "Не удалось загрузить hailo_pci (см. dmesg | grep hailo)"
    fi

    if [ -e /dev/hailo0 ] && command -v hailortcli &> /dev/null; then
        if hailortcli fw-control identify > /tmp/hailo_identify.txt 2>&1; then
            log_success "Hailo-8 работает:"
            grep -E "Firmware Version|Board Name|Device Architecture" /tmp/hailo_identify.txt | sed 's/^/  /'
        else
            log_warning "hailortcli не смог определить устройство:"
            sed 's/^/  /' /tmp/hailo_identify.txt
        fi
    else
        log_warning "Устройство /dev/hailo0 не появилось — проверьте: dmesg | grep hailo"
    fi
}

setup_vision_node() {
    log_info "Настройка Vision Pi..."
    log_info "Проверка USB устройств..."
    
    # OAK-D камера
    if lsusb | grep -q "03e7"; then
        log_success "✓ OAK-D камера обнаружена"
    else
        log_warning "! OAK-D камера не найдена (подключите позже)"
    fi
    
    # LSLidar
    if lsusb | grep -q "10c4:ea60"; then
        log_success "✓ LSLidar обнаружен"
    else
        log_warning "! LSLidar не найден (подключите позже)"
    fi
    
    # ReSpeaker с 19.10.2026 живёт на Sound Pi (ADR-0159) — здесь его не ждём.
    
    log_info "Проверка SPI для LED матрицы..."
    if grep -q "dtparam=spi=on" /boot/firmware/config.txt 2>/dev/null || grep -q "dtparam=spi=on" /boot/config.txt 2>/dev/null; then
        log_success "✓ SPI уже включен"
    else
        log_warning "! SPI не включен, добавьте в config.txt: dtparam=spi=on"
    fi

    # Hailo AI HAT (PCIe)
    if [ "${ROBBOX_SETUP_SKIP_HW:-0}" = 1 ]; then
        log_warning "ROBBOX_SETUP_SKIP_HW=1: Hailo AI HAT пропущен (нужно железо)"
    else
        setup_hailo_ai_hat
    fi

    setup_docker_registry
    setup_chrony_role vision

    # zram-своп: Vision Pi держит 13 контейнеров на 8 ГБ без свопа (#2621).
    # Функция общая — её можно звать и из setup_main_node, если Main Pi
    # упрётся в ту же стену.
    setup_zram_swap
}

setup_main_node() {
    log_info "Настройка Main Pi: zenoh-роутер, навигация, ros2_control (CAN)..."

    # can-utils на хост — для диагностики (candump, cansend), как alsa-utils на Sound Pi.
    log_info "Установка can-utils (candump/cansend для диагностики CAN на хосте)..."
    if sudo apt install -y can-utils >/dev/null 2>&1; then
        log_success "can-utils установлен"
    else
        log_warning "can-utils не установился — диагностика CAN только из контейнера ros2-control"
    fi

    # Сеть как на работающей плате (замер 10.12.2026): eth0 metric 100, wlan0 metric 600. До #5369 этот шаг был
    # только у Sound Pi, а netplan на Main Pi писали руками.
    if [ "${ROBBOX_SETUP_SKIP_HW:-0}" = 1 ]; then
        log_warning "ROBBOX_SETUP_SKIP_HW=1: netplan Main Pi пропущен (нужно железо)"
    else
        setup_board_network
    fi
    setup_docker_registry
    # Main Pi — сервер времени для Vision и Sound (ADR-0137).
    setup_chrony_role main
    # CAN для VESC (host/main/install_host_scripts.sh → can-setup.service) ставится отдельно:
    # без CAN-шилда юнит падает при каждой загрузке. На живом Main Pi он есть (замер 09.11).
    # На чистой карте скрипт дописывает оверлеи CAN в config.txt (#5369); они действуют после перезагрузки.
    log_info "CAN (VESC): sudo bash ~/rob_box_project/host/main/install_host_scripts.sh — только с CAN-шилдом."
    log_info "  На чистой карте скрипт дописывает оверлеи в config.txt и просит перезагрузить плату."
    log_success "Базовая настройка Main Pi завершена"
}

setup_sensor_hub() {
    log_info "Настройка платы датчиков (модуль YD-RP2040)..."
    log_info "Прошивка живёт в отдельном репозитории:"
    log_info "  https://github.com/krikz/robot_sensor_hub"
    log_info "Хост-сторона — perception_bridge на Sound Pi (USB модуля,"
    log_info "profile sensors, сервис sensor-bridge в docker/sound/docker-compose.yaml):"
    log_info "  bash setup_node.sh sound"
    log_success "Инструкции добавлены"
}

# ═══════════════════════════════════════════════════════════════════════════
# SOUND PI (ADR-0159): ReSpeaker + голосовой стек + SuperCollider + сенсорный хаб
# ═══════════════════════════════════════════════════════════════════════════
# Третий узел робота. Сюда переезжают с Vision Pi контейнеры, привязанные к
# ReSpeaker (voice-assistant, supercollider), и
# perception_bridge (образ perception) — обычная ROS-нода, говорящая с ESP32 по serial через
# TTL-USB конвертер (от агента-моста отказались, решение Шифу 19.10.2026). LED-матрица
# остаётся на Vision Pi (SPI), общение с ней — по ROS-топикам через Zenoh.
#
# Что делает эта роль (всё идемпотентно, повторный запуск безопасен):
#   1. netplan: eth0 metric 100 (основной) + wlan0 metric 600 (резерв) —
#      тот же 01-netcfg.yaml, что реально лежит на Vision Pi (снят 19.10.2026).
#      50-cloud-init.yaml (только wlan0, hidden SSID) не трогаем: netplan
#      сливает файлы по имени интерфейса, а cloud-init свой файл перезаписывает.
#   2. /boot/firmware/config.txt: usb_max_current_enable=1 (ReSpeaker + TTL
#      конвертер на USB), enable_uart=1 (запасной путь к ESP32 по GPIO UART).
#   3. udev: стабильное имя /dev/sensor_hub для TTL-USB конвертера, чтобы
#      compose не зависел от номера ttyUSBN.
#   4. alsa-utils на хост — для диагностики (aplay -l / arecord -l; на Vision
#      Pi их нет, и каждый раз приходится лезть внутрь контейнера).
#   5. zram-своп — та же функция, что для Vision Pi (#2621, ADR-0111):
#      voice-assistant один держит mem_limit 5g на 8 ГБ узле.
#   6. /etc/docker/daemon.json: insecure-registries 192.168.2.122:5000 — как на
#      Vision Pi; без него деплой с registry_source=local не тянет образы.
#      Ключ дописывается к существующему файлу, docker перезапускается только
#      при изменении.
#   7. chrony (--role sound): время ведёт Main Pi, как на Vision Pi (ADR-0137).

# Пароль Wi-Fi бортовой сети (решение Шифу 09.11): не хранится ни в репо, ни в файле на хосте.
# Его вводит человек в консоли (read -s, без эха, в лог не пишется). Без TTY (curl | bash) —
# только через переменную окружения на один запуск: ROBBOX_WIFI_PSK=… bash setup_node.sh <роль>.
# Пароль печатается в stdout (для подстановки), сообщения — в stderr.
# Шаг сети общий для Sound Pi и Main Pi (#5369): setup_board_network.
WIFI_SSID="${ROBBOX_WIFI_SSID:-ROS2}"

read_wifi_psk() {
    if [ -n "${ROBBOX_WIFI_PSK:-}" ]; then
        printf '%s' "$ROBBOX_WIFI_PSK"
        return 0
    fi
    if [ ! -t 0 ]; then
        log_error "Нужен пароль Wi-Fi сети \"$WIFI_SSID\" для netplan, а терминала нет (curl | bash или без TTY)." >&2
        log_error "Передайте его на один запуск, он нигде не сохранится:" >&2
        log_error "  ROBBOX_WIFI_PSK='<пароль>' bash ~/rob_box_project/scripts/setup/setup_node.sh ${NODE_TYPE:-<роль>}" >&2
        log_error "(пробел перед командой не даст ей попасть в историю bash при HISTCONTROL=ignorespace)" >&2
        return 1
    fi
    local psk=""
    read -r -s -p "Пароль Wi-Fi сети \"$WIFI_SSID\" (ввод не отображается): " psk
    echo "" >&2
    if [ -z "$psk" ]; then
        log_error "Пустой пароль — netplan не записан" >&2
        return 1
    fi
    printf '%s' "$psk"
}

# Экранирование строки для YAML в двойных кавычках: \ и ".
yaml_dq() {
    local v="${1//\\/\\\\}"
    printf '%s' "${v//\"/\\\"}"
}

# Сеть платы: netplan 01-netcfg.yaml, одна схема для Sound Pi и Main Pi.
# Разница одна — ждёт ли загрузка кабель (поле optional у eth0):
#   Main Pi  — optional: false. Так на работающей плате (замер 10.12.2026): network-online.target ждёт адрес
#              на eth0, а за ним стартует стек (host/main/robbox-main.service, #4531);
#   Sound Pi — optional: true (ADR-0159): плата загружается и без кабеля.
# wlan0 у обеих — optional: true: резервный канал загрузку не держит.
setup_board_network() {
    log_step "Настройка сети ${NODE_NAME}: eth0 (metric 100) + wlan0 (metric 600)"

    local eth0_optional=true
    if [ "$NODE_TYPE" = main ]; then
        eth0_optional=false
    fi
    local netplan_file="${ROBBOX_NETPLAN_FILE:-/etc/netplan/01-netcfg.yaml}"
    if [ -f "$netplan_file" ] && sudo grep -q "route-metric: 100" "$netplan_file"; then
        log_info "$netplan_file уже содержит eth0 metric 100 — пропускаю"
    else
        local psk_yaml ssid_yaml
        psk_yaml="$(read_wifi_psk)" || return 1
        psk_yaml="$(yaml_dq "$psk_yaml")"
        ssid_yaml="$(yaml_dq "$WIFI_SSID")"
        # umask 077: файл с паролем ни на миг не читаем для всех (раньше tee создавал его 0644, потом chmod).
        (umask 077; sudo tee "$netplan_file" > /dev/null) << NETPLANEOF
# ROBBOX ${NODE_NAME} (scripts/setup/setup_node.sh). Схема одна для плат робота:
# eth0 — основной канал данных (metric 100), wlan0 — резерв/SSH (metric 600).
# При подключённом кабеле весь трафик идёт через eth0, без кабеля — через wlan0.
network:
  version: 2
  ethernets:
    eth0:
      dhcp4: true
      dhcp-identifier: mac
      optional: ${eth0_optional}
      dhcp4-overrides:
        route-metric: 100
      nameservers:
        addresses: [8.8.8.8, 8.8.4.4]
  wifis:
    wlan0:
      dhcp4: true
      dhcp-identifier: mac
      optional: true
      access-points:
        "${ssid_yaml}":
          password: "${psk_yaml}"
      dhcp4-overrides:
        route-metric: 600
      nameservers:
        addresses: [8.8.8.8, 8.8.4.4]
NETPLANEOF
        unset psk_yaml
        sudo chmod 600 "$netplan_file"
        log_info "Применяю netplan (SSH по wlan0 не рвётся: адрес wlan0 не меняется)..."
        if sudo netplan apply; then
            log_success "netplan применён"
        else
            log_error "netplan apply завершился с ошибкой — проверьте: sudo netplan --debug generate"
            return 1
        fi
    fi

    echo ""
    log_info "Маршруты по умолчанию (ожидаем eth0 metric 100, wlan0 metric 600):"
    ip route show | grep default || log_warning "default-маршрутов нет"
    if ip -br link show eth0 2>/dev/null | grep -q " UP "; then
        log_success "eth0 поднят: $(ip -4 -br addr show eth0 | awk '{print $3}')"
    else
        log_warning "eth0 без линка — подключите кабель; адрес ${NODE_IP} закрепите в DHCP роутера по MAC eth0"
    fi
}

setup_sound_boot_config() {
    log_step "Настройка /boot/firmware/config.txt (USB power, UART)"
    local cfg="/boot/firmware/config.txt"
    [ -f "$cfg" ] || cfg="/boot/config.txt"
    if [ ! -f "$cfg" ]; then
        log_warning "config.txt не найден — пропускаю"
        return 0
    fi
    local changed=0
    if ! grep -q '^usb_max_current_enable=1' "$cfg"; then
        echo 'usb_max_current_enable=1' | sudo tee -a "$cfg" > /dev/null
        changed=1
        log_info "Добавлено usb_max_current_enable=1 (ReSpeaker + TTL-USB на одном хабе)"
    fi
    if ! grep -q '^enable_uart=1' "$cfg"; then
        echo 'enable_uart=1' | sudo tee -a "$cfg" > /dev/null
        changed=1
        log_info "Добавлено enable_uart=1 (запасной путь к ESP32 через GPIO UART /dev/ttyAMA0)"
    fi
    if [ "$changed" -eq 1 ]; then
        log_warning "config.txt изменён — для применения нужна перезагрузка"
    else
        log_success "config.txt уже настроен"
    fi
}

setup_sound_udev() {
    log_step "udev: постоянное имя /dev/sensor_hub для платы датчиков"
    # Правило лежит в чекауте: модуль YD-RP2040 по своему USB (2e8a:800a) и ходовые TTL-USB
    # конвертеры к разъёму UART платы. На работающей плате тот же файл держит равным чекауту
    # шаг деплоя scripts/deploy/sync_host_files.sh.
    local src="$HOME/rob_box_project/host/sound/udev/99-robbox-sensor-hub.rules"
    local dir="${ROBBOX_UDEV_RULES_DIR:-/etc/udev/rules.d}"
    local rule="$dir/99-robbox-sensor-hub.rules"
    if [ ! -f "$src" ]; then
        log_warning "$src не найден — правило /dev/sensor_hub не установлено"
        return 0
    fi
    # Сравниваем содержимое, а не наличие файла: правило из PR-1 знало только
    # CH340 и на SoundPi уже стоит — «файл есть, пропускаю» не доставило бы новые строки.
    if [ -f "$rule" ] && cmp -s "$src" "$rule"; then
        log_info "$rule уже актуально — пропускаю"
        return 0
    fi
    if ! sudo install -m 0644 "$src" "$rule"; then
        log_warning "udev: $rule не установлен — у платы датчиков не будет имени /dev/sensor_hub"
        return 0
    fi
    sudo udevadm control --reload-rules && sudo udevadm trigger
    log_success "udev-правило установлено/обновлено: $rule"
}

# Локальный registry на katana — insecure-registries в daemon.json. Нужен всем трём
# ролям: compose тянет ${SERVICE_IMAGE_PREFIX}=192.168.2.122:5000/krikz/rob_box (docker/<роль>/.env).
# До #4375 шаг был только у Sound Pi, а другого установщика daemon.json в репо нет (замер 09.11:
# на всех трёх Pi в daemon.json есть 192.168.2.122:5000). SOUND_* принимаются как старые имена.
LOCAL_REGISTRY="${LOCAL_REGISTRY:-${SOUND_LOCAL_REGISTRY:-192.168.2.122:5000}}"
DAEMON_JSON="${DAEMON_JSON:-${SOUND_DAEMON_JSON:-/etc/docker/daemon.json}}"

setup_docker_registry() {
    log_step "Docker: insecure-registry $LOCAL_REGISTRY (daemon.json)"
    local tmp verdict
    tmp="$(mktemp)"
    # Python, а не sed: daemon.json может уже содержать чужие ключи
    # (log-driver, mtu…) — их нельзя затирать. Битый JSON → rc!=0, файл не трогаем.
    # python3 БЕЗ sudo: daemon.json читается всем (0644), а писать в $tmp надо от
    # своего пользователя — root не открывает на запись чужой файл в /tmp
    # (fs.protected_regular=2 на Sound Pi, замер 20.10.2026), sudo нужен только
    # для install ниже.
    if ! verdict="$(python3 - "$DAEMON_JSON" "$LOCAL_REGISTRY" "$tmp" << 'PYEOF'
import json, os, sys
path, registry, out = sys.argv[1:4]
cfg = {}
if os.path.exists(path):
    raw = open(path, encoding="utf-8").read().strip()
    if raw:
        cfg = json.loads(raw)
regs = cfg.get("insecure-registries", [])
if registry in regs:
    print("unchanged")
else:
    cfg["insecure-registries"] = list(regs) + [registry]
    with open(out, "w", encoding="utf-8") as f:
        json.dump(cfg, f, indent=2, ensure_ascii=False)
        f.write("\n")
    print("changed")
PYEOF
    )"; then
        rm -f "$tmp"
        log_error "$DAEMON_JSON не прочитан или не разобран как JSON — не трогаю, поправьте руками"
        return 1
    fi
    if [ "$verdict" = "unchanged" ]; then
        rm -f "$tmp"
        log_success "$LOCAL_REGISTRY уже в $DAEMON_JSON — docker не перезапускаю"
        return 0
    fi
    sudo mkdir -p "$(dirname "$DAEMON_JSON")"
    sudo install -m 0644 "$tmp" "$DAEMON_JSON"
    rm -f "$tmp"
    log_info "Записан $DAEMON_JSON, перезапускаю docker (контейнеры на узле перезапустятся)..."
    sudo systemctl restart docker
    log_success "insecure-registries: $LOCAL_REGISTRY"
}

# chrony на хосте (ADR-0137): Main Pi — сервер времени, Vision и Sound — его клиенты.
# До #4375 шаг был только у Sound Pi (замер 09.11: chrony стоит на всех трёх, ставили руками).
# Скрипт сам идемпотентен; его код 2/3 (не синхронизировано / chronyd не
# отвечает) не должен ронять остальную настройку узла — только предупреждаем.
setup_chrony_role() {
    local role="$1"
    log_step "Синхронизация времени: chrony --role $role"
    local script="$HOME/rob_box_project/scripts/maintenance/setup_chrony.sh"
    if [ ! -f "$script" ]; then
        log_warning "$script не найден — chrony не настроен"
        return 0
    fi
    if sudo bash "$script" --role "$role"; then
        log_success "chrony настроен (role=$role)"
    else
        log_warning "setup_chrony.sh --role $role завершился с ошибкой — проверьте: bash $script --check"
    fi
}

setup_sound_node() {
    log_info "Настройка Sound Pi (ADR-0159)..."

    log_info "Проверка USB устройств..."
    if lsusb | grep -q "2886:0018"; then
        log_success "✓ ReSpeaker 4 Mic Array обнаружен"
    else
        log_warning "! ReSpeaker не найден — переткните его с Vision Pi (голосовой стек без него не стартует)"
    fi
    # Плата датчиков (модуль YD-RP2040 по своему USB) и CH343 дают /dev/ttyACMN, CH340/CP210x/FTDI — /dev/ttyUSBN
    if ls /dev/ttyUSB* /dev/ttyACM* >/dev/null 2>&1; then
        log_success "✓ Плата датчиков или TTL-USB конвертер: $(ls /dev/ttyUSB* /dev/ttyACM* 2>/dev/null | tr '\n' ' ')"
    else
        log_warning "! /dev/ttyUSB*, /dev/ttyACM* нет — плату датчиков подключите позже"
    fi

    log_info "Установка alsa-utils (aplay/arecord для диагностики на хосте)..."
    if sudo apt install -y alsa-utils >/dev/null 2>&1; then
        log_success "alsa-utils установлен"
    else
        log_warning "alsa-utils не установился — диагностика звука только из контейнера"
    fi

    if [ "${ROBBOX_SETUP_SKIP_HW:-0}" = 1 ]; then
        log_warning "ROBBOX_SETUP_SKIP_HW=1: netplan, config.txt и udev Sound Pi пропущены (нужно железо)"
    else
        setup_board_network
        setup_sound_boot_config
        setup_sound_udev
    fi
    setup_docker_registry
    setup_chrony_role sound

    # Каталоги ресурсного пака — те же пути, что на Vision Pi, чтобы
    # docker/sound/docker-compose.yaml монтировал их без переименований
    # (/opt/rob_box/{models,samples,scores}; содержимое кладёт
    # apply_resource_pack.sh на шаге деплоя, не этот скрипт).
    sudo mkdir -p /opt/rob_box/models /opt/rob_box/samples /opt/rob_box/scores
    sudo chown -R "$USER:$USER" /opt/rob_box
    log_success "Каталоги /opt/rob_box/{models,samples,scores} готовы (пустые — наполнит деплой)"

    # 5 ГБ voice-assistant на 8 ГБ узле — без свопа будет то же, что на
    # Vision Pi до #2621.
    setup_zram_swap
}

setup_manipulator_node() {
    log_warning "Manipulator узел в разработке!"
    log_info "Эта функциональность будет доступна позже"
}

setup_custom_node() {
    log_info "Пользовательская настройка..."
    log_info "Вы можете настроить этот узел вручную"
    log_info "Репозиторий склонирован в ~/rob_box_project"
}

# ═══════════════════════════════════════════════════════════════════════════
# АГЕНТ ДОСТАВКИ CHUANGONG (ADR-0168, фаза B)
# ═══════════════════════════════════════════════════════════════════════════
# Ставит host/chuangong/install.sh: python3-yaml, python3-cryptography, код агента,
# /opt/rob_box/releases, /var/lib/chuangong, /etc/chuangong/chuangong.env (режим observe), юниты.
# Внедрение постоянное (решение Шифу): install.sh всегда вызывается с --enable, таймер включается
# на каждом узле main|vision|sound — оператор передаёт только тип узла. Агент в режиме observe
# только смотрит релиз в реестре и докладывает; ничего не скачивает и не переключает. Ключ
# проверки подписи всегда берём из репо — host/chuangong/keys/release.pub (без ключа агент
# докладывал бы fetch_error: no_pubkey).

setup_chuangong() {
    case "$NODE_TYPE" in
        main|vision|sound) ;;
        *) return 0 ;;
    esac
    log_step "Агент доставки chuangong (ADR-0168, observe)"
    local installer="$HOME/rob_box_project/host/chuangong/install.sh"
    if [ ! -f "$installer" ]; then
        log_warning "$installer не найден — агент не установлен"
        return 0
    fi
    local robot_id
    robot_id="$(sed -n 's/^ROBOT_ID=//p' "$DOCKER_COMPOSE_DIR/.env" 2>/dev/null | head -n 1)"
    local pubkey="$HOME/rob_box_project/host/chuangong/keys/release.pub"
    local args=(--node "$NODE_TYPE" --robot-id "${robot_id:-RBXU100001}" --enable --pubkey "$pubkey")
    if sudo CHUANGONG_USER="$USER" bash "$installer" "${args[@]}"; then
        log_success "chuangong установлен (таймер: включён, режим observe)"
    else
        log_warning "Установка chuangong завершилась с ошибкой — остальная настройка узла не затронута"
    fi
}

# ═══════════════════════════════════════════════════════════════════════════
# NEEDRESTART: ТОЛЬКО СПИСОК СЛУЖБ (#5364)
# ═══════════════════════════════════════════════════════════════════════════
# Ubuntu после автоматического обновления библиотек сама перезапускает службы, которые ими пользуются
# (needrestart в «режиме Ubuntu»). На работающем роботе это сеть, время, containerd и служба Hailo.
# Замер 10.12.2026, Vision Pi, 03:30:57Z: 15 служб за две секунды, детекции пропали на 8 минут.
# Файл host/common/needrestart/50-robbox.conf переводит needrestart в режим списка. Обновления ставятся
# как раньше; новая библиотека начинает действовать после перезагрузки платы.
# На работающей плате тот же файл держит в порядке шаг деплоя scripts/deploy/sync_host_files.sh.

setup_needrestart() {
    log_step "needrestart: только список служб, без перезапуска (#5364)"
    local src="$HOME/rob_box_project/host/common/needrestart/50-robbox.conf"
    local dir="${ROBBOX_NEEDRESTART_DIR:-/etc/needrestart/conf.d}"
    if [ ! -f "$src" ]; then
        log_warning "$src не найден — needrestart не настроен"
        return 0
    fi
    if [ ! -d "$dir" ]; then
        log_info "needrestart не установлен ($dir нет) — настраивать нечего"
        return 0
    fi
    if sudo install -m 0644 "$src" "$dir/50-robbox.conf"; then
        log_success "needrestart: после обновления библиотек службы сами не перезапускаются"
    else
        log_warning "needrestart: файл не установлен — после обновления библиотек Ubuntu сама перезапустит службы"
    fi
}

# ═══════════════════════════════════════════════════════════════════════════
# КЛЮЧИ SSH: ОДИН СПИСОК НА ВСЕ ПЛАТЫ (#5400)
# ═══════════════════════════════════════════════════════════════════════════
# Кто входит на платы, записано в host/common/ssh/authorized_keys. Без этого шага новая плата знает только
# ключ, с которым на неё вошли в первый раз, а ключа выкатки не знает.
# Список ставится целиком, прежний остаётся рядом — ~/.ssh/authorized_keys.prev. Вход по паролю шаг не трогает.
# На работающей плате тот же файл держит равным чекауту шаг деплоя scripts/deploy/sync_host_files.sh.

setup_authorized_keys() {
    case "$NODE_TYPE" in
        main|vision|sound) ;;
        *) return 0 ;;
    esac
    log_step "Ключи ssh: список из репозитория (#5400)"
    local installer="$HOME/rob_box_project/host/common/ssh/install_authorized_keys.sh"
    if [ ! -f "$installer" ]; then
        log_warning "$installer не найден — список ключей ssh остался прежним"
        return 0
    fi
    if bash "$installer" --dst "$HOME/.ssh/authorized_keys"; then
        log_success "Ключи ssh — из репозитория; ключ не из списка сюда больше не войдёт (docs/runbooks/ssh-keys.md)"
    else
        log_warning "Список ключей ssh не установлен — остался прежним"
    fi
}

# ═══════════════════════════════════════════════════════════════════════════
# SUDO БЕЗ ПАРОЛЯ ДЛЯ ВЫКАТКИ (#5400)
# ═══════════════════════════════════════════════════════════════════════════
# Пароля sudo у выкатки нет. Без этого шага первая выкатка на новую плату остановится до любых действий.
# Почему правило такое — host/common/sudo/robbox-ros2. visudo читает файл до установки: с ошибкой в
# /etc/sudoers.d sudo может перестать работать на всей плате.
# На работающей плате тот же файл держит равным чекауту шаг деплоя scripts/deploy/sync_host_files.sh.

setup_sudo_rule() {
    case "$NODE_TYPE" in
        main|vision|sound) ;;
        *) return 0 ;;
    esac
    log_step "sudo без пароля для выкатки (#5400)"
    local src="$HOME/rob_box_project/host/common/sudo/robbox-ros2"
    local dst="${ROBBOX_SUDOERS_DIR:-/etc/sudoers.d}/robbox-ros2"
    if [ ! -f "$src" ]; then
        log_warning "$src не найден — sudo на плате спрашивает пароль, выкатка не пройдёт"
        return 0
    fi
    if sudo visudo -cf "$src" > /dev/null && sudo install -m 0440 "$src" "$dst"; then
        log_success "sudo у ros2 больше не спрашивает пароль"
    else
        log_warning "Правило sudo не установлено — выкатка не пройдёт (docs/runbooks/ssh-keys.md, раздел 8)"
    fi
}

# ═══════════════════════════════════════════════════════════════════════════
# УЧЁТ ПАМЯТИ КОНТЕЙНЕРОВ: КОНТРОЛЛЕР MEMORY В CGROUP (#5352)
# ═══════════════════════════════════════════════════════════════════════════
# Загрузчик Raspberry Pi на части ядер передаёт ядру cgroup_disable=memory. Тогда контроллера memory нет:
# docker не считает память контейнеров, `docker stats` и cAdvisor показывают ноль, пределы памяти в compose
# не действуют. Замер 10.12.2026: так было на Main Pi (Ubuntu 25.04, ядро 6.14.0-1019-raspi); на Vision Pi и
# Sound Pi (Ubuntu 24.04, ядро 6.8) контроллер включён и без параметра.
# Параметр cgroup_enable=memory в cmdline.txt отменяет запрет загрузчика. Он действует после
# перезагрузки платы; саму перезагрузку эта функция не делает.
#
# Где лежит cmdline.txt:
#   Ubuntu 24.04 и 25.04 — /boot/firmware/cmdline.txt;
#   Ubuntu 26.04 (пакет piboot-try) — /boot/firmware/current/cmdline.txt. Новое ядро ждёт пробной загрузки
#   в /boot/firmware/new/ со своей копией cmdline.txt: piboot-try снимает её с current/ в момент установки ядра.
#   Поэтому параметр пишется в оба файла, иначе первая загрузка нового ядра пройдёт без него.
#   Источник: пакет piboot-try 1.1ubuntu0.1, /usr/share/flash-kernel/functions, метод pi-try.

# Файлы cmdline.txt, которые читает загрузчик этой платы, по строке. Пусто — файла нет.
memory_cgroup_cmdline_files() {
    local boot_dir="${ROBBOX_BOOT_DIR:-/boot/firmware}"
    if [ -n "${ROBBOX_CMDLINE_FILE:-}" ]; then
        [ -f "$ROBBOX_CMDLINE_FILE" ] && echo "$ROBBOX_CMDLINE_FILE"
        return 0
    fi
    if [ -f "$boot_dir/current/cmdline.txt" ]; then
        echo "$boot_dir/current/cmdline.txt"
        [ -f "$boot_dir/new/cmdline.txt" ] && echo "$boot_dir/new/cmdline.txt"
        return 0
    fi
    [ -f "$boot_dir/cmdline.txt" ] && echo "$boot_dir/cmdline.txt"
    return 0
}

setup_memory_cgroup() {
    log_step "Учёт памяти контейнеров: контроллер memory в cgroup (#5352)"
    local controllers="${ROBBOX_CGROUP_CONTROLLERS:-/sys/fs/cgroup/cgroup.controllers}"
    local cmdline files
    if grep -qw memory "$controllers" 2>/dev/null; then
        log_success "контроллер memory включён — docker считает память контейнеров"
        return 0
    fi
    files="$(memory_cgroup_cmdline_files)"
    if [ -z "$files" ]; then
        log_warning "cmdline.txt не найден в ${ROBBOX_CMDLINE_FILE:-${ROBBOX_BOOT_DIR:-/boot/firmware}} — cgroup_enable=memory не записан, docker память контейнеров не считает"
        return 0
    fi
    while IFS= read -r cmdline; do
        if grep -qw 'cgroup_enable=memory' "$cmdline"; then
            log_info "cgroup_enable=memory уже записан в $cmdline — подействует после перезагрузки платы"
            continue
        fi
        # cmdline.txt — одна строка. Параметр дописывается в её конец; вторая строка ядру не видна.
        if sudo cp -p "$cmdline" "$cmdline.bak-robbox" \
            && sudo sed -i '1 s/[[:space:]]*$/ cgroup_enable=memory/' "$cmdline" \
            && grep -qw 'cgroup_enable=memory' "$cmdline"; then
            log_success "cgroup_enable=memory записан в $cmdline (копия — $cmdline.bak-robbox)"
            log_warning "Параметр подействует после перезагрузки платы"
        else
            log_warning "cgroup_enable=memory не записан в $cmdline — docker память контейнеров не считает"
        fi
    done <<< "$files"
}

# ═══════════════════════════════════════════════════════════════════════════
# ИТОГОВАЯ ИНФОРМАЦИЯ
# ═══════════════════════════════════════════════════════════════════════════

print_summary() {
    log_step "Установка завершена!"
    
    echo ""
    echo -e "${GREEN}╔═══════════════════════════════════════════════════════════════════╗${NC}"
    echo -e "${GREEN}║                     ✅ SETUP COMPLETED! ✅                         ║${NC}"
    echo -e "${GREEN}╚═══════════════════════════════════════════════════════════════════╝${NC}"
    echo ""
    echo -e "${CYAN}Настроен узел:${NC} $NODE_EMOJI ${BOLD}$NODE_NAME${NC}"
    echo -e "${CYAN}IP адрес:${NC} $NODE_IP"
    echo ""
    echo -e "${CYAN}Что было сделано:${NC}"
    echo -e "  ${GREEN}✓${NC} Docker и Docker Compose установлены"
    echo -e "  ${GREEN}✓${NC} Репозиторий rob_box_project склонирован"
    echo -e "  ${GREEN}✓${NC} Кастомный MOTD с логотипом РОББОКС настроен"
    
    if [ -n "$DOCKER_COMPOSE_DIR" ]; then
        echo -e "  ${GREEN}✓${NC} Автозапуск Docker контейнеров настроен"
    fi
    
    echo ""
    echo -e "${YELLOW}Следующие шаги:${NC}"
    echo ""
    
    if groups $USER | grep -q docker; then
        echo -e "${BLUE}1. Docker готов к использованию${NC}"
    else
        echo -e "${BLUE}1. Перелогиниться для применения группы docker:${NC}"
        echo -e "   ${CYAN}exit${NC}"
        echo -e "   ${CYAN}ssh $USER@$NODE_IP${NC}"
        echo ""
    fi
    
    echo -e "${BLUE}2. РОББОКС алиасы будут доступны после перелогина${NC}"
    echo -e "   Или выполните: ${CYAN}source ~/.bashrc${NC}"
    echo -e "   Посмотреть список: ${CYAN}rbalias${NC}"
    echo ""
    
    if [ -n "$DOCKER_COMPOSE_DIR" ]; then
        echo -e "${BLUE}3. Логин в GitHub Container Registry:${NC}"
        echo -e "   ${CYAN}echo YOUR_TOKEN | docker login ghcr.io -u YOUR_USERNAME --password-stdin${NC}"
        echo ""
        echo -e "${BLUE}4. Запуск Docker контейнеров:${NC}"
        echo -e "   Первый запуск стека делает деплой: GitHub → Actions → «L: Deploy and Verify»."
        echo -e "   Он выкатывает закреплённые образы и записывает, с чем поднял стек (#5324)."
        echo -e "   ${CYAN}cd $DOCKER_COMPOSE_DIR${NC}"
        echo -e "   ${CYAN}rbstart${NC}               # после деплоя: поднять стек как он выкачен"
        echo ""
        echo -e "${BLUE}5. Проверка статуса:${NC}"
        echo -e "   ${CYAN}rbstatus${NC}     # docker compose ps"
        echo -e "   ${CYAN}rblogs${NC}       # docker compose logs -f"
        echo -e "   ${CYAN}rbhealth${NC}     # полная проверка системы"
    fi
    
    echo ""
    echo -e "${GREEN}Готово! Приятной работы с РОББОКС! 🤖${NC}"
    echo ""
}

# ═══════════════════════════════════════════════════════════════════════════
# MAIN EXECUTION
# ═══════════════════════════════════════════════════════════════════════════

main() {
    print_logo
    
    log_info "Начинаем автоматическую настройку узла РОББОКС..."
    log_info "Скрипт выполняется от пользователя: $USER"
    
    # Определяем тип узла
    detect_node_type "$1"
    configure_node_params
    
    # Базовая установка
    check_raspberry_pi
    install_dependencies
    install_docker
    check_docker_compose
    clone_repository
    
    # Синхронизация времени (важно до запуска zenoh-router)
    setup_time_sync
    
    # Настройка узла
    setup_motd
    install_robbox_aliases
    setup_autostart
    setup_node_specific
    setup_chuangong
    setup_needrestart
    setup_authorized_keys
    setup_sudo_rule
    setup_memory_cgroup
    
    # Итоги
    print_summary
}

# Запуск главной функции с первым аргументом (тип узла)
# ROBBOX_SETUP_SOURCE_ONLY=1 — только определить функции (тесты: scripts/setup/tests/test_setup_node_wifi_psk.py).
if [ "${ROBBOX_SETUP_SOURCE_ONLY:-0}" != 1 ]; then
    main "$1"
fi
