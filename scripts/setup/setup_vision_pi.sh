#!/bin/bash
# ═══════════════════════════════════════════════════════════════════════════
# 🤖 РОББОКС Vision Pi
# ═══════════════════════════════════════════════════════════════════════════
# Плату с нуля настраивает setup_node.sh с ролью vision; этот файл его зовёт, как setup_main_pi.sh и
# setup_sound_pi.sh:
#   curl -fsSL https://raw.githubusercontent.com/krikz/rob_box_project/develop/scripts/setup/setup_vision_pi.sh | bash
#
# Своё здесь одно: юнит robbox-vision.service (setup_autostart) и таймер здоровья (setup_health_monitor). Их берёт
# reinstall_vision_pi_systemd.sh — всё, что выше функции main, — а его зовут выкатка и setup_node.sh.
# ═══════════════════════════════════════════════════════════════════════════

set -e  # Остановка при ошибке

# Цвета для вывода
RED='\033[0;31m'
GREEN='\033[0;32m'
YELLOW='\033[1;33m'
BLUE='\033[0;34m'
CYAN='\033[0;36m'
NC='\033[0m' # No Color

# Функция для красивого вывода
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

# Настройка автозапуска Docker контейнеров
#
# Контракт устойчивости (issues #2610, #4533):
#   - docker compose up -d без --pull never + registry offline → весь стек падает
#     и systemd (Type=oneshot без Restart) больше не пытается.
#   - Фикс:
#     * ExecStart: `docker compose up -d --pull never` — гарантированно работать
#       на локальном кэше, даже если registry лежит. Образы обновляет деплой,
#       автозапуск не делает pull и не ждёт registry. Команду запускает
#       scripts/deploy/deployed_env.sh с окружением деплоя (issue #5324): с одним
#       .env compose просил образы с голым тегом канала, которых на плате нет.
#     * After= только docker.service. network-online.target в After= без Wants=
#       не поднимает сеть и не держит docker (issue #4533).
#     * ExecStartPost: логировать `docker compose ps` (exit-codes) в journal для
#       диагностики, какие именно сервисы не поднялись.
#     * Restart=on-failure + RestartSec=30, повторы без предела (StartLimitIntervalSec=0):
#       при сбое systemd повторяет запуск, пока стек не поднимется. Предел 5 стартов за
#       600 с снят (issue #5324): pull из юнита убран, шторма повторов нет, а юнит,
#       упёршийся в предел, оставлял Vision Pi без стека до ручного запуска.
#     * Wants=docker.service, а не Requires=: сбой первого старта docker не отменяет юнит.
#     * ExecStop=down — корректное завершение при рестарте/reboot.
setup_autostart() {
    log_step "Настройка автозапуска Docker контейнеров"

    COMPOSE_DIR="$HOME/rob_box_project/docker/vision"
    SERVICE_FILE="/etc/systemd/system/robbox-vision.service"

    log_info "Создание systemd service (с Restart=on-failure + --pull never)..."
    sudo tee "$SERVICE_FILE" > /dev/null << SERVICEEOF
[Unit]
Description=ROBBOX Vision Pi Docker Containers
# LED не ждёт сеть (issue #4533): After=network-online без Wants=
# не поднимает wait-online и не держит docker.service.
After=docker.service
# Wants=, а не Requires= (issue #5324). С Requires= сбой первого старта docker отменяет
# задание юнита («Dependency failed»), и повторов нет: Restart=on-failure действует только
# на сбой самого юнита. 10.12.2026: containerd не уложился в 90 с, docker упал и через 9 с
# поднялся сам, а этот юнит остался inactive. С Wants= юнит стартует после любой попытки
# docker; compose up при неготовом docker падает, и Restart= повторяет запуск.
# Перезапуск docker стек не пересоздаёт: контейнеры возвращает сам docker (restart: unless-stopped).
Wants=docker.service

# Повторы без предела, как у robbox-main.service и robbox-sound.service: плата без стека
# хуже платы, которая пробует раз в 30 с. Образы юнит не тянет, шторма повторов нет.
StartLimitIntervalSec=0

[Service]
Type=oneshot
RemainAfterExit=yes
WorkingDirectory=$COMPOSE_DIR
User=$USER

# Логирование: всё в journal. Это даёт \`journalctl -u robbox-vision.service\`
# единый источник stdout/stderr юнита + ExecStart/ExecStartPost.
# t_5ab5e44a: явно фиксируем, чтобы избежать silent drop в syslog
# на дистрибутивах с nojournald (хотя на Vision Pi journal всегда есть).
StandardOutput=journal
StandardError=journal
# LogLevelMax=info: поднимаем с дефолтного debug до info, чтобы journal
# не раздувался на INFO от docker compose. Префикс '-' в Exec* гасит
# exit-code, но уровень логирования — независимая директива (т_5ab5e44а).
LogLevelMax=info

# Гарантированный запуск стека на локальном кэше, без сетевых pull.
# Окружение compose — то, с которым стек поднял деплой (#5324): его выбирает
# scripts/deploy/deployed_env.sh. С одним .env юнит собирал имена образов с голым
# тегом канала, а таких образов на плате нет. Скрипта в чекауте нет (ветка старше
# #5324) — запуск как раньше. В строке нет знаков доллара и процента: их подставил
# бы сам systemd.
ExecStart=/bin/bash -c 'if [ -f ../../scripts/deploy/deployed_env.sh ]; then exec /bin/bash ../../scripts/deploy/deployed_env.sh exec /usr/bin/docker compose up -d --pull never; fi; exec /usr/bin/docker compose up -d --pull never'

# Диагностика: после up -d логируем состояние (имя, статус, exit code).
# Если что-то не поднялось — это видно в journalctl по exit-code.
# Префикс '-' у ExecStartPost говорит systemd игнорировать ненулевой exit code
# (для oneshot Type любой Exec* с ненулевым кодом приводит к Failed).
#
# t_5ab5e44a: первый ExecStartPost — компактный JSON-дамп \`docker compose ps\`
# в journal (быстрый просмотр exit-кодов).
ExecStartPost=-/usr/bin/docker compose ps --format json
# Второй ExecStartPost (t_5ab5e44a, п.3 acceptance): summary «что поднялось /
# что нет» в /var/log/robbox-vision-boot.log. Используется SSoT-скрипт
# robbox_vision_health_check.sh, который также запускается из
# robbox-vision-health.timer. Префикс '-' чтобы не валить unit, если
# скрипт по какой-то причине упал.
ExecStartPost=-/usr/local/bin/robbox_vision_health_check.sh --json

# Корректное завершение при рестарте/reboot.
ExecStop=/usr/bin/docker compose down

# Рестарт-политика: при падении повторить через 30s. Это даёт стеку шанс
# восстановиться после временного сбоя compose (issue #2610: oneshot без Restart
# = одно падение и навсегда). Повторы без предела: предел снят в секции Unit.
Restart=on-failure
RestartSec=30
# issue #4533: дефолт TimeoutStartSec=90s короче ожидания service_healthy
# (vision-hailo / vision-face ждут zenoh-router). На холодном старте
# systemd убивает ExecStart, лимит повторов сжигает попытки, лицо не зажигается.
# 900 с — тот же потолок, что у robbox-sound.service / robbox-main.service.
# Происхождение: незакоммиченная правка worktree agent-a7c8ca1138b8d0728.
TimeoutStartSec=900

[Install]
WantedBy=multi-user.target
SERVICEEOF

    log_info "Активация service..."
    sudo systemctl daemon-reload
    sudo systemctl enable robbox-vision.service

    log_success "Автозапуск настроен!"
    log_info "Контейнеры будут автоматически запускаться при загрузке системы"
    log_info "Restart=on-failure, --pull never, логирование docker compose ps в journal"
}

# Настройка systemd-timer'а для health-check'а Vision Pi стека (t_5ab5e44a).
#
# Контракт:
#   - Timer `robbox-vision-health.timer` запускает раз в 5 минут
#     `robbox_vision_health_check.sh` (см. scripts/monitoring/).
#   - Если скрипт возвращает exit≠0 (verdict=alert), сервис уходит в Failed,
#     и OnFailure= может слать алерт (внешняя интеграция на стороне
#     katana/monitoring).
#   - Сам скрипт пишет метрику `robbox_vision_running_containers` в
#     ~/.local/state/robbox_vision_health.prom (textfile для Prometheus
#     node_exporter) и алерт-event в ~/.local/state/robbox_vision_alerts.log.
#
# Идемпотентен — повторный запуск безопасен (overwrite файлов).
setup_health_monitor() {
    log_step "Настройка health-мониторинга (timer + SSoT-скрипт, t_5ab5e44a)"

    SCRIPT_DIR="$( cd "$( dirname "${BASH_SOURCE[0]}" )" && pwd )"
    HEALTH_SCRIPT_SRC="$SCRIPT_DIR/../monitoring/robbox_vision_health_check.sh"
    HEALTH_SCRIPT_DST="/usr/local/bin/robbox_vision_health_check.sh"
    TIMER_DST="/etc/systemd/system/robbox-vision-health.timer"
    SERVICE_DST="/etc/systemd/system/robbox-vision-health.service"

    # 1. Скопировать SSoT-скрипт (он в репо, нужно установить в /usr/local/bin,
    #    чтобы timer ссылался на стабильный путь).
    if [[ ! -f "$HEALTH_SCRIPT_SRC" ]]; then
        log_error "Не найден $HEALTH_SCRIPT_SRC — обновите репозиторий"
        return 1
    fi
    sudo install -m 0755 "$HEALTH_SCRIPT_SRC" "$HEALTH_SCRIPT_DST"
    log_info "SSoT-скрипт установлен: $HEALTH_SCRIPT_DST"

    # 2. Создать /var/log/robbox-vision-boot.log с правильными правами
    #    (нужно для ExecStartPost из robbox-vision.service — пишет summary).
    sudo touch /var/log/robbox-vision-boot.log
    sudo chown "$USER:$USER" /var/log/robbox-vision-boot.log
    sudo chmod 0644 /var/log/robbox-vision-boot.log

    # 3. systemd service-файл (запускает скрипт; user-mode без sudo).
    sudo tee "$SERVICE_DST" > /dev/null << SERVICEEOF
[Unit]
Description=ROBBOX Vision Pi Stack Health Check
# Не требуем docker.service — health-check обязан корректно отвечать даже
# когда docker daemon лежит (verdict=infra_error, не alert).
After=network-online.target

[Service]
Type=oneshot
User=$USER
Environment="ROBBOX_VISION_BOOT_LOG=/var/log/robbox-vision-boot.log"
# HOME пользователя нужен для дефолтных путей textfile.
Environment="HOME=/home/$USER"
ExecStart=$HEALTH_SCRIPT_DST --json
# Не рестартим автоматически — если алерт сработал, это сигнал для оператора,
# а не повод рефрешить timer. OnFailure= цепочку настраивает внешний
# monitoring-стек на katana (issue #2610 разделил scope).
SERVICEEOF

    # 4. systemd timer-файл (5 минут, persistent — переживёт downtime).
    sudo tee "$TIMER_DST" > /dev/null << TIMEREOF
[Unit]
Description=ROBBOX Vision Pi Stack Health Check Timer

[Timer]
# Каждые 5 минут. Persistent=true: после reboot догоним пропущенные запуски
# (если машина лежала < 1 час, systemd запустит health-check сразу).
OnBootSec=2min
OnUnitActiveSec=5min
Persistent=true

[Install]
WantedBy=timers.target
TIMEREOF

    # 5. Активация.
    sudo systemctl daemon-reload
    sudo systemctl enable robbox-vision-health.timer
    sudo systemctl restart robbox-vision-health.timer

    log_success "Health-мониторинг настроен (timer + SSoT + boot-log)"
    log_info "Проверить: systemctl list-timers robbox-vision-health"
    log_info "Логи: journalctl -u robbox-vision-health.service -n 50"
    log_info "Алерты: tail -f ~/.local/state/robbox_vision_alerts.log"
}

# ═══════════════════════════════════════════════════════════════════════════
# MAIN EXECUTION
# ═══════════════════════════════════════════════════════════════════════════

main() {
    local here
    here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
    if [ -f "$here/setup_node.sh" ]; then
        bash "$here/setup_node.sh" vision
    else
        curl -fsSL https://raw.githubusercontent.com/krikz/rob_box_project/develop/scripts/setup/setup_node.sh | bash -s vision
    fi
}

# Запуск главной функции
main
