# Host Scripts - Rob Box Project

Скрипты для запуска **на самих Raspberry Pi** (не в контейнерах).

## Структура

```
host/
├── main/              # Скрипты для Main Pi
│   ├── setup_can.sh              # Настройка CAN интерфейсов
│   ├── can-setup.service         # Systemd service для автозапуска CAN
│   ├── ensure_can_overlays.sh    # Оверлеи CAN-шилда в config.txt (#5369); зовёт установщик
│   ├── install_host_scripts.sh   # Установщик скриптов на Pi
│   └── robbox-main.service       # Автозапуск стека Main Pi (ставит scripts/setup/setup_node.sh)
│
├── vision/            # Скрипты для Vision Pi
│
├── common/            # Файлы для всех трёх плат
│   ├── docker-logs/   # robbox-docker-log-repair: перед стартом docker обрезает хвост json-журналов контейнеров,
│   │                  #   повреждённый обрывом питания, — иначе `docker logs` молча показывает старое (#5384)
│   └── needrestart/   # 50-robbox.conf: needrestart только перечисляет службы, сам не перезапускает (#5364)
│
└── chuangong/         # Агент доставки релиза на каждой Pi (ADR-0168, фаза B: fetch + проверка подписи +
    ├── chuangong/     #   stage + отчёт; ничего не переключает). Python 3 + PyYAML + cryptography, без pip.
    ├── systemd/       # chuangong.service/.timer и пример /etc/chuangong/chuangong.env — в репо, НЕ установлены
    └── tests/         # pytest без сети и Docker (фейки реестра, docker, zenoh)
```

## Различие: host/ vs docker/

### `host/` - Скрипты на Raspberry Pi
- Запускаются **на самой Pi** (bare metal)
- Настройка hardware (CAN, GPIO, I2C, и т.д.)
- Systemd сервисы
- Требуют root привилегий
- **Пример:** `setup_can.sh` - настраивает CAN интерфейс на уровне OS

### `docker/main/scripts/` - Скрипты в контейнерах
- Запускаются **внутри Docker контейнеров**
- Используют уже настроенный hardware (через `/dev`)
- Запуск ROS2 нод и приложений
- **Пример:** `start_ros2_control.sh` - запускает controller_manager

## Main Pi Setup

### 1. Предварительные требования

**Hardware:**
- Raspberry Pi 4/5
- MCP2515 CAN Hat (1 или 2 шт)

**Software:**
```bash
sudo apt-get install -y can-utils iproute2
```

**Device Tree Configuration** (`/boot/firmware/config.txt`). Строки сняты с работающего Main Pi 10.12.2026
(CAN-шилд на два MCP2515: `can0` — прерывание GPIO 23, `can1` — прерывание GPIO 25):
```ini
dtparam=spi=on
dtoverlay=mcp2515-can1,oscillator=16000000,interrupt=25
dtoverlay=mcp2515-can0,oscillator=16000000,interrupt=23
dtoverlay=spi-bcm2835-overlay
```

Руками эти строки не пишите. Их дописывает `install_host_scripts.sh` (скрипт `ensure_can_overlays.sh`):
только недостающие, в секцию `[all]`, с копией прежнего файла `config.txt.bak-robbox-can`.
До 10.12.2026 здесь стояли другие номера прерываний (25 и 24); на работающей плате их нет.

Оверлеи действуют после перезагрузки платы:
```bash
sudo reboot
```

### 2. Установка host-скриптов

**Автоматическая установка:**
```bash
cd /path/to/rob_box_project/host/main
sudo ./install_host_scripts.sh
```

Скрипт выполнит:
- ✅ Копирование `setup_can.sh` в `/opt/rob_box/`
- ✅ Проверку оверлеев CAN в `/boot/firmware/config.txt`; недостающие строки он дописывает
- ✅ Установку systemd service `can-setup.service`
- ✅ Включение автозапуска при загрузке Pi
- ✅ Запуск CAN интерфейсов (can0 и can1)

Если скрипт дописал оверлеи (чистая карта), сервис он включает, но не запускает, и просит перезагрузить плату.
После перезагрузки сервис поднимает `can0` и `can1` сам. Порядок переустановки Main Pi целиком —
`docs/runbooks/main-pi-reinstall.md`.

**Ручная установка:**
```bash
# 1. Копируем скрипт
sudo mkdir -p /opt/rob_box
sudo cp setup_can.sh /opt/rob_box/
sudo chmod +x /opt/rob_box/setup_can.sh

# 2. Копируем systemd service
sudo cp can-setup.service /etc/systemd/system/

# 3. Включаем и запускаем
sudo systemctl daemon-reload
sudo systemctl enable can-setup.service
sudo systemctl start can-setup.service
```

### 3. Проверка

**Статус сервиса:**
```bash
sudo systemctl status can-setup
```

**Проверка CAN интерфейсов:**
```bash
ip link show can0
ip link show can1
```

**Мониторинг CAN трафика:**
```bash
candump can0
```

### 4. Управление

**Перезапуск CAN:**
```bash
sudo systemctl restart can-setup
```

**Остановка CAN:**
```bash
sudo systemctl stop can-setup
```

**Логи:**
```bash
sudo journalctl -u can-setup -f
```

**Ручной запуск:**
```bash
# Один интерфейс
sudo /opt/rob_box/setup_can.sh can0

# Оба интерфейса
sudo /opt/rob_box/setup_can.sh can0
sudo /opt/rob_box/setup_can.sh can1
```

## Vision Pi Setup

(В разработке)

## Troubleshooting

### CAN интерфейс не найден

**Проблема:**
```
❌ CAN interface 'can0' not found!
```

**Решение:**
1. Проверьте `/boot/firmware/config.txt`:
   ```bash
   grep mcp2515 /boot/firmware/config.txt
   ```
2. Должны быть строки:
   ```
   dtoverlay=mcp2515-can1,oscillator=16000000,interrupt=25
   dtoverlay=mcp2515-can0,oscillator=16000000,interrupt=23
   ```
   Нет строк — запустите `sudo bash host/main/ensure_can_overlays.sh`.
3. Перезагрузите Pi:
   ```bash
   sudo reboot
   ```

### Модули ядра не загружены

**Проблема:**
```
❌ can модуль не найден
```

**Проверка:**
```bash
lsmod | grep can
```

**Ручная загрузка:**
```bash
sudo modprobe can
sudo modprobe can_raw
sudo modprobe mcp251x
```

### Service не запускается

**Проверка логов:**
```bash
sudo journalctl -u can-setup -n 50
```

**Проверка файлов:**
```bash
ls -la /opt/rob_box/setup_can.sh
ls -la /etc/systemd/system/can-setup.service
```

## Development

### Тестирование изменений

После изменения скриптов:

```bash
# 1. Переустановить
cd /path/to/rob_box_project/host/main
sudo ./install_host_scripts.sh

# 2. Проверить
sudo systemctl status can-setup
ip link show can0
```

### Удаление

```bash
# Остановить и отключить service
sudo systemctl stop can-setup
sudo systemctl disable can-setup

# Удалить файлы
sudo rm /etc/systemd/system/can-setup.service
sudo rm -rf /opt/rob_box

# Reload systemd
sudo systemctl daemon-reload
```

## См. также

- [CAN Setup Guide](../docs/guides/CAN_SETUP.md) - Полная документация по CAN
- [VESC Integration](https://github.com/krikz/vesc_nexus) - Интеграция VESC моторов
- [System Architecture](../docs/architecture/SYSTEM_OVERVIEW.md) - Архитектура системы
