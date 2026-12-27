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
│   ├── net/                      # robbox-tcp-pacing.service: дисциплина очереди fq на eth0 — TCP уходит с платы
│   │                             #   ровно, а не пачкой; ставит деплой (sync_host_files.sh), #5711
│   └── robbox-main.service       # Автозапуск стека Main Pi (ставит scripts/setup/setup_node.sh)
│
├── vision/            # Скрипты для Vision Pi
│   └── masked-units.txt  # Лишние службы платы (snapd, ModemManager, udisks2, apport): тормозят холодный старт;
│                         #   деплой маскирует (sync_host_files.sh, шаг 13), #4533
│
├── sound/             # Файлы для Sound Pi
│   ├── robbox-sound.service  # Автозапуск стека Sound Pi
│   └── udev/          # 99-robbox-sensor-hub.rules: плата датчиков под именем /dev/sensor_hub (#5611)
│
├── common/            # Файлы для всех трёх плат
│   ├── boot-trace/    # robbox-boot-trace: первые 10 минут загрузки раз в секунду — давление по диску, счётчики SD-карты,
│   │                  #   флаги питания — в /var/log/robbox/boot-trace/; ставит деплой (sync_host_files.sh), #4533
│   ├── docker-logs/   # robbox-docker-log-repair: перед стартом docker обрезает хвост json-журналов контейнеров,
│   │                  #   повреждённый обрывом питания, — иначе `docker logs` молча показывает старое (#5384)
│   ├── needrestart/   # 50-robbox.conf: needrestart только перечисляет службы, сам не перезапускает (#5364)
│   ├── power/         # robbox-power-off: плата гаснет по просьбе робота (файл /run/robbox/power-off), а не от
│   │                  #   пропажи питания; ставит деплой (sync_host_files.sh), docs/runbooks/power-off.md
│   ├── ssh/           # authorized_keys: кто входит на платы по ключу, один список на три (#5400);
│   │                  #   10-ipqos-none.conf: sshd не метит свои пакеты (#5535); ставит деплой (sync_host_files.sh)
│   └── sysctl/        # 60-robbox-arp.conf: на ARP отвечает только адаптер, на котором адрес, — роутер шлёт
│                      #   плате по проводу, а не по Wi-Fi; ставит деплой (sync_host_files.sh), #5952
│
└── chuangong/         # Агент доставки релиза на каждой Pi (ADR-0168, фаза B: fetch + проверка подписи +
    ├── chuangong/     #   stage + отчёт; ничего не переключает). Python 3 + PyYAML + cryptography, без pip.
    ├── systemd/       # chuangong.service/.timer и пример /etc/chuangong/chuangong.env — в репо, НЕ установлены
    ├── agent_fingerprint.json  # версия агента и отпечаток его кода: код изменился — подними AGENT_VERSION
    │                  #   и запиши отпечаток (tests/test_agent_version_guard.py --write), иначе тест красный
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
- ✅ На Ubuntu 26.04 — установку `/etc/flash-kernel/piboot-validate` (см. раздел про Ubuntu 26.04 ниже)
- ✅ Установку systemd service `can-setup.service`
- ✅ Включение автозапуска при загрузке Pi
- ✅ Запуск CAN интерфейсов (can0 и can1)

Если скрипт дописал оверлеи (чистая карта), сервис он включает, но не запускает, и просит перезагрузить плату.
После перезагрузки сервис поднимает `can0` и `can1` сам. Порядок переустановки Main Pi целиком —
`docs/runbooks/main-pi-reinstall.md`.

### 2a. Ubuntu 26.04: загрузку ведёт piboot-try

> Источник — пакет `piboot-try` 1.1ubuntu0.1 из Ubuntu 26.04, прочитан 10.12.2026. На Main Pi робота
> раскладка проверяется при обновлении платы (#5369). До проверки считайте этот раздел описанием пакета.

На Ubuntu 26.04 пакет `piboot-try` заменяет `flash-kernel`. Он меняет раскладку `/boot/firmware`:

| Что | Ubuntu 24.04 и 25.04 | Ubuntu 26.04 |
|---|---|---|
| ядро, initrd, `cmdline.txt`, dtb, оверлеи | в корне `/boot/firmware/` | в `/boot/firmware/current/` |
| `config.txt` | в корне | в корне; в начало дописаны `os_prefix=current/` и `[tryboot] os_prefix=new/`, в конец — `dtparam=watchdog=on` |
| новое ядро после обновления | заменяет старое, старое остаётся как `*.bak` | кладётся в `/boot/firmware/new/` и загружается один раз на пробу |

Что это значит для Main Pi:

- **Оверлеи CAN** остаются в `config.txt` в корне. `ensure_can_overlays.sh` находит их там же.
- **`cgroup_enable=memory`** лежит в `current/cmdline.txt`. Новое ядро получает копию `cmdline.txt` из `current/`.
  `scripts/setup/setup_node.sh` пишет параметр в `current/` и в `new/`, если новое ядро уже ждёт пробы.
- **После обновления ядра плата загружается дважды.** Первая загрузка — со старого ядра, служба
  `piboot-try-reboot` сразу перезагружает плату на новое. Вторая — проба нового ядра.
- **Годится ли новое ядро**, решает `/etc/flash-kernel/piboot-validate`. Скрипт пакета всегда отвечает «да».
  Наш скрипт (`host/main/piboot-validate`) отвечает «да», только если ядро создало сетевую карту (`eth0` или
  `end0`), `can0` и `can1`; каждого интерфейса он ждёт до 30 с. Ответ «нет» — плата помечает ядро `bad` и сама
  перезагружается на прежнее ядро. Скрипт пакета установщик сохраняет рядом как `piboot-validate.dist`.

Команды на плате:

```bash
sudo piboot-try --status                 # пусто — стабильное состояние; иначе написано, что ждёт пробы или отвергнуто
cat /boot/firmware/current/state         # good
cat /boot/firmware/new/state             # unknown — ждёт пробы; bad — отвергнуто; файла нет — нового ядра нет
journalctl -b -u piboot-try-validate     # что ответил piboot-validate в этой загрузке
sudo piboot-try --reset-new              # отвергнутое ядро проверить ещё раз при следующей перезагрузке
sudo piboot-try --restore-old            # вернуть прежнее ядро из old/
```

Если новое ядро отвергнуто из-за CAN, сначала проверьте шилд и `dmesg | grep -i mcp251`, затем
`sudo piboot-try --reset-new` и перезагрузку.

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
