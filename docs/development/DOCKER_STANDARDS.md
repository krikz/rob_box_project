# Docker Project Standards для rob_box_project

## Структура проекта (ОБНОВЛЕНО 2025-10-10)

```
docker/
├── base/                        # Базовые Docker образы (для ускорения сборки)
│   ├── Dockerfile.ros2-zenoh    # Базовый образ ROS 2 + Zenoh
│   ├── Dockerfile.rtabmap       # Базовый образ RTAB-Map SLAM
│   ├── Dockerfile.depthai       # Базовый образ для OAK-D camera
│   └── Dockerfile.pcl           # Базовый образ PCL для лидаров
│
├── main/                        # Main Pi (10.1.1.20) - обработка данных
│   ├── docker-compose.yaml      # Оркестрация контейнеров Main Pi
│   ├── config/                  # ✅ Конфиги (общие в корне, специфичные в подпапках)
│   │   ├── zenoh_router_config.json5        # Общий для всех
│   │   ├── zenoh_session_config.json5       # Общий для всех
│   │   ├── rtabmap/                         # Специфичные для rtabmap
│   │   │   └── rtabmap_config.yaml
│   │   └── robot_state_publisher/           # Специфичные для RSP
│   │       └── (будущие конфиги)
│   ├── scripts/                 # ✅ Скрипты (утилиты в корне, запуск в подпапках)
│   │   ├── update_and_restart.sh            # Утилитарный
│   │   ├── rtabmap/                         # Скрипты запуска rtabmap
│   │   │   └── start_rtabmap.sh
│   │   └── robot_state_publisher/           # Скрипты запуска RSP
│   │       └── start_robot_state_publisher.sh
│   ├── maps/                    # Persistent данные для RTAB-Map
│   ├── robot_state_publisher/   # ✅ ТОЛЬКО Dockerfile
│   │   └── Dockerfile
│   ├── rtabmap/                 # ✅ ТОЛЬКО Dockerfile
│   │   └── Dockerfile
│   ├── teleop/                  # ✅ ТОЛЬКО Dockerfile
│   │   └── Dockerfile
│   ├── twist_mux/               # ✅ ТОЛЬКО Dockerfile
│   │   └── Dockerfile
│   ├── micro_ros_agent/         # ✅ ТОЛЬКО Dockerfile
│   │   └── Dockerfile
│   ├── ros2_control/            # ✅ ТОЛЬКО Dockerfile
│   │   └── Dockerfile
│   ├── vesc_nexus/              # ✅ ТОЛЬКО Dockerfile
│   │   └── Dockerfile
│   ├── perception/              # ✅ ТОЛЬКО Dockerfile
│   │   └── Dockerfile
│   └── zenoh-router/            # ✅ ТОЛЬКО Dockerfile
│       └── Dockerfile
│
└── vision/                      # Vision Pi (10.1.1.21) - сенсоры
    ├── docker-compose.yaml      # Оркестрация контейнеров Vision Pi
    ├── config/                  # ✅ Конфиги (общие в корне, специфичные в подпапках)
    │   ├── zenoh_router_config.json5        # Общий для всех
    │   ├── zenoh_session_config.json5       # Общий для всех
    │   ├── cyclonedds.xml                   # Общий для всех
    │   ├── audio/                           # Shared audio config for voice stack
    │   │   └── asound.conf
    │   ├── oak-d/                           # Специфичные для OAK-D
    │   │   ├── oak_d_config.yaml
    │   │   └── launch/
    │   │       ├── oakd_with_apriltag.launch.py
    │   │       └── oakd_apriltag_only.launch.py
    │   ├── apriltag/                        # Специфичные для AprilTag
    │   │   └── apriltag_config.yaml
    │   ├── ceiling-camera/                  # Специфичные для Ceiling Camera
    │   │   ├── camera_params.yaml
    │   │   └── ceiling_camera.yaml
    │   └── led_matrix/                      # Специфичные для LED Matrix
    │       ├── led_matrix_compositor.yaml
    │       └── led_matrix_driver.yaml
    │   ├── telegram_bot/                    # Специфичные для Telegram Bot
    │   │   └── telegram_bot.yaml
    │   └── voice_assistant/                 # Специфичные для Voice Assistant
    │       ├── secrets.yaml.example
    │       ├── voice_assistant.yaml
    │       └── voice_assistant_headless.launch.py
    ├── scripts/                 # ✅ Скрипты (утилиты в корне, запуск в подпапках)
    │   ├── update_and_restart.sh            # Утилитарный
    │   ├── diagnose.sh                      # Утилитарный
    │   ├── monitor_camera_startup.sh        # Утилитарный
    │   ├── realtime_monitor.sh              # Утилитарный
    │   ├── setup_lidar.sh                   # Утилитарный
    │   ├── force_publish.sh                 # Утилитарный
    │   ├── build_base_images.sh             # Утилитарный
    │   ├── switch_version.sh                # Утилитарный
    │   ├── oak-d/                           # Скрипты запуска OAK-D
    │   │   └── start_oak_d.sh
    │   ├── voice_assistant/                 # Скрипты запуска Voice Assistant
    │   │   └── start_voice_assistant.sh
    │   ├── zenoh-router/                    # Скрипты запуска Zenoh Router
    │   │   └── start_zenoh_router.sh
    │   ├── supercollider/                   # Скрипты запуска SuperCollider
    │   │   └── start_supercollider.sh
    │   ├── telegram_bot/                    # Скрипты запуска Telegram Bot
    │   │   └── start_telegram_bot.sh
    │   ├── led_matrix/                      # Скрипты запуска LED Matrix
    │   │   └── start_led_matrix.sh
    │   ├── ceiling-camera/                  # Скрипты запуска Ceiling Camera
    │   │   └── start_ceiling_camera.sh
    │   ├── lslidar/                         # Скрипты запуска LSLIDAR
    │   │   └── start_lslidar.sh
    │   └── apriltag/                        # Скрипты запуска AprilTag
    │       └── start_apriltag.sh
    ├── oak-d/                   # ✅ ТОЛЬКО Dockerfile
    │   └── Dockerfile
    ├── ceiling-camera/          # ✅ ТОЛЬКО Dockerfile
    │   └── Dockerfile
    ├── supercollider/           # ✅ ТОЛЬКО Dockerfile
    │   └── Dockerfile
    ├── voice_assistant/         # ✅ ТОЛЬКО Dockerfile
    │   └── Dockerfile
    ├── voice_base/              # ✅ Base image, не compose-сервис
    │   └── Dockerfile
    ├── telegram_bot/            # ✅ ТОЛЬКО Dockerfile
    │   └── Dockerfile
    ├── led_matrix/              # ✅ ТОЛЬКО Dockerfile
    │   └── Dockerfile
    ├── lslidar/                 # ✅ ТОЛЬКО Dockerfile
    │   └── Dockerfile
    ├── apriltag/                # ✅ ТОЛЬКО Dockerfile
    │   └── Dockerfile
    └── zenoh-router/            # ✅ ТОЛЬКО Dockerfile
        └── Dockerfile
```

## Правила организации

### 0. Базовые Docker образы (Base Images)

Проект использует многоуровневую архитектуру базовых образов для ускорения сборки:

#### Иерархия образов:

```
docker/base/
├── Dockerfile.ros2-zenoh   → rob_box_base:ros2-zenoh (ROS 2 + Zenoh, общая база)
├── Dockerfile.rtabmap      → rob_box_base:rtabmap (RTAB-Map SLAM)
├── Dockerfile.depthai      → rob_box_base:depthai (OAK-D camera)
└── Dockerfile.pcl          → rob_box_base:pcl (Point Cloud Library для лидаров)
```

#### Принципы проектирования базовых образов:

1. **Наследование от upstream** - используем официальные образы как основу:
   - `rob_box_base:rtabmap` ← FROM `introlab3it/rtabmap_ros:humble-latest`
   - `rob_box_base:depthai` ← FROM `luxonis/depthai-ros:humble-latest`
   - `rob_box_base:pcl` ← FROM `rob_box_base:ros2-zenoh`

2. **Минимальное дополнение** - базовый образ добавляет только:
   - `ros-humble-rmw-zenoh-cpp` (Zenoh middleware)
   - Специфичные для функционала пакеты (PCL, image-transport, etc)
   - ENV переменные для Zenoh

3. **Один базовый образ = одна функция:**
   - ❌ НЕПРАВИЛЬНО: `base-main-pi`, `base-vision-pi` (привязка к железу)
   - ✅ ПРАВИЛЬНО: `base-rtabmap`, `base-depthai`, `base-pcl` (привязка к функционалу)

#### Использование в сервисах:

```dockerfile
# robot_state_publisher - простой сервис, использует общую базу
ARG BASE_IMAGE=rob_box_base:ros2-zenoh
FROM ${BASE_IMAGE}
RUN apt-get install -y ros-humble-robot-state-publisher ros-humble-xacro

# rtabmap - SLAM, использует специализированную базу
ARG BASE_IMAGE=rob_box_base:rtabmap
FROM ${BASE_IMAGE}
# Все зависимости уже есть!

# lslidar - лидар, использует PCL базу
ARG BASE_IMAGE=rob_box_base:pcl
FROM ${BASE_IMAGE}
# PCL, diagnostic-updater, libpcap уже установлены
```

#### Сборка базовых образов:

Базы собираются тем же путём, что и в CI (`L: Build Base Images`): состав, теги и build-args — из
`docker/build-manifest.yaml` (секция `base_images`), движок — `scripts/build/buildx_build.sh`.

```bash
cd ~/rob_box_project
scripts/build/build.py base all           # все базы (pcl — после ros2-zenoh)
scripts/build/build.py base rtabmap       # одна база
```

**Когда пересобирать базовые образы:**
- При обновлении upstream образов (rtabmap_ros, depthai-ros)
- При изменении версии ROS 2 или Zenoh
- При добавлении общих зависимостей
- НЕ нужно при изменении конфигов или launch файлов сервисов!

### 1. Структура папок сервисов (ОБНОВЛЕНО)

**Новая структура:** Каждый сервис имеет ТОЛЬКО Dockerfile, все конфиги и скрипты вынесены в общие папки

```
<service_name>/
└── Dockerfile           # ОБЯЗАТЕЛЬНО: только Dockerfile, ничего больше!
```

**Конфиги и скрипты:**
```
docker/<env>/
├── config/                          # Конфиги
│   ├── zenoh_router_config.json5    # ✅ Общие в корне
│   ├── zenoh_session_config.json5   # ✅ Общие в корне  
│   └── <service_name>/              # ✅ Специфичные в подпапке
│       ├── service_config.yaml
│       └── service_launch.py
│
└── scripts/                         # Скрипты
    ├── diagnose.sh                  # ✅ Утилитарные в корне
    ├── monitor.sh                   # ✅ Утилитарные в корне
    └── <service_name>/              # ✅ Скрипты запуска в подпапке
        └── start_service.sh
```

**Правила:**
- Для новых сервисов имя папки должно совпадать с именем сервиса в `docker-compose.yaml`
- В текущем репозитории есть legacy-исключения, где compose использует kebab-case, а папка — snake_case:
  - `voice-assistant` → `voice_assistant/`
  - `telegram-bot` → `telegram_bot/`
  - `led-matrix` → `led_matrix/`
  - `micro-ros-agent` → `micro_ros_agent/`
  - `robot-state-publisher` → `robot_state_publisher/`
  - `twist-mux` → `twist_mux/`
  - `ros2-control` → `ros2_control/`
- Такие legacy-имена не переименовываем без отдельной задачи, потому что это затрагивает workflows, compose, docs и локальные скрипты
- Для shared-конфигов, которые используют несколько сервисов, создаём отдельную подпапку по подсистеме, например `config/audio/`
- В папке сервиса ТОЛЬКО `Dockerfile`
- Все конфиги в `config/` (общие в корне, специфичные в `config/<service>/`)
- Все скрипты в `scripts/` (утилиты в корне, запуска в `scripts/<service>/`)
- Startup-скрипты сервисов должны лежать в `scripts/<service>/start_<service>.sh`
- Shared-конфиги для нескольких сервисов должны жить в подпапке подсистемы, например `config/monitoring/`
- Shared helper scripts могут оставаться в корне `scripts/`, если они используются несколькими сервисами

**Преимущества новой структуры:**
1. ✅ Единообразные пути в Dockerfile: `config/<service>/file` и `scripts/<service>/file`
2. ✅ Работает одинаково в docker compose и GitHub Actions
3. ✅ Легко понять где общие файлы, где специфичные
4. ✅ Не нужно помнить относительные пути `../` или `../../`

### 1.1 Допустимые исключения

Ниже перечислены исключения, которые считаются корректными и не должны удаляться в рамках обычной нормализации структуры:

- `../../src/rob_box_description:/workspace/src/rob_box_description:ro` в `robot-state-publisher` — это source bind для URDF package, а не runtime-config и не runtime-script.
- `config/monitoring/...` — это shared subsystem config для monitoring-стека, а не нарушение правила `config/<service>/...`.
- Общие для всех Pi скрипты и шаблоны Zenoh (`ros_with_namespace.sh`, `zenoh-router/start_zenoh_router.sh`, `zenoh_{router,session}_config.json5`) лежат в `docker/common/{scripts,config}` и монтируются `../common/scripts:/ros_scripts:ro` и `../common/config:/common_config:ro` (ADR-0159 В4); узловые адреса — `ZENOH_LISTEN_IP`/`ZENOH_CONNECT_ENDPOINTS` в compose узла. `patch_rtabmap_launch.py` — скрипт одного сервиса, лежит в `docker/main/scripts/rtabmap/`.

### 2. Правила volumes

#### Общее правило монтирования конфигов:

```yaml
volumes:
  - ./config:/config  # ВСЕГДА монтируем общую папку config
  - ../common/scripts:/ros_scripts:ro  # ros_with_namespace.sh, общий для всех Pi
  - ../common/config:/common_config:ro  # шаблон zenoh_session_config.json5
  - ./scripts/<service>:/scripts  # Service-local startup script, если нужен runtime script
```

**НЕ дублируем** отдельные файлы из config:
```yaml
# ❌ ПЛОХО - дублирование
volumes:
  - ./config:/config
  - ./config/zenoh_session_config.json5:/config/zenoh_session_config.json5  # Избыточно!
  - ./config/rtabmap/rtabmap.yaml:/config/rtabmap.yaml  # Избыточно!

# ✅ ХОРОШО - чисто и просто
volumes:
  - ./config:/config
  - ./maps:/maps  # Дополнительные volume только для persistent данных
```

### 2.1 Правила COPY в Dockerfile (ОБНОВЛЕНО)

**Основное правило:** runtime-конфиги, runtime-скрипты и service-local launch-файлы не копируются в образ. Они монтируются через `docker-compose.yaml` из `config/` и `scripts/`.

#### Что НЕ копируем в образ:

```dockerfile
# ❌ НЕПРАВИЛЬНО: runtime-файлы не должны запекаться в образ
COPY config/lslidar/lsx10_custom.yaml /config/lsx10_custom.yaml
COPY docker/main/scripts/lslidar/start_lslidar.sh /start_lslidar.sh
COPY config/oak-d/launch/oakd_with_apriltag.launch.py /launch/oakd_with_apriltag.launch.py
```

#### Что делаем вместо этого:

```dockerfile
# ✅ ПРАВИЛЬНО: Dockerfile содержит только неизменяемую инфраструктуру
ARG BASE_IMAGE=ghcr.io/krikz/rob_box_base:pcl
FROM ${BASE_IMAGE}

RUN apt-get update && apt-get install -y <deps> && rm -rf /var/lib/apt/lists/*

# Runtime-файлы приходят через compose volumes:
# - ./config:/config:ro
# - ./scripts/lslidar:/scripts:ro

CMD ["/scripts/start_lslidar.sh"]
```

**Исключение:** если файл действительно нужен во время `docker build` или `colcon build`, его можно `COPY`-нуть в образ. Но это не относится к обычным runtime YAML, startup scripts и service-local launch-файлам.

### 3. Environment Variables - стандартный набор

Все ROS 2 + Zenoh сервисы должны иметь:

```yaml
environment:
  # ROS 2 базовые
  - ROS_DOMAIN_ID=0
  - RMW_IMPLEMENTATION=rmw_zenoh_cpp
  
  # Zenoh конфигурация
  - ZENOH_SESSION_CONFIG_URI=/tmp/zenoh_session_config.json5
  - ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
  - ZENOH_ROUTER_CHECK_ATTEMPTS=10
  - RUST_LOG=zenoh=info
  
  # Дополнительные (для специфичных контейнеров)
  - LD_LIBRARY_PATH=/opt/ros/humble/opt/zenoh_cpp_vendor/lib:/opt/ros/humble/lib
  - QT_QPA_PLATFORM=offscreen  # Для headless режима
```

### 4. Naming Conventions

#### Container names:
- Простые, lowercase: `zenoh-router`, `oak-d`, `lslidar`, `apriltag`
- Суффикс `-vision` для Vision Pi если нужно различить: `zenoh-router-vision`

#### Image names:
- Формат: `<service>-custom:latest` для кастомных образов
- Пример: `robot-state-publisher-custom:latest`, `rtabmap-custom:latest`
- Официальные образы: `eclipse/zenoh:1.6.2`, `ros:humble-ros-base`

#### Volume paths:
- Всегда относительные пути от папки с docker-compose: `./config`, `./maps`, `./scripts`
- Внутри контейнера стандартные пути: `/config`, `/maps`, `/workspace`

### 5. Скрипты (ОБНОВЛЕНО)

#### Расположение:

```
docker/<env>/scripts/
├── diagnose.sh                    # ✅ Утилитарные скрипты в корне
├── monitor.sh
├── update_and_restart.sh
└── <service>/                     # ✅ Скрипты запуска в подпапках
    └── start_service.sh
```

**Правила:**
- Утилитарные скрипты (диагностика, мониторинг) - в корне `scripts/`
- Скрипты запуска сервисов - в `scripts/<service>/start_*.sh`
- НЕ хранить скрипты в `docker/<env>/<service>/scripts/` (старая структура)

#### Структура скрипта запуска (start_*.sh):

```bash
#!/bin/bash
set -e

# 1. Ждём Zenoh Router
echo "Waiting for Zenoh Router..."
attempts=${ZENOH_ROUTER_CHECK_ATTEMPTS:-10}
for i in $(seq 1 $attempts); do
  if wget -qO- http://localhost:8000/@/local/router &>/dev/null; then
    echo "Zenoh Router is ready!"
    break
  fi
  sleep 2
done

# 2. Source ROS 2
source /opt/ros/humble/setup.bash
[ -f /ws/install/setup.bash ] && source /ws/install/setup.bash

# 3. Запуск основного процесса
exec ros2 launch <package> <launch_file>
```

#### Использование в Dockerfile:

```dockerfile
# Startup script приходит через volume mount из scripts/<service>/
CMD ["/scripts/start_<service>.sh"]
```

### 6. Device Access

Для доступа к железу (камеры, LiDAR, serial):

```yaml
# USB устройства (камеры)
privileged: true
volumes:
  - /dev/bus/usb:/dev/bus/usb

# Serial устройства (LiDAR)
privileged: true
devices:
  - /dev/ttyACM0:/dev/ttyACM0
```

### 7. Memory Limits (для Raspberry Pi)

Обязательно для тяжёлых сервисов на Pi:

```yaml
# Vision Pi: 8GB RAM total
mem_limit: 6g          # Оставляем 2GB для системы
memswap_limit: 7g      # 6GB RAM + 1GB swap max
```

**ADR-0111 (issue #2621):** каждый контейнер **обязан** иметь `mem_limit`.
Если контейнер лёгкий (Zenoh router, voice-action-server) — лимит
всё равно ставится (например, 128 MB), чтобы при OOM-killer сначала
пострадал виновник, а не случайный сосед.

**Vision Pi с 2026-09-15 использует zram-swap (4 GB, zstd)** — см.
`docs/adr/0111-vision-pi-zram-swap-and-container-limits.md` и
`host/vision/README.md`. Без zram `memswap_limit` бесполезен — нет
устройства для свопа.

### 8. Network Mode

Всегда `network_mode: host` для ROS 2 + Zenoh:

```yaml
network_mode: host  # Для multicast discovery и Zenoh
```

### 9. Restart Policy

```yaml
restart: unless-stopped  # Стандарт для production сервисов
```

### 10. Dependencies

```yaml
depends_on:
  - zenoh-router  # Все сервисы зависят от Zenoh Router
```

### 11. Остановка контейнера (#5340)

`docker stop` и `compose down` шлют сигнал только PID 1 контейнера. PID 1 получает лишь те сигналы, на которые
сам поставил обработчик. Остальные ядро отбрасывает: контейнер стоит до таймаута и получает SIGKILL, узел
завершается без своих деструкторов. Замер 09.12.2026: так останавливались 23 контейнера из 29, шаг остановки
в деплое занимал 42–63 с на плату.

Сервис получает настройку по тому, что станет его PID 1:

| PID 1 | Настройка в compose | Что происходит при остановке |
|---|---|---|
| скрипт с `trap … TERM` или узел со своим обработчиком SIGTERM | ничего | скрипт или узел завершает работу сам |
| `/zenohd`, python-скрипт, bash без `trap` | `init: true` | PID 1 — `docker-init`, процесс получает SIGTERM и завершается |
| `exec ros2 launch …` | `stop_signal: SIGINT` | launch гасит свои узлы и ждёт их: 5 с до SIGTERM, ещё 5 с до SIGKILL |
| `exec ros2 run …` | `init: true`, `stop_signal: SIGINT`, в `environment` — `*stop-process-group` | SIGINT получают обёртка `ros2 run` и узел вместе, как по Ctrl-C в терминале |

Почему SIGINT: `ros2 launch` и `ros2 run` ловят только его, а узел rclpy на rmw_zenoh (rclpy 3.3.22,
rmw_zenoh_cpp 0.1.11) по SIGTERM закрывает сессию и остаётся в `spin`. По SIGINT он выходит за доли секунды.
Обёртка `ros2 run` сигнал узлу не передаёт, поэтому одного `stop_signal: SIGINT` ей мало.

Исключение — клиенты службы `hailort_service` на Vision Pi (сервисы с томом `/tmp/hailort_uds.sock`:
`vision-hailo`, `vision-face`). Им `stop_signal: SIGKILL`. Когда клиент HailoRT 4.24 выходит штатно, служба на
хосте падает с SIGSEGV; когда клиента убивают, служба пишет «Client disconnected» и работает дальше. Замер
10.12.2026: три остановки по SIGINT — три падения службы; за месяц до этого, когда клиента убивал docker по
таймауту, — ни одного (#5365). Другим сервисам SIGKILL как сигнал остановки запрещён.

Сторож `tests/unit/docker/test_container_stop.py` сам определяет PID 1 сервиса по `entrypoint`, `command` и
стартовому скрипту и называет недостающие строки. Он же проверяет исключение: SIGKILL есть у клиентов
`hailort_service` и только у них.

### 12. Команда ROS в работающем контейнере (#5242)

Узел службы запускает `ros_with_namespace.sh`. Команду на несколько секунд — пробу, `ros2 topic …`, сценарий
стенда — запускайте через `/ros_scripts/ros_tool.sh`. Каталог `/ros_scripts` смонтирован во все контейнеры ROS.

```bash
docker exec <контейнер> /ros_scripts/ros_tool.sh ros2 topic list
docker exec <контейнер> /ros_scripts/ros_tool.sh -t 9 ros2 topic hz /scan
docker exec <контейнер> /ros_scripts/ros_tool.sh python3 /tmp/probe.py
```

Причина. Команда, запущенная как служба, оставляет память в долгоживущих узлах платы. Замер на роботе 11.12.2026,
50 команд подряд на Main Pi: +44 МиБ в процессах ROS платы. Через `ros_tool.sh` те же 50 команд оставляют от 1,7
до 4,9 МиБ. Скрипт задаёт команде режим zenoh `client` и не выпускает её сообщения в `/parameter_events`.
Причины и замер — ADR-0179 §4, опыт Э7.

Правила:

1. Ограничивайте время ключом `-t <секунды>`, а не командой `timeout N`. Ключ `-t` шлёт SIGINT, через 5 с —
   SIGKILL. Код возврата 124: команда остановлена по времени. `timeout N ros2 …` в контейнере срока не даёт
   (стенд ПК и робот, 12.12.2026, `rmw_zenoh` 0.1.11; ADR-0179 §4, опыт Э8):
   - `timeout` шлёт SIGTERM. Команда `ros2` на Python от него не выходит: узел `rclpy` на `rmw_zenoh` по SIGTERM
     закрывает сессию и остаётся в `spin` (§11). `timeout` ждёт её без срока, `docker exec` не возвращается,
     CLI остаётся в контейнере (на стенде 58 МиБ на процесс). Это гонка в `rclpy` (ros2/rclpy#1764). В ветке
     `humble` она исправлена 17.11.2026 (ros2/rclpy#1768); в выпуск 3.3.22, который стоит в образах, исправление
     не вошло. На стенде с `rclpy` из ветки `humble` команда под `timeout` выходит с кодом 124.
   - Демон ros2 остаётся в группе процессов команды, которая его запустила, и получает SIGTERM вместе с ней.
     Он не выходит и дальше отвечает `Fault 1: !rclpy.ok()` каждой команде без `--no-daemon`. Демон слушает
     `127.0.0.1:11511`: при `network_mode: host` он один на все контейнеры платы. Лечение: `ros2 daemon stop`
     в любом контейнере платы. Это ros2/ros2cli#885; исправление (ros2/ros2cli#887) есть в `jazzy` и `rolling`,
     в ветке `humble` его нет. Отказ демона получен на стенде ПК; на роботе 12.12.2026 демон Main Pi здоров.
   - `timeout N docker exec <контейнер> … ros2 …` на хосте платы срока тоже не даёт: по сроку останавливается
     только `docker exec`, команда `ros2` остаётся в контейнере при любом сигнале. Робот, 13.12.2026: после
     `timeout 5 docker exec oak-d … ros2 topic hz` и `timeout 5 docker exec voice-assistant … ros2 topic pub --once`
     в контейнере оставалось по одной команде; после `ros_tool.sh -t 5` — ни одной.
   - Команда `ros2` на машине без контейнера (рабочая машина) — `timeout -s KILL N ros2 …`.
2. После сеанса проверьте, что команд не осталось: `docker top <контейнер> | grep 'ros2 topic'`.
3. Роутер платы недоступен — команда завершается с кодом 1 за 3 с. Команда, запущенная как служба, в этом случае
   показывает пустой граф с кодом 0.
4. Команда, которая сама публикует в `/parameter_events`, через `ros_tool.sh` данные не отправит.
5. Команда в контейнере сима на песочнице стенда HIL — с ключом `-m peer`:
   `docker exec <контейнер сима> /ros_scripts/ros_tool.sh -m peer /entrypoint.sh <команда>`. Режим сессии остаётся
   `peer`: прямых линков к узлам плат у песочницы нет и так, а `/clock` и правда Gazebo идут пробе напрямую, не через
   роутер. Запрет своих сообщений в `/parameter_events` действует и в этом режиме.
6. Команда делит лимит памяти со службой контейнера (#5743). Процесс `ros2` занимает 37–39 МиБ; демон ros2,
   которого он поднимает, — ещё около 40 МиБ и остаётся в контейнере на два часа. Если до лимита памяти
   контейнера меньше 96 МиБ, `ros_tool.sh` команду не запускает: код возврата 3, в stderr — лимит, занятое и запас.
   Запустите команду в контейнере с запасом: `docker stats --no-stream <контейнер>`. Порог меняет переменная
   `ROS_TOOL_MIN_FREE_MB` (МиБ); `0` отключает проверку. У контейнера без лимита (Main Pi) проверки нет.
   Робот, 14.12.2026: две команды `ros2 topic bw` в `sensor-bridge` (лимит 128 МиБ, служба занимает 58) —
   7 OOM-kill за две минуты, ядро трижды убило мост платы датчиков.

Сторож `tests/unit/docker/test_ros_tool.py` исполняет скрипт и проверяет, что пробы деплоя идут через него.
Скрипты стенда — `scripts/hil/hil.sh`, `scripts/hil/checks/run_checks.sh` и сценарии в `scripts/hil/` — сторожит
`tests/unit/scripts/test_hil_ros_tool.py`: команда ROS идёт через `ros_tool.sh`, `timeout N ros2 …` в них нет.
Срок команды `ros2` во всех сценариях оболочки, workflow, compose и Dockerfile репозитория сторожит
`tests/unit/scripts/test_ros_cli_time_limit.py` (#5516): ни `timeout N ros2 …`, ни `timeout N docker exec … ros2 …`
без ключа `-t` у `ros_tool.sh`.

## Workflow для добавления нового сервиса

1. **Создать структуру:**
   ```bash
   cd docker/<env>
  mkdir -p my-service config/my-service scripts/my-service
  touch my-service/Dockerfile
  touch scripts/my-service/start_my_service.sh
   ```

2. **Dockerfile:**
   ```dockerfile
   FROM ros:humble-ros-base

   RUN apt-get update && apt-get install -y \
       ros-humble-rmw-zenoh-cpp \
       <other-deps> \
       && rm -rf /var/lib/apt/lists/*

   # Runtime-конфиги и startup scripts НЕ копируем.
   CMD ["/scripts/start_my_service.sh"]
   ```

3. **docker-compose.yaml:**
   ```yaml
   my-service:
     build:
       context: .
       dockerfile: my-service/Dockerfile
     container_name: my-service
     network_mode: host
     environment:
       - ROS_DOMAIN_ID=0
       - RMW_IMPLEMENTATION=rmw_zenoh_cpp
       - ZENOH_SESSION_CONFIG_URI=/tmp/zenoh_session_config.json5
       - *zenoh_listen_ip  # x-zenoh-listen-ip в начале compose узла (ADR-0159 В4)
       - ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
       - ZENOH_ROUTER_CHECK_ATTEMPTS=10
       - RUST_LOG=zenoh=info
     volumes:
       - ./config:/config:ro
       - ../common/scripts:/ros_scripts:ro
       - ../common/config:/common_config:ro
       - ./scripts/my-service:/scripts:ro
       - /dev/shm:/dev/shm
     depends_on:
       - zenoh-router
     restart: unless-stopped
   ```

4. **Добавить runtime-файлы:**
   ```bash
  vim config/my-service/my_config.yaml
  vim scripts/my-service/start_my_service.sh
  chmod +x scripts/my-service/start_my_service.sh
   ```

5. **Проверить compose и запустить:**
   ```bash
   docker compose config
   docker compose build my-service
   docker compose up -d my-service
   docker compose logs -f my-service
   ```

### Примеры из проекта

### Сервисная папка содержит только Dockerfile:
- `zenoh-router/` - только Dockerfile
- `apriltag/` - только Dockerfile
- `rtabmap/` - только Dockerfile

### Startup script в `scripts/<service>/`:
- `docker/main/scripts/robot_state_publisher/start_robot_state_publisher.sh`
- `docker/main/scripts/rtabmap/start_rtabmap.sh`
- `docker/main/scripts/lslidar/start_lslidar.sh`

### Service-specific config в `config/<service>/`:
- `config/rtabmap/`
- `config/lslidar/`

### Shared subsystem config:
- `config/monitoring/promtail-config.yaml`

## Checklist для ревью

При добавлении/изменении сервиса проверить:

- [ ] Для новых сервисов папка сервиса называется как сервис в `docker-compose.yaml` (legacy-исключения проверяются отдельно)
- [ ] В папке сервиса ТОЛЬКО Dockerfile
- [ ] Конфиги: общие в `config/`, специфичные в `config/<service>/`
- [ ] Скрипты: утилитарные в `scripts/`, запуска в `scripts/<service>/`
- [ ] Volume монтирование: `./config:/config`, service-local script mount и без дублей
- [ ] В Dockerfile нет `COPY config/` и `COPY scripts/` для runtime-файлов
- [ ] Стандартный набор environment переменных
- [ ] Approved exceptions задокументированы, если сервис использует source bind или shared subsystem config
- [ ] `network_mode: host`
- [ ] `depends_on: zenoh-router`
- [ ] `restart: unless-stopped`
- [ ] Остановка: настройка под PID 1 сервиса (раздел 11), `docker stop` укладывается в секунды
- [ ] Для Pi: memory limits если сервис тяжёлый

## Миграция на новую структуру (2025-10-10)

### Что изменилось:

**СТАРАЯ структура (НЕ работает в CI/CD):**
```
docker/vision/
├── config/                        # Общие конфиги
├── scripts/                       # Утилитарные скрипты
├── oak-d/
│   ├── Dockerfile
│   ├── config/                    # ❌ Специфичные конфиги здесь
│   └── scripts/                   # ❌ Скрипты запуска здесь
│       └── start_oak_d.sh
```

## Миграция существующих сервисов

Если нашли нарушения стандартов:

1. Переместить startup-скрипты в `scripts/<service>/`
2. Переместить service-specific runtime-конфиги в `config/<service>/`
3. Убрать дублирующие file-level bind mounts, если достаточно `./config:/config`
4. Оставить shared helper scripts в корне `scripts/`, только если они используются несколькими сервисами
5. Если есть source bind или shared subsystem config, явно задокументировать это как approved exception
6. Проверить `docker compose config`, затем запуск сервиса

---

**Версия:** 2.1  
**Дата:** 2026-03-08  
**Автор:** AI Agent (GitHub Copilot)  
**Изменения:** Актуализированы правила runtime layout, approved exceptions и service-local startup scripts
