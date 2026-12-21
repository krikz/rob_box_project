# Архитектура системы РОББОКС

<div align="center">
  <strong>Полное техническое описание архитектуры автономного робота</strong>
  <br>
  <sub>Версия: 1.2.0 | Дата: 2026-05-15</sub>
</div>

> **📝 Последние обновления:**
> - **24 августа 2026** — добавлена секция §5.4 Avatar Supervisor (см. [ADR-0028](../adr/0028-avatar-supervisor.md)); Quest-аватар и Telegram-бот становятся клиентами единого координатора режимов (Phase 2, дизайн)
> - 24 октября 2025 — Perception и LSLIDAR перемещены с Vision Pi на Main Pi
> - 24 октября 2025 — Добавлена система мониторинга (Grafana, Prometheus, Loki)
> - 24 октября 2025 — Исправлены TF трансформации (robot-state-publisher с Zenoh wrapper)
> - 24 октября 2025 — Голосовой ассистент получил time awareness и синтенизацию TTS
> - 24 октября 2025 — Полная документация Zenoh namespace и облачного подключения

---

## 📖 Содержание

1. [Обзор архитектуры](#1-обзор-архитектуры)
2. [Аппаратная архитектура](#2-аппаратная-архитектура)
3. [Сетевая топология](#3-сетевая-топология)
4. [Программная архитектура](#4-программная-архитектура)
5. [ROS 2 граф](#5-ros-2-граф)
   - 5.4. [Avatar Supervisor](#54-avatar-supervisor--координатор-режимов-аватара)
6. [Docker инфраструктура](#6-docker-инфраструктура)
7. [Потоки данных](#7-потоки-данных)
8. [Принятые решения](#8-принятые-решения)

---

## 1. Обзор архитектуры

### 1.1. Концепция системы

РОББОКС построен по принципу **распределённой обработки** с разделением вычислительной нагрузки между тремя Raspberry Pi (Sound Pi добавлен 19.10.2026, ADR-0159):

- **Vision Pi** — специализируется на обработке изображений (камеры, Hailo, лица, LED-матрица)
- **Sound Pi** — голос и оператор: ReSpeaker, голосовой ассистент, SuperCollider, ТАРС, Quest, Telegram-бот
- **Main Pi** — отвечает за навигацию, планирование, SLAM и управление

Такая архитектура позволяет:
- ✅ Распределить вычислительную нагрузку
- ✅ Масштабировать систему (легко добавить новые узлы)
- ✅ Изолировать критичные процессы (сбой камеры не влияет на навигацию)
- ✅ Оптимизировать сетевой трафик (обработка данных локально)

### 1.2. Ключевые принципы

| Принцип | Описание | Преимущества |
|---------|----------|--------------|
| **Микросервисная архитектура** | Каждая функция — отдельный Docker контейнер | Изолированность, обновляемость |
| **Декларативная конфигурация** | Docker Compose + Volume-монтирование | Не нужна пересборка при изменении конфигов |
| **Middleware decoupling** | Zenoh для связи между Pi | Устойчивость к сетевым сбоям |
| **Hardware abstraction** | ROS 2 интерфейсы | Замена компонентов без изменения кода |

---

## 2. Аппаратная архитектура

### 2.1. Схема подключений

```mermaid
%%{init: {'theme':'base', 'themeVariables': { 'primaryColor':'#e8f4f8','primaryTextColor':'#000','primaryBorderColor':'#2c5282','lineColor':'#2c5282'}}}%%
graph TB
    subgraph ROBBOX["🤖 РОББОКС"]
        subgraph VisionPi["Vision Pi 5 (8GB)"]
            OAK["OAK-D Lite<br/>(USB3)"]
            MJPEG["MJPEG Camera<br/>720p (USB)"]
            LED["381 LED<br/>NeoPixel (SPI)"]
            
            OAK -.USB.-> VisionPi
            MJPEG -.USB.-> VisionPi
            LED -.SPI.-> VisionPi
        end
        
        subgraph SoundPi["Sound Pi 5 (8GB)"]
            ReSpeaker["ReSpeaker<br/>Mic v2 (USB)"]
            
            ReSpeaker -.USB.-> SoundPi
        end
        
        subgraph MainPi["Main Pi 5 (16GB)"]
            LIDAR["LS LiDAR N10<br/>(USB ACM)"]
            CAN["CAN HAT<br/>(Isolated)"]
            ESP32["ESP32<br/>Sensor Hub + BMC"]
            VESC["2× VESC<br/>Motor Control"]
            
            LIDAR -.USB.-> MainPi
            CAN <--> ESP32
            CAN --> VESC
        end
        
        Battery["2× 10S2P Li-ion<br/>36/42V, параллельно"]
        Buck12V["12V Buck<br/>(Isolated)"]
        Buck5V["5V Buck<br/>(Isolated)"]
        
        Battery --> Buck12V
        Battery --> Buck5V
        Buck12V -.питание.-> MainPi
        Buck12V -.питание.-> VisionPi
        Buck5V -.питание.-> LED
        Buck12V --> VESC
        
        VisionPi <==GbE 10.1.1.x==> MainPi
        SoundPi <==GbE 10.1.1.x==> MainPi
        SoundPi <==GbE 10.1.1.x==> VisionPi
    end
    
    style VisionPi fill:#e8f4f8,stroke:#2c5282,stroke-width:2px
    style SoundPi fill:#e8f4f8,stroke:#2c5282,stroke-width:2px
    style MainPi fill:#fff3cd,stroke:#856404,stroke-width:2px
    style Battery fill:#ffcccc,stroke:#cc0000,stroke-width:2px
    style Buck12V fill:#ccffcc,stroke:#00cc00,stroke-width:2px
    style Buck5V fill:#ccffcc,stroke:#00cc00,stroke-width:2px
```

### 2.2. Компоненты по функциям

#### Вычислительные узлы

| Компонент | Модель | CPU | RAM | Функции |
|-----------|--------|-----|-----|---------|
| **Main Pi** | Raspberry Pi 5 | 4-core ARM Cortex-A76 @ 2.4GHz | 16GB | SLAM, Nav2, Control, Perception, LSLIDAR |
| **Vision Pi** | Raspberry Pi 5 | 4-core ARM Cortex-A76 @ 2.4GHz | 8GB | Vision, AprilTag, Hailo, LED |
| **Sound Pi** | Raspberry Pi 5 | 4-core ARM Cortex-A76 @ 2.4GHz | 8GB | Voice Assistant, SuperCollider, ТАРС, Quest, Telegram-бот (ADR-0159) |

#### Сенсоры

| Сенсор | Интерфейс | Частота | Подключение | Назначение |
|--------|-----------|---------|-------------|------------|
| **LS LiDAR N10** | USB (ACM) | 10 Hz | Main Pi | 2D картография (перемещён 24.10.2025) |
| **OAK-D Lite** | USB 3.0 | 5-10 Hz | Vision Pi | RGB-D, AprilTag |
| **MJPEG Camera** | USB 2.0 | 30 Hz | Vision Pi | Потолочная навигация (720p YUY2) |
| **ReSpeaker Mic v2** | USB 2.0 | — | Sound Pi | Голосовое управление (6-mic array) |
| **Temperature Sensors** | I2C | 1 Hz | ESP32 Hub | Мониторинг температуры компонентов |
| **BMS** (planned) | UART | 1 Hz | ESP32 Hub | Мониторинг аккумулятора |

#### Актуаторы

| Актуатор | Интерфейс | Управление | Подключение | Назначение |
|----------|-----------|------------|-------------|------------|
| **2× VESC** | CAN Bus | Velocity/Current | Main Pi (CAN HAT isolated) | Привод колёс |
| **381× NeoPixel LED** | SPI | RGB data | Vision Pi (GPIO10/SPI) | Визуальная индикация (4× 8×8 + 1× 25×5) |
| **Cooling Fans** | PWM | Duty cycle | ESP32 Hub | Охлаждение компонентов |

#### Питание

| Компонент | Напряжение | Источник | Описание |
|-----------|-----------|----------|----------|
| **Battery** | 36V ном. / 42V заряд — 2× 10S2P Li-ion параллельно (10S4P), см. [HARDWARE.md §6.1](HARDWARE.md) | — | Основное питание |
| **12V Buck** | 12V | Battery → isolated buck | Raspberry Pi 5, VESC |
| **5V Buck** | 5V | Battery → isolated buck | NeoPixel LED (381×), сенсоры |
| **CAN HAT** | 5V | Main Pi | Гальваническая развязка CAN |

---

## 3. Сетевая топология

### 3.1. Dual Network Design

Система использует **две независимые сети**:

```mermaid
%%{init: {'theme':'base', 'themeVariables': { 'primaryColor':'#e8f4f8','primaryTextColor':'#000','primaryBorderColor':'#2c5282'}}}%%
graph TB
    subgraph Ethernet["📡 GIGABIT ETHERNET<br/>Передача данных между Pi (images, lidar, etc.)<br/>Скорость: 1000 Mbps"]
        VisionEth["Vision Pi (eth0)<br/>10.1.1.11"]
        MainEth["Main Pi (eth0)<br/>10.1.1.10"]
        SoundEth["Sound Pi (eth0)<br/>10.1.1.12"]
        VisionEth <==ROS/Zenoh<br/>данные==> MainEth
        SoundEth <==ROS/Zenoh==> MainEth
        SoundEth <==ROS/Zenoh==> VisionEth
    end
    
    subgraph WiFi["📶 WIFI<br/>SSH доступ, управление, мониторинг<br/>Скорость: 100-300 Mbps"]
        VisionWlan["Vision Pi (wlan0)<br/>10.1.1.21"]
        MainWlan["Main Pi (wlan0)<br/>10.1.1.20"]
        SoundWlan["Sound Pi (wlan0)<br/>10.1.1.22"]
        Router["Router<br/>DHCP"]
        HostPC["Host PC<br/>Foxglove<br/>10.1.1.5"]
        
        VisionWlan <-.SSH.-> Router
        MainWlan <-.SSH.-> Router
        SoundWlan <-.SSH.-> Router
        Router <-.-> HostPC
    end
    
    style Ethernet fill:#e8f4f8,stroke:#2c5282,stroke-width:3px
    style WiFi fill:#fff3cd,stroke:#856404,stroke-width:3px
    style VisionEth fill:#cce5ff,stroke:#004085,stroke-width:2px
    style MainEth fill:#cce5ff,stroke:#004085,stroke-width:2px
    style SoundEth fill:#cce5ff,stroke:#004085,stroke-width:2px
    style VisionWlan fill:#f8d7da,stroke:#721c24,stroke-width:2px
    style MainWlan fill:#f8d7da,stroke:#721c24,stroke-width:2px
    style SoundWlan fill:#f8d7da,stroke:#721c24,stroke-width:2px
```

### 3.2. IP-адресация

| Устройство | Ethernet (eth0) | WiFi (wlan0) | Назначение интерфейса |
|------------|-----------------|--------------|------------------------|
| **Main Pi** | 10.1.1.10 | 10.1.1.20 | eth0: ROS/Zenoh, wlan0: SSH |
| **Vision Pi** | 10.1.1.11 | 10.1.1.21 | eth0: ROS/Zenoh, wlan0: SSH |
| **Sound Pi** | 10.1.1.12 | 10.1.1.22 | eth0: ROS/Zenoh, wlan0: SSH (ADR-0159) |
| **Host PC** | — | 10.1.1.5 | Visualization, monitoring |

**⚠️ ВАЖНО**: 
- ROS 2 / Zenoh используют **ТОЛЬКО** Ethernet (10.1.1.x)
- WiFi используется **ТОЛЬКО** для SSH и управления
- Это предотвращает перегрузку WiFi потоками данных

### 3.3. Zenoh топология

```mermaid
%%{init: {'theme':'base', 'themeVariables': { 'primaryColor':'#e8f4f8','primaryTextColor':'#000','primaryBorderColor':'#2c5282'}}}%%
graph TB
    Cloud["☁️ zenoh.robbox.online<br/>:7447<br/>(Облако)"]
    
    MainRouter["Main Pi Zenoh Router<br/>10.1.1.10:7447<br/>mesh peer mode"]
    
    VisionRouter["Vision Pi Zenoh Router<br/>10.1.1.11:7447<br/>client mode"]
    
    SoundRouter["Sound Pi Zenoh Router<br/>10.1.1.12:7447<br/>connect: Main + Vision"]
    
    MainNodes["Local ROS2 Nodes<br/>via rmw_zenoh_cpp<br/>- rtabmap<br/>- twist_mux<br/>- nav2"]
    
    VisionNodes["Local ROS2 Nodes<br/>via rmw_zenoh_cpp<br/>- oak-d<br/>- AprilTag<br/>- led-matrix"]
    
    SoundNodes["Local ROS2 Nodes<br/>via rmw_zenoh_cpp<br/>- voice-assistant<br/>- supercollider<br/>- supervisor"]
    
    Cloud <==TCP/TLS==> MainRouter
    MainRouter <==UDP/TCP==> VisionRouter
    MainRouter <==UDP/TCP==> SoundRouter
    VisionRouter <==UDP/TCP==> SoundRouter
    MainRouter --> MainNodes
    VisionRouter --> VisionNodes
    SoundRouter --> SoundNodes
    
    style Cloud fill:#cce5ff,stroke:#004085,stroke-width:2px
    style MainRouter fill:#d4edda,stroke:#28a745,stroke-width:3px
    style VisionRouter fill:#fff3cd,stroke:#856404,stroke-width:2px
    style SoundRouter fill:#fff3cd,stroke:#856404,stroke-width:2px
    style MainNodes fill:#e8f4f8,stroke:#2c5282,stroke-width:2px
    style VisionNodes fill:#e8f4f8,stroke:#2c5282,stroke-width:2px
    style SoundNodes fill:#e8f4f8,stroke:#2c5282,stroke-width:2px
```

**Режимы работы**:
- **Main Pi**: `peer` — центральный узел, может работать автономно
- **Vision Pi**: `client` — подключается к Main Pi, зависит от него
- **Sound Pi**: `client` — подключается к Main Pi и напрямую к Vision Pi (ADR-0159 §2.2, вариант Б)
- **Cloud**: `peer` — опциональное подключение для удалённого мониторинга

---

## 4. Программная архитектура

### 4.1. Уровни абстракции

```mermaid
%%{init: {'theme':'base', 'themeVariables': { 'primaryColor':'#e8f4f8','primaryTextColor':'#000','primaryBorderColor':'#2c5282'}}}%%
graph TD
    subgraph AppLayer["📱 Application Layer"]
        Nav2["Nav2<br/>Navigation"]
        Anim["Animations<br/>Manager"]
        Behav["Behaviors<br/>(Future)"]
    end
    
    subgraph Middleware["⚙️ ROS 2 Middleware Layer (Zenoh)"]
        Topics["Topics | Services | Actions | Parameters"]
    end
    
    subgraph PerceptionControl["🔍 Perception & Control Layer"]
        RTAB["RTAB-Map<br/>SLAM"]
        April["AprilTag<br/>Detector"]
        Control["ros2_control<br/>(VESC)"]
    end
    
    subgraph DriverLayer["🔌 Driver Layer"]
        LidarDrv["LS LiDAR<br/>Driver"]
        OAKDrv["OAK-D<br/>Driver"]
        VESCDrv["VESC CAN<br/>Driver"]
    end
    
    subgraph Hardware["🔩 Hardware Layer"]
        LidarHW["LS LiDAR N10"]
        OAKHW["OAK-D Lite"]
        VESCHW["VESC Controllers"]
        Sensors["Sensors"]
    end
    
    Nav2 --> Topics
    Anim --> Topics
    Behav --> Topics
    
    Topics --> RTAB
    Topics --> April
    Topics --> Control
    
    RTAB --> LidarDrv
    April --> OAKDrv
    Control --> VESCDrv
    
    LidarDrv --> LidarHW
    OAKDrv --> OAKHW
    VESCDrv --> VESCHW
    
    style AppLayer fill:#e8f4f8,stroke:#2c5282,stroke-width:2px
    style Middleware fill:#fff3cd,stroke:#856404,stroke-width:2px
    style PerceptionControl fill:#d4edda,stroke:#28a745,stroke-width:2px
    style DriverLayer fill:#f8d7da,stroke:#721c24,stroke-width:2px
    style Hardware fill:#cccccc,stroke:#666666,stroke-width:2px
```

### 4.2. Компоненты по слоям

#### Application Layer
- **Nav2 Stack**: Глобальное и локальное планирование траектории
- **Animation Manager**: Управление LED анимациями и эмоциями
- **Behavior Trees** (future): Высокоуровневое управление поведением
- **Avatar Supervisor** (Phase 2, [ADR-0028](../adr/0028-avatar-supervisor.md)): координатор режимов аватара и единственная точка, через которую внешние клиенты (Quest WebXR, Telegram-бот) получают `teleop_floor` и `voice_floor`

#### Middleware Layer
- **Zenoh Router**: Маршрутизация сообщений между узлами
- **rmw_zenoh_cpp**: ROS 2 Middleware для интеграции с Zenoh
- **DDS Bridge** (optional): Мост в классический DDS при необходимости

#### Perception & Control
- **RTAB-Map**: 3D SLAM с RGB-D и LiDAR fusion
- **AprilTag Detection**: Визуальная локализация по маркерам
- **ros2_control**: Управление приводами через абстрактный интерфейс

#### Driver Layer
- **lslidar_driver**: Получение сканов от 2D LiDAR
- **depthai_ros**: Обработка данных от OAK-D камеры
- **vesc_driver**: CAN-интерфейс для управления моторами
- **perception_bridge** (Sound Pi, profile `sensors`): serial-связь с ESP32 сенсорным хабом (ADR-0159 §2.4)

---

## 5. ROS 2 граф

### 5.1. Main Pi - ROS 2 Nodes

```
Main Pi (10.1.1.10)
├─ /zenoh_router              # Zenoh bridge
├─ /twist_mux                 # Velocity multiplexer
├─ /rtabmap                   # SLAM node
│  ├─ Subscribed: /scan, /camera/*, /odom
│  └─ Published: /map, /rtabmap/localization_pose
├─ /lslidar_driver            # LiDAR driver (перемещён с Vision Pi 24.10.2025)
│  └─ Published: /scan
├─ /perception_*              # Perception nodes (перемещены с Vision Pi 24.10.2025)
│  ├─ /health_monitor         # Health monitoring
│  └─ /context_aggregator     # Context aggregation
├─ /robot_state_publisher     # TF publisher (исправлен Zenoh wrapper 24.10.2025)
│  └─ Published: /tf, /tf_static
├─ /nav2_*                    # Navigation stack (future)
│  ├─ /controller_server
│  ├─ /planner_server
│  ├─ /behavior_server
│  └─ /bt_navigator
└─ /vesc_driver               # Motor control
   ├─ Subscribed: /cmd_vel
   └─ Published: /odom, /vesc/sensors/core
```

### 5.2. Vision Pi - ROS 2 Nodes

```
Vision Pi (10.1.1.11)
├─ /zenoh_router              # Zenoh bridge (client mode)
└─ /oak_d_node                # Camera driver (with integrated AprilTag detection)
   ├─ Published: /camera/color/image_raw
   │             /camera/depth/image_rect_raw
   │             /camera/color/camera_info
   └─ /apriltag_node          # Marker detector (runs in same container)
      ├─ Subscribed: /camera/color/image_raw
      │              /camera/color/camera_info
      └─ Published: /apriltag/detections
                    /tf (tag transforms)
```

**Примечание:** LSLIDAR и Perception были перемещены на Main Pi (24 октября 2025) для оптимизации ресурсов Vision Pi.
Голосовой стек (`/voice_assistant`, ReSpeaker) с 19.10.2026 живёт на Sound Pi (ADR-0159), а `avatar-arbiter`,
`rob_box_quest` и `telegram-bot` переехали туда же с PR-7 (волна 2, решение Шифу 20.10) — п. 5.2a. На Vision Pi
остаются также `vision-hailo`, `vision-face`, `ceiling-camera` и `led-matrix`.

### 5.2a. Sound Pi - ROS 2 Nodes

```
Sound Pi (10.1.1.12)
├─ /zenoh_router              # Zenoh router (connect: Main Pi + Vision Pi)
├─ /voice_assistant           # Voice assistant (ReSpeaker: микрофоны, колонки, LED-кольцо)
│  ├─ Subscribed: /perception/events
│  └─ Published: /dialogue/text
│                /audio/tts
│                /voice/dialogue/state
├─ /avatar_supervisor         # Avatar mode coordinator (Phase 2, ADR-0028): контейнер avatar-arbiter
│  ├─ Published: /avatar/state
│  ├─ Services: AcquireFloor, ReleaseFloor, SetAvatarMode, SetVoiceMode
│  └─ Subscribes: client heartbeats, /odom, /device/snapshot
├─ /rob_box_quest             # Meta Quest / WebXR telepresence (Phase 1+, ADR-0027)
│  ├─ WSS: wss://10.1.1.12:8443/quest (Caddy + self-signed TLS)
│  ├─ Publishes: cmd_vel_quest, cmd_vel_emergency
│  └─ Subscribes: /camera/color/image_raw, /scan, /voice/dialogue/state
├─ telegram-bot               # Telegram operator interface (контейнер, метрики :9101)
├─ avatar-supervisor (ТАРС)   # Контейнер ТАРС: диалог оператора и ТАРС, общий /data/harness_voice.db с voice-assistant (ADR-0159 В8)
├─ voice-action-server        # HTTP-sidecar для action/PASTE control plane (контейнер, не ROS-нода)
├─ supercollider              # scsynth (музыкальный движок), не ROS-нода
└─ perception_bridge          # profile `sensors`: serial с ESP32 через TTL-USB (/dev/sensor_hub); хаб пока не подключён
```

### 5.3. Ключевые топики

| Топик | Тип сообщения | Publisher | Subscriber | Частота | Описание |
|-------|---------------|-----------|------------|---------|----------|
| `/scan` | sensor_msgs/LaserScan | lslidar_driver | rtabmap, nav2 | 10 Hz | 2D лазерные сканы |
| `/camera/color/image_raw` | sensor_msgs/Image | oak_d_node | apriltag_node, rtabmap | 5 Hz | RGB изображение |
| `/camera/depth/image_rect_raw` | sensor_msgs/Image | oak_d_node | rtabmap | 5 Hz | Depth карта |
| `/cmd_vel` | geometry_msgs/Twist | twist_mux | vesc_driver | 10 Hz | Команды скорости |
| `/odom` | nav_msgs/Odometry | vesc_driver | rtabmap, nav2 | 50 Hz | Одометрия |
| `/map` | nav_msgs/OccupancyGrid | rtabmap | nav2, rviz | 1 Hz | 2D карта |
| `/apriltag/detections` | apriltag_msgs/AprilTagDetectionArray | apriltag_node | nav2 | 5 Hz | Детекции маркеров |
| `/sensors/data` | std_msgs/String (JSON) | perception_bridge (Sound Pi) | — (потребитель решается при подключении хаба, ADR-0159 §2.4) | 1 Hz | Сенсоры ESP32; хаб пока не подключён |
| `/avatar/state` | std_msgs/String (`b64:` + base64 от msgpack) | avatar_supervisor | rob_box_quest, rob_box_telegram, admin UI | 1 Hz (latched, transient_local) | FSM режимов аватара: `mode`, `teleop_floor`, `voice_floor`, `last_event`, `since_ms` (см. [ADR-0028 §4.3](../adr/0028-avatar-supervisor.md#43-ros-2-api-супервизора)) |
| `/voice/dialogue/state` | std_msgs/String | dialogue_node | rob_box_quest, avatar_supervisor | event | FSM голосового пайплайна (idle/listening/speaking) |

---

### 5.4. Avatar Supervisor — координатор режимов аватара

> **Статус:** Proposed (дизайн-фаза, реализация отложена на Phase 2 #1576).
> Полное решение — [ADR-0028](../adr/0028-avatar-supervisor.md).

Sound Pi (до ADR-0159 PR-7 — Vision Pi) обслуживает **внешних клиентов** аватара — Quest WebXR-оператор
(см. [ADR-0027](../adr/0027-meta-quest-ar-control.md)) и Telegram-бот
(`rob_box_telegram`). Без общей state-машины эти клиенты публикуют
`cmd_vel_*` и TTS-команды параллельно, что приводит к race conditions
(см. ADR-0028 §1.2).

Нода `/avatar_supervisor` (отдельный ROS 2 node, планируется в
`src/rob_box_supervisor/`) решает это — становится единственным
координатором режимов и владельцем прав (`floors`) между клиентами:

```
┌──────────────────────────────────────────────────────────────────────┐
│            avatar_supervisor  (Sound Pi, Phase 2, ADR-0028)           │
│                                                                      │
│  Telegram ──►  ┌─────────────┐    ┌─────────────┐                    │
│   (клиент)     │ ModeManager │    │ LockManager │  ──► /avatar/state │
│                │ (FSM)       │    │ (floors)    │                    │
│  Quest ─────►  └──────┬──────┘    └──────┬──────┘                    │
│   (клиент)           │                  │                            │
│                      ▼                  ▼                            │
│              twist_mux input     dialogue_node                        │
│              (quest/telegram)    voice_input_mode                    │
└──────────────────────────────────────────────────────────────────────┘
```

**Что делает супервизор (см. ADR-0028 §3):**

| Зона ответственности | Конкретно |
|---|---|
| FSM режимов | `off` / `telegram_active` / `avatar_present` / `teleop_only` / `voice_only` / `mixed` ([§4.1](../adr/0028-avatar-supervisor.md#41-режимы-аватара-fsm)) |
| Lock-менеджер | `teleop_floor` и `voice_floor` — только один клиент держит «право руля» и «право голоса» ([§4.2](../adr/0028-avatar-supervisor.md#42-lock-менеджер-floors)) |
| Голосовые режимы | Единственная точка, которая меняет параметр `voice_input_mode` на `dialogue_node` ([ADR-0027 §3.4](../adr/0027-meta-quest-ar-control.md#34-voice-modes-phase-2)) |
| Переживание рестарта клиента | Если Quest упал, `avatar_present` снимается, Telegram (если был активен) продолжает без ручного переключения (S8) |
| Dead-man | Клиент без heartbeat > 500 мс → `teleop_floor` снимается (S10) |

**Что НЕ делает супервизор** (см. [ADR-0021 R1](../adr/0021-dialogue-node-decomposition-discipline.md)):

- ❌ Не обрабатывает голос (STT/LLM/TTS) — это `dialogue_node`
- ❌ Не публикует `cmd_vel_*` напрямую — это делает `twist_mux` (через inputs `quest` и `telegram`)
- ❌ Не рендерит UI — это клиент

**Phase 1 — только monitor-режим.** Супервизор задеплоен, наблюдает и
публикует `/avatar/state`, но **не** меняет `twist_mux` inputs и
`dialogue_node` параметры. Это позволяет задеплоить ноду до рефакторинга
клиентов и без blast radius. Phase 2 — `mode:=active`, полная маршрутизация.

**ROS-контракт** (полный — [ADR-0028 §4.3](../adr/0028-avatar-supervisor.md#43-ros-2-api-супервизора)):

- Публикует: `/avatar/state` (latched, transient_local, msgpack в `std_msgs/String` — как `b64:` + base64, ADR-0028 §4.7)
- Подписывается на heartbeat-топики клиентов, `/odom`, `/device/snapshot`
- Сервисы: `AcquireFloor` / `ReleaseFloor` / `SetAvatarMode` / `SetVoiceMode`

**Связанные документы:**

- [ADR-0028](../adr/0028-avatar-supervisor.md) — основное решение
- [ADR-0027](../adr/0027-meta-quest-ar-control.md) — Quest / WebXR, voice modes
- [ADR-0021](../adr/0021-dialogue-node-decomposition-discipline.md) — граница владения голосом
- [meta-quest-api.md](meta-quest-api.md) — wire-протокол Quest, расширяется frame-типами `0x30–0x33` для клиентского API супервизора

---

## 6. Docker инфраструктура

### 6.1. Структура проекта

```
docker/
├── base/                        # Базовые образы
│   ├── Dockerfile.ros2-zenoh   # ROS 2 Lyrical + Zenoh
│   └── ros2-dev-base/          # + dev tools
├── main/                        # Main Pi сервисы
│   ├── docker-compose.yaml
│   ├── config/                  # Общие конфиги (монтируются)
│   │   ├── zenoh_router_config.json5
│   │   ├── zenoh_session_config.json5
│   │   ├── lslidar/
│   │   └── monitoring/
│   ├── scripts/                 # Утилиты
│   ├── maps/                    # Persistent RTAB-Map данные
│   ├── zenoh-router/
│   ├── twist-mux/
│   ├── rtabmap/
│   ├── lslidar/
│   ├── perception/
│   ├── nav2/
│   ├── ros2_control/
│   ├── robot-state-publisher/
│   └── teleop/
└── vision/                      # Vision Pi сервисы
    ├── docker-compose.yaml
    ├── config/                  # Общие конфиги
    │   ├── zenoh_router_config.json5
    │   └── oak_d_config.yaml
    ├── scripts/
    ├── zenoh-router/
    ├── oak-d/                       # Includes integrated AprilTag detection
    ├── led-matrix/                  # 381 NeoPixel LEDs
    ├── ceiling-camera/              # USB ceiling camera
    ├── supercollider/               # Audio synthesis server
    ├── voice-assistant/
    └── telegram_bot/                # Telegram operator interface
```

#### Main Pi — сервисы (11)

| Контейнер | Назначение | Зависит от |
|-----------|-----------|------------|
| `zenoh-router` | Zenoh Router (peer mode), мост к облаку | — |
| `twist-mux` | Мультиплексирование cmd_vel с приоритетами | `zenoh-router` |
| `robot-state-publisher` | TF дерево из URDF | `zenoh-router` |
| `rtabmap` | LiDAR-only SLAM + ICP odometry | `zenoh-router`, `lslidar` |
| `ros2-control` | ros2_control manager + VESC CAN драйвер | `zenoh-router` |
| `lslidar` | LS LiDAR N10 driver | `zenoh-router` |
| `perception` | reflection_node, context_aggregator, health_monitor | `zenoh-router` |
| `nav2` | Nav2 navigation stack | `zenoh-router` |
| `teleop` | Joystick teleoperation (SBUS/serial) | `zenoh-router` |
| `cadvisor` *(profile: monitoring)* | Container metrics → Prometheus | — |
| `promtail` *(profile: monitoring)* | Log shipping → Loki | — |

#### Vision Pi — сервисы (10 в этом срезе; актуальный полный список и их зависимости — `docker/vision/README.md`)

| Контейнер | Назначение | Зависит от |
|-----------|-----------|------------|
| `zenoh-router-vision` | Zenoh Router (client mode), подключается к Main Pi | — |
| `oak-d` | OAK-D Lite driver + встроенный AprilTag detector | `zenoh-router-vision` |
| `led-matrix` | LED matrix controller (381 NeoPixel LEDs) | `zenoh-router-vision` |
| `ceiling-camera` | USB потолочная камера 720p, локализация | `zenoh-router-vision` |
| `supercollider` | Audio synthesis server (JACK/ALSA); renardo-сэмплы приходят bind-mount'ом с хоста (Ресурсный пак, ADR-0125/ADR-0126), не из отдельного образа/init-контейнера | — |
| `voice-assistant` | Vosk STT, TTS, LLM dialogue; Vosk/Silero — bind-mount `/opt/rob_box/models` (ADR-0125), не запечены в образ | `zenoh-router-vision`, `supercollider` |
| `ollama` *(profile: ai)* | Local LLM inference | — |
| `cadvisor-vision` *(profile: monitoring)* | Container metrics → Prometheus | — |
| `promtail-vision` *(profile: monitoring)* | Log shipping → Loki | — |

> **Sound Pi (ADR-0159):** голосовой стек (`voice-assistant`, `supercollider`, `voice-action-server`), ТАРС (`supervisor`) и, с волны 2 (PR-7, решение Шифу 20.10), `avatar-arbiter`, `telegram-bot` живут в `docker/sound` (см. `docker/sound/README.md`). Консоль Quest (`rob-box-quest`) жила здесь до 15.12.2026; теперь она — сервис площадки на katana, `docker/site` (ADR-0178 Э3, #5848). Строки `supercollider`/`voice-assistant` в таблице выше — прежнее место до PR-2b, будут переписаны вместе с остальным обзором.

> **Примечание**: AprilTag detection работает **внутри `oak-d` контейнера** (потолочные метки — в `ceiling-camera`). Отдельного `apriltag` сервиса и образа нет: осиротевший каталог образа удалён 20.12.2026 (#6302).

#### Monitoring Machine — отдельная машина

> **Важно**: Grafana, Prometheus и Loki развёртываются на **отдельной машине** (не на Main Pi и не на Vision Pi). Конфигурация: `docker/monitoring/docker-compose.yaml`. Агенты `cAdvisor` и `Promtail` на каждом Pi отправляют данные на неё.

| Сервис | Назначение |
|--------|-----------|
| `prometheus` | Сбор метрик с cAdvisor на обоих Pi |
| `loki` | Агрегация логов от promtail |
| `grafana` | Дашборды: CPU, RAM, container health, logs |

### 6.2. Зависимости контейнеров

```
Main Pi:
  zenoh-router (base)
      ↓
  ├─ twist-mux
  ├─ rtabmap ──── depends: lslidar
  ├─ lslidar
  ├─ perception
  ├─ nav2
  ├─ ros2-control
  ├─ robot-state-publisher
  └─ teleop

Vision Pi:
  zenoh-router-vision (base)
      ↓
  ├─ oak-d (with integrated AprilTag detection)
  ├─ led-matrix
  ├─ ceiling-camera
  ├─ supercollider (samples: bind-mount с хоста, ADR-0125/ADR-0126 — не init-контейнер)
  ├─ voice-assistant ──── depends: supercollider
  ├─ telegram-bot
  └─ ollama [profile: ai]
```

### 6.3. Volume стратегия

**Принцип**: Конфигурационные файлы, скрипты и launch-файлы **монтируются**, а не копируются в образ.

| Тип данных | Размещение | Монтирование | Причина |
|------------|------------|--------------|---------|
| **Config files** | `docker/*/config/` | `./config:/config:ro` | Изменение без пересборки |
| **Shared helper scripts** | `docker/common/scripts/` | `../common/scripts:/ros_scripts:ro` | Общая для всех Pi runtime-логика (`ros_with_namespace.sh`, старт Zenoh-роутера; ADR-0159 В4) |
| **Service startup scripts** | `docker/*/scripts/<service>/` | `./scripts/<service>:/scripts:ro` | Быстрое обновление service-local startup logic |
| **Launch files** | `docker/*/config/<service>/launch/` | доступны через `./config:/config:ro` | Гибкость в настройке без пересборки |
| **Maps** | `docker/main/maps/` | `./maps:/maps` | Persistence данных и RTAB-Map database |
| **URDF** | `src/rob_box_description/` | Монтируется в контейнеры | Единственный источник правды |

**⚠️ НЕ копируем в Dockerfile**:
- ❌ `COPY config/` — используем volume
- ❌ `COPY scripts/` — используем volume
- ❌ `COPY launch/` — используем volume

---

## 7. Потоки данных

### 7.1. Vision Pipeline

```
┌──────────────────────────────────────────────────────────────────┐
│                        Vision Pi                                  │
│                                                                   │
│  OAK-D Lite Camera                                                │
│       │                                                           │
│       ├─► RGB (1280×720 @ 5Hz) ──────────────────┐               │
│       │                                           │               │
│       └─► Depth (640×400 @ 5Hz) ───────────┐     │               │
│                                             │     │               │
│  ┌──────────────────────────────────────┐  │     │               │
│  │       oak_d_node                     │  │     │               │
│  │  - JPEG compression (quality 80)     │  │     │               │
│  │  - PNG depth compression (level 3)   │  │     │               │
│  └──────────────┬───────────────────────┘  │     │               │
│                 │                           │     │               │
│                 ▼ /camera/color/image_raw   │     │               │
│                           (compressed)      │     │               │
│         ┌───────────────────────────────────┘     │               │
│         │                                         │               │
│         ▼                                         ▼               │
│  ┌──────────────┐                     ┌──────────────────┐       │
│  │apriltag_node │                     │ Zenoh Router     │       │
│  │ (in oak-d    │                     │  - Bridge topics │       │
│  │  container)  │                     │  - Compression   │       │
│  └──────┬───────┘                     └────────┬─────────┘       │
│         │                                      │                 │
└─────────┼──────────────────────────────────────┼─────────────────┘
          │                                      │
          └───────────/tf, /apriltag/detections─┘
                          Gigabit Ethernet
                                 │
                      ┌──────────▼──────────┐
                      │      Main Pi        │
                      │   Zenoh Router      │
                      │  - Decompress       │
                      │  - Distribute       │
                      └──────────┬──────────┘
                                 │
                    ┌────────────┴──────────┐
                    │                       │
                    ▼                       ▼
              ┌─────────┐            ┌──────────┐
              │ rtabmap │            │   nav2   │
              │  SLAM   │            │          │
              └─────────┘            └──────────┘
```

### 7.2. Navigation Pipeline

```
┌──────────────────────────────────────────────────────────────────┐
│                          Main Pi                                  │
│                                                                   │
│  ┌───────────────┐      ┌────────────────┐                       │
│  │  LS LiDAR     │      │   VESC Driver  │                       │
│  │   Driver      │      │   (Odometry)   │                       │
│  └───────┬───────┘      └────────┬───────┘                       │
│          │                       │                               │
│          │ /scan (10Hz)          │ /odom (50Hz)                  │
│          │                       │                               │
│          └───────────┬───────────┘                               │
│                      │                                           │
│              ┌───────▼────────┐                                  │
│              │   RTAB-Map     │                                  │
│              │   - Mapping    │                                  │
│              │   - Localize   │                                  │
│              └───────┬────────┘                                  │
│                      │                                           │
│             /map, /rtabmap/localization_pose                     │
│                      │                                           │
│              ┌───────▼────────┐                                  │
│              │     Nav2       │                                  │
│              │   - Planner    │                                  │
│              │   - Controller │                                  │
│              └───────┬────────┘                                  │
│                      │                                           │
│                 /cmd_vel_nav                                     │
│                      │                                           │
│              ┌───────▼────────┐                                  │
│              │   twist_mux    │◄─── /cmd_vel_teleop, /cmd_vel_joy│
│              │   (Priority)   │                                  │
│              └───────┬────────┘                                  │
│                      │                                           │
│                  /cmd_vel                                        │
│                      │                                           │
│              ┌───────▼────────┐                                  │
│              │  VESC Driver   │                                  │
│              │ (Velocity Ctrl)│                                  │
│              └───────┬────────┘                                  │
│                      │                                           │
│                   CAN Bus                                        │
│                      │                                           │
│              ┌───────▼────────┐                                  │
│              │  2× VESC Motor │                                  │
│              │   Controllers  │                                  │
│              └────────────────┘                                  │
└──────────────────────────────────────────────────────────────────┘
```

### 7.3. Sensor Hub Pipeline

```
┌──────────────────────────────────────────────────────────────────┐
│                      ESP32 Sensor Hub                             │
│                                                                   │
│  ┌─────────┐  ┌─────────┐  ┌─────────┐  ┌─────────┐            │
│  │ 8× AHT30│  │  HX711  │  │ 2× FANs │  │   IMU   │ (future)   │
│  │ (Temp/  │  │ (Weight)│  │ (PWM/   │  │ (9-DOF) │            │
│  │  Humid) │  │         │  │  Tacho) │  │         │            │
│  └────┬────┘  └────┬────┘  └────┬────┘  └────┬────┘            │
│       │            │            │            │                  │
│       └────────────┴────────────┴────────────┘                  │
│                             │                                    │
│                    ┌────────▼────────┐                           │
│                    │  ESP32 Firmware │                           │
│                    │  (serial UART)  │                           │
│                    └────────┬────────┘                           │
│                             │                                    │
│                     USB Serial (115200)                          │
└─────────────────────────────┼────────────────────────────────────┘
                              │
                    ┌─────────▼──────────┐
                    │      Sound Pi      │
                    │ perception_bridge  │
                    └─────────┬──────────┘
                              │
              /sensors/data (JSON, 1Hz) ──┬─► Monitoring
                                          └─► Temperature control
```

---

## 8. Принятые решения

### 8.1. Почему Dual Raspberry Pi?

| Проблема | Решение с 1 Pi | Решение с 2 Pi |
|----------|----------------|----------------|
| CPU нагрузка | 95%+ (RTAB-Map + OAK-D) | Main: 40%, Vision: 45% |
| Сетевой трафик | Все через WiFi | 85% через Ethernet, WiFi свободен |
| Отказоустойчивость | Сбой камеры → сбой навигации | Изолированные процессы |
| Масштабируемость | Невозможно добавить узлы | Легко добавить 3й, 4й Pi |

### 8.2. Почему Zenoh вместо DDS?

| Критерий | CycloneDDS | Zenoh |
|----------|------------|-------|
| Overhead | ~20% CPU на discovery | <5% CPU, efficient routing |
| Настройка WAN | Сложная (multicast проблемы) | Простая (TCP/UDP/TLS) |
| Сжатие | Нет встроенного | Встроенная поддержка |
| Масштабируемость | До 10-20 узлов | Сотни узлов |
| Interoperability | ROS 2 only | ROS 2 + non-ROS системы |

### 8.3. Почему Docker микросервисы?

| Преимущество | Объяснение |
|--------------|------------|
| **Изолированность** | Сбой одного контейнера не роняет систему |
| **Обновляемость** | Обновление одного сервиса без пересборки всего |
| **Версионирование** | Каждый сервис имеет свою версию образа |
| **Воспроизводимость** | Одинаковое окружение на любом Pi |
| **CI/CD** | Автоматическая сборка и деплой через GitHub Actions |

### 8.4. Почему Volume-монтирование конфигов?

**Проблема**: Изменение config.yaml требует пересборки образа (5-10 минут).

**Решение**: Монтировать конфиги как volumes.

| Операция | С COPY в Dockerfile | С Volume монтированием |
|----------|---------------------|------------------------|
| Изменить параметр | Rebuild образа (5-10 мин) | Restart контейнера (5 сек) |
| Откатить изменение | Rebuild старой версии | Откатить файл на хосте |
| Дебаг на Pi | Нужен доступ внутрь контейнера | Правим файл на хосте |

---

## 9. Оптимизации и производительность

### 9.1. Оптимизация OAK-D Lite камеры

**Проблема**: Высокая нагрузка на Raspberry Pi при обработке изображений (85-95% CPU).

**Решение**:

| Параметр | До оптимизации | После оптимизации | Экономия |
|----------|----------------|-------------------|----------|
| **RGB разрешение** | 1920×1080 (1080p) | 1280×720 (720p) | -43% пикселей |
| **FPS** | 10 Hz | 5 Hz | -50% кадров |
| **Stereo разрешение** | 1280×720 | 640×400 | -56% пикселей |
| **CPU нагрузка** | 85-95% | 30-45% | ⬇️ ~50% |
| **Network bandwidth** | 80-100 Mbps | 8-15 Mbps | ⬇️ ~85% |
| **RAM (Vision Pi)** | ~1.2 GB | ~600 MB | ⬇️ ~50% |

**Конфигурация** (`config/oak-d/oak_d_config.yaml`):
```yaml
i_rgb_resolution: "720p"       # Снижено с 1080p
i_fps: 5.0                     # Снижено с 10.0
i_stereo_width: 640            # Снижено с 1280
i_stereo_height: 400           # Снижено с 720

# Сжатие изображений
rgb:
  image_transport: compressed        # JPEG сжатие
stereo:
  image_transport: compressedDepth   # PNG сжатие

# Отключение ненужных потоков
i_enable_imu: false
i_enable_preview: false
left.i_enabled: false          # Depth достаточно
right.i_enabled: false
i_output_disparity: false
```

### 9.2. Оптимизация RTAB-Map

**Проблема**: Высокое потребление CPU и памяти при SLAM картографии.

**Решение**:

| Параметр | Значение | Комментарий |
|----------|----------|-------------|
| `Mem/ImagePreDecimation` | 2 | Уменьшение разрешения изображений ×2 |
| `Kp/MaxFeatures` | 400 | Снижено с 1000 |
| `Vis/MaxFeatures` | 200 | Снижено с 400 |
| `Vis/FeatureType` | 6 (GFTT) | Быстрее чем SIFT/SURF |
| `Vis/CorType` | 1 (BRIEF) | Легковесный дескриптор |
| `Mem/STMSize` | 10 | Ограничение Short-Term Memory |
| `Grid/RangeMax` | 5.0 м | Ограничение дальности сетки |
| `Rtabmap/DetectionRate` | 0.5 Hz | Loop closure раз в 2 сек |

**Результат**: ~50% снижение CPU нагрузки, стабильные 5 FPS.

### 9.3. Zenoh для энергосбережения

**Преимущества Zenoh над DDS**:

| Критерий | CycloneDDS | Zenoh |
|----------|------------|-------|
| **CPU overhead** | ~20% на discovery | <5% |
| **Bandwidth** | Без сжатия | Встроенное сжатие |
| **WAN support** | Сложная настройка | Простая (TCP/TLS) |
| **Масштабируемость** | 10-20 узлов | Сотни узлов |
| **Cloud integration** | Нет | Да (облачный роутер) |

**Конфигурация**:
```json5
// Main Pi (peer mode)
{
  mode: "peer",
  listen: { endpoints: ["tcp/0.0.0.0:7447"] },
  scouting: { multicast: { enabled: false } }
}

// Vision Pi (client mode)
{
  mode: "client",
  connect: { endpoints: ["tcp/10.1.1.10:7447"] }
}
```

### 9.4. ros2_control архитектура

**Разделение обязанностей**:

```
┌──────────────────────────────────────────────────────────────┐
│  URDF (rob_box_main.xacro)                                   │
│  • Geometry (links, joints)                                  │
│  • <ros2_control> блок                                       │
└──────────────────────────────────────────────────────────────┘
               │
               ├─────────────────────┐
               ▼                     ▼
┌──────────────────────────┐  ┌───────────────────────────┐
│  robot_state_publisher   │  │  controller_manager       │
│  ────────────────────────│  │  ─────────────────────────│
│  ✅ Читает: Links/Joints │  │  ✅ Читает: ros2_control  │
│  ✅ Подписка: /joint_states│ │  ✅ Создает: Hardware IF │
│  ✅ Публикует: TF        │  │  ✅ Управляет: Контроллеры│
│  ❌ НЕ управляет моторами│  │                           │
└──────────────────────────┘  └───────────────────────────┘
               │                          │
               └──► TF Tree ◄─────────────┘
```

**Поток данных**:
```
VESC (CAN) → VescSystemHardwareInterface 
           → joint_state_broadcaster 
           → /joint_states 
           → robot_state_publisher 
           → TF (base_link → wheels)
```

### 9.5. Мониторинг производительности

**CPU нагрузка**:
```bash
htop
# Main Pi: следить за rtabmap, controller_manager
# Vision Pi: следить за depthai_ros_driver
```

**Network bandwidth**:
```bash
iftop -i eth0  # Gigabit Ethernet
```

**ROS 2 топики**:
```bash
# Частота публикации
ros2 topic hz /oak/rgb/image_raw/compressed

# Размер сообщений
ros2 topic bw /oak/rgb/image_raw/compressed

# Статистика RTAB-Map
ros2 topic echo /rtabmap/info
```

**Docker статистика**:
```bash
docker stats  # CPU, RAM для каждого контейнера
```

---

## 📚 Связанные документы

- [Аппаратная документация](HARDWARE.md)
- [Программная документация](SOFTWARE.md)
- [Развёртывание](../deployment/README.md)
- [Стандарты Docker](../development/DOCKER_STANDARDS.md)
- [CI/CD Pipeline](../CI_CD_PIPELINE.md)

---

<div align="center">
  <sub>Версия: 1.0.0 | Дата: 2025-10-12 | Автор: КУКОРЕКЕН</sub>
</div>
