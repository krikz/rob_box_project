# rob_box_perception

**Internal Dialogue Agent** - Система внутреннего диалога робота.

## Описание

Робот поддерживает непрерывный внутренний диалог на основе:
- 👁️ Камеры (1 fps или по событиям)
- 📡 Сенсоров (батарея, температура, IMU)
- 🗺️ Текущего состояния задачи (навигация, локализация)
- 🎤 Недавней речи + направление (азимут)

AI Agent (DeepSeek) будет:
- Анализировать визуальный контекст
- Интерпретировать контекст (включая динамику)
- Генерировать внутренние мысли (рефлексия, гипотезы, планы)
- Решать: говорить или молчать

## Архитектура

```
┌─────────────────────────────────────────────────────────────────┐
│                        Vision Pi                                 │
├─────────────────────────────────────────────────────────────────┤
│                                                                   │
│  ┌──────────────┐         ┌──────────────────────────────────┐  │
│  │ OAK-D Camera │────────▶│ vision_hailo_node (ADR-0089)     │  │
│  │ /oak/rgb/... │         │ AI HAT+ 26 TOPS inference        │  │
│  └──────────────┘         │ /vision/hailo/events (VisionEvent)│  │
│                            └─────────────┬────────────────────┘  │
│                                          │                        │
│  ┌──────────────┐                        │                        │
│  │ AprilTag     │────────────────────────┤                        │
│  │ /apriltag/.. │                        │                        │
│  └──────────────┘                        │                        │
│                                          ▼                        │
│                             /perception/vision_context            │
│                             /perception/context_update            │
│                             .vision_events_json                   │
│                                          │                        │
└──────────────────────────────────────────┼────────────────────────┘
                                           │
┌──────────────────────────────────────────┼────────────────────────┐
│                        Main Pi           │                        │
├──────────────────────────────────────────┼────────────────────────┤
│                                          │                        │
│  ┌──────────────┐                        │                        │
│  │ RTAB-Map     │──────┐                 │                        │
│  │ /map, /pose  │      │                 │                        │
│  └──────────────┘      │                 │                        │
│                        │                 │                        │
│  ┌──────────────┐      │                 │                        │
│  │ VESC Nexus   │──────┤                 │                        │
│  │ /odom        │      │                 │                        │
│  └──────────────┘      │                 │                        │
│                        │                 │                        │
│  ┌──────────────┐      │                 │                        │
│  │ ESP32 Hub    │──────┤                 │                        │
│  │ /device/...  │      │                 │                        │
│  └──────────────┘      │                 │                        │
│                        ▼                 ▼                        │
│                 ┌────────────────────────────────┐                │
│                 │   reflection_node              │                │
│                 │   ┌────────────────────────┐   │                │
│                 │   │ 1. Собрать контекст    │   │                │
│                 │   │ 2. Проверить диалог    │   │                │
│                 │   │ 3. Размышление         │   │                │
│                 │   │ 4. Решение говорить    │   │                │
│                 │   └────────────────────────┘   │                │
│                 └────────────┬───────────────────┘                │
│                              │                                    │
│                              ├──▶ /reflection/internal_thought    │
│                              │                                    │
│                              └──▶ /voice/tts/request              │
│                                                                   │
└───────────────────────────────────────────────────────────────────┘
```

---

## Ноды

### vision_hailo_node (ADR-0089 Phase 1)
**Статус:** ✅ Реализован (stub-режим, готов к Phase 1.5 на железе)

Реальная AI HAT+ 26 TOPS inference-нода. В stub-режиме (`hailo_enabled=false`) публикует
детерминированные `VisionEvent` для тестирования downstream-pipeline. В real-режиме
(`hailo_enabled=true` + HEF file) загружает pre-compiled модели через `hailort`.

**Подписывается:**
- `/oak/rgb/image_raw/compressed` (sensor_msgs/CompressedImage)

**Публикует:**
- `/vision/hailo/events` (rob_box_perception_msgs/VisionEvent) — structured events

**Зависимости downstream:**
- `context_aggregator_node` подписан на `/vision/hailo/events` и заполняет
  `PerceptionEvent.vision_events_json` (ADR-0089 touchpoint #4).
- `mcp_server.py` (harness MCP-bridge) читает `vision_events_json` → LLM-контекст.

**Phase-план (см. ADR-0089 §2.1):**
- Phase 1 (PoC): YOLOv8n person detection + safety stop.
- Phase 2: RetinaFace + ArcFace embeddings + `/data/faces.db` journal.
- Phase 3: scene-graph для TARS-cockpit.

**Launch (ADR-0110, issue #2658):**

```bash
# SSoT launch-файл (ADR-0110, заменил захардкоженный ros2 run).
# vision_face.launch.py и vision_hailo.launch.py — шимы над общей
# factory rob_box_perception.launch_factory.make_hailo_node_launch;
# вся launch-конструкция (DeclareLaunchArgument + OpaqueFunction + Node)
# живёт ровно в одном месте.
ros2 launch rob_box_perception vision_hailo.launch.py \
    hailo_enabled:=false \
    hef_path:= \
    stub_period_sec:=2.0 \
    confidence_threshold:=0.5

# Или на Vision Pi через docker-сервис:
HAILO_ENABLED=false docker compose -f docker/vision/docker-compose.yaml up vision-hailo
```

Capability-honest (ADR-0018): `hailo_enabled=true` без `/dev/hailo0` / HEF /
numpy / cv2 / hailo_platform → WARN-лог, нода деградирует в stub-режим.
Pre-flight check через OpaqueFunction запускается ДО ноды и логирует причину.

Подробности: [`docs/adr/0089-ai-hat-plus-deployment.md`](../../docs/adr/0089-ai-hat-plus-deployment.md),
[`docs/adr/0110-vision-hailo-launch-file-decoupling.md`](../../docs/adr/0110-vision-hailo-launch-file-decoupling.md).

### reflection_node
**Статус:** ✅ Работает (с DeepSeek API)

Ядро внутреннего диалога робота.

**Подписывается:**
- `/perception/vision_context` (std_msgs/String) - семантический контекст
- `/rosout` (rcl_interfaces/Log) - **ВСЕ логи системы** для мониторинга
- `/voice/stt/utterance`, `/voice/dialogue/response` - диалог с пользователем
- `/rtabmap/localization_pose`, `/odom` - навигация
- `/device/snapshot` - сенсоры ESP32

**Публикует:**
- `/reflection/internal_thought` (String) - внутренние мысли
- `/voice/tts/request` (String) - команда на речь

**Мониторинг здоровья системы:**
- Собирает ERROR/WARN со всех нод через `/rosout`
- Проверяет активность важных топиков
- Сообщает пользователю о критичных проблемах
- Health status: `healthy` | `degraded` | `critical`

**System Prompt:**
- Загружается из файла: `prompts/reflection_prompt.txt`
- Можно кастомизировать через параметр `system_prompt_file`
- Fallback на встроенный промпт если файл не найден

**Параметры:**
- `reflection_rate` (1.0 Hz) - частота размышлений
- `dialogue_timeout` (10.0s) - пауза во время диалога
- `memory_window` (60s) - окно краткосрочной памяти
- `enable_speech` (true) - включить речь
- `system_prompt_file` ('reflection_prompt.txt') - файл с промптом

### health_monitor
**Статус:** ✅ Утилита для диагностики

Простой монитор для проверки здоровья системы.

**Использование:**
```bash
ros2 run rob_box_perception health_monitor
```

**Показывает:**
- Количество ошибок и предупреждений
- Последние ERROR/WARN от всех нод
- Статус системы (HEALTHY/DEGRADED/CRITICAL)
- Статус проверяется каждые 5 секунд; отчёт печатается при смене статуса, новой ошибке или предупреждении
  и раз в `report_heartbeat_sec` (по умолчанию 600 с)
- `/apriltag/detections` (apriltag_msgs/AprilTagDetectionArray) - AprilTag маркеры
- `/voice/stt/utterance` (rob_box_dialog_msgs/Utterance) - что сказал пользователь
- `/voice/speech/request` (rob_box_dialog_msgs/SpeechRequest, агент `personality`) - что говорит робот (dialog v2)
- `/rtabmap/localization_pose` (geometry_msgs/PoseWithCovarianceStamped) - позиция на карте
- `/odom` (nav_msgs/Odometry) - одометрия
- `/device/snapshot` (robot_sensor_hub_msg/DeviceSnapshot) - сенсоры ESP32
- `/sensors/motor_state/*` (vesc_msgs/VescStateStamped) - состояние моторов

**Публикует:**
- `/reflection/internal_thought` (std_msgs/String) - внутренние мысли (для логов)
- `/voice/tts/request` (std_msgs/String) - когда решает сказать что-то вслух

### perception_bridge
**Статус:** собран и проверен без железа; на настоящей плате ещё не запускался (#5611)

Мост платы датчиков (`krikz/robot_sensor_hub`, модуль YD-RP2040) в ROS 2. Плата шлёт по USB поток
двоичных кадров (протокол версии 1); разбор — в `rob_box_perception/sensor_hub`, это копия пакета
`host/rsh` из репозитория прошивки. На роботе мост живёт на Sound Pi: сервис `sensor-bridge`,
профиль `sensors`, устройство `/dev/sensor_hub` (ADR-0159 §2.4). Деплой поднимает его всегда; плату
мост ждёт сам.

**Публикует:**
- `/sensors/data` (std_msgs/String, JSON) — снимок показаний платы на каждое её сообщение Status, раз в секунду:
  `seq`, `ts`, `fw`, `protocol`, `uptime_s`, `simulated`, `hub_present`, `estop` (аварийный грибок нажат; `null` —
  платы питания не видно), `errors`, `chip_temp_c`,
  `temps_c[8]`, `humidity_pct[8]`, `fans[2]` (`rpm`, `duty_pct`, `auto`, `stalled`, `failsafe`),
  `battery_v`, `battery_pct`, `dock_v`, `docked`, `charging`, `current_a`, `v12`, `power_valid`,
  `water[2]` (мокрый ли датчик), `gas_raw` (отсчёт SGP40, газ его снижает), `load_g`, `load_present`,
  `tof_nearest_mm[8]`. Чего плата не прислала или чего на ней нет — `null`.
- `/perception/health` (std_msgs/String, JSON) — здоровье моста: `status` (`HEALTHY` | `DEGRADED` | `UNKNOWN`),
  `port_open` (открыт ли порт платы), счётчики кадров и потерь, возраст данных, версия прошивки, ошибки платы,
  `tof_silent` (какие дальномеры молчат; `null` — выключены).
- `/hub/notice` (std_msgs/String) — беда внутри корпуса, словами для хозяина; в чат её шлёт бот.
- `/tof/points` и `/tof/clear` (sensor_msgs/PointCloud2) — препятствия у пола для карт Nav2 и сторожа близости и
  чистые лучи для карт, по облаку на кадр датчика, кадр координат `tof_<имя>`. Только при включённых дальномерах.

**Дальномеры у пола.** Включает переменная `TOF_SENSORS` (`0` | `2` | `4` | `8` — сколько их стоит; по умолчанию
`0`, и это видно в журнале узла). Мост просит плату опрашивать первые порты сеткой 8×8 пять раз в секунду и
переводит кадры в облака; пол из них вычтен (`rob_box_nav_common.tof_zones`). Датчик не прислал кадра двадцать
секунд — здоровье `DEGRADED`, имя в `tof_silent` и в журнале: Nav2 молчащий датчик не остановит, робот поедет
так, будто в той стороне дальномера нет. Плата без дальномеров отвечает отказом, мост пишет об этом один раз и
больше не просит до её перезапуска. Имитация платы в облака не идёт. Какие датчики, где стоят и как включать —
[низкие препятствия](../../docs/research/2026-12-22-low-obstacles-tof.md).

**Беда внутри** (`hazard_watch.py`). Раз в секунду мост смотрит на показания и предупреждает людей вслух и в чат:

| Что видно | Что говорит |
|---|---|
| мокрый датчик воды | сразу, потом раз в две минуты, пока мокро |
| отсчёт газа упал на 2600: паров стало раз в восемь больше | «чем-то пахнет, проверьте» |
| батарея 50 °C | «горячая, снимите с зарядки» |
| газ упал на 5200; или запах, а батарея теплеет; или 70 °C; или +5 °C за минуту на тёплой | «отойдите и звоните 112», каждые 20 секунд |
| плата датчиков говорит, что кулер стоит | один раз в десять минут |

Пороги по газу прикинуты по паспорту SGP40, живого датчика ещё не было. Сам робот от этого не останавливается и
питания не снимает: так решает владелец. Воду и газ плата показывает с прошивки 3.5; имитация платы никого не пугает.

**Снять питание.** Переменная `POWER_CUT_PORT` включает приём просьбы на `127.0.0.1`: `POST /power_cut
{"after_s": 76}`, ноль — отменить. Мост передаёт её плате датчиков (прошивка с 3.4), та — плате питания, и ответ
возвращается сразу: `{"cut": true}` или `false` с причиной. Просит агент здоровья, когда робота выключают:
[порядок](../../docs/runbooks/power-off.md).

**Имитация.** Модуль без платы хаба умеет выдумывать показания, чтобы отлаживать стек. Тогда в снимке
`"simulated": true`, а в журнале узла — предупреждение. Параметр `simulation` (`keep` | `on` | `off`)
просит плату включить или выключить имитацию; начальное значение берётся из `SENSOR_HUB_SIMULATE`,
менять можно на ходу: `ros2 param set /perception_bridge simulation on`.

**Переменные:** `SENSOR_UART_PORT` (по умолчанию `/dev/ttyAMA0`), `SENSOR_UART_BAUD` (115200),
`SENSOR_HUB_SIMULATE` (`1` | `0` | пусто — не трогать), `TOF_SENSORS` (`0` | `2` | `4` | `8`), `POWER_CUT_PORT`
(пусто — просьбу снять питание не принимать). Порт назван
переменной, а платы нет — мост ждёт её: раз в секунду пробует открыть порт, здоровье `UNKNOWN`,
`port_open: false`. Порт не назван и порта по умолчанию нет — узел работает заглушкой: ничего не читает.

**Сбои.** Чужая версия протокола — данные не публикуются, здоровье `DEGRADED`. Порт пропал (модуль
выдернули или переткнули) — после двух секунд сбоев мост закрывает порт, здоровье `DEGRADED`, и ждёт плату;
когда имя порта появилось снова, обмен начинается заново, узел при этом не перезапускается.

**Ошибки платы.** Имена — в `errors` снимка, в `device_errors` здоровья и в журнале узла; любая, кроме потерь
на линии, памяти о сторожевом таймере и неснятого питания (`power_off`), делает здоровье `DEGRADED`. `adc_reference` (прошивка 3.1) — у АЦП
модуля нет опорного напряжения: на YD-RP2040 не запаяна перемычка VREF, напряжения и температура кристалла в
снимке тогда `null`. Бит, которого эта копия разбора не знает, называется `bitN` — прошивка новее моста.

## Запуск

```bash
# 1. Собрать пакет
cd ~/rob_box_project
colcon build --packages-select rob_box_perception --symlink-install

# 2. Source workspace
source install/setup.bash

# 3. Экспортировать API ключ (если есть)
export DEEPSEEK_API_KEY="your_key_here"

# 4. Запустить Internal Dialogue Agent
ros2 launch rob_box_perception internal_dialogue.launch.py
```

## Параметры

### vision_stub_node
- `publish_rate` (float, default: 1.0) - Частота публикации контекста (Hz)

### reflection_node
- `reflection_rate` (float, default: 1.0) - Частота размышлений (Hz)
- `dialogue_timeout` (float, default: 10.0) - Тайм-аут диалога (секунды)
- `memory_window` (int, default: 60) - Окно короткой памяти (секунды)
- `enable_speech` (bool, default: true) - Включить речь робота

## Топики

### Входящие (подписки)
| Топик | Тип | Источник | Описание |
|-------|-----|----------|----------|
| `/perception/vision_context` | String | vision_stub_node | Семантический контекст с камер |
| `/apriltag/detections` | AprilTagDetectionArray | apriltag_node | AprilTag маркеры |
| `/voice/stt/utterance` | Utterance | stt_node | Распознанная речь |
| `/voice/speech/request` | SpeechRequest | dialog_node (v2) | Ответы робота (агент `personality`) |
| `/rtabmap/localization_pose` | PoseWithCovarianceStamped | rtabmap | Позиция на карте |
| `/odom` | Odometry | ros2_control | Одометрия |
| `/rosout` | Log | ROS2 Core | **Логи всех нод (ERROR/WARN)** |

### Исходящие (публикации)
| Топик | Тип | Описание |
|-------|-----|----------|
| `/perception/vision_context` | String | Семантический контекст (от vision_stub) |
| `/reflection/internal_thought` | String | Внутренние мысли робота |
| `/voice/tts/request` | String | Команда на синтез речи |

## Мониторинг системы

### Health Check
**reflection_node** автоматически мониторит здоровье системы:

**Что проверяется:**
- ❌ **Ошибки**: Все ERROR/FATAL от нод через `/rosout`
- ⚠️ **Предупреждения**: WARN сообщения
- 📡 **Топики**: Активность важных топиков (камера, одометрия)
- 🕐 **Частота**: 5+ ошибок за минуту = degraded

**Статусы:**
- ✅ `healthy` - всё ОК
- ⚠️ `degraded` - есть проблемы (много ошибок, отсутствие данных)
- 🚨 `critical` - критичные ошибки (FATAL, crash, fail)

**Интеграция с диалогом:**
- Информация о здоровье попадает в контекст для DeepSeek
- При critical - робот **обязательно** сообщит пользователю
- При degraded - может предложить помощь

**Примеры:**
```
🚨 CRITICAL: "У меня проблемы с камерой, не могу видеть окружение"
⚠️  DEGRADED: "Много ошибок в навигации, возможно карта устарела"
```

### Утилита health_monitor

Для ручной диагностики используй:
```bash
ros2 run rob_box_perception health_monitor
```

**Показывает при изменениях и раз в 10 минут (`report_heartbeat_sec`); статус и звуки — каждые 5 секунд; ошибки и предупреждения помнит 10 минут (`memory_sec`):**
```
======================================================================
🏥 HEALTH REPORT
======================================================================
Status: ✅ HEALTHY
Total Errors: 0 (последние 0 за минуту)
Total Warnings: 2

--- Recent Warnings ---
  [WARN] oak_d_node (15s ago): Frame dropped due to high CPU usage
  [WARN] rtabmap (30s ago): No loop closure candidates found
======================================================================
```

## TODO

- [ ] **vision_stub_node**: Заменить на реальную обработку
  - [ ] Интеграция AI HAT 26 TOPS
  - [ ] YOLO v8/v11 детекция
  - [ ] Поддержка нескольких камер
  - [ ] Bounding boxes объектов
  
- [ ] **reflection_node**: DeepSeek API интеграция
  - [ ] Реальный вызов DeepSeek Vision API
  - [ ] Промпт инжиниринг для размышлений
  - [ ] Правила когда говорить/молчать
  
- [ ] **Память**:
  - [ ] Долговременная память (важные события)
  - [ ] Распознавание известных людей
  - [ ] База знаний о окружении

- [ ] **Интеграция**:
  - [ ] Пауза размышлений во время навигации
  - [ ] Контекст текущей задачи
  - [ ] LED анимации для "размышления"

## Тестирование

```bash
# Проверить топики
ros2 topic list | grep -E "perception|reflection"

# Посмотреть vision context
ros2 topic echo /perception/vision_context

# Посмотреть внутренние мысли
ros2 topic echo /reflection/internal_thought

# Проверить частоту
ros2 topic hz /perception/vision_context
ros2 topic hz /reflection/internal_thought
```

## Лицензия

MIT
