# Архитектура РОББОКСа

Вид сверху: из каких машин состоит система, какие службы на них работают и как данные проходят от датчика до колёс, голоса и лица.

Здесь только то, без чего не понять целое. Подробность живёт в одном месте — в документе раздела, README пакета или ADR, — и отсюда на неё стоит ссылка ([ADR-0163](../adr/0163-docs-structure-and-spec-driven-deprecation.md)).

> Таблицы служб (раздел 4) и источников скорости (раздел 5.1) сверяет с compose-файлами и настройками `twist_mux` тест `tests/unit/docs/test_architecture_tables.py`. Добавили, убрали или переименовали службу — поправьте таблицу в том же PR.

## Содержание

1. [Обзор](#1-обзор)
2. [Платы и железо](#2-платы-и-железо)
3. [Сеть](#3-сеть)
4. [Службы](#4-службы)
5. [ROS 2](#5-ros-2)
6. [Docker](#6-docker)
7. [Потоки данных](#7-потоки-данных)
8. [Почему так](#8-почему-так)

---

## 1. Обзор

РОББОКС — автономный четырёхколёсный ровер: ездит по карте, слушает, узнаёт людей, говорит, играет музыку и показывает лицо на светодиодах. На борту три Raspberry Pi 5; вне робота — консоль оператора и мониторинг.

| Машина | Дело |
|---|---|
| **Main Pi** (16 ГБ) | Движение: лидар, карта и локализация, навигация, колёса, пульт, остановка перед препятствием |
| **Vision Pi** (8 ГБ) | Зрение и лицо: камеры, метки, предметы, люди, светодиодные панели |
| **Sound Pi** (8 ГБ) | Голос и оператор: микрофоны, речь, диалог, музыка, Telegram, права на руль и голос; сюда же подключается плата датчиков |
| **Площадка** (сервер katana) | Консоль шлема Quest: страница и сервер, через который оператор видит робота и управляет им |
| **Мониторинг** (отдельная машина) | Метрики, логи, трассировки |

Общие правила:

- **Одна функция — один контейнер.** Все контейнеры робота работают в сети хоста (`network_mode: host`).
- **Узлы — ROS 2 Lyrical поверх Zenoh** (`rmw_zenoh_cpp`). Узлы одной платы видят друг друга напрямую, платы связывают между собой роутеры Zenoh.
- **Всё, чем робот едет и тормозит, — на Main Pi.** Пропали другая плата, площадка или Wi-Fi — робот по-прежнему видит препятствия и останавливается.
- **Настройки и скрипты запуска монтируются в контейнер**, а не вшиваются в образ: смена параметра не требует сборки.
- **Код решает, модель говорит.** Языковая модель отдаёт команду, исполняет её и сообщает об исходе код ([ADR-0148](../adr/0148-code-decides-llm-speaks.md)).

## 2. Платы и железо

```mermaid
graph LR
    subgraph ROBOT["Робот"]
        subgraph MAIN["Main Pi"]
            MAIN_S["лидар, карта, Nav2,<br/>twist_mux, ros2_control"]
        end
        subgraph VISION["Vision Pi"]
            VISION_S["камеры, метки, предметы,<br/>люди, лицо робота"]
        end
        subgraph SOUND["Sound Pi"]
            SOUND_S["голос, диалог, музыка,<br/>Telegram, арбитр, ТАРС"]
        end
    end

    LIDAR["Лидар LSLIDAR N10"] -->|USB| MAIN_S
    RC["Приёмник пульта, SBUS"] -->|USB| MAIN_S
    MAIN_S -->|CAN| VESC["4 × VESC 6, моторы колёс"]

    OAK["OAK-D Lite"] -->|USB 2.0| VISION_S
    CEIL["Потолочная камера"] -->|USB| VISION_S
    HAILO["AI HAT+, Hailo-8"] -->|PCIe| VISION_S
    VISION_S -->|SPI| LED["Лицо: 381 светодиод"]

    MIC["ReSpeaker: микрофоны, звук"] -->|USB| SOUND_S
    HUB["Плата датчиков, RP2040"] -->|USB| SOUND_S

    MAIN_S <-->|Ethernet| VISION_S
    MAIN_S <-->|Ethernet| SOUND_S
    VISION_S <-->|Ethernet| SOUND_S
    MAIN_S <-->|Wi-Fi| SITE["Площадка: консоль Quest"]
```

Схемы подключения, питание и размеры — в [HARDWARE.md](HARDWARE.md). Геометрия, по которой считаются TF и скорости колёс, — в описании робота, [`rob_box_description`](../../src/rob_box_description/README.md).

## 3. Сеть

- **Между платами — провод.** По нему идёт весь обмен ROS 2. Wi-Fi на самой плате — запасной путь; наружу робот выходит через свой роутер.
- **Три роутера Zenoh, по одному на плату.** Vision Pi соединяется с Main Pi, Sound Pi — с Main Pi и напрямую с Vision Pi. Шаблон настройки у всех один, различаются только адреса соединений в compose.
- **У каждого робота своё пространство имён** — `robots/<ROBOT_ID>`. Два робота на одном роутере не видят топики друг друга.
- **Соединение с площадкой открывает сам робот.** Он стоит за своим роутером, снаружи видны только ssh плат и порты метрик. Наружу выходит не весь ROS, а белый список: его держит шлюз `zenoh-site-gateway` (раздел 4.1).

Адреса, порты и схема роутеров — [NETWORK_TOPOLOGY.md](NETWORK_TOPOLOGY.md). Пространства имён, облако и защита — [ZENOH_CLOUD_NAMESPACES.md](ZENOH_CLOUD_NAMESPACES.md). Образ роутера и почему он свой — [`docker/common/zenoh-router`](../../docker/common/zenoh-router/README.md).

## 4. Службы

«Служба» — имя в compose-файле, «контейнер» — имя в `docker ps`. Профиль «—» — служба поднимается всегда; если профиль указан — только когда он назван при запуске. Профили `monitoring` и `sensors` называет сама выкатка, `ai` — только руками.

### 4.1. Main Pi

[`docker/main/docker-compose.yaml`](../../docker/main/docker-compose.yaml):

<!-- services: docker/main/docker-compose.yaml -->

| Служба | Контейнер | Профиль | Что делает |
|---|---|---|---|
| `zenoh-router` | `zenoh-router` | — | Роутер Zenoh платы; к нему подключаются роутеры двух других плат |
| `twist-mux` | `twist-mux` | — | Выбирает, чью скорость отдать колёсам (раздел 5.1) |
| `robot-state-publisher` | `robot-state-publisher` | — | Описание робота и TF корпуса из URDF |
| `rtabmap` | `rtabmap` | — | Лидарная одометрия, карта и локализация (RTAB-Map) |
| `imu-filter` | `imu-filter` | — | Ориентация по IMU камеры; спит, пока не задан `RTABMAP_IMU_TOPIC` |
| `ros2-control` | `ros2-control` | — | Колёса: контроллеры и драйвер VESC по CAN, колёсная одометрия, напряжение батареи |
| `lslidar` | `lslidar` | — | Драйвер лидара, публикует `/scan` |
| `perception` | `perception` | — | Сводка обстановки для диалога, заряд батареи, потолочные метки, здоровье узлов |
| `nav2` | `nav2` | — | Путь к точке и проезд по нему (Nav2) |
| `teleop` | `teleop` | — | Пульт: приёмник SBUS → скорость и замок пульта |
| `proximity-guard` | `proximity-guard` | — | Останавливает перед препятствием; мигалка, писк и «Осторожно!» на подъезде |
| `followpath-watchdog` | `followpath-watchdog` | — | Снимает осиротевший проезд и цели при потере локализации; доворот на месте у цели |
| `health-agent` | `health-agent` | — | Отдаёт состояние контейнеров платы по HTTP, гасит плату по просьбе; без ROS |
| `cadvisor` | `cadvisor` | `monitoring` | Метрики контейнеров для Prometheus |
| `promtail` | `promtail` | `monitoring` | Логи контейнеров в Loki |

<!-- /services -->

Шлюз к площадке — отдельный файл, [`docker/main/compose.site-gateway.yaml`](../../docker/main/compose.site-gateway.yaml). Первый раз его поднимают руками; выкатка только пересоздаёт уже работающий.

<!-- services: docker/main/compose.site-gateway.yaml -->

| Служба | Контейнер | Профиль | Что делает |
|---|---|---|---|
| `zenoh-site-gateway` | `zenoh-site-gateway` | — | Два исходящих соединения, к роутеру Main Pi и к площадке; пропускает только белый список топиков и сервисов |

<!-- /services -->

### 4.2. Vision Pi

[`docker/vision/docker-compose.yaml`](../../docker/vision/docker-compose.yaml), подробно — [`docker/vision/README.md`](../../docker/vision/README.md):

<!-- services: docker/vision/docker-compose.yaml -->

| Служба | Контейнер | Профиль | Что делает |
|---|---|---|---|
| `zenoh-router` | `zenoh-router-vision` | — | Роутер Zenoh платы |
| `oak-d` | `oak-d` | — | Камера OAK-D Lite: цвет, глубина, IMU; там же поиск меток AprilTag |
| `ceiling-camera` | `ceiling-camera` | — | Камера, которая смотрит в потолок, и поиск меток на нём |
| `vision-hailo` | `vision-hailo` | — | Предметы и люди в кадре, модель на ускорителе Hailo-8 |
| `vision-face` | `vision-face` | — | Лица: найти, узнать, запомнить |
| `led-matrix` | `led-matrix` | — | Лицо робота на светодиодных панелях |
| `health-agent` | `health-agent-vision` | — | Отдаёт состояние контейнеров платы по HTTP, гасит плату по просьбе; без ROS |
| `ollama` | `ollama` | `ai` | Локальная языковая модель |
| `cadvisor` | `cadvisor-vision` | `monitoring` | Метрики контейнеров для Prometheus |
| `promtail` | `promtail-vision` | `monitoring` | Логи контейнеров в Loki |

<!-- /services -->

### 4.3. Sound Pi

[`docker/sound/docker-compose.yaml`](../../docker/sound/docker-compose.yaml), подробно — [`docker/sound/README.md`](../../docker/sound/README.md):

<!-- services: docker/sound/docker-compose.yaml -->

| Служба | Контейнер | Профиль | Что делает |
|---|---|---|---|
| `zenoh-router` | `zenoh-router-sound` | — | Роутер Zenoh платы |
| `supercollider` | `supercollider` | — | Синтезатор: музыка и диджей-сеты |
| `voice-assistant` | `voice-assistant` | — | Микрофон, распознавание, диалог, синтез речи, музыка, инструменты модели (раздел 5.5) |
| `avatar-arbiter` | `avatar-arbiter` | — | Кому сейчас принадлежат руль и голос (раздел 5.4) |
| `supervisor` | `avatar-supervisor` | — | ТАРС — агент оператора (раздел 5.4) |
| `telegram-bot` | `telegram-bot` | — | Пульт оператора в Telegram |
| `sensor-bridge` | `sensor-bridge` | `sensors` | Мост к плате датчиков по USB; нет платы — ждёт, пока её подключат |
| `health-agent` | `health-agent-sound` | — | Отдаёт состояние контейнеров платы по HTTP, гасит плату по просьбе; без ROS |
| `health-alert` | `health-alert` | — | Опрашивает агентов всех плат и площадки; контейнер нездоров дольше пяти минут или кончаются деньги у DeepSeek, KIE, MiniMax — пишет владельцу |
| `cadvisor` | `cadvisor-sound` | `monitoring` | Метрики контейнеров для Prometheus |
| `promtail` | `promtail-sound` | `monitoring` | Логи контейнеров в Loki |

<!-- /services -->

### 4.4. Площадка

Консоль одна на площадку, а не на каждом роботе ([ADR-0178](../adr/0178-quest-console-as-site-service.md)). [`docker/site/compose.site.yaml`](../../docker/site/compose.site.yaml):

<!-- services: docker/site/compose.site.yaml -->

| Служба | Контейнер | Профиль | Что делает |
|---|---|---|---|
| `zenoh-site-router` | `zenoh-site-router` | — | Роутер Zenoh площадки, слушает только петлевой адрес |
| `zenoh-site-gate` | `zenoh-site-gate` | — | Ворота, порт 7448: пускают к роутеру только адреса роботов |
| `zenoh-site-watchdog` | `zenoh-site-watchdog` | — | Перезапускает роутер и ворота, если они перестали отвечать |
| `quest` | `rob-box-quest-site` | — | Страница консоли и сервер шлема (`quest_node`) |

<!-- /services -->

Логи и здоровье площадки — [`docker/site/compose.site-logs.yaml`](../../docker/site/compose.site-logs.yaml):

<!-- services: docker/site/compose.site-logs.yaml -->

| Служба | Контейнер | Профиль | Что делает |
|---|---|---|---|
| `promtail-site` | `promtail-site` | — | Логи контейнеров площадки в Loki |
| `health-agent-site` | `health-agent-site` | — | Отдаёт состояние контейнеров площадки по HTTP |

<!-- /services -->

На той же машине стоит дверь в Telegram для домашней колонки — [`docker/site/compose.telegram-door.yaml`](../../docker/site/compose.telegram-door.yaml):

<!-- services: docker/site/compose.telegram-door.yaml -->

| Служба | Контейнер | Профиль | Что делает |
|---|---|---|---|
| `telegram-door` | `telegram-door` | — | Проброс TCP к `api.telegram.org`: из дома он не отвечает. Впускает одну колонку, видит только шифр |

<!-- /services -->

### 4.5. Мониторинг

[`docker/monitoring/docker-compose.yaml`](../../docker/monitoring/docker-compose.yaml), как пользоваться — [MONITORING_SYSTEM.md](../guides/MONITORING_SYSTEM.md):

<!-- services: docker/monitoring/docker-compose.yaml -->

| Служба | Контейнер | Профиль | Что делает |
|---|---|---|---|
| `prometheus` | `prometheus` | — | Собирает и хранит метрики |
| `loki-init` | `loki-init` | — | Готовит каталог данных Loki и выходит |
| `loki` | `loki` | — | Хранит логи |
| `otel-collector` | `otel-collector` | — | Принимает трассировки |
| `tempo` | `tempo` | — | Хранит трассировки |
| `grafana` | `grafana` | — | Графики, логи и трассировки в одном окне |

<!-- /services -->

## 5. ROS 2

### 5.1. Движение

Скорость хотят задавать многие, колёса слушают одного. Выбирает `twist_mux`: из живых источников побеждает старший по приоритету. Источник жив, пока молчит не дольше своего таймаута.

<!-- twist_mux: topics -->

| Вход | Топик | Приоритет | Таймаут, с | Кто пишет |
|---|---|---|---|---|
| `emergency_stop` | `cmd_vel_emergency` | 255 | 0.1 | `proximity-guard`; консоль Quest — стоп оператора |
| `joystick` | `cmd_vel_joy` | 100 | 0.5 | Пульт, `teleop` |
| `quest` | `cmd_vel_quest` | 90 | 0.5 | Консоль Quest, через шлюз площадки |
| `web_ui` | `cmd_vel_web` | 50 | 1.0 | Кнопки в Telegram, `telegram-bot` |
| `voice` | `cmd_vel_voice` | 25 | 1.0 | Сейчас никто: голос водит робота через Nav2, `command_node` держит пустого издателя |
| `yaw_at_goal` | `cmd_vel_yaw` | 15 | 0.2 | Доворот у цели, `followpath-watchdog` |
| `navigation` | `cmd_vel` | 10 | 0.5 | `nav2` |

<!-- /twist_mux -->

Замки глушат все источники с приоритетом **строго ниже** своего. Таймаут 0 — замок держится, пока его не снимут ([ADR-0081](../adr/0081-teleop-floor-twist-mux-bridge.md)):

<!-- twist_mux: locks -->

| Замок | Топик | Приоритет | Таймаут, с | Кто ставит |
|---|---|---|---|---|
| `joystick_lock` | `/joystick_lock` | 51 | 0.0 | `teleop`, пока пульт взведён |
| `teleop_lock` | `/teleop_lock` | 90 | 0.0 | `avatar-arbiter`, пока у оператора право на руль |

<!-- /twist_mux -->

**Дальше к колёсам.** `twist_mux` пишет `/diff_drive_controller/cmd_vel_unstamped`; `twist_stamper` в том же контейнере ставит метку времени и отдаёт `/diff_drive_controller/cmd_vel`. `diff_drive_controller` (50 Гц) ограничивает скорость 1,0 м/с и 2,0 рад/с и переводит её в обороты четырёх моторов; драйвер `vesc_nexus` шлёт их по CAN.

**Две одометрии.** Колёсная — `/diff_drive_controller/odom`, 50 Гц. Лидарная — `/odom`, 10 Гц: её считает `icp_odometry` в контейнере `rtabmap`, сопоставляя соседние сканы ([ICP_ODOMETRY.md](ICP_ODOMETRY.md)). В дереве TF обе стоят одна за другой:

```text
map ──(rtabmap)──► icp_odom ──(odom_tf_ahead)──► odom ──(колёса)──► base_footprint ──(URDF)──► корпус и датчики
```

**Карта и локализация.** RTAB-Map работает по одному лидару. Обычный режим — локализация в готовой карте; съёмка новой включается отдельно. Метки AprilTag служат ориентирами. Карту для навигации берут из `/rtabmap/map`. Снять копию карты, вернуть её или откатиться — [порядок](../runbooks/map-lifecycle.md). Узел `ceiling_relocalization` в контейнере `perception` умеет поправлять положение робота по меткам на потолке; пока он выключен ([как включить](../runbooks/ceiling-tags-survey.md)). Узел `map_layer` там же запоминает, где на карте стоит мебель, которую видит камера, и находит на карте стены ([ADR-0169](../adr/0169-semantic-map-layer-static-objects.md)); как предмет выглядит и какую ему дать кличку, говорит облачная модель на Vision Pi. Что где стоит, говорит инструмент `map_items` — он же скажет, где на обходе попался рюкзак ([что робот запоминает](../research/2027-01-01-where-are-my-things.md)); к предмету подъезжает `go_to_map_item`, кличку от человека записывает `rename_map_item` через сервис `/map_layer/rename`, снимок предмета в чат Telegram шлёт `map_item_photo`: бот берёт его у слоя сервисом `/map_layer/photo`.

**Навигация.** Nav2: путь строит `planner_server` (Navfn), едет по нему `controller_server` (DWB, 20 Гц), порядок действий держит `bt_navigator`. Общая карта стоимости — карта RTAB-Map, препятствия из `/scan` и запас вокруг них; местная — только лидар. Низкие предметы, над которыми луч лидара проходит, обе карты получат от дальномеров у пола; программа готова, модулей на роботе ещё нет — `TOF_SENSORS=0` ([что ставить и как включать](../research/2026-12-22-low-obstacles-tof.md)).

**Сторожа поверх навигации.** `proximity-guard` сам читает лидар и колёсную одометрию, а когда поставят дальномеры у пола — и их, и у препятствия пишет нулевую скорость во вход со старшим приоритетом: ошибка Nav2, оператора или модели его не обходит. `followpath-watchdog` снимает цели, если локализация замолчала, и проезд, у которого пропал хозяин.

### 5.2. Vision Pi: зрение и лицо

- **`oak-d`** — драйвер `depthai_ros_driver` в пространстве имён `/camera/camera`: цвет 1280×720, глубина, IMU. Поиск меток `apriltag` идёт в том же процессе и пишет `/detections`.
- **`ceiling-camera`** — вторая камера, `/ceiling_camera/…`: смотрит в потолок и ищет метки на нём. Где какая висит, знает `/ceiling_tags/layout` (его публикует `perception` на Main Pi).
- **`vision-hailo`** и **`vision-face`** берут цветной кадр OAK-D и пишут в одни и те же топики: события `/vision/hailo/events` и наблюдения `/perception/observations`. Знакомых людей ведёт `vision-face`, сервис `/perception/people`. Мебель для карты отдаёт `vision-hailo` — `/perception/frames`; он же описывает её через облачную модель и даёт клички — `/map_layer/portraits`. Ещё он умеет сказать, во что одеты люди в кадре, — `/perception/people_looks`; пока выключено. Выключено пока и [ночное зрение](../research/2027-01-01-night-sight.md) — правила обоих узлов для тёмного кадра.
- **`led-matrix`** — `face_node` собирает лицо (настроение, речь, музыка, события зрения) 25 раз в секунду, кадр панелей уходит в `/panel_image`, драйвер выводит его на светодиоды по SPI. Устройство лица — [`rob_box_animations`](../../src/rob_box_animations/README.md).

Как модель попадает на ускоритель — [ADR-0089](../adr/0089-ai-hat-plus-deployment.md) и [ADR-0112](../adr/0112-hailo-accelerator-seam.md).

### 5.3. Ключевые топики

| Топик | Что в нём | Кто пишет | Кто читает |
|---|---|---|---|
| `/scan` | Скан лидара | `lslidar` | `rtabmap`, `nav2`, `proximity-guard`, консоль |
| `/diff_drive_controller/odom` | Колёсная одометрия | `ros2-control` | `proximity-guard` |
| `/odom` | Лидарная одометрия | `rtabmap` | `nav2`, `followpath-watchdog`, `avatar-arbiter`, консоль |
| `/rtabmap/map` | Карта | `rtabmap` | `nav2`, консоль |
| `/battery_state` | Напряжение и заряд | `perception` | лицо, инструменты диалога, консоль |
| `/battery/notice` | «Батарея садится» хозяину в чат | `perception` | бот Telegram |
| `/audio/notice` | «Что-то пищит и не умолкает», «разбилось стекло, а рядом никого» хозяину в чат, с кнопкой «найди и пришли фото» | `dialog_node` в `voice-assistant` | бот Telegram |
| `/camera/camera/color/image_raw` | Цветной кадр OAK-D | `oak-d` | `vision-hailo`, `vision-face` |
| `/detections` | Метки в кадре OAK-D | `oak-d` | `rtabmap`, `perception` |
| `/vision/hailo/events` | События: предмет, человек, лицо | `vision-hailo`, `vision-face` | `perception`, лицо, консоль |
| `/perception/observations` | Наблюдения: кто и что перед роботом | `vision-hailo`, `vision-face` | `voice-assistant` |
| `/perception/frames` | Кадр целиком: где камера на карте, какая мебель и люди в нём | `vision-hailo` | `perception` |
| `/perception/people_looks` | Во что одет каждый в кадре, числами; пока выключено, а считается, только когда слушают | `vision-hailo` | «иди за мной» в `voice-assistant` |
| `/perception/poses` | Где у каждого в кадре суставы и сколько до них метров; пока выключено, а считается, только когда слушают | `vision-hailo` | `mcp_server` в `voice-assistant`: счёт приседаний, поднятая рука, «поезжай туда» |
| `/perception/hand_up` | Кто-то держит руку выше головы: где он в кадре; только пока такого знака ждёт дело на потом | `mcp_server` в `voice-assistant` | `dialog_node` в `voice-assistant` |
| `/map_layer/items` | Где на карте стоит мебель и где стены; копит ли узел мебель и почему нет | `perception` | `mcp_server` и `dialog_node` в `voice-assistant`, `vision-hailo`, консоль |
| `/map_layer/portraits` | Как выглядит предмет карты и какая у него кличка — ответ облачной модели — и сам снимок | `vision-hailo` | `perception` |
| `/navigation/trip_left` | Поездка началась и сколько метров пути осталось | `mcp_server` в `voice-assistant` | `dialog_node` в `voice-assistant` |
| `/dialog/later` | Подошёл срок дела на потом: таймер, напоминание, отложенная просьба ([ADR-0182](../adr/0182-later-deeds.md)) | `mcp_server` в `voice-assistant` | `dialog_node` в `voice-assistant` |
| `/dialog/later/list` | Всё, что запланировано на потом | `mcp_server` в `voice-assistant` | `dialog_node` в `voice-assistant` |
| `/dialog/met` | Кто рядом с роботом и что прозвучало, пока он этого ждёт: «когда придёт Маша…», «когда залает собака…» | `dialog_node` в `voice-assistant` | `mcp_server` в `voice-assistant` |
| `/perception/context_update` | Сводка обстановки для диалога | `perception` | `mcp_server` в `voice-assistant` |
| `/sensors/data` | Показания платы датчиков, JSON раз в секунду | `sensor-bridge` | — |
| `/tof/points` | Низкие препятствия от дальномеров у пола; пока выключены | `sensor-bridge` | `nav2`, `proximity-guard` |
| `/tof/clear` | Докуда у пола свободно: по этим лучам карты стирают метки | `sensor-bridge` | `nav2` |
| `/avatar/state` | Кто держит руль и право на голос | `avatar-arbiter` | консоль шлема |
| `/avatar/head_pose` | Куда повёрнута голова оператора в шлеме: туда смотрят глаза робота | консоль шлема | `led-matrix` |
| `/panel_image` | Кадр лица для панелей | `led-matrix` | драйвер панелей |

Топики голоса, музыки, Telegram и ТАРСа с владельцем каждого — в [`architecture/ownership.yml`](../../architecture/ownership.yml); кто пишет топик не по этой карте, того не пропустит CI.

### 5.4. Avatar Supervisor

Управлять роботом и говорить через него могут сразу несколько людей: в шлеме, в Telegram, голосом рядом. Кому сейчас принадлежат руль и голос, решает один узел; второй узел — помощник оператора. Раньше это был один супервизор, их разделил [ADR-0051](../adr/0051-supervisor-operator-agent-arbiter-split.md).

**`avatar_arbiter`** (контейнер `avatar-arbiter`) — арбитр прав, без языковой модели.

- Прав два: `teleop` — руль, `voice` — голос. У каждого не больше одного владельца.
- Сервисы: `/avatar_arbiter/acquire_floor` и `/avatar_arbiter/release_floor` (типы — [`rob_box_supervisor_msgs`](../../src/rob_box_supervisor_msgs/README.md)).
- Пока право на руль занято, держит замок `/teleop_lock` (раздел 5.1).
- Хозяин руля подтверждает себя в `/teleop_heartbeat`. Молчит дольше 500 мс — право снимается.

**Контракт `/avatar/state`** ([ADR-0028 §4.7](../adr/0028-avatar-supervisor.md)):

| Свойство | Значение |
|---|---|
| Тип | `std_msgs/String`: `b64:` и дальше base64 от msgpack |
| QoS | RELIABLE, TRANSIENT_LOCAL, глубина 1 — новый подписчик сразу получает последнее состояние |
| Частота | 1 Гц и сразу при каждой перемене |
| Внутри | у каждого права — владелец, с какого времени и когда подтверждал себя; последнее событие |
| Нет свежего | консоль через 3,5 с считает владельца руля неизвестным |

**`avatar_supervisor`** (контейнер `avatar-supervisor`) — ТАРС, агент оператора: получает поручение в `/avatar/command`, сам выбирает инструменты и отвечает в `/avatar/command_result`.

Подробно: права — [avatar-floor-protocol.md](avatar-floor-protocol.md), ТАРС — [avatar-supervisor-agent.md](avatar-supervisor-agent.md), протокол шлема — [meta-quest-api.md](meta-quest-api.md).

### 5.5. Голос

Весь голос живёт в одном контейнере, `voice-assistant` на Sound Pi:

| Узел | Дело |
|---|---|
| `audio_node` | Микрофоны ReSpeaker, начало и конец речи, направление на говорящего |
| `stt_node` | Речь → текст |
| `speaker_id_node` | Кто говорит, по голосу |
| `ear_node` | Что, откуда и насколько громко звучит вокруг (`/audio/heard`); стекло, плач, писк датчика дыма - сразу (`/audio/sound_event`); с какой стороны только что говорили (`/audio/voice`). Пока выключен: `EAR_ENABLED` |
| `dialog_node` | Ход диалога: понять, выбрать действие, ответить |
| `command_node` | «Стой»: по намерению (`/dialog/intent`) от диалога или мостика снимает всё, чем Nav2 везёт робота, — поездку, поворот, короткий шаг |
| `mcp_server` | Инструменты модели: поехать, посмотреть, включить музыку, вспомнить человека. По «стой» и по новой команде кончает начатый инструмент движения целиком — следующей цели он не пошлёт |
| `tts_node` | Текст → речь |
| `sound_node` | Звуковые сигналы |
| `led_node` | Кольцо светодиодов на ReSpeaker |
| `face_sightings` | Журнал встреч — кого, где и когда робот видел — и журнал звуков: где и когда было громко. По разговорам перед камерой узнаёт, как повёрнута плата микрофонов |

Путь реплики, перебивание, Telegram и ТАРС на том же движке — [dialog-v2-overview.md](dialog-v2-overview.md). Ядро диалога — отдельный репозиторий без ROS, сюда приходит закреплённой версией.

## 6. Docker

| Каталог | Что в нём |
|---|---|
| `docker/main`, `docker/vision`, `docker/sound` | Compose, образы, настройки и скрипты запуска служб платы |
| `docker/site` | Консоль Quest и роутер площадки |
| `docker/monitoring` | Метрики, логи, трассировки |
| `docker/common` | Общее для плат: настройки и образ роутера Zenoh, скрипты запуска узлов |
| `docker/base`, `docker/msgs` | Базовые образы ROS 2 и образ с нашими сообщениями |
| `docker/build` | Сборочная машина и сборка на ней |
| `docker/ci`, `docker/sim`, `docker/studio` | Образ для проверок, симулятор, студия |
| `docker/build-manifest.yaml` | Какая служба из какого каталога собирается |

- **Настройки.** `config/` платы виден в контейнере как `/config`, `scripts/<служба>` — как `/scripts`, общие скрипты — как `/ros_scripts`, общие настройки — как `/common_config`. Всё только для чтения.
- **Версии образов** закреплены по веткам в `.image-versions.dev`, `.image-versions.test` и `.image-versions.latest`.
- **Здоровье.** У контейнера есть проверка в compose; её итог собирают `health-agent`, а `health-alert` пишет владельцу ([что делать по такому письму](../runbooks/container-health-alert.md)).

Правила — [DOCKER_STANDARDS.md](../development/DOCKER_STANDARDS.md), выкатка — [DEPLOYMENT_WORKFLOW.md](../deployment/DEPLOYMENT_WORKFLOW.md), сборка — [CI_CD_PIPELINE.md](../CI_CD_PIPELINE.md) и [`docker/build`](../../docker/build/README.md).

## 7. Потоки данных

**Проезд к точке.** Лидар даёт и положение, и препятствия; остановка не зависит от навигации.

```mermaid
flowchart LR
    LIDAR["lslidar"] -->|"/scan"| RTAB["rtabmap"]
    RTAB -->|"карта, поза"| NAV["nav2"]
    LIDAR -->|"/scan"| NAV
    NAV -->|"cmd_vel"| MUX["twist_mux"]
    LIDAR -->|"/scan"| GUARD["proximity-guard"]
    GUARD -->|"cmd_vel_emergency"| MUX
    MUX --> CTRL["ros2-control"]
    CTRL -->|CAN| WHEELS["колёса"]
```

**Реплика.** Модель выбирает действие, исполняет его код, фраза об исходе строится из события, а не из обещания.

```mermaid
flowchart LR
    MIC["audio_node"] --> STT["stt_node"]
    STT --> DIALOG["dialog_node"]
    DIALOG -->|"действие"| MCP["mcp_server"]
    MCP -->|"цель"| NAV["nav2"]
    MCP -->|"музыка"| SC["supercollider"]
    MCP -->|"исход"| DIALOG
    DIALOG --> TTS["tts_node"]
    TTS --> SPK["динамики"]
```

**Что вижу.** Кадр OAK-D → `vision-hailo` и `vision-face` на ускорителе → события и наблюдения → сводка `perception`, инструменты диалога и лицо робота.

**Оператор в шлеме.**

```mermaid
flowchart LR
    QUEST["шлем Quest"] <-->|"HTTPS, WebSocket"| CONSOLE["quest на площадке"]
    CONSOLE <--> SR["роутер и ворота площадки"]
    GW["zenoh-site-gateway"] <-->|"Wi-Fi, белый список"| SR
    GW <--> ZR["zenoh-router, Main Pi"]
    ZR --> MUX["twist_mux: cmd_vel_quest"]
    ZR <--> ARB["avatar-arbiter: право на руль"]
```

Связь оборвалась — вход `quest` в `twist_mux` гаснет сам через 0,5 с, а право на руль арбитр снимает по молчанию `/teleop_heartbeat`.

## 8. Почему так

| Решение | Причина | Где записано |
|---|---|---|
| Третья плата, Sound Pi | Vision Pi не тянула камеры и голос вместе: очередь 7,6 на 4 ядра | [ADR-0159](../adr/0159-sound-pi-third-node-voice-stack-and-sensor-hub.md) |
| Консоль Quest на площадке | Робот стоит за своим роутером, шлем до него не достаёт; консоль на каждом роботе не нужна | [ADR-0178](../adr/0178-quest-console-as-site-service.md) |
| Свой образ роутера Zenoh | В релизе роутер копит память от каждого короткоживущего узла | [ADR-0179](../adr/0179-zenoh-router-expr-id-fix-own-image.md) |
| Журналы робот отправляет сам, метрики по контейнерам — только для лаборатории | Канал к площадке — радио; второму роботу не нужны пробросы портов | [ADR-0180](../adr/0180-observability-budget-over-radio.md) |
| Арбитр отдельно от агента | Права на руль не должны зависеть от языковой модели | [ADR-0028](../adr/0028-avatar-supervisor.md), [ADR-0051](../adr/0051-supervisor-operator-agent-arbiter-split.md) |
| Замок руля в `twist_mux` | Пока едет оператор, голос и навигация не вмешиваются, а аппаратный пульт остаётся старше | [ADR-0081](../adr/0081-teleop-floor-twist-mux-bridge.md) |
| Диалог v2 | Фраза об исходе — из события исполнения, а не из ответа модели | [ADR-0150](../adr/0150-dialog-v2-session-command-event.md) |
| Модели зрения на Hailo-8 | Процессор Vision Pi был занят на 70–85 %, распознавание на нём не помещалось | [ADR-0089](../adr/0089-ai-hat-plus-deployment.md), [ADR-0112](../adr/0112-hailo-accelerator-seam.md) |
| Тяжёлые файлы — ресурсным паком | Модели и артефакты Hailo доставляются на плату отдельно от образов | [ADR-0125](../adr/0125-resource-pack-host-delivery-seam.md) |
| Лимит памяти у контейнеров | Без него нехватка памяти отрезала и ssh на плату | [ADR-0111](../adr/0111-vision-pi-zram-swap-and-container-limits.md) |

---

**Навигация:** [← Архитектура](README.md) | [Документация](../README.md)
