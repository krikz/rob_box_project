# Ревизия perception на Main Pi (#3869): что живое, что мёртвое, что владельцам

Дата: 19.12.2026. Ревизию поручил товарищ Шифу 22.10.2026 (Telegram, 20:46 UTC): «надо будет провести ревизию
перцепшна», 20:47 — «в ту же ревизию решить по сенсорборду: он будет подключаться на Sound Pi».

Опора:

- код — `origin/develop` `b275b1faf`; ядро диалога на роботе — `rob-box-dialog-core 0.7.173` (сборка №94);
- контейнер `perception` на Main Pi, образ `perception-humble-dev-3b035e7`, поднят 19.12 06:42:26Z;
- живое сообщение `/perception/context_update` 19.12 09:36:50Z (`ros2 topic echo --once` через
  `/ros_scripts/ros_tool.sh -t 12` в `voice-assistant`, Sound Pi; робот в режиме стенда HIL, мир с гостями);
- замеры `vector` 12.12 (процессы контейнера и рантайм-граф, запуск 49033819974) — в комментариях #3869;
- Loki (`192.168.2.122:3100`) за 18.12 11:53Z – 19.12 09:09Z.

## 1. Что поднято в контейнере `perception` (Main Pi)

`docker top perception -o pid,rss,pcpu,args` и `docker stats --no-stream perception`, 19.12 09:38Z. `%CPU` — среднее
за жизнь процесса (около трёх часов).

| процесс | RSS, МиБ | ЦП | что делает | кто читает результат | вердикт |
|---|---|---|---|---|---|
| `ros2 launch … internal_dialogue_docker.launch.py` | 35,6 | 0 % | поднимает три узла ниже | — | нужен, пока есть узлы |
| `context_aggregator` | 77,0 | 4,2 % | собирает `/perception/context_update` (`PerceptionEvent`, 2 Гц) | `mcp_server` (Sound Pi) — тул `get_perception_context` и тул батареи; `dialog_node` (Sound Pi) — стартовая фраза по готовности узлов | нужен, но с мусором — §2, §4 |
| `battery_state_publisher` | 71,5 | 1,2 % | `/battery_state` из joint `battery` ros2_control (`/dynamic_joint_states`) | агрегатор, `face_node`, `mcp_server`, `quest_node` (рантайм-граф 12.12) | нужен |
| `health_monitor` | 68,7 | 0,3 % | слушает `/rosout`, раз в 5 с пишет сводку в свой журнал, на смене статуса — звук в `/voice/sound/trigger` | сводку — никто; звук — динамик | дублирует проверку здоровья агрегатора — §4.3 |

Всего контейнер — 162,2 МиБ. Мост платы датчиков (`perception_bridge`) на Main Pi больше не поднимается: #5637
(13.12) убрал заглушку без порта, мост живёт на Sound Pi службой `sensor-bridge` (#5625). Так закрыт пункт владельца
22.10 про сенсорборд — §5.

## 2. Поля сводки `/perception/context_update`

`PerceptionEvent.msg` — 27 полей (`src/rob_box_perception_msgs/msg/PerceptionEvent.msg`). Собирает их
`context_aggregator_node.publish_event` (`src/rob_box_perception/rob_box_perception/context_aggregator_node.py:566`).
Что из них видит Личность, решает `perception_projection` (`src/rob_box_mcp_tools/rob_box_mcp_tools/perception_projection.py:59`
`PROJECTED_FIELDS`, `:83` `EXCLUDED_FIELDS` с причинами, тест паритета с IDL). Тул `get_perception_context` за сутки
позвали 29 раз (Loki, 18.12 11:53Z – 19.12 09:09Z).

| поле | источник | значение 19.12 09:36:50Z | кто читает | вердикт |
|---|---|---|---|---|
| `stamp` | часы узла | есть | Личность | живое |
| `vision_context` | — (тема `/perception/vision_context` без издателя, #4352) | `''` | никто; ключ `vision_context` у Личности строит проекция из `vision_events_json` | мёртвое поле IDL |
| `pose` | `/rtabmap/localization_pose` (rtabmap) | (8,30; 2,37) | никто (у Личности — тул `get_current_pose`) | живое, без читателя |
| `velocity` | `/odom` (rtabmap `icp_odometry`, 10 Гц) | ≈0 | никто | живое, без читателя |
| `is_moving` | `/odom` → `MotionEstimator` | `false` | Личность | живое |
| `battery_voltage` | `/battery_state` ← `battery_state_publisher` | 41,1 В | Личность (`battery_percent`), тул батареи `mcp_server` | живое |
| `temperature` | только `/device/snapshot`; подписка закомментирована (`context_aggregator_node.py:197`), издателя нет | **0,0** | **Личность** | мёртвое, но видно модели — §4.2 |
| `apriltag_ids` | `/detections` (apriltag_node, Vision Pi) | `[]` | Личность | живое |
| `system_health_status`, `health_issues` | `/rosout` (ошибки за 30 с), батарея, монитор узлов, одометрия, ковариация позы | `HEALTHY`, `[]` | Личность | живое |
| `current_time_human`, `time_period` | `TimeAwarenessProvider` | `2026-12-19 12:36:50`, `day` | Личность | живое |
| `time_context_json` | то же | JSON | никто (дубль двух полей выше) | живое, без читателя |
| `internet_available` | `InternetConnectivityMonitor` (раз в 30 с) | `true` | Личность | живое |
| `active_nodes` | `NodeAvailabilityMonitor` | 8 узлов | `dialog_node` — стартовая фраза (`src/rob_box_voice/rob_box_voice/core/dialog_v2_parity.py:177`) | живое |
| `failed_nodes`, `missing_nodes` | то же | `[]`, `[]` | Личность, стартовая фраза | живое |
| `equipment_summary_json` | заглушка | `'{}'` | никто | мёртвое поле IDL |
| `mapping_mode` | параметр `Mem/IncrementalMemory` у `/rtabmap/rtabmap` раз в 5 с | `localization` | Личность | живое |
| `memory_summary` | последние 5 событий памяти агрегатора: реплики `/voice/stt/utterance`, речь робота `/voice/speech/request`, `/voice/command/*`, смена меток | **реплики владельца координатору из Telegram** | **Личность** | вредное — §4.1 |
| `speech_summaries`, `robot_response_summaries`, `robot_thought_summaries`, `vision_summaries`, `system_summaries` | — | `''` | никто | мёртвые поля IDL |
| `vision_event_count`, `vision_events_json` | `/vision/hailo/events` (vision-face, vision-hailo; Vision Pi) | 2 человека | Личность (лица и люди в кадре) | живое |

Итог: живых полей с читателем — 15, живых без читателя — 3 (`pose`, `velocity`, `time_context_json`), мёртвых полей
IDL — 7, и два поля, которые видит модель, врут: `temperature` и `memory_summary`.

## 3. Подписки агрегатора и хвосты v1

`context_aggregator_node.py:181–292`.

| тема | кто пишет сейчас | зачем агрегатору | вердикт |
|---|---|---|---|
| `/vision/hailo/events` | vision-face, vision-hailo | `vision_events_json` | живое |
| `/rtabmap/localization_pose` | rtabmap | `pose` (никто не читает) | можно снять вместе с полем |
| `/odom` | rtabmap `icp_odometry` | `is_moving`, `velocity` | живое |
| `/battery_state` | `battery_state_publisher` | `battery_voltage` | живое |
| `/detections` | apriltag_node | `apriltag_ids` | живое |
| сервис `/rtabmap/rtabmap/get_parameters` | rtabmap | `mapping_mode` | живое |
| `/rosout` | все узлы | ошибки для `health_issues` | живое (второй такой же слушатель — `health_monitor`) |
| `/voice/stt/utterance` | `stt_node`, `telegram_node`, оператор | только `memory_summary` | вредное — §4.1 |
| `/voice/speech/request` | диалог v2 (речь агента) | только `memory_summary`; заменила v1-тему `/voice/dialogue/response` (#3911) | хвост v1 |
| `/voice/command/intent`, `/voice/command/feedback` | `command_node` (Sound Pi, живой в v2: стоп и движение после допуска) | только `memory_summary` | хвост v1 |
| `/device/snapshot` | никто | подписка закомментирована | мёртвое |

Подписок на темы, которых в v2 нет вовсе, не осталось: `/voice/dialogue/response` заменена (#3911),
`/perception/vision_context` снята (#4352). Хвост v1 — сама «короткая память» агрегатора: три подписки на речь и
команды кормят только `memory_summary`, а историю разговора в v2 ведёт сессия диалога (снимок ADR-0150 §7) и её
бэклог реплик без вейка.

## 4. Находки

### 4.1. `memory_summary` отдаёт модели неадресованные реплики, в том числе сообщения владельца агентам

Агрегатор кладёт в память каждую непустую реплику `/voice/stt/utterance` (`context_aggregator_node.py:438–465`), кроме
фраз со словами движения (список слов v1). Адресацию он не знает: её решает ядро (`rob_box_dialog/address.py`), а в
`Utterance` такого поля нет. Поэтому в память попадают:

- сообщения владельца координатору — Telegram «Клод …», которые робот по правилу не обрабатывает (`NotAddressed(coordinator)`, #3518);
- речь в комнате без вейка, реплики оператора и Telegram — всё подряд.

`get_memory_summary` (`:545`) отдаёт последние 5 событий без отсечки по времени: окно `memory_window` = 60 с режет
память только при добавлении нового события. В живом сообщении 19.12 09:36:50Z:

```text
memory_summary: '❗ [317s] user_speech: Клод Зуб
  ❗ [304s] user_speech: Клод зуб
  2) #3566/#3567 — база партитур для аранжировщика (пак PDMX) …'
```

Это поле проекция отдаёт Личности (`perception_projection.py:73`, `:507`): модель робота видит переписку владельца с
агентами пятиминутной давности и может пересказать её вслух. Для истории разговора поле в v2 не нужно.

Предложение: убрать `memory_summary` из `PROJECTED_FIELDS` в `EXCLUDED_FIELDS` с причиной (одна правка проекции и
теста паритета, образ `voice-assistant`), затем снять у агрегатора три подписки речи и команд и саму память. Карточка —
отдельная, с этим сырьём.

### 4.2. `temperature` всегда 0,0 — и модель его видит

Температура приходила только из `/device/snapshot` (ESP32, v1). Подписка закомментирована, издателя нет, поле —
`0.0`; проекция отдаёт его Личности как есть (`perception_projection.py:497`), в данных тула 19.12 09:09:22Z —
`"temperature": 0.0`. Плата датчиков теперь на Sound Pi: `sensor-bridge` публикует `/sensors/data` с
`chip_temp_c` и `temps_c` (`src/rob_box_perception/rob_box_perception/sensor_hub/snapshot.py`), но на железе это не
проверено (плата ждёт пайки, #5611). До подключения поле надо убрать из проекции: «нет данных» — не «ноль градусов».

### 4.3. `health_monitor` дублирует проверку здоровья агрегатора

Оба узла слушают `/rosout` и считают ошибки за 30 с. Сводку `health_monitor` никто не читает; единственный
наблюдаемый эффект — звуки на смене статуса: 12 за сутки (`docker logs --since 24h perception | grep -c 'Health звук'`),
парами «confused» → «cute» на переключениях стенда HIL: 08:18:26Z/08:19:01Z (снятие стенда), 09:01:31Z/09:02:31Z
(подъём). Цена — 68,7 МиБ и ещё один подписчик `/rosout`. Нужен ли этот звук — слово владельца; если нет — узел
удалить, если да — перенести звук в агрегатор, у которого уже есть статус.

### 4.4. Мёртвые поля IDL

`vision_context`, `equipment_summary_json` и пять `*_summaries` никто не заполняет. Удаление из
`PerceptionEvent.msg` трогает сообщение, которое собирают образы Main, Sound и Vision, — отдельным PR, без спешки.

### 4.5. `/device/snapshot` — два читателя без издателя

`avatar_arbiter` (`src/rob_box_supervisor/rob_box_supervisor/arbiter_node.py:355`) и `quest_node`
(`src/rob_box_quest/rob_box_quest/quest_node.py:1687`) подписаны на тему, которую никто не пишет; у шлема это
запасной источник батареи, который молчит (`src/rob_box_quest/rob_box_quest/streams/battery.py:7`). Снимок
`/sensors/data` несёт те же ключи батареи. Решать владельцам этих узлов: перейти на `/sensors/data` или снять подписку.

## 5. Что кому принадлежит

| данные | владелец | что делает агрегатор | вывод |
|---|---|---|---|
| батарея | ros2_control (`vesc_nexus`, joint `battery`) → `battery_state_publisher` | пересылает напряжение модели | остаётся так |
| поза и движение | навигация (rtabmap, `icp_odometry`) | `is_moving`; `pose` без читателя | `pose` снять, позу модели даёт `get_current_pose` |
| люди и лица в кадре | Vision Pi (vision-face, vision-hailo) | окно событий, первое и свежее на объект (#5727) | остаётся так |
| датчики платы (температуры, вентиляторы, питание) | `sensor-bridge` на Sound Pi (#5625) | не слушает | после пайки — `/sensors/data` в агрегатор или прямо в тул |
| здоровье узлов | монитор узлов агрегатора | отчёт для стартовой фразы и модели | остаётся; `health_monitor` — §4.3 |
| история разговора | сессия диалога v2 (ADR-0150 §7) | дублирует хуже — §4.1 | убрать из агрегатора |

Нужен ли агрегатор в v2: да. Он единственный источник `get_perception_context` (люди и лица в кадре, движение,
батарея, метки, режим карты, время, сеть, упавшие узлы) и отчёта о готовности узлов для стартовой фразы; снимок
сессии диалога этих данных не несёт. Его надо не убирать, а сузить: без памяти реплик, без полей без читателей.

## 6. Карточки

| что | куда | кто решает |
|---|---|---|
| §4.1 `memory_summary` у Личности | новая карточка-баг, правка проекции | исполнитель; выкатка — обычным порядком |
| §4.2 `temperature` = 0,0 у Личности | та же правка проекции; подключение `/sensors/data` — после пайки платы (#5611) | исполнитель |
| §4.3 `health_monitor` | вопрос владельцу: нужен ли звук на смене здоровья | товарищ Шифу |
| §4.4 мёртвые поля IDL | долг низкой важности | — |
| §4.5 `/device/snapshot` | владельцы `avatar_arbiter` и `quest_node` | `vector4` (шлем) и владелец супервизора |

Не проверено: публикует ли `sensor-bridge` настоящие температуры (плата не подключена); частоту
`/perception/context_update` под нагрузкой не мерил — одно сообщение вне хода.
